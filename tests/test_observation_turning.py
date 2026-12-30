"""Three observation strategies and lifecycle in a mock-only Kernel."""

import math

from tests import test_observe_search_apps as fixtures

MOTION = fixtures.MOTION
import unittest

from agentic.adapters.robot_profile import profile
from agentic.execution.runtime import task
from apps.look_around.turning import allocate


class AllocationTests(unittest.TestCase):
    def test_arm_scan_starts_centered_with_explicit_symmetric_angles(self):
        args = (profile({}), {"1": 500}, {"yaw_delta_pulse": 80}, "arm")
        self.assertEqual(
            [v["pulses"]["1"] for v in allocate(*args, None)], [500, 420, 580]
        )
        self.assertEqual(
            [v["angle_deg"] for v in allocate(*args, [-45, 0, 45])], [0, -45, 45]
        )

    def test_combined_uses_arm_for_local_yaw_and_base_for_remainder(self):
        model = profile({})
        center = {str(i): 500 for i in range(1, 6)}
        views = allocate(
            model, center, {"yaw_delta_pulse": 80}, "combined", [0, 90, -90, 180]
        )
        for v in views:
            self.assertAlmostEqual(v["arm_yaw_deg"] + v["base_yaw_deg"], v["angle_deg"])
            self.assertLessEqual(abs(v["pulses"]["1"] - 500), 80)
        self.assertGreater(views[1]["base_yaw_deg"], 0)

    def test_arm_is_not_rejected_by_cartesian_box_when_joint_is_valid(self):
        views = allocate(profile({}), {"1": 500}, {"yaw_delta_pulse": 80}, "arm", [90])
        self.assertEqual(views[0]["pulses"]["1"], 875)


class TurningTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def observe(
        self, turning, mode="execute", restore=True, cloud=False, ranges=None
    ):
        selection = "" if ranges is None else f",ranges={ranges!r}"
        return await task(
            self.config,
            script=f'async def main(sdk, apps):\n    return await apps.run("look_around",turning="{turning}",mode="{mode}",angles_deg=[0,60,-60],restore={restore},point_cloud={cloud}{selection})\n',
        )

    async def test_combined_defaults_scan_three_tilts_before_each_turn(self):
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("look_around",mode="plan",turning="combined")\n',
        )
        self.assertTrue(r["ok"], r.get("error"))
        views = [
            (s["angle_deg"], s["range"]) for s in r["result"]["steps"] if s["capture"]
        ]
        self.assertEqual(
            views,
            [(a, t) for a in (0, 90, 180, 270) for t in ("near", "middle", "far")],
        )
        self.assertFalse(any(o["capability"] in MOTION for o in r["operations"]))

    async def test_all_plans_are_read_only(self):
        for strategy in ("arm", "base", "combined"):
            r = await self.observe(strategy, "plan")
            self.assertTrue(r["ok"], r.get("error"))
            self.assertFalse(any(o["capability"] in MOTION for o in r["operations"]))
            self.assertFalse(
                any(o["capability"] == "robot.base_get_state" for o in r["operations"])
            )

    async def test_base_keeps_arm_unchanged_and_restores_initial_heading(self):
        before = dict(self.kernel.robot.pulses)
        self.kernel.robot._base_pose = (0.4, 0.2, 0.6)
        r = await self.observe("base", cloud=True, ranges="current")
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(before, self.kernel.robot.pulses)
        self.assertFalse(
            any(o["capability"] == "robot.joint_set_pulses" for o in r["operations"])
        )
        self.assertLess(abs(self.kernel.robot._base_pose[2] - 0.6), 0.031)
        self.assertEqual(len(r["result"]["views"]), 3)
        for v in r["result"]["views"]:
            self.assertIn("base_state", v)
            self.assertIn("cloud", v)
            self.assertIn("arm_pose", v)

    async def test_combined_uses_both_and_restores_arm(self):
        before = dict(self.kernel.robot.pulses)
        r = await self.observe("combined")
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(before, self.kernel.robot.pulses)
        capabilities = {o["capability"] for o in r["operations"]}
        self.assertTrue(
            {"robot.base_rotate_by", "robot.joint_set_pulses"} <= capabilities
        )
        self.assertTrue(r["result"]["restored"])

    async def test_restore_false_leaves_final_view(self):
        r = await self.observe("base", restore=False)
        self.assertTrue(r["ok"], r.get("error"))
        self.assertFalse(r["result"]["restored"])
        self.assertAlmostEqual(
            self.kernel.robot._base_pose[2], -math.pi / 3, delta=0.031
        )

    async def test_base_fault_stops_without_automatic_restore_or_capture(self):
        from agentic.sdk.errors import AgenticError

        async def fail(**kwargs):
            raise AgenticError("base_odometry", "synthetic missing feedback")

        self.kernel.robot.base_rotate_by = fail
        r = await self.observe("base")
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "base_odometry")
        self.assertEqual(
            sum(o["capability"] == "robot.base_rotate_by" for o in r["operations"]), 1
        )


class ViewOrderTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def observe(self, turning):
        return await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("look_around",turning="'
            + turning
            + '",ranges=["middle","far"],angles_deg=[90],restore=False)\n',
        )

    async def test_arm_view_precedes_chassis_rotation_and_capture(self):
        for turning in ("combined", "base"):
            with self.subTest(turning=turning):
                self.kernel.robot._base_pose = (0.0, 0.0, 0.0)
                self.kernel.robot.pulses.update({str(i): 500 for i in range(1, 6)})
                r = await self.observe(turning)
                self.assertTrue(r["ok"], r.get("error"))
                names = [o["capability"] for o in r["operations"]]
                self.assertLess(
                    names.index("robot.joint_set_pulses"),
                    names.index("robot.base_rotate_by"),
                )
                self.assertLess(
                    names.index("robot.base_rotate_by"),
                    names.index("robot.camera_capture"),
                )
                self.assertEqual(
                    [v["range"] for v in r["result"]["views"]], ["middle", "far"]
                )

    async def test_failed_arm_view_does_not_turn_chassis_or_capture(self):
        from agentic.sdk.errors import AgenticError

        async def fail(**params):
            raise AgenticError("arm_feedback", "Synthetic view failure")

        self.kernel.robot.joint_set_pulses = fail
        r = await self.observe("combined")
        self.assertFalse(r["ok"])
        names = [o["capability"] for o in r["operations"]]
        self.assertNotIn("robot.base_rotate_by", names)
        self.assertNotIn("robot.camera_capture", names)
