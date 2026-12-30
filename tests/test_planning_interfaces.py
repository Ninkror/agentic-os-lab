"""Interface lifecycle, finite policy loops, and IK-tested approach plans: mock only."""

import math
import unittest

from agentic.execution.policy import validate
from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from tests import test_observe_search_apps as fixtures


class LoopValidationTests(unittest.TestCase):
    def test_range_break_continue_and_str_are_valid(self):
        validate(
            "async def main(sdk, apps):\n    result=None\n    for i in range(4):\n        if i==0:\n            continue\n        result=str(i)\n        if i==2:\n            break\n    return result\n"
        )

    def test_conditional_expressions_are_pure_and_keep_call_validation(self):
        validate(
            'async def main(sdk, apps):\n    value="yes" if True else "no"\n    return value\n'
        )
        with self.assertRaises(AgenticError):
            validate(
                "async def main(sdk, apps):\n    return sdk.robot.camera_capture() if True else None\n"
            )

    def test_loop_only_assignments_are_not_definite_after_zero_iterations(self):
        for suffix in ("value", "i"):
            with self.assertRaises(AgenticError):
                validate(
                    "async def main(sdk, apps):\n    for i in range(0):\n        value=1\n    return "
                    + suffix
                    + "\n"
                )

    def test_for_else_while_arbitrary_iterables_and_reserved_targets_are_rejected(self):
        bodies = (
            "    for i in [1,2]:\n        return i",
            "    for sdk in range(3):\n        return 1",
            "    while True:\n        return 1",
            "    break",
            "    for i in range(3):\n        a=1\n    else:\n        a=2",
        )
        for body in bodies:
            with self.subTest(body=body), self.assertRaises(AgenticError):
                validate("async def main(sdk, apps):\n" + body + "\n    return None\n")


class InterfaceTests(unittest.IsolatedAsyncioTestCase):
    async def test_direct_approach_uses_both_axes_and_configured_standoffs(self):
        for app, args, dx, dy in (
            (
                "pick_block",
                'target={"position_m":[.89,.123,.05],"frame_id":"mock_base"}',
                0.71,
                0.123,
            ),
            (
                "place_block",
                'region={"position_m":[.31,-.71,.02],"bounds_m":[[.21,.41],[-.81,-.61],[.02,.02]],"frame_id":"mock_base"}',
                0.11,
                -0.71,
            ),
        ):
            r = await self.run_source(
                f'async def main(sdk, apps):\n    return await apps.run("{app}",mode="plan",navigation=False,{args})\n'
            )
            self.assertEqual(r["result"]["status"], "needs_approach")
            a = r["result"]["approach"]
            self.assertAlmostEqual(a["dx_m"], dx)
            self.assertAlmostEqual(a["dy_m"], dy)
            self.assertEqual(a["yaw_rad"], 0.0)
            self.assertFalse(
                a["navigation_checked"] or a["collision_checked"] or a["path_checked"]
            )
            self.assertFalse(
                any(
                    o["capability"] == "robot.base_navigate_by"
                    or o["capability"] in fixtures.MOTION
                    for o in r["operations"]
                )
            )

    async def test_turn_clearance_keeps_farther_nav_staging_available(self):
        from agentic.adapters.navigation import navigation_check_result, target_pose

        robot = self.kernel.robot

        async def check(**params):
            initial = await robot.base_get_state()
            goals = params["goal_candidates"]
            targets = [
                target_pose(initial, p["dx_m"], p["dy_m"], p["yaw_rad"]) for p in goals
            ]
            too_close = goals[0]["dx_m"] > 0.70
            return navigation_check_result(
                initial,
                targets,
                [
                    dict(
                        index=0,
                        footprint_clear=not too_close,
                        path_found=not too_close,
                        reason="goal_overlaps_keepout" if too_close else None,
                    )
                ],
                None if too_close else 0,
                0.0,
                simulated=True,
            )

        robot.base_navigate_by = check
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[.95,0.,.05],"frame_id":"mock_base"})\n'
        )
        a = r["result"]["approach"]
        self.assertAlmostEqual(a["dx_m"], 0.65)
        self.assertTrue(
            all(
                g.get("approach_m", 0.0) == 0.0 and g["keepout"]
                for g in a["goal_candidates"]
            )
        )
        self.assertTrue(r["result"]["needs_relocalization"])
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )
        self.assertTrue(a["navigation_checked"])

    async def test_blocked_primary_parking_uses_another_ik_checked_pose(self):
        from agentic.adapters.navigation import navigation_check_result, target_pose

        robot = self.kernel.robot

        async def check(**params):
            self.assertEqual(params["mode"], "plan")
            initial = await robot.base_get_state()
            targets = [
                target_pose(initial, p["dx_m"], p["dy_m"], p["yaw_rad"])
                for p in params["goal_candidates"]
            ]
            return navigation_check_result(
                initial,
                targets,
                [
                    {
                        "index": 0,
                        "footprint_clear": False,
                        "path_found": False,
                        "reason": "occupied",
                    },
                    {
                        "index": 1,
                        "footprint_clear": True,
                        "path_found": True,
                        "reason": None,
                    },
                ],
                1,
                0.0,
                simulated=True,
            )

        robot.base_navigate_by = check
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[.95,0.,.05],"frame_id":"mock_base"})\n'
        )
        a = r["result"]["approach"]
        self.assertTrue(a["navigation_checked"])
        self.assertTrue(a["collision_checked"])
        self.assertAlmostEqual(a["yaw_rad"], math.pi / 6)
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    async def test_no_feasible_parking_does_not_dispatch_base_or_arm_commands(self):
        from agentic.adapters.navigation import navigation_check_result, target_pose

        robot = self.kernel.robot

        async def check(**params):
            initial = await robot.base_get_state()
            targets = [
                target_pose(initial, p["dx_m"], p["dy_m"], p["yaw_rad"])
                for p in params["goal_candidates"]
            ]
            return navigation_check_result(
                initial,
                targets,
                [
                    {
                        "index": i,
                        "footprint_clear": False,
                        "path_found": False,
                        "reason": "occupied",
                    }
                    for i in range(len(targets))
                ],
                None,
                0.0,
                simulated=True,
            )

        robot.base_navigate_by = check
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[.95,0.,.05],"frame_id":"mock_base"})\n',
        )
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "approach_blocked", r["error"])
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def run_source(self, source):
        r = await task(self.config, script=source)
        self.assertTrue(r["ok"], r.get("error"))
        return r

    async def test_repeated_calls_and_nested_control_flow_have_valid_trace(self):
        r = await self.run_source(
            "async def main(sdk, apps):\n    result=None\n    for i in range(5):\n        if i==0:\n            continue\n        result=await sdk.system.info()\n        if i==3:\n            break\n    photo=await sdk.robot.camera_capture()\n    return result\n"
        )
        self.assertEqual(
            sum(o["capability"] == "system.info" for o in r["operations"]), 3
        )
        nodes = {
            o["source_node"]
            for o in r["operations"]
            if o["capability"] == "system.info"
        }
        self.assertEqual(len(nodes), 1)
        self.assertEqual(r["operations"][-1]["capability"], "robot.camera_capture")

    async def test_conditional_await_executes_only_the_selected_branch(self):
        r = await self.run_source(
            "async def main(sdk, apps):\n    result=(await sdk.system.info()) if True else (await sdk.robot.camera_capture())\n    return result\n"
        )
        self.assertEqual([o["capability"] for o in r["operations"]], ["system.info"])

    async def test_return_inside_loop_and_zero_iterations(self):
        for body, expected in (
            (
                "    for i in range(3):\n        photo=await sdk.robot.camera_capture()\n        return i\n    return None",
                0,
            ),
            (
                "    value=4\n    for i in range(0):\n        value=1\n    return value",
                4,
            ),
        ):
            r = await self.run_source("async def main(sdk, apps):\n" + body + "\n")
            self.assertEqual(r["result"], expected)

    async def test_observer_stops_capture_before_restore_then_finishes(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    scan=await apps.run("look_around",mode="plan",turning="combined",angles_deg=[0,90])\n    for i in range(len(scan["steps"])):\n        if not scan["has_more_views"]:\n            break\n        scan=await apps.run("look_around",mode="step",plan_id=scan["id"])\n    return await apps.run("look_around",mode="finish",plan_id=scan["id"])\n'
        )
        result = r["result"]
        self.assertEqual(len(result["views"]), 6)
        self.assertFalse(result["has_more_views"])
        self.assertEqual(result["remaining_views"], 0)
        self.assertTrue(result["restored"])
        self.assertEqual(
            sum(o["capability"] == "robot.camera_capture" for o in r["operations"]), 6
        )

    async def test_observer_early_finish_updates_remaining_capture_fields(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    scan=await apps.run("look_around",mode="plan")\n    scan=await apps.run("look_around",mode="step",plan_id=scan["id"])\n    before=scan["remaining_views"]\n    scan=await apps.run("look_around",mode="finish",plan_id=scan["id"])\n    return {"before":before,"scan":scan}\n'
        )
        self.assertEqual(r["result"]["before"], 8)
        self.assertFalse(r["result"]["scan"]["has_more_views"])
        self.assertEqual(len(r["result"]["scan"]["views"]), 1)

    async def test_far_pick_plan_has_ik_checked_navigation_without_commands(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[.95,0.,.05],"frame_id":"mock_base"})\n'
        )
        result = r["result"]
        self.assertEqual(result["status"], "needs_approach")
        self.assertFalse(result["motion_executed"])
        self.assertTrue(result["approach"]["ik_checked"])
        self.assertAlmostEqual(result["approach"]["dx_m"], 0.95 - 0.18)
        self.assertGreaterEqual(len(result["approach"]["goal_candidates"]), 8)
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )
        choices = result["approach"]["goal_candidates"]
        self.assertEqual(sum(c.get("preferred", False) for c in choices), 1)
        for c in choices:
            self.assertLess(c["dx_m"], 0.95)
            self.assertLess(abs(c["yaw_rad"]), math.pi / 2)
            self.assertAlmostEqual(math.hypot(c["dx_m"] - 0.95, c["dy_m"]), 0.18)
            self.assertEqual(c["keepout"][:2], [0.95, 0.0])

    async def test_side_pick_navigation_rotates_toward_target(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[0.,.95,.05],"frame_id":"mock_base"})\n'
        )
        a = r["result"]["approach"]
        self.assertAlmostEqual(a["yaw_rad"], math.pi / 2)
        self.assertAlmostEqual(a["dy_m"], 0.95 - 0.18)

    async def test_far_region_plan_has_approach_and_no_release(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("place_block",mode="plan",region={"position_m":[.95,0.,.02],"bounds_m":[[.85,1.05],[-.10,.10],[.02,.02]],"frame_id":"mock_base"})\n'
        )
        self.assertEqual(r["result"]["status"], "needs_approach")
        self.assertTrue(r["result"]["approach"]["ik_checked"])
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    async def test_read_failure_is_not_reclassified_as_approach(self):
        async def fail(**kwargs):
            raise AgenticError("servo_timeout", "Synthetic read failure")

        self.kernel.robot.arm_inverse_kinematics = fail
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("pick_block",mode="plan",target={"position_m":[.95,0.,.05],"frame_id":"mock_base"})\n',
        )
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "servo_timeout")
