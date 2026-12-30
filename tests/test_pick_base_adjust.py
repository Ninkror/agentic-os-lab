"""Grasp centering and combined chassis adjustments. Mock backend only."""

import math
import struct
import unittest

from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from tests import test_observe_search_apps as fixtures


class PickBaseAdjustTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    def scene(self, shift=0.10):
        original = self.kernel.robot.camera_capture_point_cloud

        async def cloud(frame="sensor"):
            result = await original(frame)
            path = fixtures.Path(result["points_path"])
            data = []
            moved = getattr(self.kernel.robot, "_base_pose", (0.0, 0.0, 0.0))[0]
            for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", path.read_bytes()):
                if r > 200 and g < 50 and b < 50:
                    x += shift - moved
                data.append(struct.pack("<fffBBB", x, y, z, r, g, b))
            path.write_bytes(b"".join(data))
            return result

        self.kernel.robot.camera_capture_point_cloud = cloud

    def solver(self, persistent=False):
        original = self.kernel.robot.arm_inverse_kinematics

        async def solve(position_m, pitch_deg):
            if persistent or position_m[0] > 0.27:
                raise AgenticError("ik_unreachable", "Synthetic distant target")
            return await original(position_m=position_m, pitch_deg=pitch_deg)

        self.kernel.robot.arm_inverse_kinematics = solve

    async def pick(self, extra="", x=0.305, y=0.0):
        target = dict(position_m=[x, y, 0.05], frame_id="mock_base")
        return await task(
            self.config,
            script=f'async def main(sdk, apps):\n    return await apps.run("pick_block",target={target!r},lift_m=0{extra})\n',
        )

    def moves(self, r):
        return [o for o in r["operations"] if o["capability"] == "robot.base_move_by"]

    async def test_combined_translation_matches_preview_and_requests_new_observation(
        self,
    ):
        self.solver(persistent=True)
        for x, y in ((0.2447, -0.0532), (0.12, 0.04), (0.15, -0.05), (0.319, -0.07)):
            plan = await self.pick(',mode="plan"', x, y)
            self.assertTrue(plan["ok"], plan.get("error"))
            self.assertEqual(plan["result"]["next_action"], "base_adjustment")
            self.assertFalse(self.moves(plan))
            run = await self.pick(x=x, y=y)
            self.assertTrue(run["ok"], run.get("error"))
            self.assertEqual(run["result"]["status"], "needs_relocalization")
            self.assertEqual(
                [
                    o["capability"]
                    for o in run["operations"]
                    if o["capability"] in fixtures.MOTION
                ],
                ["robot.base_move_by"],
            )
            move = self.moves(run)[0]["effective_parameters"]
            scale = min(1.0, 0.12 / math.hypot(x - 0.15, y))
            self.assertAlmostEqual(move["dx_m"], (x - 0.15) * scale)
            self.assertAlmostEqual(move["dy_m"], y * scale)
            self.assertEqual(move["odometry"], "none")
            self.assertEqual(
                (move["dx_m"], move["dy_m"]),
                (plan["result"]["adjustment_m"], plan["result"]["adjustment_y_m"]),
            )
            self.assertFalse(
                any(
                    o["capability"]
                    in (
                        "robot.base_navigate_by",
                        "robot.base_rotate_by",
                        "robot.camera_capture",
                    )
                    for o in run["operations"]
                )
            )

    async def test_reachable_target_centers_laterally_then_grasps_after_relocalization(
        self,
    ):
        for y in (-0.066, 0.04):
            plan = await self.pick(',mode="plan"', 0.205, y)
            self.assertEqual(plan["result"]["next_action"], "base_adjustment")
            self.assertFalse(self.moves(plan))
            run = await self.pick(x=0.205, y=y)
            move = self.moves(run)[0]["effective_parameters"]
            self.assertEqual((move["dx_m"], move["dy_m"]), (0.0, y))
            self.assertTrue(run["result"]["needs_relocalization"])
            self.assertFalse(
                any(
                    o["capability"] == "robot.gripper_set_opening"
                    for o in run["operations"]
                )
            )
        for extra, y in (("", 0.025), ("", -0.024), (",adjust_base=False", -0.066)):
            run = await self.pick(extra, 0.205, y)
            self.assertEqual(run["result"]["status"], "grip_sequence_completed")
            self.assertFalse(self.moves(run))

    async def test_centering_tolerance_and_tool_offset_are_independent(self):
        p = self.root / "config/apps/pick_block.toml"
        p.parent.mkdir(exist_ok=True)
        p.write_text("base_center_tolerance_m = 0.04\ngrasp_offset_y_m = 0.02\n")
        run = await self.pick(x=0.205, y=0.03)
        self.assertFalse(self.moves(run))
        self.assertAlmostEqual(run["result"]["target_position_m"][1], 0.05)
        run = await self.pick(x=0.205, y=-0.05)
        self.assertEqual(self.moves(run)[0]["effective_parameters"]["dy_m"], -0.05)

    async def test_unreachable_grasp_advances_once_and_returns_to_outer_localizer(self):
        self.scene()
        self.solver()
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    first=await apps.run("locate_block")\n    pick=await apps.run("pick_block",target=first["target"],lift_m=0.0)\n    if pick["needs_relocalization"]:\n        fresh=await apps.run("locate_block")\n        pick=await apps.run("pick_block",target=fresh["target"],lift_m=0.0,adjust_base=False)\n    return pick\n',
        )
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["status"], "grip_sequence_completed")
        self.assertEqual(len(self.moves(r)), 1)
        self.assertAlmostEqual(
            self.moves(r)[0]["effective_parameters"]["dx_m"], 0.12, delta=0.001
        )
        self.assertFalse(
            any(
                o["capability"].startswith("robot.camera_")
                and o.get("app_call") == "pick_block"
                for o in r["operations"]
            )
        )
        self.assertLess(r["result"]["target_position_m"][0], 0.24)

    async def test_adjustment_result_does_not_capture_or_open_gripper(self):
        self.solver()
        r = await self.pick()
        self.assertTrue(r["ok"], r.get("error"))
        self.assertTrue(r["result"]["needs_relocalization"])
        self.assertEqual(len(self.moves(r)), 1)
        self.assertFalse(
            any(
                o["capability"]
                in (
                    "robot.camera_capture",
                    "robot.camera_capture_point_cloud",
                    "robot.gripper_set_opening",
                )
                for o in r["operations"]
            )
        )

    async def test_plan_and_explicit_stationary_mode_never_adjust(self):
        self.solver()
        r = await self.pick(',mode="plan"')
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["next_action"], "base_adjustment")
        self.assertFalse(r["result"]["reachable"])
        self.assertFalse(self.moves(r))
        r = await self.pick(",adjust_base=False")
        self.assertFalse(r["ok"])
        self.assertFalse(self.moves(r))

    async def test_staging_then_fresh_micro_steps_do_not_reenter_navigation(self):
        self.solver()
        for x in (0.399, 0.319, 0.239):
            preview = await self.pick(',mode="plan"', x)
            self.assertTrue(preview["ok"], preview.get("error"))
            self.assertEqual(preview["result"]["status"], "prepared")
            self.assertEqual(
                preview["result"]["next_action"],
                "base_adjustment" if x > 0.25 else "grasp",
            )
            self.assertFalse(self.moves(preview))
            result = await self.pick(x=x)
            self.assertTrue(result["ok"], result.get("error"))
            self.assertFalse(
                any(
                    o["capability"] == "robot.base_navigate_by"
                    for o in result["operations"]
                )
            )
            if x > 0.25:
                self.assertTrue(result["result"]["needs_relocalization"])
                self.assertEqual(
                    self.moves(result)[0]["effective_parameters"]["odometry"], "none"
                )
            else:
                self.assertEqual(result["result"]["status"], "grip_sequence_completed")

    async def test_single_adjustment_from_new_staging_distance(self):
        self.solver()
        for x in (0.26, 0.30, 0.341):
            plan = await self.pick(',mode="plan"', x)
            dx = plan["result"]["adjustment_m"]
            self.assertAlmostEqual(dx, min(0.12, x - 0.15))
            self.assertEqual(
                (await self.pick(',mode="plan"', x - dx))["result"]["next_action"],
                "grasp",
            )

    async def test_reachable_target_does_not_move_base(self):
        r = await self.pick(x=0.205)
        self.assertTrue(r["ok"], r.get("error"))
        self.assertFalse(self.moves(r))

    async def test_pick_does_not_depend_on_camera(self):
        async def fail():
            raise AgenticError("camera_timeout", "Should not capture")

        self.kernel.robot.camera_capture = fail
        r = await self.pick(x=0.205)
        self.assertTrue(r["ok"], r.get("error"))

    async def test_lift_only_unreachable_does_not_move_base(self):
        original = self.kernel.robot.arm_inverse_kinematics

        async def solve(position_m, pitch_deg):
            if position_m[2] > 0.06:
                raise AgenticError("ik_unreachable", "Synthetic lift failure")
            return await original(position_m=position_m, pitch_deg=pitch_deg)

        self.kernel.robot.arm_inverse_kinematics = solve
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("pick_block",target={"position_m":[.205,0.,.05],"frame_id":"mock_base"},lift_m=0.05)\n',
        )
        self.assertFalse(r["ok"])
        self.assertFalse(self.moves(r))

    async def test_near_unreachable_target_adjusts_backward(self):
        self.solver(persistent=True)
        r = await self.pick(x=0.12)
        self.assertTrue(r["ok"], r.get("error"))
        self.assertLess(self.moves(r)[0]["effective_parameters"]["dx_m"], 0)

    async def test_configured_zero_adjustment_disables_motion(self):
        self.solver()
        p = self.root / "config/apps/pick_block.toml"
        p.parent.mkdir(exist_ok=True)
        p.write_text("base_adjust_m = 0.0\n")
        r = await self.pick()
        self.assertFalse(r["ok"])
        self.assertFalse(self.moves(r))

    async def test_multiple_fresh_localizations_can_adjust_until_reachable(self):
        self.scene(shift=0.22)
        self.solver()
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    grasp=None\n    for i in range(4):\n        located=await apps.run("locate_block")\n        grasp=await apps.run("pick_block",target=located["target"],lift_m=0)\n        if not grasp["needs_relocalization"]:\n            break\n    return grasp\n',
        )
        self.assertTrue(r["ok"], r.get("error"))
        self.assertGreaterEqual(len(self.moves(r)), 2)
        self.assertEqual(r["result"]["status"], "grip_sequence_completed")
