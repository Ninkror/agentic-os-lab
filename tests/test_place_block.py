import math
import unittest

from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from tests import test_observe_search_apps as fixtures


class PlaceTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    def region(self, x=0.22):
        return {
            "position_m": [x, 0.0, 0.02],
            "bounds_m": [[x - 0.10, x + 0.10], [-0.10, 0.10], [0.02, 0.02]],
            "frame_id": "mock_base",
        }

    async def place(self, extra="", region=None):
        return await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("place_block",region='
            + repr(region or self.region())
            + extra
            + ")\n",
        )

    def motion(self, r):
        return [o for o in r["operations"] if o["capability"] in fixtures.MOTION]

    def fail_ik(self, code="ik_unreachable"):
        async def fail(**kwargs):
            raise AgenticError(code, "Synthetic unavailable IK")

        self.kernel.robot.arm_inverse_kinematics = fail

    async def test_impossible_release_height_does_not_try_ik_or_adjust(self):
        region = self.region(2.68)
        region["position_m"][2] = 1.149
        region["bounds_m"][2] = [1.1, 1.198]
        for mode in ("plan", "execute"):
            r = await self.place(",mode=" + repr(mode), region)
            self.assertTrue(r["ok"], r.get("error"))
            self.assertEqual(r["result"]["status"], "needs_relocalization")
            self.assertEqual(r["result"]["reason"], "release_height_unreachable")
            self.assertEqual(
                [o["capability"] for o in r["operations"]], ["robot.get_model"]
            )

    async def test_failed_ik_not_repeated_for_other_headings(self):
        self.fail_ik()
        r = await self.place(',mode="plan"', self.region(1.65))
        self.assertFalse(r["ok"])
        calls = [
            o["effective_parameters"]
            for o in r["operations"]
            if o["capability"] == "robot.arm_inverse_kinematics"
        ]
        self.assertGreater(len(calls), 0)
        self.assertLessEqual(len(calls), 10)
        self.assertEqual(len(calls), len({repr(c) for c in calls}))
        self.assertFalse(self.motion(r))

    async def test_plan_selects_interior_without_motion_or_capture(self):
        r = await self.place(',mode="plan"')
        self.assertTrue(r["ok"], r.get("error"))
        result = r["result"]
        self.assertEqual(result["status"], "prepared")
        self.assertFalse(self.motion(r))
        self.assertTrue(0.12 < result["landing_position_m"][0] < 0.32)
        self.assertGreater(result["landing_position_m"][2], 0.02)
        self.assertFalse(
            any(o["capability"].startswith("robot.camera_") for o in r["operations"])
        )

    async def test_parking_reuses_center_ik_and_stops_at_configured_distance(self):
        region = self.region(0.95)
        region["bounds_m"][1] = [-0.14, 0.14]
        r = await self.place(',mode="plan"', region)
        self.assertTrue(r["ok"], r.get("error"))
        goals = r["result"]["approach"]["goal_candidates"]
        self.assertEqual(len(goals), 8)
        self.assertEqual(sum(g.get("preferred", False) for g in goals), 1)
        for g in goals:
            self.assertAlmostEqual(math.hypot(0.95 - g["dx_m"], g["dy_m"]), 0.20)
        ik = [
            o["effective_parameters"]["position_m"]
            for o in r["operations"]
            if o["capability"] == "robot.arm_inverse_kinematics"
        ]
        self.assertEqual(len([p for p in ik if p[0] < 0.4]), 1)
        self.assertFalse(self.motion(r))

    async def test_parking_expands_only_after_blocked_distance(self):
        original = self.kernel.robot.base_navigate_by
        distances = []

        async def preview(**kwargs):
            self.assertEqual(kwargs["mode"], "plan")
            distances.append(0.95 - kwargs["goal_candidates"][0]["dx_m"])
            result = await original(**kwargs)
            if len(distances) == 1:
                result.update(selected_index=None, navigation_status="blocked")
            return result

        self.kernel.robot.base_navigate_by = preview
        r = await self.place(',mode="plan"', self.region(0.95))
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual([round(v, 3) for v in distances], [0.20, 0.24])
        self.assertAlmostEqual(r["result"]["approach"]["dx_m"], 0.95 - 0.24)
        self.assertFalse(self.motion(r))

    async def test_execute_releases_then_returns_directly_to_default_pose(self):
        r = await self.place()
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(
            [s["step"] for s in r["result"]["steps"]],
            ["reach", "release", "default_pose"],
        )
        self.assertFalse(r["result"]["placement_verified"])
        self.assertFalse(
            any(o["capability"] == "robot.base_move_by" for o in r["operations"])
        )
        self.assertEqual(
            {k: self.kernel.robot.pulses[k] for k in ("1", "2", "3", "4", "5")},
            {"1": 500, "2": 725, "3": 50, "4": 150, "5": 500},
        )
        self.assertEqual(
            self.kernel.robot.pulses["10"],
            (await self.kernel.robot.get_model())["gripper_open_pulse"],
        )

    async def test_unreachable_advances_once_without_releasing(self):
        self.fail_ik()
        r = await self.place(region=self.region(0.38))
        self.assertTrue(r["ok"], r.get("error"))
        self.assertTrue(r["result"]["needs_relocalization"])
        self.assertEqual(
            [o["capability"] for o in self.motion(r)], ["robot.base_move_by"]
        )
        move = self.motion(r)[0]["effective_parameters"]
        self.assertAlmostEqual(move["dx_m"], 0.08)
        self.assertEqual(move["odometry"], "none")

    async def test_plan_and_stationary_fail_without_moving(self):
        self.fail_ik()
        for extra, region in (
            (',mode="plan"', self.region(0.38)),
            (",adjust_base=False", self.region(0.38)),
        ):
            r = await self.place(extra, region)
            self.assertFalse(r["ok"])
            self.assertFalse(self.motion(r))

    async def test_read_failure_does_not_adjust_or_release(self):
        self.fail_ik("servo_timeout")
        r = await self.place(region=self.region(0.38))
        self.assertFalse(r["ok"])
        self.assertFalse(self.motion(r))

    async def test_too_small_and_wrong_frame_do_not_move(self):
        small = self.region()
        small["bounds_m"] = [[0.21, 0.23], [-0.01, 0.01], [0.02, 0.02]]
        plan = await self.place(',mode="plan",navigation=False', small)
        self.assertTrue(plan["ok"])
        self.assertFalse(self.motion(plan))
        self.assertEqual(plan["result"]["status"], "needs_relocalization")
        self.assertEqual(plan["result"]["reason"], "region_too_small")
        wrong = {**self.region(), "frame_id": "camera"}
        for region, code in ((small, "region_too_small"), (wrong, "target_frame")):
            r = await self.place(region=region)
            self.assertFalse(r["ok"])
            self.assertEqual(r["error"]["code"], code)
            self.assertFalse(self.motion(r))

    async def test_release_failure_prevents_return(self):
        async def fail(**kwargs):
            raise AgenticError("release_test", "Synthetic release failure")

        self.kernel.robot.gripper_set_opening = fail
        r = await self.place()
        self.assertFalse(r["ok"])
        self.assertEqual(
            sum(o["capability"] == "robot.joint_set_pulses" for o in r["operations"]), 1
        )

    async def test_carry_and_workspace_observation_leave_gripper_closed(self):
        r = await task(
            self.config,
            script="""async def main(sdk, apps):
    block=await apps.run("pick_block",target={"position_m":[.205,0.,.05],"frame_id":"mock_base"})
    plan=await apps.run("look_around",mode="plan",turning="arm",ranges=["near","middle"])
    view=await apps.run("look_around",mode="step",plan_id=plan["id"])
    finish=await apps.run("look_around",mode="finish",plan_id=plan["id"])
    return {"block":block,"view":view["last_view"]}
""",
        )
        self.assertTrue(r["ok"], r.get("error"))
        grasp = r["result"]["block"]
        self.assertEqual(
            [step["step"] for step in grasp["steps"]],
            ["open", "reach", "close", "lift", "carry"],
        )
        self.assertEqual(
            grasp["carry_pulses"], {"1": 500, "2": 725, "3": 50, "4": 150, "5": 500}
        )
        self.assertEqual(r["result"]["view"]["physical_pulses"]["1"], 500)
        self.assertEqual(
            self.kernel.robot.pulses,
            {
                **grasp["carry_pulses"],
                "10": (await self.kernel.robot.get_model())["gripper_closed_pulse"],
            },
        )
        self.assertTrue(
            all(
                "10" not in o["effective_parameters"]["pulses"]
                for o in r["operations"]
                if o["capability"] == "robot.joint_set_pulses"
            )
        )

    async def test_pick_supplies_size_without_changing_fixed_offset(self):
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    grasp=await apps.run("pick_block",target={"position_m":[.205,0.,.05],"size_m":[.04,.03,.03],"frame_id":"mock_base"},lift_m=0.04)\n    return await apps.run("place_block",region='
            + repr(self.region())
            + ',grasp=grasp,mode="plan")\n',
        )
        self.assertTrue(r["ok"], r.get("error"))
        p = r["result"]
        self.assertEqual(p["geometry_source"], "fixed_offset")
        self.assertAlmostEqual(p["estimated_block_size_m"], 0.04)
        self.assertEqual(p["ik_attempts"], 1)
        self.assertEqual(
            [
                o["capability"]
                for o in r["operations"]
                if o["app_call"] == "place_block" and "kinematics" in o["capability"]
            ],
            ["robot.arm_inverse_kinematics"],
        )
        for v, expected in zip(p["release"]["target_position_m"], [0.22, 0.0, 0.045]):
            self.assertAlmostEqual(v, expected)

    async def test_failed_pick_result_not_treated_as_held_block(self):
        r = await self.place(',grasp={"needs_relocalization":True}')
        self.assertFalse(r["ok"])
        self.assertFalse(self.motion(r))

    async def test_near_region_adjusts_backward_without_release(self):
        self.fail_ik()
        r = await self.place(region=self.region(0.13))
        self.assertTrue(r["ok"], r.get("error"))
        self.assertLess(self.motion(r)[0]["effective_parameters"]["dx_m"], 0)
        self.assertEqual(len(self.motion(r)), 1)

    async def test_fresh_positions_allow_repeated_forward_then_backward(self):
        self.fail_ik()
        for x, sign in ((0.45, 1), (0.30, 1), (0.14, -1)):
            r = await self.place(region=self.region(x))
            self.assertTrue(r["ok"], r.get("error"))
            self.assertTrue(r["result"]["needs_relocalization"])
            self.assertGreater(
                self.motion(r)[0]["effective_parameters"]["dx_m"] * sign, 0
            )

    async def test_pose_search_finds_noninitial_pitch(self):
        original = self.kernel.robot.arm_inverse_kinematics

        async def solve(position_m, pitch_deg):
            angles = pitch_deg if isinstance(pitch_deg, list) else [pitch_deg]
            if not any(abs(p - 30) < 0.01 for p in angles):
                raise AgenticError("ik_unreachable", "Only 30 degrees works")
            return await original(position_m, 30.0)

        self.kernel.robot.arm_inverse_kinematics = solve
        r = await self.place(',mode="plan"')
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["release"]["pitch_deg"], 30.0)

    async def test_other_interior_point_is_selected_when_center_unreachable(self):
        original = self.kernel.robot.arm_inverse_kinematics

        async def solve(position_m, pitch_deg):
            if position_m[0] > 0.20:
                raise AgenticError("ik_unreachable", "Center is unreachable")
            return await original(position_m, pitch_deg)

        self.kernel.robot.arm_inverse_kinematics = solve
        r = await self.place(',mode="plan"')
        self.assertTrue(r["ok"], r.get("error"))
        self.assertLess(r["result"]["surface_position_m"][0], 0.20)
        self.assertFalse(self.motion(r))

    async def test_fixed_offset_and_explicit_pitch_use_one_ik(self):
        config = self.root / "config/apps/place_block.toml"
        config.parent.mkdir(exist_ok=True)
        config.write_text(
            "held_center_offset_x_m = 0.01\nheld_center_offset_y_m = -0.01\nheld_center_offset_z_m = 0.002\n"
        )
        r = await self.place(",pitch_deg=35.")
        self.assertTrue(r["ok"], r.get("error"))
        calls = [
            o["effective_parameters"]
            for o in r["operations"]
            if o["capability"] == "robot.arm_inverse_kinematics"
        ]
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0]["pitch_deg"], [35.0])
        for v, expected in zip(calls[0]["position_m"], [0.21, 0.01, 0.038]):
            self.assertAlmostEqual(v, expected)
        self.assertNotIn(
            "robot.arm_forward_kinematics", [o["capability"] for o in r["operations"]]
        )

    async def test_fine_pitch_search_stops_at_first_solved_point(self):
        original = self.kernel.robot.arm_inverse_kinematics
        batches = []

        async def solve(position_m, pitch_deg):
            batches.append(pitch_deg)
            if 35 not in pitch_deg:
                raise AgenticError("ik_unreachable", "Try another angle")
            return await original(position_m, 35.0)

        self.kernel.robot.arm_inverse_kinematics = solve
        r = await self.place(',mode="plan"')
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["ik_attempts"], 2)
        self.assertEqual(len(batches), 2)
        self.assertFalse(set(batches[0]) & set(batches[1]))
        self.assertAlmostEqual(r["result"]["surface_position_m"][0], 0.22)
        self.assertFalse(self.motion(r))
