import struct
import unittest

from agentic.app_support.observations import rotate as rotate_xy
from agentic.execution.runtime import task
from tests import test_observe_search_apps as fixtures


class SearchTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    def world_scene(self, hidden_captures=0):
        original = self.kernel.robot.camera_capture_point_cloud
        count = 0

        async def capture(frame="sensor"):
            nonlocal count
            cloud = await original(frame)
            count += 1
            path = fixtures.Path(cloud["points_path"])
            values = []
            bx, by, yaw = getattr(self.kernel.robot, "_base_pose", (0.0, 0.0, 0.0))
            for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", path.read_bytes()):
                if r > 200 and g < 50 and b < 50:
                    x, y = rotate_xy([x + 0.30 - bx, y + 0.40 - by], -yaw)
                    if count <= hidden_captures:
                        r = g = b = 0
                values.append(struct.pack("<fffBBB", x, y, z, r, g, b))
            path.write_bytes(b"".join(values))
            return cloud

        self.kernel.robot.camera_capture_point_cloud = capture

    async def run_source(self, source):
        r = await task(self.config, script=source)
        self.assertTrue(r["ok"], r.get("error"))
        return r

    async def test_multirange_plan_is_read_only_and_groups_elevations_by_heading(self):
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("look_around",mode="plan",turning="combined",ranges=["middle","far"],angles_deg=[0,90])\n'
        )
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )
        self.assertEqual(
            [s["range"] for s in r["result"]["steps"][:-1]],
            ["middle", "far", "middle", "far"],
        )

    async def test_preset_plan_uses_configured_pulses_without_ik_or_fk(self):
        p = self.root / "config/apps/look_around.toml"
        p.parent.mkdir(exist_ok=True)
        p.write_text("far_joint4_pulse = 650\n")
        r = await self.run_source(
            'async def main(sdk, apps):\n    return await apps.run("look_around",mode="plan",ranges=["near","middle","far"],angles_deg=[0])\n'
        )
        self.assertEqual(r["result"]["steps"][2]["pulses"]["4"], 650)
        self.assertEqual(
            [o["capability"] for o in r["operations"]],
            ["robot.get_model", "robot.joint_get_state"],
        )

    async def test_rotating_observations_are_localized_by_separate_app(self):
        self.world_scene()
        self.kernel.robot._base_pose = (0.1, -0.2, 0.45)
        r = await self.run_source(
            'async def main(sdk, apps):\n    scan=await apps.run("look_around",turning="combined",ranges=["middle","far"],angles_deg=[0,90,-90],restore=False)\n    return await apps.run("locate_block",observation=scan)\n'
        )
        self.assertEqual(len(r["result"]["blocks"]), 1)
        self.assertEqual(len(r["result"]["target"]["observations"]), 6)
        self.assertTrue(r["result"]["found"])

    async def test_no_target_expands_then_moves_and_grasps(self):
        self.world_scene(hidden_captures=3)
        r = await self.run_source(
            (fixtures.SOURCE / "examples/search_approach_pick.py").read_text()
        )
        self.assertEqual(r["result"]["status"], "sequence_completed")
        self.assertTrue(r["result"]["grasp"]["motion_executed"])
        self.assertEqual(
            sum(o["capability"] == "robot.base_navigate_by" for o in r["operations"]), 1
        )

    async def test_empty_searches_stop_without_gripper_commands(self):
        self.world_scene(hidden_captures=100)
        r = await self.run_source(
            (fixtures.SOURCE / "examples/search_approach_pick.py").read_text()
        )
        self.assertEqual(r["result"]["status"], "block_not_found")
        self.assertFalse(
            any(o["capability"] == "robot.gripper_set_opening" for o in r["operations"])
        )

    async def test_dual_search_keeps_first_yellow_view_and_stops_on_red(self):
        self.world_scene(hidden_captures=2)
        r = await self.run_source(
            (fixtures.SOURCE / "examples/search_approach_pick.py").read_text()
        )
        result = r["result"]
        self.assertEqual(result["status"], "sequence_completed")
        self.assertEqual(len(result["observation"]["views"]), 3)
        self.assertTrue(result["yellow_region"]["found"])
        first = result["observation"]["views"][0]
        self.assertEqual(
            result["yellow_region_observation"]["cloud"]["points_path"],
            first["cloud"]["points_path"],
        )
        self.assertEqual(
            result["yellow_region"]["cloud"]["points_path"],
            first["cloud"]["points_path"],
        )
        self.assertEqual(
            sum(
                o["capability"] == "robot.camera_capture_point_cloud"
                for o in r["operations"]
            ),
            5,
        )
        state = await self.kernel.robot.base_get_state()
        self.assertAlmostEqual(
            result["yellow_region"]["base_state"]["position_m"][0],
            state["position_m"][0],
        )
        self.assertAlmostEqual(
            result["yellow_region"]["base_state"]["yaw_rad"], state["yaw_rad"]
        )

    async def test_missing_yellow_does_not_delay_or_prevent_grasp(self):
        self.world_scene()
        original = self.kernel.robot.camera_capture_point_cloud

        async def without_yellow(frame="sensor"):
            cloud = await original(frame)
            path = fixtures.Path(cloud["points_path"])
            values = []
            for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", path.read_bytes()):
                if r > 150 and g > 100 and b < 100:
                    r = g = b = 0
                values.append(struct.pack("<fffBBB", x, y, z, r, g, b))
            path.write_bytes(b"".join(values))
            return cloud

        self.kernel.robot.camera_capture_point_cloud = without_yellow
        r = await self.run_source(
            (fixtures.SOURCE / "examples/search_approach_pick.py").read_text()
        )
        result = r["result"]
        self.assertEqual(result["status"], "sequence_completed")
        self.assertTrue(result["grasp"]["motion_executed"])
        self.assertEqual(len(result["observation"]["views"]), 1)
        self.assertFalse(result["yellow_region"]["found"])
        self.assertIsNone(result["yellow_region_observation"])
        self.assertEqual(
            sum(
                o["capability"] == "robot.camera_capture_point_cloud"
                for o in r["operations"]
            ),
            3,
        )

    async def test_capture_failure_does_not_expand_search(self):
        from agentic.sdk.errors import AgenticError

        async def fail(**params):
            raise AgenticError("camera_test", "Synthetic camera failure")

        self.kernel.robot.camera_capture_point_cloud = fail
        r = await task(
            self.config,
            script=(fixtures.SOURCE / "examples/search_approach_pick.py").read_text(),
        )
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "camera_test")
        self.assertFalse(
            any(o["capability"] == "robot.base_rotate_by" for o in r["operations"])
        )
