"""Yellow connectivity and read-only App integration; synthetic data only."""

import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from apps.locate_region.main import detect
from tests import test_observe_search_apps as fixtures


class RegionGeometryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "points.bin"
        self.context = NS(artifact=lambda path: Path(path))
        self.settings = {
            "hue_min_deg": 35.0,
            "hue_max_deg": 80.0,
            "min_saturation": 0.35,
            "min_value": 0.2,
            "voxel_m": 0.015,
            "minimum_points": 30,
        }

    def grid(self, x=0.5, y=-0.2, z=-0.15, nx=41, ny=26, color=(245, 235, 10)):
        return [
            (x + i * 0.01, y + j * 0.01, z, *color)
            for i in range(nx)
            for j in range(ny)
        ]

    def run_detect(self, points):
        self.path.write_bytes(b"".join(struct.pack("<fffBBB", *p) for p in points))
        return detect(
            {
                "points_path": str(self.path),
                "point_count": len(points),
                "format": "xyzrgb_f32_u8_le",
            },
            self.context,
            self.settings,
        )

    def test_large_flat_region_outside_arm_workspace_is_not_filtered_as_a_block(self):
        regions, count = self.run_detect(self.grid())
        self.assertEqual(len(regions), 1)
        self.assertEqual(count, 1066)
        self.assertAlmostEqual(regions[0]["position_m"][0], 0.7, places=5)
        self.assertAlmostEqual(regions[0]["position_m"][1], -0.075, places=5)
        self.assertAlmostEqual(regions[0]["bounds_m"][0][0], 0.5, places=5)
        self.assertAlmostEqual(regions[0]["bounds_m"][0][1], 0.9, places=5)
        self.assertAlmostEqual(regions[0]["size_m"][0], 0.4, places=5)
        self.assertLess(regions[0]["position_m"][2], 0.0)

    def test_white_and_other_colors_do_not_join_yellow_region(self):
        yellow = self.grid(nx=8, ny=8)
        regions, count = self.run_detect(
            yellow
            + self.grid(color=(240, 240, 240))
            + self.grid(color=(220, 20, 20))
            + self.grid(color=(20, 220, 20))
        )
        self.assertEqual(count, 64)
        self.assertEqual(len(regions), 1)
        self.assertEqual(regions[0]["points"], 64)

    def test_separated_regions_are_sorted_largest_first(self):
        regions, count = self.run_detect(
            self.grid(nx=8, ny=8) + self.grid(x=1.2, nx=10, ny=10)
        )
        self.assertEqual(len(regions), 2)
        self.assertEqual([r["points"] for r in regions], [100, 64])
        self.assertEqual(count, 164)

    def test_no_yellow_is_an_empty_result(self):
        self.assertEqual(self.run_detect(self.grid(color=(230, 230, 230))), ([], 0))

    def test_invalid_depth_does_not_create_a_region(self):
        regions, count = self.run_detect(
            [(float("nan"), 0.0, 0.0, 255, 255, 0)] + self.grid(nx=8, ny=8)
        )
        self.assertEqual(count, 64)
        self.assertEqual(len(regions), 1)

    def test_truncated_cloud_is_a_data_error_not_not_found(self):
        self.path.write_bytes(b"bad")
        with self.assertRaises(AgenticError) as raised:
            detect(
                {
                    "points_path": str(self.path),
                    "point_count": 1,
                    "format": "xyzrgb_f32_u8_le",
                },
                self.context,
                self.settings,
            )
        self.assertEqual(raised.exception.code, "cloud_format")


class LocateRegionTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def locate(self, params=""):
        return await task(
            self.config,
            script='async def main(sdk, apps):\n    return await apps.run("locate_region"'
            + params
            + ")\n",
        )

    def views(self, fragment_x=0.45):
        def view(key, x, y, n, m, pose=False):
            path = self.root / "var/data" / (key + ".bin")
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(
                b"".join(
                    struct.pack(
                        "<fffBBB", x + i * 0.01, y + j * 0.01, 0.02, 245, 235, 10
                    )
                    for i in range(n)
                    for j in range(m)
                )
            )
            data = {
                "cloud": dict(
                    points_path=str(path),
                    point_count=n * m,
                    format="xyzrgb_f32_u8_le",
                    frame_id="mock_base",
                    acquired_at=1.0,
                    simulated=True,
                )
            }
            if pose:
                data["base_state"] = dict(
                    frame_id="mock_odom",
                    child_frame_id="mock_base",
                    position_m=[0.0, 0.0, 0.0],
                    yaw_rad=0.0,
                )
            return data

        return (
            view("full", 0.28, -0.89, 31, 29, True),
            view("fragment", fragment_x, -0.75, 6, 6),
            view("empty", 0.0, 0.0, 0, 0),
        )

    def scene(self, ground):
        view = self.views()[0]
        points = [
            (2.6 + i * 0.01, 0.5 + j * 0.01, 1.149)
            for i in range(31)
            for j in range(30)
        ]
        if ground:
            points.extend(
                (1.63 + i * 0.004, 0.22 + j * 0.005, 0.0)
                for i in range(11)
                for j in range(12)
            )
        Path(view["cloud"]["points_path"]).write_bytes(
            b"".join(struct.pack("<fffBBB", *p, 245, 235, 10) for p in points)
        )
        view["cloud"]["point_count"] = len(points)
        return view

    async def test_ground_fragment_beats_larger_background_and_guides_approach_only(
        self,
    ):
        view = self.scene(True)
        r = await task(
            self.config,
            script=f"""async def main(sdk, apps):
    loc=await apps.run("locate_region",observation={view!r})
    saved=await apps.run("locate_region",mode="recall")
    plan=await apps.run("place_block",mode="plan",region=saved)
    return [loc["point_count"],saved,plan]
""",
        )
        self.assertTrue(r["ok"], r.get("error"))
        count, saved, plan = r["result"]
        self.assertEqual(count, 132)
        self.assertAlmostEqual(saved["position_m"][0], 1.65, places=5)
        self.assertEqual(plan["status"], "needs_approach")
        self.assertEqual(plan["reason"], "partial_region")
        self.assertTrue(plan["needs_relocalization"])
        self.assertEqual(plan["ik_attempts"], 1)
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    async def test_high_background_not_saved_and_sensor_depth_is_not_height(self):
        view = self.scene(False)
        r = await task(
            self.config,
            script=f"""async def main(sdk, apps):
    loc=await apps.run("locate_region",observation={view!r})
    saved=await apps.run("locate_region",mode="recall")
    return [loc["found"],saved["found"]]
""",
        )
        self.assertEqual(r["result"], [False, False])
        view.pop("base_state")
        view["cloud"]["frame_id"] = "mock_camera"
        sensor = await self.locate(",observation=" + repr(view))
        self.assertTrue(sensor["result"]["found"])

    async def test_overwriting_script_variable_preserves_reference_for_approach(self):
        full, fragment, empty = self.views()
        for other in (fragment, empty):
            r = await task(
                self.config,
                script=f"""async def main(sdk, apps):
    loc=await apps.run("locate_region",observation={full!r})
    loc=None
    loc=await apps.run("locate_region",observation={other!r})
    plan=await apps.run("place_block",mode="plan",region=loc,navigation=False)
    saved=await apps.run("locate_region",mode="recall")
    return [loc["found"],saved,plan]
""",
            )
            self.assertTrue(r["ok"], r.get("error"))
            found, saved, plan = r["result"]
            self.assertEqual(found, other is fragment)
            self.assertAlmostEqual(saved["size_m"][0], 0.30, places=5)
            self.assertEqual(plan["status"], "needs_approach")
            self.assertEqual(plan["region_source"], "reference")
            self.assertAlmostEqual(plan["approach"]["dy_m"], -0.75, places=5)
            self.assertFalse(
                any(o["capability"] in fixtures.MOTION for o in r["operations"])
            )
        fresh = await self.locate(',mode="recall"')
        self.assertFalse(fresh["result"]["found"])
        self.assertEqual(fresh["operations"], [])

    async def test_disjoint_fragment_does_not_redirect_to_another_region(self):
        full, fragment, _ = self.views(1.2)
        r = await task(
            self.config,
            script=f"""async def main(sdk, apps):
    old=await apps.run("locate_region",observation={full!r})
    current=await apps.run("locate_region",observation={fragment!r})
    return await apps.run("place_block",region=current,mode="plan",navigation=False)
""",
        )
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["status"], "needs_relocalization")
        self.assertIsNone(r["result"]["approach"])

    async def test_recall_is_not_fresh_release_authorization(self):
        full, _, _ = self.views()
        r = await task(
            self.config,
            script=f"""async def main(sdk, apps):
    old=await apps.run("locate_region",observation={full!r})
    recalled=await apps.run("locate_region",mode="recall")
    return await apps.run("place_block",region=recalled["target"])
""",
        )
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "arguments")
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    async def test_default_returns_yellow_position_and_bounds_with_only_capture_calls(
        self,
    ):
        before = dict(self.kernel.robot.pulses)
        r = await self.locate()
        self.assertTrue(r["ok"], r.get("error"))
        found = r["result"]
        self.assertTrue(found["found"])
        self.assertEqual(found["frame_id"], "mock_base")
        self.assertEqual(found["unit"], "m")
        self.assertAlmostEqual(found["position_m"][0], 0.28, places=5)
        self.assertEqual(len(found["bounds_m"]), 3)
        self.assertEqual(found["region_count"], 1)
        self.assertEqual(found["regions"][0]["bounds_m"], found["bounds_m"])
        self.assertEqual(
            [o["capability"] for o in r["operations"]],
            ["robot.camera_capture", "robot.camera_capture_point_cloud"],
        )
        self.assertEqual(before, self.kernel.robot.pulses)
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )

    async def test_sensor_coordinates_are_labeled_correctly(self):
        r = await self.locate(',frame="sensor"')
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["frame_id"], "mock_camera")

    async def test_no_matching_region_returns_false_and_null_position(self):
        original = self.kernel.robot.camera_capture_point_cloud

        async def no_yellow(frame="sensor"):
            cloud = await original(frame)
            path = Path(cloud["points_path"])
            values = []
            for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", path.read_bytes()):
                values.append(struct.pack("<fffBBB", x, y, z, 240, 240, 240))
            path.write_bytes(b"".join(values))
            return cloud

        self.kernel.robot.camera_capture_point_cloud = no_yellow
        r = await self.locate()
        self.assertTrue(r["ok"], r.get("error"))
        self.assertFalse(r["result"]["found"])
        self.assertIsNone(r["result"]["position_m"])
        self.assertIsNone(r["result"]["bounds_m"])
        self.assertEqual(r["result"]["regions"], [])

    async def test_unsupported_color_fails_before_any_sdk_call(self):
        r = await self.locate(',color="red"')
        self.assertFalse(r["ok"])
        self.assertEqual(r["operations"], [])

    async def test_camera_failure_is_not_reported_as_region_absent(self):
        async def fail():
            raise AgenticError("camera_timeout", "Synthetic missing camera")

        self.kernel.robot.camera_capture = fail
        r = await self.locate()
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "camera_timeout")

    async def test_zero_connectivity_spacing_is_rejected_before_capture(self):
        p = self.root / "config/apps/locate_region.toml"
        p.parent.mkdir(exist_ok=True)
        p.write_text("voxel_m = 0.0\n")
        r = await self.locate()
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "app_configuration")
        self.assertEqual(r["operations"], [])
