import math
import unittest
from types import SimpleNamespace

from agentic.app_support.observations import reframe
from agentic.execution.policy import validate
from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from tests import test_observe_search_apps as fixtures


class SeparationTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def test_both_locators_reuse_one_capture(self):
        report = await task(
            self.config,
            script="""async def main(sdk, apps):
    view = await apps.run("look_around", mode="inspect")
    block = await apps.run("locate_block", observation=view)
    region = await apps.run("locate_region", observation=view["last_view"])
    return {"block":block,"region":region}
""",
        )
        self.assertTrue(report["ok"], report.get("error"))
        self.assertTrue(report["result"]["block"]["found"])
        self.assertTrue(report["result"]["region"]["found"])
        for capability in ("robot.camera_capture", "robot.camera_capture_point_cloud"):
            self.assertEqual(
                sum(o["capability"] == capability for o in report["operations"]), 1
            )
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in report["operations"])
        )

    async def test_missing_cloud_never_silently_recaptures(self):
        report = await task(
            self.config,
            script="""async def main(sdk, apps):
    return await apps.run("locate_block", observation={"image":{}})
""",
        )
        self.assertFalse(report["ok"])
        self.assertEqual(report["error"]["code"], "observation")
        self.assertFalse(report["operations"])

    async def test_policy_math_computes_without_robot_operations(self):
        report = await task(
            self.config,
            script="""async def main(sdk, apps):
    angle = math.atan2(1, 0)
    return [math.sin(angle),math.cos(angle),math.hypot(3,4),math.sqrt(9),math.pi]
""",
        )
        self.assertTrue(report["ok"], report.get("error"))
        self.assertEqual(report["result"][2:4], [5, 3])
        self.assertAlmostEqual(report["result"][0], 1)
        self.assertFalse(report["operations"])

    def test_math_has_no_arbitrary_import_or_rebinding(self):
        for body in (
            "return math.__dict__",
            "return math.factorial(3)",
            "math = 1\n    return math",
            "import math\n    return 1",
        ):
            with self.subTest(body=body), self.assertRaises(AgenticError):
                validate("async def main(sdk, apps):\n    " + body + "\n")


class CoordinateTests(unittest.IsolatedAsyncioTestCase):
    async def test_recorded_view_with_frame_offset_translation_and_rotation(self):
        # arm frame -> chassis: +90 deg, then (+.1,-.2); inverse for return.
        async def project(points, source, target):
            if source == "arm":
                return {"points_xy_m": [[-p[1] + 0.1, p[0] - 0.2] for p in points]}
            return {"points_xy_m": [[p[1] + 0.2, 0.1 - p[0]] for p in points]}

        sdk = SimpleNamespace(robot=SimpleNamespace(frame_project_xy=project))
        model = {"base_frame": "arm", "chassis_frame": "body"}
        old = {
            "frame_id": "odom",
            "child_frame_id": "body",
            "position_m": [1, 2, 0],
            "yaw_rad": math.pi / 2,
        }
        now = {**old, "position_m": [0.5, 2.1, 0], "yaw_rad": 0}
        target = {
            "position_m": [0.3, 0.1, 0.04],
            "bounds_m": [[0.28, 0.32], [0.08, 0.12], [0.03, 0.05]],
        }
        objects, reference = await reframe(sdk, [target], "arm", old, model, now)
        # (.3,.1) -> chassis(0,.1) -> world(.9,2) -> current(.4,-.1) -> arm(.1,-.3).
        self.assertAlmostEqual(objects[0]["position_m"][0], 0.1)
        self.assertAlmostEqual(objects[0]["position_m"][1], -0.3)
        self.assertEqual(objects[0]["position_m"][2], 0.04)
        for size in objects[0]["size_m"][:2]:
            self.assertAlmostEqual(size, 0.04)
        self.assertEqual(reference, now)
        self.assertEqual(target["position_m"], [0.3, 0.1, 0.04])
