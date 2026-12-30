import time
import unittest

from agentic.adapters.base_motion import check_reference
from agentic.adapters.planar_frames import configured_projection
from agentic.execution.runtime import task
from agentic.sdk.errors import AgenticError
from tests import test_observe_search_apps as fixtures
from tests.test_observation_targets import SearchTests


class ObserveCompositionTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown
    world_scene = SearchTests.world_scene

    async def test_external_script_composes_observe_locate_move_and_pick(self):
        self.world_scene()
        r = await task(
            self.config,
            script=(fixtures.SOURCE / "examples/observe_approach_pick.py").read_text(),
        )
        self.assertTrue(r["ok"], r.get("error"))
        self.assertEqual(r["result"]["status"], "sequence_completed")
        self.assertEqual(
            sum(o["capability"] == "robot.base_navigate_by" for o in r["operations"]), 1
        )
        self.assertEqual(
            {o["app_call"] for o in r["operations"] if o.get("app_call")},
            {"look_around", "locate_block", "locate_region", "pick_block"},
        )

    async def test_locate_reuses_observer_cloud_without_fresh_capture(self):
        r = await task(
            self.config,
            script='async def main(sdk, apps):\n    scan=await apps.run("look_around",mode="inspect")\n    return await apps.run("locate_block",observation=scan)\n',
        )
        self.assertTrue(r["ok"], r.get("error"))
        self.assertTrue(r["result"]["found"])
        self.assertEqual(
            sum(o["capability"] == "robot.camera_capture" for o in r["operations"]), 1
        )

    async def test_failed_gripper_does_not_continue_to_lift(self):
        async def fail(**params):
            raise AgenticError("test_pick_failure", "Synthetic grasp failure")

        self.kernel.robot.gripper_set_opening = fail
        r = await task(
            self.config,
            script=(fixtures.SOURCE / "examples/observe_approach_pick.py").read_text(),
        )
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "test_pick_failure")


class FrameAndReferenceTests(unittest.TestCase):
    def test_planar_inverse_preserves_xy_and_does_not_claim_z(self):
        config = {
            "planar_transforms": [
                dict(
                    source_frame="arm",
                    target_frame="base",
                    x_m=0.046,
                    y_m=0.001,
                    yaw_rad=0.3,
                    provenance="vendor_model",
                )
            ]
        }
        out, source = configured_projection(config, [[0.5, 0.2, -0.05]], "arm", "base")
        back, _ = configured_projection(config, [[*out[0], 999]], "base", "arm")
        self.assertEqual(source, "vendor_model")
        self.assertEqual(len(out[0]), 2)
        self.assertAlmostEqual(back[0][0], 0.5)
        self.assertAlmostEqual(back[0][1], 0.2)

    def test_expired_or_different_frame_reference_is_rejected(self):
        now = time.time()
        ref = dict(
            frame_id="odom",
            position_m=[0, 0, 0],
            yaw_rad=0,
            acquired_at=now - 20,
            expires_at=now - 1,
            position_tolerance_m=0.02,
            yaw_tolerance_rad=0.05,
        )
        with self.assertRaises(AgenticError):
            check_reference(ref, dict(frame_id="odom", x=0, y=0, yaw=0), now)


if __name__ == "__main__":
    unittest.main()
