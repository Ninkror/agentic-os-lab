import unittest

from agentic.execution.runtime import task
from tests import test_observe_search_apps as fixtures


class HandoffTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = fixtures.NewAppsTests.asyncSetUp
    asyncTearDown = fixtures.NewAppsTests.asyncTearDown

    async def run_policy(self, source):
        r = await task(self.config, script=source)
        self.assertTrue(r["ok"], r.get("error"))
        return r

    async def test_found_then_finish_restores_without_further_capture(self):
        before = dict(self.kernel.robot.pulses)
        r = await self.run_policy(
            'async def main(sdk, apps):\n    scan=await apps.run("look_around",mode="plan")\n    scan=await apps.run("look_around",mode="step",plan_id=scan["id"])\n    located=await apps.run("locate_block",observation=scan["last_view"])\n    if located["found"]:\n        scan=await apps.run("look_around",mode="finish",plan_id=scan["id"])\n    return {"scan":scan,"located":located}\n'
        )
        self.assertTrue(r["result"]["located"]["found"])
        self.assertTrue(r["result"]["scan"]["restored"])
        self.assertEqual(len(r["result"]["scan"]["views"]), 1)
        self.assertEqual(r["result"]["scan"]["skipped_views"], 8)
        self.assertEqual(
            sum(o["capability"] == "robot.camera_capture" for o in r["operations"]), 1
        )
        self.assertEqual(self.kernel.robot.pulses, before)

    async def test_region_can_stop_same_observer(self):
        r = await self.run_policy(
            'async def main(sdk, apps):\n    scan=await apps.run("look_around",mode="plan",ranges=["middle","far"])\n    scan=await apps.run("look_around",mode="step",plan_id=scan["id"])\n    region=await apps.run("locate_region",observation=scan["last_view"])\n    if region["found"]:\n        scan=await apps.run("look_around",mode="finish",plan_id=scan["id"])\n    return scan\n'
        )
        self.assertEqual(len(r["result"]["views"]), 1)
        self.assertTrue(r["result"]["stopped_early"])

    async def test_observer_has_no_detection_or_approach_fields(self):
        r = await self.run_policy(
            'async def main(sdk, apps):\n    return await apps.run("look_around",mode="inspect")\n'
        )
        self.assertEqual(r["result"]["ranges"], ["current"])
        self.assertEqual(len(r["result"]["views"]), 1)
        self.assertFalse(
            any(o["capability"] in fixtures.MOTION for o in r["operations"])
        )
        self.assertNotIn("target", r["result"])
        self.assertNotIn("approach", r["result"])
        self.assertNotIn("objects", r["result"]["views"][0])

    async def test_pick_never_captures_or_chooses_observation_pose(self):
        r = await self.run_policy(
            'async def main(sdk, apps):\n    located=await apps.run("locate_block")\n    return await apps.run("pick_block",target=located["target"],lift_m=0.0)\n'
        )
        pick = [o for o in r["operations"] if o.get("app_call") == "pick_block"]
        self.assertFalse(
            any(
                o["capability"]
                in ("robot.camera_capture", "robot.camera_capture_point_cloud")
                for o in pick
            )
        )
        self.assertEqual(
            [s["step"] for s in r["result"]["steps"]], ["open", "reach", "close"]
        )

    async def test_absolute_views_use_no_stale_pulse_reference(self):
        original = self.kernel.robot.joint_set_pulses

        async def move(pulses, **params):
            self.assertIsNone(params.get("expected_pulses"))
            return await original(pulses=pulses, **params)

        self.kernel.robot.joint_set_pulses = move
        await self.run_policy(
            'async def main(sdk, apps):\n    return await apps.run("look_around")\n'
        )
