"""Default-pose App delegates exactly one joint command; adapter owns validation."""

import unittest
from unittest.mock import AsyncMock

from agentic.sdk.errors import AgenticError
from apps.default_pose.main import TARGET, run


class Context:
    def config(self):
        return {"duration_s": 4.0}


class DefaultPoseTests(unittest.IsolatedAsyncioTestCase):
    async def test_single_command_includes_gripper_and_default_pose_targets(self):
        sdk = AsyncMock()
        sdk.robot.joint_set_pulses.return_value = {"target_reached": True}
        self.assertEqual(await run(sdk, context=Context()), {"target_reached": True})
        sdk.robot.joint_set_pulses.assert_awaited_once_with(TARGET, duration_s=4.0)
        self.assertEqual(len(sdk.mock_calls), 1)
        self.assertEqual(
            TARGET, {"1": 500, "2": 725, "3": 50, "4": 150, "5": 500, "10": 500}
        )

    async def test_adapter_error_propagates_without_retry(self):
        sdk = AsyncMock()
        sdk.robot.joint_set_pulses.side_effect = AgenticError(
            "joint_limit", "device profile"
        )
        with self.assertRaises(AgenticError):
            await run(sdk, context=Context())
        self.assertEqual(sdk.robot.joint_set_pulses.await_count, 1)
