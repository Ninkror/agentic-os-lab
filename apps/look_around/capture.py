"""Capture one view and its pose, with no target recognition or approach planning."""

import time

from agentic.protocol.codec import to_data


async def capture(sdk, plan, label, pulses):
    view = {
        "view": label,
        "image": to_data(await sdk.robot.camera_capture()),
        "physical_pulses": pulses,
        "captured_at": time.time(),
    }
    view["arm_pose"] = to_data(
        await sdk.robot.arm_forward_kinematics(
            {k: v for k, v in pulses.items() if k != "10"}
        )
    )
    view["base_state"] = to_data(await sdk.robot.base_get_state())
    if plan["point_cloud"]:
        view["cloud"] = to_data(
            await sdk.robot.camera_capture_point_cloud(frame="base")
        )
    return view
