"""Set the fixed device default posture with one joint command."""

from agentic.app_support.posture import default_arm
from agentic.protocol.codec import to_data

TARGET = {**default_arm(), "10": 500}


async def run(sdk, context=None):
    duration = context.config()["duration_s"] or None if context else None
    return to_data(await sdk.robot.joint_set_pulses(dict(TARGET), duration_s=duration))
