"""Allocate relative viewing angles to arm yaw and/or chassis rotation."""

import math

from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def allocate(model, center, config, turning, angles):
    mapping = model.get("joint_angle_maps", {}).get("1")
    if not mapping:
        raise AgenticError("robot_model", "Observation needs joint 1 angle mapping")
    scale = mapping["deg_per_pulse"]
    if angles is None:
        width = config["yaw_delta_pulse"] * abs(scale)
        angles = [0.0, -width, width] if turning == "arm" else [0.0, 90.0, 180.0, 270.0]
    if (
        not isinstance(angles, list)
        or not angles
        or any(type(a) not in (int, float) or not math.isfinite(a) for a in angles)
    ):
        raise AgenticError(
            "arguments", "angles_deg must be a nonempty list of finite angles"
        )
    # Visit the center first even when a generated list starts at a negative angle.
    angles = [a for a in angles if a == 0.0] + [a for a in angles if a != 0.0]
    lo, hi = model["joint_pulse_limits"]["1"]
    origin = center["1"]
    comfortable = config["yaw_delta_pulse"]
    result = []
    for angle in angles:
        offset = round(angle / scale)
        if turning == "base":
            pulse = origin
        elif turning == "combined":
            pulse = min(
                hi, origin + comfortable, max(lo, origin - comfortable, origin + offset)
            )
        else:
            pulse = origin + offset
        if not lo <= pulse <= hi:
            raise AgenticError(
                "joint_limit",
                "Requested arm viewing angle is outside joint range",
                {"angle_deg": angle, "joint": "1", "pulse": pulse, "range": [lo, hi]},
            )
        arm_angle = (pulse - origin) * scale
        result.append(
            {
                "angle_deg": angle,
                "arm_yaw_deg": arm_angle,
                "base_yaw_deg": 0.0 if turning == "arm" else angle - arm_angle,
                "pulses": {**center, "1": pulse},
            }
        )
    return result


async def rotate_to(sdk, plan, degrees):
    state = to_data(await sdk.robot.base_get_state())
    initial = plan["initial_base_state"]
    if state["frame_id"] != initial["frame_id"]:
        raise AgenticError("base_frame", "Observation odometry frame changed")
    delta = wrap(initial["yaw_rad"] + math.radians(degrees) - state["yaw_rad"])
    tolerance = plan["model"]["base_control"]["values"]["default_angular_tolerance_rad"]
    if abs(delta) <= tolerance:
        return {"skipped": True, "state": state}
    return to_data(await sdk.robot.base_rotate_by(angle_rad=delta))


async def restore_base(sdk, plan):
    initial = plan["initial_base_state"]
    state = to_data(await sdk.robot.base_get_state())
    if state["frame_id"] != initial["frame_id"]:
        raise AgenticError("base_frame", "Observation odometry frame changed")
    x = initial["position_m"][0] - state["position_m"][0]
    y = initial["position_m"][1] - state["position_m"][1]
    yaw = state["yaw_rad"]
    tolerance = plan["model"]["base_control"]["values"]["default_position_tolerance_m"]
    movement = {"skipped": True}
    if math.hypot(x, y) > tolerance:
        movement = to_data(
            await sdk.robot.base_move_by(
                dx_m=math.cos(yaw) * x + math.sin(yaw) * y,
                dy_m=-math.sin(yaw) * x + math.cos(yaw) * y,
            )
        )
    rotation = await rotate_to(sdk, plan, 0.0)
    final = to_data(await sdk.robot.base_get_state())
    return {
        "translation": movement,
        "rotation": rotation,
        "final_state": final,
        "position_error_m": math.dist(
            initial["position_m"][:2], final["position_m"][:2]
        ),
        "yaw_error_rad": wrap(initial["yaw_rad"] - final["yaw_rad"]),
        "physical_pose_verified": False,
    }
