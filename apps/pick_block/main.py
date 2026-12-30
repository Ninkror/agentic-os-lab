"""Grasp a supplied localized block. No capture or object recognition."""

import math

from agentic.app_support.observations import project, reframe, relative_base_target
from agentic.app_support.posture import default_arm
from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError


def grasp_angles(settings, pitch_deg):
    count = max(
        0,
        math.floor(
            (settings["pitch_max_deg"] - settings["pitch_min_deg"])
            / settings["pitch_step_deg"]
        ),
    )
    angles = [
        settings["pitch_min_deg"] + i * settings["pitch_step_deg"]
        for i in range(count + 1)
    ]
    if angles[-1] != settings["pitch_max_deg"]:
        angles.append(settings["pitch_max_deg"])
    if pitch_deg is not None:
        angles = [pitch_deg]
    return angles


async def solve_grasp(sdk, position, settings, pitch_deg, angles, tested_angles):
    try:
        return to_data(await sdk.robot.arm_inverse_kinematics(position, angles))
    except AgenticError as error:
        if pitch_deg is not None or error.code not in (
            "ik_unreachable",
            "ik_tolerance",
        ):
            raise
    step = settings["pitch_step_deg"] / 3
    fine = [
        settings["pitch_min_deg"] + i * step
        for i in range(
            math.floor((settings["pitch_max_deg"] - settings["pitch_min_deg"]) / step)
            + 1
        )
    ]
    fine = [
        angle for angle in fine if not any(abs(angle - old) < 1e-6 for old in angles)
    ]
    if not fine:
        raise AgenticError("ik_unreachable", "No remaining grasp pitches")
    tested_angles.extend(angle for angle in fine if angle not in tested_angles)
    return to_data(await sdk.robot.arm_inverse_kinematics(position, fine))


async def preview_parking(sdk, target, model, parking, z, disc):
    candidates = []
    goals = []
    for degrees in (0.0, 30.0, -30.0, 45.0, -45.0, 60.0, -60.0, 75.0, -75.0):
        _, pose = await relative_base_target(
            sdk,
            target,
            [parking, 0.0, z],
            model,
            heading_offset_rad=math.radians(degrees),
        )
        candidates.append(pose)
        # Only navigate to parking. The next observation determines any base correction.
        goals.append(
            dict(
                dx_m=pose["dx_m"],
                dy_m=pose["dy_m"],
                yaw_rad=pose["yaw_rad"],
                keepout=disc,
            )
        )
    preview = to_data(
        await sdk.robot.base_navigate_by(mode="plan", goal_candidates=goals)
    )
    return candidates, goals, preview


async def recover_grasp(
    sdk, context, target, lift_m, pitch_deg, error, mode, navigation, adjustable
):
    settings = context.config()
    limit = settings["base_adjust_m"]
    detail = error.details or {}
    if error.code != "grasp_unreachable":
        raise error
    x, y, _ = detail["block_position_m"]
    dx = x - settings["base_adjust_target_x_m"]
    dy = y if abs(y) > settings["base_center_tolerance_m"] else 0.0
    nearby = (
        0 < x <= settings["approach_x_m"] + (2 if navigation else 1) * limit
        and abs(y) <= limit
    )
    if (
        adjustable
        and detail["phase"] == "grasp"
        and (abs(dx) > 1e-6 or dy)
        and (mode == "execute" or nearby)
    ):
        return await adjust(sdk, mode, dx, dy, limit)
    if mode == "plan":
        return await suggest_approach(
            sdk, context, target, lift_m, pitch_deg, error, navigation
        )
    raise error


async def execute_grasp(sdk, plan, settings):
    steps = []

    async def record(name, call):
        result = to_data(await call)
        steps.append({"step": name, "result": result})
        return result

    await record(
        "open",
        sdk.robot.gripper_set_opening(
            1.0, duration_s=settings["gripper_duration_s"] or None
        ),
    )
    grasp = plan["grasp"]
    await record(
        "reach",
        sdk.robot.joint_set_pulses(
            grasp["pulses"],
            duration_s=settings["arm_duration_s"] or None,
            expected_pulses={
                k: v for k, v in grasp["initial_pulses"].items() if k in grasp["pulses"]
            },
        ),
    )
    closed = await record(
        "close",
        sdk.robot.gripper_set_opening(
            0.0, duration_s=settings["gripper_duration_s"] or None
        ),
    )
    previous = closed
    for name, pulses in (
        ("lift", plan["lift"] and plan["lift"]["pulses"]),
        ("carry", plan["carry_pulses"]),
    ):
        if pulses:
            arm = {k: v for k, v in pulses.items() if k != "10"}
            expected = {k: previous["physical_pulses"][k] for k in arm}
            previous = await record(
                name,
                sdk.robot.joint_set_pulses(
                    arm,
                    duration_s=settings["arm_duration_s"] or None,
                    expected_pulses=expected,
                ),
            )
    return {
        **plan,
        "status": "grip_sequence_completed",
        "needs_relocalization": False,
        "base_adjusted": False,
        "motion_executed": True,
        "steps": steps,
        "lifted": bool(plan["lift"]),
    }


async def prepare(sdk, context, block, lift_m, pitch_deg):
    settings = context.config()
    model = to_data(await sdk.robot.get_model())
    if (
        not isinstance(block, dict)
        or not isinstance(block.get("position_m"), list)
        or len(block["position_m"]) != 3
        or any(
            type(v) not in (int, float) or not math.isfinite(v)
            for v in block["position_m"]
        )
    ):
        raise AgenticError(
            "arguments",
            "target must contain a finite position_m and frame_id from locate_block",
        )
    if block.get("frame_id") != model["base_frame"]:
        raise AgenticError("target_frame", "pick_block requires a base-frame target")
    converted, _ = await reframe(
        sdk, [block], block["frame_id"], block.get("base_state"), model
    )
    block = converted[0]
    angles = grasp_angles(settings, pitch_deg)
    tested_angles = list(angles)
    position = [
        v + settings["grasp_offset_" + axis + "_m"]
        for axis, v in zip("xyz", block["position_m"])
    ]
    position[2] -= settings["grasp_depth_m"]
    phase = "grasp"
    try:
        grasp = await solve_grasp(
            sdk, position, settings, pitch_deg, angles, tested_angles
        )
        lift = None
        if lift_m:
            phase = "lift"
            lift = await solve_grasp(
                sdk,
                [*position[:2], position[2] + lift_m],
                settings,
                pitch_deg,
                angles,
                tested_angles,
            )
        return {
            "target": block,
            "settings": settings,
            "target_position_m": position,
            "grasp": grasp,
            "lift": lift,
            "lift_m": lift_m,
            "pitch_candidates_deg": tested_angles,
            "simulated": model["simulated"],
            "collision_checked": False,
            "grasp_verified": False,
        }
    except AgenticError as error:
        if error.code not in ("ik_unreachable", "ik_tolerance", "workspace"):
            raise
        raise AgenticError(
            "grasp_unreachable",
            "Supplied block has no reachable grasp/lift pose",
            {
                "phase": phase,
                "position_m": position,
                "block_position_m": block["position_m"],
                "error": error.to_dict(),
            },
        ) from None


async def adjust(sdk, mode, dx, dy, limit):
    # Keep the original travel budget for the entire translation, including diagonals.
    scale = min(1.0, limit / math.hypot(dx, dy))
    dx, dy = dx * scale, dy * scale
    correction = dict(
        adjustment_m=dx,
        adjustment_y_m=dy,
        needs_relocalization=True,
        grasp_verified=False,
    )
    if mode == "plan":
        return dict(
            status="prepared",
            next_action="base_adjustment",
            reachable=False,
            approach=None,
            motion_executed=False,
            simulated=to_data(await sdk.robot.get_model())["simulated"],
            **correction,
        )
    movement = to_data(await sdk.robot.base_move_by(dx_m=dx, dy_m=dy, odometry="none"))
    return dict(
        status="needs_relocalization",
        base_adjusted=True,
        base_adjustment=movement,
        motion_executed=True,
        reason="Base moved. Relocalize the block before another grasp attempt.",
        **correction,
    )


async def suggest_approach(sdk, context, target, lift_m, pitch_deg, error, navigation):
    model = to_data(await sdk.robot.get_model())
    if not isinstance(target, dict) or target.get("frame_id") != model["base_frame"]:
        raise error
    current, _ = await reframe(
        sdk, [target], model["base_frame"], target.get("base_state"), model
    )
    target = current[0]
    settings = context.config()
    stage = settings["approach_x_m"]
    z = target["position_m"][2]
    if navigation:
        xy = (
            await project(
                sdk, [target["position_m"]], model["base_frame"], model["chassis_frame"]
            )
        )[0]
        size = target.get("size_m") or [0.03, 0.03]
        disc = [*xy, math.hypot(*size[:2]) / 2]
    # Try the configured parking pose first. A turn may need more space than a straight approach.
    parking = stage
    for desired_x in (stage, stage + 0.02, stage + 0.04):
        hypothetical, approach = await relative_base_target(
            sdk, target, [desired_x, 0.0, z], model, keep_heading=not navigation
        )
        try:
            checked = await prepare(sdk, context, hypothetical, lift_m, pitch_deg)
        except AgenticError as failure:
            if failure.code != "grasp_unreachable":
                raise
            continue
        details = dict(
            ik_checked=True,
            pitch_deg=checked["grasp"]["pitch_deg"],
            grasp_position_m=hypothetical["position_m"],
        )
        if not navigation:
            approach.update(**details, navigation_checked=False, path_checked=False)
            break
        parking = max(parking, desired_x)
        candidates, goals, preview = await preview_parking(
            sdk, target, model, parking, z, disc
        )
        index = preview.get("selected_index")
        if index is not None:
            approach = candidates[index]
            goals[index]["preferred"] = True
            approach.update(
                **details,
                collision_checked=True,
                path_checked=True,
                navigation_checked=True,
                goal_candidates=goals,
            )
            break
        checks = preview["checked_candidates"]
        error = AgenticError(
            "approach_blocked",
            "No clear parking pose and path",
            {"checked_candidates": checks},
        )
        if not any(item.get("reason") == "goal_overlaps_keepout" for item in checks):
            raise error
        parking = stage + settings["base_adjust_m"]
    else:
        raise error
    return {
        "status": "needs_approach",
        "reachable": False,
        "approach": approach,
        "target": target,
        "needs_relocalization": True,
        "motion_executed": False,
        "simulated": model["simulated"],
        "grasp_verified": False,
    }


async def run(
    sdk,
    target,
    mode="execute",
    lift_m=None,
    pitch_deg=None,
    adjust_base=True,
    navigation=True,
    context=None,
):
    if context is None:
        raise AgenticError("app_context", "pick_block requires context")
    if type(navigation) is not bool:
        raise AgenticError("arguments", "navigation must be a boolean")
    if type(adjust_base) is not bool or mode not in ("plan", "execute"):
        raise AgenticError("arguments", "Invalid adjust_base or mode")
    if isinstance(target, dict) and "target" in target:
        target = target["target"]
    carry = lift_m is None
    settings = context.config()
    lift_m = settings["lift_m"] if lift_m is None else lift_m
    if type(lift_m) not in (int, float) or not math.isfinite(lift_m) or lift_m < 0:
        raise AgenticError("arguments", "lift_m must be nonnegative metres")
    if pitch_deg is not None and (
        type(pitch_deg) not in (int, float) or not math.isfinite(pitch_deg)
    ):
        raise AgenticError("arguments", "pitch_deg must be finite")
    if (
        settings["pitch_step_deg"] <= 0
        or settings["pitch_min_deg"] > settings["pitch_max_deg"]
    ):
        raise AgenticError("app_configuration", "Invalid pitch search interval")
    limit = settings["base_adjust_m"]
    adjustable = adjust_base and limit > 0
    async with context.scope(
        sdk, "mobile_execution" if mode == "execute" and adjustable else "execution"
    ):
        try:
            plan = await prepare(sdk, context, target, lift_m, pitch_deg)
        except AgenticError as error:
            return await recover_grasp(
                sdk,
                context,
                target,
                lift_m,
                pitch_deg,
                error,
                mode,
                navigation,
                adjustable,
            )
        # Center the observed block, independent of the calibrated tool offset.
        y = plan["target"]["position_m"][1]
        if adjustable and abs(y) > settings["base_center_tolerance_m"]:
            return await adjust(sdk, mode, 0.0, y, limit)
        plan["carry_pulses"] = default_arm() if carry else None
        if mode == "plan":
            return {
                **plan,
                "status": "prepared",
                "next_action": "grasp",
                "reachable": True,
                "approach": None,
                "needs_relocalization": False,
                "motion_executed": False,
            }
        return await execute_grasp(sdk, plan, settings)
