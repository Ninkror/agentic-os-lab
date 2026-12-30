"""Place an estimated held block inside a supplied region. No capture or recognition."""

import math

from agentic.app_support.observations import reframe, relative_base_target
from agentic.app_support.posture import default_arm
from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError

from .geometry import landing_points, vector

IK_ERRORS = ("ik_unreachable", "ik_tolerance", "workspace")


def refresh(reason, **details):
    return dict(
        status="needs_relocalization",
        reason=reason,
        reachable=False,
        approach=None,
        needs_relocalization=True,
        motion_executed=False,
        placement_verified=False,
        **details,
    )


def held_block_size(grasp, model, settings):
    side = settings["block_size_m"]
    if grasp is not None:
        if (
            not isinstance(grasp, dict)
            or grasp.get("needs_relocalization")
            or grasp.get("mode") == "plan"
        ):
            raise AgenticError(
                "arguments", "grasp must describe the completed held block"
            )
        if (
            grasp.get("motion_executed") is not True
            or grasp.get("status") != "grip_sequence_completed"
        ):
            raise AgenticError(
                "arguments", "grasp must be a completed pick_block result"
            )
        block = grasp.get("target", {})
        if block.get("frame_id") != model["base_frame"]:
            raise AgenticError("target_frame", "grasp uses another base frame")
        size = vector(block.get("size_m", [side] * 3), 3, "block.size_m")
        if any(v < 0 for v in size):
            raise AgenticError("arguments", "Negative block size")
        side = max(side, *size)
    return side


def pitch_batches(settings, pitch_deg):
    n = math.floor(
        (settings["pitch_max_deg"] - settings["pitch_min_deg"])
        / settings["pitch_step_deg"]
    )
    coarse = [
        settings["pitch_min_deg"] + i * settings["pitch_step_deg"] for i in range(n + 1)
    ]
    if coarse[-1] != settings["pitch_max_deg"]:
        coarse.append(settings["pitch_max_deg"])
    fine = [
        settings["pitch_min_deg"] + i * settings["pitch_step_deg"] / 3
        for i in range(
            math.floor(
                3
                * (settings["pitch_max_deg"] - settings["pitch_min_deg"])
                / settings["pitch_step_deg"]
            )
            + 1
        )
    ]
    batches = (
        [[pitch_deg]]
        if pitch_deg is not None
        else [coarse, [a for a in fine if not any(abs(a - b) < 1e-6 for b in coarse)]]
    )
    return batches


class PlacementSolver:
    """Share IK attempts across landing points and hypothetical parking poses."""

    def __init__(self, sdk, offset, release_z, batches):
        self.sdk = sdk
        self.offset = offset
        self.release_z = release_z
        self.batches = batches
        self.attempts = 0
        self.last = None
        self.tested = set()

    async def solve(self, surface):
        tip = [surface[0] - self.offset[0], surface[1] - self.offset[1], self.release_z]
        key = tuple(round(v, 6) for v in tip)
        if key in self.tested:
            return None
        self.tested.add(key)
        for angles in self.batches:
            if not angles:
                continue
            self.attempts += 1
            try:
                return to_data(await self.sdk.robot.arm_inverse_kinematics(tip, angles))
            except AgenticError as failure:
                if failure.code not in IK_ERRORS:
                    raise
                self.last = failure.to_dict()
                if failure.code == "workspace":
                    break
        return None


async def resolve_region(sdk, value, model):
    if not isinstance(value, dict):
        raise AgenticError(
            "arguments", "region must be a localization result or region target"
        )
    region = value.get("target", value)
    if not isinstance(region, dict):
        raise AgenticError("arguments", "region contains no localized target")
    vector(region.get("position_m"), 3, "region.position_m")
    if region.get("frame_id", value.get("frame_id")) != model["base_frame"]:
        raise AgenticError("target_frame", "place_block requires a base-frame region")
    region = {**region, "frame_id": model["base_frame"]}
    if "base_state" not in region and value.get("base_state") is not None:
        region["base_state"] = value["base_state"]
    current = None
    if region.get("base_state") is not None:
        current = to_data(await sdk.robot.base_get_state())
    converted, _ = await reframe(
        sdk, [region], model["base_frame"], region.get("base_state"), model, current
    )
    live_region = converted[0]
    return region, live_region, current


async def adjust_for_release(sdk, settings, failure, mode, adjust_base):
    detail = failure.details or {}
    if (
        failure.code != "place_unreachable"
        or mode != "execute"
        or not adjust_base
        or (detail.get("error") or {}).get("code")
        not in ("ik_unreachable", "ik_tolerance")
    ):
        raise failure
    distance = max(
        -settings["base_adjust_m"],
        min(
            settings["base_adjust_m"],
            detail["position_m"][0] - settings["base_adjust_target_x_m"],
        ),
    )
    if abs(distance) < 1e-6:
        raise failure
    movement = to_data(await sdk.robot.base_move_by(dx_m=distance, odometry="none"))
    return {
        "status": "needs_relocalization",
        "needs_relocalization": True,
        "base_adjusted": True,
        "base_adjustment": movement,
        "motion_executed": True,
        "placement_verified": False,
        "reason": "Base moved; provide a newly localized region before another placement attempt; "
        "further base corrections are allowed",
    }


async def execute_place(sdk, plan, settings):
    steps = []

    async def record(name, call):
        result = to_data(await call)
        steps.append({"step": name, "result": result})
        return result

    reach = await record(
        "reach",
        sdk.robot.joint_set_pulses(
            plan["release"]["pulses"],
            duration_s=settings["arm_duration_s"] or None,
            expected_pulses={
                k: v
                for k, v in plan["initial_pulses"].items()
                if k in plan["release"]["pulses"]
            },
        ),
    )
    opened = await record(
        "release",
        sdk.robot.gripper_set_opening(
            settings["release_opening"],
            duration_s=settings["gripper_duration_s"] or None,
            expected_pulses=reach["physical_pulses"],
        ),
    )
    home = default_arm()
    await record(
        "default_pose",
        sdk.robot.joint_set_pulses(
            home,
            duration_s=settings["arm_duration_s"] or None,
            expected_pulses={
                k: v for k, v in opened["physical_pulses"].items() if k in home
            },
        ),
    )
    return {
        **plan,
        "status": "place_sequence_completed",
        "needs_relocalization": False,
        "base_adjusted": False,
        "motion_executed": True,
        "steps": steps,
        "placement_verified": False,
    }


async def prepare(sdk, context, value, grasp, pitch_deg, *, planning, navigation):
    settings = context.config()
    model = to_data(await sdk.robot.get_model())
    region, live_region, current = await resolve_region(sdk, value, model)
    side = held_block_size(grasp, model, settings)
    # Fixed block-center offset from the tool tip, in the current arm base frame.
    offset = [settings["held_center_offset_" + axis + "_m"] for axis in "xyz"]
    release_z = (
        region["position_m"][2] + side / 2 + settings["release_clearance_m"] - offset[2]
    )
    workspace = model["workspace_m"]
    # Planar chassis motion cannot change the required release height.
    if not workspace[2][0] <= release_z <= workspace[2][1]:
        return refresh(
            "release_height_unreachable",
            release_z_m=release_z,
            workspace_z_m=workspace[2],
        )

    def in_reach(point):
        return all(
            workspace[i][0] <= point[i] - offset[i] <= workspace[i][1] for i in (0, 1)
        )

    try:
        points = landing_points(region, side, settings)
    except AgenticError as failure:
        if failure.code != "region_too_small" or not planning:
            raise
        # Use an overlapping saved observation first. Never enlarge a fragment to fit.
        if value.get("reference"):
            raise
        if in_reach(live_region["position_m"]):
            return refresh("region_too_small")
        points = []
    if points:
        objects, _ = await reframe(
            sdk,
            [{"position_m": p} for p in points],
            model["base_frame"],
            region.get("base_state"),
            model,
            current,
        )
        points = [v["position_m"] for v in objects]
    batches = pitch_batches(settings, pitch_deg)
    solver = PlacementSolver(sdk, offset, release_z, batches)
    # Only an actual landing needs a joint snapshot. Parking candidates are hypothetical.
    initial = None
    for surface in points:
        if planning and not in_reach(surface):
            continue
        if initial is None:
            initial = to_data(await sdk.robot.joint_get_state())["physical_pulses"]
        solution = await solver.solve(surface)
        if solution is not None:
            center = [
                surface[0],
                surface[1],
                surface[2] + side / 2 + settings["release_clearance_m"],
            ]
            return {
                "region": live_region,
                "surface_position_m": surface,
                "landing_position_m": center,
                "release": solution,
                "estimated_block_size_m": side,
                "geometry_source": "fixed_offset",
                "initial_pulses": initial,
                "ik_attempts": solver.attempts,
                "simulated": model["simulated"],
                "collision_checked": False,
                "placement_verified": False,
                "settings": settings,
            }

    if planning:
        approach = await suggest_approach(
            sdk, model, live_region, settings, solver.solve, navigation
        )
        if approach is not None:
            result = dict(
                status="needs_approach",
                reachable=False,
                approach=approach,
                region=live_region,
                needs_relocalization=True,
                motion_executed=False,
                simulated=model["simulated"],
                placement_verified=False,
                ik_attempts=solver.attempts,
            )
            if not points:
                result["reason"] = "partial_region"
            return result
    raise AgenticError(
        "place_unreachable",
        "No tested landing or parking pose has a placement solution",
        {
            "position_m": live_region["position_m"],
            "ik_attempts": solver.attempts,
            "error": solver.last,
        },
    )


async def suggest_approach(sdk, model, region, settings, solve, navigation):
    # All headings at one standoff put the observed center at the same arm coordinates.
    # This checks reach only. A new observation must establish the actual landing area.
    blocked = None
    for offset in (0.0, 0.04, -0.04, 0.08, -0.08):
        desired = [
            settings["base_adjust_target_x_m"] + offset,
            0.0,
            region["position_m"][2],
        ]
        solution = await solve(desired)
        if solution is None:
            continue
        candidates = []
        for degrees in (
            (0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0, 180.0)
            if navigation
            else (0.0,)
        ):
            _, approach = await relative_base_target(
                sdk,
                region,
                desired,
                model,
                heading_offset_rad=math.radians(degrees),
                keep_heading=not navigation,
            )
            approach.update(ik_checked=True, pitch_deg=solution["pitch_deg"])
            if not navigation:
                approach.update(navigation_checked=False, path_checked=False)
                return approach
            candidates.append(approach)
        goals = [{k: a[k] for k in ("dx_m", "dy_m", "yaw_rad")} for a in candidates]
        preview = to_data(
            await sdk.robot.base_navigate_by(mode="plan", goal_candidates=goals)
        )
        index = preview.get("selected_index")
        if index is None:
            blocked = preview["checked_candidates"]
            continue
        approach = candidates[index]
        goals[index]["preferred"] = True
        approach.update(
            collision_checked=True,
            path_checked=True,
            navigation_checked=True,
            goal_candidates=goals,
        )
        return approach
    if blocked is not None:
        raise AgenticError(
            "approach_blocked",
            "No IK-reachable parking pose has a clear chassis footprint and navigation path",
            {"checked_candidates": blocked},
        )


async def reference_plan(
    sdk, context, saved, observed, grasp, pitch_deg, navigation, reason
):
    """A remembered surface may guide approach, never authorize release."""
    if not saved or not saved.get("base_state"):
        return refresh(reason)
    if observed:
        if saved["frame_id"] != observed["frame_id"]:
            return refresh(reason)
        projected, _ = await reframe(
            sdk,
            [saved],
            saved["frame_id"],
            saved["base_state"],
            current=observed.get("base_state"),
        )
        # Only use a larger reference for an overlapping fragment, never a separate surface.
        for old, new in zip(projected[0]["bounds_m"][:2], observed["bounds_m"][:2]):
            if old[1] < new[0] or new[1] < old[0]:
                return refresh(reason)
    result = await prepare(
        sdk, context, saved, grasp, pitch_deg, planning=True, navigation=navigation
    )
    if result.get("status") == "needs_approach":
        result.update(region_source="reference")
        result.setdefault("reason", reason)
        return result
    if result.get("needs_relocalization"):
        return result
    return refresh(reason)


async def run(
    sdk,
    region,
    grasp=None,
    mode="execute",
    pitch_deg=None,
    adjust_base=True,
    navigation=True,
    context=None,
):
    if context is None:
        raise AgenticError("app_context", "place_block requires context")
    if type(navigation) is not bool:
        raise AgenticError("arguments", "navigation must be a boolean")
    if mode not in ("plan", "execute") or type(adjust_base) is not bool:
        raise AgenticError("arguments", "Invalid mode or adjust_base")
    if pitch_deg is not None and (
        type(pitch_deg) not in (int, float) or not math.isfinite(pitch_deg)
    ):
        raise AgenticError("arguments", "pitch_deg must be finite")
    settings = context.config()
    if (
        settings["pitch_step_deg"] <= 0
        or settings["pitch_min_deg"] > settings["pitch_max_deg"]
        or settings["block_size_m"] <= 0
    ):
        raise AgenticError(
            "app_configuration", "Invalid placement geometry or pitch range"
        )
    if not isinstance(region, dict):
        raise AgenticError(
            "arguments", "region must be a localization result or region target"
        )
    target = region.get("target", region)
    historical = region.get("source") == "reference" or (
        isinstance(target, dict) and target.get("source") == "reference"
    )
    if historical and mode == "execute":
        raise AgenticError(
            "arguments",
            "A remembered region is only for planning. Observe the workspace before release.",
        )
    async with context.scope(
        sdk,
        "mobile_execution"
        if mode == "execute" and adjust_base and settings["base_adjust_m"] > 0
        else "execution",
    ):
        if mode == "plan" and (historical or region.get("found") is False):
            return await reference_plan(
                sdk,
                context,
                target if historical else region.get("reference"),
                None,
                grasp,
                pitch_deg,
                navigation,
                "fresh_region_required",
            )
        try:
            plan = await prepare(
                sdk,
                context,
                region,
                grasp,
                pitch_deg,
                planning=mode == "plan",
                navigation=navigation,
            )
        except AgenticError as failure:
            if mode == "plan" and failure.code == "region_too_small":
                return await reference_plan(
                    sdk,
                    context,
                    region.get("reference"),
                    target,
                    grasp,
                    pitch_deg,
                    navigation,
                    failure.code,
                )
            return await adjust_for_release(sdk, settings, failure, mode, adjust_base)
        if plan.get("needs_relocalization"):
            return plan
        if mode == "plan":
            return {
                **plan,
                "status": "prepared",
                "reachable": True,
                "approach": None,
                "needs_relocalization": False,
                "motion_executed": False,
            }
        return await execute_place(sdk, plan, settings)
