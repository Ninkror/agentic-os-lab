"""Camera observations using arm yaw, chassis yaw, or their combination."""

import time
import uuid
from copy import deepcopy

from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError

from .capture import capture
from .ranges import centers, requested_ranges
from .turning import allocate, restore_base, rotate_to


def public_view(plan):
    value = deepcopy(plan)
    pending = plan["steps"][plan["next_step"] :] if plan["state"] == "planned" else []
    value["remaining_views"] = sum(bool(step["capture"]) for step in pending)
    value["has_more_views"] = value["remaining_views"] > 0
    return value


def build_steps(model, state, settings, turning, angles_deg, selected, restore):
    allocated = [
        (name, allocate(model, pulses, settings, turning, angles_deg))
        for name, pulses in centers(state, settings, selected)
    ]
    steps = []
    # Visit all elevations at a heading before turning the chassis again.
    for index in range(len(allocated[0][1])):
        for name, views in allocated:
            view = views[index]
            targets = view["pulses"]
            for key, value in targets.items():
                lo, hi = model["joint_pulse_limits"][key]
                if not lo <= value <= hi:
                    raise AgenticError(
                        "joint_limit", "Observation view exceeds joint pulse limits"
                    )
            steps.append(
                {**view, "name": f"view_{index}_{name}", "range": name, "capture": True}
            )
    if restore:
        targets = {k: v for k, v in state["physical_pulses"].items() if k != "10"}
        steps.append({"name": "restore", "pulses": targets, "capture": False})
    return steps


async def aim_camera(sdk, plan, step):
    current = plan["expected_pulses"]
    if plan["turning"] == "arm" or any(
        current[k] != v for k, v in step["pulses"].items()
    ):
        result = to_data(
            await sdk.robot.joint_set_pulses(
                step["pulses"], duration_s=plan["config"]["duration_s"] or None
            )
        )
        if not result.get("target_reached"):
            raise AgenticError("arm_feedback", "Camera carrier did not reach its view")
        plan["expected_pulses"] = result["physical_pulses"]


async def capture_step(sdk, plan, step):
    # Set the camera view before rotating the chassis to this heading.
    if plan["turning"] != "arm":
        await rotate_to(sdk, plan, step["base_yaw_deg"])
    await sdk.system.sleep(plan["config"]["settle_s"])
    view = await capture(sdk, plan, step["name"], plan["expected_pulses"])
    view.update(
        range=step["range"],
        angle_deg=step["angle_deg"],
        arm_yaw_deg=step["arm_yaw_deg"],
        base_yaw_deg=step["base_yaw_deg"],
    )
    plan["views"].append(view)
    plan["last_view"] = view


async def finish(sdk, context, plan):
    if plan["state"] == "completed":
        return public_view(plan)
    if plan["state"] != "planned":
        raise AgenticError("app_state", "Cannot finish a faulted observation")
    pending = plan["steps"][plan["next_step"] :]
    plan["skipped_views"] = sum(bool(step["capture"]) for step in pending)
    plan["stopped_early"] = bool(plan["skipped_views"])
    plan["completion_reason"] = "finished_by_caller"
    plan["next_step"] = next(
        (
            i
            for i in range(plan["next_step"], len(plan["steps"]))
            if not plan["steps"][i]["capture"]
        ),
        len(plan["steps"]),
    )
    if plan["next_step"] < len(plan["steps"]):
        await advance(sdk, context, plan)
    else:
        plan["state"] = "completed"
    context.save(plan["id"], plan)
    return public_view(plan)


async def prepare(
    sdk, context, restore, turning="arm", angles_deg=None, point_cloud=True, ranges=None
):
    settings = context.config()
    model = to_data(await sdk.robot.get_model())
    state = to_data(await sdk.robot.joint_get_state())
    selected = requested_ranges(ranges)
    steps = build_steps(model, state, settings, turning, angles_deg, selected, restore)
    plan = {
        "id": uuid.uuid4().hex,
        "kind": "camera_views_v6",
        "created_at": time.time(),
        "state": "planned",
        "next_step": 0,
        "turning": turning,
        "ranges": selected,
        "stopped_early": False,
        "skipped_views": 0,
        "point_cloud": point_cloud,
        "initial_base_state": None,
        "restoration": {},
        "steps": steps,
        "expected_pulses": state["physical_pulses"],
        "config": settings,
        "views": [],
        "simulated": model["simulated"],
        "coverage": "Discrete configured views; continuous coverage is not guaranteed",
        "collision_checked": False,
        "labels": "Angles are offsets from the initial configured camera-carrier heading; "
        "positive yaw follows the model and ROS +Z rotation",
        "model": model,
        "restore": restore,
        "restored": False,
        "last_view": None,
    }
    context.save(plan["id"], plan)
    return public_view(plan)


async def advance(sdk, context, plan):
    if plan["state"] != "planned" or plan["next_step"] >= len(plan["steps"]):
        raise AgenticError("app_state", "Observation plan cannot execute")
    next_index = plan["next_step"] + 1
    step = plan["steps"][plan["next_step"]]
    plan["state"] = "pending"
    context.save(plan["id"], plan)
    try:
        if plan["turning"] != "arm" and plan["initial_base_state"] is None:
            plan["initial_base_state"] = to_data(await sdk.robot.base_get_state())
        await aim_camera(sdk, plan, step)
        if step["capture"]:
            await capture_step(sdk, plan, step)
        else:
            plan["restoration"]["arm"] = {"physical_pulses": plan["expected_pulses"]}
            if plan["turning"] != "arm":
                plan["restoration"]["base"] = await restore_base(sdk, plan)
            plan["restored"] = True
        plan["next_step"] = next_index
        plan["state"] = (
            "completed" if plan["next_step"] == len(plan["steps"]) else "planned"
        )
        if plan["state"] == "completed":
            plan.setdefault("completion_reason", "coverage_completed")

    except BaseException as error:
        plan["state"] = "fault"
        plan["error"] = (
            error.to_dict()
            if isinstance(error, AgenticError)
            else {
                "code": "interrupted",
                "message": "Observation interrupted; no automatic restore",
            }
        )
        context.save(plan["id"], plan)
        raise
    context.save(plan["id"], plan)
    return public_view(plan)


async def run(
    sdk,
    mode="execute",
    plan_id=None,
    restore=True,
    turning="arm",
    angles_deg=None,
    point_cloud=True,
    ranges=None,
    context=None,
):
    if (
        context is None
        or mode not in ("plan", "step", "execute", "status", "inspect", "finish")
        or type(restore) is not bool
    ):
        raise AgenticError("arguments", "Invalid observation mode or restore flag")
    if turning not in ("arm", "base", "combined") or type(point_cloud) is not bool:
        raise AgenticError("arguments", "Invalid turning or point_cloud argument")
    plan = None
    if plan_id is not None:
        if mode in ("plan", "inspect"):
            raise AgenticError("arguments", "New observation cannot reuse an ID")
        plan = context.load(plan_id)
        if plan.get("kind") != "camera_views_v6":
            raise AgenticError(
                "app_state", "Observation plan belongs to an older App version"
            )
        turning = plan["turning"]
    elif mode in ("step", "status", "finish"):
        raise AgenticError("app_state", "Explicit plan_id required")
    if mode == "status":
        return public_view(plan)
    scope = "execution" if turning == "arm" else "mobile_execution"
    async with context.scope(sdk, scope):
        if plan is None:
            plan = await prepare(
                sdk,
                context,
                restore,
                turning,
                angles_deg,
                point_cloud,
                "current" if mode == "inspect" else ranges,
            )
        if mode == "plan":
            return public_view(plan)
        if mode == "inspect":
            plan["views"] = [
                await capture(sdk, plan, "current", plan["expected_pulses"])
            ]
            plan.update(
                state="completed",
                restored=True,
                coverage="Current view only; no camera movement",
            )
            plan["last_view"] = plan["views"][-1]
            context.save(plan["id"], plan)
        elif mode == "finish":
            return await finish(sdk, context, plan)
        elif mode == "step":
            return await advance(sdk, context, plan)
        else:
            while plan["state"] == "planned":
                await advance(sdk, context, plan)
    return public_view(plan)
