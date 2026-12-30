"""App-level observation data and planar coordinate conversion; no recognition."""

import math
import statistics
from copy import deepcopy

from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError


async def capture_current(sdk, frame="base"):
    image = to_data(await sdk.robot.camera_capture())
    cloud = to_data(await sdk.robot.camera_capture_point_cloud(frame=frame))
    return {"image": image, "cloud": cloud, "captured_at": cloud["acquired_at"]}


async def observations(sdk, value=None, frame="base"):
    if value is None:
        return [await capture_current(sdk, frame)]
    if isinstance(value, dict) and "views" in value:
        value = value["views"]
    values = value if isinstance(value, list) else [value]
    if not values:
        raise AgenticError("observation", "No captured views were supplied")
    for view in values:
        if not isinstance(view, dict) or not isinstance(view.get("cloud"), dict):
            raise AgenticError(
                "observation",
                "Supply a captured view with cloud data; look_around(point_cloud=True)",
            )
    return values


def rotate(point, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [c * point[0] - s * point[1], s * point[0] + c * point[1]]


async def project(sdk, points, source, target):
    result = []
    for index in range(0, len(points), 256):
        r = to_data(
            await sdk.robot.frame_project_xy(
                points[index : index + 256], source, target
            )
        )
        result.extend(r["points_xy_m"])
    return result


async def reframe(sdk, objects, frame, reference, model=None, current=None):
    """Convert recorded base coordinates to current base coordinates on level ground."""
    if not objects or reference is None:
        return deepcopy(objects), None
    model = model or to_data(await sdk.robot.get_model())
    if frame != model["base_frame"]:
        raise AgenticError(
            "observation_frame", "Recorded mobile views require base-frame point clouds"
        )
    current = current or to_data(await sdk.robot.base_get_state())
    if (
        reference["frame_id"] != current["frame_id"]
        or reference["child_frame_id"] != current["child_frame_id"]
    ):
        raise AgenticError(
            "base_frame", "Observation and current odometry use different frames"
        )
    if (
        reference["position_m"][:2] == current["position_m"][:2]
        and reference["yaw_rad"] == current["yaw_rad"]
    ):
        result = deepcopy(objects)
        for obj in result:
            obj.update(frame_id=frame, base_state=current)
        return result, current
    points = []
    for obj in objects:
        points.append(obj["position_m"])
        bounds = obj.get("bounds_m")
        points.extend(
            [[x, y, obj["position_m"][2]] for x in bounds[0] for y in bounds[1]]
            if bounds
            else [obj["position_m"]] * 4
        )
    body = await project(sdk, points, frame, model["chassis_frame"])
    converted = []
    for xy in body:
        world = rotate(xy, reference["yaw_rad"])
        world = [
            world[i] + reference["position_m"][i] - current["position_m"][i]
            for i in range(2)
        ]
        converted.append([*rotate(world, -current["yaw_rad"]), 0.0])
    local = await project(sdk, converted, model["chassis_frame"], frame)
    result = deepcopy(objects)
    for index, obj in enumerate(result):
        group = local[index * 5 : index * 5 + 5]
        obj["position_m"] = [*group[0], obj["position_m"][2]]
        if obj.get("bounds_m"):
            obj["bounds_m"] = [
                [min(p[i] for p in group[1:]), max(p[i] for p in group[1:])]
                for i in range(2)
            ] + [obj["bounds_m"][2]]
            obj["size_m"] = [high - low for low, high in obj["bounds_m"]]
        obj.update(frame_id=frame, base_state=current)
    return result, current


async def normalize_views(sdk, views, detections):
    frames = {view["cloud"]["frame_id"] for view in views}
    if len(frames) != 1:
        raise AgenticError(
            "observation_frame", "All supplied clouds must use the same frame"
        )
    frame = next(iter(frames))
    model = current = None
    if any(detections) and any(view.get("base_state") for view in views):
        model = to_data(await sdk.robot.get_model())
        current = to_data(await sdk.robot.base_get_state())
    result = []
    for index, (view, objects) in enumerate(zip(views, detections)):
        objects, reference = await reframe(
            sdk, objects, frame, view.get("base_state"), model, current
        )
        for obj in objects:
            obj.update(
                frame_id=frame,
                base_state=reference,
                view_index=index,
                acquired_at=view["cloud"]["acquired_at"],
            )
        result.extend(objects)
    return result, frame, current


def merge_blocks(objects, radius):
    result = []
    for obj in objects:
        found = next(
            (
                r
                for r in result
                if r["color"] == obj["color"]
                and obj["view_index"] not in r["view_indices"]
                and math.dist(r["position_m"], obj["position_m"]) <= radius
            ),
            None,
        )
        if found:
            found["view_indices"].append(obj["view_index"])
            found["observations"].append(obj)
            found["position_m"] = [
                statistics.median(
                    item["position_m"][i] for item in found["observations"]
                )
                for i in range(3)
            ]
        else:
            item = deepcopy(obj)
            item.update(view_indices=[obj["view_index"]], observations=[obj])
            result.append(item)
    return result


async def relative_base_target(
    sdk, obj, desired_position_m, model, *, heading_offset_rad=0.0, keep_heading=False
):
    """Hypothetical planar chassis pose and object coordinates; no motion or IK."""
    frame = model["base_frame"]
    body = model["chassis_frame"]
    points = [obj["position_m"]]
    bounds = obj.get("bounds_m")
    if bounds:
        points.extend(
            [[x, y, obj["position_m"][2]] for x in bounds[0] for y in bounds[1]]
        )
    mapped = await project(sdk, points + [desired_position_m], frame, body)
    target = mapped[0]
    desired = mapped[-1]
    yaw = (
        0.0
        if keep_heading
        else math.atan2(target[1], target[0])
        - math.atan2(desired[1], desired[0])
        + heading_offset_rad
    )
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    rotated = rotate(desired, yaw)
    delta = [target[i] - rotated[i] for i in range(2)]
    future = [
        [*rotate([p[i] - delta[i] for i in range(2)], -yaw), 0.0] for p in mapped[:-1]
    ]
    local = await project(sdk, future, body, frame)
    result = deepcopy(obj)
    result["position_m"] = [*local[0], obj["position_m"][2]]
    result["base_state"] = None
    if bounds:
        result["bounds_m"] = [
            [min(p[i] for p in local[1:]), max(p[i] for p in local[1:])]
            for i in range(2)
        ] + [bounds[2]]
        result["size_m"] = [hi - lo for lo, hi in result["bounds_m"]]
    return result, {
        "dx_m": delta[0],
        "dy_m": delta[1],
        "yaw_rad": yaw,
        "frame_id": body,
        "target_position_m": result["position_m"],
        "collision_checked": False,
    }
