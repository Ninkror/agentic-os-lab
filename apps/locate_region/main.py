"""Locate visible yellow connected regions in an XYZRGB cloud. No motion."""

import colorsys
import math
import struct
from copy import deepcopy

from agentic.app_support.color_blocks import clusters
from agentic.app_support.observations import normalize_views, observations
from agentic.protocol.codec import to_data
from agentic.sdk.errors import AgenticError


def detect(cloud, context, settings):
    if cloud["format"] != "xyzrgb_f32_u8_le":
        raise AgenticError("cloud_format", "Expected XYZRGB point cloud")
    data = context.artifact(cloud["points_path"]).read_bytes()
    if len(data) != cloud["point_count"] * 15:
        raise AgenticError("cloud_format", "Incomplete point cloud")
    selected = []
    for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", data):
        if not all(math.isfinite(v) for v in (x, y, z)):
            continue
        h, s, v = colorsys.rgb_to_hsv(r / 255, g / 255, b / 255)
        h *= 360
        if (
            settings["hue_min_deg"] <= h <= settings["hue_max_deg"]
            and s >= settings["min_saturation"]
            and v >= settings["min_value"]
        ):
            selected.append((x, y, z))
    # Reuse connectivity only. No wood-block size, height, or workspace filtering.
    regions = clusters(
        selected, voxel=settings["voxel_m"], minimum=settings["minimum_points"]
    )
    regions.sort(key=lambda region: region["points"], reverse=True)
    for region in regions:
        region["position_m"] = [(low + high) / 2 for low, high in region["bounds_m"]]
    return regions, len(selected)


def recall(color, frame, observation, saved):
    if frame != "base" or observation is not None:
        raise AgenticError(
            "arguments", "Recall takes no observation and uses base coordinates"
        )
    return {
        "found": saved is not None,
        "source": "reference",
        "color": color,
        "target": deepcopy(saved),
        **{
            key: deepcopy(saved[key]) if saved else None
            for key in (
                "position_m",
                "size_m",
                "bounds_m",
                "base_state",
                "frame_id",
                "acquired_at",
            )
        },
    }


def observation_result(
    context, color, regions, views, frame_id, reference, saved, selected
):
    image = views[-1].get("image")
    cloud = views[-1]["cloud"]
    largest = regions[0] if regions else None
    # Keep the original static reference separate from the current camera's field of view.
    if saved is None and largest and largest.get("base_state"):
        saved = context.task_state[color] = dict(deepcopy(largest), source="reference")
    previous = deepcopy(saved) if saved and saved["frame_id"] == frame_id else None
    target = dict(largest, reference=previous) if largest and previous else largest

    return {
        "found": bool(regions),
        "source": "observation",
        "reference": previous,
        "color": color,
        "frame_id": frame_id,
        "base_state": reference,
        "target": target,
        "observations": views,
        "unit": "m",
        "position_m": largest["position_m"] if largest else None,
        "bounds_m": largest["bounds_m"] if largest else None,
        "size_m": largest["size_m"] if largest else None,
        "point_count": largest["points"] if largest else 0,
        "selected_point_count": selected,
        "region_count": len(regions),
        "regions": regions,
        "image": image,
        "cloud": cloud,
        "acquired_at": cloud["acquired_at"],
        "simulated": cloud["simulated"],
    }


def height_limits(settings):
    if settings["voxel_m"] <= 0 or settings["hue_min_deg"] > settings["hue_max_deg"]:
        raise AgenticError(
            "app_configuration", "Invalid color range or connectivity spacing"
        )
    z_min, z_max = settings["base_z_min_m"], settings["base_z_max_m"]
    if z_min > z_max:
        raise AgenticError("app_configuration", "base_z_min_m exceeds base_z_max_m")
    return z_min, z_max


async def run(
    sdk, color="yellow", frame="base", observation=None, mode="observe", context=None
):
    if context is None:
        raise AgenticError(
            "app_context", "locate_region requires its configuration context"
        )
    if color != "yellow" or frame not in ("base", "sensor"):
        raise AgenticError(
            "arguments", 'Use color="yellow" and frame="base" or "sensor"'
        )
    if mode not in ("observe", "recall"):
        raise AgenticError("arguments", "Use observe or recall")
    saved = context.task_state.get(color)
    if mode == "recall":
        return recall(color, frame, observation, saved)
    settings = context.config()
    z_min, z_max = height_limits(settings)
    async with context.scope(sdk, "observation"):
        views = await observations(sdk, observation, frame)
        detected = []
        selected = 0
        for view in views:
            regions, count = detect(view["cloud"], context, settings)
            detected.append(regions)
            selected += count
        regions, frame_id, reference = await normalize_views(sdk, views, detected)
        # A supplied cloud retains its own frame. Sensor Z denotes depth, not height.
        if regions:
            base_frame = (
                frame == "base"
                if observation is None
                else (
                    reference is not None
                    or frame_id == to_data(await sdk.robot.get_model())["base_frame"]
                )
            )
            if base_frame:
                regions = [r for r in regions if z_min <= r["position_m"][2] <= z_max]
    regions.sort(key=lambda region: region["points"], reverse=True)
    return observation_result(
        context, color, regions, views, frame_id, reference, saved, selected
    )
