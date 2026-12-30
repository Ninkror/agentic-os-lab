"""Color-block localization from supplied observations, or the current view."""

import math

from agentic.app_support.color_blocks import detect
from agentic.app_support.observations import merge_blocks, normalize_views, observations
from agentic.sdk.errors import AgenticError


def detect_view(view, context, colors, settings):
    objects = []
    for selected in colors:
        objects.extend(
            {**obj, "color": selected}
            for obj in detect(
                view["cloud"], context, selected, settings["minimum_points"]
            )
        )
    return objects


async def run(sdk, color="red", observation=None, context=None):
    if context is None:
        raise AgenticError("app_context", "locate_block requires context")
    if color not in (None, "red", "green", "blue", "yellow"):
        raise AgenticError("arguments", "Unsupported block color")
    settings = context.config()
    colors = [color] if color else ["red", "green", "blue", "yellow"]
    async with context.scope(sdk, "observation"):
        views = await observations(sdk, observation)
        detected = []
        for view in views:
            detected.append(detect_view(view, context, colors, settings))
        objects, frame, reference = await normalize_views(sdk, views, detected)
    objects = merge_blocks(objects, settings["merge_radius_m"])
    objects.sort(key=lambda obj: math.hypot(*obj["position_m"][:2]))
    target = objects[0] if objects else None
    return {
        "found": bool(objects),
        "color": color,
        "target": target,
        "blocks": objects,
        "frame_id": frame,
        "base_state": reference,
        "position_m": target["position_m"] if target else None,
        "size_m": target["size_m"] if target else None,
        "observations": views,
        "simulated": all(view["cloud"]["simulated"] for view in views),
    }
