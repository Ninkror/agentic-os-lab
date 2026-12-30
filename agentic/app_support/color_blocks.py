"""Wood-block component geometry owned by this App."""

import math
import statistics
from collections import defaultdict
from itertools import product


def clusters(
    points, voxel=0.008, minimum=30, diagnostics=None, min_size=None, max_size=None
):
    cells = defaultdict(list)
    for point in points:
        if not all(math.isfinite(float(v)) for v in point):
            continue
        cells[tuple(math.floor(float(v) / voxel) for v in point)].append(point)
    result = []
    stats = {"components": 0, "below_minimum_points": 0, "invalid_size": 0}
    offsets = [v for v in product((-1, 0, 1), repeat=3) if v != (0, 0, 0)]
    while cells:
        origin = next(iter(cells))
        queue = [origin]
        collected = []
        while queue:
            cell = queue.pop()
            values = cells.pop(cell, None)
            if values is None:
                continue
            collected.extend(values)
            queue.extend(
                tuple(cell[i] + offset[i] for i in range(3))
                for offset in offsets
                if tuple(cell[i] + offset[i] for i in range(3)) in cells
            )
        stats["components"] += 1
        if len(collected) < minimum:
            stats["below_minimum_points"] += 1
            continue
        axes = list(zip(*collected))
        size = [max(values) - min(values) for values in axes]
        if (max_size and max(size) > max_size) or (min_size and max(size) < min_size):
            stats["invalid_size"] += 1
            continue
        result.append(
            {
                "position_m": [float(statistics.median(values)) for values in axes],
                "size_m": [float(v) for v in size],
                "points": len(collected),
                "bounds_m": [
                    [float(min(values)), float(max(values))] for values in axes
                ],
            }
        )
    if diagnostics is not None:
        diagnostics.update(stats)
    return result


def detect(cloud, context, color, minimum=200):
    import colorsys
    import struct

    from agentic.sdk.errors import AgenticError

    if color not in ("red", "green", "blue", "yellow"):
        raise AgenticError("color", "Unsupported block color")
    if cloud["format"] != "xyzrgb_f32_u8_le":
        raise AgenticError("cloud_format", "Expected XYZRGB")
    data = context.artifact(cloud["points_path"]).read_bytes()
    if len(data) != cloud["point_count"] * 15:
        raise AgenticError("cloud_format", "Incomplete point cloud")
    cfg = context.config()
    selected = []
    for x, y, z, r, g, b in struct.iter_unpack("<fffBBB", data):
        if not all(math.isfinite(v) for v in (x, y, z)):
            continue
        h, s, v = colorsys.rgb_to_hsv(r / 255, g / 255, b / 255)
        h *= 360
        match = {
            "red": h <= 20 or h >= 340,
            "green": 65 <= h <= 170,
            "blue": 180 <= h <= 260,
            "yellow": 35 <= h < 65,
        }[color]
        if match and s >= cfg["color_min_saturation"] and v >= cfg["color_min_value"]:
            selected.append((x, y, z))
    return clusters(
        selected,
        minimum=minimum,
        voxel=cfg["voxel_m"],
        min_size=cfg["block_min_size_m"],
        max_size=cfg["block_max_size_m"],
    )
