"""Small placement geometry helpers; no SDK calls or task orchestration."""

import math

from agentic.sdk.errors import AgenticError


def vector(value, n, label):
    if (
        not isinstance(value, (list, tuple))
        or len(value) != n
        or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)
    ):
        raise AgenticError("arguments", label + " must contain finite numbers")
    return list(value)


def landing_points(region, side, settings):
    bounds = region.get("bounds_m")
    if not isinstance(bounds, list) or len(bounds) != 3:
        raise AgenticError("arguments", "region requires XYZ bounds_m")
    bounds = [vector(axis, 2, "bounds_m") for axis in bounds]
    if any(lo > hi for lo, hi in bounds):
        raise AgenticError("arguments", "Reversed region bounds")
    center = vector(region.get("position_m"), 3, "region.position_m")
    radius = math.sqrt(3) * side / 2 + settings["edge_margin_m"]
    low = [bounds[i][0] + radius for i in range(2)]
    high = [bounds[i][1] - radius for i in range(2)]
    if any(a > b for a, b in zip(low, high)):
        raise AgenticError(
            "region_too_small", "Region cannot fit the estimated block footprint"
        )
    points = []
    for fx, fy in ((0.5, 0.5), (0.25, 0.5), (0.75, 0.5), (0.5, 0.25), (0.5, 0.75)):
        points.append(
            [
                low[0] + (high[0] - low[0]) * fx,
                low[1] + (high[1] - low[1]) * fy,
                center[2],
            ]
        )
    return points[: settings["landing_candidates"]]
