"""App-owned camera-carrier poses. Range labels describe tilt, not measured depth."""

from agentic.sdk.errors import AgenticError


def requested_ranges(value):
    if value is None:
        return ["near", "middle", "far"]
    values = [value] if isinstance(value, str) else value
    if (
        not isinstance(values, list)
        or not values
        or any(v not in ("current", "near", "middle", "far") for v in values)
    ):
        raise AgenticError(
            "arguments",
            "ranges must be near, middle, far, current or a nonempty list of these names",
        )
    return list(dict.fromkeys(values))


def centers(state, config, ranges):
    result = []
    for name in requested_ranges(ranges):
        pulses = (
            {k: v for k, v in state["physical_pulses"].items() if k != "10"}
            if name == "current"
            else {
                str(i): config[name + "_joint" + str(i) + "_pulse"] for i in range(1, 6)
            }
        )
        result.append((name, pulses))
    return result
