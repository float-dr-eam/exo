"""Bilateral hip telemetry: channels 11/12 describe feedback channels 0/2.

Source codes: 0 legacy/unknown, 1 external sensor, 2 current estimate,
3 unavailable (unused joint, missing feedback, or feedback older than 100 ms).
The original 11 channels keep their ordering; battery remains at index 10.
"""
import math

SOURCE_NAMES = {0: "legacy/unknown", 1: "sensor", 2: "current_estimate", 3: "unavailable"}


def torque_sources(values):
    if len(values) < 13:
        return (0, 0)
    result = []
    for value in values[11:13]:
        if not math.isfinite(value) or value not in SOURCE_NAMES:
            result.append(3)
        else:
            result.append(int(value))
    return tuple(result)


def visible_values(values):
    result = list(values)
    for index, source in zip((0, 2), torque_sources(values)):
        if source == 3:
            result[index] = math.nan
    return result


def feedback_label(source, side):
    return {
        1: f"Measured Torque ({side})",
        2: f"Estimated Torque ({side})",
        3: f"Torque unavailable ({side})",
    }.get(source)


def csv_channel_names(param_names, values):
    count = min(10, len(values))
    result = [param_names[i] if i < len(param_names) and param_names[i] else f"data{i}" for i in range(count)]
    # A recording may start before the first fresh motor feedback. Keep these
    # columns stable and store the source separately in every row.
    if any(torque_sources(values)):
        result[0] = "Torque Feedback (R)"
        result[2] = "Torque Feedback (L)"
    return result
