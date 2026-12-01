# Turns the missions stored by mission_logger.py into the figures the "Analyses" page compares.

from datetime import datetime

from constants.robot_state import MISSION_END_STATES
from map_image import explored_area_m2


def analyse(documents):
    """Return the figures of every completed mission, in the order given."""
    return [_figures(document) for document in documents if _completed(document)]


def _completed(document):
    """A mission is complete once the last state of each of its robots is one that ends it."""
    last_states = {event["robot"]: event["event"] for event in document["events"]}
    return bool(last_states) and all(state in MISSION_END_STATES for state in last_states.values())


def _figures(document):
    events = document["events"]
    started_at = datetime.fromisoformat(document["started_at"])
    ended_at = datetime.fromisoformat(events[-1]["at"])
    saved_map = document.get("map")
    tracks = _tracks(document.get("telemetry", []))
    return {
        "id": document["id"],
        "startedAt": document["started_at"],
        "durationSec": (ended_at - started_at).total_seconds(),
        "robots": list(dict.fromkeys(event["robot"] for event in events)),
        "exploredAreaM2": None if saved_map is None else round(explored_area_m2(saved_map), 2),
        # None for a mission recorded before telemetry was.
        "distanceM": round(sum(track[-1]["distance"] for track in tracks.values()), 2) if tracks else None,
        "batteryUsed": _battery_used(tracks),
        "batteryCurve": _battery_curve(document.get("telemetry", []), len(tracks)),
    }


def _tracks(telemetry):
    tracks = {}
    for sample in telemetry:
        tracks.setdefault(sample["robot"], []).append(sample)
    return tracks


def _battery_used(tracks):
    """Return the battery percentage a robot of the mission used, on average."""
    if not tracks:
        return None
    used = [track[0]["battery"] - track[-1]["battery"] for track in tracks.values()]
    return round(sum(used) / len(used), 1)


def _battery_curve(telemetry, robot_count):
    """Return the robots' mean battery against the distance they covered together, sample after sample."""
    latest = {}
    curve = []
    for sample in telemetry:
        latest[sample["robot"]] = sample
        # The curve starts once every robot has reported, so that its points all describe the same fleet.
        if len(latest) < robot_count:
            continue
        point = {
            "distance": round(sum(last["distance"] for last in latest.values()), 2),
            "battery": round(sum(last["battery"] for last in latest.values()) / robot_count, 1),
        }
        if curve and curve[-1]["distance"] == point["distance"]:
            curve[-1] = point
        else:
            curve.append(point)
    return curve
