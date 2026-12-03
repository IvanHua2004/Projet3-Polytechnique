"""The 1 Hz debug log (R.C.1): what every robot last reported, each second.

One line per robot goes to the backend's output, so `docker compose logs backend` follows the fleet second by
second, and the same reports are kept with the robot's running mission in a JSON Lines file of its own. A file
that is only appended to costs the same at the end of a long mission as at its start, where the mission's TinyDB
document would be rewritten whole, with the database around it, every second.
"""

import json
import logging
import os

from constants.mission import DEBUG_LOG_EXTENSION

logger = logging.getLogger(__name__)


def _measure(value, unit):
    return "?" if value is None else f"{value:.2f} {unit}"


def describe(report: dict) -> str:
    """One robot's report as RobotClient.status_reports() gives it, on a single line."""
    battery = "?" if report["battery"] is None else f"{report['battery']:.1f} %"
    position = report["position"]
    where = "no pose" if position is None else (
        f"x={position['x']:.2f} y={position['y']:.2f} yaw={position['yaw']:.2f} rad")
    parts = [
        report["robot"],
        report["state"],
        f"battery {battery}",
        where,
        f"travelled {_measure(report['missionDistance'], 'm')}",
        f"home {_measure(report['distanceToHome'], 'm')}",
        f"slope {report['slope']}",
    ]
    trajectory = report["trajectory"]
    if trajectory is not None:
        kind = "patrol" if trajectory["patrol"] else "trajectory"
        parts.append(f"{kind} {trajectory['status']} {trajectory['waypoint']}/{trajectory['waypointCount']}")
    if report["reason"]:
        parts.append(f"reason: {report['reason']}")
    parts.append(f"last report {report['silentFor']:.1f} s ago")
    return " | ".join(parts)


class DebugLogStore:
    """Each mission's samples, oldest first, one JSON object a line."""

    def __init__(self, directory):
        self._directory = directory

    def append(self, mission_id: int, samples: list[dict]) -> None:
        os.makedirs(self._directory, exist_ok=True)
        with open(self._file(mission_id), "a", encoding="utf-8") as file:
            file.writelines(json.dumps(sample, ensure_ascii=False) + "\n" for sample in samples)

    def read(self, mission_id: int) -> list[dict]:
        try:
            with open(self._file(mission_id), encoding="utf-8") as file:
                lines = file.readlines()
        except FileNotFoundError:
            return []
        samples = []
        for line in lines:
            try:
                samples.append(json.loads(line))
            except json.JSONDecodeError:
                # The last line of a backend stopped while writing it: the rest of the log still holds.
                logger.warning("Unreadable debug log line of mission %s skipped", mission_id)
        return samples

    def remove(self, mission_id: int) -> None:
        try:
            os.remove(self._file(mission_id))
        except FileNotFoundError:
            pass

    def _file(self, mission_id: int) -> str:
        return os.path.join(self._directory, f"{int(mission_id)}{DEBUG_LOG_EXTENSION}")
