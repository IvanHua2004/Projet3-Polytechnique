"""Which mission algorithms node_controller knows how to start.

The dashboard names an algorithm by id and the backend puts that id in the
start_mission event. This table is what turns the id into something launchable,
and it is the only thing that has to change to add an algorithm: write its
launch file in go2_algorithms, add one entry here, and node_controller picks it
up without being touched.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Algorithm:
    """One launchable mission algorithm."""

    package: str
    launch_file: str


ALGORITHMS = {
    "straight_line": Algorithm(
        package="go2_algorithms",
        launch_file="straight_line.launch.py",
    ),
}

# Used when a start_mission event arrives without an algorithmId, which happens
# with any dashboard older than the one that started sending the field.
DEFAULT_ALGORITHM = "straight_line"
