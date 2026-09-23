from dataclasses import dataclass


@dataclass(frozen=True)
class Algorithm:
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
