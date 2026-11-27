from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, ValidationError

from constants.patrol import MAX_CHECKPOINTS, MIN_CHECKPOINTS
from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)


Checkpoints = Annotated[list[WaypointSchema], Field(min_length=MIN_CHECKPOINTS, max_length=MAX_CHECKPOINTS)]


class PatrolSchema(BaseModel):
    """Each robot's checkpoints, in the order it walks them (R.F.29)."""
    model_config = ConfigDict(strict=True)

    robots: dict[str, Checkpoints] = Field(min_length=1)


def validation_message(error: ValidationError) -> str:
    first = error.errors()[0]
    return f"{'.'.join(str(part) for part in first['loc'])}: {first['msg']}"
