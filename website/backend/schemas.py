from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError

from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)
    mode: Literal["WAYPOINTS", "DESTINATION"] = "WAYPOINTS"


def validation_message(error: ValidationError) -> str:
    first = error.errors()[0]
    return f"{'.'.join(str(part) for part in first['loc'])}: {first['msg']}"
