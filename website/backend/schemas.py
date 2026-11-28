"""Pydantic request validation schemas for the Flask API."""

from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, ValidationError

from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    """2D waypoint coordinate in the map frame."""

    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    """Validated manual trajectory payload containing ordered waypoints."""

    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)


def validation_message(error: ValidationError) -> str:
    """Format the first Pydantic validation error into a concise message.

    Args:
        error: Pydantic ValidationError raised during request validation.

    Returns:
        Human-readable description of the first validation failure.
    """
    first = error.errors()[0]
    return f"{'.'.join(str(part) for part in first['loc'])}: {first['msg']}"
