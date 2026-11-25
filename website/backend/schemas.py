from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator
from pydantic_core import PydanticCustomError

from constants.geofence import MAX_COORDINATE_M, MIN_AREA_M2, MIN_SIDE_M, SIZE_TOLERANCE_M
from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)


ZoneCoordinate = Annotated[Coordinate, Field(ge=-MAX_COORDINATE_M, le=MAX_COORDINATE_M)]


class ZonePointSchema(BaseModel):
    x: ZoneCoordinate
    y: ZoneCoordinate


class GeofenceSchema(BaseModel):
    """The safety zone the operator draws (R.F.19): a rectangle in the map frame."""

    model_config = ConfigDict(strict=True)

    min: ZonePointSchema
    max: ZonePointSchema

    @model_validator(mode="after")
    def _large_enough(self):
        width = self.max.x - self.min.x
        height = self.max.y - self.min.y
        if min(width, height) < MIN_SIDE_M - SIZE_TOLERANCE_M:
            raise PydanticCustomError(
                "geofence_side", "Each side must be at least {side} m, max above min",
                {"side": MIN_SIDE_M})
        if width * height < MIN_AREA_M2 - SIZE_TOLERANCE_M:
            raise PydanticCustomError(
                "geofence_area", "The zone must cover at least {area} m², not {actual} m²",
                {"area": MIN_AREA_M2, "actual": f"{width * height:.2f}"})
        return self


def validation_message(error: ValidationError) -> str:
    first = error.errors()[0]
    location = ".".join(str(part) for part in first["loc"])
    return f"{location}: {first['msg']}" if location else first["msg"]
