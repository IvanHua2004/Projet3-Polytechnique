"""Pydantic request validation schemas for the Flask API."""

from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator
from pydantic_core import PydanticCustomError

from constants.geofence import MAX_COORDINATE_M, MIN_AREA_M2, MIN_SIDE_M, SIZE_TOLERANCE_M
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
                "geofence_side", "Chaque côté doit faire au moins {side} m, max au-dessus de min",
                {"side": f"{MIN_SIDE_M:g}".replace(".", ",")})
        if width * height < MIN_AREA_M2 - SIZE_TOLERANCE_M:
            raise PydanticCustomError(
                "geofence_area", "La zone doit couvrir au moins {area} m², et non {actual} m²",
                {"area": f"{MIN_AREA_M2:g}", "actual": f"{width * height:.2f}".replace(".", ",")})
        return self


# Pydantic's own messages are English; ours (PydanticCustomError) are not in this table.
_FRENCH_ERRORS = {
    "missing": lambda ctx: "champ obligatoire",
    "float_type": lambda ctx: "un nombre est attendu",
    "float_parsing": lambda ctx: "un nombre est attendu",
    "finite_number": lambda ctx: "un nombre fini est attendu",
    "greater_than_equal": lambda ctx: f"doit valoir au moins {ctx['ge']:g}",
    "less_than_equal": lambda ctx: f"doit valoir au plus {ctx['le']:g}",
    "too_short": lambda ctx: f"au moins {ctx['min_length']} élément(s) attendu(s)",
    "too_long": lambda ctx: f"au plus {ctx['max_length']} élément(s) attendu(s)",
    "list_type": lambda ctx: "une liste est attendue",
    "model_type": lambda ctx: "un objet JSON est attendu",
    "model_attributes_type": lambda ctx: "un objet JSON est attendu",
    "dict_type": lambda ctx: "un objet JSON est attendu",
}


def validation_message(error: ValidationError) -> str:
    """Format the first Pydantic validation error into a concise message.

    Args:
        error: Pydantic ValidationError raised during request validation.

    Returns:
        Human-readable description of the first validation failure.
    """
    first = error.errors()[0]
    french = _FRENCH_ERRORS.get(first["type"])
    message = french(first.get("ctx") or {}) if french else first["msg"]
    location = ".".join(str(part) for part in first["loc"])
    return f"{location} : {message}" if location else message
