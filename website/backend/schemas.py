import re
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError, field_validator, model_validator
from pydantic_core import PydanticCustomError

from constants.command import MAX_PLAN_STEPS, MAX_WAIT_SEC, CommandAction, DashboardPage
from constants.geofence import MAX_COORDINATE_M, MIN_AREA_M2, MIN_SIDE_M, SIZE_TOLERANCE_M
from constants.mission import MISSION_IDS_PATTERN
from constants.server import ROBOT_IDS
from constants.patrol import MAX_CHECKPOINTS, MIN_CHECKPOINTS
from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)
    mode: Literal["WAYPOINTS", "DESTINATION"] = "WAYPOINTS"


Checkpoints = Annotated[list[WaypointSchema], Field(min_length=MIN_CHECKPOINTS, max_length=MAX_CHECKPOINTS)]


class PatrolSchema(BaseModel):
    """Each robot's checkpoints, in the order it walks them (R.F.29)."""

    model_config = ConfigDict(strict=True)

    robots: dict[str, Checkpoints] = Field(min_length=1)


class CommandStepSchema(BaseModel):
    """One step of a natural-language plan. robots empty means every robot."""

    model_config = ConfigDict(extra="forbid")

    action: CommandAction
    robots: list[str]
    seconds: Annotated[int, Field(strict=True, ge=0, le=MAX_WAIT_SEC)]
    page: DashboardPage

    @field_validator("robots")
    @classmethod
    def known_robots(cls, robots):
        unknown = sorted(set(robots) - set(ROBOT_IDS))
        if unknown:
            raise ValueError(f"unknown robot(s): {', '.join(unknown)}")
        return robots

    @model_validator(mode="after")
    def fields_match_action(self):
        if self.action == CommandAction.WAIT and self.seconds < 1:
            raise ValueError("wait needs at least 1 second")
        if self.action == CommandAction.OPEN_PAGE and self.page == DashboardPage.NONE:
            raise ValueError("open_page needs a page")
        return self


class CommandPlanSchema(BaseModel):
    model_config = ConfigDict(extra="forbid")

    steps: list[CommandStepSchema] = Field(min_length=1, max_length=MAX_PLAN_STEPS)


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
    first = error.errors()[0]
    french = _FRENCH_ERRORS.get(first["type"])
    message = french(first.get("ctx") or {}) if french else first["msg"]
    location = ".".join(str(part) for part in first["loc"])
    return f"{location} : {message}" if location else message


def parse_mission_ids(raw: str | None) -> list[int] | None:
    """The missions of "1,2,3", None for no list at all; ValueError if malformed or empty."""
    if raw is None:
        return None
    if not re.fullmatch(MISSION_IDS_PATTERN, raw):
        raise ValueError(f"Identifiants de mission invalides : « {raw} »")
    return [int(mission_id) for mission_id in raw.split(",")]
