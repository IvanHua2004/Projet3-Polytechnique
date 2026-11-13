from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, ValidationError, field_validator, model_validator

from constants.command import MAX_PLAN_STEPS, MAX_WAIT_SEC, CommandAction, DashboardPage
from constants.server import ROBOT_IDS
from constants.trajectory import MAX_WAYPOINTS

Coordinate = Annotated[float, Field(strict=True, allow_inf_nan=False)]


class WaypointSchema(BaseModel):
    x: Coordinate
    y: Coordinate


class TrajectorySchema(BaseModel):
    model_config = ConfigDict(strict=True)

    waypoints: list[WaypointSchema] = Field(min_length=1, max_length=MAX_WAYPOINTS)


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


def validation_message(error: ValidationError) -> str:
    first = error.errors()[0]
    return f"{'.'.join(str(part) for part in first['loc'])}: {first['msg']}"
