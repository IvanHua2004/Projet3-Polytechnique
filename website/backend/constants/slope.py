from enum import StrEnum


class Slope(StrEnum):
    FLAT = "FLAT"
    UP = "UP"
    DOWN = "DOWN"


SLOPE_NAMES = {0: Slope.FLAT, 1: Slope.UP, 2: Slope.DOWN}
