import heapq
import math
import threading
from collections.abc import Iterable, Sequence

from constants.map import OCCUPIED_THRESHOLD
from constants.obstacle import CYLINDER_SHAPE
from constants.path_planning import (
    AVOID_RADIUS_M,
    AVOID_STAMPS_PER_RADIUS,
    AVOID_WEIGHT,
    CANDIDATE_COUNT,
    CENTRE_CLEARANCE_M,
    CENTRE_WEIGHT,
    DIRECT_CLEARANCE_M,
    DIRECT_WEIGHT,
    DISTINCT_RADIUS_M,
    GRID_PADDING_CELLS,
    LENGTH_DECIMALS,
    MAX_DETOUR_EXTRA_M,
    MAX_DETOUR_RATIO,
    MAX_OCCUPANCY,
    MAX_SHARED_FRACTION,
    OTHER_ROBOT_RADIUS_M,
    PLANNING_RESOLUTION_M,
    ROBOT_RADIUS_M,
    SNAP_RADIUS_M,
    WALL_BAND_M,
    WALL_DISTANCE_M,
    WALL_WEIGHT,
    WAYPOINT_DECIMALS,
    WAYPOINT_SPACING_M,
)
from constants.trajectory import MAX_WAYPOINTS

SQRT2 = math.sqrt(2.0)
UNKNOWN, FREE, OCCUPIED = 0, 1, 2

Point = tuple[float, float]
Cell = tuple[int, int]
GridPath = list[int]
Obstacle = dict
Zone = dict
Waypoint = dict[str, float]
Candidate = dict


class PlanningError(Exception):
    pass


def _disk(radius_cells: float) -> list[tuple[int, int, float]]:
    reach = int(math.ceil(radius_cells))
    return [(row, col, 1.0 - math.hypot(row, col) / radius_cells)
            for row in range(-reach, reach + 1) for col in range(-reach, reach + 1)
            if math.hypot(row, col) <= radius_cells]


class _NavGrid:

    def __init__(self, grid: dict, obstacles: Iterable[Obstacle], zone: Zone | None) -> None:
        info = grid["info"]
        width, height, fine_resolution = info["width"], info["height"], info["resolution"]
        origin = info["origin"]["position"]
        factor = max(1, round(PLANNING_RESOLUTION_M / fine_resolution))
        resolution = fine_resolution * factor
        coarse_cols, coarse_rows = math.ceil(width / factor), math.ceil(height / factor)
        coarse = self._downsample(grid["data"], width, height, factor, coarse_cols, coarse_rows)

        known = [index for index, state in enumerate(coarse) if state != UNKNOWN]
        if not known:
            raise PlanningError("La carte ne contient encore aucune zone explorée")
        known_rows = [index // coarse_cols for index in known]
        known_cols = [index % coarse_cols for index in known]
        first_row = min(known_rows) - GRID_PADDING_CELLS
        first_col = min(known_cols) - GRID_PADDING_CELLS
        self.rows = max(known_rows) - first_row + 2 * GRID_PADDING_CELLS
        self.cols = max(known_cols) - first_col + 2 * GRID_PADDING_CELLS
        self.resolution = resolution
        self.origin_x = origin["x"] + first_col * resolution
        self.origin_y = origin["y"] + first_row * resolution

        states = [UNKNOWN] * (self.rows * self.cols)
        for row in range(1, self.rows - 1):
            source = (row + first_row) * coarse_cols + first_col
            target = row * self.cols
            states[target + 1:target + self.cols - 1] = coarse[source + 1:source + self.cols - 1]
        for obstacle in obstacles:
            self._stamp_obstacle(states, obstacle)
        if zone is not None:
            self._stamp_outside(states, zone)

        self.clearance = self._clearance(states)
        self.blocked = [clearance < ROBOT_RADIUS_M for clearance in self.clearance]
        self.moves = self._moves()
        self.direct_cost = [self._direct_cost(clearance) for clearance in self.clearance]
        self.wall_cost = [WALL_WEIGHT * min(1.0, abs(clearance - WALL_DISTANCE_M) / WALL_BAND_M)
                          for clearance in self.clearance]
        self.centre_cost = [CENTRE_WEIGHT * max(0.0, 1.0 - (clearance - ROBOT_RADIUS_M)
                                                / (CENTRE_CLEARANCE_M - ROBOT_RADIUS_M))
                            for clearance in self.clearance]

    @staticmethod
    def _downsample(data: Sequence[int], width: int, height: int, factor: int,
                    coarse_cols: int, coarse_rows: int) -> list[int]:
        coarse = [UNKNOWN] * (coarse_cols * coarse_rows)
        for row in range(height):
            fine_base = row * width
            coarse_base = (row // factor) * coarse_cols
            for col in range(width):
                value = data[fine_base + col]
                if value < 0 or value > MAX_OCCUPANCY:
                    continue
                cell = coarse_base + col // factor
                if value >= OCCUPIED_THRESHOLD:
                    coarse[cell] = OCCUPIED
                elif coarse[cell] == UNKNOWN:
                    coarse[cell] = FREE
        return coarse

    def _stamp_obstacle(self, states: list[int], obstacle: Obstacle) -> None:
        half = obstacle["size"] / 2.0
        cylinder = obstacle.get("shape") == CYLINDER_SHAPE
        first_row, first_col = self.cell_of(obstacle["x"] - half, obstacle["y"] - half)
        last_row, last_col = self.cell_of(obstacle["x"] + half, obstacle["y"] + half)
        for row in range(max(1, first_row), min(self.rows - 1, last_row + 1)):
            for col in range(max(1, first_col), min(self.cols - 1, last_col + 1)):
                x, y = self.centre_of(row * self.cols + col)
                dx, dy = abs(x - obstacle["x"]), abs(y - obstacle["y"])
                margin = self.resolution / 2.0
                inside = (math.hypot(dx, dy) <= half + margin if cylinder
                          else dx <= half + margin and dy <= half + margin)
                if inside:
                    states[row * self.cols + col] = OCCUPIED

    def _stamp_outside(self, states: list[int], zone: Zone) -> None:
        for index in range(len(states)):
            if not inside_zone(zone, self.centre_of(index)):
                states[index] = OCCUPIED

    def _clearance(self, states: list[int]) -> list[float]:
        cols = self.cols
        distance = [0.0 if state != FREE else math.inf for state in states]
        for index in range(cols, len(states) - cols):
            if distance[index]:
                distance[index] = min(distance[index],
                                      distance[index - cols - 1] + SQRT2, distance[index - cols] + 1.0,
                                      distance[index - cols + 1] + SQRT2, distance[index - 1] + 1.0)
        for index in range(len(states) - cols - 1, cols - 1, -1):
            if distance[index]:
                distance[index] = min(distance[index],
                                      distance[index + cols + 1] + SQRT2, distance[index + cols] + 1.0,
                                      distance[index + cols - 1] + SQRT2, distance[index + 1] + 1.0)
        return [max(0.0, (value - 0.5) * self.resolution) for value in distance]

    def _moves(self) -> list[tuple[int, float, Cell | None]]:
        cols = self.cols
        orthogonal = [(offset, 1.0, None) for offset in (1, -1, cols, -cols)]
        diagonal = [(row * cols + col, SQRT2, (row * cols, col))
                    for row in (-1, 1) for col in (-1, 1)]
        return orthogonal + diagonal

    @staticmethod
    def _direct_cost(clearance: float) -> float:
        closeness = max(0.0, 1.0 - (clearance - ROBOT_RADIUS_M) / (DIRECT_CLEARANCE_M - ROBOT_RADIUS_M))
        return DIRECT_WEIGHT * closeness * closeness

    def cell_of(self, x: float, y: float) -> Cell:
        return (math.floor((y - self.origin_y) / self.resolution),
                math.floor((x - self.origin_x) / self.resolution))

    def centre_of(self, index: int) -> Point:
        row, col = divmod(index, self.cols)
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def navigable_near(self, x: float, y: float) -> int | None:
        row, col = self.cell_of(x, y)
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            return None
        reach = int(math.ceil(SNAP_RADIUS_M / self.resolution))
        best, best_distance = None, math.inf
        for d_row in range(-reach, reach + 1):
            for d_col in range(-reach, reach + 1):
                near_row, near_col = row + d_row, col + d_col
                distance = math.hypot(d_row, d_col)
                if (distance < best_distance and distance * self.resolution <= SNAP_RADIUS_M
                        and 0 <= near_row < self.rows and 0 <= near_col < self.cols
                        and not self.blocked[near_row * self.cols + near_col]):
                    best, best_distance = near_row * self.cols + near_col, distance
        return best

    def search(self, start: int, goal: int, cost: Sequence[float]) -> GridPath | None:
        cols, blocked = self.cols, self.blocked
        goal_row, goal_col = divmod(goal, cols)

        def heuristic(index: int) -> float:
            row, col = divmod(index, cols)
            d_row, d_col = abs(row - goal_row), abs(col - goal_col)
            return d_row + d_col + (SQRT2 - 2.0) * min(d_row, d_col)

        best = [math.inf] * len(blocked)
        parent = {start: None}
        best[start] = 0.0
        heap = [(heuristic(start), 0.0, start)]
        while heap:
            _, spent, cell = heapq.heappop(heap)
            if cell == goal:
                path = []
                while cell is not None:
                    path.append(cell)
                    cell = parent[cell]
                return path[::-1]
            if spent > best[cell]:
                continue
            for offset, step, corners in self.moves:
                neighbour = cell + offset
                if blocked[neighbour]:
                    continue
                if corners and (blocked[cell + corners[0]] or blocked[cell + corners[1]]):
                    continue
                total = spent + step * (1.0 + (cost[cell] + cost[neighbour]) / 2.0)
                if total < best[neighbour]:
                    best[neighbour] = total
                    parent[neighbour] = cell
                    heapq.heappush(heap, (total + heuristic(neighbour), total, neighbour))
        return None

    def neighbourhood(self, path: GridPath, radius_m: float) -> set[int]:
        cols, rows = self.cols, self.rows
        cells = set()
        for d_row, d_col, _ in _disk(radius_m / self.resolution):
            for index in path:
                row, col = divmod(index, cols)
                if 0 <= row + d_row < rows and 0 <= col + d_col < cols:
                    cells.add(index + d_row * cols + d_col)
        return cells

    def stamp_avoidance(self, avoidance: list[float], path: GridPath) -> None:
        cols, rows = self.cols, self.rows
        radius_cells = AVOID_RADIUS_M / self.resolution
        disk = _disk(radius_cells)
        stride = max(1, int(radius_cells // AVOID_STAMPS_PER_RADIUS))
        for index in path[::stride] + path[-1:]:
            row, col = divmod(index, cols)
            for d_row, d_col, weight in disk:
                if 0 <= row + d_row < rows and 0 <= col + d_col < cols:
                    near = index + d_row * cols + d_col
                    avoidance[near] = max(avoidance[near], AVOID_WEIGHT * weight)

    def length_of(self, path: GridPath) -> float:
        cols = self.cols
        steps = sum(SQRT2 if divmod(a, cols)[0] != divmod(b, cols)[0] and a % cols != b % cols else 1.0
                    for a, b in zip(path, path[1:]))
        return steps * self.resolution


class PathPlanner:

    def __init__(self) -> None:
        self._grid = None
        self._lock = threading.Lock()
        self._cached_key = None
        self._cached_nav = None

    def update_map(self, grid: dict | None) -> None:
        with self._lock:
            self._grid = grid

    def candidates(self, start: Point, goal: Point, obstacles: Iterable[Obstacle] = (),
                   zone: Zone | None = None) -> list[Candidate]:
        if zone is not None and not inside_zone(zone, goal, ROBOT_RADIUS_M):
            margin = f"{ROBOT_RADIUS_M:g}".replace(".", ",")
            raise PlanningError(f"La destination est hors de la zone de sécurité, ou à moins de {margin} m de son bord")
        nav = self._nav_grid(obstacles, zone)
        start_cell = nav.navigable_near(*start)
        if start_cell is None:
            raise PlanningError("La position du robot n'est pas dans l'espace navigable de la carte")
        goal_cell = nav.navigable_near(*goal)
        if goal_cell is None:
            raise PlanningError("La destination n'est pas dans l'espace navigable de la carte")
        goal_point = goal if nav.cell_of(*goal) == divmod(goal_cell, nav.cols) else nav.centre_of(goal_cell)
        if start_cell == goal_cell:
            raise PlanningError("Le robot est déjà à la destination")

        pool = self._pool(nav, start_cell, goal_cell)
        if not pool:
            raise PlanningError("Aucune trajectoire ne relie le robot à la destination sans traverser d'obstacle")
        chosen = self._distinct(nav, pool)
        return [self._describe(nav, number, path, start, goal_point)
                for number, path in enumerate(chosen, start=1)]

    def _nav_grid(self, obstacles: Iterable[Obstacle], zone: Zone | None) -> _NavGrid:
        with self._lock:
            grid = self._grid
            key = (id(grid), tuple(sorted((o["x"], o["y"], o["size"], o.get("shape")) for o in obstacles)),
                   None if zone is None else (zone["min"]["x"], zone["min"]["y"], zone["max"]["x"], zone["max"]["y"]))
            if grid is None:
                raise PlanningError("Aucune carte n'a encore été reçue des robots")
            if key != self._cached_key:
                self._cached_nav = _NavGrid(grid, obstacles, zone)
                self._cached_key = key
            return self._cached_nav

    @staticmethod
    def _pool(nav: _NavGrid, start: int, goal: int) -> list[GridPath]:
        direct = nav.search(start, goal, nav.direct_cost)
        if direct is None:
            return []
        pool = [direct]
        avoidance = [0.0] * len(nav.blocked)
        for _ in range(CANDIDATE_COUNT - 1):
            nav.stamp_avoidance(avoidance, pool[-1])
            cost = [base + extra for base, extra in zip(nav.direct_cost, avoidance)]
            pool.append(nav.search(start, goal, cost))
        pool.append(nav.search(start, goal, nav.wall_cost))
        pool.append(nav.search(start, goal, nav.centre_cost))
        return [path for path in pool if path is not None]

    @staticmethod
    def _distinct(nav: _NavGrid, pool: list[GridPath]) -> list[GridPath]:
        areas = [nav.neighbourhood(path, DISTINCT_RADIUS_M) for path in pool]
        longest = nav.length_of(pool[0]) * MAX_DETOUR_RATIO + MAX_DETOUR_EXTRA_M

        def shared(first: int, second: int) -> float:
            return sum(1 for cell in pool[first] if cell in areas[second]) / len(pool[first])

        def overlap(first: int, second: int) -> float:
            return max(shared(first, second), shared(second, first))

        chosen = [0]
        for candidate in range(1, len(pool)):
            if len(chosen) == CANDIDATE_COUNT:
                break
            if nav.length_of(pool[candidate]) <= longest and all(
                    overlap(candidate, other) <= MAX_SHARED_FRACTION for other in chosen):
                chosen.append(candidate)
        while len(chosen) < CANDIDATE_COUNT:
            spares = [candidate for candidate in range(len(pool)) if candidate not in chosen]
            if not spares:
                spares = list(range(len(pool)))
            chosen.append(min(spares, key=lambda candidate: (
                max(overlap(candidate, other) for other in chosen), nav.length_of(pool[candidate]))))
        return [pool[index] for index in chosen]

    @staticmethod
    def _describe(nav: _NavGrid, number: int, path: GridPath, start: Point, goal: Point) -> Candidate:
        points = [start] + [nav.centre_of(cell) for cell in path[1:-1]] + [goal]
        return {
            "id": f"path-{number}",
            "length": round(sum(math.dist(a, b) for a, b in zip(points, points[1:])), LENGTH_DECIMALS),
            "waypoints": _resample(points),
        }


def _resample(points: list[Point]) -> list[Waypoint]:
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    total = sum(lengths)
    count = min(MAX_WAYPOINTS, max(1, math.ceil(total / WAYPOINT_SPACING_M)))
    spacing = total / count
    waypoints = []
    travelled, segment = 0.0, 0
    for step in range(1, count):
        target = step * spacing
        while travelled + lengths[segment] < target:
            travelled += lengths[segment]
            segment += 1
        ratio = (target - travelled) / lengths[segment] if lengths[segment] else 0.0
        (ax, ay), (bx, by) = points[segment], points[segment + 1]
        waypoints.append(_waypoint((ax + (bx - ax) * ratio, ay + (by - ay) * ratio)))
    waypoints.append(_waypoint(points[-1]))
    return waypoints


def _waypoint(point: Point) -> Waypoint:
    return {"x": round(point[0], WAYPOINT_DECIMALS), "y": round(point[1], WAYPOINT_DECIMALS)}


def inside_zone(zone: Zone, point: Point, margin: float = 0.0) -> bool:
    x, y = point
    return (zone["min"]["x"] + margin <= x <= zone["max"]["x"] - margin
            and zone["min"]["y"] + margin <= y <= zone["max"]["y"] - margin)


def robot_obstacles(positions: Iterable[dict], robot_id: str) -> list[Obstacle]:
    return [{"x": other["x"], "y": other["y"], "size": 2 * OTHER_ROBOT_RADIUS_M, "shape": CYLINDER_SHAPE}
            for other in positions if other["id"] != robot_id]
