"""Read a Gazebo world and work out where the robot can actually go.

No ROS imports, so this is testable without a running stack. The world is
rasterised the way Nav2's global costmap sees it: 0.05 m cells, obstacles padded
by the footprint radius, then flood filled from wherever the robot stands.

Nav2 answers "can I get there" with error code 208 and nothing else. This
answers it with a sentence, before a goal is ever sent.
"""

from collections import deque
import math
from xml.etree import ElementTree

GRID_RESOLUTION = 0.05
ROBOT_RADIUS = 0.35
# Points closer to a wall than this are reachable but not worth visiting: Nav2
# spends the whole approach fighting the inflation gradient.
WAYPOINT_CLEARANCE = 0.9
# Far enough apart that a tour actually covers ground.
MIN_WAYPOINT_SPACING = 2.5


class Box:
    """A box obstacle, possibly yawed, as the world file declares it."""

    def __init__(self, name, x, y, size_x, size_y, yaw):
        self.name = name
        self.x = x
        self.y = y
        self.size_x = size_x
        self.size_y = size_y
        self.yaw = yaw

    def hits(self, px, py, pad=0.0):
        """Report whether (px, py) lies within pad metres of the box."""
        dx, dy = px - self.x, py - self.y
        lx = dx * math.cos(-self.yaw) - dy * math.sin(-self.yaw)
        ly = dx * math.sin(-self.yaw) + dy * math.cos(-self.yaw)
        return (abs(lx) <= self.size_x / 2 + pad
                and abs(ly) <= self.size_y / 2 + pad)


class Cylinder:
    """A vertical cylinder obstacle, as the world file declares it."""

    def __init__(self, name, x, y, radius):
        self.name = name
        self.x = x
        self.y = y
        self.radius = radius

    def hits(self, px, py, pad=0.0):
        """Report whether (px, py) lies within pad metres of the cylinder."""
        return math.hypot(px - self.x, py - self.y) <= self.radius + pad


def read_world(path):
    """Return (shapes, half_width, half_height) for a Gazebo world file.

    Handles arena.sdf and anything generate_world.py emits; both use only boxes
    and cylinders. ground_plane is skipped by name: it is the floor, and the one
    model with no pose of its own.
    """
    world = ElementTree.parse(path).getroot().find("world")
    shapes = []
    for model in world.findall("model"):
        name = model.get("name")
        if name == "ground_plane":
            continue
        pose = [float(v) for v in model.findtext("pose").split()]
        geometry = model.find(".//collision/geometry")
        if geometry.find("box") is not None:
            size = [float(v) for v in geometry.findtext("box/size").split()]
            shapes.append(Box(name, pose[0], pose[1], size[0], size[1],
                              pose[5]))
        else:
            shapes.append(Cylinder(name, pose[0], pose[1],
                                   float(geometry.findtext("cylinder/radius"))))
    boxes = [s for s in shapes if isinstance(s, Box)]
    half_x = max(abs(b.x) + b.size_x / 2 for b in boxes)
    half_y = max(abs(b.y) + b.size_y / 2 for b in boxes)
    return shapes, half_x, half_y


class Floor:
    """A world file rasterised the way Nav2's global costmap sees it."""

    def __init__(self, path, pad=ROBOT_RADIUS):
        self.shapes, self.half_x, self.half_y = read_world(path)
        self.pad = pad
        self.nx = int(2 * self.half_x / GRID_RESOLUTION)
        self.ny = int(2 * self.half_y / GRID_RESOLUTION)
        self.grid = [[self.obstructed(*self.to_world(ix, iy), pad) is not None
                      for iy in range(self.ny)]
                     for ix in range(self.nx)]
        self._reachable = {}

    def to_world(self, ix, iy):
        """Return the world coordinates of a grid cell."""
        return (-self.half_x + ix * GRID_RESOLUTION,
                -self.half_y + iy * GRID_RESOLUTION)

    def to_grid(self, x, y):
        """Return the grid cell holding a world coordinate."""
        return (int((x + self.half_x) / GRID_RESOLUTION),
                int((y + self.half_y) / GRID_RESOLUTION))

    def inside(self, x, y):
        """Report whether a world coordinate falls inside the rasterised area."""
        ix, iy = self.to_grid(x, y)
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def obstructed(self, x, y, pad=0.0):
        """Return the first shape within pad metres of (x, y), or None."""
        for shape in self.shapes:
            if shape.hits(x, y, pad):
                return shape
        return None

    def reachable_from(self, start):
        """Return the grid of cells a robot at start can drive to."""
        key = self.to_grid(*start)
        if key not in self._reachable:
            self._reachable[key] = self._flood(start)
        return self._reachable[key]

    def _flood(self, start):
        seen = [[False] * self.ny for _ in range(self.nx)]
        origin = self._free_cell_near(start)
        if origin is None:
            return seen
        seen[origin[0]][origin[1]] = True
        queue = deque([origin])
        while queue:
            ix, iy = queue.popleft()
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ax, ay = ix + dx, iy + dy
                if (0 <= ax < self.nx and 0 <= ay < self.ny
                        and not seen[ax][ay] and not self.grid[ax][ay]):
                    seen[ax][ay] = True
                    queue.append((ax, ay))
        return seen

    def _free_cell_near(self, start, search=0.6):
        """Find the nearest free cell to start, or None if there is none.

        The robot's own cell often rasterises as occupied, because the grid pads
        every obstacle by the full footprint radius. Flooding from there would
        report the whole world walled off.
        """
        six, siy = self.to_grid(*start)
        span = int(search / GRID_RESOLUTION)
        best = None
        for dx in range(-span, span + 1):
            for dy in range(-span, span + 1):
                ix, iy = six + dx, siy + dy
                if not (0 <= ix < self.nx and 0 <= iy < self.ny):
                    continue
                if self.grid[ix][iy]:
                    continue
                distance = dx * dx + dy * dy
                if best is None or distance < best[0]:
                    best = (distance, (ix, iy))
        return best[1] if best else None

    def status(self, x, y, start=(0.0, 0.0)):
        """Return (ok, reason) for whether a robot at start can reach (x, y).

        The reason is written to be printed as-is.
        """
        if not self.inside(x, y):
            return False, (
                f"({x:.2f}, {y:.2f}) is outside the world, which spans "
                f"x +/-{self.half_x:.2f} m and y +/-{self.half_y:.2f} m")
        shape = self.obstructed(x, y, self.pad)
        if shape is not None:
            return False, (
                f"({x:.2f}, {y:.2f}) is inside {shape.name}, or within the "
                f"{self.pad:.2f} m footprint the planner keeps around it")
        ix, iy = self.to_grid(x, y)
        if not self.reachable_from(start)[ix][iy]:
            return False, (
                f"({x:.2f}, {y:.2f}) is clear floor but walled off from "
                f"({start[0]:.2f}, {start[1]:.2f})")
        return True, f"({x:.2f}, {y:.2f}) is reachable"

    def waypoints(self, start=(0.0, 0.0), clearance=WAYPOINT_CLEARANCE,
                  spacing=MIN_WAYPOINT_SPACING):
        """Pick reachable points spread over the floor, nearest-neighbour first.

        Every fourth cell is plenty at 0.05 m; spacing then thins the survivors
        so the result covers ground instead of clustering.
        """
        seen = self.reachable_from(start)
        chosen = []
        for ix in range(0, self.nx, 4):
            for iy in range(0, self.ny, 4):
                if not seen[ix][iy]:
                    continue
                x, y = self.to_world(ix, iy)
                if self.obstructed(x, y, clearance) is not None:
                    continue
                if any(math.hypot(x - px, y - py) < spacing
                       for px, py in chosen):
                    continue
                chosen.append((x, y))
        # A tour that criss-crosses the room takes far longer and gives
        # slam_toolbox nothing extra.
        ordered, remaining, here = [], list(chosen), start
        while remaining:
            nxt = min(remaining,
                      key=lambda p: math.hypot(p[0] - here[0], p[1] - here[1]))
            remaining.remove(nxt)
            ordered.append(nxt)
            here = nxt
        return ordered
