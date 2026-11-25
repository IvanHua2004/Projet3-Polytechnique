"""Pure-Python camera-based semantic object detection and 2D map projection."""

from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple

CATEGORIES = ("hazard", "pillar", "medkit", "crate")

DEFAULT_HORIZONTAL_FOV = 1.367
DEFAULT_MAX_RANGE_M = 8.0
DEFAULT_MERGE_RADIUS_M = 1.0
DEFAULT_MIN_OBSERVATIONS = 2


@dataclass(frozen=True)
class ImageBlob:
    """A connected region of a predefined semantic category in an image."""

    category: str
    cx: float
    cy: float
    pixel_width: float
    pixel_height: float
    pixel_count: int
    confidence: float


@dataclass
class TrackedObject:
    """A semantic object tracked in the shared map frame."""

    object_id: str
    category: str
    x: float
    y: float
    confidence: float
    detected_by: str
    observations: int = 1


def classify_rgb(r: int, g: int, b: int) -> Optional[str]:
    """Classify an RGB pixel (0-255) into a predefined category or None."""
    mx = max(r, g, b)
    if mx < 45:
        return None
    mn = min(r, g, b)
    diff = mx - mn
    if diff == 0:
        return None
    sat = diff / mx
    if sat < 0.35:
        return None

    if mx == r:
        hue = (60.0 * ((g - b) / diff)) % 360.0
    elif mx == g:
        hue = 60.0 * ((b - r) / diff) + 120.0
    else:
        hue = 60.0 * ((r - g) / diff) + 240.0

    if (hue <= 16.0 or hue >= 335.0) and sat >= 0.45:
        return "hazard"
    if 18.0 <= hue <= 50.0 and sat >= 0.45:
        return "pillar"
    if 90.0 <= hue <= 165.0:
        return "medkit"
    if 195.0 <= hue <= 255.0:
        return "crate"
    return None


def detect_blobs(
    data: bytes,
    width: int,
    height: int,
    encoding: str = "rgb8",
    stride: int = 4,
    min_pixels: int = 12,
) -> List[ImageBlob]:
    """Detect connected color blobs of predefined categories in an image."""
    if width <= 0 or height <= 0 or stride < 1:
        return []
    is_bgr = encoding.lower() == "bgr8"
    if encoding.lower() not in ("rgb8", "bgr8"):
        return []
    expected_len = width * height * 3
    if len(data) < expected_len:
        return []

    gw = (width + stride - 1) // stride
    gh = (height + stride - 1) // stride
    grid: List[Optional[str]] = [None] * (gw * gh)

    for gy in range(gh):
        py = gy * stride
        row_offset = py * width * 3
        for gx in range(gw):
            px = gx * stride
            idx = row_offset + px * 3
            if is_bgr:
                b, g, r = data[idx], data[idx + 1], data[idx + 2]
            else:
                r, g, b = data[idx], data[idx + 1], data[idx + 2]
            grid[gy * gw + gx] = classify_rgb(r, g, b)

    visited = [False] * (gw * gh)
    blobs: List[ImageBlob] = []
    full_scale = max(min_pixels * 6, 1)

    for start in range(gw * gh):
        category = grid[start]
        if category is None or visited[start]:
            continue
        visited[start] = True
        stack = [start]
        count = 0
        sum_x = 0
        sum_y = 0
        min_gx = max_gx = start % gw
        min_gy = max_gy = start // gw

        while stack:
            cell = stack.pop()
            gx = cell % gw
            gy = cell // gw
            count += 1
            sum_x += gx
            sum_y += gy
            if gx < min_gx:
                min_gx = gx
            if gx > max_gx:
                max_gx = gx
            if gy < min_gy:
                min_gy = gy
            if gy > max_gy:
                max_gy = gy

            for nx, ny in ((gx + 1, gy), (gx - 1, gy), (gx, gy + 1), (gx, gy - 1)):
                if 0 <= nx < gw and 0 <= ny < gh:
                    n_idx = ny * gw + nx
                    if not visited[n_idx] and grid[n_idx] == category:
                        visited[n_idx] = True
                        stack.append(n_idx)

        if count >= min_pixels:
            cx = (sum_x / count) * stride
            cy = (sum_y / count) * stride
            pw = float((max_gx - min_gx + 1) * stride)
            ph = float((max_gy - min_gy + 1) * stride)
            confidence = min(1.0, round(count / float(full_scale), 3))
            blobs.append(ImageBlob(category, cx, cy, pw, ph, count, confidence))

    return blobs


def blob_bearing_and_span(
    blob: ImageBlob,
    image_width: int,
    horizontal_fov: float = DEFAULT_HORIZONTAL_FOV,
) -> Tuple[float, float]:
    """Return (bearing_rad, half_angular_width_rad) for a detected image blob."""
    fx = (image_width / 2.0) / math.tan(horizontal_fov / 2.0)
    bearing = math.atan2((image_width / 2.0) - blob.cx, fx)
    half_angle = max(0.05, math.atan2(blob.pixel_width / 2.0, fx))
    return bearing, half_angle


def estimate_range_from_scan(
    bearing: float,
    half_angle: float,
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    max_range: float = DEFAULT_MAX_RANGE_M,
) -> Optional[float]:
    """Estimate object distance from LaserScan rays within the blob's angular span."""
    if not ranges or angle_increment == 0.0:
        return None
    low_angle = bearing - half_angle
    high_angle = bearing + half_angle
    upper = min(range_max, max_range)
    lower = max(range_min, 0.2)

    valid: List[float] = []
    for index, dist in enumerate(ranges):
        angle = angle_min + index * angle_increment
        if low_angle <= angle <= high_angle and math.isfinite(dist) and lower <= dist <= upper:
            valid.append(dist)

    if not valid:
        return None
    valid.sort()
    return valid[len(valid) // 4]


def project_to_map(
    cam_x: float,
    cam_y: float,
    cam_yaw: float,
    bearing: float,
    distance: float,
) -> Tuple[float, float]:
    """Project a camera-relative (bearing, distance) detection into 2D map coordinates."""
    world_angle = cam_yaw + bearing
    return (
        cam_x + distance * math.cos(world_angle),
        cam_y + distance * math.sin(world_angle),
    )


class SemanticTracker:
    """Deduplicate and smooth semantic object detections in the map frame."""

    def __init__(
        self,
        robot_id: str,
        merge_radius: float = DEFAULT_MERGE_RADIUS_M,
        min_observations: int = DEFAULT_MIN_OBSERVATIONS,
    ) -> None:
        self._robot_id = robot_id
        self._merge_radius = merge_radius
        self._min_observations = min_observations
        self._objects: List[TrackedObject] = []
        self._counter = 0

    def update(self, category: str, x: float, y: float, confidence: float) -> TrackedObject:
        """Record one detection, merging with an existing nearby object if any."""
        best: Optional[TrackedObject] = None
        best_dist = self._merge_radius
        for obj in self._objects:
            if obj.category != category:
                continue
            dist = math.hypot(obj.x - x, obj.y - y)
            if dist <= best_dist:
                best_dist = dist
                best = obj

        if best is not None:
            n = best.observations
            best.x = (best.x * n + x) / (n + 1)
            best.y = (best.y * n + y) / (n + 1)
            best.confidence = max(best.confidence, confidence)
            best.observations = n + 1
            return best

        self._counter += 1
        obj = TrackedObject(
            object_id=f"{self._robot_id}:{category}:{self._counter}",
            category=category,
            x=x,
            y=y,
            confidence=confidence,
            detected_by=self._robot_id,
            observations=1,
        )
        self._objects.append(obj)
        return obj

    def confirmed(self) -> List[TrackedObject]:
        """Return objects observed at least min_observations times."""
        return [obj for obj in self._objects if obj.observations >= self._min_observations]


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (radians) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def process_camera_frame(
    data: bytes,
    width: int,
    height: int,
    encoding: str,
    cam_x: float,
    cam_y: float,
    cam_yaw: float,
    scan_ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tracker: SemanticTracker,
    horizontal_fov: float = DEFAULT_HORIZONTAL_FOV,
) -> List[TrackedObject]:
    """Detect objects in one camera frame, localize with LaserScan, and update tracker."""
    blobs = detect_blobs(data, width, height, encoding=encoding)
    for blob in blobs:
        bearing, half_angle = blob_bearing_and_span(blob, width, horizontal_fov)
        distance = estimate_range_from_scan(
            bearing,
            half_angle,
            scan_ranges,
            angle_min,
            angle_increment,
            range_min,
            range_max,
        )
        if distance is None:
            continue
        obj_x, obj_y = project_to_map(cam_x, cam_y, cam_yaw, bearing, distance)
        tracker.update(blob.category, obj_x, obj_y, blob.confidence)
    return tracker.confirmed()


def iter_confirmed_dicts(objects: Iterable[TrackedObject]) -> List[dict]:
    """Serialize tracked objects as plain dictionaries."""
    return [
        {
            "id": obj.object_id,
            "category": obj.category,
            "x": round(obj.x, 3),
            "y": round(obj.y, 3),
            "confidence": round(obj.confidence, 3),
            "detected_by": obj.detected_by,
        }
        for obj in objects
    ]
