// Copyright 2026 INF3995-102
#pragma once

#include <array>
#include <string_view>

namespace go2_semantic_mapping
{

enum class Category
{
  Hazard,
  Pillar,
  Crate,
};

struct HueRange
{
  int low;
  int high;
};

struct ShapeRule
{
  double min_aspect;
  double max_aspect;
  double min_taper;
  double max_taper;
  double min_fill;
  double max_gaps;
};

// Real dimensions of every model of a category, in metres. The detector checks
// the LiDAR range against the blob's size in pixels: a return that would make
// the object taller or wider than these is a wall behind it, not the object.
struct SizeRule
{
  double min_height;
  double max_height;
  double min_width;
  double max_width;
  // From the face the LiDAR hits to the object's centre.
  double radius;
};

struct CategoryDefinition
{
  Category category;
  std::string_view name;
  HueRange primary_hue;
  HueRange secondary_hue;
  int min_saturation;
  int max_saturation;
  int min_value;
  ShapeRule shape;
  SizeRule size;
};

inline constexpr int MAX_CHANNEL = 255;
inline constexpr HueRange NO_HUE{-1, -1};

// The extinguisher renders very dark (median V 36 in Gazebo), the cone and
// the cardboard well above 50: dark pixels have an unreliable hue, so only
// the extinguisher's category reaches that low.
inline constexpr int EXTINGUISHER_MIN_VALUE = 15;
inline constexpr int CONE_MIN_VALUE = 40;
inline constexpr int CARDBOARD_MIN_VALUE = 30;

inline constexpr ShapeRule EXTINGUISHER_SHAPE{1.5, 4.5, 0.4, 1.7, 0.5, 1.0};
inline constexpr ShapeRule CONE_SHAPE{1.2, 4.5, 0.0, 0.65, 0.0, 1.0};
// Up to 2.0 so a cube or a tall box seen face on still counts. A box is
// its colour from top to bottom: go2_sim_world's traffic_barrel renders in
// the cardboard hue with a box's silhouette, and only its two white bands,
// 0.2 of its 0.95 m, tell it apart.
inline constexpr ShapeRule CARDBOARD_SHAPE{0.1, 2.0, 0.6, 1.7, 0.7, 0.05};

// go2_sim_world models: extinguishers 0.43 and 0.60 m tall, cones 0.76 and
// 1.09 m, boxes from a 0.45 m cube to 1.0 x 0.8 x 0.6 m and 0.6 x 0.5 x 0.9 m.
// The real heights are apart (0.43 and 0.60 m against 0.76 and 1.09 m) and the
// windows only share 0.66-0.72 m: an extinguisher whose shading reads as cone
// orange is too short to be taken for a cone.
inline constexpr SizeRule EXTINGUISHER_SIZE{0.28, 0.72, 0.06, 0.40, 0.07};
inline constexpr SizeRule CONE_SIZE{0.66, 1.35, 0.15, 0.70, 0.12};
inline constexpr SizeRule CARDBOARD_SIZE{0.30, 1.10, 0.30, 1.60, 0.30};

// Hues are OpenCV's 0-179. Each range starts where the previous one ends, so
// no orange between the cone's and the cardboard's falls through.
inline constexpr std::array<CategoryDefinition, 3> CATEGORIES{{
  {Category::Hazard, "hazard", {0, 3}, {165, 179}, 100, MAX_CHANNEL, EXTINGUISHER_MIN_VALUE,
    EXTINGUISHER_SHAPE, EXTINGUISHER_SIZE},
  {Category::Pillar, "pillar", {4, 14}, NO_HUE, 150, MAX_CHANNEL, CONE_MIN_VALUE,
    CONE_SHAPE, CONE_SIZE},
  {Category::Crate, "crate", {15, 28}, NO_HUE, 80, 200, CARDBOARD_MIN_VALUE,
    CARDBOARD_SHAPE, CARDBOARD_SIZE},
}};

inline constexpr int MIN_PIECE_AREA = 8;
inline constexpr int MIN_GROUP_HEIGHT = 12;
inline constexpr double MERGE_SIDE_GAP_RATIO = 0.5;
inline constexpr double MERGE_STACK_GAP_RATIO = 1.5;
inline constexpr double MERGE_MIN_OVERLAP_RATIO = 0.5;
inline constexpr int TAPER_BAND_DIVISOR = 4;
// Below this share of the blob's width a row counts as a gap, if the blob
// continues above and below it. The perspective edges of a box's top face
// thin out at the top and bottom only.
inline constexpr double MIN_ROW_COVERAGE = 0.25;

// 2 px clears single-pixel specks but keeps the tip of a cone 4 m away, a few
// pixels wide at 320 px: a 3 px opening erased it and the cone looked shorter.
inline constexpr int OPENING_KERNEL_SIZE = 2;
inline constexpr int FULL_CONFIDENCE_AREA_FACTOR = 6;

// Every object of interest is a textured mesh, while an obstacle dropped from
// the dashboard is one plain colour, which the user may pick close to the
// cardboard's or the cone's. Gazebo renders each flat face of such an obstacle
// in a single exact colour. Measured on renders from 1.6 to 6.5 m, the four
// most common colours cover 81 % of such a blob or more, against 22 % at most
// for the cardboard, 16 % for the cone and 54 % for the extinguisher, which
// renders so dark that its texture keeps few distinct colours. A box shows at
// most three faces, plus the shadow of something else across one.
inline constexpr int PLAIN_COLOUR_COUNT = 4;
inline constexpr double MAX_PLAIN_SHARE = 0.7;

inline constexpr int DEFAULT_PROCESS_WIDTH = 320;
inline constexpr int DEFAULT_MIN_BLOB_AREA = 40;
inline constexpr double DEFAULT_HORIZONTAL_FOV = 1.367;
inline constexpr double DEFAULT_MERGE_RADIUS = 0.8;
inline constexpr int DEFAULT_MIN_OBSERVATIONS = 3;
// A track stays confirmed while it is missed at most this many times per
// detection, counting only the frames where it was in clear view.
inline constexpr double DEFAULT_MAX_MISS_RATIO = 2.0;
// Below this many misses a track is kept, however few its detections.
inline constexpr int PRUNE_MIN_MISSES = 3;
// Two objects cannot stand closer than this: tracks of different categories
// nearer to each other are one object read two ways, the most seen one wins.
inline constexpr double SAME_PLACE_RADIUS = 0.3;
inline constexpr double DEFAULT_MAX_RANGE = 8.0;
inline constexpr double MIN_RANGE = 0.2;
// Added on each side of a blob's bearing: one Velodyne column is 0.0143 rad.
inline constexpr double BEARING_MARGIN = 0.02;
// An object stands in front of what is beside it: the furthest return just
// past each side of the blob, within this width, must lie at least
// STAND_OUT_DEPTH further back. On a wall it is as near, and the blob is
// something the LiDAR missed. Wide enough to see past an object a little
// wider in the scan than in the image, as an extinguisher's handle is.
inline constexpr double FLANK_WIDTH = 0.08;
inline constexpr double STAND_OUT_DEPTH = 0.1;

// A missed detection only counts where the detector can see the object
// whole: past 1.5 m a 1.09 m cone fits under the top of the image, and up to
// 4 m the LiDAR still returns from a 0.43 m extinguisher.
inline constexpr double MISS_MIN_RANGE = 1.5;
inline constexpr double MISS_MAX_RANGE = 4.0;
// Kept away from the image sides, where touches_border drops blobs.
inline constexpr double MISS_FOV_MARGIN = 0.1;
// A return this much nearer than the object's front hides it.
inline constexpr double OCCLUSION_TOLERANCE = 0.3;

inline constexpr const char * NODE_NAME = "semantic_detector";
inline constexpr const char * DEFAULT_ROBOT_ID = "go2_1";
inline constexpr const char * DEFAULT_MAP_FRAME = "map";
inline constexpr const char * DEFAULT_CAMERA_FRAME = "camera_link";
inline constexpr const char * IMAGE_TOPIC = "rgb_image";
inline constexpr const char * SCAN_TOPIC = "scan";
inline constexpr const char * STATE_TOPIC = "state";
inline constexpr const char * OBJECTS_TOPIC = "semantic_objects";
inline constexpr const char * IMAGE_ENCODING = "bgr8";
// Every other frame of the 5 Hz camera, with room for jitter in the stamps.
inline constexpr double DEFAULT_PROCESS_PERIOD_SEC = 0.35;
inline constexpr double TF_TIMEOUT_SEC = 0.1;
inline constexpr double SYNC_SLOP_SEC = 0.1;
inline constexpr int SYNC_QUEUE_SIZE = 10;
inline constexpr int STATE_QUEUE_SIZE = 10;
inline constexpr int REPUBLISH_PERIOD_MS = 1000;
// Moves smaller than this wait for the periodic republish.
inline constexpr double REPORT_MOVE_TOLERANCE = 0.05;

std::string_view category_name(Category category);

const CategoryDefinition & definition_of(Category category);

}  // namespace go2_semantic_mapping
