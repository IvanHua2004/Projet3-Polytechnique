#pragma once

#include <array>
#include <cstddef>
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
};

struct CategoryDefinition
{
  Category category;
  std::string_view name;
  HueRange primary_hue;
  HueRange secondary_hue;
  int min_saturation;
  int max_saturation;
  ShapeRule shape;
};

inline constexpr int MIN_VALUE = 15;
inline constexpr int MAX_CHANNEL = 255;
inline constexpr HueRange NO_HUE{-1, -1};

inline constexpr ShapeRule EXTINGUISHER_SHAPE{1.5, 4.5, 0.4, 1.7, 0.5};
inline constexpr ShapeRule CONE_SHAPE{1.2, 4.5, 0.0, 0.65, 0.0};
inline constexpr ShapeRule CARDBOARD_SHAPE{0.1, 0.9, 0.6, 1.7, 0.7};

inline constexpr std::array<CategoryDefinition, 3> CATEGORIES{{
  {Category::Hazard, "hazard", {0, 3}, {165, 179}, 100, MAX_CHANNEL, EXTINGUISHER_SHAPE},
  {Category::Pillar, "pillar", {4, 10}, NO_HUE, 150, MAX_CHANNEL, CONE_SHAPE},
  {Category::Crate, "crate", {15, 28}, NO_HUE, 80, 200, CARDBOARD_SHAPE},
}};

inline constexpr int MIN_PIECE_AREA = 8;
inline constexpr int MIN_GROUP_HEIGHT = 12;
inline constexpr double MERGE_SIDE_GAP_RATIO = 0.5;
inline constexpr double MERGE_STACK_GAP_RATIO = 1.5;
inline constexpr double MERGE_MIN_OVERLAP_RATIO = 0.5;
inline constexpr int TAPER_BAND_DIVISOR = 4;

inline constexpr int OPENING_KERNEL_SIZE = 3;
inline constexpr int FULL_CONFIDENCE_AREA_FACTOR = 6;

inline constexpr int DEFAULT_PROCESS_WIDTH = 320;
inline constexpr int DEFAULT_MIN_BLOB_AREA = 40;
inline constexpr double DEFAULT_HORIZONTAL_FOV = 1.367;
inline constexpr double DEFAULT_MERGE_RADIUS = 1.0;
inline constexpr int DEFAULT_MIN_OBSERVATIONS = 2;
inline constexpr double DEFAULT_MAX_RANGE = 8.0;
inline constexpr double MIN_RANGE = 0.2;
inline constexpr double MIN_HALF_ANGLE = 0.05;
inline constexpr std::size_t RANGE_QUANTILE_DIVISOR = 4;

inline constexpr const char * NODE_NAME = "semantic_detector";
inline constexpr const char * DEFAULT_ROBOT_ID = "go2_1";
inline constexpr const char * DEFAULT_MAP_FRAME = "map";
inline constexpr const char * DEFAULT_CAMERA_FRAME = "camera_link";
inline constexpr const char * IMAGE_TOPIC = "rgb_image";
inline constexpr const char * SCAN_TOPIC = "scan";
inline constexpr const char * STATE_TOPIC = "state";
inline constexpr const char * OBJECTS_TOPIC = "semantic_objects";
inline constexpr const char * IMAGE_ENCODING = "bgr8";
inline constexpr double DEFAULT_PROCESS_PERIOD_SEC = 0.4;
inline constexpr double TF_TIMEOUT_SEC = 0.1;
inline constexpr double SYNC_SLOP_SEC = 0.1;
inline constexpr int SYNC_QUEUE_SIZE = 10;
inline constexpr int STATE_QUEUE_SIZE = 10;
inline constexpr int REPUBLISH_PERIOD_MS = 1000;

std::string_view category_name(Category category);

}  // namespace go2_semantic_mapping
