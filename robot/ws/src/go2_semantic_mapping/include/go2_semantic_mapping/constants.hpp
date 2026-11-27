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
  Medkit,
  Crate,
};

struct HueRange
{
  int low;
  int high;
};

struct CategoryDefinition
{
  Category category;
  std::string_view name;
  HueRange primary_hue;
  HueRange secondary_hue;
  int min_saturation;
};

inline constexpr HueRange NO_HUE{-1, -1};

inline constexpr std::array<CategoryDefinition, 4> CATEGORIES{{
  {Category::Hazard, "hazard", {0, 8}, {168, 179}, 115},
  {Category::Pillar, "pillar", {9, 25}, NO_HUE, 115},
  {Category::Medkit, "medkit", {45, 82}, NO_HUE, 90},
  {Category::Crate, "crate", {97, 127}, NO_HUE, 90},
}};

inline constexpr int MIN_VALUE = 45;
inline constexpr int MAX_CHANNEL = 255;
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
