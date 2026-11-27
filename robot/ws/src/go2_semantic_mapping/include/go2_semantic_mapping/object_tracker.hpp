#pragma once

#include <string>
#include <vector>

#include "go2_semantic_mapping/constants.hpp"
#include "go2_semantic_mapping/localization.hpp"

namespace go2_semantic_mapping
{

struct TrackedObject
{
  std::string id;
  Category category;
  Point2D position;
  double confidence;
  int observations;
};

class ObjectTracker
{
public:
  ObjectTracker(
    std::string robot_id, double merge_radius = DEFAULT_MERGE_RADIUS,
    int min_observations = DEFAULT_MIN_OBSERVATIONS);

  const TrackedObject & update(Category category, const Point2D & position, double confidence);
  std::vector<TrackedObject> confirmed() const;
  void reset();
  const std::string & robot_id() const;

private:
  std::string robot_id_;
  double merge_radius_;
  int min_observations_;
  std::vector<TrackedObject> objects_;
  int next_id_{1};
};

}  // namespace go2_semantic_mapping
