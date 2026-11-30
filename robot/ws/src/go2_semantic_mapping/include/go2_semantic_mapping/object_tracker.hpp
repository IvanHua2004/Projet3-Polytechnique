// Copyright 2026 INF3995-102
#pragma once

#include <functional>
#include <set>
#include <string>
#include <vector>

#include "go2_semantic_mapping/constants.hpp"
#include "go2_semantic_mapping/localization.hpp"

namespace go2_semantic_mapping
{

struct Detection
{
  Category category;
  Point2D position;
  double confidence;
};

struct TrackedObject
{
  std::string id;
  Category category;
  Point2D position;
  double confidence;
  int observations;
  // Frames where the object was in clear view and not detected.
  int misses;
};

class ObjectTracker
{
public:
  using ViewCheck = std::function<bool (const TrackedObject &)>;

  ObjectTracker(
    std::string robot_id, double merge_radius = DEFAULT_MERGE_RADIUS,
    int min_observations = DEFAULT_MIN_OBSERVATIONS,
    double max_miss_ratio = DEFAULT_MAX_MISS_RATIO);

  // Adds one frame's detections. Each track left undetected counts a miss
  // when in_view says the camera should have seen it; tracks missed far more
  // often than seen are forgotten, which is how a ghost goes away.
  void integrate(const std::vector<Detection> & detections, const ViewCheck & in_view);
  std::vector<TrackedObject> confirmed() const;
  void reset();
  const std::string & robot_id() const;

private:
  // Into the nearest track of its category not yet updated this frame.
  TrackedObject * update(const Detection & detection, const std::set<std::string> & taken);
  bool credible(const TrackedObject & object) const;
  bool outranked(const TrackedObject & object) const;

  std::string robot_id_;
  double merge_radius_;
  int min_observations_;
  double max_miss_ratio_;
  std::vector<TrackedObject> objects_;
  int next_id_{1};
};

}  // namespace go2_semantic_mapping
