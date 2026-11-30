// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/object_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>
#include <string>
#include <utility>

namespace go2_semantic_mapping
{

namespace
{

double distance(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

ObjectTracker::ObjectTracker(
  std::string robot_id, double merge_radius, int min_observations, double max_miss_ratio)
: robot_id_(std::move(robot_id)),
  merge_radius_(merge_radius),
  min_observations_(min_observations),
  max_miss_ratio_(max_miss_ratio)
{
}

void ObjectTracker::integrate(const std::vector<Detection> & detections, const ViewCheck & in_view)
{
  std::set<std::string> seen;
  for (const auto & detection : detections) {
    seen.insert(update(detection, seen)->id);
  }
  for (auto & object : objects_) {
    if (seen.count(object.id) == 0 && in_view(object)) {
      ++object.misses;
    }
  }
  objects_.erase(
    std::remove_if(
      objects_.begin(), objects_.end(), [this](const TrackedObject & object) {
        return object.misses >= PRUNE_MIN_MISSES && !credible(object);
      }),
    objects_.end());
}

TrackedObject * ObjectTracker::update(
  const Detection & detection, const std::set<std::string> & taken)
{
  TrackedObject * nearest = nullptr;
  double nearest_distance = merge_radius_;
  for (auto & object : objects_) {
    const double gap = distance(object.position, detection.position);
    if (object.category == detection.category && gap <= nearest_distance &&
      taken.count(object.id) == 0)
    {
      nearest_distance = gap;
      nearest = &object;
    }
  }

  if (nearest != nullptr) {
    const double count = nearest->observations;
    nearest->position.x = (nearest->position.x * count + detection.position.x) / (count + 1.0);
    nearest->position.y = (nearest->position.y * count + detection.position.y) / (count + 1.0);
    nearest->confidence = std::max(nearest->confidence, detection.confidence);
    ++nearest->observations;
    // Each sighting outweighs one earlier miss, so an object the camera only
    // catches now and then stays: only misses with no sighting between add up.
    nearest->misses = std::max(0, nearest->misses - 1);
    return nearest;
  }

  objects_.push_back(
    {
      robot_id_ + ":" + std::string(category_name(detection.category)) + ":" +
      std::to_string(next_id_++),
      detection.category,
      detection.position,
      detection.confidence,
      1,
      0,
    });
  return &objects_.back();
}

bool ObjectTracker::credible(const TrackedObject & object) const
{
  return object.misses <= max_miss_ratio_ * object.observations;
}

bool ObjectTracker::outranked(const TrackedObject & object) const
{
  return std::any_of(
    objects_.begin(), objects_.end(), [&](const TrackedObject & other) {
      const bool seen_more = other.observations > object.observations ||
      (other.observations == object.observations && other.id < object.id);
      return other.category != object.category && credible(other) && seen_more &&
             distance(other.position, object.position) < SAME_PLACE_RADIUS;
    });
}

std::vector<TrackedObject> ObjectTracker::confirmed() const
{
  std::vector<TrackedObject> result;
  std::copy_if(
    objects_.begin(), objects_.end(), std::back_inserter(result),
    [this](const TrackedObject & object) {
      return object.observations >= min_observations_ && credible(object) && !outranked(object);
    });
  return result;
}

void ObjectTracker::reset()
{
  objects_.clear();
  next_id_ = 1;
}

const std::string & ObjectTracker::robot_id() const
{
  return robot_id_;
}

}  // namespace go2_semantic_mapping
