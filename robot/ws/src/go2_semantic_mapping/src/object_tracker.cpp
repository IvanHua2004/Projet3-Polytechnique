#include "go2_semantic_mapping/object_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <utility>

namespace go2_semantic_mapping
{

ObjectTracker::ObjectTracker(std::string robot_id, double merge_radius, int min_observations)
: robot_id_(std::move(robot_id)),
  merge_radius_(merge_radius),
  min_observations_(min_observations)
{
}

const TrackedObject & ObjectTracker::update(
  Category category, const Point2D & position, double confidence)
{
  TrackedObject * nearest = nullptr;
  double nearest_distance = merge_radius_;
  for (auto & object : objects_) {
    if (object.category != category) {
      continue;
    }
    const double distance = std::hypot(
      object.position.x - position.x, object.position.y - position.y);
    if (distance <= nearest_distance) {
      nearest_distance = distance;
      nearest = &object;
    }
  }

  if (nearest != nullptr) {
    const double count = nearest->observations;
    nearest->position.x = (nearest->position.x * count + position.x) / (count + 1.0);
    nearest->position.y = (nearest->position.y * count + position.y) / (count + 1.0);
    nearest->confidence = std::max(nearest->confidence, confidence);
    ++nearest->observations;
    return *nearest;
  }

  objects_.push_back(
    {
      robot_id_ + ":" + std::string(category_name(category)) + ":" + std::to_string(next_id_++),
      category,
      position,
      confidence,
      1,
    });
  return objects_.back();
}

std::vector<TrackedObject> ObjectTracker::confirmed() const
{
  std::vector<TrackedObject> result;
  std::copy_if(
    objects_.begin(), objects_.end(), std::back_inserter(result),
    [this](const TrackedObject & object) {return object.observations >= min_observations_;});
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
