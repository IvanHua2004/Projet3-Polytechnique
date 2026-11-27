#include "go2_semantic_mapping/semantic_detector.hpp"

#include <chrono>
#include <functional>
#include <string>
#include <utility>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.h"

namespace go2_semantic_mapping
{

SemanticDetector::SemanticDetector(const rclcpp::NodeOptions & options)
: rclcpp::Node(NODE_NAME, options),
  map_frame_(declare_parameter<std::string>("map_frame", DEFAULT_MAP_FRAME)),
  camera_frame_(declare_parameter<std::string>("camera_frame", DEFAULT_CAMERA_FRAME)),
  horizontal_fov_(declare_parameter<double>("horizontal_fov", DEFAULT_HORIZONTAL_FOV)),
  process_period_(rclcpp::Duration::from_seconds(
      declare_parameter<double>("process_period", DEFAULT_PROCESS_PERIOD_SEC))),
  tf_timeout_(rclcpp::Duration::from_seconds(TF_TIMEOUT_SEC)),
  segmenter_config_{
    static_cast<int>(declare_parameter<int>("process_width", DEFAULT_PROCESS_WIDTH)),
    static_cast<int>(declare_parameter<int>("min_blob_area", DEFAULT_MIN_BLOB_AREA))},
  tracker_(
    declare_parameter<std::string>("robot_id", DEFAULT_ROBOT_ID),
    declare_parameter<double>("merge_radius", DEFAULT_MERGE_RADIUS),
    static_cast<int>(declare_parameter<int>("min_observations", DEFAULT_MIN_OBSERVATIONS)))
{
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  publisher_ = create_publisher<SemanticObjectArray>(
    OBJECTS_TOPIC, rclcpp::QoS(1).reliable().transient_local());

  image_subscriber_.subscribe(this, IMAGE_TOPIC, rmw_qos_profile_sensor_data);
  scan_subscriber_.subscribe(this, SCAN_TOPIC, rmw_qos_profile_sensor_data);
  synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(SYNC_QUEUE_SIZE), image_subscriber_, scan_subscriber_);
  synchronizer_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(SYNC_SLOP_SEC));
  synchronizer_->registerCallback(
    std::bind(
      &SemanticDetector::on_frame, this, std::placeholders::_1, std::placeholders::_2));

  state_subscription_ = create_subscription<RobotState>(
    STATE_TOPIC, STATE_QUEUE_SIZE,
    std::bind(&SemanticDetector::on_state, this, std::placeholders::_1));

  republish_timer_ = create_wall_timer(
    std::chrono::milliseconds(REPUBLISH_PERIOD_MS),
    [this]() {publish(tracker_.confirmed());});

  RCLCPP_INFO(
    get_logger(), "Semantic detector ready for %s (camera %s, map %s)",
    tracker_.robot_id().c_str(), camera_frame_.c_str(), map_frame_.c_str());
}

void SemanticDetector::on_frame(
  const Image::ConstSharedPtr & image, const LaserScan::ConstSharedPtr & scan)
{
  const rclcpp::Time stamp(image->header.stamp);
  if (last_processed_ && stamp - *last_processed_ < process_period_) {
    return;
  }
  last_processed_ = stamp;

  const std::string & scan_frame = scan->header.frame_id;
  const auto camera_in_scan = lookup_pose(scan_frame, camera_frame_, image->header.stamp);
  const auto scan_in_map = lookup_pose(map_frame_, scan_frame, scan->header.stamp);
  if (!camera_in_scan || !scan_in_map) {
    return;
  }

  cv_bridge::CvImageConstPtr frame;
  try {
    frame = cv_bridge::toCvShare(image, IMAGE_ENCODING);
  } catch (const cv_bridge::Exception & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), REPUBLISH_PERIOD_MS, "Cannot read camera image: %s",
      error.what());
    return;
  }

  const auto points = scan_points(
    scan->ranges,
    ScanGeometry{scan->angle_min, scan->angle_increment, scan->range_min, scan->range_max});

  for (const auto & blob : segment(frame->image, segmenter_config_)) {
    const auto bearing = blob_bearing(blob.center_x, blob.width, frame->image.cols,
        horizontal_fov_);
    const auto hit = locate_from_camera(bearing, points, *camera_in_scan);
    if (hit) {
      tracker_.update(blob.category, transform_point(*scan_in_map, *hit), blob.confidence);
    }
  }

  const auto confirmed = tracker_.confirmed();
  if (!published_once_ || confirmed.size() != last_published_count_) {
    publish(confirmed);
  }
}

void SemanticDetector::on_state(const RobotState::ConstSharedPtr & message)
{
  const bool mission_starting =
    message->state == RobotState::STARTING && last_state_ != RobotState::STARTING;
  last_state_ = message->state;
  if (mission_starting) {
    tracker_.reset();
    publish({});
  }
}

std::optional<Pose2D> SemanticDetector::lookup_pose(
  const std::string & target_frame, const std::string & source_frame,
  const builtin_interfaces::msg::Time & stamp)
{
  try {
    const auto transform = tf_buffer_->lookupTransform(
      target_frame, source_frame, rclcpp::Time(stamp), tf_timeout_);
    const auto & translation = transform.transform.translation;
    const auto & rotation = transform.transform.rotation;
    return Pose2D{
      translation.x, translation.y,
      yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)};
  } catch (const tf2::TransformException & error) {
    RCLCPP_DEBUG(get_logger(), "No transform %s <- %s: %s",
      target_frame.c_str(), source_frame.c_str(), error.what());
    return std::nullopt;
  }
}

void SemanticDetector::publish(const std::vector<TrackedObject> & objects)
{
  SemanticObjectArray message;
  message.objects.reserve(objects.size());
  for (const auto & object : objects) {
    go2_msgs::msg::SemanticObject item;
    item.id = object.id;
    item.category = std::string(category_name(object.category));
    item.x = object.position.x;
    item.y = object.position.y;
    item.confidence = object.confidence;
    item.detected_by = tracker_.robot_id();
    message.objects.push_back(std::move(item));
  }
  publisher_->publish(message);
  last_published_count_ = objects.size();
  published_once_ = true;
}

}  // namespace go2_semantic_mapping

RCLCPP_COMPONENTS_REGISTER_NODE(go2_semantic_mapping::SemanticDetector)
