// Copyright 2026 INF3995-102
//
// The priority stop short of a drop. Every velocity command for the gait goes
// through this node, whoever sends it: Nav2 exploring or following waypoints,
// a recovery, a person driving. It finds the drops in the depth camera's cloud
// (go2_nav/cliff_detector.hpp) and takes the translation out of any command
// that heads for one (go2_nav/cliff_guard.hpp), for as long as it does.
//
// The gait keeps walking on the last command it was given, so a command that
// was fine when it was sent is checked again at every look and every tick, and
// overridden as soon as it is not.
//
// With the camera silent it cannot tell, so it lets no translation through
// either: a robot that cannot look does not walk. A cloud a second late does
// that for a moment, unannounced; three seconds of silence are a fault, and
// raise an alert.
//
// Topics, relative so they follow the robot's namespace:
//   cloud         in   the depth camera's organized cloud
//   cmd_vel       in   what anyone wants the robot to do
//   cmd_vel_safe  out  what the gait is given
//   cliff_edges   out  the edges it remembers, as points for the costmaps
//   safety_alert  out  one go2_msgs/SafetyAlert as a stop begins, with where
//                      the edge is in the shared map
//   cliff_stop    out  the same, at most once a second for as long as a
//                      command for the robot to walk is held: what the
//                      explorer drops its goal on
//
// Parameters:
//   robot_id         name the alerts carry
//   target_frame     gravity-aligned frame on the ground under the robot.
//                    Default base_footprint
//   odom_frame       frame the edges are remembered in. Default odom
//   map_frame        shared frame alerts give the edge's position in.
//                    Default map
//   horizontal_fov   of the depth camera, in radians, as in
//                    realsense_d455.xacro. Default 1.489
//   sensor_timeout   how old the last look may be before the robot is held
//                    still, in seconds. Default 1.0
//   max_slope_deg    steepest slope walked down. Default 17
//   max_step         deepest step walked down, in m. Default 0.15
//   stop_distance    how near the robot's centre comes to an edge, in m.
//                    Default 0.9
//   half_width       half the lane the robot sweeps, in m. Default 0.4

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <go2_msgs/msg/safety_alert.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/utils.hpp>

#include "go2_nav/cliff_detector.hpp"
#include "go2_nav/cliff_guard.hpp"

namespace go2_nav
{
namespace
{
using go2_msgs::msg::SafetyAlert;
using namespace std::chrono_literals;

// Height the remembered edges are published at, in metres: inside the band
// the costmaps read.
constexpr float EDGE_MARK_HEIGHT = 0.3F;
// A stop that resumes within this long is the same stop, not a new alert.
constexpr double SAME_STOP = 5.0;
// How long the camera has to stay silent before the operator is told, in
// seconds. Two robots exploring for eight minutes had one cloud arrive more
// than a second late, under load: worth holding the robot for, not an alert.
constexpr double SILENT_ALERT = 3.0;
// Cosine of the tilt past which a look is not read: 35 degrees.
constexpr double TILTED = 0.82;
// A held command walking slower than this, in m/s, does not tell the
// explorer its goal lies over a drop: MPPI's turns carry a little speed.
constexpr double WALKING = 0.05;
// How often a held command is reported on cliff_stop, in seconds.
constexpr double CLIFF_STOP_PERIOD = 1.0;
// How far the camera's image may be from what horizontal_fov says, in
// radians, before the node says so.
constexpr double FOV_TOLERANCE = 0.035;

tf2::Transform to_tf(const geometry_msgs::msg::TransformStamped & stamped)
{
  const auto & t = stamped.transform;
  return tf2::Transform(
    tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
    tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}
}  // namespace

class CliffGuardNode : public rclcpp::Node
{
public:
  explicit CliffGuardNode(const rclcpp::NodeOptions & options)
  : Node("cliff_guard", options),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    memory_(GuardParameters{})
  {
    robot_id_ = declare_parameter<std::string>("robot_id", "");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    horizontal_fov_ = declare_parameter<double>("horizontal_fov", 1.489);
    sensor_timeout_ = declare_parameter<double>("sensor_timeout", 1.0);
    cliff_.max_slope = std::tan(declare_parameter<double>("max_slope_deg", 17.0) * M_PI / 180.0);
    cliff_.max_step = declare_parameter<double>("max_step", cliff_.max_step);
    guard_.stop_distance = declare_parameter<double>("stop_distance", guard_.stop_distance);
    guard_.half_width = declare_parameter<double>("half_width", guard_.half_width);
    memory_ = EdgeMemory(guard_);

    // The cloud waits on its transform; commands must not wait behind it.
    looking_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    commanding_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions look_options;
    look_options.callback_group = looking_;
    rclcpp::SubscriptionOptions command_options;
    command_options.callback_group = commanding_;

    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 10);
    edges_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("cliff_edges", 5);
    alert_publisher_ = create_publisher<SafetyAlert>("safety_alert", 10);
    cliff_stop_publisher_ = create_publisher<SafetyAlert>("cliff_stop", 10);
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {on_cloud(*cloud);},
      look_options);
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr command) {on_command(*command);},
      command_options);
    tick_ = create_wall_timer(50ms, [this]() {check_standing_command();}, commanding_);
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    if (cloud.height < 2 || cloud.width < 2) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "the depth camera's cloud is not organized (%u x %u): no drop can be found in it",
        cloud.width, cloud.height);
      return;
    }
    tf2::Transform to_target;
    tf2::Transform to_odom;
    try {
      // At the cloud's own time when the transform is in by then, the latest
      // otherwise, for the reasons ground_filter_node.cpp gives.
      try {
        to_target = to_tf(
          tf_buffer_.lookupTransform(
            target_frame_, cloud.header.frame_id, tf2_ros::fromMsg(cloud.header.stamp),
            tf2::durationFromSec(0.1)));
      } catch (const tf2::TransformException &) {
        to_target = to_tf(
          tf_buffer_.lookupTransform(target_frame_, cloud.header.frame_id, tf2::TimePointZero));
      }
      try {
        to_odom = to_tf(
          tf_buffer_.lookupTransform(
            odom_frame_, target_frame_, tf2_ros::fromMsg(cloud.header.stamp)));
      } catch (const tf2::TransformException &) {
        to_odom = to_tf(tf_buffer_.lookupTransform(odom_frame_, target_frame_, tf2::TimePointZero));
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "dropping a look: %s", error.what());
      return;
    }

    // A body tilted past 35 degrees is falling or fallen: what its camera
    // sees then says nothing about the ground. In simulation a robot on its
    // side reported a drop beside its fall.
    if ((to_target.getBasis() * tf2::Vector3(0.0, 0.0, 1.0)).z() < TILTED) {
      const std::lock_guard<std::mutex> lock(mutex_);
      last_look_ = rclcpp::Time(cloud.header.stamp, get_clock()->get_clock_type());
      return;
    }

    const std::size_t width = cloud.width;
    const std::size_t height = cloud.height;
    const double focal = static_cast<double>(width) / 2 / std::tan(horizontal_fov_ / 2);
    const tf2::Matrix3x3 & turn = to_target.getBasis();
    std::vector<DepthRay> rays;
    rays.reserve(width * height);
    double worst_fit = 0.0;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (std::size_t index = 0; index < width * height; ++index, ++x, ++y, ++z) {
      // Where this pixel looks, in the camera's frame: x ahead, y left, z up,
      // the first row the top one.
      const double left =
        (static_cast<double>(width) / 2 - (static_cast<double>(index % width) + 0.5)) / focal;
      const double up =
        (static_cast<double>(height) / 2 - (static_cast<double>(index / width) + 0.5)) / focal;
      const tf2::Vector3 pixel = tf2::Vector3(1.0, left, up).normalized();
      DepthRay ray;
      tf2::Vector3 direction = pixel;
      if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
        const tf2::Vector3 point(*x, *y, *z);
        ray.range = point.length();
        if (ray.range > 1e-6) {
          direction = point / ray.range;
          worst_fit = std::max(worst_fit, direction.angle(pixel));
        } else {
          ray.range = std::numeric_limits<double>::quiet_NaN();
        }
      } else if (*x > 0.0 && std::isinf(*x)) {
        // Past the far clip: nothing was there.
        ray.range = std::numeric_limits<double>::infinity();
      } else {
        ray.range = std::numeric_limits<double>::quiet_NaN();
      }
      const tf2::Vector3 turned = turn * direction;
      ray.direction = {turned.x(), turned.y(), turned.z()};
      rays.push_back(ray);
    }
    if (worst_fit > FOV_TOLERANCE) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "the cloud's pixels are up to %.1f degrees from where horizontal_fov = %.3f puts them: "
        "a drop that returns nothing will be misplaced", worst_fit * 180.0 / M_PI,
        horizontal_fov_);
    }

    const tf2::Vector3 & origin = to_target.getOrigin();
    const CliffScan scan = find_cliffs(
      {origin.x(), origin.y(), origin.z()}, rays, width, height, cliff_);

    // Into the odometry frame, where they stay put as the robot moves.
    const double yaw = tf2::getYaw(to_odom.getRotation());
    std::vector<Point> edges;
    edges.reserve(scan.edges.size());
    for (const CliffEdge & edge : scan.edges) {
      const tf2::Vector3 placed = to_odom * tf2::Vector3(edge.x, edge.y, 0.0);
      edges.emplace_back(placed.x(), placed.y());
    }
    std::vector<GroundReach> ground = scan.ground;
    for (GroundReach & reach : ground) {
      reach.azimuth += yaw;
    }
    const tf2::Vector3 camera = to_odom * tf2::Vector3(origin.x(), origin.y(), 0.0);
    const tf2::Vector3 & robot = to_odom.getOrigin();

    std::vector<Point> remembered;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      memory_.update(edges, {camera.x(), camera.y()}, ground, {robot.x(), robot.y()});
      remembered = memory_.edges();
      last_look_ = rclcpp::Time(cloud.header.stamp, get_clock()->get_clock_type());
    }
    publish_edges(remembered, cloud.header.stamp);
    check_standing_command();
  }

  void publish_edges(
    const std::vector<Point> & edges, const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp = stamp;
    out.header.frame_id = odom_frame_;
    sensor_msgs::PointCloud2Modifier modifier(out);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(edges.size());
    sensor_msgs::PointCloud2Iterator<float> x(out, "x");
    sensor_msgs::PointCloud2Iterator<float> y(out, "y");
    sensor_msgs::PointCloud2Iterator<float> z(out, "z");
    for (const Point & edge : edges) {
      *x = static_cast<float>(edge.first);
      *y = static_cast<float>(edge.second);
      *z = EDGE_MARK_HEIGHT;
      ++x;
      ++y;
      ++z;
    }
    edges_publisher_->publish(out);
  }

  void on_command(const geometry_msgs::msg::Twist & command)
  {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      standing_command_ = command;
    }
    geometry_msgs::msg::Twist out = command;
    if (stopped(command)) {
      out.linear.x = 0.0;
      out.linear.y = 0.0;
    }
    command_publisher_->publish(out);
  }

  // The gait is still acting on the last command: stop it if that command
  // has come to head for a drop since it was let through.
  void check_standing_command()
  {
    std::optional<geometry_msgs::msg::Twist> command;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      command = standing_command_;
    }
    if (command && stopped(*command)) {
      command->linear.x = 0.0;
      command->linear.y = 0.0;
      command_publisher_->publish(*command);
    }
  }

  // Whether the command's translation has to be taken out, alerting when a
  // stop begins.
  bool stopped(const geometry_msgs::msg::Twist & command)
  {
    const Velocity velocity{command.linear.x, command.linear.y, command.angular.z};
    if (std::hypot(velocity.x, velocity.y) < guard_.min_speed) {
      return false;
    }
    const rclcpp::Time now = get_clock()->now();
    std::vector<Point> edges;
    bool looked = false;
    double quiet_for = 0.0;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      looked = last_look_.has_value();
      quiet_for = looked ? (now - *last_look_).seconds() : 0.0;
      edges = memory_.edges();
    }
    const bool silent = !looked || quiet_for > sensor_timeout_;
    std::optional<double> ahead;
    bool lost = false;
    tf2::Vector3 edge_in_odom;
    if (!silent && !edges.empty()) {
      try {
        const tf2::Transform pose = to_tf(
          tf_buffer_.lookupTransform(odom_frame_, target_frame_, tf2::TimePointZero));
        const double yaw = tf2::getYaw(pose.getRotation());
        ahead = edge_ahead(
          {pose.getOrigin().x(), pose.getOrigin().y(), yaw}, velocity, edges, guard_);
        if (ahead) {
          const double heading = yaw + std::atan2(velocity.y, velocity.x);
          edge_in_odom = pose.getOrigin() +
            tf2::Vector3(std::cos(heading), std::sin(heading), 0.0) * *ahead;
        }
      } catch (const tf2::TransformException &) {
        lost = true;
      }
    }
    if (!silent && !lost && !ahead) {
      return false;
    }
    if (!looked) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "holding the robot still until the depth camera's first look");
    } else if (ahead) {
      SafetyAlert message;
      message.robot_id = robot_id_;
      message.cause = SafetyAlert::CLIFF;
      message.stamp = now;
      message.distance = static_cast<float>(*ahead);
      try {
        const tf2::Vector3 edge = to_tf(
          tf_buffer_.lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero)) * edge_in_odom;
        message.has_position = true;
        message.x = edge.x();
        message.y = edge.y();
      } catch (const tf2::TransformException &) {
        // No map yet: the alert goes without a position.
      }
      if (std::hypot(velocity.x, velocity.y) >= WALKING &&
        (!last_cliff_stop_ || (now - *last_cliff_stop_).seconds() >= CLIFF_STOP_PERIOD))
      {
        last_cliff_stop_ = now;
        cliff_stop_publisher_->publish(message);
      }
      alert(message);
    } else if (lost) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "holding the robot still: edges are remembered, but not where the robot is among them");
    } else if (quiet_for > SILENT_ALERT) {
      SafetyAlert message;
      message.robot_id = robot_id_;
      message.cause = SafetyAlert::SENSOR_SILENT;
      message.stamp = now;
      alert(message);
    } else {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "holding the robot still: the depth camera's last look is %.1f s old", quiet_for);
    }
    return true;
  }

  // Published once as a stop begins: a stop that resumes within SAME_STOP of
  // the last, for the same cause, is the same stop.
  void alert(const SafetyAlert & message)
  {
    const rclcpp::Time now(message.stamp, get_clock()->get_clock_type());
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      const bool same_stop = last_stop_ && last_cause_ == message.cause &&
        (now - *last_stop_).seconds() < SAME_STOP;
      last_stop_ = now;
      last_cause_ = message.cause;
      if (same_stop) {
        return;
      }
    }
    alert_publisher_->publish(message);
    if (message.cause == SafetyAlert::CLIFF) {
      RCLCPP_WARN(
        get_logger(), "drop %.2f m ahead, its edge at (%.2f, %.2f) in %s: stopping, whatever "
        "the command", message.distance, message.x, message.y,
        message.has_position ? map_frame_.c_str() : "no map yet");
    } else {
      RCLCPP_WARN(
        get_logger(), "the depth camera has gone quiet: stopping until it looks again");
    }
  }

  std::string robot_id_;
  std::string target_frame_;
  std::string odom_frame_;
  std::string map_frame_;
  double horizontal_fov_;
  double sensor_timeout_;
  CliffParameters cliff_;
  GuardParameters guard_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  EdgeMemory memory_;
  std::optional<rclcpp::Time> last_look_;
  std::optional<geometry_msgs::msg::Twist> standing_command_;
  std::optional<rclcpp::Time> last_stop_;
  std::optional<rclcpp::Time> last_cliff_stop_;
  uint8_t last_cause_{SafetyAlert::CLIFF};

  rclcpp::CallbackGroup::SharedPtr looking_;
  rclcpp::CallbackGroup::SharedPtr commanding_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr edges_publisher_;
  rclcpp::Publisher<SafetyAlert>::SharedPtr alert_publisher_;
  rclcpp::Publisher<SafetyAlert>::SharedPtr cliff_stop_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::TimerBase::SharedPtr tick_;
};
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  const auto node = std::make_shared<go2_nav::CliffGuardNode>(rclcpp::NodeOptions());
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
