// Copyright 2026 INF3995-102
//
// Publish cloud_out, the Velodyne cloud with the ground taken out, from
// cloud_in. How the ground is told apart, and why, is in
// go2_nav/ground_filter.hpp. scan_converter.launch.py starts one per robot,
// ahead of pointcloud_to_laserscan; the costmaps and the collision monitor
// read its output too.
//
// Parameters:
//   target_frame       gravity-aligned frame on the ground under the robot,
//                      which the output is in. Default base_footprint
//   transform_timeout  how long to wait for the cloud's transform, in seconds,
//                      before using the latest one instead. Default 0.1
//   max_slope_deg      steepest slope still ground. Default 20
//   self_radius        points closer are the robot itself, in m. Default 0.45
//   columns            columns the full turn is split into. Default 440

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "go2_nav/ground_filter.hpp"

namespace go2_nav
{
class GroundFilterNode : public rclcpp::Node
{
public:
  explicit GroundFilterNode(const rclcpp::NodeOptions & options)
  : Node("ground_filter", options),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");
    timeout_ = declare_parameter<double>("transform_timeout", 0.1);
    parameters_.max_slope =
      std::tan(declare_parameter<double>("max_slope_deg", 20.0) * M_PI / 180.0);
    parameters_.self_radius = declare_parameter<double>("self_radius", parameters_.self_radius);
    parameters_.columns =
      static_cast<int>(declare_parameter<int>("columns", parameters_.columns));

    // Reliable, as the Gazebo bridge publishes the raw cloud: RViz and every
    // best-effort reader can both take it.
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_out", 5);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud_in", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {on_cloud(*cloud);});
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    ++clouds_;
    geometry_msgs::msg::TransformStamped stamped;
    try {
      // At the cloud's own time: the body tilts several degrees a stride, and
      // a transform from another moment tilts the ground with it.
      stamped = tf_buffer_.lookupTransform(
        target_frame_, cloud.header.frame_id, tf2_ros::fromMsg(cloud.header.stamp),
        tf2::durationFromSec(timeout_));
    } catch (const tf2::TransformException &) {
      // The transform is late, as one robot's often was under a loaded
      // simulation. A scan from the latest one, a stride's tilt off at worst,
      // which the slope test allows for, beats a hole in the scans.
      try {
        stamped = tf_buffer_.lookupTransform(
          target_frame_, cloud.header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "dropping a cloud: %s", error.what());
        return;
      }
      ++late_;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 30000,
        "%zu of %zu clouds so far placed with the latest transform, theirs being late",
        late_, clouds_);
    }
    const auto & t = stamped.transform;
    const tf2::Transform to_target(
      tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
      tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));

    std::vector<Point3> points;
    points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
        continue;
      }
      const tf2::Vector3 p = to_target * tf2::Vector3(*x, *y, *z);
      points.push_back({p.x(), p.y(), p.z()});
    }

    GroundFilterParameters parameters = parameters_;
    parameters.sensor_x = to_target.getOrigin().x();
    parameters.sensor_y = to_target.getOrigin().y();
    const GroundSplit split = split_ground(points, parameters);

    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp = cloud.header.stamp;
    out.header.frame_id = target_frame_;
    sensor_msgs::PointCloud2Modifier modifier(out);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(split.obstacles.size());
    sensor_msgs::PointCloud2Iterator<float> out_x(out, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(out, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(out, "z");
    for (const Point3 & p : split.obstacles) {
      *out_x = static_cast<float>(p.x);
      *out_y = static_cast<float>(p.y);
      *out_z = static_cast<float>(p.z);
      ++out_x;
      ++out_y;
      ++out_z;
    }
    publisher_->publish(out);
  }

  std::string target_frame_;
  double timeout_;
  GroundFilterParameters parameters_;
  std::size_t clouds_{0};
  std::size_t late_{0};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_nav::GroundFilterNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
