// Copyright 2026 INF3995-102
//
// Publish scan_slam and scan_nav from scan, around the other robots' positions
// in the shared TF tree. The geometry, and why there are two scans, is in
// go2_nav/scan_filter.hpp. slam.launch.py starts one per robot whenever there
// are other robots.
//
// Parameters:
//   other_robots    comma separated namespaces of the other robots
//   safety_radius   radius of the disc around each one. Default 0.7

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "go2_nav/scan_filter.hpp"

namespace go2_nav
{
class RobotScanFilter : public rclcpp::Node
{
public:
  explicit RobotScanFilter(const rclcpp::NodeOptions & options)
  : Node("robot_scan_filter", options),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    std::istringstream robots(declare_parameter<std::string>("other_robots", ""));
    for (std::string robot; std::getline(robots, robot, ','); ) {
      if (!robot.empty()) {
        other_robots_.push_back(robot);
      }
    }
    radius_ = declare_parameter<double>("safety_radius", 0.7);
    slam_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "scan_slam", rclcpp::SensorDataQoS());
    nav_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "scan_nav", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {on_scan(*scan);});
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    std::vector<Point> centres;
    for (const std::string & robot : other_robots_) {
      try {
        const auto translation = tf_buffer_.lookupTransform(
          scan.header.frame_id, robot + "/base_footprint",
          tf2::TimePointZero).transform.translation;
        centres.emplace_back(translation.x, translation.y);
      } catch (const tf2::TransformException &) {
        // Not up yet: nothing to mask.
      }
    }
    sensor_msgs::msg::LaserScan out = scan;
    out.ranges = mask_ranges(
      scan.ranges, scan.angle_min, scan.angle_increment, centres, radius_);
    slam_publisher_->publish(out);
    out.ranges = paint_ranges(
      scan.ranges, scan.angle_min, scan.angle_increment, centres, radius_, scan.range_min);
    nav_publisher_->publish(out);
  }

  std::vector<std::string> other_robots_;
  double radius_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr slam_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr nav_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};
}  // namespace go2_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_nav::RobotScanFilter>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
