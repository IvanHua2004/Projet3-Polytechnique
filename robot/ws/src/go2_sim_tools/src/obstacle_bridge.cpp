// Copyright 2026 INF3995-102
// The "Ajout d'obstacles" node of the architecture (R.F.18).

#include <gz/msgs/pose_v.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <exception>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <go2_msgs/srv/remove_obstacle.hpp>
#include <go2_msgs/srv/spawn_obstacle.hpp>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "go2_sim_tools/obstacle_request.hpp"
#include "go2_sim_tools/spawner.hpp"
#include "go2_sim_tools/world_geometry.hpp"

namespace go2_sim_tools
{
namespace
{
using namespace std::chrono_literals;
using go2_msgs::srv::RemoveObstacle;
using go2_msgs::srv::SpawnObstacle;

constexpr char GROUND_TRUTH[] = "odom/ground_truth";

constexpr double HISTORY = 3.0;

constexpr int SPAWN_ATTEMPTS = 20;

constexpr uint64_t PANEL_UPDATES_PER_SECOND = 2;
}  // namespace

class ObstacleBridge : public rclcpp::Node
{
public:
  ObstacleBridge()
  : Node("obstacle_bridge")
  {
    const std::string world_file = declare_parameter<std::string>("world_file", std::string());
    if (world_file.empty()) {
      throw std::runtime_error("the world_file parameter is required");
    }
    world_ = read_world(world_file);
    spawner_ = std::make_unique<Spawner>(world_.name);

    gz::transport::SubscribeOptions options;
    options.SetMsgsPerSec(PANEL_UPDATES_PER_SECOND);
    gz_node_.Subscribe(
      "/world/" + world_.name + "/pose/info", &ObstacleBridge::on_poses, this, options);
    discover();
    discovery_ = create_wall_timer(2s, [this]() {discover();});
    spawn_service_ = create_service<SpawnObstacle>(
      "/spawn_obstacle",
      [this](
        const std::shared_ptr<SpawnObstacle::Request> request,
        std::shared_ptr<SpawnObstacle::Response> response) {spawn(*request, *response);});
    remove_service_ = create_service<RemoveObstacle>(
      "/remove_obstacle",
      [this](
        const std::shared_ptr<RemoveObstacle::Request> request,
        std::shared_ptr<RemoveObstacle::Response> response) {remove(*request, *response);});
    RCLCPP_INFO(
      get_logger(), "adding obstacles to world %s through /spawn_obstacle and /remove_obstacle",
      world_.name.c_str());
  }

private:
  void discover()
  {
    const std::string suffix = std::string("/") + GROUND_TRUTH;
    for (const auto & [topic, types] : get_topic_names_and_types()) {
      if (topic.size() < suffix.size() ||
        topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) != 0 ||
        robots_.count(topic))
      {
        continue;
      }
      std::string id = topic.substr(0, topic.size() - suffix.size());
      if (!id.empty() && id.front() == '/') {
        id.erase(0, 1);
      }
      robots_[topic].id = id;
      robots_[topic].subscription = create_subscription<nav_msgs::msg::Odometry>(
        topic, 10, [this, topic](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          on_odom(topic, *msg);
        });
      RCLCPP_INFO(get_logger(), "following %s", topic.c_str());
    }
  }

  void on_odom(const std::string & topic, const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const double now = get_clock()->now().seconds();
    auto & samples = robots_[topic].samples;
    samples.push_back(
      {now, p.x, p.y, tf2::getYaw(msg.pose.pose.orientation),
        std::hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)});
    while (!samples.empty() && samples.front().t < now - HISTORY) {
      samples.pop_front();
    }
  }

  void on_poses(const gz::msgs::Pose_V & poses)
  {
    std::vector<Shape> panel;
    for (const auto & pose : poses.pose()) {
      const auto shape = bridge::panel_obstacle(
        pose.name(), pose.position().x(), pose.position().y(),
        gz::msgs::Convert(pose.orientation()).Yaw());
      if (shape) {
        panel.push_back(*shape);
      }
    }
    const std::lock_guard<std::mutex> lock(panel_mutex_);
    if (panel.size() != panel_.size()) {
      RCLCPP_INFO(get_logger(), "%zu obstacles dropped from the Gazebo window", panel.size());
    }
    panel_ = std::move(panel);
  }

  std::vector<Shape> panel()
  {
    const std::lock_guard<std::mutex> lock(panel_mutex_);
    return panel_;
  }

  void spawn(const SpawnObstacle::Request & in, SpawnObstacle::Response & out)
  {
    bridge::Request request;
    request.robot_id = in.robot_id;
    request.at_position = in.at_position;
    request.x = in.x;
    request.y = in.y;
    request.shape = in.shape;
    request.color = in.color;
    request.size = in.size;
    request.height = in.height;
    request.lead = in.lead;
    request.offset = in.offset;
    request.force = in.force;
    request.model = in.model;
    if (!request.model.empty()) {
      request.model_reach = model_reach(request.model).value_or(0.0);
    }

    std::vector<std::string> known;
    std::vector<Point> positions;
    for (const auto & [topic, robot] : robots_) {
      if (robot.subscription->get_publisher_count() == 0) {
        continue;
      }
      known.push_back(robot.id);
      if (!robot.samples.empty()) {
        positions.emplace_back(robot.samples.back().x, robot.samples.back().y);
      }
    }
    std::vector<avoidance::Sample> samples;
    if (!request.at_position) {
      const auto [chosen, why] = bridge::choose_robot(request.robot_id, known);
      if (!chosen) {
        refuse(out, why);
        return;
      }
      for (const auto & [topic, robot] : robots_) {
        if (robot.id == *chosen) {
          samples.assign(robot.samples.begin(), robot.samples.end());
        }
      }
    }

    RCLCPP_INFO(
      get_logger(), "spawn request: %s, %s %s, size %.2f, height %.2f, lead %.2f, offset %.2f%s",
      request.at_position ?
      ("at (" + fixed(request.x, 2) + ", " + fixed(request.y, 2) + ")").c_str() :
      ("in front of " + (request.robot_id.empty() ? std::string("the only robot") :
      request.robot_id)).c_str(),
      request.color.empty() ? "orange" : request.color.c_str(),
      !request.model.empty() ? request.model.c_str() :
      request.shape.empty() ? "box" : request.shape.c_str(), request.size, request.height,
      request.lead, request.offset, request.force ? ", forced" : "");
    std::vector<Shape> dropped = registry_.shapes();
    const std::vector<Shape> from_panel = panel();
    dropped.insert(dropped.end(), from_panel.begin(), from_panel.end());
    const bridge::Placement placement =
      bridge::place(request, samples, world_, positions, dropped, registry_.candidate());
    if (!placement.shape) {
      refuse(out, placement.reason);
      return;
    }

    Shape shape = *placement.shape;
    bool spawned = false;
    for (int attempt = 0; attempt < SPAWN_ATTEMPTS && !spawned; ++attempt) {
      shape.name = registry_.candidate(attempt);
      spawned = placement.model.empty() ?
        spawner_->spawn(shape, placement.height, placement.color) :
        spawner_->spawn_model(shape, placement.model);
      if (!spawner_->answered()) {
        break;
      }
    }
    const std::string name = shape.name;
    if (!spawned) {
      refuse(
        out, spawner_->answered() ? "Gazebo a refusé l'obstacle dans le monde " + world_.name :
        "Gazebo ne répond pas : le monde " + world_.name + " tourne-t-il ?");
      return;
    }
    registry_.add(shape);
    out.success = true;
    out.name = name;
    out.x = shape.x;
    out.y = shape.y;
    out.message = "ajouté " + name + " en (" + fixed(out.x, 2) + ", " + fixed(out.y, 2) + ")";
    RCLCPP_INFO(get_logger(), "%s", out.message.c_str());
  }

  void remove(const RemoveObstacle::Request & in, RemoveObstacle::Response & out)
  {
    const auto [names, why] = registry_.to_remove(in.name, panel());
    if (!why.empty()) {
      out.success = false;
      out.message = why;
      return;
    }
    std::vector<std::string> failed;
    for (const std::string & name : names) {
      if (spawner_->remove(name)) {
        registry_.forget(name);
        const std::lock_guard<std::mutex> lock(panel_mutex_);
        panel_.erase(
          std::remove_if(
            panel_.begin(), panel_.end(), [&](const Shape & shape) {return shape.name == name;}),
          panel_.end());
      } else {
        failed.push_back(name);
      }
    }
    out.success = failed.empty();
    out.message = std::to_string(names.size() - failed.size()) + " obstacle" +
      (names.size() - failed.size() == 1 ? " retiré" : "s retirés");
    for (const std::string & name : failed) {
      out.message += " ; Gazebo a refusé de retirer " + name;
    }
    RCLCPP_INFO(get_logger(), "%s", out.message.c_str());
  }

  void refuse(SpawnObstacle::Response & out, const std::string & why)
  {
    out.success = false;
    out.message = why;
    RCLCPP_WARN(get_logger(), "spawn refused: %s", why.c_str());
  }

  struct Robot
  {
    std::string id;
    std::deque<avoidance::Sample> samples;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription;
  };

  World world_;
  std::unique_ptr<Spawner> spawner_;
  bridge::Registry registry_;
  std::mutex panel_mutex_;
  std::vector<Shape> panel_;

  gz::transport::Node gz_node_;
  std::map<std::string, Robot> robots_;
  rclcpp::TimerBase::SharedPtr discovery_;
  rclcpp::Service<SpawnObstacle>::SharedPtr spawn_service_;
  rclcpp::Service<RemoveObstacle>::SharedPtr remove_service_;
};
}  // namespace go2_sim_tools

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<go2_sim_tools::ObstacleBridge>());
  } catch (const std::exception & error) {
    std::cerr << "obstacle_bridge: " << error.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
