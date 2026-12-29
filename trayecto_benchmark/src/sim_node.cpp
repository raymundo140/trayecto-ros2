// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// sim_node — plays a scenario of the benchmark in real time: it publishes the
// laser scan and the robot pose, and where the people really are. It lets the
// whole framework be tried without a robot.
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "trayecto_benchmark/scenarios.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace trayecto_benchmark
{

class SimNode : public rclcpp::Node
{
public:
  SimNode()
  : rclcpp::Node("trayecto_sim"), broadcaster_(*this)
  {
    name_ = declare_parameter<std::string>("scenario", "groups");
    seed_ = static_cast<std::uint32_t>(declare_parameter<std::int64_t>("seed", 1));
    lidar_.rays = static_cast<int>(declare_parameter<std::int64_t>("rays", 1440));
    lidar_.noise_std_m = declare_parameter<double>("noise_m", 0.01);
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");
    laser_frame_ = declare_parameter<std::string>("laser_frame", "laser");
    const double speed = declare_parameter<double>("speed", 1.0);
    if (lidar_.rays < 10 || !(speed > 0.0)) {
      throw std::invalid_argument("rays must be at least 10 and speed greater than 0");
    }
    scenario_.emplace(makeScenario(name_, seed_, lidar_));

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    truth_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("ground_truth", 5);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(0.1 / speed), [this]() {publish();});
    RCLCPP_INFO(
      get_logger(), "Playing scenario '%s' (%.0f s, repeated).", name_.c_str(),
      scenario_->duration_s);
  }

private:
  void publish()
  {
    if (played_s_ >= scenario_->duration_s) {
      scenario_.emplace(makeScenario(name_, ++seed_, lidar_));
      played_s_ = 0.0;
      RCLCPP_INFO(get_logger(), "Scenario repeated with other random values.");
    }
    const SimulatedScan s = scenario_->simulator.next();
    played_s_ = s.stamp;
    const rclcpp::Time stamp = now();

    if (s.pose) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp;
      t.header.frame_id = fixed_frame_;
      t.child_frame_id = laser_frame_;
      t.transform.translation.x = s.pose->x;
      t.transform.translation.y = s.pose->y;
      t.transform.rotation.z = std::sin(0.5 * s.pose->yaw);
      t.transform.rotation.w = std::cos(0.5 * s.pose->yaw);
      broadcaster_.sendTransform(t);
    }

    const auto & sim = scenario_->simulator;
    auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
    scan->header.stamp = stamp;
    scan->header.frame_id = laser_frame_;
    scan->angle_min = static_cast<float>(sim.angleMin());
    scan->angle_increment = static_cast<float>(sim.angleIncrement());
    scan->angle_max = scan->angle_min +
      static_cast<float>(s.ranges.size() - 1) * scan->angle_increment;
    scan->scan_time = 0.1F;
    scan->range_min = static_cast<float>(lidar_.range_min);
    scan->range_max = static_cast<float>(lidar_.range_max);
    scan->ranges = s.ranges;
    scan_pub_->publish(std::move(scan));

    // People in the frame of the reported pose, so that errors of the pose do
    // not separate them from the scan.
    const trayecto::Pose2 fix =
      s.pose ? trayecto::compose(*s.pose, s.true_pose.inverse()) : trayecto::Pose2{};
    visualization_msgs::msg::MarkerArray truth;
    for (const auto & a : sim.actors()) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = fixed_frame_;
      m.ns = "people";
      m.id = a.id();
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = a.state().present ? visualization_msgs::msg::Marker::ADD :
        visualization_msgs::msg::Marker::DELETE;
      const trayecto::Vec2 p = fix.apply(a.state().position);
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      m.pose.position.z = -0.1;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = 0.7;
      m.scale.z = 0.02;
      m.color.r = m.color.g = m.color.b = 1.0F;
      m.color.a = 0.15F;
      truth.markers.push_back(m);
    }
    truth_pub_->publish(truth);
  }

  std::string name_, fixed_frame_, laser_frame_;
  std::uint32_t seed_{1};
  LidarModel lidar_;
  std::optional<Scenario> scenario_;
  double played_s_{0.0};
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr truth_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace trayecto_benchmark

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<trayecto_benchmark::SimNode>());
  } catch (const std::invalid_argument & e) {
    RCLCPP_FATAL(rclcpp::get_logger("trayecto_sim"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
