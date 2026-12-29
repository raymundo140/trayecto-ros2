// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// filter_node.hpp — connects the filter to ROS 2. It holds no algorithm.
//
// The node can run alone (executable trayecto_node) or be loaded into a component
// container next to the LiDAR driver, SLAM and navigation (trayecto::ros::FilterNode).
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trayecto/filter.hpp"
#include "trayecto/ros/conversions.hpp"
#include "trayecto/ros/parameters.hpp"

namespace trayecto::ros
{

class FilterNode : public rclcpp::Node
{
public:
  explicit FilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using LaserScan = sensor_msgs::msg::LaserScan;

  void onScan(const LaserScan::ConstSharedPtr & scan);
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);

  /// Pose of the sensor when the scan was taken, if TF knows it in time.
  std::optional<SensorPose> lookUpPose(const LaserScan & scan);

  NodeOptions options_;
  Config config_;
  std::unique_ptr<Filter> filter_;
  bool rebuild_{false};
  bool flipped_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<LaserScan>::SharedPtr static_pub_;
  rclcpp::Publisher<LaserScan>::SharedPtr dynamic_pub_;
  rclcpp::Publisher<trayecto_msgs::msg::TrackArray>::SharedPtr tracks_pub_;
  rclcpp::Publisher<trayecto_msgs::msg::ScanLabels>::SharedPtr labels_pub_;
  rclcpp::Publisher<trayecto_msgs::msg::FilterStats>::SharedPtr stats_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detected_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  OnSetParametersCallbackHandle::SharedPtr parameters_handle_;
};

}  // namespace trayecto::ros
