// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// conversions.hpp — between ROS messages and the types of the core library.
#pragma once

#include <string>

#include "geometry_msgs/msg/transform.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "trayecto/ros/parameters.hpp"
#include "trayecto/types.hpp"
#include "trayecto_msgs/msg/filter_stats.hpp"
#include "trayecto_msgs/msg/scan_labels.hpp"
#include "trayecto_msgs/msg/track_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace trayecto::ros
{

/// Pose of the sensor on the ground plane.
struct SensorPose
{
  Pose2 pose;
  bool flipped{false};    ///< the sensor is mounted upside down
  double tilt_rad{0.0};   ///< angle between the scan plane and the ground
};

SensorPose toSensorPose(const geometry_msgs::msg::Transform & transform);

/// View of a scan message. The message must outlive the view.
ScanView toView(const sensor_msgs::msg::LaserScan & scan, bool flipped);

/// The returns that belong to the permanent structure. All others are replaced.
sensor_msgs::msg::LaserScan staticScan(
  const sensor_msgs::msg::LaserScan & scan, const FilterResult & result, Fill fill);

/// The returns on moving and paused objects, and by choice those not proven yet.
sensor_msgs::msg::LaserScan dynamicScan(
  const sensor_msgs::msg::LaserScan & scan, const FilterResult & result, Fill fill,
  bool include_pending);

trayecto_msgs::msg::ScanLabels toLabels(
  const std_msgs::msg::Header & header, const FilterResult & result);

trayecto_msgs::msg::TrackArray toTracks(
  const std_msgs::msg::Header & header, const FilterResult & result);

trayecto_msgs::msg::FilterStats toStats(
  const std_msgs::msg::Header & header, const FilterResult & result, bool has_pose);

visualization_msgs::msg::MarkerArray toMarkers(
  const std_msgs::msg::Header & header, const FilterResult & result);

}  // namespace trayecto::ros
