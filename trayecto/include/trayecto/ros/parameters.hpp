// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// parameters.hpp — the ROS parameters of the node.
//
// The settings of the filter can be changed while the node runs. Topics, frames
// and QoS are read once at startup.
#pragma once

#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "trayecto/config.hpp"

namespace trayecto::ros
{

/// Value written into an output scan where a return has been removed.
enum class Fill
{
  kMaxPlusOne,  ///< range_max + 1: ignored by the consumers of the scan
  kInf,         ///< +inf: "nothing there" (REP 117), so consumers may clear space
  kNan,         ///< NaN: "no measurement"
};

struct NodeOptions
{
  std::string scan_topic, static_scan_topic, dynamic_scan_topic;
  std::string tracks_topic, labels_topic, markers_topic, stats_topic, detected_topic;
  std::string fixed_frame, sensor_frame;
  double tf_timeout_s{0.05};
  bool input_reliable{false};
  bool output_reliable{true};
  Fill static_scan_fill{Fill::kMaxPlusOne};
  Fill dynamic_scan_fill{Fill::kMaxPlusOne};
  bool pending_in_dynamic_scan{true};
};

/// Declare and read everything that is fixed at startup.
/// Throws std::invalid_argument if a value is not accepted.
NodeOptions declareNodeOptions(rclcpp::Node & node);

/// Declare one parameter per field of Config, and read them.
Config declareConfig(rclcpp::Node & node);

/// Apply changed parameters to a configuration. Names that do not belong to
/// Config are ignored. Returns true if anything changed.
/// Throws std::invalid_argument if a text value is not accepted.
bool applyParameters(const std::vector<rclcpp::Parameter> & parameters, Config & config);

}  // namespace trayecto::ros
