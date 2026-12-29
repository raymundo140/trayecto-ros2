// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/ros/parameters.hpp"

#include <stdexcept>

namespace trayecto::ros
{

namespace
{
template<typename T>
struct Field
{
  const char * name;
  T Config::* member;
  const char * description;
};

const std::vector<Field<double>> kDoubles{
  {"min_range_m", &Config::min_range_m, "Returns closer than this are the robot itself [m]"},
  {"max_range_m", &Config::max_range_m, "Returns beyond this range pass through as static [m]"},
  {"max_object_size_m", &Config::max_object_size_m, "Longest object that can be tracked [m]"},
  {"free_margin_m", &Config::free_margin_m,
    "Space this close to a return is never called free [m]"},
  {"full_proof_s", &Config::full_proof_s, "Stillness required from something that has moved [s]"},
  {"arrival_proof_s", &Config::arrival_proof_s, "Stillness required from an unproven arrival [s]"},
  {"occlusion_memory_s", &Config::occlusion_memory_s,
    "How long a hidden moving object is kept [s]"},
  {"resolution_m", &Config::resolution_m, "Cell size of the evidence memory [m]"},
  {"free_confirm_s", &Config::free_confirm_s, "Observation needed to call space free [s]"},
  {"free_horizon_s", &Config::free_horizon_s, "How long free space is remembered [s]"},
  {"structure_admit_s", &Config::structure_admit_s, "Proof needed by new walls [s]"},
  {"compact_admit_s", &Config::compact_admit_s, "Proof needed by new person-sized structure [s]"},
  {"stray_admit_s", &Config::stray_admit_s, "Proof needed by returns that no object explains [s]"},
  {"structure_hold_s", &Config::structure_hold_s, "How long unseen structure stays protected [s]"},
  {"no_return_range_m", &Config::no_return_range_m, "Free space along rays without return [m]"},
  {"warmup_s", &Config::warmup_s, "Time before the first static scan is published [s]"},
  {"max_robot_speed_mps", &Config::max_robot_speed_mps, "Highest speed of the sensor [m/s]"},
  {"max_robot_turn_radps", &Config::max_robot_turn_radps,
    "Highest turn rate of the sensor [rad/s]"},
  {"guard_timeout_s", &Config::guard_timeout_s,
    "Distrust longer than this rebuilds the memory [s]"},
  {"leg_gap_m", &Config::leg_gap_m, "Two legs of one person are at most this far apart [m]"},
  {"association_gate_m", &Config::association_gate_m, "Largest association distance [m]"},
  {"measurement_noise_m", &Config::measurement_noise_m, "Noise of an object's center [m]"},
  {"acceleration_mps2", &Config::acceleration_mps2, "Typical acceleration of an object [m/s^2]"},
  {"moving_speed_mps", &Config::moving_speed_mps, "Faster than this is moving [m/s]"},
  {"paused_speed_mps", &Config::paused_speed_mps, "Slower than this is paused [m/s]"},
  {"pause_confirm_s", &Config::pause_confirm_s, "Time below paused_speed_mps before a pause [s]"},
  {"prove_distance_m", &Config::prove_distance_m, "Displacement that proves motion [m]"},
  {"full_proof_distance_m", &Config::full_proof_distance_m, "Travel that earns full_proof_s [m]"},
  {"micro_motion_m", &Config::micro_motion_m,
    "Shift of a paused object that is a sign of life [m]"},
  {"max_proof_s", &Config::max_proof_s, "Most that signs of life can accumulate [s]"},
  {"paused_occlusion_memory_s", &Config::paused_occlusion_memory_s,
    "How long a hidden paused object is kept [s]"},
};

const std::vector<Field<bool>> kBools{
  {"motion_memory_enabled", &Config::motion_memory_enabled, "Remember what has moved"},
  {"pose_guard_enabled", &Config::pose_guard_enabled, "Compensate errors of the robot pose"},
  {"identity_split_enabled", &Config::identity_split_enabled,
    "Separate objects that touch each other in the scan"},
  {"deskew", &Config::deskew, "Compensate the motion of the sensor during one scan"},
};

const std::vector<Field<int>> kIntegers{
  {"max_carved_rays", &Config::max_carved_rays, "Rays per scan used to observe free space"},
  {"min_object_points", &Config::min_object_points, "Returns needed to start an object"},
};

const char * const kPolicy = "release_policy";

ReleasePolicy policyFrom(const std::string & text)
{
  if (text == "evidence") {return ReleasePolicy::kEvidence;}
  if (text == "fixed") {return ReleasePolicy::kFixed;}
  throw std::invalid_argument("release_policy must be 'evidence' or 'fixed', not '" + text + "'");
}

Fill fillFrom(const std::string & name, const std::string & text)
{
  if (text == "max_plus_one") {return Fill::kMaxPlusOne;}
  if (text == "inf") {return Fill::kInf;}
  if (text == "nan") {return Fill::kNan;}
  throw std::invalid_argument(name + " must be 'max_plus_one', 'inf' or 'nan', not '" + text + "'");
}

rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text, bool read_only)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  d.read_only = read_only;
  return d;
}
}  // namespace

NodeOptions declareNodeOptions(rclcpp::Node & node)
{
  auto text = [&](const char * name, const char * value, const char * description) {
    return node.declare_parameter<std::string>(name, value, describe(description, true));
  };
  auto flag = [&](const char * name, bool value, const char * description) {
    return node.declare_parameter<bool>(name, value, describe(description, true));
  };
  NodeOptions o;
  o.scan_topic = text("scan_topic", "scan", "Input LaserScan");
  o.static_scan_topic = text("static_scan_topic", "static_scan", "Scan without moving objects");
  o.dynamic_scan_topic = text("dynamic_scan_topic", "dynamic_scan", "Scan of the moving objects");
  o.tracks_topic = text("tracks_topic", "trayecto/tracks", "Tracked objects");
  o.labels_topic = text("labels_topic", "trayecto/labels", "Label of every return");
  o.markers_topic = text("markers_topic", "trayecto/markers", "Tracked objects for RViz");
  o.stats_topic = text("stats_topic", "trayecto/stats", "Statistics of every scan");
  o.detected_topic = text("detected_topic", "", "Whether any object is moving or paused");
  o.fixed_frame = text("fixed_frame", "odom", "World-fixed frame of the robot pose");
  o.sensor_frame = text("sensor_frame", "", "Overrides the frame of the scan");
  o.tf_timeout_s = node.declare_parameter<double>(
    "tf_timeout_s", o.tf_timeout_s, describe("How long to wait for the robot pose [s]", true));
  o.input_reliable = flag("input_reliable", o.input_reliable, "Reliable QoS for the input scan");
  o.output_reliable = flag("output_reliable", o.output_reliable, "Reliable QoS for the outputs");
  o.static_scan_fill = fillFrom(
    "static_scan_fill",
    text("static_scan_fill", "max_plus_one", "Value of removed returns in the static scan"));
  o.dynamic_scan_fill = fillFrom(
    "dynamic_scan_fill",
    text("dynamic_scan_fill", "max_plus_one", "Value of removed returns in the dynamic scan"));
  o.pending_in_dynamic_scan = flag(
    "pending_in_dynamic_scan", o.pending_in_dynamic_scan,
    "Include returns that are not proven yet in the dynamic scan");
  if (o.scan_topic.empty()) {throw std::invalid_argument("scan_topic must not be empty");}
  if (!(o.tf_timeout_s >= 0.0)) {throw std::invalid_argument("tf_timeout_s must be 0 or greater");}
  return o;
}

Config declareConfig(rclcpp::Node & node)
{
  Config c;
  for (const auto & f : kDoubles) {
    c.*f.member = node.declare_parameter<double>(
      f.name, c.*f.member,
      describe(f.description, false));
  }
  for (const auto & f : kBools) {
    c.*f.member = node.declare_parameter<bool>(f.name, c.*f.member, describe(f.description, false));
  }
  for (const auto & f : kIntegers) {
    c.*f.member = static_cast<int>(
      node.declare_parameter<std::int64_t>(f.name, c.*f.member, describe(f.description, false)));
  }
  c.release_policy = policyFrom(
    node.declare_parameter<std::string>(
      kPolicy, "evidence", describe("'evidence', or 'fixed' for one timeout for all", false)));
  return c;
}

bool applyParameters(const std::vector<rclcpp::Parameter> & parameters, Config & config)
{
  bool changed = false;
  for (const auto & p : parameters) {
    for (const auto & f : kDoubles) {
      if (p.get_name() == f.name) {
        config.*f.member = p.as_double();
        changed = true;
      }
    }
    for (const auto & f : kBools) {
      if (p.get_name() == f.name) {
        config.*f.member = p.as_bool();
        changed = true;
      }
    }
    for (const auto & f : kIntegers) {
      if (p.get_name() == f.name) {
        config.*f.member = static_cast<int>(p.as_int());
        changed = true;
      }
    }
    if (p.get_name() == kPolicy) {
      config.release_policy = policyFrom(p.as_string());
      changed = true;
    }
  }
  return changed;
}

}  // namespace trayecto::ros
