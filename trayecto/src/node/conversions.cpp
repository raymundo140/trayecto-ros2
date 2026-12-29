// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/ros/conversions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>

#include "rclcpp/time.hpp"

namespace trayecto::ros
{

namespace
{
using visualization_msgs::msg::Marker;

template<typename Keep>
sensor_msgs::msg::LaserScan select(
  const sensor_msgs::msg::LaserScan & scan, const FilterResult & result, Fill fill, Keep keep)
{
  const float removed =
    fill == Fill::kMaxPlusOne ? scan.range_max + 1.0F :
    fill == Fill::kInf ? std::numeric_limits<float>::infinity() :
    std::numeric_limits<float>::quiet_NaN();
  sensor_msgs::msg::LaserScan out = scan;
  for (std::size_t i = 0; i < out.ranges.size(); ++i) {
    // Rays without a return say the same in every output.
    if (result.labels[i] != Label::kNone && !keep(result.labels[i])) {out.ranges[i] = removed;}
  }
  return out;
}

std::array<float, 3> colorOf(const TrackReport & t)
{
  if (t.state == TrackState::kSettled) {return {0.55F, 0.55F, 0.55F};}
  // Neighboring identities get clearly different hues.
  const double hue = std::fmod(0.61803398875 * t.id, 1.0) * 6.0;
  const double x = 1.0 - std::abs(std::fmod(hue, 2.0) - 1.0);
  std::array<double, 3> c{};
  switch (static_cast<int>(hue)) {
    case 0: c = {1.0, x, 0.0}; break;
    case 1: c = {x, 1.0, 0.0}; break;
    case 2: c = {0.0, 1.0, x}; break;
    case 3: c = {0.0, x, 1.0}; break;
    case 4: c = {x, 0.0, 1.0}; break;
    default: c = {1.0, 0.0, x}; break;
  }
  return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}
}  // namespace

SensorPose toSensorPose(const geometry_msgs::msg::Transform & transform)
{
  const auto & q = transform.rotation;
  // First column (x axis of the sensor) and last element of the rotation matrix.
  const double xx = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double xy = 2.0 * (q.x * q.y + q.w * q.z);
  const double zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  SensorPose s;
  s.pose = {transform.translation.x, transform.translation.y, std::atan2(xy, xx)};
  s.flipped = zz < 0.0;
  s.tilt_rad = std::acos(std::clamp(std::abs(zz), 0.0, 1.0));
  return s;
}

ScanView toView(const sensor_msgs::msg::LaserScan & scan, bool flipped)
{
  ScanView v;
  v.stamp = rclcpp::Time(scan.header.stamp).seconds();
  v.angle_min = scan.angle_min;
  v.angle_increment = scan.angle_increment;
  v.range_min = scan.range_min;
  v.range_max = scan.range_max;
  v.time_increment = scan.time_increment;
  v.flipped = flipped;
  v.ranges = scan.ranges.data();
  v.size = scan.ranges.size();
  return v;
}

sensor_msgs::msg::LaserScan staticScan(
  const sensor_msgs::msg::LaserScan & scan, const FilterResult & result, Fill fill)
{
  return select(scan, result, fill, [](Label l) {return l == Label::kStatic;});
}

sensor_msgs::msg::LaserScan dynamicScan(
  const sensor_msgs::msg::LaserScan & scan, const FilterResult & result, Fill fill,
  bool include_pending)
{
  return select(
    scan, result, fill, [include_pending](Label l) {
      return l == Label::kMoving || l == Label::kPaused ||
             (include_pending && l == Label::kPending);
    });
}

trayecto_msgs::msg::ScanLabels toLabels(
  const std_msgs::msg::Header & header, const FilterResult & result)
{
  trayecto_msgs::msg::ScanLabels m;
  m.header = header;
  m.labels.reserve(result.labels.size());
  for (const Label l : result.labels) {
    m.labels.push_back(static_cast<std::uint8_t>(l));
  }
  m.track_ids = result.track_ids;
  return m;
}

trayecto_msgs::msg::TrackArray toTracks(
  const std_msgs::msg::Header & header, const FilterResult & result)
{
  trayecto_msgs::msg::TrackArray m;
  m.header = header;
  m.tracks.reserve(result.tracks.size());
  for (const auto & t : result.tracks) {
    trayecto_msgs::msg::Track r;
    r.id = t.id;
    r.state = static_cast<std::uint8_t>(t.state);
    r.occluded = t.occluded;
    r.position.x = t.position.x;
    r.position.y = t.position.y;
    r.velocity.x = t.velocity.x;
    r.velocity.y = t.velocity.y;
    r.speed = static_cast<float>(norm(t.velocity));
    r.heading = t.state == TrackState::kMoving ?
      static_cast<float>(std::atan2(t.velocity.y, t.velocity.x)) :
      std::numeric_limits<float>::quiet_NaN();
    r.position_stddev = static_cast<float>(std::sqrt(t.position_variance));
    r.velocity_stddev = static_cast<float>(std::sqrt(t.velocity_variance));
    r.size = static_cast<float>(t.size);
    r.age = static_cast<float>(t.age);
    r.time_in_state = static_cast<float>(t.time_in_state);
    r.proof_required = static_cast<float>(t.proof_required);
    r.points = static_cast<std::uint32_t>(t.points);
    m.tracks.push_back(r);
  }
  return m;
}

trayecto_msgs::msg::FilterStats toStats(
  const std_msgs::msg::Header & header, const FilterResult & result, bool has_pose)
{
  const FilterStats & s = result.stats;
  trayecto_msgs::msg::FilterStats m;
  m.header = header;
  m.scans = s.scans;
  m.warming_up = s.warming_up;
  m.has_pose = has_pose;
  m.guard_state = static_cast<std::uint8_t>(s.guard);
  m.guard_shift_m = static_cast<float>(s.guard_shift_m);
  m.guard_shift_rad = static_cast<float>(s.guard_shift_rad);
  m.guard_corrections = s.guard_corrections;
  m.memory_resets = s.memory_resets;
  m.returns_static = static_cast<std::uint32_t>(s.statics);
  m.returns_moving = static_cast<std::uint32_t>(s.moving);
  m.returns_paused = static_cast<std::uint32_t>(s.paused);
  m.returns_pending = static_cast<std::uint32_t>(s.pending);
  m.active_tracks = static_cast<std::uint32_t>(s.active_tracks);
  m.time_total_ms = static_cast<float>(s.time_ms);
  m.time_guard_ms = static_cast<float>(s.time_guard_ms);
  m.time_tracking_ms = static_cast<float>(s.time_tracking_ms);
  m.time_memory_ms = static_cast<float>(s.time_memory_ms);
  return m;
}

visualization_msgs::msg::MarkerArray toMarkers(
  const std_msgs::msg::Header & header, const FilterResult & result)
{
  visualization_msgs::msg::MarkerArray array;
  Marker clear;
  clear.header = header;
  clear.action = Marker::DELETEALL;
  array.markers.push_back(clear);

  for (const auto & t : result.tracks) {
    const auto color = colorOf(t);
    Marker m;
    m.header = header;
    m.id = static_cast<int>(t.id);
    m.pose.position.x = t.position.x;
    m.pose.position.y = t.position.y;
    m.pose.orientation.w = 1.0;
    m.color.r = color[0];
    m.color.g = color[1];
    m.color.b = color[2];

    Marker body = m;
    body.ns = "body";
    body.type = Marker::CYLINDER;
    body.scale.x = body.scale.y = std::clamp(t.size, 0.25, 1.5);
    body.scale.z = 0.05;
    body.scale.x = body.scale.y = body.scale.x + 0.2;  // a halo around the returns
    body.color.a = t.occluded ? 0.15F : 0.45F;
    array.markers.push_back(body);

    if (t.state == TrackState::kMoving) {
      Marker arrow = m;
      arrow.ns = "velocity";
      arrow.type = Marker::ARROW;
      arrow.pose = geometry_msgs::msg::Pose();
      arrow.scale.x = 0.05;
      arrow.scale.y = 0.12;
      arrow.scale.z = 0.12;
      arrow.color.a = 1.0F;
      geometry_msgs::msg::Point from, to;
      from.x = t.position.x;
      from.y = t.position.y;
      from.z = to.z = 0.1;
      to.x = t.position.x + t.velocity.x;
      to.y = t.position.y + t.velocity.y;
      arrow.points = {from, to};
      array.markers.push_back(arrow);
    }

    Marker text = m;
    text.ns = "text";
    text.type = Marker::TEXT_VIEW_FACING;
    text.pose.position.y += 0.5 * body.scale.y + 0.35;
    text.pose.position.z = 0.6;
    text.scale.z = 0.25;
    text.color.r = text.color.g = text.color.b = text.color.a = 1.0F;
    char line[64];  // RViz draws spaces very wide
    if (t.state == TrackState::kMoving) {
      std::snprintf(line, sizeof(line), "%u\n%.1fm/s", t.id, norm(t.velocity));
    } else if (t.state == TrackState::kPaused) {
      std::snprintf(line, sizeof(line), "%u\npaused", t.id);
    } else {
      std::snprintf(line, sizeof(line), "%u\nsettled", t.id);
    }
    text.text = line;
    array.markers.push_back(text);
  }
  return array;
}

}  // namespace trayecto::ros
