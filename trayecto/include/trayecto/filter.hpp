// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// filter.hpp — the complete framework: one scan in, labels and objects out.
//
//   trayecto::Filter filter(config);
//   const trayecto::FilterResult & result = filter.process(scan, pose);
//
// The pose is that of the sensor in any world-fixed frame, usually odometry.
// It is optional: a scan without a pose is aligned with the memory instead.
// The class is not thread-safe; use one instance per sensor.
#pragma once

#include <optional>

#include "trayecto/config.hpp"
#include "trayecto/evidence_grid.hpp"
#include "trayecto/frame.hpp"
#include "trayecto/pose_guard.hpp"
#include "trayecto/tracker.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

class Filter
{
public:
  /// Throws std::invalid_argument if the configuration is not valid.
  explicit Filter(const Config & config);

  /// Process one scan. The result stays valid until the next call.
  const FilterResult & process(
    const ScanView & scan, const std::optional<Pose2> & input_pose);

  /// Forget everything, as if the filter had just been created.
  void reset();

  const Config & config() const {return config_;}

  // Internal state after the last scan, for tools that inspect the filter.
  const Tracker & tracker() const {return tracker_;}
  const EvidenceGrid & grid() const {return grid_;}
  const Frame & frame() const {return frame_;}

private:
  void load(const ScanView & scan);
  void label();
  void remember();
  void report();

  Config config_;
  EvidenceGrid grid_;
  PoseGuard guard_;
  Tracker tracker_;
  Frame frame_;
  FilterResult result_;

  bool started_{false};
  double start_stamp_{0.0};
  double last_stamp_{0.0};
  double period_{0.1};
  double distrusted_s_{0.0};
  Pose2 last_memory_pose_;
  Pose2 twist_;  // sensor motion per second, used for deskewing
};

}  // namespace trayecto
