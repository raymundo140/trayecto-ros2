// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// pose_guard.hpp — protects the memory from errors of the input pose.
//
// When localization slips, walls appear to move. One small motion of the robot
// then explains the change of the whole scan, whereas a person who moves
// changes only a few returns. The guard therefore aligns each scan with the
// remembered structure, starting from the input pose, and attributes to the
// pose whatever a single rigid motion explains. The memory is kept in its own
// frame, which stays consistent even if the input pose drifts, jumps, arrives
// late or is missing.
#pragma once

#include <optional>
#include <vector>

#include "trayecto/config.hpp"
#include "trayecto/evidence_grid.hpp"
#include "trayecto/frame.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

class PoseGuard
{
public:
  struct Disc
  {
    Vec2 center;
    double radius;
  };

  struct Estimate
  {
    Pose2 pose;  ///< sensor pose in the memory frame
    GuardState state{GuardState::kIdle};
    double shift_m{0.0};
    double shift_rad{0.0};
  };

  explicit PoseGuard(const Config & config);

  void reset();

  /// Estimate the sensor pose in the memory frame. Returns inside the discs
  /// (known moving objects) are ignored.
  Estimate update(
    const Frame & frame, const std::optional<Pose2> & input,
    const std::vector<Disc> & objects, const EvidenceGrid & grid);

  /// Transform from the memory frame to the frame of the input pose.
  Pose2 memoryToInput() const {return correction_.inverse();}
  /// True once an input pose has been received.
  bool hasInput() const {return has_input_;}

private:
  struct Sample
  {
    Vec2 local;
    Vec2 normal;     // sensor frame
    bool linear;     // the normal is meaningful
  };

  struct Fit
  {
    Pose2 pose;
    int agreeing{0};
    int conflicting{0};
    double conflict() const
    {
      const int n = agreeing + conflicting;
      return n > 0 ? static_cast<double>(conflicting) / n : 0.0;
    }
  };

  void sample(const Frame & frame);
  Fit align(
    const Pose2 & start, double sigma_xy, double sigma_yaw,
    const std::vector<Disc> & objects, const EvidenceGrid & grid) const;

  Config config_;
  bool initialized_{false};
  bool has_input_{false};
  Pose2 pose_;           // last pose in the memory frame
  Pose2 step_;           // last motion, sensor frame
  double step_dt_{0.1};
  Pose2 correction_;     // input frame -> memory frame
  std::vector<Sample> samples_;
};

}  // namespace trayecto
