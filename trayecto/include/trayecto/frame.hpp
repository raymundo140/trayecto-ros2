// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// frame.hpp — one scan, prepared for processing.
#pragma once

#include <vector>

#include "trayecto/evidence_grid.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

struct Frame
{
  int size{0};
  double now{0.0};          ///< time since the filter started [s]
  double dt{0.0};           ///< time since the previous scan [s]
  double spacing{0.0};      ///< angle between rays [rad]
  bool full_circle{false};
  Pose2 pose;               ///< sensor pose in the memory frame

  // One entry per ray.
  std::vector<double> range;
  std::vector<char> valid;       ///< a return within max_range_m
  std::vector<char> beyond;      ///< a return farther than max_range_m
  std::vector<char> own;         ///< a return on the robot itself
  std::vector<Vec2> local;       ///< sensor frame
  std::vector<Vec2> direction;   ///< unit vector of the ray, sensor frame
  std::vector<Vec2> point;       ///< memory frame
  std::vector<Place> place;

  double angle_min{0.0};
  double angle_increment{0.0};

  /// Index of the ray closest to a direction in the sensor frame, or -1.
  int rayTowards(Vec2 local_point) const;

  /// Next ray in direction step (+1 / -1), wrapping if the scan is a full
  /// circle; -1 at the end of the scan.
  int next(int ray, int step) const;
};

}  // namespace trayecto
