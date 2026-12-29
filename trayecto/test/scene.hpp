// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// scene.hpp — a minimal noise-free laser scanner for the unit tests. The
// realistic simulator lives in the package trayecto_benchmark.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "trayecto/types.hpp"

namespace scene
{

using trayecto::Pose2;
using trayecto::Vec2;

constexpr double kPi = 3.14159265358979323846;

struct Disc
{
  Vec2 center;
  double radius{0.2};
};

/// A rectangular room with discs in it.
struct Scene
{
  Vec2 min{-4.0, -3.0};
  Vec2 max{4.0, 3.0};
  std::vector<Disc> discs;
  bool walls{true};
  double range_max{12.0};
  double noise{0.0};
  std::mt19937 rng{7};

  std::vector<float> scan(const Pose2 & sensor, int rays = 720, bool flipped = false)
  {
    std::vector<float> ranges(rays);
    std::normal_distribution<double> gauss(0.0, 1.0);
    const double step = 2.0 * kPi / rays;
    for (int i = 0; i < rays; ++i) {
      const double angle = (flipped ? -1.0 : 1.0) * (-kPi + i * step);
      const Vec2 d = sensor.rotate({std::cos(angle), std::sin(angle)});
      double r = std::numeric_limits<double>::infinity();
      if (walls) {
        if (d.x > 0.0) {r = std::min(r, (max.x - sensor.x) / d.x);}
        if (d.x < 0.0) {r = std::min(r, (min.x - sensor.x) / d.x);}
        if (d.y > 0.0) {r = std::min(r, (max.y - sensor.y) / d.y);}
        if (d.y < 0.0) {r = std::min(r, (min.y - sensor.y) / d.y);}
      }
      for (const auto & disc : discs) {
        const Vec2 m = disc.center - sensor.translation();
        const double along = dot(m, d);
        const double off2 = squaredNorm(m) - along * along;
        if (along > 0.0 && off2 < disc.radius * disc.radius) {
          r = std::min(r, along - std::sqrt(disc.radius * disc.radius - off2));
        }
      }
      ranges[i] = r < range_max ? static_cast<float>(r + noise * gauss(rng)) :
        std::numeric_limits<float>::infinity();
    }
    return ranges;
  }
};

inline trayecto::ScanView view(
  const std::vector<float> & ranges, double stamp, bool flipped = false)
{
  trayecto::ScanView v;
  v.stamp = stamp;
  v.angle_min = -kPi;
  v.angle_increment = 2.0 * kPi / static_cast<double>(ranges.size());
  v.range_min = 0.1;
  v.range_max = 12.0;
  v.flipped = flipped;
  v.ranges = ranges.data();
  v.size = ranges.size();
  return v;
}

}  // namespace scene
