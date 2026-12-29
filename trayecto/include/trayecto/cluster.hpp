// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// cluster.hpp — groups returns that belong together and measures them.
#pragma once

#include <vector>

#include "trayecto/config.hpp"
#include "trayecto/frame.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

/// How a cluster ends on one side, judged by the next ray.
enum class End : std::uint8_t
{
  kOpen,      ///< the background is farther away: the true edge is visible
  kOccluded,  ///< something nearer hides the rest
  kTouching,  ///< the surface continues
};

struct Cluster
{
  std::vector<int> rays;   ///< in scan order
  Vec2 centroid;           ///< mean of the returns
  Vec2 center;             ///< estimated center of the object behind the surface
  Vec2 lateral;            ///< unit vector across the line of sight
  double width{0.0};       ///< extent across the line of sight [m]
  double length{0.0};      ///< largest extent [m]
  int parts{1};            ///< separate surfaces (a walking person shows two legs)
  double arrived{0.0};     ///< share of returns in space known to be free
  double lateral_first{0.0};  ///< lateral offset of the first ray from the centroid
  double lateral_last{0.0};
  End first{End::kOpen};
  End last{End::kOpen};
  bool touches_structure{false};

  bool foreground() const {return first == End::kOpen && last == End::kOpen;}
};

/// Largest gap between neighboring returns of the same surface.
double linkDistance(const Frame & frame, int a, int b, int rays_apart);

/// Compute every measurement of a cluster from its rays.
void measure(const Frame & frame, Cluster & cluster);

/// Group the selected rays into connected surfaces.
std::vector<Cluster> clusterRays(const Frame & frame, const std::vector<char> & selected);

}  // namespace trayecto
