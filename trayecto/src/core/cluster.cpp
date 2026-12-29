// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/cluster.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace trayecto
{

namespace
{
constexpr double kDepthStep = 0.15;      // range change that marks an edge [m]
constexpr double kMaxLateralGap = 0.30;  // rays farther apart never link [m]

End judgeEnd(const Frame & frame, int ray, int step, bool & touches_structure)
{
  int other = ray;
  for (int skipped = 0; skipped < 3; ++skipped) {
    other = frame.next(other, step);
    if (other < 0) {return End::kOccluded;}  // end of the field of view
    if (frame.valid[other] || frame.beyond[other]) {break;}
  }
  if (!frame.valid[other]) {return End::kOpen;}
  if (distance(frame.point[ray], frame.point[other]) <= linkDistance(frame, ray, other, 1)) {
    const Place place = frame.place[other];
    if (place == Place::kStructure || place == Place::kNearStructure) {touches_structure = true;}
    return End::kTouching;
  }
  return frame.range[other] < frame.range[ray] - kDepthStep ? End::kOccluded : End::kOpen;
}
}  // namespace

double linkDistance(const Frame & frame, int a, int b, int rays_apart)
{
  const double lateral = std::min(frame.range[a], frame.range[b]) * frame.spacing * rays_apart;
  return std::clamp(0.06 + 2.5 * lateral, 0.10, 0.35);
}

void measure(const Frame & frame, Cluster & c)
{
  const auto n = static_cast<double>(c.rays.size());
  c.centroid = {0.0, 0.0};
  int arrived = 0;
  for (const int i : c.rays) {
    c.centroid = c.centroid + frame.point[i];
    arrived += frame.place[i] == Place::kFree ? 1 : 0;
  }
  c.centroid = (1.0 / n) * c.centroid;
  c.arrived = arrived / n;

  Vec2 sight = c.centroid - frame.pose.translation();
  const double range = std::max(norm(sight), 1e-6);
  sight = (1.0 / range) * sight;
  c.lateral = {-sight.y, sight.x};
  double lateral_min = 0.0, lateral_max = 0.0, depth_min = 0.0, depth_max = 0.0;
  for (const int i : c.rays) {
    const Vec2 d = frame.point[i] - c.centroid;
    const double lateral = dot(d, c.lateral), depth = dot(d, sight);
    lateral_min = std::min(lateral_min, lateral);
    lateral_max = std::max(lateral_max, lateral);
    depth_min = std::min(depth_min, depth);
    depth_max = std::max(depth_max, depth);
  }
  c.width = lateral_max - lateral_min + range * frame.spacing;
  c.length = std::max(c.width, depth_max - depth_min);

  // Center: the mean of the separate surfaces, weighted by their width, so that
  // two legs count equally however many returns each of them has. The returns
  // lie on the near side; a round surface of width w has its center about
  // 0.39 w behind their mean.
  Vec2 sum{0.0, 0.0};
  double weights = 0.0;
  c.parts = 0;
  for (std::size_t begin = 0; begin < c.rays.size(); ) {
    std::size_t end = begin + 1;
    while (end < c.rays.size()) {
      const int apart = c.rays[end] - c.rays[end - 1];
      if (distance(frame.point[c.rays[end - 1]], frame.point[c.rays[end]]) >
        linkDistance(frame, c.rays[end - 1], c.rays[end], std::max(apart, 1)))
      {
        break;
      }
      ++end;
    }
    Vec2 mean{0.0, 0.0};
    double low = 1e9, high = -1e9;
    for (std::size_t k = begin; k < end; ++k) {
      const Vec2 p = frame.point[c.rays[k]];
      mean = mean + p;
      const double lateral = dot(p - c.centroid, c.lateral);
      low = std::min(low, lateral);
      high = std::max(high, lateral);
    }
    const auto count = static_cast<double>(end - begin);
    mean = (1.0 / count) * mean;
    const double width = high - low + range * frame.spacing;
    const Vec2 center = mean +
      (0.5 * (low + high) - dot(mean - c.centroid, c.lateral)) * c.lateral +
      0.39 * std::min(width, 0.6) * sight;
    sum = sum + width * center;
    weights += width;
    ++c.parts;
    begin = end;
  }
  c.center = (1.0 / weights) * sum;

  const int first = c.rays.front(), last = c.rays.back();
  c.lateral_first = dot(frame.point[first] - c.centroid, c.lateral);
  c.lateral_last = dot(frame.point[last] - c.centroid, c.lateral);
  c.touches_structure = false;
  c.first = judgeEnd(frame, first, -1, c.touches_structure);
  c.last = judgeEnd(frame, last, +1, c.touches_structure);
}

std::vector<Cluster> clusterRays(const Frame & frame, const std::vector<char> & selected)
{
  std::vector<Cluster> clusters;
  std::vector<int> rays;
  for (int i = 0; i < frame.size; ++i) {
    if (selected[i]) {rays.push_back(i);}
  }
  if (rays.empty()) {return clusters;}

  const auto n = static_cast<int>(rays.size());
  auto linked = [&](int a, int b) {
    const int apart = b > a ? b - a : b - a + frame.size;
    const double lateral =
      std::min(frame.range[a], frame.range[b]) * frame.spacing * (apart - 1);
    return lateral <= kMaxLateralGap &&
           distance(frame.point[a], frame.point[b]) <= linkDistance(frame, a, b, apart);
  };

  // In a full circle a surface may cross the end of the scan: start at a break.
  int start = 0;
  if (frame.full_circle && linked(rays.back(), rays.front())) {
    start = -1;
    for (int k = 1; k < n; ++k) {
      if (!linked(rays[k - 1], rays[k])) {
        start = k;
        break;
      }
    }
    if (start < 0) {start = 0;}
  }
  for (int k = 0; k < n; ++k) {
    const int ray = rays[(start + k) % n];
    if (k == 0 || !linked(clusters.back().rays.back(), ray)) {clusters.emplace_back();}
    clusters.back().rays.push_back(ray);
  }
  for (auto & c : clusters) {
    measure(frame, c);
  }
  return clusters;
}

}  // namespace trayecto
