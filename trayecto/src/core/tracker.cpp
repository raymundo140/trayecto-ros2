// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "trayecto/assignment.hpp"

namespace trayecto
{

namespace
{
constexpr std::size_t kShapePoints = 48;
constexpr double kClaimReach = 0.15;        // a return this close to a known shape is claimed [m]
constexpr double kNarrow = 0.30;            // narrower than this may be a single leg [m]
constexpr double kPersonLength = 1.0;       // [m]
constexpr double kArrivedShare = 0.50;      // share of arrived returns that makes an arrival
constexpr double kAbsentLimit = 0.5;        // [s]
constexpr double kResumeDistance = 0.30;    // leaving the pause position means moving [m]
constexpr double kTravelStep = 0.20;        // displacement is counted in steps of this [m]
constexpr double kYoung = 1.0;              // [s]
constexpr double kIdentityAge = 0.35;       // fragments shorter-lived than this get no identity [s]
constexpr double kHandOverDelay = 0.15;     // [s]
constexpr double kHandOverDistance = 0.90;  // [m]
constexpr double kDoubtAfter = 1.0;         // hidden for longer: may be something else [s]
constexpr double kLegNoise = 0.15;          // center error when one leg is hidden [m]
constexpr double kLifeWindow = 0.3;         // averaging time when looking for small shifts [s]
constexpr double kBlindRate = 0.5;          // stillness counts less if a shift could be missed
constexpr double kJoinDistance = 0.80;      // legs of one person are never farther apart [m]
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

Tracker::Track::Track(const Config & config, Vec2 position)
: model(position, config.measurement_noise_m, config.acceleration_mps2),
  memory(config),
  origin(position),
  travel_anchor(position),
  pause_position(position)
{
}

Tracker::Tracker(const Config & config)
: config_(config)
{
}

void Tracker::reset()
{
  tracks_.clear();
  finished_.clear();
}

void Tracker::predict(double dt)
{
  for (auto & t : tracks_) {
    if (t.state != TrackState::kSettled) {t.model.predict(dt);}
    t.seen = false;
    t.points = 0;
  }
}

std::vector<PoseGuard::Disc> Tracker::discs() const
{
  std::vector<PoseGuard::Disc> out;
  for (const auto & t : tracks_) {
    if (t.mobile()) {out.push_back({t.model.position(), t.radius + 0.20});}
  }
  return out;
}

// ── association ────────────────────────────────────────────────────────────

void Tracker::claimRays(const Frame & frame)
{
  claim_.assign(frame.size, -1);
  claim_distance_.assign(frame.size, kInf);
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    const Track & t = tracks_[k];
    if (!t.mobile()) {continue;}
    const Vec2 center = t.model.position();
    const double reach = t.radius + kClaimReach;
    for (int i = 0; i < frame.size; ++i) {
      if (!frame.valid[i]) {continue;}
      const Vec2 p = frame.point[i] - center;
      const double d2 = squaredNorm(p);
      if (d2 > reach * reach) {continue;}
      double nearest = kInf;
      for (const Vec2 & s : t.shape) {
        nearest = std::min(nearest, squaredNorm(p - s));
      }
      nearest = std::sqrt(nearest);
      if (nearest <= kClaimReach && nearest < claim_distance_[i]) {
        claim_[i] = static_cast<int>(k);
        claim_distance_[i] = nearest;
      }
    }
  }
}

std::vector<char> Tracker::selectCandidates(const Frame & frame) const
{
  std::vector<char> selected(frame.size, 0);
  for (int i = 0; i < frame.size; ++i) {
    if (!frame.valid[i]) {continue;}
    switch (frame.place[i]) {
      case Place::kFree:
      case Place::kUnknown:
        selected[i] = 1;
        break;
      case Place::kNearStructure:
        // Next to a wall only what a known object explains may be an object.
        selected[i] = claim_[i] >= 0 ? 1 : 0;
        break;
      case Place::kStructure:
        break;
    }
  }
  return selected;
}

void Tracker::splitSharedClusters(
  const Frame & frame, std::vector<Cluster> & clusters, std::vector<int> & assigned) const
{
  assigned.assign(clusters.size(), -1);
  if (!config_.identity_split_enabled) {return;}
  const std::size_t original = clusters.size();
  for (std::size_t c = 0; c < original; ++c) {
    // Known objects that explain a relevant part of this cluster.
    std::vector<std::pair<int, int>> votes;
    for (const int i : clusters[c].rays) {
      if (claim_[i] < 0) {continue;}
      auto it = std::find_if(
        votes.begin(), votes.end(), [&](const auto & v) {
          return v.first == claim_[i];
        });
      if (it == votes.end()) {
        votes.emplace_back(claim_[i], 1);
      } else {
        ++it->second;
      }
    }
    const auto needed =
      std::max<double>(2.0, 0.15 * static_cast<double>(clusters[c].rays.size()));
    votes.erase(
      std::remove_if(
        votes.begin(), votes.end(), [&](const auto & v) {
          return v.second < needed;
        }), votes.end());
    if (votes.size() < 2) {continue;}

    // One visible person cannot be shared: the surface must be wide enough.
    double widths = 0.0, widest = 0.0;
    for (const auto & v : votes) {
      widths += tracks_[v.first].width;
      widest = std::max(widest, tracks_[v.first].width);
    }
    if (clusters[c].length < std::max(0.6 * widths, 1.15 * widest)) {continue;}

    std::vector<Cluster> parts(votes.size());
    for (const int i : clusters[c].rays) {
      std::size_t best = 0;
      double best_distance = kInf;
      for (std::size_t v = 0; v < votes.size(); ++v) {
        const Track & t = tracks_[votes[v].first];
        const Vec2 p = frame.point[i] - t.model.position();
        for (const Vec2 & s : t.shape) {
          const double d = squaredNorm(p - s);
          if (d < best_distance) {
            best_distance = d;
            best = v;
          }
        }
      }
      parts[best].rays.push_back(i);
    }
    bool replaced = false;
    for (std::size_t v = 0; v < parts.size(); ++v) {
      if (parts[v].rays.empty()) {continue;}
      measure(frame, parts[v]);
      if (!replaced) {
        clusters[c] = std::move(parts[v]);
        assigned[c] = votes[v].first;
        replaced = true;
      } else {
        clusters.push_back(std::move(parts[v]));
        assigned.push_back(votes[v].first);
      }
    }
  }
}

bool Tracker::attachable(const Track & track, int narrow_parts, const Cluster & cluster) const
{
  const double d = distance(track.model.position(), cluster.center);
  if (cluster.width <= kNarrow && track.width <= kPersonLength) {
    // The other leg, unless both have been found already.
    return narrow_parts < 2 && d <= std::max(config_.leg_gap_m, track.radius + 0.10);
  }
  return d <= std::max(0.5 * track.length, track.radius);
}

void Tracker::associate(
  const std::vector<Cluster> & clusters, std::vector<int> & assigned,
  std::vector<int> & inherits) const
{
  // What clearly continues the shape of a known object belongs to it.
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    if (assigned[c] >= 0 || clusters[c].length > config_.max_object_size_m) {continue;}
    const int first = claim_[clusters[c].rays[clusters[c].rays.size() / 2]];
    if (first < 0) {continue;}
    std::size_t votes = 0;
    for (const int i : clusters[c].rays) {
      votes += claim_[i] == first ? 1U : 0U;
    }
    const Track & t = tracks_[first];
    if (10 * votes >= 6 * clusters[c].rays.size() &&
      clusters[c].width < std::max(1.5 * t.width, t.width + 0.25))
    {
      assigned[c] = first;
    }
  }

  // A surface released here may belong to somebody who was hidden until now.
  inherits.assign(clusters.size(), -1);
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    coherentMembers(static_cast<int>(k), clusters, assigned, inherits);
  }

  std::vector<int> free_tracks, free_clusters;
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    if (tracks_[k].state == TrackState::kSettled) {continue;}
    if (std::find(assigned.begin(), assigned.end(), static_cast<int>(k)) == assigned.end()) {
      free_tracks.push_back(static_cast<int>(k));
    }
  }
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    if (assigned[c] < 0 && clusters[c].length <= config_.max_object_size_m) {
      free_clusters.push_back(static_cast<int>(c));
    }
  }

  const auto rows = static_cast<int>(free_tracks.size());
  const auto cols = static_cast<int>(free_clusters.size());
  std::vector<double> cost(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols), 1e3);
  for (int r = 0; r < rows; ++r) {
    const Track & t = tracks_[free_tracks[r]];
    const double uncertainty = std::sqrt(t.model.positionVariance());
    const double gate = std::min(
      config_.association_gate_m, 0.30 + 0.5 * t.radius + 2.5 * uncertainty);
    for (int c = 0; c < cols; ++c) {
      const Cluster & cluster = clusters[free_clusters[c]];
      double d = distance(t.model.position(), cluster.center);
      if (d > gate) {continue;}
      // What comes into view where a hidden object should be may be a wall.
      if (t.hidden_s > kDoubtAfter &&
        (cluster.touches_structure || cluster.length > 1.5 * t.length + 0.20))
      {
        continue;
      }
      int claimed = 0;
      for (const int i : cluster.rays) {
        claimed += claim_[i] == free_tracks[r] ? 1 : 0;
      }
      const double share = claimed / static_cast<double>(cluster.rays.size());
      d += 0.15 * (1.0 - share);
      if (t.state == TrackState::kCandidate) {d += 0.10;}
      cost[static_cast<std::size_t>(r * cols + c)] = d;
    }
  }
  const std::vector<int> match = assign(cost, rows, cols, 1e2);
  for (int r = 0; r < rows; ++r) {
    if (match[r] >= 0) {assigned[free_clusters[match[r]]] = free_tracks[r];}
  }

  // A person often appears as two legs: attach what is left to its object.
  for (const int c : free_clusters) {
    if (assigned[c] >= 0) {continue;}
    double best = kInf;
    int best_track = -1;
    for (std::size_t k = 0; k < tracks_.size(); ++k) {
      const auto index = static_cast<int>(k);
      if (!tracks_[k].mobile()) {continue;}
      int found = 0, narrow_parts = 0;
      for (std::size_t o = 0; o < clusters.size(); ++o) {
        if (assigned[o] != index) {continue;}
        ++found;
        narrow_parts += clusters[o].width <= kNarrow ? clusters[o].parts : 2;
      }
      if (found == 0 || !attachable(tracks_[k], narrow_parts, clusters[c])) {continue;}
      const double d = distance(tracks_[k].model.position(), clusters[c].center);
      if (d < best) {
        best = d;
        best_track = index;
      }
    }
    assigned[c] = best_track;
  }
}

// ── objects that are seen ──────────────────────────────────────────────────

void Tracker::captureTrailingRays(
  const Frame & frame, EvidenceGrid & grid, Cluster & object) const
{
  // Someone who stood still from the beginning is known as structure. When they
  // start to walk, their leading side arrives in free space while the rest
  // still lies on that structure: take the whole surface.
  std::vector<int> before, after;
  for (const int step : {-1, +1}) {
    int ray = step < 0 ? object.rays.front() : object.rays.back();
    auto & found = step < 0 ? before : after;
    // Something may surround the whole sensor: never go around it twice.
    while (before.size() + after.size() + object.rays.size() < owner_.size()) {
      const int other = frame.next(ray, step);
      if (other < 0 || !frame.valid[other] || owner_[other] >= 0 ||
        distance(frame.point[ray], frame.point[other]) > linkDistance(frame, ray, other, 1) ||
        distance(frame.point[other], object.centroid) > kPersonLength)
      {
        break;
      }
      found.push_back(other);
      ray = other;
    }
  }
  if (before.empty() && after.empty()) {return;}
  Cluster whole;
  whole.rays.assign(before.rbegin(), before.rend());
  whole.rays.insert(whole.rays.end(), object.rays.begin(), object.rays.end());
  whole.rays.insert(whole.rays.end(), after.begin(), after.end());
  measure(frame, whole);
  if (whole.length > kPersonLength || whole.touches_structure || whole.arrived < 0.25) {return;}
  for (const int i : whole.rays) {
    if (frame.place[i] == Place::kStructure) {grid.withdraw(frame.point[i]);}
  }
  object = std::move(whole);
}

void Tracker::setOrigin(const Frame & frame, Track & t, const Cluster & object) const
{
  t.origin = object.center;
  t.origin_shape.clear();
  for (const int i : object.rays) {
    t.origin_shape.push_back(frame.point[i]);
  }
  t.origin_viewpoint = frame.pose.translation();
  t.origin_length = object.length;
}

void Tracker::observe(const Frame & frame, int index, Cluster object)
{
  Track & t = tracks_[index];
  for (const int i : object.rays) {
    owner_[i] = index;
    unowned_[i] = Unowned::kNone;
  }

  // If one side is hidden, measure the center from the visible edge.
  auto hides = [&](End end, int ray, int step) {
    if (end == End::kOccluded) {return true;}
    const int other = frame.next(ray, step);
    return end == End::kTouching && other >= 0 && owner_[other] >= 0 && owner_[other] != index;
  };
  const bool first_hidden = hides(object.first, object.rays.front(), -1);
  const bool last_hidden = hides(object.last, object.rays.back(), +1);
  Vec2 center = object.center;
  double noise = config_.measurement_noise_m;
  if (first_hidden != last_hidden && object.width < 0.8 * t.width) {
    const double open = first_hidden ? object.lateral_last : object.lateral_first;
    const double hidden = first_hidden ? object.lateral_first : object.lateral_last;
    const double middle = 0.5 * (open + hidden);
    const double shifted = open + std::copysign(0.5 * t.width, hidden - open);
    center = center + (shifted - middle) * object.lateral;
    noise *= 1.5;
  } else if (first_hidden && last_hidden) {
    noise *= 2.5;
  }
  const bool narrow = object.parts == 1 && object.width <= kNarrow;
  if (t.whole && narrow && t.width > 1.3 * object.width) {noise = std::max(noise, kLegNoise);}
  t.whole = t.whole || !narrow;

  const bool reappeared = t.hidden_s + t.absent_s > 0.3;
  if (t.state == TrackState::kMoving && t.hidden_s > kDoubtAfter &&
    object.arrived < kArrivedShare)
  {
    t.memory.onDoubt();
    setOrigin(frame, t, object);
  }
  t.model.correct(center, noise);
  if (!first_hidden && !last_hidden) {
    // The size of a known object is stable. A sudden growth is more likely a
    // neighbor whose returns have been mixed in, so it is learned slowly.
    const bool settled_size = frame.now - t.born > kYoung;
    auto follow = [&](double & value, double target) {
      const bool sudden = settled_size && target > 1.4 * value;
      value += (target > value && !sudden ? 0.4 : 0.05) * (target - value);
    };
    follow(t.width, object.width);
    follow(t.length, object.length);
  }
  const std::size_t stride = (object.rays.size() + kShapePoints - 1) / kShapePoints;
  t.shape.clear();
  double farthest = 0.0;
  for (std::size_t k = 0; k < object.rays.size(); k += stride) {
    t.shape.push_back(frame.point[object.rays[k]] - center);
    farthest = std::max(farthest, norm(t.shape.back()));
  }
  t.radius = std::clamp(
    farthest > t.radius ? farthest : t.radius + 0.1 * (farthest - t.radius), 0.10,
    0.75 * config_.max_object_size_m);
  t.seen = true;
  t.points = static_cast<int>(object.rays.size());
  ++t.hits;
  t.absent_s = 0.0;
  t.hidden_s = 0.0;
  if (reappeared) {t.life_valid = false;}
  if (t.state == TrackState::kPaused) {watchForLife(frame, t, object);}
}

bool Tracker::shiftOf(const Frame & frame, const Track & t, const Cluster & object, Vec2 & shift)
{
  // Shift of an object relative to its remembered outline: x across the line of
  // sight, y along it. The mean position of the returns would not do, because it
  // changes whenever a few returns at an edge or on a slanted side come and go.
  std::vector<double> along;
  double first = kInf, last = -kInf;
  for (const int i : object.rays) {
    const Vec2 p = frame.point[i] - t.life_origin;
    const double lateral = dot(p, t.life_lateral), depth = dot(p, t.life_sight);
    first = std::min(first, lateral);
    last = std::max(last, lateral);
    const auto after = std::lower_bound(
      t.life_outline.begin(), t.life_outline.end(), lateral,
      [](const Vec2 & o, double value) {return o.x < value;});
    if (after == t.life_outline.begin() || after == t.life_outline.end()) {continue;}
    const Vec2 a = *(after - 1), b = *after;
    if (b.x - a.x > 0.10 || std::abs(b.y - a.y) > 0.10) {continue;}  // between two surfaces
    const double k = b.x > a.x ? (lateral - a.x) / (b.x - a.x) : 0.0;
    along.push_back(depth - (a.y + k * (b.y - a.y)));
  }
  if (2 * along.size() < object.rays.size()) {return false;}
  std::nth_element(along.begin(), along.begin() + along.size() / 2, along.end());
  shift.y = along[along.size() / 2];
  // Across the line of sight it has moved only if both of its edges have.
  const double at_first = first - t.life_outline.front().x;
  const double at_last = last - t.life_outline.back().x;
  shift.x = at_first * at_last <= 0.0 ? 0.0 :
    std::abs(at_first) < std::abs(at_last) ? at_first : at_last;
  return true;
}

void Tracker::watchForLife(const Frame & frame, Track & t, const Cluster & object)
{
  // Nobody stands perfectly still for long. Compare the outline of the object,
  // averaged over a short window, with the one it had when it was first seen
  // from this viewpoint. A different viewpoint or a partly hidden object only
  // restarts the comparison.
  const Vec2 viewpoint = frame.pose.translation();
  const Vec2 sight = object.centroid - viewpoint;
  const double range = std::max(norm(sight), 0.1);
  Vec2 shift;
  const bool comparable = t.life_valid && object.foreground() &&
    distance(viewpoint, t.life_viewpoint) < 0.25 && dot(sight, t.life_sight) > 0.995 * range &&
    object.width<1.3 * t.life_width && object.width>0.7 * t.life_width &&
    shiftOf(frame, t, object, shift);
  t.life_observed = false;
  if (!comparable) {
    t.life_valid = object.foreground();
    t.life_age = 0.0;
    t.life_mean = t.life_last = {0.0, 0.0};
    t.life_variance = 0.0;
    t.life_viewpoint = viewpoint;
    t.life_width = object.width;
    t.life_origin = object.centroid;
    t.life_sight = (1.0 / range) * sight;
    t.life_lateral = {-t.life_sight.y, t.life_sight.x};
    t.life_outline.clear();
    for (const int i : object.rays) {
      const Vec2 p = frame.point[i] - t.life_origin;
      t.life_outline.push_back({dot(p, t.life_lateral), dot(p, t.life_sight)});
    }
    std::sort(
      t.life_outline.begin(), t.life_outline.end(),
      [](const Vec2 & a, const Vec2 & b) {return a.x < b.x;});
    return;
  }
  // Differences between consecutive scans measure the noise of the shift.
  const double blend = std::min(1.0, frame.dt / kLifeWindow);
  const double slow = std::min(1.0, frame.dt / (4.0 * kLifeWindow));
  const double jump = 0.25 * squaredNorm(shift - t.life_last);
  t.life_variance += slow * (jump - t.life_variance);
  t.life_last = shift;
  t.life_age += frame.dt;
  t.life_mean = t.life_mean + blend * (shift - t.life_mean);
  if (t.life_age < 3.0 * kLifeWindow) {
    t.life_reference = t.life_mean;
    return;
  }
  t.life_observed = true;
  const double noise = std::sqrt(t.life_variance * blend / (2.0 - blend));
  const double threshold =
    std::max({config_.micro_motion_m, 0.6 * range * frame.spacing, 6.0 * noise});
  if (distance(t.life_mean, t.life_reference) > threshold) {
    t.memory.onSignOfLife();
    t.life_reference = t.life_mean;
  }
}

// ── objects that are not seen ──────────────────────────────────────────────

double Tracker::vacatedShare(
  const Frame & frame, const std::vector<Vec2> & shape, Vec2 center) const
{
  // Share of a remembered surface through which the sensor now sees farther.
  if (shape.empty()) {return 0.0;}
  const Pose2 to_sensor = frame.pose.inverse();
  int through = 0;
  for (const Vec2 & s : shape) {
    const Vec2 local = to_sensor.apply(center + s);
    const int ray = frame.rayTowards(local);
    if (ray < 0) {continue;}
    const double range = norm(local);
    if (frame.beyond[ray] || (frame.valid[ray] && frame.range[ray] > range + 0.20)) {++through;}
  }
  return through / static_cast<double>(shape.size());
}

double Tracker::seenThroughShare(const Frame & frame, const Track & t) const
{
  // Share of the first returns of an object that were measured through the
  // place where it is now. The two places must not overlap: a surface seen at a
  // grazing angle also seems to approach while it comes into view.
  const Vec2 center = t.model.position();
  if (t.origin_shape.empty() || distance(center, t.origin) <
    config_.prove_distance_m + 0.5 * (t.origin_length + t.length))
  {
    return 0.0;
  }
  const double tolerance = 1.5 * frame.spacing;
  int through = 0;
  for (const Vec2 & o : t.origin_shape) {
    const Vec2 to_first = o - t.origin_viewpoint;
    const double bearing = std::atan2(to_first.y, to_first.x);
    const double limit = norm(to_first) - config_.prove_distance_m;
    through += std::any_of(
      t.shape.begin(), t.shape.end(), [&](const Vec2 & s) {
        const Vec2 to_now = center + s - t.origin_viewpoint;
        return norm(to_now) < limit &&
               std::abs(wrapAngle(std::atan2(to_now.y, to_now.x) - bearing)) < tolerance;
      }) ? 1 : 0;
  }
  return through / static_cast<double>(t.origin_shape.size());
}

void Tracker::updateMissing(const Frame & frame, int index)
{
  Track & t = tracks_[index];
  const Vec2 local = frame.pose.inverse().apply(t.model.position());
  const double range = norm(local);
  if (range > config_.max_range_m) {
    finished_[index] = 1;
    return;
  }
  // Look at the place where the object should be.
  int hidden = 0, total = 0;
  const int middle = frame.rayTowards(local);
  if (middle >= 0) {
    const double reach = std::clamp(0.4 * t.width, 0.08, 0.5);
    const int half = std::min(
      frame.size / 4, static_cast<int>(std::atan2(reach, std::max(range, 0.2)) / frame.spacing));
    for (int offset = -half; offset <= half; ++offset) {
      const int ray = frame.next(middle, offset);
      if (ray < 0) {continue;}
      if (!frame.valid[ray] && !frame.beyond[ray]) {continue;}
      ++total;
      if (frame.beyond[ray]) {continue;}
      const bool in_front = frame.range[ray] < range - 0.5 * t.radius;
      const bool behind = frame.range[ray] > range + t.radius + 0.10;
      const bool other_object = owner_[ray] >= 0 && owner_[ray] != index;
      if (in_front || (other_object && !behind)) {++hidden;}
    }
  }
  if (total > 0 && 2 * hidden < total) {
    t.absent_s += frame.dt;
  } else {
    t.hidden_s += frame.dt;
  }

  const double patience = t.state == TrackState::kPaused ?
    std::min(config_.paused_occlusion_memory_s, std::max(t.memory.proof(), 1.0)) :
    config_.occlusion_memory_s;
  const double absent_limit = t.memory.proven() ? kAbsentLimit : 0.25;
  if (t.state == TrackState::kCandidate || t.absent_s > absent_limit || t.hidden_s > patience) {
    finished_[index] = 1;
  }
}

// ── life cycle ─────────────────────────────────────────────────────────────

void Tracker::updateState(const Frame & frame, int index)
{
  Track & t = tracks_[index];
  if (t.state == TrackState::kSettled || finished_[index]) {return;}
  const Vec2 position = t.model.position();
  const double speed = t.model.speed();

  auto enter = [&](TrackState state) {
    t.state = state;
    t.state_since = frame.now;
    t.slow_s = 0.0;
  };

  // It has moved if it is somewhere else and either the place where it was
  // first seen is empty now, or the place where it is now was empty then.
  // Structure that comes into view little by little never passes this test,
  // however much its visible part shifts.
  if (t.seen && !t.memory.proven() &&
    distance(position, t.origin) > config_.prove_distance_m &&
    (vacatedShare(frame, t.origin_shape, {0.0, 0.0}) >= 0.5 ||
    seenThroughShare(frame, t) >= 0.5))
  {
    t.memory.onArrival();
    t.memory.onProven();
    t.memory.onTravel(distance(position, t.origin));
    t.travel_anchor = position;
    if (t.state == TrackState::kCandidate) {enter(TrackState::kMoving);}
  }

  const double step = distance(position, t.travel_anchor);
  if (t.seen && t.memory.proven() &&
    step > std::max(kTravelStep, 3.0 * std::sqrt(t.model.positionVariance())))
  {
    if (speed > config_.moving_speed_mps && t.model.movingProbability() > 0.5) {
      t.memory.onTravel(step);
    }
    t.travel_anchor = position;
  }

  // Until then it only has the credit of its arrival, whether it seems to move
  // or not.
  if (t.seen && t.state == TrackState::kMoving && !t.memory.proven()) {
    t.memory.onStill(frame.dt);
  }

  if (t.state == TrackState::kMoving && t.seen) {
    t.slow_s = speed < config_.paused_speed_mps ? t.slow_s + frame.dt : 0.0;
    if (t.slow_s >= config_.pause_confirm_s) {
      enter(TrackState::kPaused);
      t.pause_position = position;
      t.life_valid = false;
    }
  } else if (t.state == TrackState::kPaused && t.seen) {
    if (speed > config_.moving_speed_mps && distance(position, t.pause_position) > 0.10) {
      if (t.memory.proven()) {t.memory.onResume();}
      enter(TrackState::kMoving);
    } else if (distance(position, t.pause_position) > kResumeDistance) {
      // A slow shift of a standing object: evidence of life, not a new walk.
      t.pause_position = position;
      t.memory.onSignOfLife();
    } else {
      t.memory.onStill(t.life_observed ? frame.dt : kBlindRate * frame.dt);
    }
  }
  if (t.id == 0 && t.mobile() && t.memory.proven() && frame.now - t.born >= kIdentityAge) {
    t.id = next_id_++;
  }
}

void Tracker::release(const Frame & frame, EvidenceGrid & grid, int index)
{
  Track & t = tracks_[index];
  for (int i = 0; i < frame.size; ++i) {
    if (owner_[i] != index) {continue;}
    grid.establish(frame.point[i]);
    owner_[i] = -1;
    unowned_[i] = Unowned::kStructure;
  }
  if (t.memory.proven()) {
    t.state = TrackState::kSettled;
    t.state_since = frame.now;
  } else {
    finished_[index] = 1;
  }
}

bool Tracker::wakeSettled(const Frame & frame, EvidenceGrid & grid, const Cluster & cluster)
{
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    Track & t = tracks_[k];
    if (t.state != TrackState::kSettled || finished_[k]) {continue;}
    const Vec2 center = t.model.position();
    if (distance(center, cluster.center) > t.radius + 0.5) {continue;}
    double nearest = kInf;
    for (const int i : cluster.rays) {
      for (const Vec2 & s : t.shape) {
        nearest = std::min(nearest, distance(frame.point[i], center + s));
      }
    }
    // Someone else may walk past: the object must also have left part of its place.
    if (nearest > 0.35 || vacatedShare(frame, t.shape, center) < 0.15) {continue;}

    Cluster object = cluster;
    for (int i = 0; i < frame.size; ++i) {
      if (!frame.valid[i] || owner_[i] >= 0) {continue;}
      if (frame.place[i] != Place::kStructure && frame.place[i] != Place::kNearStructure) {
        continue;
      }
      const Vec2 p = frame.point[i] - center;
      if (squaredNorm(p) > (t.radius + 0.15) * (t.radius + 0.15)) {continue;}
      const bool on_shape = std::any_of(
        t.shape.begin(), t.shape.end(), [&](Vec2 s) {
          return squaredNorm(p - s) < 0.15 * 0.15;
        });
      if (on_shape) {object.rays.push_back(i);}
    }
    for (const Vec2 & s : t.shape) {
      grid.withdraw(center + s);
    }
    std::sort(object.rays.begin(), object.rays.end());
    measure(frame, object);
    t.state = TrackState::kMoving;
    t.state_since = frame.now;
    t.slow_s = 0.0;
    t.model.restart(object.center);
    t.travel_anchor = object.center;
    t.memory.onResume();
    observe(frame, static_cast<int>(k), std::move(object));
    return true;
  }
  return false;
}

std::vector<std::size_t> Tracker::coherentMembers(
  int index, const std::vector<Cluster> & clusters, std::vector<int> & assigned,
  std::vector<int> & inherits) const
{
  std::vector<std::size_t> members;
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    if (assigned[c] == index) {members.push_back(c);}
  }
  if (members.size() < 2) {return members;}

  // Two people can end up in one object, for example if one of them was hidden
  // when they met. When they part, keep the surfaces around the one closest to
  // the prediction; the rest becomes a new object that inherits the memory.
  const Track & t = tracks_[index];
  const Vec2 predicted = t.model.position();
  std::sort(
    members.begin(), members.end(), [&](std::size_t a, std::size_t b) {
      return distance(clusters[a].center, predicted) < distance(clusters[b].center, predicted);
    });
  std::vector<std::size_t> kept{members.front()};
  for (std::size_t m = 1; m < members.size(); ++m) {
    const Cluster & candidate = clusters[members[m]];
    bool fits = true;
    for (const std::size_t other : kept) {
      const Cluster & c = clusters[other];
      const double reach = candidate.width <= kNarrow && c.width <= kNarrow ?
        config_.leg_gap_m + 0.05 :
        std::max(0.5 * (c.length + candidate.length) + 0.15, 0.9 * t.length);
      fits = fits && distance(c.center, candidate.center) <= reach;
    }
    if (fits) {
      kept.push_back(members[m]);
    } else {
      assigned[members[m]] = -1;
      inherits[members[m]] = index;
    }
  }
  return kept;
}

void Tracker::spawn(
  const Frame & frame, EvidenceGrid & grid, std::vector<Cluster> & clusters,
  std::vector<int> & assigned, const std::vector<int> & inherits)
{
  auto create = [&](Cluster object, TrackState state, int parent = -1) {
    Track t(config_, object.center);
    if (parent >= 0) {t.memory = tracks_[parent].memory;}
    t.state = state;
    t.born = t.state_since = frame.now;
    t.width = object.width;
    t.length = object.length;
    if (state == TrackState::kMoving) {
      t.memory.onArrival();
      captureTrailingRays(frame, grid, object);
    }
    t.key = next_key_++;
    setOrigin(frame, t, object);
    double nearest = kJoinDistance;
    for (const Track & other : tracks_) {
      const double d = distance(other.model.position(), object.center);
      if (other.state != TrackState::kSettled && d < nearest) {
        nearest = d;
        t.partner = other.key;
      }
    }
    tracks_.push_back(std::move(t));
    finished_.push_back(0);
    observe(frame, static_cast<int>(tracks_.size()) - 1, std::move(object));
  };
  const auto min_points = static_cast<std::size_t>(config_.min_object_points);

  // Two narrow surfaces next to each other are the legs of one person.
  auto withOtherLeg = [&](std::size_t c) {
    Cluster object = clusters[c];
    assigned[c] = 0;
    if (object.width > kNarrow) {return object;}
    double best = config_.leg_gap_m;
    std::size_t partner = c;
    for (std::size_t o = 0; o < clusters.size(); ++o) {
      if (assigned[o] >= 0 || clusters[o].width > kNarrow || clusters[o].touches_structure) {
        continue;
      }
      const double d = distance(clusters[o].center, clusters[c].center);
      if (d < best) {
        best = d;
        partner = o;
      }
    }
    if (partner != c) {
      assigned[partner] = 0;
      object.rays.insert(
        object.rays.end(), clusters[partner].rays.begin(), clusters[partner].rays.end());
      std::sort(object.rays.begin(), object.rays.end());
      measure(frame, object);
    }
    return object;
  };

  for (std::size_t c = 0; c < clusters.size(); ++c) {
    if (assigned[c] >= 0 || clusters[c].length > config_.max_object_size_m ||
      (clusters[c].arrived < kArrivedShare && inherits[c] < 0))
    {
      continue;
    }
    Cluster object = withOtherLeg(c);
    if (object.rays.size() < min_points) {continue;}
    if (inherits[c] >= 0 || !wakeSettled(frame, grid, object)) {
      create(std::move(object), TrackState::kMoving, inherits[c]);
    }
  }

  // Person-sized surfaces in space never observed before are followed as
  // candidates, in case someone walks in from around a corner.
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    if (assigned[c] >= 0 || clusters[c].rays.size() < min_points || !clusters[c].foreground() ||
      clusters[c].touches_structure || clusters[c].length > kPersonLength)
    {
      continue;
    }
    create(withOtherLeg(c), TrackState::kCandidate);
  }
}

void Tracker::handOver(const Frame & frame)
{
  // Nobody vanishes. If the place of an object is empty and a new object has
  // appeared next to it since, they are the same one.
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    Track & lost = tracks_[k];
    if (finished_[k] || lost.seen || lost.absent_s < kHandOverDelay || lost.id == 0 ||
      !lost.mobile())
    {
      continue;
    }
    double nearest = kHandOverDistance;
    std::size_t heir = tracks_.size();
    for (std::size_t o = 0; o < tracks_.size(); ++o) {
      const Track & t = tracks_[o];
      if (finished_[o] || !t.seen || t.id != 0 || t.state == TrackState::kSettled ||
        frame.now - t.born > lost.absent_s + lost.hidden_s + 1.0)
      {
        continue;
      }
      const double d = distance(t.model.position(), lost.model.position());
      if (d < nearest) {
        nearest = d;
        heir = o;
      }
    }
    if (heir == tracks_.size()) {continue;}
    Track & t = tracks_[heir];
    t.id = lost.id;
    t.memory = lost.memory;
    t.memory.onResume();
    t.born = lost.born;
    t.whole = t.whole || lost.whole;
    t.width = std::max(t.width, lost.width);
    t.length = std::max(t.length, lost.length);
    t.travel_anchor = t.model.position();
    if (t.state == TrackState::kCandidate) {
      t.state = TrackState::kMoving;
      t.state_since = frame.now;
    }
    finished_[k] = 1;
  }
}

void Tracker::joinLegs()
{
  // Two objects that appeared next to each other and have stayed together,
  // one of which has only ever shown a single leg, are one person.
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    Track & t = tracks_[k];
    if (t.partner == 0 || finished_[k] || t.state == TrackState::kSettled) {continue;}
    const auto it = std::find_if(
      tracks_.begin(), tracks_.end(), [&](const Track & o) {
        return o.key == t.partner;
      });
    if (it == tracks_.end() || it->state == TrackState::kSettled ||
      finished_[static_cast<std::size_t>(it - tracks_.begin())] != 0)
    {
      t.partner = 0;
      continue;
    }
    const double d = distance(t.model.position(), it->model.position());
    if (d > kJoinDistance) {
      t.partner = 0;
      continue;
    }
    if (!t.seen || !it->seen || t.hits < 3 || d > config_.leg_gap_m || (t.whole && it->whole) ||
      t.width > kNarrow || (it->whole && it->width > kPersonLength))
    {
      continue;
    }
    const auto keep = static_cast<int>(it - tracks_.begin());
    for (int & o : owner_) {
      if (o == static_cast<int>(k)) {o = keep;}
    }
    const Vec2 offset = t.model.position() - it->model.position();
    for (const Vec2 & s : t.shape) {
      it->shape.push_back(s + offset);
    }
    it->radius = std::max(it->radius, d + t.radius);
    it->whole = true;
    if (it->state == TrackState::kCandidate && t.mobile()) {
      it->state = t.state;
      it->state_since = t.state_since;
      it->memory = t.memory;
      it->travel_anchor = it->model.position();
    }
    finished_[k] = 1;
  }
}

void Tracker::removeFinished()
{
  std::vector<int> renumbered(tracks_.size(), -1);
  std::size_t kept = 0;
  for (std::size_t k = 0; k < tracks_.size(); ++k) {
    if (finished_[k]) {continue;}
    renumbered[k] = static_cast<int>(kept);
    if (kept != k) {tracks_[kept] = std::move(tracks_[k]);}
    ++kept;
  }
  if (kept == tracks_.size()) {return;}
  tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(kept), tracks_.end());
  finished_.assign(kept, 0);
  for (int & o : owner_) {
    if (o >= 0) {o = renumbered[o];}
  }
}

void Tracker::update(const Frame & frame, EvidenceGrid & grid)
{
  owner_.assign(frame.size, -1);
  unowned_.assign(frame.size, Unowned::kNone);
  finished_.assign(tracks_.size(), 0);

  claimRays(frame);
  std::vector<Cluster> clusters = clusterRays(frame, selectCandidates(frame));
  for (int i = 0; i < frame.size; ++i) {
    if (frame.valid[i]) {unowned_[i] = Unowned::kStructure;}
  }
  std::vector<int> assigned;
  splitSharedClusters(frame, clusters, assigned);
  std::vector<int> inherits;
  associate(clusters, assigned, inherits);

  // Classify every candidate; objects overwrite this for their own returns.
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    const Cluster & cluster = clusters[c];
    const bool compact = cluster.length <= config_.max_object_size_m;
    for (const int i : cluster.rays) {
      if (frame.place[i] == Place::kFree) {
        unowned_[i] = compact ? Unowned::kArriving : Unowned::kStray;
      } else if (frame.place[i] == Place::kUnknown) {
        const bool person_sized = cluster.length <= kPersonLength && !cluster.touches_structure;
        unowned_[i] = person_sized ? Unowned::kCompact : Unowned::kWallLike;
      }
    }
  }

  const auto known = static_cast<int>(tracks_.size());
  for (int k = 0; k < known; ++k) {
    const std::vector<std::size_t> members = coherentMembers(k, clusters, assigned, inherits);
    if (members.empty()) {continue;}
    Cluster object;
    for (const std::size_t c : members) {
      object.rays.insert(object.rays.end(), clusters[c].rays.begin(), clusters[c].rays.end());
    }
    const auto parts = members.size();
    if (parts > 1) {std::sort(object.rays.begin(), object.rays.end());}
    measure(frame, object);
    if (tracks_[k].mobile() && frame.now - tracks_[k].born < kYoung) {
      captureTrailingRays(frame, grid, object);
    }
    observe(frame, k, std::move(object));
  }
  spawn(frame, grid, clusters, assigned, inherits);

  for (int k = 0; k < static_cast<int>(tracks_.size()); ++k) {
    Track & t = tracks_[k];
    if (t.state == TrackState::kSettled) {
      // The memory of places follows the robot, and so do settled objects.
      if (distance(t.model.position(), frame.pose.translation()) > config_.max_range_m + 2.0) {
        finished_[k] = 1;
        continue;
      }
      // Taken away while nobody was looking.
      t.absent_s = vacatedShare(
        frame, t.shape,
        t.model.position()) > 0.6 ? t.absent_s + frame.dt : 0.0;
      if (t.absent_s > 2.0) {finished_[k] = 1;}
      continue;
    }
    if (!t.seen) {
      updateMissing(frame, k);
    }
    updateState(frame, k);
    if (t.mobile() && t.seen && t.memory.exhausted()) {release(frame, grid, k);}
  }
  handOver(frame);
  joinLegs();
  removeFinished();
}

}  // namespace trayecto
