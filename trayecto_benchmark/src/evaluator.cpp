// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto_benchmark/evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

#include "trayecto/assignment.hpp"

namespace trayecto_benchmark
{

using trayecto::Label;
using trayecto::TrackState;

namespace
{
constexpr double kMatchDistance = 0.50;  // [m]
constexpr double kTransition = 0.7;      // label changes are not judged this soon after one [s]
constexpr int kVisibleRays = 5;
// An object is judged once the sensor has seen it move for this long. Nobody
// can know that somebody who already stood there has moved before.
constexpr double kMotionSeen = 0.5;
// Somebody who comes back after this long out of sight counts as a new person,
// because nothing in a laser scan can tell who they are.
constexpr double kForgotten = 30.0;
}  // namespace

void Evaluator::add(
  const SimulatedScan & scan, const std::vector<Actor> & actors, const MethodOutput & out)
{
  const double t = scan.stamp;
  const auto n = scan.ranges.size();
  std::map<int, const Actor *> by_id;
  for (const auto & a : actors) {
    by_id[a.id()] = &a;
  }

  // State history (also before the evaluation starts).
  for (const auto & a : actors) {
    Truth & g = truth_[a.id()];
    if (a.state().present && a.state().moving != g.moving) {
      g.moving = a.state().moving;
      g.since = t;
      g.stopped_at = g.moving ? -1.0 : t;
      g.waiting_for_zero = !g.moving;
      g.zero_count = 0;
      g.parked_at = !g.moving ? t : -1.0;
      g.parked_static = 0;
      g.released_at = -1.0;
    }
  }
  if (t < warmup_s_) {return;}
  times_.push_back(out.time_ms);

  std::map<int, int> rays, statics;
  for (const int source : scan.source) {
    if (source > 0) {++rays[source];}
  }
  for (const auto & [id, count] : rays) {
    if (count < kVisibleRays) {continue;}
    Truth & g = truth_[id];
    if (g.last_visible >= 0.0 && t - g.last_visible > kForgotten) {
      past_ids_.push_back(g.ids);
      g.ids.clear();
      g.last_match = 0;
      g.motion_seen_s = 0.0;
      g.first_visible = g.first_identified = -1.0;
      ++g.encounter;
    }
    g.last_visible = t;
  }
  auto judged = [&](int id) {return truth_[id].motion_seen_s >= kMotionSeen;};
  const double angle_min = -3.14159265358979323846;
  const double increment = 2.0 * 3.14159265358979323846 / static_cast<double>(n);
  for (std::size_t i = 0; i < n; ++i) {
    const int source = scan.source[i];
    if (source < 0) {continue;}
    const Label label = out.labels[i];
    if (source == 0) {
      ++structure_rays_;
      structure_dynamic_ += label == Label::kMoving || label == Label::kPaused ? 1 : 0;
      structure_pending_ += label == Label::kPending ? 1 : 0;
      const double angle = angle_min + static_cast<double>(i) * increment;
      const Vec2 p = scan.true_pose.apply(
        {scan.ranges[i] * std::cos(angle), scan.ranges[i] * std::sin(angle)});
      const std::pair<int, int> key{
        static_cast<int>(std::floor(p.x / 0.25)), static_cast<int>(std::floor(p.y / 0.25))};
      auto [it, inserted] = surface_.try_emplace(key, t, -1.0);
      if (label == Label::kStatic && it->second.second < 0.0) {it->second.second = t;}
      ++surface_hits_[key];
      (void)inserted;
      continue;
    }
    statics[source] += label == Label::kStatic ? 1 : 0;
    const Actor & actor = *by_id.at(source);
    if (!actor.state().moving && !judged(source)) {continue;}
    if (actor.state().moving) {
      ++moving_rays_;
      moving_static_ += label == Label::kStatic ? 1 : 0;
    } else {
      ++paused_rays_;
      paused_static_ += label == Label::kStatic ? 1 : 0;
    }
    if (t - truth_[source].since > kTransition) {
      ++state_rays_;
      const Label expected = actor.state().moving ? Label::kMoving : Label::kPaused;
      state_correct_ += label == expected ? 1 : 0;
    }
  }

  if (events_ != nullptr) {
    int wrong = 0;
    Vec2 where{0.0, 0.0};
    for (std::size_t i = 0; i < n; ++i) {
      if (scan.source[i] != 0 ||
        (out.labels[i] != Label::kMoving && out.labels[i] != Label::kPaused))
      {
        continue;
      }
      const double angle = angle_min + static_cast<double>(i) * increment;
      where = where + scan.true_pose.apply(
        {scan.ranges[i] * std::cos(angle), scan.ranges[i] * std::sin(angle)});
      ++wrong;
    }
    if (wrong > 0) {
      *events_ << "structure t=" << t << " " << wrong << " returns labeled dynamic around ("
               << where.x / wrong << "," << where.y / wrong << "), robot at (" << scan.true_pose.x
               << "," << scan.true_pose.y << ")\n";
    }
  }

  // Release of something left for good.
  for (auto & [id, count] : rays) {
    Truth & g = truth_[id];
    if (g.parked_at < 0.0 || g.released_at >= 0.0) {continue;}
    g.parked_static = 2 * statics[id] > count ? g.parked_static + 1 : 0;
    if (g.parked_static >= 5) {g.released_at = t - 4.0 * period_s_;}
  }

  // Tracking: match visible objects that have moved with the reported tracks.
  std::vector<int> objects;
  for (const auto & a : actors) {
    if (!a.state().present || rays[a.id()] < kVisibleRays) {continue;}
    Truth & g = truth_[a.id()];
    if (a.state().moving) {
      if (g.first_visible < 0.0) {g.first_visible = t;}
      g.motion_seen_s += period_s_;
    }
    if (judged(a.id())) {objects.push_back(a.id());}
  }
  std::vector<const trayecto::TrackReport *> tracks;
  for (const auto & track : out.tracks) {
    if (track.state != TrackState::kSettled) {tracks.push_back(&track);}
  }
  std::vector<double> cost(objects.size() * tracks.size(), 1e3);
  for (std::size_t o = 0; o < objects.size(); ++o) {
    for (std::size_t k = 0; k < tracks.size(); ++k) {
      const double d =
        trayecto::distance(by_id[objects[o]]->state().position, tracks[k]->position);
      if (d > kMatchDistance) {continue;}
      const bool same =
        truth_[objects[o]].last_match == static_cast<int>(tracks[k]->id);
      cost[o * tracks.size() + k] = d - (same ? 1.0 : 0.0) + 1.0;
    }
  }
  const auto match = trayecto::assign(
    cost, static_cast<int>(objects.size()), static_cast<int>(tracks.size()), 1e2);
  std::set<const trayecto::TrackReport *> matched;
  for (std::size_t o = 0; o < objects.size(); ++o) {
    ++gt_;
    Truth & g = truth_[objects[o]];
    if (match[o] < 0) {
      ++misses_;
      continue;
    }
    const auto & track = *tracks[match[o]];
    matched.insert(&track);
    const auto id = static_cast<int>(track.id);
    if (g.last_match != 0 && g.last_match != id) {
      ++switches_;
      if (events_ != nullptr) {
        double nearest = 1e9;
        for (const auto & a : actors) {
          if (a.id() != objects[o] && a.state().present) {
            nearest = std::min(
              nearest, trayecto::distance(
                a.state().position, by_id[objects[o]]->state().position));
          }
        }
        const Vec2 p = by_id[objects[o]]->state().position;
        *events_ << "switch t=" << t << " person " << objects[o] << " at (" << p.x << "," << p.y
                 << ") rays=" << rays[objects[o]] << (g.moving ? " moving" : " paused") << " id "
                 << g.last_match << "->" << id << " nearest person " << nearest << " m\n";
      }
    }
    if (g.first_identified < 0.0) {
      g.first_identified = t;
      identify_times_.push_back(t - g.first_visible);
    }
    g.last_match = id;
    if (std::find(g.ids.begin(), g.ids.end(), id) == g.ids.end()) {g.ids.push_back(id);}
    ++overlap_[{objects[o] + 1000 * g.encounter, id}];

    // Velocity.
    const ActorState & s = by_id[objects[o]]->state();
    const double speed = trayecto::norm(track.velocity);
    if (s.moving && t - g.since > 1.0) {
      const Vec2 error = track.velocity - s.velocity;
      speed_error2_ += trayecto::squaredNorm(error);
      direction_error_ += std::abs(
        trayecto::wrapAngle(
          std::atan2(track.velocity.y, track.velocity.x) -
          std::atan2(s.velocity.y, s.velocity.x)));
      ++speed_samples_;
    }
    if (g.waiting_for_zero && !s.moving) {
      g.zero_count = speed < 0.10 ? g.zero_count + 1 : 0;
      if (g.zero_count >= 3) {
        zero_times_.push_back(t - 2.0 * period_s_ - g.stopped_at);
        g.waiting_for_zero = false;
      }
    }
  }
  // A track on somebody who is hardly visible, or not judged yet, is neither
  // right nor wrong. A second track on the same person is wrong.
  std::set<int> found;
  for (std::size_t o = 0; o < objects.size(); ++o) {
    if (match[o] >= 0) {found.insert(objects[o]);}
  }
  auto excused = [&](const trayecto::TrackReport & track) {
    return track.occluded || std::any_of(
      actors.begin(), actors.end(), [&](const Actor & a) {
        return a.state().present && found.count(a.id()) == 0 &&
               trayecto::distance(a.state().position, track.position) < kMatchDistance;
      });
  };
  for (const auto * track : tracks) {
    if (matched.count(track) > 0) {
      ++track_frames_;
    } else if (!excused(*track)) {
      ++track_frames_;
      ++false_tracks_;
      if (events_ != nullptr) {
        *events_ << "false t=" << t << " id " << track->id << " at (" << track->position.x << ","
                 << track->position.y << ") size " << track->size << '\n';
      }
    }
  }
}

std::map<std::string, double> Evaluator::results() const
{
  std::map<std::string, double> r;
  auto share = [&](const std::string & name, std::int64_t part, std::int64_t whole) {
    if (whole > 0) {r[name] = 100.0 * static_cast<double>(part) / static_cast<double>(whole);}
  };
  share("leak_moving_pct", moving_static_, moving_rays_);
  share("leak_paused_pct", paused_static_, paused_rays_);
  share("leak_pct", moving_static_ + paused_static_, moving_rays_ + paused_rays_);
  share("state_accuracy_pct", state_correct_, state_rays_);
  share("structure_as_dynamic_pct", structure_dynamic_, structure_rays_);
  share("structure_pending_pct", structure_pending_, structure_rays_);

  if (gt_ > 0) {
    r["mota_pct"] = 100.0 *
      (1.0 - static_cast<double>(misses_ + false_tracks_ + switches_) / static_cast<double>(gt_));
    // IDF1: the best one-to-one pairing of people and identities over the run.
    std::vector<int> objects, ids;
    for (const auto & [key, count] : overlap_) {
      if (std::find(objects.begin(), objects.end(), key.first) == objects.end()) {
        objects.push_back(key.first);
      }
      if (std::find(ids.begin(), ids.end(), key.second) == ids.end()) {ids.push_back(key.second);}
      (void)count;
    }
    std::vector<double> cost(objects.size() * ids.size(), 1e9);
    for (std::size_t o = 0; o < objects.size(); ++o) {
      for (std::size_t k = 0; k < ids.size(); ++k) {
        const auto it = overlap_.find({objects[o], ids[k]});
        if (it != overlap_.end()) {
          cost[o * ids.size() + k] = 1e6 - static_cast<double>(it->second);
        }
      }
    }
    const auto match = trayecto::assign(
      cost, static_cast<int>(objects.size()), static_cast<int>(ids.size()), 1e8);
    std::int64_t agreed = 0;
    for (std::size_t o = 0; o < objects.size(); ++o) {
      if (match[o] >= 0) {agreed += overlap_.at({objects[o], ids[match[o]]});}
    }
    if (gt_ + track_frames_ > 0) {
      r["idf1_pct"] =
        100.0 * 2.0 * static_cast<double>(agreed) / static_cast<double>(gt_ + track_frames_);
    }
    r["id_switches"] = static_cast<double>(switches_);
    // An identity is kept if a person had one identity only, used by no one else.
    std::vector<std::vector<int>> histories;
    for (const auto & ids_before : past_ids_) {
      if (!ids_before.empty()) {histories.push_back(ids_before);}
    }
    for (const auto & entry : truth_) {
      if (!entry.second.ids.empty()) {histories.push_back(entry.second.ids);}
    }
    std::map<int, int> users;
    for (const auto & history : histories) {
      for (const int i : history) {
        ++users[i];
      }
    }
    const auto kept = std::count_if(
      histories.begin(), histories.end(), [&](const auto & h) {
        return h.size() == 1 && users[h.front()] == 1;
      });
    if (!histories.empty()) {
      r["identity_kept_pct"] =
        100.0 * static_cast<double>(kept) / static_cast<double>(histories.size());
      r["all_identities_kept"] = kept == static_cast<std::int64_t>(histories.size()) ? 1.0 : 0.0;
    }
  }
  if (speed_samples_ > 0) {
    r["velocity_rmse_mps"] = std::sqrt(speed_error2_ / static_cast<double>(speed_samples_));
    r["direction_error_deg"] =
      direction_error_ / static_cast<double>(speed_samples_) * 57.29577951308232;
  }
  auto mean = [](const std::vector<double> & v) {
    return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  };
  if (!zero_times_.empty()) {r["time_to_zero_s"] = mean(zero_times_);}
  if (!identify_times_.empty()) {r["time_to_identity_s"] = mean(identify_times_);}
  for (const auto & [id, g] : truth_) {
    if (g.parked_at >= 0.0) {
      r["release_s:" + std::to_string(id)] =
        g.released_at >= 0.0 ? g.released_at - g.parked_at : -1.0;
    }
  }

  std::vector<double> delays;
  std::int64_t never = 0;
  for (const auto & [key, times] : surface_) {
    if (times.first <= warmup_s_ + 0.5 || surface_hits_.at(key) < 10) {continue;}
    if (times.second < 0.0) {
      ++never;
    } else {
      delays.push_back(times.second - times.first);
    }
  }
  if (!delays.empty()) {
    r["wall_delay_mean_s"] = mean(delays);
    std::sort(delays.begin(), delays.end());
    r["wall_delay_p95_s"] = delays[(delays.size() - 1) * 95 / 100];
    r["wall_never_pct"] =
      100.0 * static_cast<double>(never) / static_cast<double>(delays.size() + never);
  }
  if (!times_.empty()) {
    std::vector<double> sorted = times_;
    std::sort(sorted.begin(), sorted.end());
    r["time_mean_ms"] = mean(sorted);
    r["time_p99_ms"] = sorted[(sorted.size() - 1) * 99 / 100];
    r["time_max_ms"] = sorted.back();
  }
  return r;
}

}  // namespace trayecto_benchmark
