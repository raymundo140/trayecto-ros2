// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/filter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

namespace trayecto
{

namespace
{
constexpr double kTwoPi = 6.28318530717958647693;
constexpr double kMaxObservation = 0.25;  // evidence one scan may add [s]
constexpr double kClockReset = 1.0;       // backward jump that restarts the filter [s]

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point since)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - since).count();
}

const Config & checked(const Config & config)
{
  const auto errors = config.validate();
  if (!errors.empty()) {
    std::string message = "invalid configuration:";
    for (const auto & e : errors) {
      message += " " + e + ";";
    }
    throw std::invalid_argument(message);
  }
  return config;
}
}  // namespace

Filter::Filter(const Config & config)
: config_(checked(config)), grid_(config_), guard_(config_), tracker_(config_)
{
}

void Filter::reset()
{
  grid_.clear();
  guard_.reset();
  tracker_.reset();
  started_ = false;
  distrusted_s_ = 0.0;
  twist_ = Pose2{};
  result_.stats = FilterStats{};
}

void Filter::load(const ScanView & scan)
{
  const auto n = static_cast<int>(scan.size);
  Frame & f = frame_;
  f.size = n;
  // An upside-down sensor sweeps the other way around.
  const double sign = scan.flipped ? -1.0 : 1.0;
  f.angle_min = sign * scan.angle_min;
  f.angle_increment = sign * scan.angle_increment;
  f.spacing = std::abs(scan.angle_increment);
  f.full_circle = n > 1 && f.spacing * (n + 1.5) >= kTwoPi;
  f.range.assign(n, 0.0);
  f.valid.assign(n, 0);
  f.beyond.assign(n, 0);
  f.own.assign(n, 0);
  f.local.resize(n);
  f.direction.resize(n);
  f.point.resize(n);
  f.place.assign(n, Place::kUnknown);

  // Per-ray times are used only if they describe a plausible sweep.
  const double sweep = scan.time_increment * std::max(n - 1, 0);
  const bool deskew = config_.deskew && sweep > 0.0 && sweep < 1.5 * period_;

  for (int i = 0; i < n; ++i) {
    const double angle = f.angle_min + i * f.angle_increment;
    f.direction[i] = {std::cos(angle), std::sin(angle)};
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r <= 0.0 || r >= scan.range_max) {continue;}
    f.range[i] = r;
    if (r < config_.min_range_m) {
      f.own[i] = 1;
      continue;
    }
    if (r > config_.max_range_m) {
      f.beyond[i] = 1;
      continue;
    }
    f.valid[i] = 1;
    f.local[i] = r * f.direction[i];
    if (deskew) {
      const double t = i * scan.time_increment;
      f.local[i] = Pose2{t * twist_.x, t * twist_.y, t * twist_.yaw}.apply(f.local[i]);
    }
  }
}

const FilterResult & Filter::process(
  const ScanView & scan, const std::optional<Pose2> & input_pose)
{
  const auto begin = Clock::now();
  if (started_ && scan.stamp < last_stamp_ - kClockReset) {reset();}
  if (!started_) {
    started_ = true;
    start_stamp_ = scan.stamp;
    last_stamp_ = scan.stamp - period_;
  }
  const double dt = std::clamp(scan.stamp - last_stamp_, 1e-3, 1.0);
  last_stamp_ = std::max(last_stamp_, scan.stamp);
  if (dt < 0.5) {period_ += 0.1 * (dt - period_);}

  // A pose that is not a number is as good as none.
  std::optional<Pose2> pose = input_pose;
  if (pose && !(std::isfinite(pose->x) && std::isfinite(pose->y) && std::isfinite(pose->yaw))) {
    pose.reset();
  }

  load(scan);
  frame_.now = scan.stamp - start_stamp_;
  frame_.dt = dt;
  FilterStats & stats = result_.stats;
  ++stats.scans;
  grid_.beginScan(frame_.now, std::min(dt, kMaxObservation));

  // 1. Where is the robot, according to both the input pose and the memory?
  tracker_.predict(dt);
  const auto guard_begin = Clock::now();
  PoseGuard::Estimate estimate = guard_.update(frame_, pose, tracker_.discs(), grid_);
  if (estimate.state == GuardState::kDistrusted) {
    distrusted_s_ += dt;
    if (distrusted_s_ > config_.guard_timeout_s) {
      // No pose explains the surroundings any more: start the memory again.
      grid_.clear();
      tracker_.reset();
      ++stats.memory_resets;
      distrusted_s_ = 0.0;
      estimate.state = GuardState::kIdle;
    }
  } else {
    distrusted_s_ = 0.0;
  }
  frame_.pose = estimate.pose;
  const Pose2 step = compose(last_memory_pose_.inverse(), estimate.pose);
  twist_ = {step.x / dt, step.y / dt, step.yaw / dt};
  last_memory_pose_ = estimate.pose;
  stats.guard = estimate.state;
  stats.guard_shift_m = estimate.shift_m;
  stats.guard_shift_rad = estimate.shift_rad;
  if (estimate.state == GuardState::kCorrected) {++stats.guard_corrections;}
  stats.time_guard_ms = elapsedMs(guard_begin);

  // 2. What does the memory know about the place of each return?
  for (int i = 0; i < frame_.size; ++i) {
    if (!frame_.valid[i]) {continue;}
    frame_.point[i] = frame_.pose.apply(frame_.local[i]);
    frame_.place[i] = grid_.classify(frame_.point[i]);
  }

  // 3. Which returns belong to objects?
  const auto tracking_begin = Clock::now();
  tracker_.update(frame_, grid_);
  stats.time_tracking_ms = elapsedMs(tracking_begin);

  // 4. Label the scan, then let it change the memory.
  label();
  const auto memory_begin = Clock::now();
  if (estimate.state != GuardState::kDistrusted) {remember();}
  stats.time_memory_ms = elapsedMs(memory_begin);

  stats.warming_up = frame_.now < config_.warmup_s;
  report();
  stats.time_ms = elapsedMs(begin);
  return result_;
}

void Filter::label()
{
  const auto & owner = tracker_.owner();
  const auto & unowned = tracker_.unowned();
  const auto & tracks = tracker_.tracks();
  result_.labels.assign(frame_.size, Label::kNone);
  result_.track_ids.assign(frame_.size, 0);
  FilterStats & stats = result_.stats;
  stats.valid = stats.statics = stats.moving = stats.paused = stats.pending = 0;

  for (int i = 0; i < frame_.size; ++i) {
    Label label = Label::kNone;
    if (frame_.beyond[i] || frame_.own[i]) {
      label = Label::kStatic;  // outside the memory, or the robot: passed through
    } else if (frame_.valid[i]) {
      if (owner[i] >= 0) {
        const auto & track = tracks[owner[i]];
        result_.track_ids[i] = track.id;
        label = track.state == TrackState::kPaused ? Label::kPaused :
          track.state == TrackState::kMoving ? Label::kMoving : Label::kPending;
      } else {
        switch (unowned[i]) {
          case Unowned::kStructure: label = Label::kStatic; break;
          case Unowned::kArriving: label = Label::kMoving; break;
          default: label = Label::kPending; break;
        }
      }
    }
    result_.labels[i] = label;
    stats.valid += label != Label::kNone ? 1 : 0;
    stats.statics += label == Label::kStatic ? 1 : 0;
    stats.moving += label == Label::kMoving ? 1 : 0;
    stats.paused += label == Label::kPaused ? 1 : 0;
    stats.pending += label == Label::kPending ? 1 : 0;
  }
}

void Filter::remember()
{
  const auto & owner = tracker_.owner();
  const auto & unowned = tracker_.unowned();
  const auto & tracks = tracker_.tracks();
  const double cell = config_.resolution_m;

  // Occupied evidence, and the space around each return that stays untouched.
  for (int i = 0; i < frame_.size; ++i) {
    if (!frame_.valid[i]) {continue;}
    const Vec2 p = frame_.point[i];
    if (owner[i] >= 0 && tracks[owner[i]].mobile()) {
      grid_.protect(p, cell, 0.0);
      continue;
    }
    if (owner[i] >= 0) {  // candidate
      grid_.observeOccupied(p, config_.compact_admit_s);
      grid_.protect(p, config_.free_margin_m, 0.0);
      continue;
    }
    switch (unowned[i]) {
      case Unowned::kStructure:
        grid_.observeOccupied(p, config_.structure_admit_s);
        grid_.protect(p, config_.free_margin_m, config_.structure_hold_s);
        break;
      case Unowned::kWallLike:
        grid_.observeOccupied(p, config_.structure_admit_s);
        grid_.protect(p, config_.free_margin_m, 0.0);
        break;
      case Unowned::kCompact:
        grid_.observeOccupied(p, config_.compact_admit_s);
        grid_.protect(p, config_.free_margin_m, 0.0);
        break;
      default:
        grid_.observeOccupied(p, config_.stray_admit_s);
        grid_.protect(p, cell, 0.0);
        break;
    }
  }

  // Free evidence along the rays.
  int usable = 0;
  for (int i = 0; i < frame_.size; ++i) {
    usable += frame_.valid[i] || frame_.beyond[i] ? 1 : 0;
  }
  const int stride = std::max(1, (usable + config_.max_carved_rays - 1) / config_.max_carved_rays);
  const Vec2 origin = frame_.pose.translation();
  int counter = static_cast<int>(result_.stats.scans % static_cast<std::uint64_t>(stride));
  for (int i = 0; i < frame_.size; ++i) {
    double reach = 0.0;
    if (frame_.valid[i]) {
      reach = frame_.range[i] - cell;
    } else if (frame_.beyond[i]) {
      reach = config_.max_range_m;
    } else if (!frame_.own[i] && config_.no_return_range_m > 0.0) {
      reach = std::min(config_.no_return_range_m, config_.max_range_m);
    }
    if (reach <= 0.0) {continue;}
    if (counter++ % stride != 0) {continue;}
    grid_.observeFree(origin, frame_.pose.apply(reach * frame_.direction[i]));
  }
}

void Filter::report()
{
  // If no pose was ever received the tracks are given in the sensor frame.
  result_.tracks_in_sensor_frame = !guard_.hasInput();
  const Pose2 to_output =
    guard_.hasInput() ? guard_.memoryToInput() : frame_.pose.inverse();
  result_.tracks.clear();
  int active = 0;
  for (const auto & t : tracker_.tracks()) {
    if (t.id == 0) {continue;}
    TrackReport r;
    r.id = t.id;
    r.state = t.state;
    r.occluded = !t.seen && t.state != TrackState::kSettled;
    r.position = to_output.apply(t.model.position());
    if (t.state != TrackState::kSettled) {
      r.velocity = to_output.rotate(t.model.velocity());
      r.velocity_variance = t.model.velocityVariance();
      ++active;
    }
    r.position_variance = t.model.positionVariance();
    r.size = t.length;
    r.age = frame_.now - t.born;
    r.time_in_state = frame_.now - t.state_since;
    r.proof_required = t.memory.proof();
    r.points = t.points;
    result_.tracks.push_back(r);
  }
  result_.stats.active_tracks = active;
}

}  // namespace trayecto
