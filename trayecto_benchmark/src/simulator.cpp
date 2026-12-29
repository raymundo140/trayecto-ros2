// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto_benchmark/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace trayecto_benchmark
{

namespace
{
constexpr double kStep = 0.01;            // integration step [s]
constexpr double kWalkAcceleration = 2.5;  // [m/s^2]
constexpr double kPersonalSpace = 0.48;    // [m]
constexpr double kPi = 3.14159265358979323846;

double hitCircle(Vec2 o, Vec2 d, const Circle & c)
{
  const Vec2 v = c.center - o;
  const double along = trayecto::dot(v, d);
  const double h = c.radius * c.radius - (trayecto::squaredNorm(v) - along * along);
  if (along <= 0.0 || h <= 0.0) {return std::numeric_limits<double>::infinity();}
  const double t = along - std::sqrt(h);
  return t > 0.0 ? t : std::numeric_limits<double>::infinity();
}

double hitSegment(Vec2 o, Vec2 d, const Segment & s)
{
  const Vec2 e = s.b - s.a, w = s.a - o;
  const double det = d.x * e.y - d.y * e.x;
  if (std::abs(det) < 1e-12) {return std::numeric_limits<double>::infinity();}
  const double t = (w.x * e.y - w.y * e.x) / det;
  const double u = (w.x * d.y - w.y * d.x) / det;
  return t > 0.0 && u >= 0.0 && u <= 1.0 ? t : std::numeric_limits<double>::infinity();
}
}  // namespace

void World::addBox(Vec2 min, Vec2 max)
{
  walls.push_back({{min.x, min.y}, {max.x, min.y}});
  walls.push_back({{max.x, min.y}, {max.x, max.y}});
  walls.push_back({{max.x, max.y}, {min.x, max.y}});
  walls.push_back({{min.x, max.y}, {min.x, min.y}});
}

Actor::Actor(
  int id, Body body, Vec2 start, double appears_s, std::vector<Command> path, Sway sway,
  std::uint32_t seed)
: id_(id), body_(body), appears_s_(appears_s), path_(std::move(path)), sway_(sway), rng_(seed),
  base_(start)
{
  state_.position = start;
  if (!path_.empty() && path_.front().go_to) {
    const Vec2 d = *path_.front().go_to - start;
    state_.heading = std::atan2(d.y, d.x);
  }
  if (sway_.shift_every_s > 0.0) {
    next_shift_ = std::exponential_distribution<double>(1.0 / sway_.shift_every_s)(rng_);
  }
  if (sway_.fidget_every_s > 0.0) {
    next_fidget_ = std::exponential_distribution<double>(1.0 / sway_.fidget_every_s)(rng_);
  }
}

const ActorState & Actor::advance(double t, const std::vector<Vec2> & others)
{
  std::normal_distribution<double> gauss(0.0, 1.0);
  while (time_ + 0.5 * kStep < t) {
    time_ += kStep;
    state_.present = time_ >= appears_s_;
    if (!state_.present) {continue;}

    Vec2 velocity{0.0, 0.0};
    if (command_ < path_.size()) {
      const Command & c = path_[command_];
      if (c.go_to) {
        const Vec2 d = *c.go_to - base_;
        const double left = trayecto::norm(d);
        const double brake = std::sqrt(2.0 * kWalkAcceleration * left);
        // Do not slow down at a corner; stop only before a wait or at the end.
        const bool stops = command_ + 1 >= path_.size() || !path_[command_ + 1].go_to;
        const double target = stops ? std::min(c.speed, brake) : c.speed;
        speed_ += std::clamp(
          target - speed_, -kWalkAcceleration * kStep,
          kWalkAcceleration * kStep);
        if (left < std::max(speed_ * kStep, 0.005)) {
          base_ = *c.go_to;
          ++command_;
          if (stops) {speed_ = 0.0;}
        } else {
          velocity = (speed_ / left) * d;
          base_ = base_ + kStep * velocity;
          const double heading = std::atan2(d.y, d.x);
          state_.heading += std::clamp(trayecto::wrapAngle(heading - state_.heading), -0.06, 0.06);
        }
      } else {
        speed_ = 0.0;
        waited_ += kStep;
        if (waited_ >= c.wait_s) {
          waited_ = 0.0;
          ++command_;
        }
      }
    }
    if (trayecto::squaredNorm(velocity) > 0.0 && body_ != Body::kCart) {
      Vec2 aside{0.0, 0.0};
      for (const Vec2 & other : others) {
        const Vec2 away = base_ - other;
        const double d = std::max(trayecto::norm(away), 1e-3);
        if (d < kPersonalSpace) {
          // Mostly sideways, so that two people who meet head-on get past.
          const Vec2 side{-away.y, away.x};
          aside = aside + ((kPersonalSpace - d) * 6.0 / d) * (away + 0.5 * side);
        }
      }
      const double push = trayecto::norm(aside);
      if (push > 1.0) {aside = (1.0 / push) * aside;}
      base_ = base_ + kStep * aside;
      velocity = velocity + aside;
    }
    state_.velocity = velocity;
    const double speed = trayecto::norm(velocity);
    state_.moving = speed > 0.1;
    state_.has_moved = state_.has_moved || state_.moving;
    state_.phase += 2.0 * kPi * kStep * (speed > 0.05 ? 0.45 + 0.45 * speed : 0.0);

    if (!state_.moving && sway_.sway_std_m > 0.0) {
      const double pull = kStep / 1.0;
      const double kick = sway_.sway_std_m * std::sqrt(2.0 * pull);
      sway_offset_ = (1.0 - pull) * sway_offset_ + kick * Vec2{gauss(rng_), gauss(rng_)};
    }
    if (!state_.moving && sway_.shift_every_s > 0.0) {
      next_shift_ -= kStep;
      if (next_shift_ <= 0.0) {
        next_shift_ = std::exponential_distribution<double>(1.0 / sway_.shift_every_s)(rng_);
        const double angle = std::uniform_real_distribution<double>(-kPi, kPi)(rng_);
        const double size = sway_.shift_m * std::uniform_real_distribution<double>(0.7, 1.3)(rng_);
        shift_from_ = shift_now_;
        shift_to_ = shift_now_ + Vec2{size * std::cos(angle), size * std::sin(angle)};
        shift_progress_ = 0.0;
      }
      shift_progress_ = std::min(1.0, shift_progress_ + kStep / 0.5);
      shift_now_ = (1.0 - shift_progress_) * shift_from_ + shift_progress_ * shift_to_;
    }
    Vec2 fidget{0.0, 0.0};
    if (!state_.moving && sway_.fidget_every_s > 0.0) {
      next_fidget_ -= kStep;
      if (next_fidget_ <= 0.0) {
        next_fidget_ = std::exponential_distribution<double>(1.0 / sway_.fidget_every_s)(rng_);
        const double angle = std::uniform_real_distribution<double>(-kPi, kPi)(rng_);
        const double size = sway_.fidget_m * std::uniform_real_distribution<double>(0.5, 1.5)(rng_);
        fidget_ = {size * std::cos(angle), size * std::sin(angle)};
        fidget_progress_ = 0.0;
      }
      fidget_progress_ = std::min(1.0, fidget_progress_ + kStep / 1.2);
      fidget = std::sin(kPi * fidget_progress_) * fidget_;
    }
    state_.position = base_ + sway_offset_ + shift_now_ + fidget;
  }
  return state_;
}

void Actor::shapes(std::vector<Circle> & circles, std::vector<Segment> & segments) const
{
  if (!state_.present) {return;}
  const Vec2 forward{std::cos(state_.heading), std::sin(state_.heading)};
  const Vec2 left{-forward.y, forward.x};
  const Vec2 p = state_.position;
  switch (body_) {
    case Body::kTorso:
      circles.push_back({p + 0.10 * left, 0.13});
      circles.push_back({p - 0.10 * left, 0.13});
      circles.push_back({p, 0.14});
      break;
    case Body::kLegs: {
        const double speed = trayecto::norm(state_.velocity);
        const double swing = std::min(0.25, 0.25 * speed) * std::sin(state_.phase);
        circles.push_back({p + 0.11 * left + swing * forward, 0.065});
        circles.push_back({p - 0.11 * left - swing * forward, 0.065});
        break;
      }
    case Body::kCart: {
        const Vec2 a = p + 0.40 * forward + 0.28 * left, b = p + 0.40 * forward - 0.28 * left;
        const Vec2 c = p - 0.40 * forward - 0.28 * left, d = p - 0.40 * forward + 0.28 * left;
        segments.push_back({a, b});
        segments.push_back({b, c});
        segments.push_back({c, d});
        segments.push_back({d, a});
        break;
      }
  }
}

Simulator::Simulator(
  World world, std::vector<Actor> actors, std::vector<Command> robot_path, Pose2 robot_start,
  LidarModel lidar, PoseErrorModel errors, std::uint32_t seed, double period_s)
: world_(std::move(world)), actors_(std::move(actors)), robot_path_(std::move(robot_path)),
  robot_(robot_start), lidar_(lidar), errors_(errors), rng_(seed), period_(period_s)
{
  next_jump_ = errors_.jump_every_s;
  drift_angle_ = std::uniform_real_distribution<double>(-kPi, kPi)(rng_);
}

SimulatedScan Simulator::next()
{
  std::normal_distribution<double> gauss(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);

  // Robot: turns towards its next waypoint while driving.
  for (double t = 0.0; t + 0.5 * kStep < period_; t += kStep) {
    if (robot_command_ >= robot_path_.size()) {break;}
    const Command & c = robot_path_[robot_command_];
    if (!c.go_to) {
      robot_speed_ = 0.0;
      robot_waited_ += kStep;
      if (robot_waited_ >= c.wait_s) {
        robot_waited_ = 0.0;
        ++robot_command_;
      }
      continue;
    }
    const Vec2 d = *c.go_to - robot_.translation();
    if (trayecto::norm(d) < 0.10) {
      ++robot_command_;
      continue;
    }
    const double turn = trayecto::wrapAngle(std::atan2(d.y, d.x) - robot_.yaw);
    robot_.yaw += std::clamp(turn, -0.8 * kStep, 0.8 * kStep);
    const double target = std::abs(turn) < 0.5 ? c.speed : 0.1 * c.speed;
    robot_speed_ += std::clamp(target - robot_speed_, -1.0 * kStep, 1.0 * kStep);
    robot_.x += robot_speed_ * kStep * std::cos(robot_.yaw);
    robot_.y += robot_speed_ * kStep * std::sin(robot_.yaw);
  }
  robot_.yaw = trayecto::wrapAngle(robot_.yaw);
  time_ += period_;

  std::vector<std::vector<Circle>> circles(actors_.size());
  std::vector<std::vector<Segment>> segments(actors_.size());
  for (std::size_t k = 0; k < actors_.size(); ++k) {
    std::vector<Vec2> others;
    for (const auto & a : actors_) {
      if (&a != &actors_[k] && a.state().present && a.body() != Body::kCart) {
        others.push_back(a.state().position);
      }
    }
    actors_[k].advance(time_, others);
    actors_[k].shapes(circles[k], segments[k]);
  }

  SimulatedScan scan;
  scan.stamp = time_;
  scan.true_pose = robot_;
  scan.ranges.assign(lidar_.rays, std::numeric_limits<float>::infinity());
  scan.source.assign(lidar_.rays, -1);
  for (int i = 0; i < lidar_.rays; ++i) {
    const double angle = robot_.yaw + angleMin() + i * angleIncrement();
    const Vec2 d{std::cos(angle), std::sin(angle)};
    const Vec2 o = robot_.translation();
    double best = std::numeric_limits<double>::infinity();
    int source = -1;
    auto offer = [&](double range, int who) {
      if (range < best) {
        best = range;
        source = who;
      }
    };
    for (const auto & s : world_.walls) {
      offer(hitSegment(o, d, s), 0);
    }
    for (const auto & c : world_.posts) {
      offer(hitCircle(o, d, c), 0);
    }
    for (std::size_t k = 0; k < actors_.size(); ++k) {
      for (const auto & c : circles[k]) {
        offer(hitCircle(o, d, c), actors_[k].id());
      }
      for (const auto & s : segments[k]) {
        offer(hitSegment(o, d, s), actors_[k].id());
      }
    }
    const double r = best + lidar_.noise_std_m * gauss(rng_);
    if (!std::isfinite(best) || r >= lidar_.range_max || r <= lidar_.range_min ||
      uniform(rng_) < lidar_.dropout)
    {
      continue;
    }
    scan.ranges[i] = static_cast<float>(r);
    scan.source[i] = source;
  }

  // Pose errors. The accumulated error is one rigid transform, as after a real
  // localization slip: what follows a jump stays consistent with it.
  history_.push_back(robot_);
  const std::size_t delay = std::min<std::size_t>(errors_.delay_scans, history_.size() - 1);
  const Pose2 truth = history_[history_.size() - 1 - delay];
  Pose2 told = trayecto::compose(error_, truth);
  told.x += errors_.drift_mps * period_ * std::cos(drift_angle_);
  told.y += errors_.drift_mps * period_ * std::sin(drift_angle_);
  told.yaw += errors_.drift_radps * period_;
  if (errors_.jump_every_s > 0.0 && time_ >= next_jump_) {
    next_jump_ += errors_.jump_every_s;
    const double a = 2.0 * kPi * uniform(rng_);
    told.x += errors_.jump_m * std::cos(a);
    told.y += errors_.jump_m * std::sin(a);
    told.yaw += uniform(rng_) < 0.5 ? errors_.jump_rad : -errors_.jump_rad;
  }
  error_ = trayecto::compose(told, truth.inverse());
  told.x += errors_.jitter_m * gauss(rng_);
  told.y += errors_.jitter_m * gauss(rng_);
  told.yaw = trayecto::wrapAngle(told.yaw + errors_.jitter_rad * gauss(rng_));
  if (uniform(rng_) >= errors_.missing) {scan.pose = told;}
  return scan;
}

}  // namespace trayecto_benchmark
