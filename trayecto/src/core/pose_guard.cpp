// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/pose_guard.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <algorithm>
#include <cmath>

namespace trayecto
{

namespace
{
constexpr int kMaxSamples = 240;
constexpr int kMinEvidence = 25;        // returns needed to judge a pose
constexpr int kIterations = 10;
constexpr double kResidualStd = 0.03;   // [m]
constexpr double kRobustScale = 0.08;   // [m]
constexpr double kPointWeight = 0.3;    // weight of returns without a normal
constexpr double kGoodConflict = 0.12;  // share of returns that land in free space
constexpr double kBadConflict = 0.35;
// A step that differs this much from the previous motion is a pose jump.
constexpr double kJumpDistance = 0.20;
constexpr double kJumpAngle = 0.15;
// Smallest shift reported as a correction.
constexpr double kReportDistance = 0.03;
constexpr double kReportAngle = 0.01;
}  // namespace

PoseGuard::PoseGuard(const Config & config)
: config_(config)
{
  samples_.reserve(kMaxSamples);
}

void PoseGuard::reset()
{
  initialized_ = false;
  has_input_ = false;
  pose_ = Pose2{};
  step_ = Pose2{};
  correction_ = Pose2{};
}

void PoseGuard::sample(const Frame & frame)
{
  samples_.clear();
  int valid = 0;
  for (int i = 0; i < frame.size; ++i) {
    valid += frame.valid[i] ? 1 : 0;
  }
  if (valid == 0) {return;}
  const double keep_every = std::max(1.0, static_cast<double>(valid) / kMaxSamples);
  double counter = 0.0;
  for (int i = 0; i < frame.size; ++i) {
    if (!frame.valid[i]) {continue;}
    counter += 1.0;
    if (counter < keep_every) {continue;}
    counter -= keep_every;

    Sample s{frame.local[i], {0.0, 0.0}, false};
    const double lateral = std::max(frame.range[i] * frame.spacing, 1e-6);
    const int k = std::clamp(static_cast<int>(std::ceil(0.10 / lateral)), 2, 10);
    const int a = i - k, b = i + k, a2 = i - k / 2, b2 = i + k / 2;
    if (a >= 0 && b < frame.size && frame.valid[a] && frame.valid[b] &&
      frame.valid[a2] && frame.valid[b2])
    {
      const Vec2 chord = frame.local[b] - frame.local[a];
      const double length = norm(chord);
      if (length > 0.05 && length < 1.2) {
        const Vec2 n{-chord.y / length, chord.x / length};
        auto offset = [&](int j) {return std::abs(dot(n, frame.local[j] - frame.local[a]));};
        if (offset(i) < 0.05 && offset(a2) < 0.05 && offset(b2) < 0.05) {
          s.normal = n;
          s.linear = true;
        }
      }
    }
    samples_.push_back(s);
  }
}

PoseGuard::Fit PoseGuard::align(
  const Pose2 & start, double sigma_xy, double sigma_yaw,
  const std::vector<Disc> & objects, const EvidenceGrid & grid) const
{
  auto on_object = [&](Vec2 p) {
    return std::any_of(
      objects.begin(), objects.end(), [&](const Disc & d) {
        return squaredNorm(p - d.center) < d.radius * d.radius;
      });
  };

  Pose2 pose = start;
  const double info_xy = 1.0 / (sigma_xy * sigma_xy);
  const double info_yaw = 1.0 / (sigma_yaw * sigma_yaw);
  constexpr double kInfo = 1.0 / (kResidualStd * kResidualStd);

  for (int iteration = 0; iteration < kIterations; ++iteration) {
    Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    h(0, 0) = h(1, 1) = info_xy;
    h(2, 2) = info_yaw;
    g << info_xy * (pose.x - start.x), info_xy * (pose.y - start.y),
      info_yaw * wrapAngle(pose.yaw - start.yaw);

    const int radius = iteration < 3 ? 2 : 1;
    auto add = [&](Vec2 n, Vec2 arm, double residual, double weight) {
      const double scaled = residual / kRobustScale;
      const double robust = 1.0 / ((1.0 + scaled * scaled) * (1.0 + scaled * scaled));
      const Eigen::Vector3d j(n.x, n.y, -n.x * arm.y + n.y * arm.x);
      const double w = weight * robust * kInfo;
      h.noalias() += w * j * j.transpose();
      g.noalias() += w * residual * j;
    };
    for (const auto & s : samples_) {
      const Vec2 p = pose.apply(s.local);
      if (on_object(p)) {continue;}
      Vec2 m;
      if (!grid.nearestStructure(p, radius, m)) {continue;}
      const Vec2 arm = p - pose.translation();
      const Vec2 e = p - m;
      if (s.linear) {
        const Vec2 n = pose.rotate(s.normal);
        add(n, arm, dot(n, e), 1.0);
      } else {
        add({1.0, 0.0}, arm, e.x, kPointWeight);
        add({0.0, 1.0}, arm, e.y, kPointWeight);
      }
    }
    const Eigen::Vector3d delta = -h.ldlt().solve(g);
    pose.x += delta(0);
    pose.y += delta(1);
    pose.yaw = wrapAngle(pose.yaw + delta(2));
    if (std::abs(delta(0)) + std::abs(delta(1)) < 5e-4 && std::abs(delta(2)) < 1e-4) {break;}
  }

  Fit fit;
  fit.pose = pose;
  for (const auto & s : samples_) {
    const Vec2 p = pose.apply(s.local);
    if (on_object(p)) {continue;}
    switch (grid.classify(p)) {
      case Place::kStructure:
      case Place::kNearStructure:
        ++fit.agreeing;
        break;
      case Place::kFree:
        ++fit.conflicting;
        break;
      case Place::kUnknown:
        break;
    }
  }
  return fit;
}

PoseGuard::Estimate PoseGuard::update(
  const Frame & frame, const std::optional<Pose2> & input,
  const std::vector<Disc> & objects, const EvidenceGrid & grid)
{
  Estimate out;
  if (input && initialized_ && !has_input_) {
    // The first input pose after a start without one defines the output frame.
    correction_ = compose(pose_, input->inverse());
  }
  has_input_ = has_input_ || input.has_value();
  if (!initialized_) {
    initialized_ = true;
    pose_ = input.value_or(Pose2{});
    correction_ = Pose2{};
    out.pose = pose_;
    return out;
  }

  // Two explanations of where the robot is now: the input pose, carried over by
  // the correction found so far, and a continuation of the previous motion.
  const double scale = std::clamp(frame.dt / step_dt_, 0.0, 3.0);
  const Pose2 coasted_step{scale * step_.x, scale * step_.y, scale * step_.yaw};
  const Pose2 coasted = compose(pose_, coasted_step);
  const Pose2 carried = input ? compose(correction_, *input) : coasted;
  const Pose2 step = compose(pose_.inverse(), carried);

  if (!config_.pose_guard_enabled) {
    out.pose = carried;
  } else {
    const double limit_xy = config_.max_robot_speed_mps * frame.dt + 0.10;
    const double limit_yaw = config_.max_robot_turn_radps * frame.dt + 0.05;
    const bool jump = !input || norm(step.translation()) > limit_xy ||
      std::abs(step.yaw) > limit_yaw ||
      distance(step.translation(), coasted_step.translation()) > kJumpDistance ||
      std::abs(wrapAngle(step.yaw - coasted_step.yaw)) > kJumpAngle;

    sample(frame);
    const double moved = norm(step.translation());
    Fit fit = align(
      carried, 0.02 + 0.10 * moved, 0.01 + 0.10 * std::abs(step.yaw), objects, grid);
    if (jump || fit.conflict() > kGoodConflict) {
      const Fit other = align(coasted, 0.10, 0.10, objects, grid);
      const double preference = jump ? 0.10 : -0.03;
      const bool judged = other.agreeing + other.conflicting >= kMinEvidence;
      if ((judged && other.conflict() < fit.conflict() + preference) || (jump && !judged)) {
        fit = other;
      }
    }

    out.pose = fit.pose;
    const Pose2 shift = compose(carried.inverse(), fit.pose);
    out.shift_m = norm(shift.translation());
    out.shift_rad = std::abs(shift.yaw);
    if (fit.agreeing + fit.conflicting < kMinEvidence) {
      out.state = GuardState::kIdle;
    } else if (fit.conflict() > kBadConflict) {
      out.state = GuardState::kDistrusted;
    } else if (input && (out.shift_m > kReportDistance || out.shift_rad > kReportAngle)) {
      out.state = GuardState::kCorrected;
    } else {
      out.state = GuardState::kConsistent;
    }
  }

  step_ = compose(pose_.inverse(), out.pose);
  step_dt_ = std::max(frame.dt, 1e-3);
  pose_ = out.pose;
  if (input) {correction_ = compose(out.pose, input->inverse());}
  return out;
}

}  // namespace trayecto
