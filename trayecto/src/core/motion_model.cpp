// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/motion_model.hpp"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>

namespace trayecto
{

namespace
{
constexpr double kInitialSpeedStd = 1.0;   // [m/s]
constexpr double kSwitchRate = 0.4;        // hypothesis changes per second
constexpr double kStandingDriftStd = 0.05;  // position drift while standing [m/sqrt(s)]
constexpr double kStandingSpeedStd = 0.03;  // [m/s]
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MotionModel::MotionModel(Vec2 position, double measurement_noise, double acceleration)
: measurement_noise_(measurement_noise), acceleration_(acceleration)
{
  restart(position);
}

void MotionModel::restart(Vec2 position)
{
  const double r = measurement_noise_ * measurement_noise_;
  for (auto & h : hypotheses_) {
    h.x << position.x, position.y, 0.0, 0.0;
    h.p.setZero();
    h.p.diagonal() << r, r, kInitialSpeedStd * kInitialSpeedStd,
      kInitialSpeedStd * kInitialSpeedStd;
  }
  hypotheses_[1].p(2, 2) = hypotheses_[1].p(3, 3) = kStandingSpeedStd * kStandingSpeedStd;
  mode_ = {{0.5, 0.5}};
  combine();
}

void MotionModel::predict(double dt)
{
  // Mixing.
  const double change = 1.0 - std::exp(-kSwitchRate * dt);
  const double keep = 1.0 - change;
  const std::array<double, 2> predicted{{
    keep * mode_[0] + change * mode_[1], change * mode_[0] + keep * mode_[1]}};
  std::array<Hypothesis, 2> mixed;
  for (int j = 0; j < 2; ++j) {
    const double w0 = (j == 0 ? keep : change) * mode_[0] / predicted[j];
    const double w1 = 1.0 - w0;
    mixed[j].x = w0 * hypotheses_[0].x + w1 * hypotheses_[1].x;
    const Vector4 d0 = hypotheses_[0].x - mixed[j].x, d1 = hypotheses_[1].x - mixed[j].x;
    mixed[j].p = w0 * (hypotheses_[0].p + d0 * d0.transpose()) +
      w1 * (hypotheses_[1].p + d1 * d1.transpose());
  }
  mode_ = predicted;

  // Hypothesis 0: constant velocity, random acceleration.
  Matrix4 f = Matrix4::Identity();
  f(0, 2) = f(1, 3) = dt;
  const double q = acceleration_ * acceleration_;
  const double dt2 = dt * dt;
  Matrix4 noise = Matrix4::Zero();
  noise(0, 0) = noise(1, 1) = 0.25 * dt2 * dt2 * q;
  noise(0, 2) = noise(2, 0) = noise(1, 3) = noise(3, 1) = 0.5 * dt2 * dt * q;
  noise(2, 2) = noise(3, 3) = dt2 * q;
  hypotheses_[0].x = f * mixed[0].x;
  hypotheses_[0].p = f * mixed[0].p * f.transpose() + noise;

  // Hypothesis 1: standing still.
  hypotheses_[1].x << mixed[1].x(0), mixed[1].x(1), 0.0, 0.0;
  hypotheses_[1].p.setZero();
  hypotheses_[1].p.topLeftCorner<2, 2>() = mixed[1].p.topLeftCorner<2, 2>();
  const double drift = kStandingDriftStd * kStandingDriftStd * dt;
  hypotheses_[1].p(0, 0) += drift;
  hypotheses_[1].p(1, 1) += drift;
  hypotheses_[1].p(2, 2) = hypotheses_[1].p(3, 3) = kStandingSpeedStd * kStandingSpeedStd;
  combine();
}

void MotionModel::correct(Vec2 measurement, double measurement_noise)
{
  const Eigen::Vector2d z(measurement.x, measurement.y);
  const Eigen::Matrix2d r =
    Eigen::Matrix2d::Identity() * measurement_noise * measurement_noise;
  std::array<double, 2> likelihood{};
  for (int j = 0; j < 2; ++j) {
    auto & h = hypotheses_[j];
    const Eigen::Vector2d innovation = z - h.x.head<2>();
    const Eigen::Matrix2d s = h.p.topLeftCorner<2, 2>() + r;
    const Eigen::Matrix2d s_inv = s.inverse();
    const Eigen::Matrix<double, 4, 2> k = h.p.leftCols<2>() * s_inv;
    h.x += k * innovation;
    const Matrix4 updated = h.p - k * h.p.topRows<2>();
    h.p = 0.5 * (updated + updated.transpose());
    const double d2 = innovation.dot(s_inv * innovation);
    likelihood[j] = std::exp(-0.5 * std::min(d2, 60.0)) /
      (2.0 * kPi * std::sqrt(std::max(s.determinant(), 1e-12)));
  }
  double total = mode_[0] * likelihood[0] + mode_[1] * likelihood[1];
  if (total > 1e-300) {
    for (int j = 0; j < 2; ++j) {
      mode_[j] = std::clamp(mode_[j] * likelihood[j] / total, 0.01, 0.99);
    }
    total = mode_[0] + mode_[1];
    mode_[0] /= total;
    mode_[1] /= total;
  }
  combine();
}

void MotionModel::combine()
{
  x_ = mode_[0] * hypotheses_[0].x + mode_[1] * hypotheses_[1].x;
  p_.setZero();
  for (int j = 0; j < 2; ++j) {
    const Vector4 d = hypotheses_[j].x - x_;
    p_ += mode_[j] * (hypotheses_[j].p + d * d.transpose());
  }
}

}  // namespace trayecto
