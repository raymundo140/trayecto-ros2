// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// motion_model.hpp — Kalman filter of one object: position and velocity.
//
// Two motion hypotheses run side by side (interacting multiple models): the
// object keeps its velocity, or it stands still. People stop and start
// abruptly, which a single constant-velocity filter follows only with a delay;
// here the velocity estimate reaches zero soon after a stop, because the
// second hypothesis takes over.
#pragma once

#include <Eigen/Core>

#include <array>

#include "trayecto/types.hpp"

namespace trayecto
{

class MotionModel
{
public:
  MotionModel(Vec2 position, double measurement_noise, double acceleration);

  void predict(double dt);
  void correct(Vec2 measurement, double measurement_noise);

  /// Move the whole estimate (used when an object is found again elsewhere).
  void restart(Vec2 position);

  Vec2 position() const {return {x_(0), x_(1)};}
  Vec2 velocity() const {return {x_(2), x_(3)};}
  double speed() const {return std::hypot(x_(2), x_(3));}
  double positionVariance() const {return 0.5 * (p_(0, 0) + p_(1, 1));}
  double velocityVariance() const {return 0.5 * (p_(2, 2) + p_(3, 3));}
  /// Probability that the object is moving rather than standing.
  double movingProbability() const {return mode_[0];}

private:
  using Vector4 = Eigen::Matrix<double, 4, 1>;
  using Matrix4 = Eigen::Matrix<double, 4, 4>;

  struct Hypothesis
  {
    Vector4 x;
    Matrix4 p;
  };

  void combine();

  std::array<Hypothesis, 2> hypotheses_;  // 0: keeps its velocity, 1: stands still
  std::array<double, 2> mode_{{0.5, 0.5}};
  Vector4 x_;
  Matrix4 p_;
  double measurement_noise_;
  double acceleration_;
};

}  // namespace trayecto
