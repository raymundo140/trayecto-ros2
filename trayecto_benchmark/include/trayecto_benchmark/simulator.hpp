// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// simulator.hpp — a small 2D world with exact ground truth.
//
// Walls are line segments, furniture is made of circles and segments, and
// people walk, pause and turn along scripted paths. Every simulated return
// knows which object produced it.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "trayecto/types.hpp"

namespace trayecto_benchmark
{

using trayecto::Pose2;
using trayecto::Vec2;

struct Segment
{
  Vec2 a, b;
};

struct Circle
{
  Vec2 center;
  double radius;
};

struct World
{
  std::vector<Segment> walls;
  std::vector<Circle> posts;

  void addBox(Vec2 min, Vec2 max);
};

enum class Body
{
  kTorso,  ///< one ellipse-like round body
  kLegs,   ///< two legs that swing while walking
  kCart,   ///< a rigid box
};

/// One instruction of a path: walk to a point, or wait.
struct Command
{
  std::optional<Vec2> go_to;
  double speed{1.0};
  double wait_s{0.0};
};

inline Command go(double x, double y, double speed = 1.0) {return {Vec2{x, y}, speed, 0.0};}
inline Command pause(double seconds) {return {std::nullopt, 0.0, seconds};}

struct ActorState
{
  Vec2 position;
  Vec2 velocity;
  double heading{0.0};
  double phase{0.0};       ///< of the gait
  bool present{false};
  bool moving{false};
  bool has_moved{false};
};

/// Small movements of a person who stands: continuous sway, fidgets (a quick
/// displacement and back) and shifts (to a new position). See scenarios.cpp for
/// the values and where they come from.
struct Sway
{
  double sway_std_m{0.0};
  double fidget_every_s{0.0};  ///< mean time between fidgets; 0 = never
  double fidget_m{0.0};
  double shift_every_s{0.0};   ///< mean time between shifts; 0 = never
  double shift_m{0.0};
};

class Actor
{
public:
  Actor(
    int id, Body body, Vec2 start, double appears_s, std::vector<Command> path,
    Sway sway = {}, std::uint32_t seed = 1);

  /// Advance to time t (monotonic). A walking person steps aside instead of
  /// walking through the other positions.
  const ActorState & advance(double t, const std::vector<Vec2> & others = {});
  const ActorState & state() const {return state_;}
  int id() const {return id_;}
  Body body() const {return body_;}

  /// Shapes that reflect the laser at the current time.
  void shapes(std::vector<Circle> & circles, std::vector<Segment> & segments) const;

private:
  int id_;
  Body body_;
  double appears_s_;
  std::vector<Command> path_;
  Sway sway_;
  std::mt19937 rng_;
  ActorState state_;
  std::size_t command_{0};
  double time_{0.0};
  double waited_{0.0};
  double speed_{0.0};
  Vec2 base_;       // position without sway
  Vec2 sway_offset_;
  Vec2 shift_from_, shift_to_, shift_now_;
  double shift_progress_{1.0};
  double next_shift_{0.0};
  Vec2 fidget_;
  double fidget_progress_{1.0};
  double next_fidget_{0.0};
};

struct LidarModel
{
  int rays{1440};
  double range_min{0.10};
  double range_max{12.0};
  double noise_std_m{0.01};
  double dropout{0.005};
};

/// Errors added to the true pose before it is given to the filter.
struct PoseErrorModel
{
  double drift_mps{0.0};        ///< constant drift
  double drift_radps{0.0};
  double jitter_m{0.0};         ///< white noise
  double jitter_rad{0.0};
  double jump_m{0.0};           ///< sudden jump in a random direction
  double jump_rad{0.0};
  double jump_every_s{0.0};
  int delay_scans{0};           ///< the pose of an earlier scan is delivered
  double missing{0.0};          ///< probability that no pose is delivered
};

struct SimulatedScan
{
  double stamp{0.0};
  std::vector<float> ranges;
  std::vector<int> source;     ///< object that reflected each ray, 0 = structure, -1 = none
  Pose2 true_pose;
  std::optional<Pose2> pose;   ///< what the filter is told
};

class Simulator
{
public:
  Simulator(
    World world, std::vector<Actor> actors, std::vector<Command> robot_path,
    Pose2 robot_start, LidarModel lidar, PoseErrorModel errors, std::uint32_t seed,
    double period_s = 0.1);

  SimulatedScan next();
  const std::vector<Actor> & actors() const {return actors_;}
  const LidarModel & lidar() const {return lidar_;}
  double angleMin() const {return -3.14159265358979323846;}
  double angleIncrement() const {return 2.0 * 3.14159265358979323846 / lidar_.rays;}

private:
  World world_;
  std::vector<Actor> actors_;
  std::vector<Command> robot_path_;
  Pose2 robot_;
  std::size_t robot_command_{0};
  double robot_speed_{0.0};
  double robot_waited_{0.0};
  LidarModel lidar_;
  PoseErrorModel errors_;
  std::mt19937 rng_;
  double period_;
  double time_{0.0};
  double next_jump_{0.0};
  Pose2 error_;
  double drift_angle_{0.0};
  std::vector<Pose2> history_;
};

}  // namespace trayecto_benchmark
