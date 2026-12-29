// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto_benchmark/scenarios.hpp"

#include <cmath>
#include <random>
#include <stdexcept>
#include <utility>

namespace trayecto_benchmark
{

namespace
{
// A furnished room of 12 m x 10 m with a partition and a doorway.
World room()
{
  World w;
  w.addBox({-6.0, -5.0}, {6.0, 5.0});
  w.walls.push_back({{-6.0, 2.0}, {-3.5, 2.0}});
  w.walls.push_back({{-2.4, 2.0}, {-1.0, 2.0}});
  w.walls.push_back({{-1.0, 2.0}, {-1.0, 5.0}});
  w.addBox({4.6, 3.4}, {6.0, 5.0});
  w.addBox({-5.9, -4.9}, {-5.0, -3.4});
  w.posts.push_back({{1.0, 3.6}, 0.15});
  w.posts.push_back({{4.8, -3.6}, 0.15});
  for (const Vec2 leg : {Vec2{-4.2, -0.6}, Vec2{-3.8, -0.6}, Vec2{-4.2, -1.0}, Vec2{-3.8, -1.0}}) {
    w.posts.push_back({leg, 0.03});
  }
  return w;
}

// Two rooms joined by a corridor, so that a moving robot keeps finding walls.
World building()
{
  World w = room();
  w.walls.erase(w.walls.begin() + 1);  // open the east side of the room
  w.walls.push_back({{6.0, -5.0}, {6.0, -1.0}});
  w.walls.push_back({{6.0, 1.0}, {6.0, 5.0}});
  w.walls.push_back({{6.0, -1.0}, {12.0, -1.0}});
  w.walls.push_back({{6.0, 1.0}, {12.0, 1.0}});
  w.walls.push_back({{12.0, -1.0}, {12.0, -5.0}});
  w.walls.push_back({{12.0, 1.0}, {12.0, 5.0}});
  w.walls.push_back({{12.0, -5.0}, {20.0, -5.0}});
  w.walls.push_back({{12.0, 5.0}, {20.0, 5.0}});
  w.walls.push_back({{20.0, -5.0}, {20.0, 5.0}});
  w.addBox({15.0, 2.0}, {16.2, 3.0});
  w.posts.push_back({{14.0, -2.5}, 0.15});
  w.posts.push_back({{17.5, -1.0}, 0.15});
  return w;
}

struct Request
{
  std::string base;
  double value{0.0};
  bool has_value{false};
};

Request parse(const std::string & name)
{
  Request r;
  const auto colon = name.find(':');
  r.base = name.substr(0, colon);
  if (colon != std::string::npos) {
    r.value = std::stod(name.substr(colon + 1));
    r.has_value = true;
  }
  return r;
}
}  // namespace

std::vector<std::string> scenarioNames()
{
  return {"stop:SECONDS", "stop_rigid:SECONDS", "stop_moving_robot:SECONDS", "cart",
    "cart_moving_robot", "corridor:METERS",
    "crossing:METERS", "together:METERS", "side_by_side:METERS", "occlusion", "groups",
    "tour", "tour_empty", "drift:METERS_PER_S", "jump:METERS", "delay:SCANS", "missing:SHARE",
    "crowd:PEOPLE", "standing_start"};
}

Scenario makeScenario(const std::string & name, std::uint32_t seed, const LidarModel & lidar)
{
  const Request request = parse(name);
  std::mt19937 rng(seed * 7919U + 17U);
  auto uniform = [&](double lo, double hi) {
    return std::uniform_real_distribution<double>(lo, hi)(rng);
  };
  const Body body = seed % 2 == 0 ? Body::kLegs : Body::kTorso;
  // People who stand for long fidget about once a minute along each axis and
  // shift their weight to a new position every few minutes: every 59 s and 49 s,
  // and every 316 s and 199 s by about 20 mm (Duarte and Zatsiorsky, Motor
  // Control 3(1), 1999, center of pressure). The size of a fidget and of the
  // sway at the height of the LiDAR are assumptions.
  const Sway natural{0.003, 27.0, 0.03, 122.0, 0.02};
  const Pose2 home{uniform(-0.3, 0.3), uniform(-0.3, 0.3), uniform(-3.0, 3.0)};
  const std::string & kind = request.base;
  auto value = [&](double fallback) {return request.has_value ? request.value : fallback;};

  PoseErrorModel errors;
  errors.jitter_m = 0.003;
  errors.jitter_rad = 0.001;
  std::vector<Actor> actors;
  std::vector<Command> robot;
  Pose2 start = home;
  World world = room();
  double duration = 30.0;

  // The loop driven by the robot when it has to move.
  const std::vector<Command> loop{go(1.5, -2.5, 0.4), go(-1.5, -2.5, 0.4), go(-2.0, 0.5, 0.4),
    go(2.0, 1.0, 0.4)};
  auto driving = [&](int laps) {
    robot.clear();
    for (int i = 0; i < laps; ++i) {
      robot.insert(robot.end(), loop.begin(), loop.end());
    }
    start = {0.0, 0.0, -1.0};
  };

  if (kind == "stop" || kind == "stop_rigid" || kind == "stop_moving_robot") {
    // One person walks in, stops, and leaves in another direction.
    const double wait = value(10.0);
    const double v = uniform(0.8, 1.3);
    const double x = uniform(2.0, 3.2), y = uniform(-0.8, 1.2);
    const Sway sway = kind == "stop_rigid" ? Sway{} : natural;
    actors.emplace_back(
      1, body, Vec2{x + uniform(-0.6, 0.6), -4.2}, 4.0,
      std::vector<Command>{go(x, y, v), pause(wait), go(uniform(-2.5, -1.0), 1.2, v),
        go(-2.5, -3.5, v)}, sway, seed + 100);
    duration = 4.0 + 5.5 / v + wait + 9.0 / v;
    if (kind == "stop_moving_robot") {driving(1 + static_cast<int>(duration / 35.0));}
  } else if (kind == "standing_start") {
    // Someone already stands there when the filter starts.
    const double v = uniform(0.8, 1.3);
    actors.emplace_back(
      1, body, Vec2{uniform(2.0, 3.0), uniform(-1.0, 1.0)}, 0.0,
      std::vector<Command>{pause(12.0), go(2.0, -3.5, v), pause(6.0), go(-2.0, -3.5, v)}, natural,
      seed + 100);
    duration = 30.0;
  } else if (kind == "cart" || kind == "cart_moving_robot") {
    // A person pushes a cart in, leaves it for good and walks away.
    const double v = uniform(0.6, 0.9);
    const double x = uniform(2.2, 3.2), y = uniform(-0.5, 1.0);
    actors.emplace_back(
      1, Body::kCart, Vec2{x, -3.6}, 4.0, std::vector<Command>{go(x, y, v)}, Sway{}, seed);
    actors.emplace_back(
      2, body, Vec2{x, -4.35}, 4.0,
      std::vector<Command>{go(x, y - 0.75, v), pause(1.5), go(0.0, -3.0, 1.0),
        go(-3.0, -3.0, 1.0)}, natural, seed + 100);
    duration = 100.0;
    if (kind == "cart_moving_robot") {
      driving(4);
      duration = 150.0;
    }
  } else if (kind == "crossing") {
    const double gap = value(0.5);
    const double v1 = uniform(0.8, 1.2), v2 = uniform(0.8, 1.2), x = uniform(2.0, 2.8);
    actors.emplace_back(
      1, body, Vec2{x, -3.5}, 4.0, std::vector<Command>{go(x, 2.8, v1)}, natural, seed + 100);
    actors.emplace_back(
      2, body, Vec2{x + gap, 2.8}, 4.0, std::vector<Command>{go(x + gap, -3.5, v2)}, natural,
      seed + 200);
    duration = 12.5;
  } else if (kind == "together") {
    // Two people meet, stand next to each other, and part again.
    const double gap = value(0.5);
    const double v = uniform(0.8, 1.2), x = uniform(2.2, 3.0), wait = 8.0;
    actors.emplace_back(
      1, body, Vec2{x, -3.0}, 4.0,
      std::vector<Command>{go(x, -0.5 * gap, v), pause(wait), go(x, -3.0, v)}, natural, seed + 100);
    actors.emplace_back(
      2, body, Vec2{x, 3.0}, 4.0,
      std::vector<Command>{go(x, 0.5 * gap, v), pause(wait), go(x, 3.0, v)}, natural, seed + 200);
    duration = 4.0 + 6.5 / v + wait + 1.0;
  } else if (kind == "side_by_side") {
    // Two people converge, walk next to each other, and part again.
    const double gap = value(0.5);
    const double v = uniform(0.8, 1.2), x = uniform(2.2, 2.8);
    auto path = [&](double side) {
      return std::vector<Command>{go(x + side, -1.8, v), go(x + side, 1.0, v),
      go(x + side * (2.2 / gap), 2.8, v)};
    };
    actors.emplace_back(
      1, body, Vec2{x - 1.1, -3.6}, 4.0, path(-0.5 * gap), natural, seed + 100);
    actors.emplace_back(
      2, body, Vec2{x + 1.1, -3.6}, 4.0, path(0.5 * gap), natural, seed + 200);
    duration = 4.0 + 7.5 / v;
  } else if (kind == "occlusion") {
    // Someone pauses, a second person passes in front, then the first leaves.
    const double v = uniform(0.8, 1.2);
    const double x = uniform(3.2, 3.8), y = uniform(-0.3, 0.3);
    actors.emplace_back(
      1, body, Vec2{x, -3.5}, 4.0,
      std::vector<Command>{go(x, y, v), pause(9.0), go(x, 2.8, v)}, natural, seed + 100);
    actors.emplace_back(
      2, body, Vec2{1.8, 2.8}, 9.0,
      std::vector<Command>{go(1.8, 0.2, v), pause(2.0), go(1.8, -3.5, v)}, natural, seed + 200);
    duration = 22.0;
  } else if (kind == "groups") {
    // Four people who walk, meet in pairs and stop at different times.
    for (int k = 0; k < 4; ++k) {
      const double side = k % 2 == 0 ? 1.0 : -1.0;
      const Vec2 meet{k < 2 ? 2.6 : -2.2, k < 2 ? 0.4 : -2.6};
      actors.emplace_back(
        k + 1, (seed + k) % 2 == 0 ? Body::kLegs : Body::kTorso,
        Vec2{meet.x + uniform(-0.5, 0.5), side > 0 ? 1.7 : -4.3}, 3.0 + 1.5 * k,
        std::vector<Command>{go(meet.x, meet.y + 0.35 * side, uniform(0.8, 1.2)),
          pause(uniform(4.0, 9.0)), go(-3.5 + 2.0 * k + uniform(-0.3, 0.3), -3.8, 1.0),
          pause(uniform(2.0, 5.0)), go(3.8, -3.0 + 1.0 * k, 1.1)},
        natural, seed * 10 + k);
    }
    duration = 34.0;
  } else if (kind == "tour" || kind == "tour_empty") {
    // The robot explores a building; walls keep coming into view.
    world = building();
    start = {-1.0, 0.0, 0.0};
    robot = {go(3.0, 0.0, 0.5), go(9.0, 0.0, 0.5), go(13.5, 0.0, 0.5), go(16.5, -3.0, 0.5),
      go(18.5, 0.5, 0.5), go(13.5, 0.0, 0.5), go(6.0, 0.0, 0.5), go(0.0, -2.0, 0.5)};
    if (kind == "tour") {
      for (int k = 0; k < 5; ++k) {
        const double x = k < 3 ? uniform(-2.0, 4.0) : uniform(13.0, 19.0);
        actors.emplace_back(
          k + 1, (seed + k) % 2 == 0 ? Body::kLegs : Body::kTorso, Vec2{x, -4.0}, 0.5,
          std::vector<Command>{go(x, 1.2, 0.9), pause(uniform(5.0, 20.0)), go(x, -3.8, 1.1),
            pause(uniform(3.0, 10.0)), go(x + 0.8, 1.2, 1.0), pause(uniform(10.0, 30.0)),
            go(x, -4.0, 1.0)}, natural, seed * 10 + k);
      }
    }
    duration = 80.0;
  } else if (kind == "drift" || kind == "jump" || kind == "delay" || kind == "missing") {
    // Pose errors while the robot drives and two people walk and pause.
    if (kind == "drift") {
      errors.drift_mps = value(0.05);
      errors.drift_radps = 0.2 * value(0.05);
    } else if (kind == "jump") {
      errors.jump_m = value(0.5);
      errors.jump_rad = 0.2 * value(0.5);
      errors.jump_every_s = 7.0;
    } else if (kind == "delay") {
      errors.delay_scans = static_cast<int>(value(3.0));
    } else {
      errors.missing = value(0.3);
    }
    driving(2);
    actors.emplace_back(
      1, body, Vec2{3.2, -4.0}, 4.0,
      std::vector<Command>{go(3.4, 1.0, 1.0), pause(12.0), go(3.4, -4.0, 1.0), pause(5.0),
        go(3.0, 2.5, 1.0)}, natural, seed + 100);
    actors.emplace_back(
      2, body, Vec2{-3.0, -4.2}, 8.0,
      std::vector<Command>{go(3.0, -4.2, 1.1), pause(8.0), go(-3.0, -4.2, 1.1)}, natural,
      seed + 200);
    duration = 40.0;
  } else if (kind == "corridor") {
    // Two smooth parallel walls say nothing about the position along them.
    // The pose jumps in all directions while somebody walks and stops.
    world = World{};
    world.walls.push_back({{-20.0, -1.2}, {40.0, -1.2}});
    world.walls.push_back({{-20.0, 1.2}, {40.0, 1.2}});
    start = {0.0, 0.0, 0.0};
    robot = {go(12.0, 0.0, 0.5)};
    errors.jump_m = value(0.3);
    errors.jump_every_s = 7.0;
    actors.emplace_back(
      1, body, Vec2{11.0, 0.4}, 3.0,
      std::vector<Command>{go(6.0, 0.5, 1.0), pause(10.0), go(12.0, 0.4, 1.0)}, natural,
      seed + 100);
  } else if (kind == "crowd") {
    const int people = static_cast<int>(value(20.0));
    for (int k = 0; k < people; ++k) {
      std::vector<Command> path;
      for (int leg = 0; leg < 12; ++leg) {
        path.push_back(go(uniform(-4.5, 5.0), uniform(-4.3, 1.5), uniform(0.6, 1.4)));
        if (uniform(0.0, 1.0) < 0.4) {path.push_back(pause(uniform(1.0, 8.0)));}
      }
      actors.emplace_back(
        k + 1, k % 2 == 0 ? Body::kLegs : Body::kTorso,
        Vec2{uniform(-4.5, 5.0), uniform(-4.3, 1.5)}, uniform(2.0, 6.0), std::move(path), natural,
        seed * 100 + k);
    }
    duration = 40.0;
  } else {
    throw std::invalid_argument("unknown scenario: " + name);
  }

  return Scenario{name, duration, 2.0,
    Simulator(
      std::move(world), std::move(actors), std::move(robot), start, lidar, errors,
      seed + 1000)};
}

}  // namespace trayecto_benchmark
