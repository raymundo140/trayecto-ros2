// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// The claims of the framework on complete simulated runs. The limits leave some
// room below the values reported in the README, so that a change that makes the
// framework worse is noticed.
#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <string>

#include "trayecto/filter.hpp"
#include "trayecto_benchmark/evaluator.hpp"
#include "trayecto_benchmark/scenarios.hpp"

using trayecto::Config;
using trayecto_benchmark::LidarModel;

namespace
{
std::map<std::string, double> run(
  const std::string & name, const Config & config = {}, int seeds = 3,
  const LidarModel & lidar = {})
{
  std::map<std::string, double> mean;
  for (int seed = 1; seed <= seeds; ++seed) {
    auto scenario =
      trayecto_benchmark::makeScenario(name, static_cast<std::uint32_t>(seed), lidar);
    auto & sim = scenario.simulator;
    trayecto::Filter filter(config);
    trayecto_benchmark::Evaluator evaluator(scenario.warmup_s);
    double time = 0.0;
    while (time < scenario.duration_s) {
      const auto scan = sim.next();
      time = scan.stamp;
      trayecto::ScanView view;
      view.stamp = scan.stamp;
      view.angle_min = sim.angleMin();
      view.angle_increment = sim.angleIncrement();
      view.range_min = lidar.range_min;
      view.range_max = lidar.range_max;
      view.ranges = scan.ranges.data();
      view.size = scan.ranges.size();
      const auto & r = filter.process(view, scan.pose);
      trayecto_benchmark::MethodOutput out;
      out.labels = r.labels;
      out.tracks = r.tracks;
      if (scan.pose) {
        const auto fix = compose(scan.true_pose, scan.pose->inverse());
        for (auto & t : out.tracks) {
          t.position = fix.apply(t.position);
          t.velocity = fix.rotate(t.velocity);
        }
      }
      evaluator.add(scan, sim.actors(), out);
    }
    for (const auto & [metric, value] : evaluator.results()) {
      mean[metric] += value / seeds;
    }
  }
  return mean;
}
}  // namespace

TEST(Scenarios, SomebodyWhoStopsNeverLeaks)
{
  for (const char * name : {"stop:10", "stop:30", "stop_moving_robot:20"}) {
    const auto r = run(name);
    EXPECT_LT(r.at("leak_pct"), 0.5) << name;
    EXPECT_GT(r.at("idf1_pct"), 98.0) << name;
  }
}

TEST(Scenarios, WithoutMemoryTheyDo)
{
  Config config;
  config.motion_memory_enabled = false;
  EXPECT_GT(run("stop:10", config).at("leak_paused_pct"), 50.0);
}

TEST(Scenarios, ACartLeftBehindBecomesStatic)
{
  Config config;
  config.full_proof_s = 20.0;
  const auto r = run("cart", config, 2);
  EXPECT_GT(r.at("release_s:1"), 15.0);
  EXPECT_LT(r.at("release_s:1"), 30.0);
}

TEST(Scenarios, IdentitiesSurviveMeetings)
{
  for (const char * name : {"crossing:0.5", "together:0.8", "side_by_side:0.8", "occlusion"}) {
    const auto r = run(name);
    EXPECT_LT(r.at("id_switches"), 0.5) << name;
    EXPECT_GT(r.at("idf1_pct"), 95.0) << name;
  }
}

TEST(Scenarios, ExploringNewRoomsCreatesNoObjects)
{
  const auto r = run("tour_empty", {}, 2);
  EXPECT_LT(r.at("structure_as_dynamic_pct"), 0.01);
  EXPECT_LT(r.at("wall_delay_mean_s"), 1.5);
}

TEST(Scenarios, PoseErrorsAreCompensated)
{
  for (const char * name : {"drift:0.05", "jump:0.5", "delay:3", "missing:0.3", "corridor:0.3"}) {
    const auto r = run(name, {}, 2);
    EXPECT_LT(r.at("structure_as_dynamic_pct"), 0.1) << name;
    EXPECT_LT(r.at("leak_pct"), 1.0) << name;
  }
}

TEST(Scenarios, WorksWithACoarseAndNoisyLidar)
{
  LidarModel lidar;
  lidar.rays = 360;
  lidar.noise_std_m = 0.03;
  const auto r = run("stop:10", {}, 3, lidar);
  EXPECT_LT(r.at("leak_pct"), 1.0);
  EXPECT_LT(r.at("structure_as_dynamic_pct"), 0.1);
}

TEST(Scenarios, UnknownNamesAreRejected)
{
  EXPECT_THROW(trayecto_benchmark::makeScenario("party", 1), std::invalid_argument);
}
