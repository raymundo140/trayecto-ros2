// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// The guard is tested through the complete filter, with walls and one person.
#include <gtest/gtest.h>

#include <optional>

#include "scene.hpp"
#include "trayecto/filter.hpp"

using trayecto::Config;
using trayecto::Filter;
using trayecto::GuardState;
using trayecto::Label;
using trayecto::Pose2;

namespace
{
// Drives a straight line for the given number of scans; error() distorts the
// pose. Returns the number of wall returns that were ever called dynamic.
template<typename Error>
int drive(Filter & filter, scene::Scene & room, int scans, Error error)
{
  int wrong = 0;
  for (int i = 0; i < scans; ++i) {
    const Pose2 truth{-1.5 + 0.03 * i, 0.4, 0.004 * i};
    const auto ranges = room.scan(truth);
    const std::optional<Pose2> pose = error(truth, i);
    const auto & r = filter.process(scene::view(ranges, 0.1 * i), pose);
    if (i < 10) {continue;}
    for (const Label l : r.labels) {
      wrong += l == Label::kMoving || l == Label::kPaused ? 1 : 0;
    }
  }
  return wrong;
}
}  // namespace

TEST(PoseGuard, AcceptsAnAccuratePose)
{
  Filter filter{Config{}};
  scene::Scene room;
  EXPECT_EQ(drive(filter, room, 60, [](Pose2 p, int) {return std::optional<Pose2>(p);}), 0);
  EXPECT_EQ(
    filter.process(scene::view(room.scan({0.3, 0.4, 0.24}), 6.0), Pose2{0.3, 0.4, 0.24})
    .stats.memory_resets, 0U);
}

TEST(PoseGuard, CompensatesJumpsAndReportsThem)
{
  Filter filter{Config{}};
  scene::Scene room;
  const Pose2 jump{0.4, -0.3, 0.1};
  const int wrong = drive(
    filter, room, 60, [&](Pose2 p, int i) {
      return std::optional<Pose2>(i < 30 ? p : compose(jump, p));
    });
  EXPECT_EQ(wrong, 0);
  const auto & r = filter.process(
    scene::view(room.scan({0.3, 0.4, 0.24}), 6.0), compose(jump, Pose2{0.3, 0.4, 0.24}));
  EXPECT_GE(r.stats.guard_corrections, 1U);
  EXPECT_EQ(r.stats.memory_resets, 0U);
}

TEST(PoseGuard, WithoutItJumpsTurnWallsIntoObjects)
{
  Config config;
  config.pose_guard_enabled = false;
  Filter filter(config);
  scene::Scene room;
  const Pose2 jump{0.4, -0.3, 0.1};
  EXPECT_GT(
    drive(
      filter, room, 60, [&](Pose2 p, int i) {
        return std::optional<Pose2>(i < 30 ? p : compose(jump, p));
      }), 100);
}

TEST(PoseGuard, SurvivesMissingPoses)
{
  Filter filter{Config{}};
  scene::Scene room;
  EXPECT_EQ(
    drive(
      filter, room, 60, [](Pose2 p, int i) {
        return i % 3 == 0 ? std::optional<Pose2>(p) : std::nullopt;
      }), 0);
}

TEST(PoseGuard, WorksWithoutAnyPose)
{
  Filter filter{Config{}};
  scene::Scene room;
  EXPECT_EQ(drive(filter, room, 60, [](Pose2, int) {return std::optional<Pose2>();}), 0);
  EXPECT_TRUE(
    filter.process(scene::view(room.scan({0.3, 0.4, 0.24}), 6.0), std::nullopt)
    .tracks_in_sensor_frame);
}
