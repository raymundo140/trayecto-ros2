// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// Behavior of the complete filter: the claims of the framework, one by one.
#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <vector>

#include "scene.hpp"
#include "trayecto/filter.hpp"

using trayecto::Config;
using trayecto::Filter;
using trayecto::FilterResult;
using trayecto::Label;
using trayecto::Pose2;
using trayecto::TrackState;
using trayecto::Vec2;

namespace
{
constexpr double kPeriod = 0.1;

// Runs the filter while a function moves the discs of the scene.
class FilterTest : public ::testing::Test
{
protected:
  scene::Scene room;
  Pose2 robot{0.0, 0.0, 0.3};
  double now{0.0};
  int rays{720};

  const FilterResult & step(Filter & filter)
  {
    now += kPeriod;
    ranges_ = room.scan(robot, rays);
    return filter.process(scene::view(ranges_, now), robot);
  }

  // Number of returns on disc k with a given label.
  int count(const FilterResult & r, std::size_t k, Label label) const
  {
    int n = 0;
    for (std::size_t i = 0; i < r.labels.size(); ++i) {
      if (r.labels[i] == label && onDisc(i, k)) {++n;}
    }
    return n;
  }

  bool onDisc(std::size_t ray, std::size_t k) const
  {
    if (!std::isfinite(ranges_[ray])) {return false;}
    const double angle = -scene::kPi + 2.0 * scene::kPi * static_cast<double>(ray) / rays;
    const Vec2 p = robot.apply({ranges_[ray] * std::cos(angle), ranges_[ray] * std::sin(angle)});
    return std::abs(distance(p, room.discs[k].center) - room.discs[k].radius) < 0.02;
  }

  void warmUp(Filter & filter) {for (int i = 0; i < 20; ++i) {step(filter);}}

  // Moves disc k to a goal at 1 m/s. Returns the static returns it left behind.
  int walk(Filter & filter, std::size_t k, Vec2 goal)
  {
    int leaked = 0;
    while (distance(room.discs[k].center, goal) > 0.05) {
      const Vec2 d = goal - room.discs[k].center;
      room.discs[k].center = room.discs[k].center + (0.1 / norm(d)) * d;
      leaked += count(step(filter), k, Label::kStatic);
    }
    return leaked;
  }

  int wait(Filter & filter, std::size_t k, double seconds)
  {
    int leaked = 0;
    for (double t = 0.0; t < seconds; t += kPeriod) {
      leaked += count(step(filter), k, Label::kStatic);
    }
    return leaked;
  }

private:
  std::vector<float> ranges_;
};
}  // namespace

TEST_F(FilterTest, WallsAreStaticAfterWarmUp)
{
  Filter filter{Config{}};
  EXPECT_TRUE(step(filter).stats.warming_up);
  warmUp(filter);
  const auto & r = step(filter);
  EXPECT_FALSE(r.stats.warming_up);
  EXPECT_EQ(r.stats.statics, rays);
  EXPECT_TRUE(r.tracks.empty());
}

TEST_F(FilterTest, APersonWhoStopsAndLeavesNeverBecomesStatic)
{
  Filter filter{Config{}};
  warmUp(filter);
  room.discs.push_back({{2.0, -2.5}, 0.2});
  EXPECT_EQ(walk(filter, 0, {2.0, 0.5}), 0);
  std::uint32_t id = 0;
  {
    const auto & r = step(filter);
    ASSERT_EQ(r.tracks.size(), 1U);
    id = r.tracks[0].id;
    EXPECT_EQ(r.tracks[0].state, TrackState::kMoving);
    EXPECT_NEAR(r.tracks[0].position.x, 2.0, 0.15);
  }
  EXPECT_EQ(wait(filter, 0, 20.0), 0);
  {
    const auto & r = step(filter);
    ASSERT_EQ(r.tracks.size(), 1U);
    EXPECT_EQ(r.tracks[0].id, id);
    EXPECT_EQ(r.tracks[0].state, TrackState::kPaused);
    EXPECT_LT(norm(r.tracks[0].velocity), 0.05);
    EXPECT_GT(count(r, 0, Label::kPaused), 5);
  }
  EXPECT_EQ(walk(filter, 0, {-1.5, 1.5}), 0);
  const auto & r = step(filter);
  ASSERT_EQ(r.tracks.size(), 1U);
  EXPECT_EQ(r.tracks[0].id, id);
}

TEST_F(FilterTest, VelocityAndDirectionAreEstimated)
{
  Filter filter{Config{}};
  warmUp(filter);
  room.discs.push_back({{2.0, -2.5}, 0.2});
  walk(filter, 0, {2.0, 1.0});
  const auto & r = step(filter);
  ASSERT_EQ(r.tracks.size(), 1U);
  EXPECT_NEAR(r.tracks[0].velocity.y, 1.0, 0.35);
  EXPECT_NEAR(r.tracks[0].velocity.x, 0.0, 0.35);
}

TEST_F(FilterTest, SomethingLeftBehindIsReleasedAfterItsProof)
{
  Config config;
  config.full_proof_s = 10.0;
  Filter filter(config);
  warmUp(filter);
  room.discs.push_back({{2.0, -2.5}, 0.2});
  walk(filter, 0, {2.0, 0.5});
  EXPECT_EQ(wait(filter, 0, 9.0), 0);
  wait(filter, 0, 5.0);
  const auto & r = step(filter);
  EXPECT_EQ(count(r, 0, Label::kPaused), 0);
  EXPECT_GT(count(r, 0, Label::kStatic), 5);
  ASSERT_EQ(r.tracks.size(), 1U);
  EXPECT_EQ(r.tracks[0].state, TrackState::kSettled);
  // It keeps its identity when it moves again.
  const auto id = r.tracks[0].id;
  walk(filter, 0, {2.0, -1.5});
  const auto & again = step(filter);
  ASSERT_FALSE(again.tracks.empty());
  EXPECT_EQ(again.tracks[0].id, id);
  EXPECT_EQ(count(again, 0, Label::kStatic), 0);
}

TEST_F(FilterTest, SignsOfLifeKeepAPersonOutOfTheStaticScan)
{
  Config config;
  config.full_proof_s = 10.0;
  Filter filter(config);
  warmUp(filter);
  room.discs.push_back({{2.0, -2.5}, 0.2});
  walk(filter, 0, {2.0, 0.5});
  int leaked = 0;
  for (int k = 0; k < 6; ++k) {
    leaked += wait(filter, 0, 6.0);
    room.discs[0].center.y += k % 2 == 0 ? 0.04 : -0.04;
  }
  EXPECT_EQ(leaked, 0);
}

TEST_F(FilterTest, WithoutMotionMemoryAPauseLeaks)
{
  Config config;
  config.motion_memory_enabled = false;
  Filter filter(config);
  warmUp(filter);
  room.discs.push_back({{2.0, -2.5}, 0.2});
  walk(filter, 0, {2.0, 0.5});
  EXPECT_GT(wait(filter, 0, 5.0), 100);
}

TEST_F(FilterTest, RevealedStructureIsAcceptedQuicklyAndNeverCalledDynamic)
{
  // A pillar hides part of the room; the robot drives around it.
  Filter filter{Config{}};
  room.discs.push_back({{1.0, 0.8}, 0.3});
  int dynamic = 0;
  for (int i = 0; i < 80; ++i) {
    robot = {-1.0 + 0.03 * i, -0.6, 0.0};
    const auto & r = step(filter);
    dynamic += r.stats.moving + r.stats.paused;
  }
  EXPECT_EQ(dynamic, 0);
  for (int i = 0; i < 12; ++i) {
    step(filter);
  }
  EXPECT_EQ(step(filter).stats.pending, 0);
}

TEST_F(FilterTest, TwoPeopleWhoStandTogetherKeepTheirIdentities)
{
  Filter filter{Config{}};
  warmUp(filter);
  room.discs = {{{2.0, -2.4}, 0.18}, {{2.0, 2.4}, 0.18}};
  for (int i = 0; i < 21; ++i) {
    room.discs[0].center.y += 0.1;
    room.discs[1].center.y -= 0.1;
    step(filter);
  }
  std::uint32_t lower = 0, upper = 0;
  for (const auto & t : step(filter).tracks) {
    (t.position.y < 0.0 ? lower : upper) = t.id;
  }
  ASSERT_NE(lower, 0U);
  ASSERT_NE(upper, 0U);
  ASSERT_NE(lower, upper);
  for (int i = 0; i < 50; ++i) {
    step(filter);
  }
  for (int i = 0; i < 15; ++i) {
    room.discs[0].center.y -= 0.1;
    room.discs[1].center.y += 0.1;
    step(filter);
  }
  const auto & r = step(filter);
  ASSERT_EQ(r.tracks.size(), 2U);
  for (const auto & t : r.tracks) {
    EXPECT_EQ(t.id, t.position.y < 0.0 ? lower : upper);
  }
}

TEST_F(FilterTest, AHiddenPersonKeepsTheIdentity)
{
  Filter filter{Config{}};
  room.discs.push_back({{1.5, 0.0}, 0.25});  // a pillar
  warmUp(filter);
  room.discs.push_back({{2.5, -2.5}, 0.18});
  walk(filter, 1, {2.5, -0.9});
  std::uint32_t before = 0;
  for (const auto & t : step(filter).tracks) {
    before = t.id;
  }
  ASSERT_NE(before, 0U);
  walk(filter, 1, {2.5, 1.8});
  const auto & r = step(filter);
  ASSERT_EQ(r.tracks.size(), 1U);
  EXPECT_EQ(r.tracks[0].id, before);
}

TEST_F(FilterTest, AnUpsideDownSensorGivesTheSamePositions)
{
  Filter filter{Config{}};
  room.discs.push_back({{2.0, -2.5}, 0.2});
  double y = 0.0;
  for (int i = 0; i < 50; ++i) {
    if (i > 20) {room.discs[0].center.y += 0.1;}
    if (i == 20) {room.discs[0].center = {2.0, -2.0};}
    const auto ranges = room.scan(robot, rays, true);
    const auto & r = filter.process(scene::view(ranges, 0.1 * i, true), robot);
    if (!r.tracks.empty()) {y = r.tracks[0].position.y;}
  }
  EXPECT_NEAR(y, room.discs[0].center.y, 0.2);
}

TEST_F(FilterTest, TheRobotItselfIsNotAnObject)
{
  Config config;
  config.min_range_m = 0.5;
  Filter filter(config);
  room.discs.push_back({{0.35, 0.0}, 0.05});  // part of the robot
  int dynamic = 0;
  for (int i = 0; i < 40; ++i) {
    robot = {0.05 * i - 1.0, 0.0, 0.0};
    room.discs[0].center = robot.apply({0.35, 0.0});
    const auto & r = step(filter);
    dynamic += r.stats.moving + r.stats.paused + r.stats.pending * (i > 25 ? 1 : 0);
  }
  EXPECT_EQ(dynamic, 0);
}

TEST_F(FilterTest, AcceptsAnyScan)
{
  Filter filter{Config{}};
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<std::vector<float>> scans{
    {}, {1.0F}, {nan, inf, -inf, 0.0F, -1.0F}, std::vector<float>(720, inf),
    std::vector<float>(720, nan), std::vector<float>(360, 2.0F), std::vector<float>(1440, 11.99F),
    std::vector<float>(720, 0.11F)};
  double t = 0.0;
  for (int round = 0; round < 5; ++round) {
    for (const auto & s : scans) {
      const auto & r = filter.process(scene::view(s, t += 0.1), Pose2{});
      EXPECT_EQ(r.labels.size(), s.size());
      EXPECT_EQ(r.track_ids.size(), s.size());
      for (std::size_t i = 0; i < s.size(); ++i) {
        if (!std::isfinite(s[i])) {EXPECT_EQ(r.labels[i], Label::kNone);}
      }
    }
  }
}

TEST_F(FilterTest, SurvivesRandomScansAndPoses)
{
  // Nothing in a real scan looks like this, but the filter must not stop.
  Filter filter{Config{}};
  std::mt19937 rng(5);
  std::uniform_real_distribution<float> range(-1.0F, 13.0F);
  std::uniform_int_distribution<int> size(0, 1500);
  std::uniform_real_distribution<double> meters(-3.0, 3.0);
  for (int i = 0; i < 300; ++i) {
    std::vector<float> s(static_cast<std::size_t>(size(rng)));
    for (auto & r : s) {
      r = range(rng);
    }
    std::optional<Pose2> pose = Pose2{meters(rng), meters(rng), meters(rng)};
    if (i % 7 == 0) {pose->x = std::numeric_limits<double>::quiet_NaN();}
    if (i % 5 == 0) {pose.reset();}
    const auto & r = filter.process(scene::view(s, 0.1 * i), pose);
    ASSERT_EQ(r.labels.size(), s.size());
    for (const auto & t : r.tracks) {
      ASSERT_TRUE(std::isfinite(t.position.x + t.velocity.x));
    }
  }
}

TEST_F(FilterTest, AClockThatJumpsBackRestartsTheFilter)
{
  Filter filter{Config{}};
  now = 100.0;
  warmUp(filter);
  EXPECT_FALSE(step(filter).stats.warming_up);
  now = 0.0;
  EXPECT_TRUE(step(filter).stats.warming_up);
}

TEST_F(FilterTest, TheSameInputGivesTheSameOutput)
{
  std::vector<std::vector<Label>> runs;
  for (int run = 0; run < 2; ++run) {
    Filter filter{Config{}};
    room = scene::Scene{};
    room.noise = 0.01;
    now = 0.0;
    warmUp(filter);
    room.discs.push_back({{2.0, -2.5}, 0.2});
    walk(filter, 0, {2.0, 0.5});
    runs.push_back(step(filter).labels);
  }
  EXPECT_EQ(runs[0], runs[1]);
}

TEST(FilterConfig, InvalidConfigurationIsRejected)
{
  Config config;
  config.resolution_m = 0.0;
  EXPECT_THROW(Filter{config}, std::invalid_argument);
}
