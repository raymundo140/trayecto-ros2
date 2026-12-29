// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include <gtest/gtest.h>

#include <random>

#include "trayecto/config.hpp"
#include "trayecto/motion_memory.hpp"
#include "trayecto/motion_model.hpp"

using trayecto::Config;
using trayecto::MotionMemory;
using trayecto::MotionModel;

TEST(MotionModel, EstimatesVelocityAndStops)
{
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.02);
  MotionModel model({0.0, 0.0}, 0.05, 2.0);
  double x = 0.0;
  for (int i = 0; i < 20; ++i) {
    x += 0.1;
    model.predict(0.1);
    model.correct({x + noise(rng), noise(rng)}, 0.05);
  }
  EXPECT_NEAR(model.velocity().x, 1.0, 0.15);
  EXPECT_NEAR(model.velocity().y, 0.0, 0.15);
  EXPECT_GT(model.movingProbability(), 0.5);
  for (int i = 0; i < 10; ++i) {
    model.predict(0.1);
    model.correct({x + noise(rng), noise(rng)}, 0.05);
  }
  EXPECT_LT(model.speed(), 0.10);
  EXPECT_LT(model.movingProbability(), 0.5);
}

TEST(MotionModel, UncertaintyGrowsWithoutMeasurements)
{
  MotionModel model({0.0, 0.0}, 0.05, 2.0);
  model.correct({0.0, 0.0}, 0.05);
  const double before = model.positionVariance();
  for (int i = 0; i < 10; ++i) {
    model.predict(0.1);
  }
  EXPECT_GT(model.positionVariance(), before);
}

TEST(MotionMemory, ArrivalsAreReleasedSoonAndMoversLate)
{
  const Config config;
  MotionMemory arrival(config), mover(config);
  arrival.onArrival();
  mover.onArrival();
  mover.onProven();
  mover.onTravel(config.full_proof_distance_m);
  EXPECT_DOUBLE_EQ(arrival.proof(), config.arrival_proof_s);
  EXPECT_DOUBLE_EQ(mover.proof(), config.full_proof_s);
  arrival.onStill(config.arrival_proof_s);
  mover.onStill(config.arrival_proof_s);
  EXPECT_TRUE(arrival.exhausted());
  EXPECT_FALSE(mover.exhausted());
}

TEST(MotionMemory, SignsOfLifeCountOnlyForProvenObjects)
{
  Config config;
  config.max_proof_s = 2.5 * config.full_proof_s;
  MotionMemory unproven(config), proven(config);
  unproven.onArrival();
  unproven.onSignOfLife();
  EXPECT_DOUBLE_EQ(unproven.proof(), config.arrival_proof_s);
  proven.onArrival();
  proven.onProven();
  proven.onTravel(10.0);
  proven.onSignOfLife();
  EXPECT_DOUBLE_EQ(proven.proof(), 2.0 * config.full_proof_s);
  proven.onSignOfLife();
  EXPECT_DOUBLE_EQ(proven.proof(), config.max_proof_s);
}

TEST(MotionMemory, DoubtDemandsANewProof)
{
  const Config config;
  MotionMemory memory(config);
  memory.onArrival();
  memory.onProven();
  memory.onTravel(10.0);
  memory.onDoubt();
  EXPECT_FALSE(memory.proven());
  EXPECT_DOUBLE_EQ(memory.proof(), config.arrival_proof_s);
}

TEST(MotionMemory, FixedPolicyIgnoresTheEvidence)
{
  Config config;
  config.release_policy = trayecto::ReleasePolicy::kFixed;
  config.full_proof_s = 5.0;
  MotionMemory memory(config);
  memory.onArrival();
  EXPECT_DOUBLE_EQ(memory.proof(), 5.0);
  memory.onProven();
  memory.onTravel(3.0);
  memory.onSignOfLife();
  EXPECT_DOUBLE_EQ(memory.proof(), 5.0);
}

TEST(Config, DefaultsAreValidAndMistakesAreNamed)
{
  EXPECT_TRUE(Config{}.validate().empty());
  Config bad;
  bad.resolution_m = -1.0;
  bad.paused_speed_mps = bad.moving_speed_mps;
  const auto errors = bad.validate();
  ASSERT_EQ(errors.size(), 2U);
  EXPECT_NE(errors[0].find("resolution_m"), std::string::npos);
}
