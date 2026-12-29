// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include <gtest/gtest.h>

#include "trayecto/evidence_grid.hpp"

using trayecto::Config;
using trayecto::EvidenceGrid;
using trayecto::Place;

namespace
{
// Rays through a small area around (2, 0), seen from the origin.
void sweep(EvidenceGrid & grid, double & now, double seconds)
{
  for (double t = 0.0; t < seconds; t += 0.1) {
    now += 0.1;
    grid.beginScan(now, 0.1);
    for (double y = -0.6; y <= 0.6; y += 0.03) {
      grid.observeFree({0.0, 0.0}, {4.0, 2.0 * y});
    }
  }
}
}  // namespace

TEST(EvidenceGrid, UnseenSpaceIsUnknownAndSweptSpaceIsFree)
{
  const Config config;
  EvidenceGrid grid(config);
  double now = 0.0;
  EXPECT_EQ(grid.classify({2.0, 0.0}), Place::kUnknown);
  sweep(grid, now, 1.0);
  EXPECT_EQ(grid.classify({2.0, 0.0}), Place::kFree);
  EXPECT_EQ(grid.classify({-2.0, 0.0}), Place::kUnknown);
}

TEST(EvidenceGrid, FreeSpaceIsForgottenAfterItsHorizon)
{
  Config config;
  config.free_horizon_s = 5.0;
  EvidenceGrid grid(config);
  double now = 0.0;
  sweep(grid, now, 1.0);
  grid.beginScan(now + 4.0, 0.1);
  EXPECT_EQ(grid.classify({2.0, 0.0}), Place::kFree);
  grid.beginScan(now + 6.0, 0.1);
  EXPECT_EQ(grid.classify({2.0, 0.0}), Place::kUnknown);
}

TEST(EvidenceGrid, StructureNeedsTheRequiredObservationTime)
{
  const Config config;
  EvidenceGrid grid(config);
  double now = 0.0;
  for (int i = 0; i < 9; ++i) {
    grid.beginScan(now += 0.1, 0.1);
    grid.observeOccupied({2.0, 0.0}, 1.0);
    grid.observeOccupied({2.01, 0.01}, 1.0);  // the same cell counts once per scan
  }
  EXPECT_NE(grid.classify({2.0, 0.0}), Place::kStructure);
  for (int i = 0; i < 2; ++i) {
    grid.beginScan(now += 0.1, 0.1);
    grid.observeOccupied({2.0, 0.0}, 1.0);
  }
  EXPECT_EQ(grid.classify({2.0, 0.0}), Place::kStructure);
  EXPECT_EQ(grid.structureCells(), 1U);
}

TEST(EvidenceGrid, EstablishAndWithdraw)
{
  const Config config;
  EvidenceGrid grid(config);
  grid.beginScan(0.1, 0.1);
  grid.establish({1.05, 1.05});
  EXPECT_EQ(grid.classify({1.05, 1.05}), Place::kStructure);
  EXPECT_EQ(grid.classify({1.12, 1.05}), Place::kNearStructure);
  grid.withdraw({1.05, 1.05});
  EXPECT_EQ(grid.classify({1.05, 1.05}), Place::kUnknown);
}

TEST(EvidenceGrid, RemovedStructureIsEventuallySeenThrough)
{
  const Config config;
  EvidenceGrid grid(config);
  double now = 0.1;
  grid.beginScan(now, 0.1);
  grid.establish({2.0, 0.0});
  sweep(grid, now, 10.0);
  EXPECT_NE(grid.classify({2.0, 0.0}), Place::kStructure);
}

TEST(EvidenceGrid, MemoryFollowsTheRobotWithoutAliasing)
{
  const Config config;
  EvidenceGrid grid(config);
  grid.beginScan(0.1, 0.1);
  grid.establish({1.0, 0.0});
  // Far enough to reuse the same storage.
  for (double x = 1.0; x < 500.0; x += 25.6) {
    if (x > 1.5) {EXPECT_NE(grid.classify({x, 0.0}), Place::kStructure) << x;}
  }
}
