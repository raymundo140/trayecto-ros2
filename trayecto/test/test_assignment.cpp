// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <numeric>
#include <random>
#include <vector>

#include "trayecto/assignment.hpp"

TEST(Assignment, FindsTheOptimumWhereGreedyFails)
{
  // Greedy takes (0,0) and is then forced into the expensive (1,1).
  const std::vector<double> cost{1.0, 2.0, 2.0, 9.0};
  EXPECT_EQ(trayecto::assign(cost, 2, 2, 100.0), (std::vector<int>{1, 0}));
}

TEST(Assignment, NeverUsesForbiddenPairs)
{
  const std::vector<double> cost{1e3, 1e3, 0.5, 1e3};
  EXPECT_EQ(trayecto::assign(cost, 2, 2, 1e2), (std::vector<int>{-1, 0}));
}

TEST(Assignment, SolvesLargeSparseProblems)
{
  // 400 objects in a row, each with two candidates: the diagonal is optimal.
  const int n = 400;
  std::vector<double> cost(n * n, 1e3);
  for (int i = 0; i < n; ++i) {
    cost[i * n + i] = 0.1;
    if (i % 4 != 3 && i + 1 < n) {cost[i * n + i + 1] = 0.05;}
  }
  cost[5] = std::numeric_limits<double>::quiet_NaN();
  const auto found = trayecto::assign(cost, n, n, 1e2);
  for (int i = 0; i < n; ++i) {
    ASSERT_EQ(found[i], i);
  }
}

TEST(Assignment, HandlesEmptyAndRectangularProblems)
{
  EXPECT_TRUE(trayecto::assign({}, 0, 0, 1.0).empty());
  EXPECT_EQ(trayecto::assign({}, 2, 0, 1.0), (std::vector<int>{-1, -1}));
  EXPECT_EQ(trayecto::assign({3.0, 1.0, 2.0}, 1, 3, 10.0), (std::vector<int>{1}));
  EXPECT_EQ(trayecto::assign({3.0, 1.0, 2.0}, 3, 1, 10.0), (std::vector<int>{-1, 0, -1}));
}

TEST(Assignment, MatchesExhaustiveSearch)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  for (int trial = 0; trial < 50; ++trial) {
    const int n = 5;
    std::vector<double> cost(n * n);
    for (auto & c : cost) {
      c = uniform(rng);
    }
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    double best = 1e9;
    do {
      double total = 0.0;
      for (int r = 0; r < n; ++r) {
        total += cost[r * n + order[r]];
      }
      best = std::min(best, total);
    } while (std::next_permutation(order.begin(), order.end()));
    const auto found = trayecto::assign(cost, n, n, 10.0);
    double total = 0.0;
    for (int r = 0; r < n; ++r) {
      ASSERT_GE(found[r], 0);
      total += cost[r * n + found[r]];
    }
    EXPECT_NEAR(total, best, 1e-9);
  }
}
