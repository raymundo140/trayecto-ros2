// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/assignment.hpp"

#include <algorithm>
#include <limits>
#include <numeric>

namespace trayecto
{

namespace
{
// Hungarian algorithm on a dense matrix.
std::vector<int> solve(const std::vector<double> & cost, int rows, int cols, double forbidden)
{
  std::vector<int> result(static_cast<std::size_t>(rows), -1);

  // Shortest augmenting paths on a square matrix. Missing entries cost
  // `forbidden`, so leaving a pair unassigned is never worse than a bad pair.
  const int n = std::max(rows, cols);
  auto at = [&](int r, int c) {
    if (r >= rows || c >= cols) {return forbidden;}
    return cost[static_cast<std::size_t>(r * cols + c)];
  };
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0), low(n + 1);
  std::vector<int> match(n + 1, 0), way(n + 1, 0);
  std::vector<char> used(n + 1);
  for (int i = 1; i <= n; ++i) {
    match[0] = i;
    int j0 = 0;
    std::fill(low.begin(), low.end(), kInf);
    std::fill(used.begin(), used.end(), 0);
    do {
      used[j0] = 1;
      const int i0 = match[j0];
      double delta = kInf;
      int j1 = 0;
      for (int j = 1; j <= n; ++j) {
        if (used[j]) {continue;}
        const double current = at(i0 - 1, j - 1) - u[i0] - v[j];
        if (current < low[j]) {
          low[j] = current;
          way[j] = j0;
        }
        if (low[j] < delta) {
          delta = low[j];
          j1 = j;
        }
      }
      for (int j = 0; j <= n; ++j) {
        if (used[j]) {
          u[match[j]] += delta;
          v[j] -= delta;
        } else {
          low[j] -= delta;
        }
      }
      j0 = j1;
    } while (match[j0] != 0);
    do {
      const int j1 = way[j0];
      match[j0] = match[j1];
      j0 = j1;
    } while (j0 != 0);
  }
  for (int j = 1; j <= cols; ++j) {
    const int r = match[j] - 1;
    if (r >= 0 && r < rows && at(r, j - 1) < forbidden) {result[r] = j - 1;}
  }
  return result;
}
}  // namespace

std::vector<int> assign(
  const std::vector<double> & cost, int rows, int cols, double forbidden)
{
  std::vector<int> result(static_cast<std::size_t>(rows), -1);
  if (rows == 0 || cols == 0) {return result;}

  // Objects far apart cannot compete for the same measurement. Solve each group
  // of rows and columns connected by allowed pairs on its own: the effort of
  // the algorithm grows with the cube of the size.
  std::vector<int> parent(static_cast<std::size_t>(rows + cols));
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](int i) {
    while (parent[i] != i) {i = parent[i] = parent[parent[i]];}
    return i;
  };
  auto allowed = [&](int r, int c) {
    return cost[static_cast<std::size_t>(r * cols + c)] < forbidden;    // false for NaN
  };
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      if (allowed(r, c)) {parent[root(r)] = root(rows + c);}
    }
  }
  std::vector<std::vector<int>> group_rows(parent.size()), group_cols(parent.size());
  for (int r = 0; r < rows; ++r) {
    group_rows[root(r)].push_back(r);
  }
  for (int c = 0; c < cols; ++c) {
    group_cols[root(rows + c)].push_back(c);
  }

  std::vector<double> part;
  for (std::size_t g = 0; g < parent.size(); ++g) {
    const auto & rs = group_rows[g];
    const auto & cs = group_cols[g];
    if (rs.empty() || cs.empty()) {continue;}
    part.clear();
    for (const int r : rs) {
      for (const int c : cs) {
        part.push_back(allowed(r, c) ? cost[static_cast<std::size_t>(r * cols + c)] : forbidden);
      }
    }
    const auto match =
      solve(part, static_cast<int>(rs.size()), static_cast<int>(cs.size()), forbidden);
    for (std::size_t k = 0; k < rs.size(); ++k) {
      if (match[k] >= 0) {result[rs[k]] = cs[match[k]];}
    }
  }
  return result;
}

}  // namespace trayecto
