// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// assignment.hpp — optimal one-to-one assignment (Hungarian algorithm).
#pragma once

#include <vector>

namespace trayecto
{

/// Row-major cost matrix with rows x cols entries. Pairs whose cost is at or
/// above forbidden are never assigned. Returns the column of each row, or -1.
std::vector<int> assign(
  const std::vector<double> & cost, int rows, int cols, double forbidden);

}  // namespace trayecto
