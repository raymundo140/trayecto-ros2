// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// scenarios.hpp — the scripted situations of the evaluation.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "trayecto_benchmark/simulator.hpp"

namespace trayecto_benchmark
{

struct Scenario
{
  std::string name;
  double duration_s{0.0};
  double warmup_s{2.0};    ///< not evaluated
  Simulator simulator;
};

/// Names accepted by makeScenario().
std::vector<std::string> scenarioNames();

/// Build one repetition of a scenario. The seed varies speeds, positions,
/// gait, noise and pose errors. Options after a colon change a parameter,
/// for example "stop:60" (seconds) or "together:0.5" (meters).
/// Throws std::invalid_argument for an unknown name.
Scenario makeScenario(
  const std::string & name, std::uint32_t seed, const LidarModel & lidar = {});

}  // namespace trayecto_benchmark
