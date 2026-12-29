// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// config.hpp — every tunable value of the framework.
//
// The ROS node declares one parameter per field, so everything here can be set
// from config/trayecto.yaml, where each parameter is documented. All durations
// are in seconds and all lengths in meters: no value depends on the scan rate
// or on the angular resolution of the LiDAR.
#pragma once

#include <string>
#include <vector>

namespace trayecto
{

/// How much stillness an object must show before it is believed to be static.
enum class ReleasePolicy
{
  kEvidence,  ///< depends on the motion evidence of each object (the framework)
  kFixed,     ///< the same timeout for everything (baseline for comparisons)
};

struct Config
{
  // ── main settings ────────────────────────────────────────────────────────
  double min_range_m{0.0};          ///< returns closer than this are the robot itself
  double max_range_m{12.0};         ///< returns beyond this pass through as static
  double max_object_size_m{2.0};    ///< anything longer is treated as structure
  double free_margin_m{0.25};       ///< space this close to a return is never "free"
  double full_proof_s{60.0};        ///< stillness required from a proven mover
  double arrival_proof_s{5.0};      ///< stillness required from an unproven arrival
  double occlusion_memory_s{5.0};   ///< how long a hidden moving object is kept

  // ── modules (each can be switched off for ablation) ──────────────────────
  bool motion_memory_enabled{true};
  ReleasePolicy release_policy{ReleasePolicy::kEvidence};
  bool pose_guard_enabled{true};
  bool identity_split_enabled{true};

  // ── evidence memory ──────────────────────────────────────────────────────
  double resolution_m{0.10};
  double free_confirm_s{0.25};      ///< observation needed to call space free
  double free_horizon_s{120.0};     ///< how long free space is remembered
  double structure_admit_s{0.20};   ///< proof needed by wall-like new structure
  double compact_admit_s{1.0};      ///< proof needed by person-sized new structure
  double stray_admit_s{3.0};        ///< proof needed by returns no object explains
  double structure_hold_s{1.5};     ///< how long unseen structure stays protected
  double no_return_range_m{0.0};    ///< free space carved along empty rays; 0 = off
  int max_carved_rays{720};
  double warmup_s{1.0};

  // ── pose-error guard ─────────────────────────────────────────────────────
  double max_robot_speed_mps{2.0};
  double max_robot_turn_radps{3.0};
  double guard_timeout_s{1.0};      ///< distrust longer than this rebuilds the memory
  bool deskew{false};

  // ── objects ──────────────────────────────────────────────────────────────
  int min_object_points{3};
  double leg_gap_m{0.60};           ///< two narrow surfaces this close are one person
  double association_gate_m{0.8};
  double measurement_noise_m{0.05};
  double acceleration_mps2{2.0};
  double moving_speed_mps{0.25};    ///< faster than this: moving
  double paused_speed_mps{0.12};    ///< slower than this for pause_confirm_s: paused
  double pause_confirm_s{0.4};

  // ── motion evidence ──────────────────────────────────────────────────────
  double prove_distance_m{0.30};    ///< displacement that proves an object can move
  double full_proof_distance_m{1.5};  ///< displacement that earns full_proof_s
  double micro_motion_m{0.02};      ///< a shift this small is a sign of life
  double max_proof_s{300.0};        ///< most that signs of life can accumulate
  double paused_occlusion_memory_s{30.0};

  /// Return a list of problems; empty if the configuration is valid.
  std::vector<std::string> validate() const;
};

}  // namespace trayecto
