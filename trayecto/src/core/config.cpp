// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/config.hpp"

#include <cmath>

namespace trayecto
{

std::vector<std::string> Config::validate() const
{
  std::vector<std::string> errors;
  auto positive = [&](double value, const char * name) {
    if (!(value > 0.0) || !std::isfinite(value)) {
      errors.push_back(std::string(name) + " must be greater than 0");
    }
  };
  auto non_negative = [&](double value, const char * name) {
    if (!(value >= 0.0) || !std::isfinite(value)) {
      errors.push_back(std::string(name) + " must be 0 or greater");
    }
  };

  non_negative(min_range_m, "min_range_m");
  positive(max_range_m, "max_range_m");
  positive(max_object_size_m, "max_object_size_m");
  non_negative(free_margin_m, "free_margin_m");
  positive(full_proof_s, "full_proof_s");
  positive(arrival_proof_s, "arrival_proof_s");
  non_negative(occlusion_memory_s, "occlusion_memory_s");
  positive(resolution_m, "resolution_m");
  positive(free_confirm_s, "free_confirm_s");
  positive(free_horizon_s, "free_horizon_s");
  non_negative(structure_admit_s, "structure_admit_s");
  non_negative(compact_admit_s, "compact_admit_s");
  non_negative(stray_admit_s, "stray_admit_s");
  non_negative(structure_hold_s, "structure_hold_s");
  non_negative(no_return_range_m, "no_return_range_m");
  non_negative(warmup_s, "warmup_s");
  positive(max_robot_speed_mps, "max_robot_speed_mps");
  positive(max_robot_turn_radps, "max_robot_turn_radps");
  positive(guard_timeout_s, "guard_timeout_s");
  non_negative(leg_gap_m, "leg_gap_m");
  positive(association_gate_m, "association_gate_m");
  positive(measurement_noise_m, "measurement_noise_m");
  positive(acceleration_mps2, "acceleration_mps2");
  positive(moving_speed_mps, "moving_speed_mps");
  positive(paused_speed_mps, "paused_speed_mps");
  non_negative(pause_confirm_s, "pause_confirm_s");
  positive(prove_distance_m, "prove_distance_m");
  positive(full_proof_distance_m, "full_proof_distance_m");
  positive(micro_motion_m, "micro_motion_m");
  positive(max_proof_s, "max_proof_s");
  non_negative(paused_occlusion_memory_s, "paused_occlusion_memory_s");

  if (min_range_m >= max_range_m) {
    errors.push_back("min_range_m must be lower than max_range_m");
  }
  if (max_carved_rays < 1) {errors.push_back("max_carved_rays must be at least 1");}
  if (min_object_points < 2) {errors.push_back("min_object_points must be at least 2");}
  if (paused_speed_mps >= moving_speed_mps) {
    errors.push_back("paused_speed_mps must be lower than moving_speed_mps");
  }
  if (arrival_proof_s > full_proof_s) {
    errors.push_back("arrival_proof_s must not exceed full_proof_s");
  }
  if (max_proof_s < full_proof_s) {
    errors.push_back("max_proof_s must not be lower than full_proof_s");
  }
  if (resolution_m > 0.0 && max_range_m / resolution_m > 2000.0) {
    errors.push_back("max_range_m / resolution_m must not exceed 2000 cells");
  }
  return errors;
}

}  // namespace trayecto
