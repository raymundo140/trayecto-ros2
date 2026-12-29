// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// evaluator.hpp — compares the output of a method with the ground truth.
#pragma once

#include <cstdint>
#include <map>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "trayecto/types.hpp"
#include "trayecto_benchmark/simulator.hpp"

namespace trayecto_benchmark
{

/// What any method, ours or an external one, produces for one scan.
struct MethodOutput
{
  std::vector<trayecto::Label> labels;
  std::vector<trayecto::TrackReport> tracks;  ///< in the frame of the true pose
  double time_ms{0.0};
};

class Evaluator
{
public:
  explicit Evaluator(double warmup_s, double period_s = 0.1)
  : warmup_s_(warmup_s), period_s_(period_s) {}

  void add(const SimulatedScan & scan, const std::vector<Actor> & actors, const MethodOutput & out);

  /// Write one line per identity change and per false track to a stream.
  void logEvents(std::ostream * stream) {events_ = stream;}

  /// Metric name -> value. Metrics that do not apply are left out.
  std::map<std::string, double> results() const;

private:
  struct Truth
  {
    bool moving{false};
    double motion_seen_s{0.0};     // how long the sensor has seen it move
    double since{0.0};             // time of the last change between moving and paused
    int last_match{0};
    double first_visible{-1.0};
    double last_visible{-1.0};
    int encounter{0};              // increases after a long time out of sight
    double first_identified{-1.0};
    double stopped_at{-1.0};
    bool waiting_for_zero{false};
    int zero_count{0};
    std::vector<int> ids;          // distinct identities it has had
    int parked_static{0};
    double parked_at{-1.0};
    double released_at{-1.0};
  };

  std::ostream * events_{nullptr};
  double warmup_s_;
  double period_s_;
  std::map<int, Truth> truth_;
  std::vector<std::vector<int>> past_ids_;  // identities given in earlier encounters
  std::int64_t moving_rays_{0}, moving_static_{0};
  std::int64_t paused_rays_{0}, paused_static_{0};
  std::int64_t state_rays_{0}, state_correct_{0};
  std::int64_t structure_rays_{0}, structure_dynamic_{0}, structure_pending_{0};
  std::int64_t gt_{0}, misses_{0}, false_tracks_{0}, switches_{0}, track_frames_{0};
  std::map<std::pair<int, int>, std::int64_t> overlap_;
  double speed_error2_{0.0}, direction_error_{0.0};
  std::int64_t speed_samples_{0};
  std::vector<double> zero_times_;
  std::vector<double> identify_times_;
  std::vector<double> times_;
  std::map<std::pair<int, int>, std::pair<double, double>> surface_;  // first seen, first static
  std::map<std::pair<int, int>, int> surface_hits_;
};

}  // namespace trayecto_benchmark
