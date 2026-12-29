// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// motion_memory.hpp — what an object has shown about its ability to move.
//
// Every object carries one number: the *proof* B, the stillness [s] it must
// still show before it is believed to be permanent.
//
//   it arrives in free space ............ B >= arrival_proof_s
//   it travels a distance d ............. B grows by d / full_proof_distance_m
//                                         of full_proof_s, up to full_proof_s
//   it moves again after a pause ........ B = full_proof_s
//   it shifts slightly while paused ..... B grows by full_proof_s, up to max_proof_s
//   it stands perfectly still for dt .... B decreases by dt, or by half of that if the
//                                         robot moves too much to notice a small shift
//   it is hidden ........................ B does not change: there is no evidence
//
// The object is released to the static stream when B reaches zero. If pauses
// are exponentially distributed with mean tau, B / tau is the log-odds that the
// object will move again (see docs/ALGORITHM.md).
#pragma once

#include "trayecto/config.hpp"

namespace trayecto
{

class MotionMemory
{
public:
  explicit MotionMemory(const Config & config);

  void onArrival();
  void onTravel(double distance);
  /// The object is somewhere else and its original place has been seen empty.
  void onProven() {proven_ = true;}
  void onResume();
  /// Found again after a long absence, in a place that was never observed: it
  /// may be something else, so the motion has to be proven again.
  void onDoubt();
  void onSignOfLife();
  void onStill(double dt);

  /// Stillness still required before release [s].
  double proof() const {return proof_;}
  bool exhausted() const {return proof_ <= 0.0;}

  /// True once the object has demonstrably moved from one place to another.
  bool proven() const {return proven_;}

private:
  double full_;
  double arrival_;
  double full_distance_;
  double limit_;
  bool evidence_;
  double proof_{0.0};
  bool proven_{false};
};

}  // namespace trayecto
