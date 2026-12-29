// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/motion_memory.hpp"

#include <algorithm>

namespace trayecto
{

namespace
{
// Stillness after which an object is released when the motion memory is off.
constexpr double kNoMemoryProof = 1.0;
}  // namespace

MotionMemory::MotionMemory(const Config & config)
: full_(config.motion_memory_enabled ? config.full_proof_s : kNoMemoryProof),
  arrival_(config.motion_memory_enabled ? config.arrival_proof_s : kNoMemoryProof),
  full_distance_(config.full_proof_distance_m),
  limit_(config.max_proof_s),
  evidence_(config.motion_memory_enabled && config.release_policy == ReleasePolicy::kEvidence)
{
}

void MotionMemory::onArrival()
{
  proof_ = std::max(proof_, evidence_ ? arrival_ : full_);
}

void MotionMemory::onTravel(double distance)
{
  const double earned = std::min(full_, proof_ + full_ * distance / full_distance_);
  proof_ = evidence_ ? std::max(proof_, earned) : full_;
}

void MotionMemory::onResume() {proof_ = full_;}

void MotionMemory::onDoubt()
{
  if (!evidence_) {return;}
  proof_ = std::min(proof_, arrival_);
  proven_ = false;
}

void MotionMemory::onSignOfLife()
{
  // An object that has never moved proves nothing by a small shift: it may be
  // structure whose visible part changes.
  if (evidence_ && proven_) {proof_ = std::min(limit_, proof_ + full_);}
}

void MotionMemory::onStill(double dt) {proof_ = std::max(0.0, proof_ - dt);}

}  // namespace trayecto
