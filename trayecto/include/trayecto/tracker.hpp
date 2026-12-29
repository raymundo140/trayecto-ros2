// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// tracker.hpp — finds the objects in each scan and keeps their identities.
//
// Returns are assigned to the objects that are already known before new ones
// are created. When two known people form a single surface in the scan, each
// return goes to the person whose previous shape is closest, so that standing
// together neither merges nor swaps them. An object that is not seen is
// deleted only once the place where it should be has been observed empty.
#pragma once

#include <cstdint>
#include <vector>

#include "trayecto/cluster.hpp"
#include "trayecto/config.hpp"
#include "trayecto/evidence_grid.hpp"
#include "trayecto/frame.hpp"
#include "trayecto/motion_memory.hpp"
#include "trayecto/motion_model.hpp"
#include "trayecto/pose_guard.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

/// Why a return that belongs to no object is where it is.
enum class Unowned : std::uint8_t
{
  kNone = 0,       ///< no return, or the return belongs to an object
  kStructure,      ///< known structure
  kWallLike,       ///< newly revealed, long or continuing known structure
  kCompact,        ///< newly revealed, about the size of a person
  kArriving,       ///< arrived in free space, not yet an object
  kStray,          ///< arrived in free space, but too large to be an object
};

class Tracker
{
public:
  struct Track
  {
    Track(const Config & config, Vec2 position);

    std::uint32_t key{0};  // internal, unique
    std::uint32_t id{0};  // assigned once the object has proven that it can move
    TrackState state{TrackState::kMoving};
    MotionModel model;
    MotionMemory memory;

    double width{0.3};    // extent across the line of sight [m]
    double length{0.3};   // largest visible extent [m]
    double radius{0.2};   // farthest return from the center [m]
    std::vector<Vec2> shape;  // recent returns, relative to the center

    double born{0.0};
    double state_since{0.0};
    double slow_s{0.0};     // time spent below the pause speed
    double absent_s{0.0};   // time its place has been observed empty
    double hidden_s{0.0};   // time its place has not been observable
    bool seen{false};
    int points{0};
    int hits{0};
    bool whole{false};      // seen with two legs, or as wide as a body
    std::uint32_t partner{0};  // object next to which it appeared

    Vec2 origin;          // where the object was first seen
    std::vector<Vec2> origin_shape;  // its returns there
    Vec2 origin_viewpoint;  // from where they were seen
    double origin_length{0.0};
    Vec2 travel_anchor;   // the current step is measured from here
    Vec2 pause_position;

    // Small shifts of a paused object, compared from an unchanged viewpoint.
    bool life_valid{false};
    bool life_observed{false};  // a small shift would have been noticed
    double life_age{0.0};
    double life_variance{0.0};
    double life_width{0.0};
    Vec2 life_mean, life_last, life_reference;       // shift of the outline
    Vec2 life_viewpoint, life_origin, life_sight, life_lateral;
    std::vector<Vec2> life_outline;                  // (across, along) the line of sight

    bool mobile() const {return state == TrackState::kMoving || state == TrackState::kPaused;}
  };

  explicit Tracker(const Config & config);

  void reset();

  void predict(double dt);

  /// Places occupied by known moving objects, to be ignored by the pose guard.
  std::vector<PoseGuard::Disc> discs() const;

  /// Process one scan. The grid is changed only when objects are released to,
  /// or withdrawn from, the permanent structure.
  void update(const Frame & frame, EvidenceGrid & grid);

  const std::vector<Track> & tracks() const {return tracks_;}
  /// Track index of each ray, or -1.
  const std::vector<int> & owner() const {return owner_;}
  const std::vector<Unowned> & unowned() const {return unowned_;}

private:
  void claimRays(const Frame & frame);
  std::vector<char> selectCandidates(const Frame & frame) const;
  void splitSharedClusters(
    const Frame & frame, std::vector<Cluster> & clusters, std::vector<int> & assigned) const;
  void associate(
    const std::vector<Cluster> & clusters, std::vector<int> & assigned,
    std::vector<int> & inherits) const;
  bool attachable(const Track & track, int narrow_parts, const Cluster & cluster) const;
  void observe(const Frame & frame, int index, Cluster object);
  void setOrigin(const Frame & frame, Track & track, const Cluster & object) const;
  void captureTrailingRays(const Frame & frame, EvidenceGrid & grid, Cluster & object) const;
  void updateMissing(const Frame & frame, int index);
  void updateState(const Frame & frame, int index);
  static bool shiftOf(
    const Frame & frame, const Track & track, const Cluster & object, Vec2 & shift);
  void watchForLife(const Frame & frame, Track & track, const Cluster & object);
  void release(const Frame & frame, EvidenceGrid & grid, int index);
  bool wakeSettled(const Frame & frame, EvidenceGrid & grid, const Cluster & cluster);
  double vacatedShare(const Frame & frame, const std::vector<Vec2> & shape, Vec2 center) const;
  double seenThroughShare(const Frame & frame, const Track & track) const;
  void handOver(const Frame & frame);
  void joinLegs();
  std::vector<std::size_t> coherentMembers(
    int index, const std::vector<Cluster> & clusters, std::vector<int> & assigned,
    std::vector<int> & inherits) const;
  void spawn(
    const Frame & frame, EvidenceGrid & grid, std::vector<Cluster> & clusters,
    std::vector<int> & assigned, const std::vector<int> & inherits);
  void removeFinished();

  Config config_;
  std::vector<Track> tracks_;
  std::vector<int> claim_;            // per ray: known object it seems to belong to
  std::vector<double> claim_distance_;
  std::vector<int> owner_;
  std::vector<Unowned> unowned_;
  std::vector<char> finished_;
  std::uint32_t next_id_{1};
  std::uint32_t next_key_{1};
};

}  // namespace trayecto
