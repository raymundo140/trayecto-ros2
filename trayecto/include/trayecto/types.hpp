// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// types.hpp — plain data types shared by every module of the core library.
// No ROS dependency.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace trayecto
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline Vec2 operator+(Vec2 a, Vec2 b) {return {a.x + b.x, a.y + b.y};}
inline Vec2 operator-(Vec2 a, Vec2 b) {return {a.x - b.x, a.y - b.y};}
inline Vec2 operator*(double s, Vec2 a) {return {s * a.x, s * a.y};}
inline double dot(Vec2 a, Vec2 b) {return a.x * b.x + a.y * b.y;}
inline double norm(Vec2 a) {return std::hypot(a.x, a.y);}
inline double squaredNorm(Vec2 a) {return a.x * a.x + a.y * a.y;}
inline double distance(Vec2 a, Vec2 b) {return norm(a - b);}

inline double wrapAngle(double a) {return std::atan2(std::sin(a), std::cos(a));}

/// Rigid planar transform (x, y, yaw).
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  Vec2 translation() const {return {x, y};}

  /// Rotate a vector into the parent frame (no translation).
  Vec2 rotate(Vec2 v) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
  }

  /// Transform a point into the parent frame.
  Vec2 apply(Vec2 p) const
  {
    const Vec2 r = rotate(p);
    return {r.x + x, r.y + y};
  }

  Pose2 inverse() const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {-(c * x + s * y), -(-s * x + c * y), -yaw};
  }
};

/// Composition: first b, then a (a * b as homogeneous matrices).
inline Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const Vec2 t = a.apply({b.x, b.y});
  return {t.x, t.y, wrapAngle(a.yaw + b.yaw)};
}

/// One 2D laser scan. The ranges are not copied; they must outlive the call.
struct ScanView
{
  double stamp{0.0};            ///< acquisition time of the first ray [s]
  double angle_min{0.0};        ///< [rad]
  double angle_increment{0.0};  ///< [rad]
  double range_min{0.0};        ///< [m]
  double range_max{0.0};        ///< [m]
  double time_increment{0.0};   ///< time between rays [s]; used only for deskewing
  bool flipped{false};          ///< true if the sensor is mounted upside down
  const float * ranges{nullptr};
  std::size_t size{0};
};

/// Label of one laser return.
enum class Label : std::uint8_t
{
  kNone = 0,     ///< no valid return
  kStatic = 1,   ///< permanent structure
  kMoving = 2,   ///< belongs to an object that is moving now
  kPaused = 3,   ///< belongs to an object that has moved and is now still
  kPending = 4,  ///< not yet proven; withheld from the static stream
};

/// Life cycle of a tracked object.
enum class TrackState : std::uint8_t
{
  kCandidate = 0,  ///< something new that has not shown any motion
  kMoving = 1,
  kPaused = 2,
  kSettled = 3,    ///< released to the static stream; its identity is kept
};

/// Tracked object, as reported to the user.
struct TrackReport
{
  std::uint32_t id{0};
  TrackState state{TrackState::kMoving};
  bool occluded{false};       ///< not seen in this scan; position is predicted
  Vec2 position;              ///< [m] in the frame of the input pose
  Vec2 velocity;              ///< [m/s] in the frame of the input pose
  double position_variance{0.0};  ///< [m^2], per axis
  double velocity_variance{0.0};  ///< [m^2/s^2], per axis
  double size{0.0};           ///< largest visible extent [m]
  double age{0.0};            ///< time since the object was first seen [s]
  double time_in_state{0.0};  ///< [s]
  double proof_required{0.0};  ///< stillness still needed before release [s]
  int points{0};              ///< laser returns on the object in this scan
};

/// State of the pose-error guard for one scan.
enum class GuardState : std::uint8_t
{
  kIdle = 0,         ///< disabled, or no structure to align to yet
  kConsistent = 1,   ///< the input pose agrees with the remembered structure
  kCorrected = 2,    ///< the input pose was wrong and was compensated
  kDistrusted = 3,   ///< no pose explains the scan; the memory is frozen
};

struct FilterStats
{
  std::uint64_t scans{0};
  bool warming_up{true};
  GuardState guard{GuardState::kIdle};
  double guard_shift_m{0.0};    ///< correction applied to this scan
  double guard_shift_rad{0.0};
  std::uint32_t guard_corrections{0};  ///< cumulative number of corrected scans
  std::uint32_t memory_resets{0};
  int valid{0};
  int statics{0};
  int moving{0};
  int paused{0};
  int pending{0};
  int active_tracks{0};
  double time_ms{0.0};          ///< total processing time of this scan
  double time_guard_ms{0.0};
  double time_tracking_ms{0.0};
  double time_memory_ms{0.0};
};

struct FilterResult
{
  std::vector<Label> labels;             ///< one per input ray
  std::vector<std::uint32_t> track_ids;  ///< one per input ray; 0 = no object
  std::vector<TrackReport> tracks;
  bool tracks_in_sensor_frame{false};    ///< true if no pose was ever provided
  FilterStats stats;
};

}  // namespace trayecto
