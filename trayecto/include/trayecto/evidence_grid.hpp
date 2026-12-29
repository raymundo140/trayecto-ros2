// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// evidence_grid.hpp — short-term memory of the space around the robot.
//
// Each cell remembers two things: for how long it has been observed empty, and
// for how long it has been observed occupied by structure. A return that lands
// in space confirmed to be free has *arrived*; a return that lands in space
// never observed has only been *revealed*. The rest of the framework builds on
// that distinction.
//
// The grid is toroidal: a cell is addressed by its global index modulo the
// grid size and carries that index as a tag, so the window follows the robot
// without copying or clearing memory.
#pragma once

#include <cstdint>
#include <vector>

#include "trayecto/config.hpp"
#include "trayecto/types.hpp"

namespace trayecto
{

/// What the memory knows about the place where a return landed.
enum class Place : std::uint8_t
{
  kUnknown = 0,        ///< never observed (or forgotten): the return is revealed
  kFree = 1,           ///< confirmed empty: the return has arrived
  kStructure = 2,      ///< the cell holds permanent structure
  kNearStructure = 3,  ///< next to permanent structure
};

class EvidenceGrid
{
public:
  explicit EvidenceGrid(const Config & config);

  /// Forget everything.
  void clear();

  /// Start a new scan at time now [s], dt [s] after the previous one.
  void beginScan(double now, double dt);

  Place classify(Vec2 p) const;

  /// Add occupied evidence. The cell becomes structure once it has been
  /// observed for required_s in total. Counts once per cell and scan.
  void observeOccupied(Vec2 p, double required_s);

  /// Accept a point as structure immediately.
  void establish(Vec2 p);

  /// Withdraw structure (used when a released object moves again).
  void withdraw(Vec2 p);

  /// Keep cells within radius [m] of p from being observed as free for hold_s.
  void protect(Vec2 p, double radius, double hold_s);

  /// Add free evidence to the cells crossed by a ray.
  void observeFree(Vec2 from, Vec2 to);

  /// Mean position of the closest structure within a cell radius of p.
  bool nearestStructure(Vec2 p, int radius, Vec2 & mean) const;

  /// Number of cells that hold structure (for diagnostics and tests).
  std::size_t structureCells() const;

private:
  struct Cell
  {
    std::int32_t gx{0};
    std::int32_t gy{0};
    float free_s{0.0F};
    float occupied_s{0.0F};
    float mean_x{0.0F};  // of the structure points, relative to the cell corner
    float mean_y{0.0F};
    std::uint32_t last_free_ms{0};
    std::uint32_t protected_until_ms{0};
    std::uint32_t free_tick{0};
    std::uint32_t occupied_tick{0};
    bool used{false};
    bool structure{false};
  };

  std::int32_t toIndex(double v) const;
  std::size_t slot(std::int32_t gx, std::int32_t gy) const;
  const Cell * find(std::int32_t gx, std::int32_t gy) const;
  Cell & touch(std::int32_t gx, std::int32_t gy);
  bool isFree(const Cell & cell) const;

  double resolution_;
  double inverse_resolution_;
  float free_confirm_s_;
  std::uint32_t free_horizon_ms_;
  std::int32_t mask_;
  std::int32_t side_;
  std::vector<Cell> cells_;
  std::uint32_t now_ms_{0};
  std::uint32_t tick_{0};
  float dt_{0.0F};
};

}  // namespace trayecto
