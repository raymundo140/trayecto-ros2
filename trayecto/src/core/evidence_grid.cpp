// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/evidence_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace trayecto
{

namespace
{
// Occupied evidence kept by an established cell. Rays crossing the cell use it
// up, so structure that leaves is forgotten after this long.
constexpr float kStructureStrength = 1.0F;
constexpr float kFreeCap = 1.0F;
// A cell crossed by rays loses evidence more slowly than a hit adds it. Thin
// objects that are missed by some scans therefore remain structure.
constexpr float kErosion = 0.5F;
// Time origin offset, so that "never" (0) is always in the past.
constexpr std::uint32_t kTimeOffsetMs = 100000000U;
}  // namespace

EvidenceGrid::EvidenceGrid(const Config & config)
: resolution_(config.resolution_m),
  inverse_resolution_(1.0 / config.resolution_m),
  free_confirm_s_(static_cast<float>(config.free_confirm_s)),
  free_horizon_ms_(static_cast<std::uint32_t>(config.free_horizon_s * 1000.0))
{
  const double needed = 2.0 * (config.max_range_m + 2.0) * inverse_resolution_;
  side_ = 64;
  while (side_ < needed) {side_ *= 2;}
  mask_ = side_ - 1;
  cells_.resize(static_cast<std::size_t>(side_) * static_cast<std::size_t>(side_));
}

void EvidenceGrid::clear()
{
  std::fill(cells_.begin(), cells_.end(), Cell{});
}

void EvidenceGrid::beginScan(double now, double dt)
{
  now_ms_ = kTimeOffsetMs + static_cast<std::uint32_t>(std::max(now, 0.0) * 1000.0);
  dt_ = static_cast<float>(dt);
  ++tick_;
}

std::int32_t EvidenceGrid::toIndex(double v) const
{
  return static_cast<std::int32_t>(std::floor(v * inverse_resolution_));
}

std::size_t EvidenceGrid::slot(std::int32_t gx, std::int32_t gy) const
{
  return static_cast<std::size_t>(gy & mask_) * static_cast<std::size_t>(side_) +
         static_cast<std::size_t>(gx & mask_);
}

const EvidenceGrid::Cell * EvidenceGrid::find(std::int32_t gx, std::int32_t gy) const
{
  const Cell & cell = cells_[slot(gx, gy)];
  return (cell.used && cell.gx == gx && cell.gy == gy) ? &cell : nullptr;
}

EvidenceGrid::Cell & EvidenceGrid::touch(std::int32_t gx, std::int32_t gy)
{
  Cell & cell = cells_[slot(gx, gy)];
  if (!cell.used || cell.gx != gx || cell.gy != gy) {
    cell = Cell{};
    cell.used = true;
    cell.gx = gx;
    cell.gy = gy;
  }
  return cell;
}

bool EvidenceGrid::isFree(const Cell & cell) const
{
  return !cell.structure && cell.free_s >= free_confirm_s_ &&
         now_ms_ - cell.last_free_ms <= free_horizon_ms_;
}

Place EvidenceGrid::classify(Vec2 p) const
{
  const std::int32_t gx = toIndex(p.x), gy = toIndex(p.y);
  const Cell * cell = find(gx, gy);
  if (cell != nullptr && cell->structure) {return Place::kStructure;}

  int free_neighbors = 0;
  for (std::int32_t dy = -1; dy <= 1; ++dy) {
    for (std::int32_t dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) {continue;}
      const Cell * neighbor = find(gx + dx, gy + dy);
      if (neighbor == nullptr) {continue;}
      if (neighbor->structure) {
        const double mx = (gx + dx) * resolution_ + neighbor->mean_x;
        const double my = (gy + dy) * resolution_ + neighbor->mean_y;
        if (std::hypot(p.x - mx, p.y - my) <= resolution_) {return Place::kNearStructure;}
      } else if (isFree(*neighbor)) {
        ++free_neighbors;
      }
    }
  }
  // Space is confirmed only together with its neighborhood. Rays that graze a
  // wall not seen yet cross the cells right next to it; the unobserved cells on
  // the other side give the wall away. A cell that rays happened to miss is
  // free if it is enclosed by free space.
  const bool own = cell != nullptr && isFree(*cell);
  return free_neighbors >= (own ? 6 : 7) ? Place::kFree : Place::kUnknown;
}

void EvidenceGrid::observeOccupied(Vec2 p, double required_s)
{
  const std::int32_t gx = toIndex(p.x), gy = toIndex(p.y);
  Cell & cell = touch(gx, gy);
  const auto rx = static_cast<float>(p.x - gx * resolution_);
  const auto ry = static_cast<float>(p.y - gy * resolution_);
  if (cell.structure) {
    constexpr float kBlend = 0.05F;
    cell.mean_x += kBlend * (rx - cell.mean_x);
    cell.mean_y += kBlend * (ry - cell.mean_y);
  } else if (cell.occupied_s <= 0.0F) {
    cell.mean_x = rx;
    cell.mean_y = ry;
  } else {
    cell.mean_x += 0.25F * (rx - cell.mean_x);
    cell.mean_y += 0.25F * (ry - cell.mean_y);
  }
  if (cell.occupied_tick == tick_) {return;}
  cell.occupied_tick = tick_;
  cell.occupied_s += dt_;
  if (cell.structure) {
    cell.occupied_s = std::min(cell.occupied_s, kStructureStrength);
  } else if (cell.occupied_s >= static_cast<float>(required_s) - 0.5F * dt_) {
    cell.structure = true;
    cell.occupied_s = kStructureStrength;
    cell.free_s = 0.0F;
  }
}

void EvidenceGrid::establish(Vec2 p)
{
  const std::int32_t gx = toIndex(p.x), gy = toIndex(p.y);
  Cell & cell = touch(gx, gy);
  cell.structure = true;
  cell.occupied_s = kStructureStrength;
  cell.free_s = 0.0F;
  cell.mean_x = static_cast<float>(p.x - gx * resolution_);
  cell.mean_y = static_cast<float>(p.y - gy * resolution_);
}

void EvidenceGrid::withdraw(Vec2 p)
{
  Cell & cell = touch(toIndex(p.x), toIndex(p.y));
  cell.structure = false;
  cell.occupied_s = 0.0F;
}

void EvidenceGrid::protect(Vec2 p, double radius, double hold_s)
{
  const auto cells = static_cast<std::int32_t>(std::ceil(radius * inverse_resolution_));
  const std::int32_t gx = toIndex(p.x), gy = toIndex(p.y);
  const std::uint32_t until = now_ms_ + static_cast<std::uint32_t>(hold_s * 1000.0);
  for (std::int32_t dy = -cells; dy <= cells; ++dy) {
    for (std::int32_t dx = -cells; dx <= cells; ++dx) {
      Cell & cell = touch(gx + dx, gy + dy);
      cell.protected_until_ms = std::max(cell.protected_until_ms, until);
    }
  }
}

void EvidenceGrid::observeFree(Vec2 from, Vec2 to)
{
  // Amanatides-Woo traversal in cell units.
  const double x0 = from.x * inverse_resolution_, y0 = from.y * inverse_resolution_;
  const double x1 = to.x * inverse_resolution_, y1 = to.y * inverse_resolution_;
  auto gx = static_cast<std::int32_t>(std::floor(x0));
  auto gy = static_cast<std::int32_t>(std::floor(y0));
  const auto ex = static_cast<std::int32_t>(std::floor(x1));
  const auto ey = static_cast<std::int32_t>(std::floor(y1));
  const double dx = x1 - x0, dy = y1 - y0;
  const std::int32_t sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const double tdx = dx != 0.0 ? std::abs(1.0 / dx) : kInf;
  const double tdy = dy != 0.0 ? std::abs(1.0 / dy) : kInf;
  double tx = dx != 0.0 ? ((dx > 0 ? gx + 1 - x0 : x0 - gx) * tdx) : kInf;
  double ty = dy != 0.0 ? ((dy > 0 ? gy + 1 - y0 : y0 - gy) * tdy) : kInf;
  int steps = std::abs(ex - gx) + std::abs(ey - gy);

  while (true) {
    Cell & cell = touch(gx, gy);
    if (cell.free_tick != tick_ && cell.protected_until_ms < now_ms_) {
      cell.free_tick = tick_;
      if (cell.occupied_s > 0.0F) {
        cell.occupied_s -= kErosion * dt_;
        if (cell.occupied_s <= 0.0F) {
          cell.occupied_s = 0.0F;
          cell.structure = false;
        }
      }
      if (!cell.structure) {
        cell.free_s = std::min(cell.free_s + dt_, kFreeCap);
        cell.last_free_ms = now_ms_;
      }
    }
    if (steps-- <= 0) {break;}
    if (tx < ty) {
      tx += tdx;
      gx += sx;
    } else {
      ty += tdy;
      gy += sy;
    }
  }
}

bool EvidenceGrid::nearestStructure(Vec2 p, int radius, Vec2 & mean) const
{
  const std::int32_t gx = toIndex(p.x), gy = toIndex(p.y);
  double best = std::numeric_limits<double>::infinity();
  for (std::int32_t dy = -radius; dy <= radius; ++dy) {
    for (std::int32_t dx = -radius; dx <= radius; ++dx) {
      const Cell * cell = find(gx + dx, gy + dy);
      if (cell == nullptr || !cell->structure) {continue;}
      const Vec2 m{(gx + dx) * resolution_ + cell->mean_x, (gy + dy) * resolution_ + cell->mean_y};
      const double d = squaredNorm(p - m);
      if (d < best) {
        best = d;
        mean = m;
      }
    }
  }
  return std::isfinite(best);
}

std::size_t EvidenceGrid::structureCells() const
{
  return static_cast<std::size_t>(
    std::count_if(
      cells_.begin(), cells_.end(), [](const Cell & c) {
        return c.used && c.structure;
      }));
}

}  // namespace trayecto
