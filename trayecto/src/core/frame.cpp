// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/frame.hpp"

#include <cmath>

namespace trayecto
{

namespace
{
constexpr double kTwoPi = 6.28318530717958647693;
}

int Frame::rayTowards(Vec2 p) const
{
  if (size == 0 || angle_increment == 0.0) {return -1;}
  double offset = (std::atan2(p.y, p.x) - angle_min) / angle_increment;
  const double turn = kTwoPi / std::abs(angle_increment);
  offset = std::fmod(offset, turn);
  if (offset < -0.5) {offset += turn;}
  const auto ray = static_cast<int>(std::lround(offset));
  if (ray >= 0 && ray < size) {return ray;}
  return full_circle ? ((ray % size) + size) % size : -1;
}

int Frame::next(int ray, int step) const
{
  const int candidate = ray + step;
  if (candidate >= 0 && candidate < size) {return candidate;}
  return full_circle ? (candidate + size) % size : -1;
}

}  // namespace trayecto
