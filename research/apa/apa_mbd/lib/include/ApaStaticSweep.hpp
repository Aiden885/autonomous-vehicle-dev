#pragma once

#include "ApaTypes.hpp"
#include <algorithm>
#include <cmath>

namespace apa::staticSweep {

struct Pose { Real x; Real y; Real yaw; };
struct Point { Real x; Real y; };

// Conservative rear-axle rectangle from the 1112 vehicle profile.
struct Footprint {
  Real front = 3.65801;
  Real rear = 0.85551;
  Real halfWidth = 2.00681 / 2.0;
  Real margin = 0.15;
};

inline Boolean validCoordinate(Real value) {
  return std::isfinite(value) && std::abs(value) <= 1.0e6;
}

inline Boolean validScene(const EnvironmentObstacleData& env) {
  Boolean valid = env.environmentValid && env.boundaryLineCount >= 0 &&
      env.boundaryLineCount <= 64 && env.obstaclePointCount >= 0 && env.obstaclePointCount <= 128;
  for (Integer i = 0; valid && i < env.boundaryLineCount; ++i) {
    valid = validCoordinate(env.lineStartX[i]) && validCoordinate(env.lineStartY[i]) &&
        validCoordinate(env.lineEndX[i]) && validCoordinate(env.lineEndY[i]);
  }
  for (Integer i = 0; valid && i < env.obstaclePointCount; ++i) {
    valid = validCoordinate(env.pointX[i]) && validCoordinate(env.pointY[i]);
  }
  return valid;
}

inline Boolean validPose(const Pose& p) {
  return validCoordinate(p.x) && validCoordinate(p.y) && std::isfinite(p.yaw) &&
      std::abs(p.yaw) <= 2.0 * 3.141592653589793;
}

inline Point localPoint(const Pose& p, Real cosYaw, Real sinYaw, Real x, Real y) {
  const Real dx = x - p.x;
  const Real dy = y - p.y;
  return {cosYaw * dx + sinYaw * dy, -sinYaw * dx + cosYaw * dy};
}

inline Boolean clipAxis(Real origin, Real delta, Real lower, Real upper, Real& lo, Real& hi) {
  if (delta == 0.0) return origin >= lower && origin <= upper;
  const Real a = (lower - origin) / delta;
  const Real b = (upper - origin) / delta;
  lo = std::max(lo, std::min(a, b));
  hi = std::min(hi, std::max(a, b));
  return lo <= hi;
}

inline Real poseClearance(const EnvironmentObstacleData& env, const Pose& p, const Footprint& f) {
  const Real front = f.front + f.margin;
  const Real rear = f.rear + f.margin;
  const Real halfWidth = f.halfWidth + f.margin;
  const Real c = std::cos(p.yaw);
  const Real s = std::sin(p.yaw);
  Real gap = 999.0;
  for (Integer i = 0; i < env.boundaryLineCount; ++i) {
    const Point a = localPoint(p, c, s, env.lineStartX[i], env.lineStartY[i]);
    const Point b = localPoint(p, c, s, env.lineEndX[i], env.lineEndY[i]);
    Real lo = 0.0;
    Real hi = 1.0;
    if (clipAxis(a.x, b.x - a.x, -rear, front, lo, hi) &&
        clipAxis(a.y, b.y - a.y, -halfWidth, halfWidth, lo, hi)) return 0.0;
  }
  for (Integer i = 0; i < env.obstaclePointCount; ++i) {
    const Point a = localPoint(p, c, s, env.pointX[i], env.pointY[i]);
    const Real dx = std::max({0.0, a.x - front, -rear - a.x});
    const Real dy = std::max(0.0, std::abs(a.y) - halfWidth);
    gap = std::min(gap, std::hypot(dx, dy));
  }
  return gap;
}

inline Pose pathPose(const ParkingPathData& path, Integer i) {
  return {path.pointX[i], path.pointY[i], path.pointYaw[i]};
}

inline Real pathClearance(const EnvironmentObstacleData& scene, const ParkingPathData& path,
                          Integer first, const Footprint& f) {
  const Integer count = path.pointCount;
  if (!validScene(scene) || first < 0 || count <= first || count > 100) return 0.0;
  Pose prev = pathPose(path, first);
  if (!validPose(prev)) return 0.0;
  // Inflation by one sample spacing also covers occupancy between sampled poses.
  const Real step = 0.05;
  const Footprint conservative{f.front, f.rear, f.halfWidth, f.margin + step};
  Real gap = poseClearance(scene, prev, conservative);
  const Real corner = std::hypot(std::max(f.front, f.rear) + f.margin, f.halfWidth + f.margin);
  for (Integer i = first + 1; gap > 0.0 && i < count; ++i) {
    const Pose next = pathPose(path, i);
    if (!validPose(next)) return 0.0;
    const Real dx = next.x - prev.x;
    const Real dy = next.y - prev.y;
    const Real yawDelta = std::remainder(next.yaw - prev.yaw, 2.0 * 3.141592653589793);
    const Real travel = std::hypot(dx, dy) + corner * std::abs(yawDelta);
    if (travel > 100.0) return 0.0;
    const Integer samples = std::max(1, static_cast<Integer>(std::ceil(travel / step)));
    for (Integer j = 1; gap > 0.0 && j <= samples; ++j) {
      const Real ratio = static_cast<Real>(j) / samples;
      const Pose p{prev.x + dx * ratio, prev.y + dy * ratio, prev.yaw + yawDelta * ratio};
      gap = std::min(gap, poseClearance(scene, p, conservative));
    }
    prev = next;
  }
  return gap;
}

} // namespace apa::staticSweep
