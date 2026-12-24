#include <ApaStaticSweep.hpp>
#include <algorithm>
#include <array>
#include <cmath>

namespace apa::staticSweep {
namespace {

constexpr Real kTwoPi = 2.0 * 3.141592653589793;
constexpr Real kEps = 1.0e-12;
constexpr Real kLen2Eps = 1.0e-24;
// 与 native1112 apa_vehicle_profile.json / apaGeoBuildVehicleOctagon 同源的倒角尺寸 (m)。
constexpr Real kFrontChamferLon = 0.38;
constexpr Real kFrontChamferLat = 0.24;
constexpr Real kRearChamferLon = 0.24;
constexpr Real kRearChamferLat = 0.22;
constexpr Real kSweepChunkTravel = 0.5;
constexpr Real kSweepMinHalfBound = 2.0e-5;
constexpr Integer kSweepMaxDepth = 15;
constexpr Integer kSweepChunkEvalBudget = 4096;

using Octagon = std::array<Point, 8>;

Octagon buildLocalOctagon(const Footprint& f) {
  const Real front = std::max(0.0, f.front);
  const Real rear = std::max(0.0, f.rear);
  const Real hw = std::max(0.0, f.halfWidth);
  const Real fLon = std::clamp(kFrontChamferLon, 0.0, front);
  const Real fLat = std::clamp(kFrontChamferLat, 0.0, std::max(0.0, hw - 1.0e-3));
  const Real rLon = std::clamp(kRearChamferLon, 0.0, rear);
  const Real rLat = std::clamp(kRearChamferLat, 0.0, std::max(0.0, hw - 1.0e-3));
  return {{
      {front - fLon, hw},
      {front, hw - fLat},
      {front, -hw + fLat},
      {front - fLon, -hw},
      {-rear + rLon, -hw},
      {-rear, -hw + rLat},
      {-rear, hw - rLat},
      {-rear + rLon, hw},
  }};
}

Real maxOctagonRadius(const Octagon& oct) {
  Real radius = 0.0;
  for (const Point& v : oct) {
    radius = std::max(radius, std::hypot(v.x, v.y));
  }
  return radius;
}

Real cross2D(Point a, Point b, Point c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

Boolean pointOnSegmentBox(Point a, Point b, Point p) {
  return p.x >= std::min(a.x, b.x) - kEps && p.x <= std::max(a.x, b.x) + kEps &&
      p.y >= std::min(a.y, b.y) - kEps && p.y <= std::max(a.y, b.y) + kEps;
}

Real pointSegmentDistance(Point p, Point a, Point b) {
  const Real dx = b.x - a.x;
  const Real dy = b.y - a.y;
  const Real l2 = dx * dx + dy * dy;
  if (l2 <= kLen2Eps) {
    return std::hypot(p.x - a.x, p.y - a.y);
  }
  const Real t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0);
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

Boolean segmentsIntersect(Point a, Point b, Point c, Point d) {
  const Real c1 = cross2D(a, b, c);
  const Real c2 = cross2D(a, b, d);
  const Real c3 = cross2D(c, d, a);
  const Real c4 = cross2D(c, d, b);
  if (((c1 > kEps && c2 < -kEps) || (c1 < -kEps && c2 > kEps)) &&
      ((c3 > kEps && c4 < -kEps) || (c3 < -kEps && c4 > kEps))) {
    return true;
  }
  if (std::abs(c1) <= kEps && pointOnSegmentBox(a, b, c)) return true;
  if (std::abs(c2) <= kEps && pointOnSegmentBox(a, b, d)) return true;
  if (std::abs(c3) <= kEps && pointOnSegmentBox(c, d, a)) return true;
  if (std::abs(c4) <= kEps && pointOnSegmentBox(c, d, b)) return true;
  return false;
}

Boolean pointInOctagon(Point p, const Octagon& oct) {
  for (std::size_t i = 0; i < oct.size(); ++i) {
    const Point a = oct[i];
    const Point b = oct[(i + 1) & 7U];
    const Real ex = b.x - a.x;
    const Real ey = b.y - a.y;
    if (ex * ex + ey * ey <= kLen2Eps) continue;
    if (cross2D(a, b, p) > kEps) return false;
  }
  return true;
}

Real pointOctagonDistance(Point p, const Octagon& oct) {
  if (pointInOctagon(p, oct)) return 0.0;
  Real gap = 999.0;
  for (std::size_t i = 0; i < oct.size(); ++i) {
    gap = std::min(gap, pointSegmentDistance(p, oct[i], oct[(i + 1) & 7U]));
  }
  return gap;
}

Real segmentOctagonDistance(Point s1, Point s2, const Octagon& oct) {
  if (pointInOctagon(s1, oct) || pointInOctagon(s2, oct)) return 0.0;
  Real gap = 999.0;
  for (std::size_t i = 0; i < oct.size(); ++i) {
    const Point a = oct[i];
    const Point b = oct[(i + 1) & 7U];
    if (segmentsIntersect(s1, s2, a, b)) return 0.0;
    gap = std::min(gap, pointSegmentDistance(s1, a, b));
    gap = std::min(gap, pointSegmentDistance(s2, a, b));
    gap = std::min(gap, pointSegmentDistance(a, s1, s2));
  }
  return gap;
}

Real rawPoseDistance(const EnvironmentObstacleData& env, const Pose& p, const Octagon& oct) {
  const Real c = std::cos(p.yaw);
  const Real s = std::sin(p.yaw);
  Real gap = 999.0;
  for (Integer i = 0; i < env.boundaryLineCount; ++i) {
    const Point a = localPoint(p, c, s, env.lineStartX[i], env.lineStartY[i]);
    const Point b = localPoint(p, c, s, env.lineEndX[i], env.lineEndY[i]);
    gap = std::min(gap, segmentOctagonDistance(a, b, oct));
    if (gap == 0.0) return 0.0;
  }
  for (Integer i = 0; i < env.obstaclePointCount; ++i) {
    const Point q = localPoint(p, c, s, env.pointX[i], env.pointY[i]);
    gap = std::min(gap, pointOctagonDistance(q, oct));
    if (gap == 0.0) return 0.0;
  }
  return gap;
}

Boolean verifySweptInterval(const EnvironmentObstacleData& scene, const Pose& prev,
    Real dx, Real dy, Real yawDelta, Real travel, const Octagon& oct, Real margin,
    Real t0, Real t1, Integer depth, Integer& evalBudget, Real& minRaw) {
  if (evalBudget <= 0) return false;
  --evalBudget;
  const Real tm = 0.5 * (t0 + t1);
  const Pose mid{prev.x + dx * tm, prev.y + dy * tm, prev.yaw + yawDelta * tm};
  const Real midRaw = rawPoseDistance(scene, mid, oct);
  if (midRaw <= margin) return false;
  const Real halfBound = 0.5 * (t1 - t0) * travel;
  if (midRaw > margin + halfBound) {
    minRaw = std::min(minRaw, midRaw - halfBound);
    return true;
  }
  if (halfBound <= kSweepMinHalfBound || depth >= kSweepMaxDepth) return false;
  return verifySweptInterval(scene, prev, dx, dy, yawDelta, travel, oct, margin, t0, tm,
             depth + 1, evalBudget, minRaw) &&
      verifySweptInterval(scene, prev, dx, dy, yawDelta, travel, oct, margin, tm, t1,
          depth + 1, evalBudget, minRaw);
}

} // namespace

Boolean validCoordinate(Real value) {
  return std::isfinite(value) && std::abs(value) <= 1.0e6;
}

Boolean validScene(const EnvironmentObstacleData& env) {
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

Boolean validPose(const Pose& p) {
  return validCoordinate(p.x) && validCoordinate(p.y) && std::isfinite(p.yaw) &&
      std::abs(p.yaw) <= kTwoPi;
}

Point localPoint(const Pose& p, Real cosYaw, Real sinYaw, Real x, Real y) {
  const Real dx = x - p.x;
  const Real dy = y - p.y;
  return {cosYaw * dx + sinYaw * dy, -sinYaw * dx + cosYaw * dy};
}

Boolean clipAxis(Real origin, Real delta, Real lower, Real upper, Real& lo, Real& hi) {
  if (delta == 0.0) return origin >= lower && origin <= upper;
  const Real a = (lower - origin) / delta;
  const Real b = (upper - origin) / delta;
  lo = std::max(lo, std::min(a, b));
  hi = std::min(hi, std::max(a, b));
  return lo <= hi;
}

Real poseClearance(const EnvironmentObstacleData& env, const Pose& p, const Footprint& f) {
  const Real margin = std::max(0.0, f.margin);
  if (env.boundaryLineCount == 0 && env.obstaclePointCount == 0) return 999.0;
  const Real raw = rawPoseDistance(env, p, buildLocalOctagon(f));
  return raw <= margin ? 0.0 : (raw - margin);
}

Pose pathPose(const ParkingPathData& path, Integer i) {
  return {path.pointX[i], path.pointY[i], path.pointYaw[i]};
}

Real pathClearance(const EnvironmentObstacleData& scene, const ParkingPathData& path,
                   Integer first, const Footprint& f) {
  const Integer count = path.pointCount;
  if (!validScene(scene) || first < 0 || count <= first || count > 100) return 0.0;
  Pose prev = pathPose(path, first);
  if (!validPose(prev)) return 0.0;
  const Octagon oct = buildLocalOctagon(f);
  const Real margin = std::max(0.0, f.margin);
  const Real cornerRadius = maxOctagonRadius(oct);
  const Boolean hasObstacles = scene.boundaryLineCount > 0 || scene.obstaclePointCount > 0;
  const Real firstRaw = hasObstacles ? rawPoseDistance(scene, prev, oct) : 999.0;
  if (firstRaw <= margin) return 0.0;
  Real minRaw = firstRaw;
  for (Integer i = first + 1; i < count; ++i) {
    const Pose next = pathPose(path, i);
    if (!validPose(next)) return 0.0;
    const Real dx = next.x - prev.x;
    const Real dy = next.y - prev.y;
    const Real yawDelta = std::remainder(next.yaw - prev.yaw, kTwoPi);
    const Real travel = std::hypot(dx, dy) + cornerRadius * std::abs(yawDelta);
    if (travel > 100.0) return 0.0;
    if (hasObstacles) {
      const Real nextRaw = rawPoseDistance(scene, next, oct);
      if (nextRaw <= margin) return 0.0;
      minRaw = std::min(minRaw, nextRaw);
      const Integer chunks = std::max<Integer>(
          1, static_cast<Integer>(std::ceil(travel / kSweepChunkTravel)));
      for (Integer c = 0; c < chunks; ++c) {
        const Real t0 = static_cast<Real>(c) / chunks;
        const Real t1 = static_cast<Real>(c + 1) / chunks;
        if (c > 0) {
          const Pose p0{prev.x + dx * t0, prev.y + dy * t0, prev.yaw + yawDelta * t0};
          const Real raw0 = rawPoseDistance(scene, p0, oct);
          if (raw0 <= margin) return 0.0;
          minRaw = std::min(minRaw, raw0);
        }
        Integer evalBudget = kSweepChunkEvalBudget;
        if (!verifySweptInterval(scene, prev, dx, dy, yawDelta, travel, oct, margin,
                t0, t1, 0, evalBudget, minRaw)) {
          return 0.0;
        }
      }
    }
    prev = next;
  }
  return hasObstacles ? std::max(0.0, minRaw - margin) : 999.0;
}

} // namespace apa::staticSweep
