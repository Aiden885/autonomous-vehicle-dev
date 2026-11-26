#pragma once

#include "ApaTypes.hpp"

namespace apa::staticSweep {

struct Pose {
  Real x;  ///< 后轴中心 X (m)
  Real y;  ///< 后轴中心 Y (m)
  Real yaw;  ///< 车身航向 (rad)
};
struct Point {
  Real x;  ///< 平面点 X (m)
  Real y;  ///< 平面点 Y (m)
};

// Conservative rear-axle rectangle from the 1112 vehicle profile.
struct Footprint {
  Real front = 3.65801;  ///< 后轴中心到车身前缘的距离 (m)
  Real rear = 0.85551;  ///< 后轴中心到车身后缘的距离 (m)
  Real halfWidth = 2.00681 / 2.0;  ///< 车身半宽 (m)
  Real margin = 0.15;  ///< 车身扫掠的附加安全裕量 (m)
};

/** @brief Checks finite coordinates within [-1e6, 1e6]. */
Boolean validCoordinate(Real value);

/** @brief Validates boundary line and point counts and coordinates. */
Boolean validScene(const EnvironmentObstacleData& env);

/** @brief Validates pose coordinates and bounded yaw. */
Boolean validPose(const Pose& p);

/** @brief Transforms world (x, y) into the local frame of pose p. */
Point localPoint(const Pose& p, Real cosYaw, Real sinYaw, Real x, Real y);

/** @brief Clips a 1D segment interval [lo, hi] against [lower, upper]. */
Boolean clipAxis(Real origin, Real delta, Real lower, Real upper, Real& lo, Real& hi);

/** @brief Computes minimum point clearance or zero on boundary line collision. */
Real poseClearance(const EnvironmentObstacleData& env, const Pose& p, const Footprint& f);

/** @brief Extracts pose i from a ParkingPathData trajectory. */
Pose pathPose(const ParkingPathData& path, Integer i);

/** @brief Computes conservative minimum static sweep clearance along a path. */
Real pathClearance(const EnvironmentObstacleData& scene, const ParkingPathData& path,
    Integer first, const Footprint& f);

} // namespace apa::staticSweep
