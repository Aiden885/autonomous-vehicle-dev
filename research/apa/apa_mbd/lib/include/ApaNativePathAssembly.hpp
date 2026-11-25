#pragma once
#include "ApaNativeCandidate.hpp"
#include "ApaStaticSweep.hpp"
#include <cmath>

namespace apa::planning {
namespace pathAssembly {
inline const Real kTwoPi = 6.283185307179586;
inline const Real kParkingSpeed = 0.5;
}

inline ParkingPathData assembleNativePath(const NativeParkingSamples& candidate, const ParkingTaskData& task) {
  ParkingPathData path{};
  const Integer count = candidate.count;
  Boolean valid = count >= 2 && count <= static_cast<Integer>(std::tuple_size_v<decltype(candidate.x)>);
  if (valid) {
    path.pointCount = count;
    path.pathType = task.parkingAction == 2 ? 5 : task.targetSlotKind;
    Integer previousGear = 0;
    for (Integer i = 0; valid && i < count; ++i) {
      const Real odo = candidate.odo[i];
      path.signedIntervalDistance[i] = odo;
      path.pointX[i] = candidate.x[i];
      path.pointY[i] = candidate.y[i];
      path.pointYaw[i] = candidate.yaw[i];
      valid = staticSweep::validPose({path.pointX[i], path.pointY[i], path.pointYaw[i]}) &&
          std::isfinite(odo);
      if (valid && i + 1 < count) {
        const Real deltaYaw = std::remainder(candidate.yaw[i + 1] - path.pointYaw[i], pathAssembly::kTwoPi);
        if (std::abs(odo) > 1.0e-6) {
          const Integer gear = odo > 0.0 ? 1 : 2;
          path.gear[i] = gear;
          path.segmentCount += gear != previousGear ? 1 : 0;
          previousGear = gear;
          path.totalLength += std::abs(odo);
          path.curvature[i] = deltaYaw / odo;
        } else {
          valid = std::hypot(candidate.x[i + 1] - path.pointX[i],
                             candidate.y[i + 1] - path.pointY[i]) <= 1.0e-4 &&
                  std::abs(deltaYaw) <= 1.0e-4;
        }
        path.targetSpeed[i] = pathAssembly::kParkingSpeed;
      }
    }
    // The terminal sample has no outgoing interval, but the controller needs its gear.
    path.gear[count - 1] = previousGear;
    for (Integer i = count - 2; i >= 0; --i) {
      if (path.gear[i] == 0) {
        path.gear[i] = path.gear[i + 1];
      }
    }
    path.planOk = valid && previousGear != 0;
  }
  return path;
}

} // namespace apa::planning
