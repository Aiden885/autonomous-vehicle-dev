#include <ApaDecisionSupport.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace apa::decision_detail {

Boolean closeTo(Real x, Real y, Real yaw, const VehicleFeedbackData& feedback,
                Real positionTolerance, Real yawTolerance) {
  const Real angle = std::remainder(yaw - feedback.vehicleYaw, 2.0 * 3.141592653589793);
  return std::hypot(x - feedback.vehicleX, y - feedback.vehicleY) <= positionTolerance &&
      std::abs(angle) <= yawTolerance;
}

Boolean validPlan(const ParkingPathData& path) {
  return path.planOk && !path.candidateRejected && path.pointCount > 1 &&
      path.pointCount <= static_cast<Integer>(path.pointX.size());
}

Boolean matchesPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback) {
  return validPlan(path) && closeTo(path.pointX[0], path.pointY[0], path.pointYaw[0],
      feedback, 0.1, 0.05);
}

Boolean madeRecoveryProgress(const ParkingPathData& path, const VehicleFeedbackData& feedback) {
  // An incomplete pose cannot establish progress or reset the stall budget.
  Boolean progressed = false;
  if (std::isfinite(feedback.vehicleX) && std::isfinite(feedback.vehicleY) &&
      std::isfinite(feedback.vehicleYaw) && std::isfinite(path.pointX[0]) &&
      std::isfinite(path.pointY[0]) && std::isfinite(path.pointYaw[0])) {
    const Real dx = feedback.vehicleX - path.pointX[0];
    const Real dy = feedback.vehicleY - path.pointY[0];
    const Real dyaw = feedback.vehicleYaw - path.pointYaw[0];
    progressed = std::isfinite(dx) && std::isfinite(dy) && std::isfinite(dyaw) &&
        (std::hypot(dx, dy) >= 0.20 || std::abs(std::remainder(dyaw, 2.0 * 3.141592653589793)) >= 0.10);
  }
  return progressed;
}

Boolean confirmsRecoveryStop(const VehicleFeedbackData& feedback, std::uint64_t recoveryId,
    std::uint64_t recoveryRequestFrame, Real dwell) {
  const auto& native = feedback.native;
  return native.present && recoveryId != 0 && native.recoveryId == recoveryId &&
      native.frameId > recoveryRequestFrame && native.stopConfirmed &&
      native.stopEventId != 0 &&
      std::isfinite(native.stopStandstillDuration) && native.stopStandstillDuration >= dwell &&
      std::isfinite(native.motionSpeed) && native.motionSpeed >= 0.0 && native.motionSpeed <= 0.02;
}

void beginNativeStop(const VehicleFeedbackData& feedback, Integer& currentState,
    Integer& latchedError, std::uint64_t& recoveryId, std::uint64_t& recoveryRequestFrame,
    Real& nextRecoveryAttempt, Integer& failedRecoveryAttempts) {
  const auto lastId = std::max(recoveryId, feedback.native.recoveryId);
  if (lastId == std::numeric_limits<std::uint64_t>::max()) {
    currentState = 5;
    latchedError = 201;
  } else {
    currentState = 3;
    recoveryId = lastId + 1;
    recoveryRequestFrame = feedback.native.frameId;
    nextRecoveryAttempt = feedback.timestamp;
    failedRecoveryAttempts = 0;
  }
}

} // namespace apa::decision_detail
