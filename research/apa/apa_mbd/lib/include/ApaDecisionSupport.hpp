#pragma once

#include "ApaTypes.hpp"

namespace apa::decision_detail {

/** @brief Checks Euclidean XY and wrapped yaw proximity against vehicle feedback. */
Boolean closeTo(Real x, Real y, Real yaw, const VehicleFeedbackData& feedback,
    Real positionTolerance, Real yawTolerance);

/** @brief Checks whether a planned path satisfies admission structural preconditions. */
Boolean validPlan(const ParkingPathData& path);

/** @brief Checks whether a valid planned path starts close to the current vehicle pose. */
Boolean matchesPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback);

/** @brief Verifies a native recovery standstill confirmation for an active transaction. */
Boolean confirmsRecoveryStop(const VehicleFeedbackData& feedback, std::uint64_t recoveryId,
    std::uint64_t recoveryRequestFrame, Real dwell);

/** @brief Initializes a native stopped-recovery transaction or latches an overflow fault. */
void beginNativeStop(const VehicleFeedbackData& feedback, Integer& currentState,
    Integer& latchedError, std::uint64_t& recoveryId, std::uint64_t& recoveryRequestFrame,
    Real& nextRecoveryAttempt, Integer& failedRecoveryAttempts);

} // namespace apa::decision_detail
