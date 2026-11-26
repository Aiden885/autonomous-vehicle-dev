#pragma once

#include "ApaTypes.hpp"

namespace apa::recovery_support {

/** @brief World-frame recovery input snapshot detached from component Traits. */
struct RecoverySnapshot {
  DecisionContextData decisionContext{};  ///< Context from the current planning decision.
  VehicleFeedbackData feedback{};         ///< Same-frame world rear-axle feedback.
  ParkingTaskData task{};                 ///< Active world-frame parking request.
  EnvironmentObstacleData environment{};  ///< Same-frame scene plus static map constraints.
};

/** @brief Recovery planner tuning bounds detached from component Traits. */
struct RecoveryParams {
  Real prefixLength = 0.8;                ///< 前缀最大脱困行程 (m)
  Real recoverySpeed = 0.15;              ///< 恢复前缀最高限速 (m/s)
  Real maxRecoveryTimeout = 15.0;         ///< 恢复最大允许耗时 (s)
};

/** @brief Plans a typed recovery prefix or full continuation route. */
Integer planRecovery(const RecoverySnapshot& snapshot, const RecoveryParams& params,
    ParkingPathData& path);

/** @brief Rechecks an admitted recovery route against the latest frame and scene. */
Boolean revalidateRecovery(const RecoverySnapshot& frozen,
    const VehicleFeedbackData& latestFeedback,
    const EnvironmentObstacleData& latestEnvironment,
    const RecoveryParams& params, const ParkingPathData& path);

} // namespace apa::recovery_support
