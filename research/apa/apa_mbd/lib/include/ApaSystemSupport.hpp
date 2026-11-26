#pragma once

#include "ApaTypes.hpp"

namespace apa::system_detail {

/** @brief Checks whether two parking tasks describe identical geometry and action. */
Boolean sameTask(const ParkingTaskData& a, const ParkingTaskData& b);

/** @brief Checks whether two vehicle feedback frames have identical payload fields. */
Boolean sameFeedback(const VehicleFeedbackData& a, const VehicleFeedbackData& b);

/** @brief Checks whether two environment snapshots have identical obstacles and lines. */
Boolean sameScene(const EnvironmentObstacleData& a, const EnvironmentObstacleData& b);

/** @brief Verifies standstill and pose alignment at the first point of a planned path. */
Boolean atPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback);

/** @brief Validates live stream monotonicity, task immutability, and same-frame replay consistency. */
Integer checkInputFrameConsistency(Boolean valValid, Integer valErrorCode,
    const ParkingTaskData& inputTask, const ParkingTaskData& activeTask,
    const VehicleFeedbackData& inputFeedback, const VehicleFeedbackData& lastFeedback,
    const EnvironmentObstacleData& inputScene, const EnvironmentObstacleData& lastScene,
    Boolean hasFrame, Boolean repeated, Boolean nativeStreamContinues);

/** @brief Populates safe full-brake fault report and actuator outputs when an input error is latched. */
void buildLatchedFaultOutput(const VehicleFeedbackData& rawFeedback,
    const VehicleFeedbackData& validatedFeedback, Boolean valValid, Boolean repeated,
    Boolean hasFrame, Integer lastGear, Integer latchedError,
    PublishReportData& report, ActuatorCommand& actuatorCmd);

} // namespace apa::system_detail
