#pragma once

#include "ApaPlanningWorker.hpp"
#include "ClearanceRecoveryPlan.hpp"
#include "EvaluateCandidates.hpp"

namespace apa::system_detail {

/** @brief Advances or starts the asynchronous planning worker and records completion/errors. */
void advancePlanningWorker(planning::Worker& planner, Real timeoutSec,
    const ApaPlanning::Input& input, ParkingPathData& lastPlannedPath, Boolean& hasNewPlan);

/** @brief Revalidates completed worker recovery or regular routes against the latest frame. */
void verifyWorkerPlan(const planning::Worker& planner, const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    const ClearanceRecoveryPlan::Param& recoveryParam, EvaluateCandidates& evaluator,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan);

} // namespace apa::system_detail
