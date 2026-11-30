#pragma once

#include "ApaSystem.hpp"

namespace apa::system_detail {

/** @brief Synchronizes per-instance worker lifecycle with external State/Param resets or updates. */
void syncPlanningSession(const ApaSystem* owner, const ApaSystemTraits::Param& param,
    ApaSystemTraits::State& state, ApaSystemTraits::Sub& sub);

/** @brief Records the latest committed ApaSystem state snapshot for subsequent reset detection. */
void recordPlanningSession(const ApaSystem* owner, const ApaSystemTraits::State& state);

/** @brief Cancels any active asynchronous planning worker owned by this ApaSystem instance. */
void cancelPlanningWorker(const ApaSystem* owner);

/** @brief Advances or starts the asynchronous planning worker and records completion/errors. */
void advancePlanningWorker(const ApaSystem* owner, Real timeoutSec,
    const ApaPlanning::Input& input, ParkingPathData& lastPlannedPath, Boolean& hasNewPlan);

/** @brief Revalidates completed worker recovery or regular routes against the latest frame. */
void verifyWorkerPlan(const ApaSystem* owner, const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    const ClearanceRecoveryPlan::Param& recoveryParam, EvaluateCandidates& evaluator,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan);

} // namespace apa::system_detail
