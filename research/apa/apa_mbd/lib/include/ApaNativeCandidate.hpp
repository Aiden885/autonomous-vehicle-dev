#pragma once

#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"

namespace apa {

class BuildPlanResult;
class EvaluateCandidates;

namespace planning {

struct CandidateAdmission {
  ParkingPathData path{};  ///< 规划结果路径点列
  Integer errorCode = 0;  ///< MBD 接纳检查错误码 (0: 无错误)
};

extern const Integer kLiveSceneUnavailable;
extern const Integer kNativeGeometry;
extern const Integer kNativeSearch;

/** @brief Maps a native candidate admission outcome to a typed error code. */
Integer candidateError(const NativeParkingResult& result, Boolean valid);

enum class NativeParkingStage { Geometry, Search, ParkOut };

/// @brief Run a single 1112 branch using the MBD world-coordinate admission gate.
NativeParkingResult runCandidateStage(const NativeParkingRequest& request,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    NativeParkingStage stage, const NativeParkingPrelude& resolved = {});

/// @brief Transform the candidate into world coordinates and check it before publication.
CandidateAdmission evaluateLocal(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    BuildPlanResult& builder, EvaluateCandidates& evaluator);

/// @brief Recheck a world-frame path against the current scene before accepting a worker result.
CandidateAdmission evaluateWorld(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    EvaluateCandidates& evaluator);

} // namespace planning
} // namespace apa
