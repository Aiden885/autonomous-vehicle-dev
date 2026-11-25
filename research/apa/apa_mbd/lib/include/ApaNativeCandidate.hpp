#pragma once

#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"

namespace apa {

class BuildPlanResult;
class EvaluateCandidates;

namespace planning {

struct CandidateAdmission {
  ParkingPathData path{};
  Integer errorCode = 0;
};

inline const Integer kLiveSceneUnavailable = 64;
inline const Integer kNativeGeometry = 1;
inline const Integer kNativeSearch = 2;

inline Integer candidateError(const NativeParkingResult& result, Boolean valid) {
  return valid ? 0 : result.invalidSlot ? 11 : result.gateFault != 0 ? result.gateFault :
      result.collision ? 61 : 42;
}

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
