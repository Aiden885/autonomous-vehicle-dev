#pragma once

#include "ApaSupportTypes.hpp"
#include "ApaNativePlannerTypes.hpp"

namespace apa::planning {

/** @brief 候选路径接纳审核结果封装 */
struct CandidateAdmission {
  ParkingPathData path{};  ///< 规划结果路径点列
  Integer errorCode = 0;  ///< MBD 接纳检查错误码 (0: 无错误)
};

extern const Integer kLiveSceneUnavailable;
extern const Integer kNativeGeometry;
extern const Integer kNativeSearch;

/** @brief 将原生候选接纳检查结果映射为类型化错误码 */
Integer candidateError(const NativeParkingResult& result, Boolean valid);

enum class NativeParkingStage { Geometry, Search, ParkOut };

/// @brief 结合 MBD 世界坐标系接纳门控执行单支 1112 原生规划分支
NativeParkingResult runCandidateStage(const NativeParkingRequest& request,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    NativeParkingStage stage, const NativeParkingPrelude& resolved = {},
    const NativeParkingResult* geometryIncumbent = nullptr);

/// @brief 在采纳异步 Worker 规划结果前按当前场景复核世界坐标系路径
CandidateAdmission evaluateWorld(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment);

} // namespace apa::planning
