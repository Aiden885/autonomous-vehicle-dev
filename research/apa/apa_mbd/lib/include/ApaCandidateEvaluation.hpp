#pragma once

#include "ApaSupportTypes.hpp"

namespace apa::candidate_eval {

/** @brief 在使能与上游错误码门控下将局部轨迹转换至世界坐标系 */
void transformPathToWorld(const ParkingPathData& localPath, const ParkingTaskData& task,
    Integer upstreamErrorCode, Boolean enabled, ParkingPathData& finalPath,
    Boolean& resultValid, Integer& outErrorCode);

/** @brief 核验候选路径点数与分段数结构合法性 */
void checkPathStructure(const ParkingPathData& candidatePath, Boolean enabled,
    Integer maxAllowedSegments, Integer minRequiredPoints,
    Boolean& structureValid, Integer& structureErrorCode);

/** @brief 沿候选轨迹保守计算最小静态扫掠安全净距并判定碰撞 */
void checkCandidateSweep(const ParkingPathData& candidatePath,
    const EnvironmentObstacleData& environment, Boolean enabled,
    Real vehicleLength, Real vehicleWidth, Real safeClearanceThreshold, Real rearOverhang,
    Boolean& isSweepCollisionFree, Real& minObstacleDistance, Integer& sweepErrorCode);

/** @brief 计算候选路径多目标综合代价并汇总安全门控结果 */
void compareCandidateQuality(const ParkingPathData& candidatePath, Real minObstacleDistance,
    Integer prerequisiteError, Boolean enabled,
    Real lengthWeight, Real segmentWeight, Real clearanceWeight,
    Real& evaluatedCost, Boolean& accepted, ParkingPathData& evaluatedPath, Integer& errorCode);

/** @brief 使用默认行为将局部候选轨迹转换至世界坐标系 */
void transformLocalPathDefault(const ParkingPathData& localPath, const ParkingTaskData& task,
    ParkingPathData& finalPath, Boolean& resultValid);

/** @brief 使用默认参数执行世界坐标系候选路径结构、扫掠与代价门控评估 */
void evaluateWorldPathDefault(const ParkingPathData& candidatePath,
    const EnvironmentObstacleData& environment,
    ParkingPathData& evaluatedPath, Boolean& passedSafetyGate, Integer& errorCode);

} // namespace apa::candidate_eval
