#pragma once

#include "ApaNativePlanningTypes.hpp"

namespace apa::recovery_support {

using RecoverySnapshot = RecoveryPlanningSnapshot;

/** @brief 与组件 Traits 解耦的恢复规划器参数边界 */
struct RecoveryParams {
  Real prefixLength = 0.8;                ///< 前缀最大脱困行程 (m)
  Real recoverySpeed = 0.15;              ///< 恢复前缀最高限速 (m/s)
  Real maxRecoveryTimeout = 15.0;         ///< 恢复最大允许耗时 (s)
};

/** @brief 检查恢复的长度、速度及超时标定边界 */
Boolean validRecoveryParams(const RecoveryParams& params);

/** @brief 检查事务、停止确认、同帧场景视图与剩余时间，不运行规划 */
Integer checkRecoveryEligibility(const RecoverySnapshot& snapshot, Real maxRecoveryTimeout);

/** @brief 在同帧快照内运行原生恢复并复制采样，不装配组件输出 */
Integer planRecoverySamples(const RecoverySnapshot& snapshot, const RecoveryParams& params,
    NativeRecoveryTrajectory& result);

/** @brief 装配已获准的世界坐标采样，仅对恢复前缀施加限速 */
ParkingPathData assembleRecoveryPath(const NativeRecoveryTrajectory& result, const ParkingTaskData& task,
    Real prefixLength, Real recoverySpeed);

/** @brief 规划类型化恢复前缀或完整续接世界坐标轨迹 */
Integer planRecovery(const RecoverySnapshot& snapshot, const RecoveryParams& params,
    ParkingPathData& path);

/** @brief 按最新物理帧与环境场景复核已规划的恢复路径 */
Boolean revalidateRecovery(const RecoverySnapshot& frozen,
    const VehicleFeedbackData& latestFeedback,
    const EnvironmentObstacleData& latestEnvironment,
    const RecoveryParams& params, const ParkingPathData& path);

} // namespace apa::recovery_support
