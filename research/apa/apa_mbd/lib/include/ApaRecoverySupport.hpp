#pragma once

#include "ApaTypes.hpp"

namespace apa::recovery_support {

/** @brief 与组件 Traits 解耦的世界坐标系恢复规划输入快照 */
struct RecoverySnapshot {
  DecisionContextData decisionContext{};  ///< 当前决策模块输出的状态机上下文
  VehicleFeedbackData feedback{};         ///< 同帧世界坐标系后轴车辆反馈
  ParkingTaskData task{};                 ///< 当前生效的世界坐标系泊车任务请求
  EnvironmentObstacleData environment{};  ///< 同帧动态场景与静态地图约束
};

/** @brief 与组件 Traits 解耦的恢复规划器参数边界 */
struct RecoveryParams {
  Real prefixLength = 0.8;                ///< 前缀最大脱困行程 (m)
  Real recoverySpeed = 0.15;              ///< 恢复前缀最高限速 (m/s)
  Real maxRecoveryTimeout = 15.0;         ///< 恢复最大允许耗时 (s)
};

/** @brief 规划类型化恢复前缀或完整续接世界坐标轨迹 */
Integer planRecovery(const RecoverySnapshot& snapshot, const RecoveryParams& params,
    ParkingPathData& path);

/** @brief 按最新物理帧与环境场景复核已规划的恢复路径 */
Boolean revalidateRecovery(const RecoverySnapshot& frozen,
    const VehicleFeedbackData& latestFeedback,
    const EnvironmentObstacleData& latestEnvironment,
    const RecoveryParams& params, const ParkingPathData& path);

} // namespace apa::recovery_support
