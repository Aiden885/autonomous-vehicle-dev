#pragma once

#include "ApaSupportTypes.hpp"

namespace apa::system_detail {

/** @brief 判断两个有界 1112 执行反馈快照是否一致 */
Boolean sameNativeExecutionFeedback(const NativeExecutionFeedbackData& a,
    const NativeExecutionFeedbackData& b);

/** @brief 判断实时障碍物的有效顶点与速度是否一致，用于同帧重放校验 */
Boolean sameLiveObstacle(const LiveObstacle& a, const LiveObstacle& b);

/** @brief 判断实时动态场景有效载荷是否一致，忽略未占用条目及缺席场景 */
Boolean sameLiveScene(const LiveScene& a, const LiveScene& b);

/** @brief 判断两份泊车任务描述是否具有完全一致的几何与动作语义 */
Boolean sameTask(const ParkingTaskData& a, const ParkingTaskData& b);

/** @brief 判断两帧车辆底盘反馈是否包含完全一致的有效载荷字段 */
Boolean sameFeedback(const VehicleFeedbackData& a, const VehicleFeedbackData& b);

/** @brief 判断两帧感知环境快照是否包含完全一致的障碍物与边界线数据 */
Boolean sameScene(const EnvironmentObstacleData& a, const EnvironmentObstacleData& b);

/** @brief 核验车辆处于停稳状态且当前位姿与规划轨迹首点对齐 */
Boolean atPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback);

/** @brief 校验实时数据流单调性、任务不可变性及同帧重放输入一致性 */
Integer checkInputFrameConsistency(Boolean valValid, Integer valErrorCode,
    const ParkingTaskData& inputTask, const ParkingTaskData& activeTask,
    const VehicleFeedbackData& inputFeedback, const VehicleFeedbackData& lastFeedback,
    const EnvironmentObstacleData& inputScene, const EnvironmentObstacleData& lastScene,
    Boolean hasFrame, Boolean repeated, Boolean nativeStreamContinues);

/** @brief 在输入故障锁存时填充安全全制动诊断报告与执行器急停指令 */
void buildLatchedFaultOutput(const VehicleFeedbackData& rawFeedback,
    const VehicleFeedbackData& validatedFeedback, Boolean valValid, Boolean repeated,
    Boolean hasFrame, Integer lastGear, Integer latchedError,
    PublishReportData& report, ActuatorCommand& actuatorCmd);

} // namespace apa::system_detail
