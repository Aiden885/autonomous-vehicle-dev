#pragma once

#include "ApaTypes.hpp"

namespace apa::input_detail {

/** @brief 校验与 1112 ValidateApaRequest 共享的车位及任务字段 */
Boolean validSlotGeometry(const ParkingTaskData& task);

/** @brief 校验与 1112 ValidateApaFeedback 对齐的障碍物轮廓顶点与速度字段 */
Boolean validLiveObstacle(const EnvironmentObstacleData::LiveObstacle& obstacle);

/** @brief 校验声明启用的实时动态场景快照（不伪造缺失帧号） */
Boolean validLiveScene(const EnvironmentObstacleData::LiveScene& scene);

/** @brief 在分发执行前拦截格式错误或跨帧混用的 1112 输入样本 */
Boolean validNativeFrame(const VehicleFeedbackData& feedback,
    const EnvironmentObstacleData::LiveScene& scene);

/** @brief 校验受结构容量上限约束的虚拟边界线坐标 */
Boolean validVirtualLines(const EnvironmentObstacleData& scene);

} // namespace apa::input_detail
