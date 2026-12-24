#pragma once

#include "ApaSupportTypes.hpp"

namespace apa::decision_detail {

/** @brief 校验车辆当前位姿与目标位置（欧氏距离）及航向（折叠角度）的接近程度 */
Boolean closeTo(Real x, Real y, Real yaw, const VehicleFeedbackData& feedback,
    Real positionTolerance, Real yawTolerance);

/** @brief 检查待接纳规划路径是否满足基础结构前置条件 */
Boolean validPlan(const ParkingPathData& path);

/** @brief 检查有效规划路径起点是否与当前车辆位置航向匹配 */
Boolean matchesPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback);

/** @brief 从本次接纳路径起点计算恢复进展，位置或航向达到门限即算有效 */
Boolean madeRecoveryProgress(const ParkingPathData& path, const VehicleFeedbackData& feedback);

/** @brief 核验当前活跃恢复事务是否已收到对应的原生停稳确认 */
Boolean confirmsRecoveryStop(const VehicleFeedbackData& feedback, std::uint64_t recoveryId,
    std::uint64_t recoveryRequestFrame, Real dwell);

/** @brief 初始化一次原生停稳恢复事务或锁存溢出故障 */
void beginNativeStop(const VehicleFeedbackData& feedback, Integer& currentState,
    Integer& latchedError, std::uint64_t& recoveryId, std::uint64_t& recoveryRequestFrame,
    Real& nextRecoveryAttempt, Integer& failedRecoveryAttempts);

} // namespace apa::decision_detail
