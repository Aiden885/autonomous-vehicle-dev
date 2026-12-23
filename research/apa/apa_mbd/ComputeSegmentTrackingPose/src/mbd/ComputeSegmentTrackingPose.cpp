#include "ComputeSegmentTrackingPose.hpp"
#include "ApaControlSteps.hpp"

namespace apa {

/**
 * @brief 执行段内投影、换向容差与终点停稳条件计算
 * @cn_name 计算段内目标
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void ComputeSegmentTrackingPose::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤计算当前段最近点、换向点与终点停车判据 */
  control::stepComputeSegmentTrackingPose(
      input.feedback, input.path, input.decisionContext, input.replayContext,
      input.maxSpeedNormal, input.recoverySpeed, input.lookaheadDistance,
      input.goalDistTolerance, input.goalYawTolerance, input.standstillThreshold,
      output.trackingContext);
}

} // namespace apa
