#include "CheckSafetyAndCommit.hpp"
#include "ApaControlSteps.hpp"

namespace apa {

/**
 * @brief 执行安全校验、指令仲裁与下一周期状态快照计算
 * @cn_name 安全校验提交
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void CheckSafetyAndCommit::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤完成安全判定、306 保护、指令仲裁及全部 17 项状态写回计算 */
  control::stepCheckSafetyAndCommit(
      input.feedback, input.path, input.environment, input.decisionContext,
      input.commitResetTaskState, input.replayContext, input.trackingContext,
      input.proposalContext, input.prevLateralIntegral, input.prevLastThrottleOutput,
      input.prevLastBrakeOutput, input.prevCachedInput, input.prevCachedOutput,
      input.commitStandstillThreshold, nullptr, output.result,
      output.nextCurrentTargetIndex, output.nextSegmentStartIndex,
      output.nextLastTimestamp, output.nextLateralIntegral,
      output.nextLastSteerOutput, output.nextLastThrottleOutput,
      output.nextLastBrakeOutput, output.nextClockInitialized,
      output.nextReplayInvalid, output.nextLiveSceneSeen,
      output.nextLastLiveSceneVersion, output.nextLastTypedNativeFrameId,
      output.nextCachedInput, output.nextCachedOutput,
      output.nextNativeLongitudinal, output.nextSegmentStallElapsed,
      output.nextSegmentStallTracking);
}

} // namespace apa
