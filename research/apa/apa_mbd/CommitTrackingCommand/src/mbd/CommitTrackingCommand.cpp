#include "CommitTrackingCommand.hpp"

namespace apa {

/**
 * @brief 执行挡位踏板指令仲裁与下一周期状态快照提交
 * @cn_name 仲裁状态提交
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void CommitTrackingCommand::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤完成指令仲裁与全部 17 项状态写回计算 */
  control::stepCommitTrackingCommand(
      input.feedback, input.path, input.environment, input.decisionContext,
      input.commitResetTaskState, input.replayContext, input.trackingContext,
      input.proposalContext, input.safetyContext, input.prevLateralIntegral,
      input.prevLastThrottleOutput, input.prevLastBrakeOutput,
      input.prevCachedInput, input.prevCachedOutput, output.result,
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
