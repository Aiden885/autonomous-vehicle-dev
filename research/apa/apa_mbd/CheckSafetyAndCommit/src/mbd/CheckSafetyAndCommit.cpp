#include "CheckSafetyAndCommit.hpp"

namespace apa {

/**
 * @brief 执行安全校验、指令仲裁与下一周期状态快照计算
 * @cn_name 安全校验提交
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void CheckSafetyAndCommit::run(const Input& input, Output& output) {
  /** @brief 执行安全扫掠、超速锁存与 306 停滞评估 */
  EvaluateSafetyAndStallGuardTraits::Input evalSafety_in;
  evalSafety_in.feedback = input.feedback;
  evalSafety_in.path = input.path;
  evalSafety_in.environment = input.environment;
  evalSafety_in.replayContext = input.replayContext;
  evalSafety_in.trackingContext = input.trackingContext;
  evalSafety_in.proposalContext = input.proposalContext;
  evalSafety_in.commitStandstillThreshold = input.commitStandstillThreshold;
  EvaluateSafetyAndStallGuardTraits::Output evalSafety_out;
  sub_.evalSafety.run(evalSafety_in, evalSafety_out);

  /** @brief 根据安全评估结果仲裁指令并产出全部 17 项状态写回快照 */
  CommitTrackingCommandTraits::Input commitCommand_in;
  commitCommand_in.feedback = input.feedback;
  commitCommand_in.path = input.path;
  commitCommand_in.environment = input.environment;
  commitCommand_in.decisionContext = input.decisionContext;
  commitCommand_in.commitResetTaskState = input.commitResetTaskState;
  commitCommand_in.replayContext = input.replayContext;
  commitCommand_in.trackingContext = input.trackingContext;
  commitCommand_in.proposalContext = input.proposalContext;
  commitCommand_in.safetyContext = evalSafety_out.safetyContext;
  commitCommand_in.prevLateralIntegral = input.prevLateralIntegral;
  commitCommand_in.prevLastThrottleOutput = input.prevLastThrottleOutput;
  commitCommand_in.prevLastBrakeOutput = input.prevLastBrakeOutput;
  commitCommand_in.prevCachedInput = input.prevCachedInput;
  commitCommand_in.prevCachedOutput = input.prevCachedOutput;
  CommitTrackingCommandTraits::Output commitCommand_out;
  sub_.commitCommand.run(commitCommand_in, commitCommand_out);

  output.result = commitCommand_out.result;
  output.nextCurrentTargetIndex = commitCommand_out.nextCurrentTargetIndex;
  output.nextSegmentStartIndex = commitCommand_out.nextSegmentStartIndex;
  output.nextLastTimestamp = commitCommand_out.nextLastTimestamp;
  output.nextLateralIntegral = commitCommand_out.nextLateralIntegral;
  output.nextLastSteerOutput = commitCommand_out.nextLastSteerOutput;
  output.nextLastThrottleOutput = commitCommand_out.nextLastThrottleOutput;
  output.nextLastBrakeOutput = commitCommand_out.nextLastBrakeOutput;
  output.nextClockInitialized = commitCommand_out.nextClockInitialized;
  output.nextReplayInvalid = commitCommand_out.nextReplayInvalid;
  output.nextLiveSceneSeen = commitCommand_out.nextLiveSceneSeen;
  output.nextLastLiveSceneVersion = commitCommand_out.nextLastLiveSceneVersion;
  output.nextLastTypedNativeFrameId = commitCommand_out.nextLastTypedNativeFrameId;
  output.nextCachedInput = commitCommand_out.nextCachedInput;
  output.nextCachedOutput = commitCommand_out.nextCachedOutput;
  output.nextNativeLongitudinal = commitCommand_out.nextNativeLongitudinal;
  output.nextSegmentStallElapsed = commitCommand_out.nextSegmentStallElapsed;
  output.nextSegmentStallTracking = commitCommand_out.nextSegmentStallTracking;
}

} // namespace apa
