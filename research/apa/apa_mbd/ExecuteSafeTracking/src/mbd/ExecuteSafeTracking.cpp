#include "ExecuteSafeTracking.hpp"

namespace apa {

/**
 * @brief 独占控制状态，编排重放核验、段内跟踪、纵横试算与安全提交
 * @cn_name 安全跟踪轨迹
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void ExecuteSafeTracking::run(const Input& input, Output& output) {
  /** @brief 核验时钟单调性、幂等重放、路径切换与前置安全门控 */
  CheckControlReplayAndClockTraits::Input checkReplay_in;
  checkReplay_in.feedback = input.feedback;
  checkReplay_in.path = input.path;
  checkReplay_in.environment = input.environment;
  checkReplay_in.decisionContext = input.decisionContext;
  checkReplay_in.resetTaskState = input.resetTaskState;
  checkReplay_in.prepared = input.prepared;
  checkReplay_in.currentTargetIndex = state_.currentTargetIndex;
  checkReplay_in.segmentStartIndex = state_.segmentStartIndex;
  checkReplay_in.lastTimestamp = state_.lastTimestamp;
  checkReplay_in.lastSteerOutput = state_.lastSteerOutput;
  checkReplay_in.clockInitialized = state_.clockInitialized;
  checkReplay_in.replayInvalid = state_.replayInvalid;
  checkReplay_in.liveSceneSeen = state_.liveSceneSeen;
  checkReplay_in.lastLiveSceneVersion = state_.lastLiveSceneVersion;
  checkReplay_in.lastTypedNativeFrameId = state_.lastTypedNativeFrameId;
  checkReplay_in.cachedInput = state_.cachedInput;
  checkReplay_in.cachedOutput = state_.cachedOutput;
  checkReplay_in.nativeLongitudinal = state_.nativeLongitudinal;
  checkReplay_in.segmentStallElapsed = state_.segmentStallElapsed;
  checkReplay_in.segmentStallTracking = state_.segmentStallTracking;
  CheckControlReplayAndClockTraits::Output checkReplay_out;
  sub_.checkReplay.run(checkReplay_in, checkReplay_out);

  /** @brief 计算当前挡位段投影、换向等待与终点停稳条件 */
  ComputeSegmentTrackingPoseTraits::Input trackPose_in;
  trackPose_in.feedback = input.feedback;
  trackPose_in.path = input.path;
  trackPose_in.decisionContext = input.decisionContext;
  trackPose_in.replayContext = checkReplay_out.replayContext;
  trackPose_in.maxSpeedNormal = param_.maxSpeedNormal;
  trackPose_in.recoverySpeed = param_.recoverySpeed;
  trackPose_in.lookaheadDistance = param_.lookaheadDistance;
  trackPose_in.goalDistTolerance = param_.goalDistTolerance;
  trackPose_in.goalYawTolerance = param_.goalYawTolerance;
  trackPose_in.standstillThreshold = param_.standstillThreshold;
  ComputeSegmentTrackingPoseTraits::Output trackPose_out;
  sub_.trackPose.run(trackPose_in, trackPose_out);

  /** @brief 试算原生纵向踏板、末端航向权重与转向限幅 */
  ProposeLongitudinalAndSteerTraits::Input proposeCmd_in;
  proposeCmd_in.feedback = input.feedback;
  proposeCmd_in.path = input.path;
  proposeCmd_in.environment = input.environment;
  proposeCmd_in.decisionContext = input.decisionContext;
  proposeCmd_in.proposeResetTaskState = input.resetTaskState;
  proposeCmd_in.prepared = input.prepared;
  proposeCmd_in.replayContext = checkReplay_out.replayContext;
  proposeCmd_in.trackingContext = trackPose_out.trackingContext;
  proposeCmd_in.maxAllowedSteer = param_.maxAllowedSteer;
  proposeCmd_in.lateralKp = param_.lateralKp;
  proposeCmd_in.headingKp = param_.headingKp;
  ProposeLongitudinalAndSteerTraits::Output proposeCmd_out;
  sub_.proposeCmd.run(proposeCmd_in, proposeCmd_out);

  /** @brief 执行安全扫掠、306 停滞判定、指令仲裁并统一写回父组件全部 17 项局部状态 */
  CheckSafetyAndCommitTraits::Input commitFrame_in;
  commitFrame_in.feedback = input.feedback;
  commitFrame_in.path = input.path;
  commitFrame_in.environment = input.environment;
  commitFrame_in.decisionContext = input.decisionContext;
  commitFrame_in.commitResetTaskState = input.resetTaskState;
  commitFrame_in.replayContext = checkReplay_out.replayContext;
  commitFrame_in.trackingContext = trackPose_out.trackingContext;
  commitFrame_in.proposalContext = proposeCmd_out.proposalContext;
  commitFrame_in.prevLateralIntegral = state_.lateralIntegral;
  commitFrame_in.prevLastThrottleOutput = state_.lastThrottleOutput;
  commitFrame_in.prevLastBrakeOutput = state_.lastBrakeOutput;
  commitFrame_in.prevCachedInput = state_.cachedInput;
  commitFrame_in.prevCachedOutput = state_.cachedOutput;
  commitFrame_in.commitStandstillThreshold = param_.standstillThreshold;
  CheckSafetyAndCommitTraits::Output commitFrame_out;
  sub_.commitFrame.run(commitFrame_in, commitFrame_out);

  output.result = commitFrame_out.result;
  state_.currentTargetIndex = commitFrame_out.nextCurrentTargetIndex;
  state_.segmentStartIndex = commitFrame_out.nextSegmentStartIndex;
  state_.lastTimestamp = commitFrame_out.nextLastTimestamp;
  state_.lateralIntegral = commitFrame_out.nextLateralIntegral;
  state_.lastSteerOutput = commitFrame_out.nextLastSteerOutput;
  state_.lastThrottleOutput = commitFrame_out.nextLastThrottleOutput;
  state_.lastBrakeOutput = commitFrame_out.nextLastBrakeOutput;
  state_.clockInitialized = commitFrame_out.nextClockInitialized;
  state_.replayInvalid = commitFrame_out.nextReplayInvalid;
  state_.liveSceneSeen = commitFrame_out.nextLiveSceneSeen;
  state_.lastLiveSceneVersion = commitFrame_out.nextLastLiveSceneVersion;
  state_.lastTypedNativeFrameId = commitFrame_out.nextLastTypedNativeFrameId;
  state_.cachedInput = commitFrame_out.nextCachedInput;
  state_.cachedOutput = commitFrame_out.nextCachedOutput;
  state_.nativeLongitudinal = commitFrame_out.nextNativeLongitudinal;
  state_.segmentStallElapsed = commitFrame_out.nextSegmentStallElapsed;
  state_.segmentStallTracking = commitFrame_out.nextSegmentStallTracking;
}

} // namespace apa
