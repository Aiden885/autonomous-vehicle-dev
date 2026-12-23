#include "nativeLongitudinalAdapter.hpp"
#include "ApaControlSteps.hpp"

namespace apa::control {

void runControlWithNativeLongitudinal(ApaControl& control, const ApaControl::Input& input,
    const NativeLongitudinalFeedback& telemetry, ApaControl::Output& output) {
  auto& sub = control.getSub();
  PrepareControlFrame::Output prepared;
  sub.prepareFrame.run({input.feedback, input.environment}, prepared);
  const auto& param = sub.executeTracking.getParam();
  auto state = sub.executeTracking.getState();

  ControlReplayContextData replayContext{};
  stepCheckControlReplayAndClock(input.feedback, input.path, input.environment,
      input.decisionContext, input.resetTaskState, prepared.prepared,
      state.currentTargetIndex, state.segmentStartIndex, state.lastTimestamp,
      state.lastSteerOutput, state.clockInitialized, state.replayInvalid,
      state.liveSceneSeen, state.lastLiveSceneVersion, state.lastTypedNativeFrameId,
      state.cachedInput, state.cachedOutput, state.nativeLongitudinal,
      state.segmentStallElapsed, state.segmentStallTracking, &telemetry, replayContext);

  SegmentTrackingContextData trackingContext{};
  stepComputeSegmentTrackingPose(input.feedback, input.path, input.decisionContext,
      replayContext, param.maxSpeedNormal, param.recoverySpeed, param.lookaheadDistance,
      param.goalDistTolerance, param.goalYawTolerance, param.standstillThreshold,
      trackingContext);

  ControlProposalContextData proposalContext{};
  stepProposeLongitudinalAndSteer(input.feedback, input.path, input.environment,
      input.decisionContext, input.resetTaskState, prepared.prepared, replayContext,
      trackingContext, param.maxAllowedSteer, param.lateralKp, param.headingKp,
      &telemetry, proposalContext);

  ApaControlOutputCache result{};
  stepCheckSafetyAndCommit(input.feedback, input.path, input.environment,
      input.decisionContext, input.resetTaskState, replayContext, trackingContext,
      proposalContext, state.lateralIntegral, state.lastThrottleOutput,
      state.lastBrakeOutput, state.cachedInput, state.cachedOutput,
      param.standstillThreshold, &telemetry, result,
      state.currentTargetIndex, state.segmentStartIndex, state.lastTimestamp,
      state.lateralIntegral, state.lastSteerOutput, state.lastThrottleOutput,
      state.lastBrakeOutput, state.clockInitialized, state.replayInvalid,
      state.liveSceneSeen, state.lastLiveSceneVersion, state.lastTypedNativeFrameId,
      state.cachedInput, state.cachedOutput, state.nativeLongitudinal,
      state.segmentStallElapsed, state.segmentStallTracking);

  sub.executeTracking.setState(state);
  ArbitrateControlOutput::Output finalOutput;
  sub.arbitrateOutput.run({result}, finalOutput);
  output = {finalOutput.controlCmd, finalOutput.actuatorCmd, finalOutput.trackingFinished,
      finalOutput.emergencyTriggered, finalOutput.errorCode, finalOutput.committedProjectionValid,
      finalOutput.committedSegmentStartIndex, finalOutput.committedSegmentEndIndex,
      finalOutput.committedSegmentProgressM};
}

} // namespace apa::control
