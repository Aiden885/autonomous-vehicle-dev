#include "nativeLongitudinalAdapter.hpp"

namespace apa::control {

void runControlWithNativeLongitudinal(ApaControl& control, const ApaControl::Input& input,
    const NativeLongitudinalFeedback& telemetry, ApaControl::Output& output) {
  auto& sub = control.getSub();
  PrepareControlFrame::Output prepared;
  sub.prepareFrame.run({input.feedback, input.environment}, prepared);
  const ExecuteSafeTracking::Input frame{input.feedback, input.path, input.environment,
      input.decisionContext, input.resetTaskState, prepared.prepared};
  auto state = sub.executeTracking.getState();
  ApaControlOutputCache result;
  runPreparedControlFrame<ExecuteSafeTrackingTraits>(frame, sub.executeTracking.getParam(),
      state, &telemetry, result);
  sub.executeTracking.setState(state);
  ArbitrateControlOutput::Output finalOutput;
  sub.arbitrateOutput.run({result}, finalOutput);
  output = {finalOutput.controlCmd, finalOutput.actuatorCmd, finalOutput.trackingFinished,
      finalOutput.emergencyTriggered, finalOutput.errorCode, finalOutput.committedProjectionValid,
      finalOutput.committedSegmentStartIndex, finalOutput.committedSegmentEndIndex,
      finalOutput.committedSegmentProgressM};
}

} // namespace apa::control
