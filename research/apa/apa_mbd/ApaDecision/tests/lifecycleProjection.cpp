#include "ApaDecision.hpp"

#include <cfenv>
#include <cstdio>
#include <limits>

namespace {

using apa::ApaDecision;

bool expect(bool actual, const char* message) {
  if (!actual) {
    std::fprintf(stderr, "%s\n", message);
  }
  return actual;
}

ApaDecision::Input startTracking(ApaDecision& decision, ApaDecision::Output& output) {
  ApaDecision::Input input{};
  input.task.taskValid = true;
  input.task.taskId = 1;
  input.task.targetX = 5.0;
  input.feedback.valid = true;
  input.feedback.standstill = true;
  input.feedback.standstillDuration = 0.8;
  decision.run(input, output);
  input.feedback.timestamp = 0.02;
  input.pathReceived = true;
  input.plannedPath.planOk = true;
  input.plannedPath.pointCount = 2;
  input.plannedPath.pointX[1] = 5.09;
  input.plannedPath.pointYaw[1] = 0.03;
  decision.run(input, output);
  input.pathReceived = false;
  return input;
}

bool sameFrameStopInvalidatesTracking() {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  bool ok = expect(output.context.allowTracking && output.acceptedPath.planOk,
                   "fixture must enter tracking");
  decision.run(input, output);
  ok &= expect(output.context.allowTracking, "ordinary replay must preserve tracking");
  input.emergencyTriggered = true;
  decision.run(input, output);
  ok &= expect(output.context.apaState == 3 && !output.context.allowTracking &&
                   !output.context.allowPlanning && !output.acceptedPath.planOk &&
                   output.context.recoveryElapsedTime == 0.0,
               "a new stop event must invalidate tracking without advancing the frame");
  input.emergencyTriggered = false;
  decision.run(input, output);
  ok &= expect(output.context.apaState == 3 && !output.context.allowPlanning,
               "the same frame must not clear recovery");
  input.feedback.timestamp = 0.04;
  decision.run(input, output);
  ok &= expect(output.context.apaState == 1 && output.context.allowPlanning,
               "fresh stopped feedback must permit replanning");
  return ok;
}

bool finishAt(double egoX, double egoYaw, int expectedState) {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  bool ok = expect(output.context.allowTracking, "fixture must enter tracking");
  input.feedback.timestamp = 0.04;
  input.feedback.vehicleX = egoX;
  input.feedback.vehicleYaw = egoYaw;
  input.trackingFinished = true;
  decision.run(input, output);
  return expect(output.context.apaState == expectedState && !output.context.allowTracking,
                "completion must use the requested goal position and heading") && ok;
}

bool invalidClockDoesNotReplayTracking() {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  bool ok = expect(output.context.allowTracking, "fixture must enter tracking");
  input.feedback.timestamp = std::numeric_limits<double>::quiet_NaN();
  decision.run(input, output);
  return expect(output.context.apaState == 5 && output.errorCode != 0 &&
                    !output.context.allowTracking && !output.acceptedPath.planOk,
                "invalid clock must not act like an ordinary replay") && ok;
}

bool nativeRecoveryRequiresNewStopAcknowledgement() {
  ApaDecision decision;
  ApaDecision::Output output{};
  ApaDecision::Input input{};
  input.task.taskValid = true;
  input.task.taskId = 1;
  input.feedback.valid = true;
  input.feedback.standstill = true;
  input.feedback.standstillDuration = 0.8;
  auto& native = input.feedback.native;
  native.present = true;
  native.frameId = 10;
  native.recoveryId = 1;
  native.stopConfirmed = true;
  native.stopStandstillDuration = 0.5;
  native.stopEventId = 6;
  input.feedback.timestamp = 0.04;
  decision.run(input, output);
  const auto recoveryId = output.context.recoveryId;
  bool ok = expect(recoveryId > native.recoveryId && !output.context.allowPlanning,
      "new recovery must publish a token but not plan yet");
  native.frameId++;
  input.feedback.timestamp += 0.02;
  decision.run(input, output);
  ok &= expect(!output.context.allowPlanning, "a stale recovery token must not authorize recovery");
  native.stopEventId = 0;
  native.recoveryId = recoveryId;
  native.frameId++;
  input.feedback.timestamp += 0.02;
  decision.run(input, output);
  ok &= expect(!output.context.allowPlanning, "a missing stop event must not authorize recovery");
  native.stopEventId = 1; // 1112 Bridge restarts the stop-event counter for a new recovery token.
  native.frameId++;
  input.feedback.timestamp += 0.02;
  decision.run(input, output);
  ok &= expect(output.context.allowPlanning,
      "a fresh matched stop acknowledgement must enable the native recovery plan");
  return ok;
}

bool cannotChangeModeOnAcceptedPath() {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  input.feedback.timestamp = 0.04;
  input.feedback.native.present = true;
  input.feedback.native.frameId = 5;
  decision.run(input, output);
  return expect(!output.context.allowTracking && !output.acceptedPath.planOk,
      "changing feedback mode must not carry over an offline path");
}

bool resetStartsSameTaskWithoutReplayingAcceptedPath() {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  bool ok = expect(output.context.pathVersion == 1, "fixture must accept the first path");
  const auto& stateOwner = decision.getSub().advanceState;
  ok &= expect(stateOwner.getState().cachedOutput.acceptedPath.planOk,
      "the state owner must cache the accepted path");
  input.resetTaskState = true;
  decision.run(input, output);
  ok &= expect(output.context.apaState == 1 && output.allowPlanning &&
                   !output.acceptedPath.planOk && output.context.pathVersion == 0,
      "an explicit reset of the same task and frame must clear its previous path");
  return ok;
}

bool nonfiniteYawDoesNotInterruptReplayOrEmergency() {
  ApaDecision decision;
  ApaDecision::Output output{};
  auto input = startTracking(decision, output);
  input.pathReceived = true;
  input.plannedPath.pointYaw[0] = std::numeric_limits<double>::infinity();
  std::feclearexcept(FE_ALL_EXCEPT);
  decision.run(input, output);
  bool ok = expect(std::fetestexcept(FE_INVALID) == 0 && output.context.allowTracking,
      "a redundant candidate with infinite yaw must not interrupt cache replay");
  input.emergencyTriggered = true;
  input.task.targetYaw = std::numeric_limits<double>::infinity();
  std::feclearexcept(FE_ALL_EXCEPT);
  decision.run(input, output);
  ok &= expect(std::fetestexcept(FE_INVALID) == 0 && output.context.apaState == 3 &&
                   !output.context.allowTracking && !output.acceptedPath.planOk,
      "a nonfinite pose must not interrupt same-frame emergency handling");
  return ok;
}

} // namespace

int main() {
  bool ok = sameFrameStopInvalidatesTracking();
  ok &= finishAt(5.21, 0.0, 3);
  ok &= finishAt(5.0, 0.07, 3);
  ok &= finishAt(5.0, 0.0, 4);
  ok &= invalidClockDoesNotReplayTracking();
  ok &= nativeRecoveryRequiresNewStopAcknowledgement();
  ok &= cannotChangeModeOnAcceptedPath();
  ok &= resetStartsSameTaskWithoutReplayingAcceptedPath();
  ok &= nonfiniteYawDoesNotInterruptReplayOrEmergency();
  return ok ? 0 : 1;
}
