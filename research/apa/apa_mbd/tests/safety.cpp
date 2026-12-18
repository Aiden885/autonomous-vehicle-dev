#include "fixture.hpp"
#include "CheckCandidateSweep.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {
using namespace apa;
using Host = apa::runtime::ApaRuntimeHost;
using In = Host::Input;
using Out = Host::Output;

In sample() {
  return clearSlot();
}

void crossingLine(EnvironmentObstacleData& env, Real x, Real y) {
  env.boundaryLineCount = 1;
  env.lineStartX[0] = x;
  env.lineEndX[0] = x;
  env.lineStartY[0] = y - 10.0;
  env.lineEndY[0] = y + 10.0;
}

bool stopped(const Out& out) {
  return out.actuatorCmd.throttlePedal == 0.0 &&
      out.actuatorCmd.brakePedal > 0.0 &&
      out.report.actuator.throttlePedal == 0.0 &&
      out.report.actuator.brakePedal == out.actuatorCmd.brakePedal;
}

bool tick(Host& sys, In& in, Out& out) {
  in.feedback.timestamp += 0.05;
  sys.run(in, out);
  return out.actuatorCmd.throttlePedal > 0.0;
}

bool stalledEndStopsSafely() {
  ApaControl control;
  ApaControl::Input in{};
  ApaControl::Output out{};
  in.feedback = sample().feedback;
  in.feedback.gear = 2;
  in.feedback.vehicleYaw = 0.06;
  in.environment.environmentValid = true;
  in.decisionContext.allowTracking = true;
  in.decisionContext.pathVersion = 1;
  in.path.planOk = true;
  in.path.pointCount = 2;
  in.path.pointX[1] = 0.05;
  in.path.gear = {1, 1};
  in.path.targetSpeed = {0.3, 0.0};
  // Pre-existing dwell and duplicate timestamps do not count as time in this segment.
  for (int frame = 0; frame <= 25; ++frame) {
    in.feedback.timestamp = 100.0 + frame * 0.02;
    control.run(in, out);
    control.run(in, out);
    if (out.errorCode != (frame == 25 ? 306 : 0) || out.emergencyTriggered != (frame == 25) ||
        out.actuatorCmd.gearCommand != 2 || out.actuatorCmd.brakePedal != 1.0 ||
        out.actuatorCmd.throttlePedal != 0.0 || out.trackingFinished || out.committedProjectionValid) {
      std::fprintf(stderr, "short segment frame %d: error=%d gear=%d\n",
          frame, out.errorCode, out.actuatorCmd.gearCommand);
      return false;
    }
  }
  in.feedback.timestamp += 0.02;
  ++in.decisionContext.pathVersion;
  control.run(in, out);
  if (out.errorCode != 0) return false;
  // A zero target speed can bypass the native longitudinal proposal altogether.
  in.feedback.timestamp += 0.02;
  in.feedback.gear = 1;
  in.feedback.vehicleX = in.path.pointX[1] = 5.0;
  in.feedback.vehicleY = 0.12;
  ++in.decisionContext.pathVersion;
  control.run(in, out);
  return out.errorCode == 306 && out.emergencyTriggered && !out.trackingFinished &&
      out.actuatorCmd.brakePedal == 1.0 && out.actuatorCmd.throttlePedal == 0.0;
}
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  const char* name = argv[1];
  bool ok = false;
  Host sys;
  auto in = sample();
  Out out{};
  if (std::strcmp(name, "clock") == 0) {
    in.feedback.standstillDuration = 0.0;
    for (int i = 0; i < 30; ++i) sys.run(in, out);
    ok = out.report.systemState == 1 && stopped(out);
    ApaControl ctl;
    ApaControlTraits::Input ci{};
    ApaControlTraits::Output co{};
    ci.feedback = sample().feedback;
    ci.feedback.vehicleX = 0.0;
    ci.feedback.vehicleY = 0.0;
    ci.feedback.gear = 2;
    ci.environment.environmentValid = true;
    ci.decisionContext.allowTracking = true;
    ci.path.planOk = true;
    ci.path.pointCount = 3;
    ci.path.pointX = {0.0, -2.0, -4.0};
    ci.path.pointYaw = {0.5, 0.5, 0.5};
    ci.path.gear = {2, 2, 2};
    ci.path.targetSpeed = {0.4, 0.4, 0.0};
    ctl.run(ci, co);
    const double first = co.controlCmd.targetSteer;
    ctl.run(ci, co);
    ok = ok && first != 0.0 && first == co.controlCmd.targetSteer;
    ci.environment.obstaclePointCount = 1;
    ci.environment.pointX[0] = 2.0;
    ctl.run(ci, co);
    ok = ok && co.errorCode == 5 &&
        co.actuatorCmd.throttlePedal == 0.0 && co.actuatorCmd.brakePedal == 1.0;
    Host live;
    auto liveInput = sample();
    liveInput.feedback.standstillDuration = 0.0;
    liveInput.environment.liveScene.present = true;
    liveInput.environment.liveScene.version = 20;
    live.run(liveInput, out);
    const bool waited = out.report.systemState == 1 && stopped(out);
    tick(live, liveInput, out);
    ok = ok && waited && out.report.systemState == 6 &&
        out.report.errorCode == 4 && stopped(out);
  } else if (std::strcmp(name, "fault") == 0) {
    sys.run(in, out);
    const bool started = tick(sys, in, out);
    in.feedback.valid = false;
    in.feedback.standstill = false;
    in.feedback.gear = 3;
    in.feedback.speed = 0.2;
    tick(sys, in, out);
    const bool isolated = out.report.errorCode == 1 && stopped(out) &&
        out.actuatorCmd.gearCommand == 1 && !out.actuatorCmd.handbrake;
    in.feedback.valid = true;
    in.feedback.gear = 1;
    in.feedback.standstill = false;
    in.feedback.speed = 0.2;
    const bool resumed = tick(sys, in, out);
    ok = started && isolated && !resumed &&
        out.report.systemState == 6 && stopped(out);
  } else if (std::strcmp(name, "task") == 0) {
    sys.run(in, out);
    const bool started = tick(sys, in, out);
    in.task.taskId = 1002;
    in.task.targetX = 80;
    in.feedback.standstill = false;
    in.feedback.speed = 0.2;
    const bool continued = tick(sys, in, out);
    ok = started && !continued && out.report.systemState != 2 && stopped(out);
    Host mutate;
    in = sample();
    mutate.run(in, out);
    const bool fresh = tick(mutate, in, out);
    in.task.targetX = 2.0;
    tick(mutate, in, out);
    ok = ok && fresh && out.report.systemState == 6 && stopped(out);
  } else if (std::strcmp(name, "shift") == 0) {
    ApaControl ctl;
    ApaControlTraits::Input ci{};
    ApaControlTraits::Output co{};
    ci.feedback = sample().feedback;
    ci.feedback.vehicleX = 0.0;
    ci.feedback.vehicleY = 0.0;
    ci.feedback.gear = 1;
    ci.feedback.standstill = false;
    ci.feedback.speed = 0.3;
    ci.environment.environmentValid = true;
    ci.decisionContext.allowTracking = true;
    ci.path.planOk = true;
    ci.path.pointCount = 2;
    ci.path.pointX = {-1.0, -2.0};
    ci.path.gear = {2, 2};
    ci.path.targetSpeed = {1.0, 0.0};
    ctl.run(ci, co);
    ok = co.actuatorCmd.gearCommand == 1 &&
        co.actuatorCmd.throttlePedal == 0.0 && co.actuatorCmd.brakePedal > 0.0;
    ci.feedback.timestamp += 0.05;
    ci.feedback.gear = 2;
    ci.feedback.speed = -0.3;
    ci.decisionContext.requestRecovery = true;
    ctl.run(ci, co);
    ok = ok && co.controlCmd.targetSpeed == 0.15 &&
        co.actuatorCmd.throttlePedal == 0.0 && co.actuatorCmd.brakePedal > 0.0;
    ci.feedback.timestamp += 0.05;
    ci.feedback.speed = -0.15;
    ctl.run(ci, co);
    ok = ok && co.actuatorCmd.throttlePedal == 0.0;
    ci.feedback.timestamp += 0.05;
    ci.feedback.valid = false;
    ci.feedback.gear = 3;
    ctl.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.brakePedal == 1.0;
    ApaControl cusp;
    ci.feedback = sample().feedback;
    ci.feedback.vehicleX = 0.0;
    ci.feedback.vehicleY = 0.0;
    ci.feedback.gear = 1;
    ci.decisionContext.requestRecovery = false;
    ci.path.pointCount = 4;
    ci.path.pointX = {0.0, 0.10, 0.05, 1.0};
    ci.path.gear = {1, 2, 1, 1};
    ci.path.targetSpeed = {0.4, 0.4, 0.4, 0.0};
    cusp.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 1 && co.actuatorCmd.throttlePedal > 0.0;
    ci.feedback.vehicleX = 0.10;
    ci.feedback.timestamp += 0.05;
    cusp.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.throttlePedal == 0.0;
    ci.feedback.timestamp += 0.05;
    cusp.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.throttlePedal == 0.0;
    ci.feedback.gear = 2;
    ci.feedback.timestamp += 0.05;
    cusp.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.throttlePedal == 0.0;
    ci.feedback.timestamp += 0.05;
    cusp.run(ci, co);
    ok = ok && co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.throttlePedal > 0.0;
    // A standalone controller can receive a replacement path without a task reset.
    const auto& tracking = cusp.getSub().executeTracking.getState();
    ok = ok && tracking.currentTargetIndex == 1 && tracking.segmentStartIndex == 1;
    ++ci.decisionContext.pathVersion;
    ci.feedback.timestamp += 0.05;
    ci.path.pointX = {0.10, -0.4, 0.2, -0.5};
    ci.path.gear = {2, 1, 2, 2};
    cusp.run(ci, co);
    ok = ok && co.errorCode == 0 && tracking.currentTargetIndex == 0 &&
        tracking.segmentStartIndex == 0 && co.controlCmd.targetGear == 2 &&
        co.actuatorCmd.gearCommand == 2 && co.actuatorCmd.throttlePedal > 0.0;
  } else if (std::strcmp(name, "sweep") == 0) {
    ok = true;
    for (const double x : {0.0, 100.0}) {
      CheckCandidateSweep check;
      CheckCandidateSweepTraits::Input si{};
      CheckCandidateSweepTraits::Output so{};
      si.candidatePath.planOk = true;
      si.candidatePath.pointCount = 2;
      si.candidatePath.pointX = {x, x + 0.2};
      si.environment.environmentValid = true;
      check.run(si, so);
      ok = ok && so.isSweepCollisionFree;
      si.environment.obstaclePointCount = 1;
      si.environment.pointX[0] = x + 2.0;
      check.run(si, so);
      ok = ok && !so.isSweepCollisionFree && so.sweepErrorCode == 61;
      si.environment.obstaclePointCount = 0;
      si.environment.boundaryLineCount = 1;
      si.environment.lineStartX[0] = si.environment.lineEndX[0] = x + 2.0;
      si.environment.lineStartY[0] = -4.0;
      si.environment.lineEndY[0] = 4.0;
      check.run(si, so);
      ok = ok && !so.isSweepCollisionFree && so.sweepErrorCode == 61;
      si.candidatePath.pointX = {x, x + 10.0};
      si.environment.lineStartX[0] = si.environment.lineEndX[0] = x + 5.0;
      check.run(si, so);
      ok = ok && !so.isSweepCollisionFree && so.sweepErrorCode == 61;
      si.environment.lineStartY[0] = 4.0;
      check.run(si, so);
      ok = ok && so.isSweepCollisionFree;
      si.candidatePath.pointCount = -1;
      check.run(si, so);
      ok = ok && !so.isSweepCollisionFree;
    }
    crossingLine(in.environment, 4.5, 0.0);
    sys.run(in, out);
    tick(sys, in, out);
    ok = ok && stopped(out) && out.report.systemState == 5 && out.report.errorCode != 0;
  } else if (std::strcmp(name, "scene") == 0) {
    sys.run(in, out);
    crossingLine(in.environment, 4.5, 0.0);
    const bool started = tick(sys, in, out);
    ok = !started && stopped(out);
    Host following;
    in = sample();
    following.run(in, out);
    const bool active = tick(following, in, out);
    in.feedback.standstill = false;
    in.feedback.standstillDuration = 0.0;
    in.environment.obstaclePointCount = 1;
    in.environment.pointX[0] = in.feedback.vehicleX + 2.0;
    in.environment.pointY[0] = in.feedback.vehicleY;
    tick(following, in, out);
    const bool blocked = stopped(out) && out.report.errorCode == 301 && !out.systemActive;
    in.environment.obstaclePointCount = 0;
    tick(following, in, out);
    ok = ok && active && blocked && stopped(out) && out.report.systemState == 3;
  } else if (std::strcmp(name, "failure") == 0) {
    in.environment.obstaclePointCount = 1;
    in.environment.pointX[0] = in.task.targetX;
    in.environment.pointY[0] = in.task.targetY;
    for (int i = 0; i < 8; ++i) tick(sys, in, out);
    ok = out.report.systemState == 5 && out.report.errorCode != 0 && stopped(out);
  } else if (std::strcmp(name, "input") == 0) {
    apa::runtime::InputValidator validator;
    auto probe = in;
    probe.feedback.vehicleYaw = std::numeric_limits<double>::infinity();
    auto vo = validator.validate(probe.feedback, probe.task, probe.environment, false);
    ok = !vo.valid && vo.errorCode == 1;
    probe = in;
    probe.feedback.timestamp += 0.05;
    probe.environment.obstaclePointCount = 1;
    probe.environment.pointX[0] = std::numeric_limits<double>::quiet_NaN();
    vo = validator.validate(probe.feedback, probe.task, probe.environment, false);
    ok = ok && !vo.valid && vo.errorCode == 4;
  } else if (std::strcmp(name, "completion") == 0) {
    sys.run(in, out);
    const bool active = tick(sys, in, out);
    in.feedback.vehicleX = in.task.targetX;
    in.feedback.vehicleY = in.task.targetY;
    in.feedback.vehicleYaw = in.task.targetYaw;
    tick(sys, in, out);
    tick(sys, in, out);
    ok = active && out.report.systemState == 4 && stopped(out) && stalledEndStopsSafely();
  }
  if (!ok) {
    std::fprintf(stderr, "%s: state=%d error=%d throttle=%.2f brake=%.2f gear=%d\n",
        name, out.report.systemState, out.report.errorCode, out.actuatorCmd.throttlePedal,
        out.actuatorCmd.brakePedal, out.actuatorCmd.gearCommand);
  }
  return ok ? 0 : 1;
}
