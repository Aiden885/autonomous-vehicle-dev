#include "ApaRuntimeHost.hpp"
#include "ApaSystem.hpp"
#include "ApaPlanning.hpp"
#include "nativeLongitudinalAdapter.hpp"
#include "apaVehicleProfileGenerated.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>

#ifndef APA_USE_FIXED_1112_DISCRETIZATION
#error "APA_USE_FIXED_1112_DISCRETIZATION must be defined explicitly as 0 or 1"
#endif

constexpr int kExpectedAlignedPathPoints = APA_USE_FIXED_1112_DISCRETIZATION ? 43 : 44;

namespace {

int g_pass = 0;
int g_fail = 0;

void checkImpl(bool cond, const char* expr, int line, const std::string& msg) {
  if (cond) {
    ++g_pass;
  } else {
    ++g_fail;
    std::cerr << "[AFTER-V3 ASSERT FAIL] line " << line << ": (" << expr << ") -> " << msg << "\n";
  }
}

#define CHECK(cond, msg) checkImpl((cond), #cond, __LINE__, (msg))

constexpr int kPathCapacity = static_cast<int>(apa::ParkingPathData{}.pointX.size());
constexpr double kTwoPiRad = 6.283185307179586;

bool isValidPathCount(const apa::ParkingPathData& path, int minPoints = 2) {
  return path.planOk && path.pointCount >= minPoints && path.pointCount <= kPathCapacity;
}

bool verifySignedIntervalsAndDirection(const apa::ParkingPathData& path, double expectedMinLen) {
  if (!isValidPathCount(path, 2)) {
    return false;
  }
  const int end = path.pointCount - 1;
  int previous = 0;
  int runs = 0;
  double distance = 0.0;
  for (int i = 0; i < end; ++i) {
    const int gear = path.gear[i];
    if (gear != 1 && gear != 2) return false;
    if (!std::isfinite(path.pointX[i]) || !std::isfinite(path.pointY[i]) ||
        !std::isfinite(path.pointYaw[i]) || !std::isfinite(path.signedIntervalDistance[i]) ||
        !std::isfinite(path.curvature[i]) || !std::isfinite(path.targetSpeed[i])) {
      return false;
    }
    if (path.targetSpeed[i] <= 0.0) return false;
    if (gear == 1 ? path.signedIntervalDistance[i] < -1.0e-6
                  : path.signedIntervalDistance[i] > 1.0e-6) {
      return false;
    }
    const double dx = path.pointX[i + 1] - path.pointX[i];
    const double dy = path.pointY[i + 1] - path.pointY[i];
    const double midYaw = path.pointYaw[i] +
        0.5 * std::remainder(path.pointYaw[i + 1] - path.pointYaw[i], kTwoPiRad);
    const double along = dx * std::cos(midYaw) + dy * std::sin(midYaw);
    if (gear == 1 ? along < -1.0e-4 : along > 1.0e-4) {
      return false;
    }
    const double segDist = std::hypot(dx, dy);
    const double odo = path.signedIntervalDistance[i];
    if (std::abs(segDist - std::abs(odo)) > 0.02 + 0.02 * segDist ||
        along * odo < -1.0e-6) {
      return false;
    }
    if (gear != previous) {
      ++runs;
      previous = gear;
    }
    distance += segDist;
  }
  if (!std::isfinite(path.pointX[end]) || !std::isfinite(path.pointY[end]) ||
      !std::isfinite(path.pointYaw[end]) || !std::isfinite(path.targetSpeed[end])) {
    return false;
  }
  return path.gear[end] == previous && path.targetSpeed[end] == 0.0 &&
         path.segmentCount == runs && distance >= expectedMinLen &&
         std::abs(path.totalLength - distance) < 0.05;
}

bool verifyAlignedPlanContract(bool planningSuccess,
                               const apa::ParkingPathData& path,
                               const apa::ApaPlanningDiagnostics& diag,
                               const std::string& tag,
                               bool recordFailure = true) {
  auto record = [&](bool cond, const char* expr, int line, const std::string& msg) {
    if (recordFailure) {
      checkImpl(cond, expr, line, tag + ": " + msg);
    }
    return cond;
  };
  if (!record(planningSuccess && isValidPathCount(path, 2),
              "planningSuccess && isValidPathCount(path, 2)", __LINE__,
              "planning failed or pointCount out of valid [2, capacity] bounds")) {
    return false;
  }
  const int last = path.pointCount - 1;
  bool ok = true;
  ok = record(path.pointCount == kExpectedAlignedPathPoints,
              "path.pointCount == kExpectedAlignedPathPoints", __LINE__,
              "unexpected deterministic aligned path pointCount") && ok;
  ok = record(path.targetSpeed[last] == 0.0,
              "path.targetSpeed[last] == 0.0", __LINE__,
              "terminal targetSpeed must be 0.0") && ok;
  ok = record(verifySignedIntervalsAndDirection(path, 4.9),
              "verifySignedIntervalsAndDirection(path, 4.9)", __LINE__,
              "signed intervals, travel direction, or segment accounting invalid") && ok;
#if APA_USE_FIXED_1112_DISCRETIZATION
  ok = record(diag.source == 1 && !diag.nativeSearchAttempted &&
                  diag.nativeGeometryFault == 0 && path.segmentCount == 1 &&
                  std::abs(path.totalLength - 5.0) < 0.05 &&
                  path.gear[0] == 1 && path.gear[last] == 1,
              "fixed 1112 geometry contract", __LINE__,
              "ON mode must succeed via geometry (source=1, no search, fault=0, 1 seg, ~5m, D)") && ok;
#else
  ok = record(diag.source == 2 && diag.nativeSearchAttempted &&
                  diag.nativeGeometryFault == 34 && path.segmentCount == 1 &&
                  std::abs(path.totalLength - 5.0) < 0.05 &&
                  path.gear[0] == 1 && path.gear[last] == 1,
              "orig 1112 search fallback contract", __LINE__,
              "OFF mode must reject geometry (fault==34) and fall back to search (source=2, 44 pts)") && ok;
#endif
  return ok;
}

constexpr double kTwoDegRad = 2.0 * 3.141592653589793 / 180.0;  // 0.03490658503988659

apa::runtime::ApaRuntimeHost::Input makeClearSlotHostInput() {
  apa::runtime::ApaRuntimeHost::Input in{};
  in.parkingEnabled = true;
  in.feedback.valid = true;
  in.feedback.timestamp = 100.0;
  in.feedback.gear = 1;
  in.feedback.standstill = true;
  in.feedback.standstillDuration = 0.5;
  in.task.taskValid = true;
  in.task.taskId = 1001;
  in.task.parkingAction = 1;
  in.task.targetSlotKind = 1;
  in.task.targetX = 5.0;
  in.task.targetY = 0.0;
  in.task.targetYaw = 0.0;
  in.task.slotLength = 7.0;
  in.task.slotWidth = 4.0;
  in.task.slotEntranceEdge = 1;
  in.task.slotPoint1X = in.task.slotPoint2X = 3.0;
  in.task.slotPoint3X = in.task.slotPoint4X = 10.0;
  in.task.slotPoint1Y = in.task.slotPoint4Y = -2.0;
  in.task.slotPoint2Y = in.task.slotPoint3Y = 2.0;
  in.environment.environmentValid = true;
  in.environment.liveScene.present = false;
  return in;
}

void attachNativeProfile(apa::VehicleFeedbackData& fb,
                         std::uint64_t frameId,
                         double motionSpeed,
                         std::uint64_t recoveryId = 0,
                         bool stopConfirmed = false,
                         std::uint64_t stopEventId = 0,
                         double stopStandstillDuration = 0.0) {
  auto& n = fb.native;
  n.present = true;
  n.vehicleProfileId.fill('\0');
  const char* pid = APA_VEHICLE_PROFILE_ID;
  std::copy_n(pid, std::strlen(pid), n.vehicleProfileId.data());
  n.frameId = frameId;
  n.motionSpeed = motionSpeed;
  n.longitudinalAcceleration = 0.0;
  n.roadGravityX = 0.0;
  n.roadGravityY = 0.0;
  n.cycleTime = 0.02;
  n.maxAbsAcceleration = 0.9;
  n.recoveryId = recoveryId;
  n.stopConfirmed = stopConfirmed;
  n.stopEventId = stopEventId;
  n.stopStandstillDuration = stopStandstillDuration;
}

apa::ParkingPathData makeStraightPath(int gear, int count, double startX, double endX, bool zeroEndSpeed = false) {
  apa::ParkingPathData p{};
  if (count < 2 || count > kPathCapacity) {
    CHECK(false, "makeStraightPath count out of bounds");
    return p;
  }
  p.planOk = true;
  p.pathType = 1;
  p.segmentCount = 1;
  p.totalLength = std::abs(endX - startX);
  p.pointCount = count;
  for (int i = 0; i < count; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(count - 1);
    p.pointX[i] = startX + (endX - startX) * t;
    p.pointY[i] = 0.0;
    p.pointYaw[i] = 0.0;
    p.curvature[i] = 0.0;
    p.gear[i] = gear;
    p.targetSpeed[i] = (zeroEndSpeed && i == count - 1) ? 0.0 : 0.6;
    p.signedIntervalDistance[i] = (i == count - 1) ? 0.0 : std::abs(endX - startX) / (count - 1);
  }
  return p;
}

apa::ParkingPathData makeTwoSegmentDRPath(bool zeroCuspSpeed = true) {
  apa::ParkingPathData p{};
  p.planOk = true;
  p.pathType = 1;
  p.segmentCount = 2;
  p.totalLength = 3.5;
  p.pointCount = 21;
  for (int i = 0; i <= 10; ++i) {
    p.pointX[i] = 0.2 * i;
    p.pointY[i] = 0.0;
    p.pointYaw[i] = 0.0;
    p.gear[i] = 1;
    p.targetSpeed[i] = (zeroCuspSpeed && i == 10) ? 0.0 : 0.6;
    p.signedIntervalDistance[i] = (i == 10) ? 0.0 : 0.2;
  }
  for (int i = 11; i < 21; ++i) {
    const double t = static_cast<double>(i - 11) / 9.0;
    p.pointX[i] = 2.0 - 1.5 * t;
    p.pointY[i] = 0.0;
    p.pointYaw[i] = 0.0;
    p.gear[i] = 2;
    p.targetSpeed[i] = (zeroCuspSpeed && i == 20) ? 0.0 : 0.5;
    p.signedIntervalDistance[i] = (i == 20) ? 0.0 : (1.5 / 9.0);
  }
  return p;
}

apa::ParkingPathData generateReal44PointPath() {
  apa::ApaPlanning planner;
  auto base = makeClearSlotHostInput();
  apa::ApaPlanningTraits::Input pin{};
  pin.feedback = base.feedback;
  pin.task = base.task;
  pin.environment = base.environment;
  pin.decisionContext.allowPlanning = true;
  pin.enabled = true;
  apa::ApaPlanningTraits::Output pout{};
  planner.run(pin, pout);
  if (!verifyAlignedPlanContract(pout.planningSuccess, pout.plannedPath, pout.diagnostics,
                                 "generateReal44PointPath")) {
    return apa::ParkingPathData{};
  }
  return pout.plannedPath;
}

class FixedHarness {
 public:
  apa::ApaSystem sys{};
  apa::ParkingPathData lastPlannedPath{};
  bool hasNewPlan = false;
  bool trackingFinished = false;
  bool emergencyTriggered = false;

  void applyUnifiedTol(double distM, double yawRad, double dwellSec) {
    auto& dec = sys.getSub().apaDecision.getSub();
    auto& validation = dec.validateInput.getSub();
    validation.checkGoalPose.setParam({distM, yawRad});
    validation.confirmStandstill.setParam({dwellSec});
    auto dp = dec.advanceState.getParam();
    dp.standstillThreshold = dwellSec;
    dec.advanceState.setParam(dp);

    auto cp = sys.getSub().apaControl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = distM;
    cp.goalYawTolerance = yawRad;
    cp.standstillThreshold = dwellSec;
    sys.getSub().apaControl.getSub().executeTracking.setParam(cp);
  }

  apa::ApaSystem::Output step(const apa::VehicleFeedbackData& fb,
                              const apa::ParkingTaskData& task,
                              const apa::EnvironmentObstacleData& env,
                              bool enableSyncPlanning,
                              bool resetTaskState) {
    if (resetTaskState) {
      lastPlannedPath = apa::ParkingPathData{};
      hasNewPlan = false;
    }
    const bool keepFeedback = !resetTaskState;
    apa::ApaSystem::Input in{};
    in.feedback = fb;
    in.task = task;
    in.environment = env;
    in.plannedPath = lastPlannedPath;
    in.pathReceived = hasNewPlan;
    in.trackingFinished = keepFeedback && trackingFinished;
    in.emergencyTriggered = keepFeedback && emergencyTriggered;
    in.resetTaskState = resetTaskState;
    in.enableSyncPlanning = enableSyncPlanning;

    apa::ApaSystem::Output out{};
    sys.run(in, out);

    if (out.allowPlanning && enableSyncPlanning) {
      lastPlannedPath = out.plannedPath;
      hasNewPlan = true;
    } else {
      lastPlannedPath = apa::ParkingPathData{};
      hasNewPlan = false;
    }
    trackingFinished = out.trackingFinished;
    emergencyTriggered = out.emergencyTriggered;
    return out;
  }
};

// =========================================================================
// [NEW R1] Real 44-pt ApaPlanning Path Terminal Zero-Speed Blind-Spot Regression
// =========================================================================
void testAfter_R1_real44PtPathBlindSpotAndTracking() {
  std::cout << "\n=== [R1] Real 44-pt ApaPlanning Path (targetSpeed[43]==0): Blind-Spot Fix + Normal Completion ===\n";
  const auto path = generateReal44PointPath();
  if (!isValidPathCount(path, 2)) {
    CHECK(false, "R1 aborted safely because aligned path is invalid or empty");
    return;
  }
  const int last = path.pointCount - 1;

  // R1a & R1b: 12cm lateral offset under unified 0.10m/2deg, and 18cm under default 0.15m/0.05rad (Offline + Native)
  struct TolCase { double distTol; double yawTol; double latErrM; const char* tag; };
  for (const auto& tc : {
      TolCase{0.10, kTwoDegRad, 0.12, "unified 0.10m/2deg @ 12cm"},
      TolCase{0.15, 0.05,       0.18, "default 0.15m/0.05rad @ 18cm"},
  }) {
    for (const bool useNative : {false, true}) {
      apa::ApaControl ctrl;
      auto cp = ctrl.getSub().executeTracking.getParam();
      cp.goalDistTolerance = tc.distTol;
      cp.goalYawTolerance = tc.yawTol;
      cp.standstillThreshold = 0.2;
      ctrl.getSub().executeTracking.setParam(cp);

      apa::ApaControl::Input in{};
      in.feedback.valid = true;
      in.feedback.timestamp = 100.0;
      in.feedback.gear = path.gear[0];
      in.decisionContext.allowTracking = true;
      in.decisionContext.pathVersion = 1;
      in.environment.environmentValid = true;
      in.path = path;

      std::uint64_t fid = 1;
      apa::ApaControl::Output out{};
      // Approach along the actual 44-pt ApaPlanning waypoints (points 0..42)
      for (int i = 0; i < last; ++i) {
        in.feedback.timestamp += 0.02;
        in.feedback.vehicleX = path.pointX[i];
        in.feedback.vehicleY = path.pointY[i];
        in.feedback.vehicleYaw = path.pointYaw[i];
        in.feedback.speed = 0.0;
        in.feedback.standstill = true;
        in.feedback.standstillDuration = 0.05;
        if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
        ctrl.run(in, out);
        CHECK(out.errorCode == 0 && !out.emergencyTriggered,
              "R1 walking real 44-pt path waypoints must not false-trigger 306");
      }

      // Arrive at terminal point laterally offset outside distTol while nearest==43 (targetSpeed[43]==0)
      // Pre-dwell (0.10 s): must hold calmly without 306
      in.feedback.timestamp += 0.02;
      in.feedback.vehicleX = path.pointX[last];
      in.feedback.vehicleY = path.pointY[last] + tc.latErrM;
      in.feedback.vehicleYaw = path.pointYaw[last];
      in.feedback.standstillDuration = 0.10;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !out.emergencyTriggered && !out.trackingFinished &&
            out.actuatorCmd.brakePedal == 1.0 && !out.committedProjectionValid,
            "R1 pre-dwell at terminal lateral stall holds calmly with err=0");

      // Confirmed dwell (0.25 s): independent segmentEndStall protection MUST trigger 306!
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration = 0.25;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      std::cout << "  R1 (" << (useNative ? "native" : "offline") << ", " << tc.tag
                << "): err=" << out.errorCode << ",emg=" << out.emergencyTriggered
                << ",gearCmd=" << out.actuatorCmd.gearCommand << ",brk=" << out.actuatorCmd.brakePedal
                << ",thr=" << out.actuatorCmd.throttlePedal << ",proj=" << out.committedProjectionValid << "\n";
      CHECK(out.errorCode == 306 && out.emergencyTriggered && !out.trackingFinished &&
            !out.controlCmd.controlActive && out.controlCmd.emergencyBrake &&
            out.actuatorCmd.gearCommand == in.feedback.gear && out.actuatorCmd.brakePedal == 1.0 &&
            out.actuatorCmd.throttlePedal == 0.0 && !out.committedProjectionValid,
            "R1 real 44-pt terminal targetSpeed==0 lateral stall exits cleanly via 306");
    }
  }

  // R1c: Normal tracking & completion along real 44-pt ApaPlanning path (both Offline & Native) -> zero false 306!
  for (const bool useNative : {false, true}) {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    cp.goalYawTolerance = kTwoDegRad;
    ctrl.getSub().executeTracking.setParam(cp);

    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 200.0;
    in.feedback.gear = path.gear[0];
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = path;

    std::uint64_t fid = 1;
    apa::ApaControl::Output out{};
    for (int i = 0; i <= last; ++i) {
      in.feedback.timestamp += 0.02;
      in.feedback.vehicleX = path.pointX[i];
      in.feedback.vehicleY = path.pointY[i];
      in.feedback.vehicleYaw = path.pointYaw[i];
      in.feedback.speed = (i == last) ? 0.0 : 0.35;
      in.feedback.standstill = (i == last);
      in.feedback.standstillDuration = (i == last) ? 0.25 : 0.0;
      if (useNative) attachNativeProfile(in.feedback, fid++, in.feedback.speed);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !out.emergencyTriggered,
            "R1c normal tracking along real 44-pt path has zero false 306");
    }
    CHECK(out.trackingFinished && out.errorCode == 0,
          "R1c arriving on real 44-pt path endpoint completes cleanly");
  }
}

// =========================================================================
// [NEW R2] Intermediate Segment Cusp Stall Independent of proposeNative
// =========================================================================
void testAfter_R2_cuspStallIndependentOfProposeNative() {
  std::cout << "\n=== [R2] Intermediate Cusp Zero-Speed Stall (Forbids Wrong Shift, Triggers 306, Offline & Native) ===\n";
  const auto drPath = makeTwoSegmentDRPath(true);  // targetSpeed[10] == 0.0!
  for (const bool useNative : {false, true}) {
    apa::ApaControl ctrl;
    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 300.0;
    in.feedback.gear = 1;
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = drPath;

    std::uint64_t fid = 1;
    apa::ApaControl::Output out{};
    // Drive along D segment points 0..9 cleanly
    for (int i = 0; i <= 9; ++i) {
      in.feedback.timestamp += 0.02;
      in.feedback.vehicleX = drPath.pointX[i];
      in.feedback.vehicleY = drPath.pointY[i];
      in.feedback.vehicleYaw = drPath.pointYaw[i];
      in.feedback.speed = 0.0;
      in.feedback.standstill = true;
      in.feedback.standstillDuration = 0.05;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0, "R2 approach cusp cleanly");
    }

    // Stop at x=2.00, y=0.12 (distance to cusp idx 11 = 0.12 > cuspTolerance 0.10 -> !waitingAtCusp, nearest=10=segmentEnd, targetSpeed[10]=0)
    in.feedback.timestamp += 0.02;
    in.feedback.vehicleX = 2.00;
    in.feedback.vehicleY = 0.12;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.25;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    ctrl.run(in, out);
    std::cout << "  R2 (" << (useNative ? "native" : "offline") << " cusp stall): err=" << out.errorCode
              << ",gearCmd=" << out.actuatorCmd.gearCommand << ",brk=" << out.actuatorCmd.brakePedal
              << ",proj=" << out.committedProjectionValid << "\n";
    CHECK(out.errorCode == 306 && out.emergencyTriggered && !out.trackingFinished &&
          out.actuatorCmd.gearCommand == 1 && out.actuatorCmd.brakePedal == 1.0 &&
          out.actuatorCmd.throttlePedal == 0.0 && !out.committedProjectionValid,
          "R2 cusp stall outside cuspTolerance forbids wrong shift to R and triggers 306");
  }
}

// =========================================================================
// [NEW R3] Short Path / Unstarted / Waiting-to-Shift Must NOT False-Trigger 306 (Codex Req 3)
// =========================================================================
void testAfter_R3_shortPathUnshiftedNoFalse306() {
  std::cout << "\n=== [R3] Short 5cm Path / Wrong Actual Gear / Unstarted Dwell Must NOT Trigger 306 ===\n";
  const auto shortPath = makeStraightPath(1, 5, 4.95, 5.00, true);  // 5 cm D path, targetSpeed[end]=0

  for (const bool useNative : {false, true}) {
    // R3a: Exact Codex Req 3 scenario: target gear D(1), actual gear R(2), yaw err 0.06 rad, dwell=0.30s
    {
      apa::ApaControl ctrl;
      apa::ApaControl::Input in{};
      in.feedback.valid = true;
      in.feedback.timestamp = 400.0;
      in.feedback.vehicleX = 4.95;
      in.feedback.vehicleY = 0.0;
      in.feedback.vehicleYaw = 0.06;  // > 0.05 rad
      in.feedback.speed = 0.0;
      in.feedback.gear = 2;  // Actual gear R != D(1)!
      in.feedback.standstill = true;
      in.feedback.standstillDuration = 0.30;
      in.decisionContext.allowTracking = true;
      in.decisionContext.pathVersion = 1;
      in.environment.environmentValid = true;
      in.path = shortPath;
      if (useNative) attachNativeProfile(in.feedback, 1, 0.0);

      apa::ApaControl::Output out{};
      ctrl.run(in, out);
      std::cout << "  R3a (" << (useNative ? "native" : "offline") << " 5cm D-path in R gear, yaw=0.06): "
                << "err=" << out.errorCode << ",emg=" << out.emergencyTriggered
                << ",gearCmd=" << out.actuatorCmd.gearCommand << ",brk=" << out.actuatorCmd.brakePedal << "\n";
      CHECK(out.errorCode == 0 && !out.emergencyTriggered && !out.trackingFinished &&
            out.actuatorCmd.brakePedal == 1.0 && out.actuatorCmd.throttlePedal == 0.0 &&
            out.actuatorCmd.gearCommand == 2 && !out.committedProjectionValid,
            "R3a newly accepted 5cm short path in wrong gear R MUST NOT false-trigger 306 on frame 1");
    }

    // R3b: Same 5cm short path, already in gear D(1), but NOT travelled yet (at start 4.95 -> travelled=false)
    {
      apa::ApaControl ctrl;
      apa::ApaControl::Input in{};
      in.feedback.valid = true;
      in.feedback.timestamp = 410.0;
      in.feedback.vehicleX = 4.95;
      in.feedback.vehicleY = 0.0;
      in.feedback.vehicleYaw = 0.06;
      in.feedback.speed = 0.0;
      in.feedback.gear = 1;
      in.feedback.standstill = true;
      in.feedback.standstillDuration = 0.30;
      in.decisionContext.allowTracking = true;
      in.decisionContext.pathVersion = 1;
      in.environment.environmentValid = true;
      in.path = shortPath;
      if (useNative) attachNativeProfile(in.feedback, 1, 0.0);

      apa::ApaControl::Output out{};
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !out.emergencyTriggered && !out.trackingFinished &&
            out.actuatorCmd.brakePedal == 1.0,
            "R3b newly accepted unstarted short path (travelled=false) MUST NOT false-trigger 306 on frame 1");

      // After actually travelling >= 0.5 * 0.05 = 0.025m (say to x=4.98) and stopping with yaw=0.06 -> THEN 306 triggers!
      in.feedback.timestamp += 0.02;
      in.feedback.vehicleX = 4.98;
      if (useNative) attachNativeProfile(in.feedback, 2, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 306 && out.emergencyTriggered && out.actuatorCmd.brakePedal == 1.0,
            "R3b short path triggers 306 ONLY after travelled=true and stalled with bad yaw");
    }
  }
}

// =========================================================================
// [NEW R4] Two-Tier recoveryCycleCount Evaluation (Progress Reset vs Backstop)
// =========================================================================
void testAfter_R4_twoTierRecoveryCounters() {
  std::cout << "\n=== [R4] Two-Tier Recovery Counters (Progress Resets Consecutive Stall, Backstop Prevents Infinite Oscillation) ===\n";

  // R4a: Normal multi-obstacle task: 5 recoveries each moving >= 0.5m along path, then completes state=4!
  for (const bool useNative : {false, true}) {
    apa::ApaDecision dec;
    apa::ApaDecision::Input in{};
    apa::ApaDecision::Output out{};
    in.task = makeClearSlotHostInput().task;
    in.feedback.valid = true;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.5;
    in.feedback.gear = 1;
    in.feedback.timestamp = 10.0;
    std::uint64_t fid = 1;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    dec.run(in, out);  // native: 0->3 (rid=1); offline: 0->1

    for (int obs = 1; obs <= 5; ++obs) {
      if (useNative) {
        const auto rid = out.context.recoveryId;
        in.feedback.timestamp += 0.02;
        attachNativeProfile(in.feedback, fid++, 0.0, rid, true, 1, 0.5);
        in.pathReceived = false;
        in.emergencyTriggered = false;
        dec.run(in, out);
        CHECK(out.allowPlanning, "R4a native ack allows planning");
      }
      const double startX = 0.5 * (obs - 1);
      const double stopX = startX + 0.5;
      in.feedback.vehicleX = startX;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.plannedPath = makeStraightPath(1, 20, startX, 5.0);
      in.pathReceived = true;
      dec.run(in, out);
      CHECK(out.context.apaState == 2, "R4a enters state=2");

      // Advance >= 0.50m along path before hitting obstacle (emergencyTriggered=true)
      in.feedback.vehicleX = stopX;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.pathReceived = false;
      in.emergencyTriggered = true;
      dec.run(in, out);
      in.emergencyTriggered = false;
      CHECK(out.context.apaState == 3 &&
            dec.getSub().advanceState.getState().consecutiveStallRecoveries == 0 &&
            dec.getSub().advanceState.getState().totalRecoveryCycles == obs,
            "R4a obstacle after >=0.20m progress keeps consecutiveStallRecoveries=0, increments totalRecoveryCycles");

      if (!useNative) {
        in.feedback.timestamp += 0.02;
        dec.run(in, out);  // 3 -> 1
        CHECK(out.context.apaState == 1, "R4a offline returns to state=1");
      }
    }

    // 6th segment reaches target cleanly -> state=4 Completed!
    if (useNative) {
      const auto rid = out.context.recoveryId;
      in.feedback.timestamp += 0.02;
      attachNativeProfile(in.feedback, fid++, 0.0, rid, true, 1, 0.5);
      dec.run(in, out);
    }
    in.feedback.vehicleX = 2.5;
    in.feedback.timestamp += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
    in.plannedPath = makeStraightPath(1, 20, 2.5, 5.0);
    in.pathReceived = true;
    dec.run(in, out);
    CHECK(out.context.apaState == 2, "R4a final plan accepted");

    in.feedback.vehicleX = 4.96;
    in.feedback.vehicleYaw = 0.01;
    in.feedback.timestamp += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
    in.pathReceived = false;
    in.trackingFinished = true;
    dec.run(in, out);
    in.trackingFinished = false;
    CHECK(out.context.apaState == 4 && out.errorCode == 0,
          "R4a normal multi-obstacle task (5 recoveries with progress) completes cleanly instead of terminating at 4!");
  }

  // R4b: 4 consecutive zero-progress stalls (<0.20m & <0.10rad) -> exits at 4th stall (Offline & Native)
  // Also R4c: 2 progress recoveries then 4 consecutive no-progress stalls -> exits at consecutive=4, total=6!
  for (const bool useNative : {false, true}) {
    apa::ApaDecision dec;
    apa::ApaDecision::Input in{};
    apa::ApaDecision::Output out{};
    in.task = makeClearSlotHostInput().task;
    in.feedback.valid = true;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.5;
    in.feedback.gear = 1;
    in.feedback.timestamp = 20.0;
    std::uint64_t fid = 1;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    dec.run(in, out);

    // 2 progress cycles first (0 -> 0.5 -> 1.0)
    for (int p = 1; p <= 2; ++p) {
      if (useNative) {
        in.feedback.timestamp += 0.02;
        attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
        dec.run(in, out);
      }
      const double sx = 0.5 * (p - 1);
      in.feedback.vehicleX = sx;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.plannedPath = makeStraightPath(1, 20, sx, 5.0);
      in.pathReceived = true;
      dec.run(in, out);
      in.feedback.vehicleX = sx + 0.5;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.pathReceived = false;
      in.emergencyTriggered = true;
      dec.run(in, out);
      in.emergencyTriggered = false;
      CHECK(dec.getSub().advanceState.getState().consecutiveStallRecoveries == 0 && dec.getSub().advanceState.getState().totalRecoveryCycles == p,
            "R4c progress cycle keeps consecutive=0");
      if (!useNative) { in.feedback.timestamp += 0.02; dec.run(in, out); }
    }

    // Now 4 consecutive no-progress stalls at x=1.0 -> must exit cleanly on 4th stall!
    for (int s = 1; s <= 4; ++s) {
      if (useNative) {
        in.feedback.timestamp += 0.02;
        attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
        dec.run(in, out);
      }
      in.feedback.vehicleX = 1.00;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.plannedPath = makeStraightPath(1, 20, 1.0, 5.0);
      in.pathReceived = true;
      dec.run(in, out);
      in.feedback.vehicleX = 1.05;  // < 0.20m -> no progress!
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, out.context.recoveryId, true, 1, 0.5);
      in.pathReceived = false;
      in.emergencyTriggered = true;
      dec.run(in, out);
      in.emergencyTriggered = false;
      if (s < 4) {
        CHECK(out.context.apaState == 3 && dec.getSub().advanceState.getState().consecutiveStallRecoveries == s &&
              dec.getSub().advanceState.getState().totalRecoveryCycles == 2 + s,
              "R4c consecutive stall 1..3 enters state=3");
        if (!useNative) { in.feedback.timestamp += 0.02; dec.run(in, out); }
      } else {
        CHECK(out.context.apaState == 5 && out.errorCode == 201 &&
              dec.getSub().advanceState.getState().consecutiveStallRecoveries == 4 &&
              dec.getSub().advanceState.getState().totalRecoveryCycles == 6,
              "R4c 4th consecutive no-progress stall exits to state=5, errorCode=201");
      }
    }

    // R4e: new taskId resets both counters cleanly
    in.task.taskId = 2009;
    in.feedback.timestamp += 0.02;
    in.feedback.vehicleX = 0.0;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0, 0, false, 0, 0.0);
    dec.run(in, out);
    CHECK(dec.getSub().advanceState.getState().consecutiveStallRecoveries == 0 && dec.getSub().advanceState.getState().totalRecoveryCycles == 0 &&
          out.errorCode == 0,
          "R4e new taskId clears both recovery counters");
  }

  // R4d: Long oscillation backstop: 12 recoveries with progress never completing -> exits cleanly at 12th!
  {
    apa::ApaDecision dec;
    apa::ApaDecision::Input in{};
    apa::ApaDecision::Output out{};
    in.task = makeClearSlotHostInput().task;
    in.feedback.valid = true;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.5;
    in.feedback.gear = 1;
    in.feedback.timestamp = 30.0;
    dec.run(in, out);
    for (int c = 1; c <= 12; ++c) {
      const double a = (c % 2 == 1) ? 0.0 : 1.0;
      const double b = (c % 2 == 1) ? 1.0 : 0.0;
      in.feedback.vehicleX = a;
      in.feedback.timestamp += 0.02;
      in.plannedPath = makeStraightPath(1, 20, a, 5.0);
      in.pathReceived = true;
      dec.run(in, out);
      in.feedback.vehicleX = b;
      in.feedback.timestamp += 0.02;
      in.pathReceived = false;
      in.emergencyTriggered = true;
      dec.run(in, out);
      in.emergencyTriggered = false;
      if (c < 12) {
        CHECK(out.context.apaState == 3, "R4d oscillation cycles 1..11 enter state=3");
        in.feedback.timestamp += 0.02;
        dec.run(in, out);
      } else {
        CHECK(out.context.apaState == 5 && out.errorCode == 201 &&
              dec.getSub().advanceState.getState().consecutiveStallRecoveries == 0 &&
              dec.getSub().advanceState.getState().totalRecoveryCycles == 12,
              "R4d 12th recovery hits totalRecoveryCycles backstop -> state=5, errorCode=201");
      }
    }
  }
}

// =========================================================================
// [NEW R5] Strict In-Place Replanning in C6a (Offline) & C6b (Native)
//   - Keep EXACT 306 pose (4.95, 0.0, 0.06): ZERO car move, ZERO fallback path!
// =========================================================================
void testAfter_R5_strictInPlaceReplanningC6() {
  std::cout << "\n=== [R5] Strict In-Place Replanning from Exact 306 Pose (4.95, 0.0, 0.06) [Offline & Native] ===\n";

  // C6a: Offline ApaSystem full closed loop with real ApaPlanning (initial + strict in-place replan!)
  {
    FixedHarness h;
    h.applyUnifiedTol(0.10, kTwoDegRad, 0.2);
    auto base = makeClearSlotHostInput();

    auto oPlan1 = h.step(base.feedback, base.task, base.environment, true, true);
    if (!verifyAlignedPlanContract(oPlan1.planningSuccess, oPlan1.plannedPath, oPlan1.planningDiag,
                                   "C6a initial")) {
      return;
    }

    base.feedback.timestamp += 0.02;
    auto oAcc1 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oAcc1.decisionContext.apaState == 2 && oAcc1.decisionContext.pathVersion == 1,
          "C6a accepts real path v1");

    // Stop at exact pose (4.95, 0.0, 0.06) -> 306
    base.feedback.timestamp += 0.02;
    base.feedback.vehicleX = 4.95;
    base.feedback.vehicleY = 0.0;
    base.feedback.vehicleYaw = 0.06;
    base.feedback.speed = 0.0;
    base.feedback.standstill = true;
    base.feedback.standstillDuration = 0.25;
    auto o306 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(o306.controlErrorCode == 306 && o306.emergencyTriggered && !o306.trackingFinished,
          "C6a triggers 306 at exact (4.95, 0.0, 0.06)");

    base.feedback.timestamp += 0.02;
    auto oRec = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oRec.decisionContext.apaState == 3, "C6a enters state=3");

    // Strict in-place replan at EXACT (4.95, 0.0, 0.06) — ZERO vehicle movement!
    base.feedback.timestamp += 0.02;
    base.feedback.standstillDuration = 0.30;
    auto oReplan = h.step(base.feedback, base.task, base.environment, true, false);
    std::cout << "  C6a in-place replan @ (4.95, 0.0, 0.06): state=" << oReplan.decisionContext.apaState
              << ", allowPlan=" << oReplan.allowPlanning
              << ", planOk=" << oReplan.planningSuccess
              << ", planErr=" << oReplan.planningErrorCode
              << ", pts=" << oReplan.plannedPath.pointCount << "\n";
    const bool replanOk = oReplan.decisionContext.apaState == 1 && oReplan.allowPlanning &&
                          oReplan.planningSuccess && isValidPathCount(oReplan.plannedPath, 2);
    CHECK(replanOk,
          "C6a real ApaPlanning succeeds strictly in-place at exact 306 pose (4.95, 0.0, 0.06)");
    if (!replanOk) {
      return;
    }

    const auto replanPath = oReplan.plannedPath;
    base.feedback.timestamp += 0.02;
    auto oAcc2 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oAcc2.decisionContext.apaState == 2 && oAcc2.decisionContext.pathVersion == 2,
          "C6a accepts real in-place replanned path v2");

    // Follow waypoints of replanPath cleanly to completion (track standstill/gear at cusps & goal)
    std::cout << "  C6a replanPath pts=" << replanPath.pointCount
              << " segs=" << replanPath.segmentCount << "\n";
    for (int i = 0; i < replanPath.pointCount; ++i) {
      std::cout << "    pt[" << i << "]=(" << replanPath.pointX[i] << "," << replanPath.pointY[i]
                << "," << replanPath.pointYaw[i] << ",g=" << replanPath.gear[i]
                << ",odo=" << replanPath.signedIntervalDistance[i] << ",spd=" << replanPath.targetSpeed[i] << ")\n";
    }
    bool sawFinished = false;
    bool completed = false;
    for (int i = 0; i < replanPath.pointCount && !completed; ++i) {
      const bool isLast = (i == replanPath.pointCount - 1);
      base.feedback.timestamp += 0.02;
      base.feedback.vehicleX = replanPath.pointX[i];
      base.feedback.vehicleY = replanPath.pointY[i];
      base.feedback.vehicleYaw = replanPath.pointYaw[i];
      base.feedback.gear = replanPath.gear[i];
      base.feedback.standstill = true;
      base.feedback.standstillDuration = isLast ? 0.25 : 0.22;
      auto oStep = h.step(base.feedback, base.task, base.environment, true, false);
      std::cout << "    C6a step[" << i << "]: state=" << oStep.decisionContext.apaState
                << ",trkFin=" << oStep.trackingFinished << ",ctrlErr=" << oStep.controlErrorCode
                << ",emg=" << oStep.emergencyTriggered
                << ",tgtGear=" << oStep.controlCmd.targetGear << ",gearCmd=" << oStep.actuatorCmd.gearCommand << "\n";
      if (oStep.trackingFinished && oStep.controlErrorCode == 0 && !oStep.emergencyTriggered) {
        sawFinished = true;
      }
      if (oStep.decisionContext.apaState == 4) {
        completed = true;
      }
    }
    if (!completed) {
      base.feedback.timestamp += 0.02;
      auto oDone = h.step(base.feedback, base.task, base.environment, true, false);
      std::cout << "    C6a final step: state=" << oDone.decisionContext.apaState
                << ",decErr=" << oDone.decisionErrorCode << "\n";
      completed = (oDone.decisionContext.apaState == 4 && oDone.decisionErrorCode == 0);
    }
    CHECK(sawFinished, "C6a arrives cleanly at endpoint of real in-place replanned path");
    CHECK(completed, "C6a offline completes state=4 after strict in-place replanning!");
  }

  // C6b: Native ApaSystem full closed loop with strict in-place replanning at EXACT (4.95, 0.0, 0.06)!
  {
    FixedHarness h;
    h.applyUnifiedTol(0.10, kTwoDegRad, 0.2);
    auto base = makeClearSlotHostInput();
    base.environment.liveScene.present = true;
    std::uint64_t fid = 1;

    base.feedback.timestamp = 80.0;
    attachNativeProfile(base.feedback, fid, 0.0);
    base.environment.liveScene.version = fid++;
    auto o0 = h.step(base.feedback, base.task, base.environment, true, true);
    CHECK(o0.decisionContext.apaState == 3 && o0.decisionContext.recoveryId == 1, "C6b init id=1");

    base.feedback.timestamp += 0.02;
    attachNativeProfile(base.feedback, fid, 0.0, 1, true, 1, 0.30);
    base.environment.liveScene.version = fid++;
    auto oP1 = h.step(base.feedback, base.task, base.environment, true, false);
    if (!verifyAlignedPlanContract(oP1.planningSuccess && oP1.allowPlanning, oP1.plannedPath,
                                   oP1.planningDiag, "C6b initial")) {
      return;
    }
    const auto path1 = oP1.plannedPath;

    base.feedback.timestamp += 0.02;
    attachNativeProfile(base.feedback, fid, 0.0, 1, true, 1, 0.32);
    base.environment.liveScene.version = fid++;
    auto oTrack1 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oTrack1.decisionContext.apaState == 2 && oTrack1.decisionContext.pathVersion == 1, "C6b track v1");

    // Walk along path1 continuously, then arrive & stop at exact (4.95, 0.0, 0.06)
    for (int i = 1; i < path1.pointCount - 1; ++i) {
      base.feedback.timestamp += 0.02;
      base.feedback.vehicleX = path1.pointX[i];
      base.feedback.vehicleY = path1.pointY[i];
      base.feedback.vehicleYaw = path1.pointYaw[i];
      base.feedback.standstill = true;
      base.feedback.standstillDuration = 0.05;
      attachNativeProfile(base.feedback, fid, 0.0, 1, true, 1, 0.05);
      base.environment.liveScene.version = fid++;
      h.step(base.feedback, base.task, base.environment, true, false);
    }

    base.feedback.timestamp += 0.02;
    base.feedback.vehicleX = 4.95;
    base.feedback.vehicleY = 0.0;
    base.feedback.vehicleYaw = 0.06;
    base.feedback.standstill = true;
    base.feedback.standstillDuration = 0.25;
    attachNativeProfile(base.feedback, fid, 0.0, 1, true, 1, 0.25);
    base.environment.liveScene.version = fid++;
    auto o306 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(o306.controlErrorCode == 306 && o306.emergencyTriggered && !o306.trackingFinished,
          "C6b native 306 at exact (4.95, 0.0, 0.06)");

    base.feedback.timestamp += 0.02;
    attachNativeProfile(base.feedback, fid, 0.0, 1, true, 1, 0.27);
    base.environment.liveScene.version = fid++;
    auto oRec = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oRec.decisionContext.apaState == 3 && oRec.decisionContext.recoveryId == 2 &&
          !oRec.allowPlanning, "C6b enters recoveryId=2");

    // STRICT IN-PLACE REPLAN at EXACT (4.95, 0.0, 0.06) — ZERO move, ZERO fallback path!
    base.feedback.timestamp += 0.02;
    base.feedback.standstillDuration = 0.30;
    attachNativeProfile(base.feedback, fid, 0.0, 2, true, 1, 0.30);
    base.environment.liveScene.version = fid++;
    auto oP2 = h.step(base.feedback, base.task, base.environment, true, false);
    std::cout << "  C6b native in-place recovery replan @ (4.95, 0.0, 0.06): allowPlan=" << oP2.allowPlanning
              << ", reqRec=" << oP2.decisionContext.requestRecovery
              << ", planOk=" << oP2.planningSuccess
              << ", planErr=" << oP2.planningErrorCode
              << ", pts=" << oP2.plannedPath.pointCount
              << ", prefixLen=" << oP2.plannedPath.recoveryPrefixLength << "\n";
    CHECK(oP2.allowPlanning && oP2.decisionContext.requestRecovery &&
          oP2.planningSuccess && isValidPathCount(oP2.plannedPath, 2),
          "C6b real ClearanceRecoveryPlan succeeds strictly in-place at exact 306 pose (4.95, 0.0, 0.06)!");
    if (!oP2.allowPlanning || !oP2.planningSuccess || !isValidPathCount(oP2.plannedPath, 2)) {
      return;
    }

    const auto path2 = oP2.plannedPath;
    base.feedback.timestamp += 0.02;
    attachNativeProfile(base.feedback, fid, 0.0, 2, true, 1, 0.32);
    base.environment.liveScene.version = fid++;
    auto oTrack2 = h.step(base.feedback, base.task, base.environment, true, false);
    CHECK(oTrack2.decisionContext.apaState == 2 && oTrack2.decisionContext.pathVersion == 2,
          "C6b native accepts real in-place path2 (pathVersion=2)");

    // Note: if path2 enters within dist/yaw tolerance slightly before final index, Decision finishes into state=4 cleanly
    bool sawFinished2 = false;
    bool completed2 = false;
    for (int i = 0; i < path2.pointCount && !completed2; ++i) {
      const bool isLast = (i == path2.pointCount - 1);
      base.feedback.timestamp += 0.02;
      base.feedback.vehicleX = path2.pointX[i];
      base.feedback.vehicleY = path2.pointY[i];
      base.feedback.vehicleYaw = path2.pointYaw[i];
      base.feedback.gear = path2.gear[i];
      base.feedback.speed = 0.0;
      base.feedback.standstill = true;
      base.feedback.standstillDuration = isLast ? 0.25 : 0.22;
      attachNativeProfile(base.feedback, fid, 0.0, 2, true, 1, base.feedback.standstillDuration);
      base.environment.liveScene.version = fid++;
      auto oStep = h.step(base.feedback, base.task, base.environment, true, false);
      if (oStep.trackingFinished && oStep.controlErrorCode == 0 && !oStep.emergencyTriggered) {
        sawFinished2 = true;
      }
      if (oStep.decisionContext.apaState == 4 && oStep.decisionErrorCode == 0) {
        completed2 = true;
      }
    }
    if (!completed2) {
      base.feedback.timestamp += 0.02;
      attachNativeProfile(base.feedback, fid, 0.0, 2, true, 1, 0.27);
      base.environment.liveScene.version = fid++;
      auto oDone = h.step(base.feedback, base.task, base.environment, true, false);
      completed2 = (oDone.decisionContext.apaState == 4 && oDone.decisionErrorCode == 0);
    }
    CHECK(sawFinished2, "C6b native arrives cleanly at endpoint of real in-place replanned path2");
    CHECK(completed2, "C6b native completes state=4 after strict in-place recovery replanning!");
  }
}

// Keep prior regression suites A / B / C1 / C2 / C3-closed / C4 cleanly in the same binary
void testAfter_priorCoreRegressions() {
  std::cout << "\n=== [CORE A/B/C1-C4] Unified Tolerances, Shift Floor >=0.20s, Native Launch & Replay ===\n";

  // Suite B quick check (5cm, 0.04 rad = 2.29 deg under 0.10m / 2 deg)
  {
    FixedHarness h;
    h.applyUnifiedTol(0.10, kTwoDegRad, 0.2);
    auto base = makeClearSlotHostInput();
    auto oPlan = h.step(base.feedback, base.task, base.environment, true, true);
    const bool corePlanOk = oPlan.planningSuccess && isValidPathCount(oPlan.plannedPath, 2);
    CHECK(corePlanOk, "Core plan ok");
    if (corePlanOk) {
      const auto& p1 = oPlan.plannedPath;
      base.feedback.timestamp += 0.02;
      h.step(base.feedback, base.task, base.environment, true, false);
      for (int i = 1; i < p1.pointCount - 1; ++i) {
        base.feedback.timestamp += 0.02;
        base.feedback.vehicleX = p1.pointX[i];
        base.feedback.vehicleY = p1.pointY[i];
        base.feedback.vehicleYaw = p1.pointYaw[i];
        base.feedback.standstillDuration = 0.05;
        h.step(base.feedback, base.task, base.environment, true, false);
      }
      base.feedback.timestamp += 0.02;
      base.feedback.vehicleX = 4.95;
      base.feedback.vehicleY = 0.0;
      base.feedback.vehicleYaw = 0.04;
      base.feedback.standstill = true;
      base.feedback.standstillDuration = 0.25;
      auto o306 = h.step(base.feedback, base.task, base.environment, true, false);
      base.feedback.timestamp += 0.02;
      auto oRec = h.step(base.feedback, base.task, base.environment, true, false);
      CHECK(o306.controlErrorCode == 306 && o306.emergencyTriggered &&
            o306.actuatorCmd.brakePedal == 1.0 && oRec.decisionContext.apaState == 3,
            "Unified 0.10m/2deg 5cm/0.04rad exits via 306 -> state=3 without deadlock");
    }
  }

  // Standstill threshold alignment: 0.5s waits at 0.30s, finishes at 0.55s; shift floor stays >=0.20s at 0.1s
  {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.standstillThreshold = 0.1;
    ctrl.getSub().executeTracking.setParam(cp);
    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 20.0;
    in.feedback.vehicleX = 1.95;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.decisionContext.allowTracking = true;
    in.environment.environmentValid = true;
    in.path = makeTwoSegmentDRPath(true);
    apa::ApaControl::Output out{};
    in.feedback.standstillDuration = 0.15;
    ctrl.run(in, out);
    CHECK(out.errorCode == 0 && out.actuatorCmd.gearCommand == 1 && out.actuatorCmd.brakePedal == 1.0,
          "Shift dwell >= 0.20s floor holds even when standstillThreshold=0.1s");
    in.feedback.timestamp += 0.02;
    in.feedback.standstillDuration = 0.20;
    ctrl.run(in, out);
    CHECK(out.errorCode == 0 && out.actuatorCmd.gearCommand == 2 && out.actuatorCmd.brakePedal == 1.0,
          "Shift permits D->R cleanly at 0.20s");
  }

  // C1 Native LaunchHold ramp + helper parity
  {
    apa::ApaControl ctrlRun, ctrlHelp;
    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 10.0;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.3;
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = makeStraightPath(1, 26, 0.0, 5.0, true);
    apa::control::NativeLongitudinalFeedback sample{APA_VEHICLE_PROFILE_ID, 0.0, 0.0, 0.0, 0.02, 0.9};
    bool cleanDrive = false;
    for (int k = 0; k < 40; ++k) {
      in.feedback.timestamp = 10.0 + 0.02 * k;
      attachNativeProfile(in.feedback, static_cast<std::uint64_t>(k + 1), 0.0);
      apa::ApaControl::Output o1{}, o2{};
      ctrlRun.run(in, o1);
      apa::control::runControlWithNativeLongitudinal(ctrlHelp, in, sample, o2);
      CHECK(o1.errorCode == 0 && o1.committedProjectionValid && o1.actuatorCmd.throttlePedal > 0.0 &&
            std::abs(o1.actuatorCmd.throttlePedal - o2.actuatorCmd.throttlePedal) < 1e-9,
            "Native LaunchHold drive matches runControlWithNativeLongitudinal");
      if (o1.actuatorCmd.brakePedal == 0.0 && o1.actuatorCmd.throttlePedal > 0.0) cleanDrive = true;
    }
    CHECK(cleanDrive, "Native LaunchHold releases brake cleanly");
  }

  // C4 Replay idempotency on 306
  {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    ctrl.getSub().executeTracking.setParam(cp);
    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 70.0;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.05;
    in.decisionContext.allowTracking = true;
    in.environment.environmentValid = true;
    in.path = generateReal44PointPath();
    if (isValidPathCount(in.path, 2)) {
      apa::ApaControl::Output o1{}, o2{};
      for (int i = 0; i < in.path.pointCount - 1; ++i) {
        in.feedback.timestamp += 0.02;
        in.feedback.vehicleX = in.path.pointX[i];
        in.feedback.vehicleY = in.path.pointY[i];
        in.feedback.vehicleYaw = in.path.pointYaw[i];
        ctrl.run(in, o1);
      }
      in.feedback.timestamp += 0.02;
      in.feedback.vehicleX = 5.0;
      in.feedback.vehicleY = 0.12;
      in.feedback.vehicleYaw = 0.0;
      in.feedback.standstillDuration = 0.25;
      ctrl.run(in, o1);
      ctrl.run(in, o2);
      CHECK(o1.errorCode == 306 && o2.errorCode == 306 && o1.emergencyTriggered && o2.emergencyTriggered,
            "Same-timestamp repeat on 306 returns cached 306 idempotently");
    } else {
      CHECK(false, "C4 skipped safely because aligned path is invalid");
    }
  }
}

apa::ParkingPathData make5cmDPath() {
  apa::ParkingPathData p{};
  p.planOk = true;
  p.pathType = 1;
  p.segmentCount = 1;
  p.totalLength = 0.05;
  p.pointCount = 2;
  p.pointX[0] = 4.95;
  p.pointX[1] = 5.00;
  p.gear[0] = 1;
  p.gear[1] = 1;
  p.targetSpeed[0] = 0.3;
  p.targetSpeed[1] = 0.0;
  p.signedIntervalDistance[0] = 0.05;
  return p;
}

// Helper: step real ApaPlanning 5-pt R->D->R path from (4.95,0,0.06)->(5,0,0) up to confirmed R at cusp pt[3].
bool setupReal5PtAtCusp3(FixedHarness& h,
                         bool useNative,
                         double& t,
                         std::uint64_t& fid,
                         apa::runtime::ApaRuntimeHost::Input& base,
                         apa::ParkingPathData& plannedOut) {
  h.applyUnifiedTol(0.10, kTwoDegRad, 0.20);
  base = makeClearSlotHostInput();
  if (useNative) base.environment.liveScene.present = true;
  base.feedback.vehicleX = 4.95;
  base.feedback.vehicleY = 0.0;
  base.feedback.vehicleYaw = 0.06;
  base.feedback.gear = 2;
  base.feedback.speed = 0.0;
  base.feedback.standstill = true;
  base.feedback.standstillDuration = 0.25;
  t = 100.0;
  fid = 1;

  auto nextFb = [&](double x, double y, double yaw, int gear, double speed, bool stationary, double dwell,
                    std::uint64_t rid = 0, bool stopConf = false, std::uint64_t sid = 0) {
    t += 0.02;
    auto fb = base.feedback;
    fb.timestamp = t;
    fb.vehicleX = x;
    fb.vehicleY = y;
    fb.vehicleYaw = yaw;
    fb.gear = gear;
    fb.speed = speed;
    fb.standstill = stationary;
    fb.standstillDuration = dwell;
    if (useNative) {
      base.environment.liveScene.version = fid;
      attachNativeProfile(fb, fid++, std::abs(speed), rid, stopConf, sid, dwell);
    }
    return fb;
  };

  apa::ApaSystem::Output out{};
  if (useNative) {
    out = h.step(nextFb(4.95, 0.0, 0.06, 2, 0.0, true, 0.25), base.task, base.environment, true, false);
    CHECK(out.decisionContext.apaState == 3 && out.decisionContext.recoveryId == 1,
          "S1 setup native enters state=3");
    out = h.step(nextFb(4.95, 0.0, 0.06, 2, 0.0, true, 0.30, 1, true, 1), base.task, base.environment, true, false);
  } else {
    out = h.step(nextFb(4.95, 0.0, 0.06, 2, 0.0, true, 0.25), base.task, base.environment, true, false);
  }
  plannedOut = out.plannedPath;
  const bool planReady = out.allowPlanning && out.planningSuccess && isValidPathCount(plannedOut, 5);
  CHECK(planReady, "S1 real ApaPlanning succeeds with >=5 valid points");
  if (!planReady) {
    return false;
  }
  const bool gearSeqOk = plannedOut.pointCount == 5 && plannedOut.gear[0] == 2 &&
                         plannedOut.gear[1] == 1 && plannedOut.gear[2] == 1 &&
                         plannedOut.gear[3] == 2 && plannedOut.gear[4] == 2;
  CHECK(gearSeqOk, "S1 real 5-pt path has R->D->R sequence");
  if (!gearSeqOk) {
    return false;
  }

  // Accept at pt[0]
  out = h.step(nextFb(4.95, 0.0, 0.06, 2, 0.0, true, 0.32, 1, true, 1), base.task, base.environment, true, false);
  CHECK(out.decisionContext.apaState == 2 && out.controlErrorCode == 0, "S1 enters state=2");

  // Segment 0 -> cusp pt[1], shift R->D
  out = h.step(nextFb(plannedOut.pointX[1], plannedOut.pointY[1], plannedOut.pointYaw[1], 2, 0.0, true, 0.22),
               base.task, base.environment, true, false);
  CHECK(out.actuatorCmd.gearCommand == 1 && out.controlErrorCode == 0, "S1 cusp pt[1] requests D");
  out = h.step(nextFb(plannedOut.pointX[1], plannedOut.pointY[1], plannedOut.pointYaw[1], 1, 0.0, true, 0.24),
               base.task, base.environment, true, false);
  CHECK(out.controlErrorCode == 0 && h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStartIndex == 1 &&
        !h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallTracking &&
        h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
        "S1 cusp pt[1] D confirmed resets segment stall timer");

  // Segment 1 -> pt[2] -> cusp pt[3], shift D->R
  out = h.step(nextFb(plannedOut.pointX[2], plannedOut.pointY[2], plannedOut.pointYaw[2], 1, 0.2, false, 0.0),
               base.task, base.environment, true, false);
  out = h.step(nextFb(plannedOut.pointX[3], plannedOut.pointY[3], plannedOut.pointYaw[3], 1, 0.0, true, 0.22),
               base.task, base.environment, true, false);
  CHECK(out.actuatorCmd.gearCommand == 2 && out.controlErrorCode == 0, "S1 cusp pt[3] requests R");
  out = h.step(nextFb(plannedOut.pointX[3], plannedOut.pointY[3], plannedOut.pointYaw[3], 2, 0.0, true, 0.24),
               base.task, base.environment, true, false);
  CHECK(out.controlErrorCode == 0 && h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStartIndex == 3 &&
        !h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallTracking &&
        h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
        "S1 cusp pt[3] R confirmed resets segment stall timer and enters seg 2");
  return true;
}

// =========================================================================
// [NEW S1] Real 5-pt R->D->R Final 6.93cm Segment:
//   S1a: yaw=0.01 rad completes cleanly (state=4)
//   S1b: yaw=0.04 rad stationary in place exits via 306->state=3 (NO teleport!)
// =========================================================================
void testAfter_S1_real5PtFinalShortSegment() {
  std::cout << "\n=== [S1] Real 5-pt R->D->R Final 6.93cm Segment (yaw=0.01 Complete & yaw=0.04 Stationary Exit) ===\n";

  for (const bool useNative : {false, true}) {
    // S1a: yaw = 0.01 rad (<= 2 deg), stationary at goal/segment end -> state=4 Complete
    {
      FixedHarness h;
      double t = 0.0;
      std::uint64_t fid = 1;
      apa::runtime::ApaRuntimeHost::Input base{};
      apa::ParkingPathData planned{};
      if (!setupReal5PtAtCusp3(h, useNative, t, fid, base, planned)) continue;

      auto stepAt = [&](double x, double y, double yaw, double dwell) {
        t += 0.02;
        auto fb = base.feedback;
        fb.timestamp = t;
        fb.vehicleX = x;
        fb.vehicleY = y;
        fb.vehicleYaw = yaw;
        fb.gear = 2;
        fb.speed = 0.0;
        fb.standstill = true;
        fb.standstillDuration = dwell;
        if (useNative) {
          base.environment.liveScene.version = fid;
          attachNativeProfile(fb, fid++, 0.0);
        }
        return h.step(fb, base.task, base.environment, false, false);
      };

      // Step once with yaw = 0.01 rad at pt[4] = (5.0, 0.0) & dwell = 0.22s -> trackingFinished & state=4
      auto o1 = stepAt(planned.pointX[4], planned.pointY[4], 0.01, 0.22);
      auto o2 = stepAt(planned.pointX[4], planned.pointY[4], 0.01, 0.24);
      std::cout << "  S1a (" << (useNative ? "native" : "offline") << " yaw=0.01): fin="
                << o1.trackingFinished << ", stateAfter=" << o2.decisionContext.apaState
                << ", err=" << o2.controlErrorCode << "\n";
      CHECK(o1.controlErrorCode == 0 && o1.trackingFinished && o2.decisionContext.apaState == 4,
            "S1a real 5-pt path with yaw=0.01 completes state=4 cleanly");
    }

    // S1b: yaw = 0.04 rad (> 2 deg), vehicle STRICTLY STATIONARY at cusp pt[3] -> NO false trigger frame 1, bounded 306->state=3 at 0.50s
    {
      FixedHarness h;
      double t = 0.0;
      std::uint64_t fid = 1;
      apa::runtime::ApaRuntimeHost::Input base{};
      apa::ParkingPathData planned{};
      if (!setupReal5PtAtCusp3(h, useNative, t, fid, base, planned)) continue;

      const double cuspX = planned.pointX[3];
      auto stepFixed = [&](double dwell, std::uint64_t rid = 0, bool stopConf = false, std::uint64_t sid = 0, bool syncPlan = false) {
        t += 0.02;
        auto fb = base.feedback;
        fb.timestamp = t;
        fb.vehicleX = cuspX;  // STRICTLY NO VEHICLE MOVEMENT
        fb.vehicleY = 0.0;
        fb.vehicleYaw = 0.04;
        fb.gear = 2;
        fb.speed = 0.0;
        fb.standstill = true;
        fb.standstillDuration = dwell;
        if (useNative) {
          base.environment.liveScene.version = fid;
          attachNativeProfile(fb, fid++, 0.0, rid, stopConf, sid, dwell);
        }
        return h.step(fb, base.task, base.environment, syncPlan, false);
      };

      // Frame 1 on final segment: inherited dwell=0.26, dt=0.02 -> segmentStallElapsed MUST be 0.0 and errorCode==0
      auto f1 = stepFixed(0.26);
      CHECK(f1.controlErrorCode == 0 && !f1.emergencyTriggered && f1.decisionContext.apaState == 2 &&
            h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallTracking &&
            std::abs(h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed) < 1e-9,
            "S1b frame 1 starts short-segment timer at 0.0s (no inherited cusp dwell/dt)");

      // Frames 2..25 (elapsed = 0.02..0.48s) remain braked in state=2 without 306
      for (int k = 2; k <= 25; ++k) {
        auto fk = stepFixed(0.24 + 0.02 * k);
        CHECK(fk.controlErrorCode == 0 && !fk.emergencyTriggered && fk.decisionContext.apaState == 2 &&
              fk.actuatorCmd.brakePedal == 1.0 && fk.actuatorCmd.gearCommand == 2 &&
              std::abs(h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed - 0.02 * (k - 1)) < 1e-9,
              "S1b accumulates only fresh valid frames up to 0.48s without premature 306");
      }

      // Frame 26 (elapsed = 0.50s): MUST exit via 306 -> emergencyTriggered=true, gear=2 held, brake=1.0
      auto f26 = stepFixed(0.76);
      std::cout << "  S1b (" << (useNative ? "native" : "offline") << " yaw=0.04 at f26/0.50s): err="
                << f26.controlErrorCode << ", emg=" << f26.emergencyTriggered
                << ", brk=" << f26.actuatorCmd.brakePedal << ", gear=" << f26.actuatorCmd.gearCommand
                << ", stallElapsed=" << h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed << "\n";
      CHECK(f26.controlErrorCode == 306 && f26.emergencyTriggered &&
            f26.actuatorCmd.brakePedal == 1.0 && f26.actuatorCmd.throttlePedal == 0.0 &&
            f26.actuatorCmd.gearCommand == 2 && !f26.committedProjectionValid,
            "S1b triggers 306 with full brake and gear hold at 0.50s fresh standstill");

      // Next frame: ApaDecision sees emergencyTriggered -> transitions state=3, control resets stall timer when !allowTracking
      auto f27 = stepFixed(0.78);
      CHECK(f27.decisionContext.apaState == 3 && !f27.decisionContext.allowTracking &&
            !h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallTracking &&
            h.sys.getSub().apaControl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
            "S1b transitions to decision state=3 and resets control segmentStallTracking/Elapsed on !allowTracking");

      // In-place recovery verification: ack stopConfirmed -> allowPlanning & in-place replan succeeds
      if (useNative) {
        const auto rid = f27.decisionContext.recoveryId;
        auto f28 = stepFixed(0.80, rid, true, 1, true);
        CHECK(f28.decisionContext.apaState == 3 && f28.allowPlanning && f28.planningSuccess,
              "S1b native recovery ack allows in-place replanning");
      } else {
        auto f28 = stepFixed(0.80, 0, false, 0, true);
        CHECK(f28.decisionContext.apaState == 1 && f28.allowPlanning && f28.planningSuccess,
              "S1b offline recovery transitions state=3->1 and allows in-place replanning");
      }
    }
  }
}

// =========================================================================
// [NEW S2] Newly Accepted 5cm Short Path in Mismatched Gear (fb=R, target=D, nearGoal=true, yaw=0.06)
// =========================================================================
void testAfter_S2_shortPathMismatchedGearBoundedExit() {
  std::cout << "\n=== [S2] Newly Accepted 5cm Short Path Mismatched Gear (Safe Hold + Bounded 306 Exit) ===\n";

  for (const bool useNative : {false, true}) {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    cp.goalYawTolerance = kTwoDegRad;
    cp.standstillThreshold = 0.20;
    ctrl.getSub().executeTracking.setParam(cp);

    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 500.0;
    in.feedback.vehicleX = 4.95;
    in.feedback.vehicleY = 0.0;
    in.feedback.vehicleYaw = 0.06;
    in.feedback.speed = 0.0;
    in.feedback.gear = 2;  // R while target path gear is D(1)
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.30;  // pre-existing standstill
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = make5cmDPath();

    apa::ApaControl::Output out{};
    // Frame 1: no frame-1 false 306, no unsafe shift when nearGoal=true, timer=0.0
    if (useNative) attachNativeProfile(in.feedback, 1, 0.0);
    ctrl.run(in, out);
    CHECK(out.errorCode == 0 && !out.emergencyTriggered && !out.trackingFinished &&
          out.actuatorCmd.brakePedal == 1.0 && out.actuatorCmd.gearCommand == 2 &&
          ctrl.getSub().executeTracking.getState().segmentStallTracking && ctrl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
          "S2 frame 1 holds brake & actual gear without false 306 or unsafe shift");

    // Frames 2..25 (dt=0.02 -> elapsed 0.02..0.48s)
    for (int k = 2; k <= 25; ++k) {
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration += 0.02;
      if (useNative) attachNativeProfile(in.feedback, static_cast<std::uint64_t>(k), 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && out.actuatorCmd.gearCommand == 2 && out.actuatorCmd.brakePedal == 1.0,
            "S2 holds mismatched gear safely prior to 0.50s timeout");
    }

    // Frame 26 (elapsed = 0.50s): bounded 306 exit while holding safe brake and gear=2
    in.feedback.timestamp += 0.02;
    in.feedback.standstillDuration += 0.02;
    if (useNative) attachNativeProfile(in.feedback, 26, 0.0);
    ctrl.run(in, out);
    std::cout << "  S2 (" << (useNative ? "native" : "offline") << " 5cm mismatched R!=D at 0.50s): err="
              << out.errorCode << ", emg=" << out.emergencyTriggered
              << ", gearCmd=" << out.actuatorCmd.gearCommand << ", brk=" << out.actuatorCmd.brakePedal << "\n";
    CHECK(out.errorCode == 306 && out.emergencyTriggered && out.actuatorCmd.brakePedal == 1.0 &&
          out.actuatorCmd.throttlePedal == 0.0 && out.actuatorCmd.gearCommand == 2,
          "S2 exits mismatched-gear short-path wait via 306 at 0.50s without unsafe shift");
  }
}

// =========================================================================
// [NEW S3] Normal Shifts Do Not False-Trigger Short-Segment Timeout
// =========================================================================
void testAfter_S3_normalShiftsNoFalseTimeout() {
  std::cout << "\n=== [S3] Normal Starting & Cusp Shifts Without False Timeout ===\n";

  for (const bool useNative : {false, true}) {
    // Starting shift N(0)->D(1) at 0.20s, then drives normally on two-segment path to cusp D->R shift
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    cp.goalYawTolerance = kTwoDegRad;
    cp.standstillThreshold = 0.20;
    ctrl.getSub().executeTracking.setParam(cp);

    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 600.0;
    in.feedback.vehicleX = 0.0;
    in.feedback.vehicleY = 0.0;
    in.feedback.vehicleYaw = 0.0;
    in.feedback.speed = 0.0;
    in.feedback.gear = 0;  // N -> must wait 0.20s then request D
    in.feedback.standstill = true;
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = makeTwoSegmentDRPath(true);

    apa::ApaControl::Output out{};
    std::uint64_t fid = 1;
    for (int k = 0; k < 12; ++k) {
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration = 0.02 * (k + 1);
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !ctrl.getSub().executeTracking.getState().segmentStallTracking,
            "S3 initial shift wait on normal segment does not engage short-segment timer");
      if (in.feedback.standstillDuration >= 0.20) {
        CHECK(out.actuatorCmd.gearCommand == 1, "S3 requests N->D at >=0.20s");
      }
    }
    // Confirm D gear and reach cusp x=2.0
    in.feedback.gear = 1;
    in.feedback.timestamp += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    ctrl.run(in, out);
    CHECK(out.errorCode == 0, "S3 drives normally after D confirmed");

    in.feedback.vehicleX = 2.0;
    in.feedback.standstillDuration = 0.25;
    in.feedback.timestamp += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    ctrl.run(in, out);
    CHECK(out.errorCode == 0 && out.actuatorCmd.gearCommand == 2 && !ctrl.getSub().executeTracking.getState().segmentStallTracking,
          "S3 normal cusp D->R shift requests R with clean timer");

    in.feedback.gear = 2;
    in.feedback.standstillDuration = 0.27;
    in.feedback.timestamp += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    ctrl.run(in, out);
    CHECK(out.errorCode == 0 && ctrl.getSub().executeTracking.getState().segmentStartIndex == 11 &&
          !ctrl.getSub().executeTracking.getState().segmentStallTracking && ctrl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
          "S3 cusp shift confirm advances segmentStartIndex=11 cleanly");
  }
}

// =========================================================================
// [NEW S4] 60 Duplicate Frames & Stale Frames Must Not Accumulate Timer
// =========================================================================
void testAfter_S4_duplicateAndStaleFramesNoAccumulate() {
  std::cout << "\n=== [S4] 60 Duplicate Frames & Stale Frames Do Not Advance Timer ===\n";

  for (const bool useNative : {false, true}) {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    cp.goalYawTolerance = kTwoDegRad;
    cp.standstillThreshold = 0.20;
    ctrl.getSub().executeTracking.setParam(cp);

    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 700.0;
    in.feedback.vehicleX = 4.95;
    in.feedback.vehicleYaw = 0.06;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.30;
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = make5cmDPath();

    std::uint64_t fid = 1;
    apa::ApaControl::Output out{};
    // 3 fresh frames -> elapsed = 0.04s
    for (int k = 0; k < 3; ++k) {
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0, "S4 fresh warmup frame");
    }
    CHECK(std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.04) < 1e-9, "S4 elapsed is 0.04s after 3 fresh frames");

    // Replay exact same frame 60 times (must NOT advance segmentStallElapsed)
    for (int d = 0; d < 60; ++d) {
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !out.emergencyTriggered &&
            std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.04) < 1e-9,
            "S4 duplicate frame returns cached output and leaves segmentStallElapsed unchanged");
    }

    // Stale (backward timestamp) frame must return errorCode=5 without modifying timer
    auto stale = in;
    stale.feedback.timestamp -= 0.02;
    ctrl.run(stale, out);
    CHECK(out.errorCode == 5 && std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.04) < 1e-9,
          "S4 backward timestamp reports error=5 without advancing timer");

    // Resume fresh frames until exact 0.50s mark
    for (int k = 0; k < 22; ++k) {
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0, "S4 resumes counting only fresh frames (<0.50s)");
    }
    in.feedback.timestamp += 0.02;
    in.feedback.standstillDuration += 0.02;
    if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
    ctrl.run(in, out);
    CHECK(out.errorCode == 306 && std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.50) < 1e-9,
          "S4 fires 306 only when accumulated fresh time reaches 0.50s");
  }
}

// =========================================================================
// [NEW S5] Timer Resets on pathVersion Change, !allowTracking, and resetTaskState
// =========================================================================
void testAfter_S5_timerResetsOnCuspPathVersionReset() {
  std::cout << "\n=== [S5] Timer Resets on pathVersion Change, !allowTracking & resetTaskState ===\n";

  for (const bool useNative : {false, true}) {
    // Helper lambda to run a control object up to 0.30s stall elapsed
    auto runToElapsed030 = [&](apa::ApaControl& ctrl, apa::ApaControl::Input& in, std::uint64_t& fid) {
      auto cp = ctrl.getSub().executeTracking.getParam();
      cp.goalDistTolerance = 0.10;
      cp.goalYawTolerance = kTwoDegRad;
      cp.standstillThreshold = 0.20;
      ctrl.getSub().executeTracking.setParam(cp);
      in = apa::ApaControl::Input{};
      in.feedback.valid = true;
      in.feedback.timestamp = 800.0;
      in.feedback.vehicleX = 4.95;
      in.feedback.vehicleYaw = 0.06;
      in.feedback.gear = 1;
      in.feedback.standstill = true;
      in.feedback.standstillDuration = 0.30;
      in.decisionContext.allowTracking = true;
      in.decisionContext.pathVersion = 1;
      in.environment.environmentValid = true;
      in.path = make5cmDPath();
      apa::ApaControl::Output out{};
      for (int k = 0; k < 16; ++k) {
        in.feedback.timestamp += 0.02;
        in.feedback.standstillDuration += 0.02;
        if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
        ctrl.run(in, out);
      }
      CHECK(std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.30) < 1e-9, "S5 setup reached 0.30s elapsed");
    };

    // S5a: pathVersion changes -> timer restarts cleanly from 0.0 on new pathVersion
    {
      apa::ApaControl ctrl;
      apa::ApaControl::Input in{};
      apa::ApaControl::Output out{};
      std::uint64_t fid = 1;
      runToElapsed030(ctrl, in, fid);

      in.decisionContext.pathVersion = 2;
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && ctrl.getSub().executeTracking.getState().segmentStallTracking &&
            std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed) < 1e-9,
            "S5a pathVersion change discards old 0.30s elapsed and starts new segment from 0.0");
    }

    // S5b: !allowTracking clears timer cleanly
    {
      apa::ApaControl ctrl;
      apa::ApaControl::Input in{};
      apa::ApaControl::Output out{};
      std::uint64_t fid = 1;
      runToElapsed030(ctrl, in, fid);

      in.decisionContext.allowTracking = false;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(!ctrl.getSub().executeTracking.getState().segmentStallTracking && ctrl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
            "S5b !allowTracking resets segmentStallTracking=false & segmentStallElapsed=0.0");
    }

    // S5c: resetTaskState clears timer cleanly
    {
      apa::ApaControl ctrl;
      apa::ApaControl::Input in{};
      apa::ApaControl::Output out{};
      std::uint64_t fid = 1;
      runToElapsed030(ctrl, in, fid);

      in.resetTaskState = true;
      in.decisionContext.allowTracking = false;
      in.feedback.timestamp += 0.02;
      if (useNative) attachNativeProfile(in.feedback, fid++, 0.0);
      ctrl.run(in, out);
      CHECK(!ctrl.getSub().executeTracking.getState().segmentStallTracking && ctrl.getSub().executeTracking.getState().segmentStallElapsed == 0.0,
            "S5c resetTaskState resets segmentStallTracking=false & segmentStallElapsed=0.0");
    }
  }
}

// =========================================================================
// [NEW S6] standstillThreshold = 0.8s Scaling (max(0.5, goalStandstillThreshold))
// =========================================================================
void testAfter_S6_standstillThreshold08Scaling() {
  std::cout << "\n=== [S6] Short-Segment Timeout Scales with standstillThreshold=0.8s ===\n";

  for (const bool useNative : {false, true}) {
    apa::ApaControl ctrl;
    auto cp = ctrl.getSub().executeTracking.getParam();
    cp.goalDistTolerance = 0.10;
    cp.goalYawTolerance = kTwoDegRad;
    cp.standstillThreshold = 0.80;
    ctrl.getSub().executeTracking.setParam(cp);

    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 900.0;
    in.feedback.vehicleX = 4.95;
    in.feedback.vehicleYaw = 0.06;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 1.00;  // pre-existing standstill >= 0.8s!
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = make5cmDPath();

    apa::ApaControl::Output out{};
    // Frames 1..40: elapsed = 0.00..0.78s -> MUST NOT trigger 306 even at 0.50s..0.78s!
    for (int k = 1; k <= 40; ++k) {
      in.feedback.timestamp += 0.02;
      in.feedback.standstillDuration += 0.02;
      if (useNative) attachNativeProfile(in.feedback, static_cast<std::uint64_t>(k), 0.0);
      ctrl.run(in, out);
      CHECK(out.errorCode == 0 && !out.emergencyTriggered,
            "S6 standstillThreshold=0.80s must not trigger 306 before 0.80s even if prior standstillDuration>=1.0s");
    }
    // Frame 41: elapsed = 0.80s -> NOW triggers 306!
    in.feedback.timestamp += 0.02;
    in.feedback.standstillDuration += 0.02;
    if (useNative) attachNativeProfile(in.feedback, 41, 0.0);
    ctrl.run(in, out);
    std::cout << "  S6 (" << (useNative ? "native" : "offline") << " thresh=0.80s at 0.80s): err="
              << out.errorCode << ", elapsed=" << ctrl.getSub().executeTracking.getState().segmentStallElapsed << "\n";
    CHECK(out.errorCode == 306 && out.emergencyTriggered &&
          std::abs(ctrl.getSub().executeTracking.getState().segmentStallElapsed - 0.80) < 1e-9,
          "S6 triggers 306 strictly when fresh segmentStallElapsed reaches 0.80s");
  }
}

// =========================================================================
// [NEW N1] Negative Bounds & Planning-Failure Guards (ASan/UBSan safe)
// =========================================================================
void testAfter_N1_invalidPathBoundsAndFailureGuards() {
  std::cout << "\n=== [N1] Invalid Path Bounds, Empty/Single/Negative/Over-Capacity & Planning-Failure Guards ===\n";

  // N1a: Real missing-quad planning failure (planningSuccess=false, pointCount=0)
  {
    apa::ApaPlanning planner;
    auto base = makeClearSlotHostInput();
    apa::ApaPlanningTraits::Input pin{};
    pin.feedback = base.feedback;
    pin.task = base.task;
    pin.task.slotPoint1X = pin.task.slotPoint2X = pin.task.slotPoint3X = pin.task.slotPoint4X = 0.0;
    pin.task.slotPoint1Y = pin.task.slotPoint2Y = pin.task.slotPoint3Y = pin.task.slotPoint4Y = 0.0;
    pin.task.slotEntranceEdge = 0;
    pin.environment = base.environment;
    pin.decisionContext.allowPlanning = true;
    pin.enabled = true;
    apa::ApaPlanningTraits::Output pout{};
    planner.run(pin, pout);
    CHECK(!pout.planningSuccess && pout.plannedPath.pointCount == 0,
          "N1a invalid-quad planning fails closed with pointCount==0");
    CHECK(!verifyAlignedPlanContract(pout.planningSuccess, pout.plannedPath, pout.diagnostics,
                                     "N1a", false),
          "N1a verifyAlignedPlanContract rejects failed/empty plan without reading [-1]");
  }

  // N1b: Empty (planOk=false / true), single-point, negative, and over-capacity paths
  const struct BadPathCase {
    bool planOk;
    int count;
    const char* tag;
  } badCases[] = {
      {false, 0, "empty planOk=false"},
      {true, 0, "empty planOk=true"},
      {true, 1, "single-point"},
      {true, -5, "negative pointCount"},
      {true, kPathCapacity + 5, "over-capacity pointCount"},
  };
  for (const auto& bc : badCases) {
    apa::ParkingPathData bad{};
    bad.planOk = bc.planOk;
    bad.pointCount = bc.count;
    bad.segmentCount = 1;
    CHECK(!isValidPathCount(bad, 2), std::string("N1b isValidPathCount rejects ") + bc.tag);
    CHECK(!verifyAlignedPlanContract(true, bad, apa::ApaPlanningDiagnostics{}, bc.tag, false),
          std::string("N1b verifyAlignedPlanContract rejects ") + bc.tag);

    apa::ApaControl ctrl;
    apa::ApaControl::Input in{};
    in.feedback.valid = true;
    in.feedback.timestamp = 950.0;
    in.feedback.gear = 1;
    in.feedback.standstill = true;
    in.feedback.standstillDuration = 0.3;
    in.decisionContext.allowTracking = true;
    in.decisionContext.pathVersion = 1;
    in.environment.environmentValid = true;
    in.path = bad;
    apa::ApaControl::Output out{};
    ctrl.run(in, out);
    CHECK(out.errorCode != 0 && !out.trackingFinished && !out.committedProjectionValid &&
              out.actuatorCmd.throttlePedal == 0.0 && out.actuatorCmd.brakePedal == 1.0,
          std::string("N1b ApaControl fails closed safely on ") + bc.tag);
  }

  // N1c: Corrupted odometer sign rejected by verifySignedIntervalsAndDirection
  {
    auto badOdo = makeStraightPath(1, 5, 0.0, 1.0, true);
    badOdo.signedIntervalDistance[1] = -0.25;
    CHECK(!verifySignedIntervalsAndDirection(badOdo, 0.5),
          "N1c verifySignedIntervalsAndDirection rejects mismatched gear/odo sign");
  }

  // N1d: Actual step 0.25 m vs recorded odo 0.12 m must be rejected (magnitude mismatch).
  {
    auto badMag = makeStraightPath(1, 2, 0.0, 0.25, true);
    badMag.signedIntervalDistance[0] = 0.12;
    CHECK(!verifySignedIntervalsAndDirection(badMag, 0.2),
          "N1d verifySignedIntervalsAndDirection rejects 0.25m step with 0.12m odo");
  }

#if !APA_USE_FIXED_1112_DISCRETIZATION
  // N1e: OFF mode deterministic fault code must be strictly 34 (reject 31).
  {
    auto offPath = makeStraightPath(1, kExpectedAlignedPathPoints, 0.0, 5.0, true);
    apa::ApaPlanningDiagnostics wrongFault{};
    wrongFault.source = 2;
    wrongFault.nativeSearchAttempted = true;
    wrongFault.nativeGeometryFault = 31;
    CHECK(!verifyAlignedPlanContract(true, offPath, wrongFault, "N1e", false),
          "N1e verifyAlignedPlanContract rejects OFF nativeGeometryFault=31 (expects 34)");
  }
#endif
}

}  // namespace

int main() {
  std::cout << "=== APA Phase 9.1 AFTER Fix Verification v3 (Round-1/2 + Short-Segment Bounded Exit S1-S6) ===\n";
  testAfter_R1_real44PtPathBlindSpotAndTracking();
  testAfter_R2_cuspStallIndependentOfProposeNative();
  testAfter_R3_shortPathUnshiftedNoFalse306();
  testAfter_R4_twoTierRecoveryCounters();
  testAfter_R5_strictInPlaceReplanningC6();
  testAfter_priorCoreRegressions();
  testAfter_S1_real5PtFinalShortSegment();
  testAfter_S2_shortPathMismatchedGearBoundedExit();
  testAfter_S3_normalShiftsNoFalseTimeout();
  testAfter_S4_duplicateAndStaleFramesNoAccumulate();
  testAfter_S5_timerResetsOnCuspPathVersionReset();
  testAfter_S6_standstillThreshold08Scaling();
  testAfter_N1_invalidPathBoundsAndFailureGuards();
  std::cout << "\n=== AFTER-V3 SUMMARY: pass=" << g_pass << " fail=" << g_fail << " ===\n";
  return g_fail == 0 ? 0 : 1;
}
