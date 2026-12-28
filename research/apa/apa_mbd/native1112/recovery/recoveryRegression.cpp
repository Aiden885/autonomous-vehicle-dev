#include "ClearanceRecoveryPlan.hpp"
#include "ApaRecoverySupport.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string_view>

namespace {

using Plan = apa::ClearanceRecoveryPlan;
constexpr double originX = 12.5;
constexpr double originY = -8.0;

void check(bool pass, const char* scenario, apa::Integer error) {
  if (!pass) {
    std::cerr << scenario << " (recovery error " << error << ")\n";
    std::exit(EXIT_FAILURE);
  }
}

Plan::Input stopped(std::string_view profile) {
  Plan::Input input{};
  input.decisionContext.requestRecovery = true;
  input.decisionContext.recoveryState = 4;
  input.decisionContext.recoveryId = 9;
  auto& feedback = input.feedback;
  feedback.valid = feedback.standstill = true;
  feedback.vehicleX = originX;
  feedback.vehicleY = originY;
  feedback.timestamp = 1.0;
  feedback.standstillDuration = 0.25;
  feedback.gear = 1;
  auto& native = feedback.native;
  native.present = native.stopConfirmed = true;
  std::copy(profile.begin(), profile.end(), native.vehicleProfileId.begin());
  native.frameId = 50;
  native.cycleTime = 0.02;
  native.maxAbsAcceleration = 1.5;
  native.recoveryId = 9;
  native.stopEventId = 23;
  native.stopStandstillDuration = 0.25;
  auto& task = input.task;
  task.taskValid = true;
  task.taskId = 1;
  task.targetX = originX + 5.0;
  task.targetY = originY;
  task.slotPoint1X = task.slotPoint2X = originX + 3.0;
  task.slotPoint3X = task.slotPoint4X = originX + 10.0;
  task.slotPoint1Y = task.slotPoint4Y = originY - 2.0;
  task.slotPoint2Y = task.slotPoint3Y = originY + 2.0;
  task.slotLength = 7.0;
  task.slotWidth = 4.0;
  task.slotEntranceEdge = 1;
  input.environment.environmentValid = true;
  input.environment.liveScene.present = true;
  input.environment.liveScene.version = native.frameId;
  return input;
}

void addBox(Plan::Input& input, double nearestX, double velocityX = 0.0) {
  auto& scene = input.environment.liveScene;
  auto& obstacle = scene.obstacles[scene.obstacleCount++];
  obstacle.sourceId = {'a', 'c', 't', 'o', 'r', ':', static_cast<char>('0' + scene.obstacleCount)};
  obstacle.vertexCount = 4;
  obstacle.velocityX = velocityX;
  obstacle.vertexX = {nearestX - 0.25, nearestX, nearestX, nearestX - 0.25};
  obstacle.vertexY = {originY - 0.4, originY - 0.4, originY + 0.4, originY + 0.4};
}

void reject(Plan& plan, const Plan::Input& input, Plan::Output& output,
            const char* scenario, apa::Integer error = 65) {
  plan.run(input, output);
  check(!output.recoveryReady && output.errorCode == error &&
      !output.recoveryPrefix.planOk && output.recoveryPrefix.candidateRejected &&
      output.recoveryPrefix.errorType == error && output.recoveryPrefix.pointCount == 0 &&
      output.recoveryPrefix.recoveryPrefixLength == 0.0, scenario, output.errorCode);
}

void accept(Plan& plan, const Plan::Input& input, Plan::Output& output, bool joined) {
  plan.run(input, output);
  const auto& path = output.recoveryPrefix;
  const auto end = path.pointCount - 1;
  const double prefix = path.recoveryPrefixLength;
  check(output.recoveryReady && output.errorCode == 0 && path.planOk && !path.candidateRejected &&
      path.errorType == 0 && end >= 2 && end < static_cast<int>(path.pointX.size()),
      joined ? "native joined route" : "native regular replan", output.errorCode);
  check(std::hypot(path.pointX[0] - originX, path.pointY[0] - originY) < 0.001 &&
      std::hypot(path.pointX[end] - input.task.targetX, path.pointY[end] - input.task.targetY) < 0.1,
      "route is in world coordinates and reaches the task goal", output.errorCode);
  check(path.hasTaskGoal && path.taskTargetX == input.task.targetX &&
      path.taskTargetY == input.task.targetY && path.taskTargetYaw == input.task.targetYaw,
      "recovery path must carry the real task goal reference", output.errorCode);
  check(joined ? prefix > 0.0 && prefix <= 0.8 + 1.e-4 && prefix < path.totalLength : prefix == 0.0,
      "only a joined route carries a positive prefix length", output.errorCode);
  double traveled = 0.0;
  for (int i = 0; i < end; ++i) {
    if (traveled < prefix - 1.e-5) {
      check(path.targetSpeed[i] > 0.0 && path.targetSpeed[i] <= 0.15 &&
          path.signedIntervalDistance[i] > 0.0, "prefix speed and direction", output.errorCode);
    }
    traveled += std::abs(path.signedIntervalDistance[i]);
  }
  check(path.signedIntervalDistance[end] == 0.0 && std::abs(traveled - path.totalLength) < 1.e-5 &&
      path.targetSpeed[end - 1] > 0.15, "signed intervals and uncapped continuation", output.errorCode);
}

bool revalidate(const Plan& plan, const Plan::Input& frozen,
    const apa::VehicleFeedbackData& latestFeedback,
    const apa::EnvironmentObstacleData& latestEnvironment, const apa::ParkingPathData& path) {
  const auto& p = plan.getSub().planTrajectory.getParam();
  return apa::recovery_support::revalidateRecovery(
      {frozen.decisionContext, frozen.feedback, frozen.task, frozen.environment},
      latestFeedback, latestEnvironment,
      {p.prefixLength, p.recoverySpeed, p.maxRecoveryTimeout}, path);
}

} // namespace

int main(int argc, char** argv) {
  check(argc == 2 && std::string_view(argv[1]).size() == 64, "missing compiled profile hash", 0);
  const auto input = stopped(argv[1]);
  Plan plan{};
  Plan::Output output{};
  accept(plan, input, output, false);
  auto halfCycle = input;
  halfCycle.feedback.native.cycleTime = 0.01;
  accept(plan, halfCycle, output, false);

  auto joined = input;
  addBox(joined, originX - 0.88);
  accept(plan, joined, output, true);
  const auto path = output.recoveryPrefix;

  auto latest = joined;
  latest.feedback.native.frameId++;
  latest.feedback.timestamp += 0.02;
  latest.environment.liveScene.version++;
  check(revalidate(plan, joined, latest.feedback, latest.environment, path),
      "latest frame with unchanged frozen allowances", 0);
  auto changed = latest;
  for (auto& x : changed.environment.liveScene.obstacles[0].vertexX) x -= 0.005;
  check(!revalidate(plan, joined, changed.feedback, changed.environment, path),
      "shifted geometry cannot acquire a new recovery allowance", 0);
  changed = latest;
  addBox(changed, originX + 6.0);
  check(!revalidate(plan, joined, changed.feedback, changed.environment, path),
      "latest obstruction rejects the continuation", 0);
  changed = latest;
  changed.feedback.native.stopEventId++;
  check(!revalidate(plan, joined, changed.feedback, changed.environment, path),
      "stop event changes invalidate the frozen plan", 0);
  changed = joined;
  changed.environment.liveScene.obstacleCount = 0;
  check(!revalidate(plan, joined, changed.feedback, changed.environment, path),
      "geometry cannot be rewritten on the same frame", 0);

  auto virtualStart = input;
  auto& environment = virtualStart.environment;
  environment.virtualLineCount = 1;
  environment.virtualLineStartX[0] = environment.virtualLineEndX[0] = originX - 0.84;
  environment.virtualLineStartY[0] = originY - 0.4;
  environment.virtualLineEndY[0] = originY + 0.4;
  accept(plan, virtualStart, output, true);
  environment.virtualLineCount = 0;
  environment.boundaryLineCount = 1;
  environment.lineStartX[0] = environment.virtualLineStartX[0];
  environment.lineStartY[0] = environment.virtualLineStartY[0];
  environment.lineEndX[0] = environment.virtualLineEndX[0];
  environment.lineEndY[0] = environment.virtualLineEndY[0];
  reject(plan, virtualStart, output, "the same geometry as a hard line is body contact");

  auto invalid = joined;
  invalid.feedback.native.recoveryId++;
  reject(plan, invalid, output, "mismatched recovery token");
  invalid = joined;
  invalid.feedback.native.stopEventId = 0;
  reject(plan, invalid, output, "no stop event");
  invalid = joined;
  invalid.feedback.native.stopConfirmed = false;
  reject(plan, invalid, output, "unconfirmed stop");
  invalid = joined;
  invalid.feedback.native.stopStandstillDuration = 0.19;
  reject(plan, invalid, output, "short stop dwell");
  invalid = joined;
  invalid.feedback.native.maxAbsAcceleration = 0.0;
  reject(plan, invalid, output, "invalid acceleration cap");
  invalid = joined;
  invalid.feedback.native.motionSpeed = 0.04;
  reject(plan, invalid, output, "sideways motion despite zero longitudinal speed");
  invalid = joined;
  invalid.feedback.native.vehicleProfileId[7] = '\0';
  reject(plan, invalid, output, "wrong vehicle profile");
  invalid = joined;
  invalid.environment.liveScene.version--;
  reject(plan, invalid, output, "stale live scene");
  invalid = joined;
  invalid.environment.pointX[0] = std::numeric_limits<double>::quiet_NaN();
  invalid.environment.obstaclePointCount = 1;
  reject(plan, invalid, output, "nonfinite static obstacle");
  invalid = input;
  addBox(invalid, originX - 0.6);
  reject(plan, invalid, output, "body contact cannot be escaped");
  invalid = joined;
  addBox(invalid, originX + 6.0);
  reject(plan, invalid, output, "a feasible prefix cannot replace a blocked continuation");

  auto& recovery = plan.getSub();
  auto params = recovery.planTrajectory.getParam();
  recovery.checkEligibility.setParam({.maxRecoveryTimeout = 1.e-6});
  params.maxRecoveryTimeout = 1.e-6;
  recovery.planTrajectory.setParam(params);
  reject(plan, input, output, "worker deadline", 67);

  auto expired = input;
  expired.decisionContext.recoveryElapsedTime = 2.0;
  reject(plan, expired, output, "expired eligible request", 67);
  auto badCalibration = params;
  badCalibration.prefixLength = 0.81;
  recovery.planTrajectory.setParam(badCalibration);
  reject(plan, expired, output, "invalid planner calibration takes precedence over timeout", 65);
  recovery.planTrajectory.setParam(params);
  expired.feedback.native.stopConfirmed = false;
  reject(plan, expired, output, "invalid stop confirmation takes precedence over timeout", 65);

  invalid = input;
  invalid.enabled = false;
  plan.run(invalid, output);
  check(output.errorCode == 0 && !output.recoveryReady && !output.recoveryPrefix.candidateRejected,
      "disabled recovery stays idle even when a request is pending", output.errorCode);
  invalid = input;
  invalid.decisionContext = {};
  plan.run(invalid, output);
  check(output.errorCode == 0 && !output.recoveryReady && !output.recoveryPrefix.planOk,
      "no request produces no path or error", output.errorCode);
  return EXIT_SUCCESS;
}
