#include "GenerateCandidates.hpp"
#include "ResolvePlanningRequest.hpp"
#include "apaVehicleProfileGenerated.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string_view>

namespace {

/** @brief Checks planning outcomes in both debug and release builds. */
void expectPlan(const apa::ResolvePlanningRequest::Input& input, bool success, int error,
    const char* description) {
  apa::ResolvePlanningRequest resolver;
  apa::ResolvePlanningRequest::Output resolved{};
  resolver.run(input, resolved);
  apa::GenerateCandidates planner;
  apa::GenerateCandidates::Output output{};
  planner.run({.request = resolved.nativeRequest, .task = input.task,
      .environment = input.environment, .enabled = resolved.isResolved,
      .parkingAction = resolved.parkingAction, .slotKind = resolved.targetSlotKind}, output);
  if (output.candidatePath.planOk != success ||
      (output.candidatePath.pointCount > 0) != success || output.errorCode != error) {
    std::fprintf(stderr, "%s: success=%d points=%d error=%d (expected %d, %d)\n",
        description, output.candidatePath.planOk, output.candidatePath.pointCount,
        output.errorCode, success, error);
    std::exit(1);
  }
}

/** @brief A forward path in world coordinates, neither aligned to world axes nor at the origin. */
apa::ResolvePlanningRequest::Input planningInput() {
  apa::ResolvePlanningRequest::Input input{};
  constexpr double yaw = 0.6;
  const auto worldX = [](double x, double y) { return 83.0 + std::cos(yaw)*x - std::sin(yaw)*y; };
  const auto worldY = [](double x, double y) { return -23.0 + std::sin(yaw)*x + std::cos(yaw)*y; };
  auto& feedback = input.feedback;
  feedback.vehicleX = worldX(0.0, 0.0);
  feedback.vehicleY = worldY(0.0, 0.0);
  feedback.vehicleYaw = yaw;
  feedback.gear = 1;
  feedback.standstill = true;
  feedback.standstillDuration = 0.5;
  feedback.valid = true;
  auto& task = input.task;
  task.taskId = 1;
  task.taskValid = true;
  task.targetX = worldX(5.0, 0.0);
  task.targetY = worldY(5.0, 0.0);
  task.targetYaw = yaw;
  task.slotEntranceEdge = 1;
  task.slotPoint1X = worldX(3.0, -2.0);
  task.slotPoint1Y = worldY(3.0, -2.0);
  task.slotPoint2X = worldX(3.0, 2.0);
  task.slotPoint2Y = worldY(3.0, 2.0);
  task.slotPoint3X = worldX(10.0, 2.0);
  task.slotPoint3Y = worldY(10.0, 2.0);
  task.slotPoint4X = worldX(10.0, -2.0);
  task.slotPoint4Y = worldY(10.0, -2.0);
  input.environment.environmentValid = true;
  return input;
}

} // namespace

int main() {
  auto input = planningInput();
  expectPlan(input, true, 0, "offline fixture");
  auto& feedback = input.feedback;
  auto& native = feedback.native;
  native.present = true;
  expectPlan(input, false, 64, "explicit mode without a scene");

  native.frameId = 7;
  native.cycleTime = 0.01; // Physics frame; native tracking runs on a 0.02 s interval.
  native.maxAbsAcceleration = 1.5;
  constexpr std::string_view profile = APA_VEHICLE_PROFILE_ID;
  static_assert(decltype(native.vehicleProfileId){}.size() > profile.size());
  std::copy(profile.begin(), profile.end(), native.vehicleProfileId.begin());
  auto& live = input.environment.liveScene;
  live.present = true;
  live.version = 6;
  expectPlan(input, false, 64, "mismatched feedback and scene frames");

  live.version = 7;
  expectPlan(input, true, 0, "native execution on a clear world path");
  native.vehicleProfileId[0] = '?';
  expectPlan(input, false, 64, "wrong profile");
  native.vehicleProfileId[0] = profile[0];
  native.vehicleProfileId[profile.size()] = '!';
  expectPlan(input, false, 64, "unterminated profile");
  native.vehicleProfileId[profile.size()] = '\0';

  native.cycleTime = 0.015;
  expectPlan(input, false, 64, "physics cycle incompatible with calibrated tracking period");
  native.cycleTime = 0.01;
  native.maxAbsAcceleration = 0.0;
  expectPlan(input, false, 64, "unavailable acceleration calibration");
  native.maxAbsAcceleration = 1.5;
  native.roadGravityX = std::numeric_limits<double>::quiet_NaN();
  expectPlan(input, false, 64, "nonfinite native acceleration input");
  native.roadGravityX = 0.0;
  native.stopConfirmed = true;
  expectPlan(input, false, 64, "stop confirmation without an event");
  native.stopConfirmed = false;

  feedback.standstill = false;
  feedback.standstillDuration = 0.0;
  feedback.speed = 2.0;
  expectPlan(input, false, 64, "motion magnitude smaller than longitudinal speed");
  feedback.speed = 0.0;
  feedback.standstill = true;
  feedback.standstillDuration = 0.5;

  live.obstacleCount = 1;
  auto& obstacle = live.obstacles[0];
  obstacle.vertexCount = 4;
  obstacle.vertexX = {120.0, 121.0, 121.0, 120.0};
  obstacle.vertexY = {120.0, 120.0, 121.0, 121.0};
  expectPlan(input, false, 64, "native obstacle lacks its source identity");
  obstacle.sourceId[0] = 'a';
  live.obstacles[1] = obstacle;
  live.obstacleCount = 2;
  expectPlan(input, false, 64, "duplicate native obstacle identity");
  live.obstacleCount = 1;
  input.environment.virtualLineCount = 1;
  expectPlan(input, false, 64, "degenerate virtual boundary");
  input.environment.virtualLineStartX[0] = 120.0;
  input.environment.virtualLineStartY[0] = 120.0;
  input.environment.virtualLineEndX[0] = 121.0;
  input.environment.virtualLineEndY[0] = 121.0;
  expectPlan(input, true, 0, "clear scene with an identified obstacle and a virtual boundary");

  native.roadGravityX = -9.0 * std::cos(feedback.vehicleYaw);
  native.roadGravityY = -9.0 * std::sin(feedback.vehicleYaw);
  expectPlan(input, false, 61, "geometrically clear candidate rejected on a steep grade");
  native.present = false;
  expectPlan(input, true, 0, "legacy candidate check is not an execution preview");

  // High-capacity LiveScene[512] regression: 400 and 512 distinct far obstacles pass, 513 rejects.
  native.present = true;
  native.roadGravityX = 0.0;
  native.roadGravityY = 0.0;
  input.environment.virtualLineCount = 0;
  const auto fillObstacles = [&](int count) {
    live.obstacleCount = count;
    const int capped = std::min(count, static_cast<int>(live.obstacles.size()));
    for (int i = 0; i < capped; ++i) {
      auto& o = live.obstacles[i];
      o = {};
      const double ox = 120.0 + (i % 32) * 3.0;
      const double oy = 120.0 + (i / 32) * 3.0;
      o.vertexCount = 4;
      o.vertexX = {ox, ox + 1.0, ox + 1.0, ox};
      o.vertexY = {oy, oy, oy + 1.0, oy + 1.0};
      std::snprintf(o.sourceId.data(), o.sourceId.size(), "map:cap_test:%d", i);
    }
  };
  fillObstacles(400);
  expectPlan(input, true, 0, "clear scene with 400 distinct identified obstacles");
  fillObstacles(512);
  expectPlan(input, true, 0, "clear scene at exact LiveScene capacity 512");
  live.obstacleCount = 513;
  expectPlan(input, false, 64, "LiveScene obstacleCount 513 rejected");
  std::printf("ABI sizes: LiveObstacle=%zu LiveScene=%zu EnvironmentObstacleData=%zu\n",
      sizeof(apa::LiveObstacle), sizeof(apa::LiveScene), sizeof(apa::EnvironmentObstacleData));
  return 0;
}
