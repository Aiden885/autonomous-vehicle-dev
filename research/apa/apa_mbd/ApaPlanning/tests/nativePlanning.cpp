#include "ApaPlanning.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

using apa::ApaPlanning;
using apa::ApaPlanningTraits;

/** @brief Fail even when the test is built with NDEBUG. */
void check(bool pass, const char* message) {
  if (!pass) {
    std::fprintf(stderr, "%s\n", message);
    std::exit(1);
  }
}

/** @brief Reproduce the aligned scene and slot from the native lifecycle harness. */
ApaPlanningTraits::Input lifecycleScene() {
  ApaPlanningTraits::Input input{};
  input.feedback.valid = true;
  input.feedback.standstill = true;
  input.feedback.standstillDuration = 0.8;
  input.feedback.gear = 1;
  input.task.taskId = 1;
  input.task.taskValid = true;
  input.task.targetX = 5.0;
  input.task.slotEntranceEdge = 1;
  input.task.slotPoint1X = input.task.slotPoint2X = 3.0;
  input.task.slotPoint3X = input.task.slotPoint4X = 10.0;
  input.task.slotPoint1Y = input.task.slotPoint4Y = -2.0;
  input.task.slotPoint2Y = input.task.slotPoint3Y = 2.0;
  input.environment.environmentValid = true;
  input.decisionContext.allowPlanning = true;
  return input;
}

/** @brief Bring the same request and obstacle geometry into a nontrivial world frame. */
void rotateAndTranslate(ApaPlanningTraits::Input& input) {
  constexpr double angle = 0.6;
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const auto transform = [&](double& x, double& y) {
    const double worldX = 83.0 + c * x - s * y;
    y = -23.0 + s * x + c * y;
    x = worldX;
  };
  auto& task = input.task;
  transform(task.targetX, task.targetY);
  transform(task.slotPoint1X, task.slotPoint1Y);
  transform(task.slotPoint2X, task.slotPoint2Y);
  transform(task.slotPoint3X, task.slotPoint3Y);
  transform(task.slotPoint4X, task.slotPoint4Y);
  task.targetYaw += angle;
  transform(input.feedback.vehicleX, input.feedback.vehicleY);
  input.feedback.vehicleYaw += angle;
  auto& scene = input.environment;
  for (int i = 0; i < scene.boundaryLineCount; ++i) {
    transform(scene.lineStartX[i], scene.lineStartY[i]);
    transform(scene.lineEndX[i], scene.lineEndY[i]);
  }
}

/** @brief Check route capacity, endpoints and execution direction without assuming the search tie order. */
void checkTrajectory(const ApaPlanningTraits::Input& input, const ApaPlanningTraits::Output& output) {
  const auto& path = output.plannedPath;
  check(output.planningSuccess && path.planOk && !path.candidateRejected &&
            output.errorCode == 0 && path.errorType == 0, "candidate must be executable");
  check(path.pointCount > 1 && path.pointCount <= 100, "valid trajectory size required");
  const auto end = path.pointCount - 1;
  check(std::hypot(path.pointX[0] - input.feedback.vehicleX,
                   path.pointY[0] - input.feedback.vehicleY) < 0.001, "wrong start position");
  check(std::hypot(path.pointX[end] - input.task.targetX,
                   path.pointY[end] - input.task.targetY) <= 0.15, "wrong finish position");
  constexpr double twoPi = 6.283185307179586;
  check(std::abs(std::remainder(path.pointYaw[0] - input.feedback.vehicleYaw, twoPi)) < 0.001,
        "wrong start heading");
  check(std::abs(std::remainder(path.pointYaw[end] - input.task.targetYaw, twoPi)) <= 0.05,
        "wrong final heading");
  int previous = 0;
  int runs = 0;
  double distance = 0.0;
  for (int i = 0; i < end; ++i) {
    const int gear = path.gear[i];
    check(gear == 1 || gear == 2, "invalid MBD gear");
    runs += gear != previous;
    previous = gear;
    check(std::isfinite(path.curvature[i]) && path.targetSpeed[i] > 0.0, "invalid motion sample");
    check(gear == 1 ? path.signedIntervalDistance[i] >= -1.0e-6 :
        path.signedIntervalDistance[i] <= 1.0e-6, "wrong signed interval distance");
    const double dx = path.pointX[i + 1] - path.pointX[i];
    const double dy = path.pointY[i + 1] - path.pointY[i];
    const double middle = path.pointYaw[i] +
        0.5 * std::remainder(path.pointYaw[i + 1] - path.pointYaw[i], twoPi);
    const double along = dx * std::cos(middle) + dy * std::sin(middle);
    check(gear == 1 ? along >= -1.0e-4 : along <= 1.0e-4,
          "gear must describe the outgoing interval, including at a cusp");
    distance += std::hypot(dx, dy);
  }
  check(path.gear[end] == previous && path.targetSpeed[end] == 0.0, "invalid terminal sample");
  check(path.segmentCount == runs && std::abs(path.totalLength - distance) < 0.05,
        "invalid gear-run or odometry length accounting");
}

} // namespace

#ifndef APA_USE_FIXED_1112_DISCRETIZATION
#error "APA_USE_FIXED_1112_DISCRETIZATION must be defined explicitly as 0 or 1"
#endif

int main() {
  ApaPlanning planner;
  auto input = lifecycleScene();
  ApaPlanningTraits::Output output{};
  planner.run(input, output);
  checkTrajectory(input, output);
#if APA_USE_FIXED_1112_DISCRETIZATION
  // With fixed 1112 discretization, the 5 m aligned VT primitive passes the
  // safety gate directly without falling back to search.
  check(output.diagnostics.source == 1 &&
            !output.diagnostics.nativeSearchAttempted &&
            output.diagnostics.nativeGeometryFault == 0 &&
            output.plannedPath.segmentCount == 1 &&
            output.plannedPath.pointCount == 43 &&
            std::abs(output.plannedPath.totalLength - 5.0) < 0.05 &&
            output.plannedPath.gear[0] == 1 &&
            output.plannedPath.gear[output.plannedPath.pointCount - 1] == 1,
        "fixed 1112 must accept the 5 m aligned primitive directly via geometry");
#else
  // The original 1112 sampler can skip the first sample without extending the
  // outgoing odometer. The original safety gate rejects this 5 m geometry.
  check(output.diagnostics.source == 2 &&
            output.diagnostics.nativeSearchAttempted && output.diagnostics.nativeGeometryFault != 0,
        "unmodified 1112 must reject the long aligned primitive and use search");
#endif
  auto shortAligned = input;
  shortAligned.feedback.vehicleX = 4.5;
  planner.run(shortAligned, output);
  checkTrajectory(shortAligned, output);
  const auto& path = output.plannedPath;
  const auto end = path.pointCount - 1;
  check(path.gear[0] == 1 && path.gear[end] == 1, "forward odometry must map to Drive");
  check(path.segmentCount == 1 && output.diagnostics.source == 1 &&
            !output.diagnostics.nativeSearchAttempted, "short aligned slot must use native geometry");

  auto blocked = input;
  blocked.environment.boundaryLineCount = 1;
  blocked.environment.lineStartX[0] = blocked.environment.lineEndX[0] = 4.5;
  blocked.environment.lineStartY[0] = -5.0;
  blocked.environment.lineEndY[0] = 5.0;
  rotateAndTranslate(blocked);
  planner.run(blocked, output);
  check(!output.planningSuccess && !output.plannedPath.planOk &&
            output.plannedPath.candidateRejected && output.plannedPath.pointCount == 0 &&
            output.errorCode == 61 && output.errorCode == output.plannedPath.errorType &&
            output.diagnostics.source == 0 &&
            output.diagnostics.nativeGeometryFault != 0 && output.diagnostics.nativeSearchAttempted &&
            output.diagnostics.nativeSearchFault != 0,
        "blocked lifecycle goal must fail closed with native diagnostics and no stale route");

  // The native geometry branch cannot solve the opposite initial heading on this slot.
  input = lifecycleScene();
  input.feedback.vehicleYaw = std::acos(-1.0);
  rotateAndTranslate(input);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.diagnostics.source == 2 &&
            output.diagnostics.nativeSearchAttempted && output.diagnostics.nativePlannerCase == 100 &&
            output.diagnostics.nativeGeometryFault != 0 && output.plannedPath.segmentCount > 1,
        "opposite-heading park-in must produce a real multi-run search route");

  // A quad is mandatory. The old dimensions-only fixture must not invoke search.
  input = lifecycleScene();
  input.task.slotPoint1X = input.task.slotPoint2X = input.task.slotPoint3X = input.task.slotPoint4X = 0.0;
  input.task.slotPoint1Y = input.task.slotPoint2Y = input.task.slotPoint3Y = input.task.slotPoint4Y = 0.0;
  input.task.slotEntranceEdge = 0;
  planner.run(input, output);
  check(!output.planningSuccess && output.plannedPath.pointCount == 0 && output.errorCode == 11 &&
            !output.diagnostics.nativeSearchAttempted, "missing quad must fail before search");

  // Flipping only the target heading gives a multi-run VT geometry solution.
  input = lifecycleScene();
  input.task.targetYaw = std::acos(-1.0);
  planner.run(input, output);
  checkTrajectory(input, output);
  const auto& geometry = output.plannedPath;
  check(output.diagnostics.source == 1 &&
            !output.diagnostics.nativeSearchAttempted && geometry.segmentCount == 3 &&
            geometry.gear[0] == 2 && geometry.gear[geometry.pointCount - 1] == 2,
        "native VT geometry must start and finish in Reverse and preserve the cusps");

  input = lifecycleScene();
  input.feedback.vehicleX = 5.0;
  input.task.parkingAction = 2;
  input.task.targetX = 0.0;
  planner.run(input, output);
  checkTrajectory(input, output);
  const auto& exit = output.plannedPath;
#if APA_USE_FIXED_1112_DISCRETIZATION
  // With fixed 1112 discretization, the unobstructed 5 m straight reverse exit
  // completes in a single reverse segment (43 points).
  check(output.diagnostics.source == 2 &&
            output.diagnostics.nativeSearchAttempted && exit.pathType == 5 &&
            exit.segmentCount == 1 && exit.pointCount == 43 &&
            std::abs(exit.totalLength - 5.0) < 0.05 &&
            exit.gear[0] == 2 && exit.gear[exit.pointCount - 1] == 2,
        "fixed 1112 park-out must produce a single reverse straight segment");
  // Curved park-out must end with a >= 0.30 m zero-curvature straightening segment.
  input = lifecycleScene();
  input.feedback.vehicleX = 5.0;
  input.feedback.vehicleY = 0.0;
  input.task.parkingAction = 2;
  input.task.targetX = -4.0;
  input.task.targetY = 2.5;
  input.task.targetYaw = 0.0;
  planner.run(input, output);
  checkTrajectory(input, output);
  const auto& curvedExit = output.plannedPath;
  const int finalGear = curvedExit.gear[curvedExit.pointCount - 1];
  double straightTailLen = 0.0;
  for (int i = curvedExit.pointCount - 2; i >= 0; --i) {
    if (curvedExit.gear[i] != finalGear) break;
    const double dyaw = std::abs(std::remainder(
        curvedExit.pointYaw[i + 1] - curvedExit.pointYaw[i], 2.0 * std::acos(-1.0)));
    if (dyaw >= 1.0e-3) break;
    straightTailLen += std::hypot(
        curvedExit.pointX[i + 1] - curvedExit.pointX[i],
        curvedExit.pointY[i + 1] - curvedExit.pointY[i]);
  }
  check(output.planningSuccess && straightTailLen >= 0.30 - 1.0e-4,
        "curved park-out must append a >= 0.30 m straight terminal segment");

  // Parallel (HT) park-out: unobstructed left/right exits and walled multi-segment exit.
  const auto htParkOut = [](double xFront, double xBack, double yNeg, double yPos,
                            int entr, double tarX, double tarY, double tarYaw) {
    auto scene = lifecycleScene();
    scene.feedback.vehicleX = 0.0;
    scene.feedback.vehicleY = 0.0;
    scene.feedback.vehicleYaw = 0.0;
    scene.task.parkingAction = 2;
    scene.task.targetSlotKind = 2;
    scene.task.targetX = tarX;
    scene.task.targetY = tarY;
    scene.task.targetYaw = tarYaw;
    scene.task.slotEntranceEdge = entr;
    scene.task.slotPoint1X = xFront; scene.task.slotPoint1Y = yNeg;
    scene.task.slotPoint2X = xFront; scene.task.slotPoint2Y = yPos;
    scene.task.slotPoint3X = xBack;  scene.task.slotPoint3Y = yPos;
    scene.task.slotPoint4X = xBack;  scene.task.slotPoint4Y = yNeg;
    scene.task.slotLength = xFront - xBack;
    scene.task.slotWidth = yPos - yNeg;
    return scene;
  };
  input = htParkOut(4.2, -2.0, -1.25, 1.25, 2, 6.0, 3.2, 0.0);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.plannedPath.pointCount >= 2 &&
            output.plannedPath.pointCount <= 100,
        "HT unobstructed left-turn park-out must succeed within capacity");

  input = htParkOut(4.2, -2.0, -1.25, 1.25, 4, 6.0, -3.2, 0.0);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.plannedPath.pointCount >= 2 &&
            output.plannedPath.pointCount <= 100,
        "HT unobstructed right-turn park-out must succeed within capacity");

  input = htParkOut(4.2, -2.0, -1.5, 1.5, 2, 6.0, 3.0, 0.0);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.plannedPath.pointCount >= 2 &&
            output.plannedPath.pointCount <= 100,
        "HT kind_ht_exit park-out must succeed within capacity");

  const auto addWall = [](auto& scene, double x1, double y1, double x2, double y2) {
    const int n = scene.environment.boundaryLineCount++;
    scene.environment.lineStartX[n] = x1;
    scene.environment.lineStartY[n] = y1;
    scene.environment.lineEndX[n] = x2;
    scene.environment.lineEndY[n] = y2;
  };
  const auto addHtBoxWalls = [&](auto& scene, double xf, double xb, double yn, double yp) {
    addWall(scene, xf, yp, xf, yn);
    addWall(scene, xb, yp, xb, yn);
    addWall(scene, xf, yn, xb, yn);
    addWall(scene, xf, yp, xf + 5.3, yp);
    addWall(scene, xb, yp, xb - 4.9, yp);
  };
  input = htParkOut(4.2, -1.6, -1.3, 1.3, 2, 5.5, 3.2, 0.0);
  addHtBoxWalls(input, 4.2, -1.6, -1.3, 1.3);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.plannedPath.pointCount >= 2 &&
            output.plannedPath.pointCount <= 100,
        "HT walled tight 5.8x2.6 park-out must pass ApaPlanning end-to-end");

  input = htParkOut(4.2, -2.0, -1.3, 1.3, 2, 5.5, 3.2, 0.0);
  addHtBoxWalls(input, 4.2, -2.0, -1.3, 1.3);
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.plannedPath.pointCount >= 2 &&
            output.plannedPath.pointCount <= 100,
        "HT walled medium 6.2x2.6 park-out must pass ApaPlanning end-to-end");

  input = htParkOut(4.2, -1.6, -1.3, 1.3, 2, 5.5, 3.2, 0.0);
  addHtBoxWalls(input, 4.2, -1.6, -1.3, 1.3);
  addWall(input, -1.6, 1.3, 4.2, 1.3);
  planner.run(input, output);
  check(!output.planningSuccess && !output.plannedPath.planOk && output.errorCode != 0,
        "HT blocked parallel exit must fail closed");
#else
  // With the unmodified 1112 sampler this route starts in reverse and the
  // selected search candidate finishes with a short forward correction.
  check(output.diagnostics.source == 2 &&
            output.diagnostics.nativeSearchAttempted && exit.pathType == 5 &&
            exit.segmentCount == 2 && exit.gear[0] == 2 &&
            exit.gear[exit.pointCount - 1] == 1,
        "park-out must use native search and keep the native execution direction");
#endif

  // Requested r_min overrides default 4.8 when positive and falls back to 4.8 when 0.
  apa::BuildTargetConstraints constraints;
  apa::BuildTargetConstraintsTraits::Input cIn{};
  apa::BuildTargetConstraintsTraits::Output cOut{};
  cIn.task = lifecycleScene().task;
  cIn.resolvedLength = 7.0;
  cIn.resolvedWidth = 4.0;
  cIn.enabled = true;
  cIn.task.minTurningRadius = 5.5;
  constraints.run(cIn, cOut);
  check(cOut.minTurningRadius == 5.5 && cOut.nativeRequest.minRadius == 5.5,
        "positive task.minTurningRadius must override defaultMinRadius");
  cIn.task.minTurningRadius = 0.0;
  constraints.run(cIn, cOut);
  check(cOut.minTurningRadius == 4.8 && cOut.nativeRequest.minRadius == 4.8,
        "non-positive task.minTurningRadius must fall back to defaultMinRadius");
  cIn.task.minTurningRadius = 3.0;
  constraints.run(cIn, cOut);
  check(cOut.constraintsReady && cOut.minTurningRadius == 3.8 && cOut.nativeRequest.minRadius == 3.8,
        "a small request must not relax the Prius minimum turning radius");
  auto limited = constraints.getParam();
  limited.controlSteerLimitRad = 0.55;
  constraints.setParam(limited);
  cIn.task.minTurningRadius = 3.8;
  constraints.run(cIn, cOut);
  const double controlMinRadius = 2.81919 / std::tan(0.55);
  check(cOut.constraintsReady && std::abs(cOut.minTurningRadius - controlMinRadius) < 1e-9 &&
            cOut.nativeRequest.minRadius == cOut.minTurningRadius,
        "a lower configured steering limit must increase the planning radius");
  limited.controlSteerLimitRad = 0.0;
  constraints.setParam(limited);
  constraints.run(cIn, cOut);
  check(!cOut.constraintsReady, "a zero steering limit must not admit a parking plan");

  // Full ApaPlanning with r_min=5.5 and needHybridFusion=true selects a hybrid/search-capable plan.
  input = lifecycleScene();
  input.task.targetYaw = std::acos(-1.0);
  input.task.minTurningRadius = 5.5;
  input.task.needHybridFusion = true;
  planner.run(input, output);
  checkTrajectory(input, output);
  check(output.planningSuccess && output.diagnostics.nativeSearchAttempted &&
            output.plannedPath.totalLength < 25.0,
        "VT planning with r_min=5.5 and needHybridFusion=true must enable hybrid search");
}
