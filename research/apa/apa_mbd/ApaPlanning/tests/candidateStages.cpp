#include "GenerateCandidates.hpp"
#include "SelectPlanOutput.hpp"
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

void checkSelectionContracts() {
  apa::SelectCandidateResult selectCandidate;
  apa::SelectCandidateResult::Input candidateIn;
  apa::SelectCandidateResult::Output candidateOut;
  candidateIn.exitResult.plannerCase = 11;
  candidateIn.searchResult.plannerCase = 22;
  candidateIn.geometryResult.plannerCase = 33;
  candidateIn.exitPath.pointX[0] = 11.5;
  candidateIn.searchPath.pointX[0] = 22.5;
  candidateIn.geometryPath.pointX[0] = 33.5;
  candidateIn.exitError = 111;
  candidateIn.searchError = 222;
  candidateIn.geometryError = 333;
  for (unsigned bits = 0; bits < 8; ++bits) {
    candidateIn.enabled = (bits & 1) != 0;
    candidateIn.parkOut = (bits & 2) != 0;
    candidateIn.searchEnabled = (bits & 4) != 0;
    const int expected = candidateIn.parkOut ? 11 : (candidateIn.searchEnabled ? 22 : 33);
    selectCandidate.run(candidateIn, candidateOut);
    if (candidateOut.result.plannerCase != expected || candidateOut.candidatePath.pointX[0] != expected + 0.5 ||
        candidateOut.errorCode != (candidateIn.enabled ? expected * 10 + expected / 11 : 0)) std::abort();
  }

  apa::SelectPlanOutput selectPlan;
  apa::SelectPlanOutput::Input planIn;
  apa::SelectPlanOutput::Output planOut;
  planIn.recoveryPath.pointYaw[0] = 0.25;
  planIn.evaluatedPath.pointYaw[0] = 0.5;
  planIn.finalPath.pointYaw[0] = 0.75;
  planIn.recoveryError = 21;
  planIn.evaluateError = 42;
  planIn.buildError = 63;
  for (unsigned bits = 0; bits < 32; ++bits) {
    planIn.enabled = (bits & 1) != 0;
    planIn.recoveryRequested = (bits & 2) != 0;
    planIn.resultValid = (bits & 4) != 0;
    planIn.recoveryReady = (bits & 8) != 0;
    planIn.regularSuccess = (bits & 16) != 0;
    const int expected = planIn.recoveryRequested ? 1 : (planIn.resultValid ? 2 : 3);
    const bool success = planIn.enabled && (planIn.recoveryRequested
        ? planIn.recoveryReady : (planIn.resultValid && planIn.regularSuccess));
    selectPlan.run(planIn, planOut);
    if (planOut.plannedPath.pointYaw[0] != expected * 0.25 || planOut.planningSuccess != success ||
        planOut.errorCode != (planIn.enabled ? expected * 21 : 0)) std::abort();
  }
}

void checkGeometryResultRouting() {
  apa::DiscretizeParkingPath discretizer;
  apa::DiscretizeParkingPathTraits::Input input{};
  apa::DiscretizeParkingPathTraits::Output output{};
  input.vtResult.plannerCase = 11;
  input.htResult.plannerCase = 22;
  input.dthResult.plannerCase = 33;
  input.vhResult.plannerCase = 44;
  input.geometryEnabled = true;

  for (int slotKind = 1; slotKind <= 4; ++slotKind) {
    input.slotKind = slotKind;
    discretizer.run(input, output);
    if (output.resolvedResult.plannerCase != 11 * slotKind || output.invalidSlot) {
      std::cerr << "Geometry result was routed from the wrong input: " << slotKind << '\n';
      std::abort();
    }
  }

  input.slotKind = 99;
  discretizer.run(input, output);
  if (!output.invalidSlot || !output.resolvedResult.invalidSlot ||
      output.resolvedResult.plannerCase != 0 || output.errorCode != 11) std::abort();

  input.geometryEnabled = false;
  input.slotKind = 4;
  discretizer.run(input, output);
  if (output.invalidSlot || output.resolvedResult.plannerCase != 0 ||
      output.discretizationSuccess || output.errorCode != 0) std::abort();
}

} // namespace

int main() {
  checkSelectionContracts();
  checkGeometryResultRouting();
  apa::GenerateCandidates generator;
  apa::GenerateCandidatesTraits::Input input{};
  input.request.minRadius = 5.0;
  input.request.parkingAction = 1;
  input.request.slotKind = 1;
  input.request.entranceEdge = 1;
  input.request.corner1X = 1.0;
  input.request.corner1Y = -1.25;
  input.request.corner2X = 1.0;
  input.request.corner2Y = 1.25;
  input.request.corner3X = 7.0;
  input.request.corner3Y = 1.25;
  input.request.corner4X = 7.0;
  input.request.corner4Y = -1.25;
  apa::GenerateCandidatesTraits::Output output{};
  input.enabled = false;
  generator.run(input, output);
  if (output.result.path.count != 0 || output.result.searchAttempted) std::abort();
  input.enabled = true;
  input.request.lineCount = 65;
  generator.run(input, output);
  if (output.result.path.count != 0 || output.result.searchAttempted ||
      !output.result.invalidSlot) std::abort();

  // An independently invoked search node must not invent a resolved snapshot.
  apa::SearchParkingRoute routeSearch;
  apa::SearchParkingRouteTraits::Output noPrelude{};
  input.request.lineCount = 0;
  routeSearch.run({input.request, input.task, input.environment, {}, true}, noPrelude);
  if (!noPrelude.result.invalidSlot || noPrelude.result.searchAttempted ||
      noPrelude.candidatePath.planOk) std::abort();

  input.request.lineCount = 0;
  input.request.startX = -0.5;
  input.request.corner1X = input.request.corner2X = -2.0;
  input.request.corner3X = input.request.corner4X = 5.0;
  input.request.corner1Y = input.request.corner4Y = -2.0;
  input.request.corner2Y = input.request.corner3Y = 2.0;
  input.environment.environmentValid = true;
  input.task.taskValid = true;
  constexpr std::array<int, 4> nativeCase{3, 1, 3, 1};
  constexpr std::array<int, 4> nativePointCount{6, 11, 6, 15};
  for (int kind = 1; kind <= 4; ++kind) {
    input.request.slotKind = kind;
    input.slotKind = kind;
    input.task.targetSlotKind = kind;
    generator.run(input, output);
    const auto& raw = output.result.path;
    const auto& path = output.candidatePath;
    if (!path.planOk || output.result.searchAttempted || path.pathType != kind ||
        output.result.plannerCase != nativeCase[kind - 1] ||
        raw.count != nativePointCount[kind - 1] || raw.count != path.pointCount) {
      std::cerr << "Unmodified geometry probe mismatch for slot kind " << kind << '\n';
      std::abort();
    }
    for (int i = 0; i < raw.count; ++i) {
      if (path.pointX[i] != raw.x[i] || path.pointY[i] != raw.y[i] ||
          path.pointYaw[i] != raw.yaw[i] || path.signedIntervalDistance[i] != raw.odo[i]) std::abort();
    }
  }
  // Same start pose and slot type, but an edited corner must invalidate the prelude.
  ++input.request.corner3X;
  routeSearch.run({input.request, input.task, input.environment, output.result, true}, noPrelude);
  if (!noPrelude.result.invalidSlot || noPrelude.result.searchAttempted ||
      noPrelude.candidatePath.planOk) std::abort();
  // Invalid parkingAction and invalid slotKind must propagate invalidSlot and error 11 when enabled,
  // and remain inert when disabled.
  input.enabled = true;
  input.parkingAction = 99;
  input.slotKind = 1;
  generator.run(input, output);
  if (!output.result.invalidSlot || output.result.searchAttempted ||
      output.candidatePath.planOk || output.errorCode != 11) std::abort();

  input.parkingAction = 1;
  input.slotKind = 99;
  generator.run(input, output);
  if (!output.result.invalidSlot || output.result.searchAttempted ||
      output.candidatePath.planOk || output.errorCode != 11) std::abort();

  input.enabled = false;
  input.parkingAction = 99;
  input.slotKind = 99;
  generator.run(input, output);
  if (output.result.invalidSlot || output.candidatePath.planOk || output.errorCode != 0) std::abort();

  // Hybrid fusion runs candidate-pool competition even when geometry succeeded, preserving a valid path.
  input.enabled = true;
  input.parkingAction = 1;
  input.slotKind = 1;
  input.request.parkingAction = 1;
  input.request.slotKind = 1;
  input.request.lineCount = 0;
  input.task.parkingAction = 1;
  input.task.targetSlotKind = 1;
  input.task.needHybridFusion = true;
  generator.run(input, output);
  if (!output.candidatePath.planOk || !output.result.searchAttempted ||
      output.result.path.count < 2 || output.errorCode != 0) std::abort();

  std::cout << "All 40 selector flag combinations and VT/HT/DTH/VH native samples passed\n";
}
