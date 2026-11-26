#include "ApaPlanning.hpp"

namespace apa {

/**
 * @brief 编排场景准备、请求解析、1112几何及搜索、恢复前缀与世界坐标系安全门
 * @cn_name 异步路径规划主干组件
 * @type component
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 规划总控组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaPlanning::run(const Input& input, Output& output) {
  PreparePlanningSceneTraits::Input prepareIn;
  prepareIn.feedback = input.feedback;
  prepareIn.environment = input.environment;
  PreparePlanningSceneTraits::Output prepared;
  sub_.prepareScene.run(prepareIn, prepared);

  Boolean resolvedOk = false;
  Integer resolvedError = 0;
  Real resolvedStartX = 0.0;
  Real resolvedStartY = 0.0;
  Real resolvedStartYaw = 0.0;
  Integer resolvedAction = 1;
  Integer resolvedSlotKind = 1;
  NativeParkingRequest resolvedRequest;
  if (prepared.readyForPlanning) {
    ResolvePlanningRequestTraits::Input resolveIn;
    resolveIn.feedback = prepared.preparedFeedback;
    resolveIn.task = input.task;
    resolveIn.environment = prepared.preparedEnvironment;
    ResolvePlanningRequestTraits::Output resolvedTmp;
    sub_.resolveRequest.run(resolveIn, resolvedTmp);
    resolvedOk = resolvedTmp.isResolved;
    resolvedError = resolvedTmp.errorCode;
    resolvedStartX = resolvedTmp.localStartX;
    resolvedStartY = resolvedTmp.localStartY;
    resolvedStartYaw = resolvedTmp.localStartYaw;
    resolvedAction = resolvedTmp.parkingAction;
    resolvedSlotKind = resolvedTmp.targetSlotKind;
    resolvedRequest = resolvedTmp.nativeRequest;
  }

  const Boolean ready = prepared.readyForPlanning && resolvedOk;
  const Boolean recoveryRequested = input.decisionContext.requestRecovery ||
      (input.decisionContext.recoveryState == 4 && !input.feedback.native.present);

  Boolean recoveredReady = false;
  Integer recoveredError = 0;
  ParkingPathData recoveredPrefix;
  if (recoveryRequested) {
    ClearanceRecoveryPlanTraits::Input recoveryIn;
    recoveryIn.startX = resolvedStartX;
    recoveryIn.startY = resolvedStartY;
    recoveryIn.startYaw = resolvedStartYaw;
    recoveryIn.requestRecovery = recoveryRequested;
    recoveryIn.decisionContext = input.decisionContext;
    recoveryIn.feedback = input.feedback;
    recoveryIn.task = input.task;
    recoveryIn.environment = input.environment;
    ClearanceRecoveryPlanTraits::Output recoveredTmp;
    sub_.recoveryPlan.run(recoveryIn, recoveredTmp);
    recoveredReady = recoveredTmp.recoveryReady;
    recoveredError = recoveredTmp.errorCode;
    recoveredPrefix = recoveredTmp.recoveryPrefix;
  }

  ParkingPathData generatedPath;
  NativeParkingResult generatedResult;
  Integer generatedError = 0;
  if (ready && !recoveryRequested) {
    GenerateCandidatesTraits::Input generateIn;
    generateIn.request = resolvedRequest;
    generateIn.task = input.task;
    generateIn.environment = prepared.preparedEnvironment;
    generateIn.enabled = true;
    generateIn.parkingAction = resolvedAction;
    generateIn.slotKind = resolvedSlotKind;
    GenerateCandidatesTraits::Output generatedTmp;
    sub_.generateCandidates.run(generateIn, generatedTmp);
    generatedPath = generatedTmp.candidatePath;
    generatedResult = generatedTmp.result;
    generatedError = generatedTmp.errorCode;
  }

  const Integer upstreamError = recoveryRequested ? recoveredError :
      !prepared.readyForPlanning ? prepared.errorCode :
      !resolvedOk ? resolvedError :
      generatedError;
  BuildPlanResultTraits::Input resultIn;
  resultIn.localPath = generatedPath;
  resultIn.task = input.task;
  resultIn.nativeResult = generatedResult;
  resultIn.errorCode = upstreamError;
  Boolean builtValid = false;
  ParkingPathData builtPath;
  Integer builtError = 0;
  ApaPlanningDiagnostics builtDiag;
  if (!recoveryRequested) {
    BuildPlanResultTraits::Output builtTmp;
    sub_.buildResult.run(resultIn, builtTmp);
    builtValid = builtTmp.resultValid;
    builtPath = builtTmp.finalPath;
    builtError = builtTmp.errorCode;
    builtDiag = builtTmp.diagnostics;
  }

  Boolean evaluatedPassed = false;
  ParkingPathData evaluatedPath;
  Integer evaluatedError = 0;
  if (builtValid) {
    EvaluateCandidatesTraits::Input evaluateIn;
    evaluateIn.candidatePath = builtPath;
    evaluateIn.environment = prepared.preparedEnvironment;
    EvaluateCandidatesTraits::Output evaluatedTmp;
    sub_.evaluateCandidates.run(evaluateIn, evaluatedTmp);
    evaluatedPassed = evaluatedTmp.passedSafetyGate;
    evaluatedPath = evaluatedTmp.evaluatedPath;
    evaluatedError = evaluatedTmp.errorCode;
  }

  output.planningSuccess = recoveryRequested ? recoveredReady :
      builtValid && evaluatedPassed;
  output.plannedPath = recoveryRequested ? recoveredPrefix :
      builtValid ? evaluatedPath : builtPath;
  output.errorCode = recoveryRequested ? recoveredError :
      builtValid ? evaluatedError : builtError;
  output.diagnostics = builtDiag;
}

} // namespace apa
