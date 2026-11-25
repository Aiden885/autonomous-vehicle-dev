#include "ApaPlanning.hpp"

namespace apa {

/**
 * @brief 编排场景准备、请求解析、1112几何及搜索、恢复前缀与世界坐标系安全门
 * @cn_name 异步路径规划主干组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 规划总控组
 * @tag_level3 全局规划流水线
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaPlanning::run(const Input& input, Output& output) {
  PreparePlanningSceneTraits::Input prepareIn{};
  prepareIn.feedback = input.feedback;
  prepareIn.environment = input.environment;
  PreparePlanningSceneTraits::Output prepared{};
  sub_.prepareScene.run(prepareIn, prepared);

  ResolvePlanningRequestTraits::Output resolved{};
  if (prepared.readyForPlanning) {
    ResolvePlanningRequestTraits::Input resolveIn{};
    resolveIn.feedback = prepared.preparedFeedback;
    resolveIn.task = input.task;
    resolveIn.environment = prepared.preparedEnvironment;
    sub_.resolveRequest.run(resolveIn, resolved);
  }

  const Boolean ready = prepared.readyForPlanning && resolved.isResolved;
  const Boolean recoveryRequested = input.decisionContext.requestRecovery ||
      (input.decisionContext.recoveryState == 4 && !input.feedback.native.present);
  ClearanceRecoveryPlanTraits::Output recovered{};
  if (recoveryRequested) {
    ClearanceRecoveryPlanTraits::Input recoveryIn{};
    recoveryIn.startX = resolved.localStartX;
    recoveryIn.startY = resolved.localStartY;
    recoveryIn.startYaw = resolved.localStartYaw;
    recoveryIn.requestRecovery = recoveryRequested;
    recoveryIn.decisionContext = input.decisionContext;
    recoveryIn.feedback = input.feedback;
    recoveryIn.task = input.task;
    recoveryIn.environment = input.environment;
    sub_.recoveryPlan.run(recoveryIn, recovered);
  }
  GenerateCandidatesTraits::Output generated{};
  if (ready && !recoveryRequested) {
    GenerateCandidatesTraits::Input generateIn{};
    generateIn.request = resolved.nativeRequest;
    generateIn.task = input.task;
    generateIn.environment = prepared.preparedEnvironment;
    generateIn.enabled = true;
    generateIn.parkingAction = resolved.parkingAction;
    generateIn.slotKind = resolved.targetSlotKind;
    sub_.generateCandidates.run(generateIn, generated);
  }

  const Integer upstreamError = recoveryRequested ? recovered.errorCode :
      !prepared.readyForPlanning ? prepared.errorCode :
      !resolved.isResolved ? resolved.errorCode :
      generated.errorCode;
  BuildPlanResultTraits::Input resultIn{};
  resultIn.localPath = generated.candidatePath;
  resultIn.task = input.task;
  resultIn.nativeResult = generated.result;
  resultIn.errorCode = upstreamError;
  BuildPlanResultTraits::Output built{};
  if (!recoveryRequested) sub_.buildResult.run(resultIn, built);

  EvaluateCandidatesTraits::Output evaluated{};
  if (built.resultValid) {
    EvaluateCandidatesTraits::Input evaluateIn{};
    evaluateIn.candidatePath = built.finalPath;
    evaluateIn.environment = prepared.preparedEnvironment;
    sub_.evaluateCandidates.run(evaluateIn, evaluated);
  }

  output.planningSuccess = recoveryRequested ? recovered.recoveryReady :
      built.resultValid && evaluated.passedSafetyGate;
  output.plannedPath = recoveryRequested ? recovered.recoveryPrefix :
      built.resultValid ? evaluated.evaluatedPath : built.finalPath;
  output.errorCode = recoveryRequested ? recovered.errorCode :
      built.resultValid ? evaluated.errorCode : built.errorCode;
  output.diagnostics = built.diagnostics;
}

} // namespace apa
