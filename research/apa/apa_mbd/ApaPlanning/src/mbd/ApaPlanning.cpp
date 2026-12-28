#include "ApaPlanning.hpp"

namespace apa {

/**
 * @brief 编排场景准备、请求解析、1112几何及搜索、恢复前缀与世界坐标系安全门
 * @cn_name APA规划
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 规划总控组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void ApaPlanning::run(const Input& input, Output& output) {
  /** @brief 调度规划场景准备子模块，完成输入快照冻结与起点安全检查 */
  PreparePlanningSceneTraits::Input prepareScene_in;
  prepareScene_in.feedback = input.feedback;
  prepareScene_in.environment = input.environment;
  prepareScene_in.enabled = input.enabled;
  PreparePlanningSceneTraits::Output prepareScene_out;
  sub_.prepareScene.run(prepareScene_in, prepareScene_out);

  /** @brief 场景就绪后调度规划请求解析子模块，构建车位坐标与目标约束 */
  const Boolean snapshotReady0 = prepareScene_out.readyForPlanning;
  const Boolean resolveEnabled0 = input.enabled && snapshotReady0;
  ResolvePlanningRequestTraits::Input resolveRequest_in;
  resolveRequest_in.feedback = prepareScene_out.preparedFeedback;
  resolveRequest_in.task = input.task;
  resolveRequest_in.environment = prepareScene_out.preparedEnvironment;
  resolveRequest_in.enabled = resolveEnabled0;
  ResolvePlanningRequestTraits::Output resolveRequest_out;
  sub_.resolveRequest.run(resolveRequest_in, resolveRequest_out);

  /** @brief 判断常规规划前置就绪标志与净距恢复分支使能条件 */
  const Boolean requestResolved0 = resolveRequest_out.isResolved;
  const Boolean ready0 = resolveEnabled0 && requestResolved0;
  const Boolean recoveryStatePending0 = input.decisionContext.recoveryState == 4;
  const Boolean nativeFeedbackAbsent0 = !input.feedback.native.present;
  const Boolean fallbackRecoveryActive0 = recoveryStatePending0 && nativeFeedbackAbsent0;
  const Boolean recoveryTrigger0 = input.decisionContext.requestRecovery || fallbackRecoveryActive0;
  const Boolean recoveryRequested0 = input.enabled && recoveryTrigger0;

  /** @brief 调度净距恢复与续接轨迹规划子模块 */
  ClearanceRecoveryPlanTraits::Input recoveryPlan_in;
  recoveryPlan_in.startX = resolveRequest_out.localStartX;
  recoveryPlan_in.startY = resolveRequest_out.localStartY;
  recoveryPlan_in.startYaw = resolveRequest_out.localStartYaw;
  recoveryPlan_in.requestRecovery = recoveryRequested0;
  recoveryPlan_in.decisionContext = input.decisionContext;
  recoveryPlan_in.feedback = input.feedback;
  recoveryPlan_in.task = input.task;
  recoveryPlan_in.environment = input.environment;
  recoveryPlan_in.enabled = recoveryRequested0;
  ClearanceRecoveryPlanTraits::Output recoveryPlan_out;
  sub_.recoveryPlan.run(recoveryPlan_in, recoveryPlan_out);

  /** @brief 非恢复模式且前置解析成功时，调度常规泊车候选轨迹生成子模块 */
  const Boolean regularMode0 = !recoveryRequested0;
  const Boolean generateEnabled0 = ready0 && regularMode0;
  GenerateCandidatesTraits::Input generateCandidates_in;
  generateCandidates_in.request = resolveRequest_out.nativeRequest;
  generateCandidates_in.task = input.task;
  generateCandidates_in.environment = prepareScene_out.preparedEnvironment;
  generateCandidates_in.enabled = generateEnabled0;
  generateCandidates_in.parkingAction = resolveRequest_out.parkingAction;
  generateCandidates_in.slotKind = resolveRequest_out.targetSlotKind;
  GenerateCandidatesTraits::Output generateCandidates_out;
  sub_.generateCandidates.run(generateCandidates_in, generateCandidates_out);

  /** @brief 经选择元件汇总上游故障码并调度规划结果装配子模块 */
  SelectUpstreamErrorTraits::Input selectUpstreamError_in;
  selectUpstreamError_in.snapshotReady = snapshotReady0;
  selectUpstreamError_in.requestResolved = requestResolved0;
  selectUpstreamError_in.prepareErrorCode = prepareScene_out.errorCode;
  selectUpstreamError_in.resolveErrorCode = resolveRequest_out.errorCode;
  selectUpstreamError_in.candidateErrorCode = generateCandidates_out.errorCode;
  SelectUpstreamErrorTraits::Output selectUpstreamError_out;
  sub_.selectUpstreamError.run(selectUpstreamError_in, selectUpstreamError_out);

  const Boolean buildEnabled0 = input.enabled && regularMode0;
  BuildPlanResultTraits::Input buildResult_in;
  buildResult_in.localPath = generateCandidates_out.candidatePath;
  buildResult_in.task = input.task;
  buildResult_in.nativeResult = generateCandidates_out.result;
  buildResult_in.errorCode = selectUpstreamError_out.upstreamError;
  buildResult_in.enabled = buildEnabled0;
  BuildPlanResultTraits::Output buildResult_out;
  sub_.buildResult.run(buildResult_in, buildResult_out);

  /** @brief 对已装配的世界坐标候选轨迹执行结构、扫掠与质量综合筛选 */
  const Boolean resultValid0 = buildResult_out.resultValid;
  const Boolean evalEnabled0 = buildEnabled0 && resultValid0;
  EvaluateCandidatesTraits::Input evaluateCandidates_in;
  evaluateCandidates_in.candidatePath = buildResult_out.finalPath;
  evaluateCandidates_in.environment = prepareScene_out.preparedEnvironment;
  evaluateCandidates_in.enabled = evalEnabled0;
  EvaluateCandidatesTraits::Output evaluateCandidates_out;
  sub_.evaluateCandidates.run(evaluateCandidates_in, evaluateCandidates_out);

  /** @brief 按恢复或常规评估结果选择最终路径和诊断 */
  const Boolean evaluationPassed0 = evaluateCandidates_out.passedSafetyGate;
  const Boolean regularSuccess0 = resultValid0 && evaluationPassed0;
  SelectPlanOutputTraits::Input selectOutput_in;
  selectOutput_in.enabled = input.enabled;
  selectOutput_in.recoveryRequested = recoveryRequested0;
  selectOutput_in.resultValid = resultValid0;
  selectOutput_in.recoveryReady = recoveryPlan_out.recoveryReady;
  selectOutput_in.recoveryError = recoveryPlan_out.errorCode;
  selectOutput_in.recoveryPath = recoveryPlan_out.recoveryPrefix;
  selectOutput_in.regularSuccess = regularSuccess0;
  selectOutput_in.evaluateError = evaluateCandidates_out.errorCode;
  selectOutput_in.evaluatedPath = evaluateCandidates_out.evaluatedPath;
  selectOutput_in.buildError = buildResult_out.errorCode;
  selectOutput_in.finalPath = buildResult_out.finalPath;
  SelectPlanOutputTraits::Output selectOutput_out;
  sub_.selectOutput.run(selectOutput_in, selectOutput_out);
  output.plannedPath = selectOutput_out.plannedPath;
  output.planningSuccess = selectOutput_out.planningSuccess;
  output.errorCode = selectOutput_out.errorCode;
  output.diagnostics = buildResult_out.diagnostics;
}

} // namespace apa
