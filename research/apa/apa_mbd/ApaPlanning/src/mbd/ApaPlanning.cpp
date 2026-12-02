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
  /** @brief 调度规划场景准备子模块，完成输入快照冻结与起点安全检查 */
  PreparePlanningSceneTraits::Input prepareScene_in{};
  prepareScene_in.feedback = input.feedback;
  prepareScene_in.environment = input.environment;
  prepareScene_in.enabled = input.enabled;
  PreparePlanningSceneTraits::Output prepareScene_out{};
  sub_.prepareScene.run(prepareScene_in, prepareScene_out);

  /** @brief 场景就绪后调度规划请求解析子模块，构建车位坐标与目标约束 */
  const Boolean resolveEnabled = input.enabled && prepareScene_out.readyForPlanning;
  ResolvePlanningRequestTraits::Input resolveRequest_in{};
  resolveRequest_in.feedback = prepareScene_out.preparedFeedback;
  resolveRequest_in.task = input.task;
  resolveRequest_in.environment = prepareScene_out.preparedEnvironment;
  resolveRequest_in.enabled = resolveEnabled;
  ResolvePlanningRequestTraits::Output resolveRequest_out{};
  sub_.resolveRequest.run(resolveRequest_in, resolveRequest_out);

  /** @brief 判断常规规划前置就绪标志与净距恢复分支使能条件 */
  const Boolean ready = resolveEnabled && resolveRequest_out.isResolved;
  const Boolean recoveryStatePending = input.decisionContext.recoveryState == 4;
  const Boolean nativeFeedbackAbsent = !input.feedback.native.present;
  const Boolean fallbackRecoveryActive = recoveryStatePending && nativeFeedbackAbsent;
  const Boolean recoveryTrigger = input.decisionContext.requestRecovery || fallbackRecoveryActive;
  const Boolean recoveryRequested = input.enabled && recoveryTrigger;

  /** @brief 调度净距恢复与续接轨迹规划子模块 */
  ClearanceRecoveryPlanTraits::Input recoveryPlan_in{};
  recoveryPlan_in.startX = resolveRequest_out.localStartX;
  recoveryPlan_in.startY = resolveRequest_out.localStartY;
  recoveryPlan_in.startYaw = resolveRequest_out.localStartYaw;
  recoveryPlan_in.requestRecovery = recoveryRequested;
  recoveryPlan_in.decisionContext = input.decisionContext;
  recoveryPlan_in.feedback = input.feedback;
  recoveryPlan_in.task = input.task;
  recoveryPlan_in.environment = input.environment;
  recoveryPlan_in.enabled = recoveryRequested;
  ClearanceRecoveryPlanTraits::Output recoveryPlan_out{};
  sub_.recoveryPlan.run(recoveryPlan_in, recoveryPlan_out);

  /** @brief 非恢复模式且前置解析成功时，调度常规泊车候选轨迹生成子模块 */
  const Boolean regularMode = !recoveryRequested;
  const Boolean generateEnabled = ready && regularMode;
  GenerateCandidatesTraits::Input generateCandidates_in{};
  generateCandidates_in.request = resolveRequest_out.nativeRequest;
  generateCandidates_in.task = input.task;
  generateCandidates_in.environment = prepareScene_out.preparedEnvironment;
  generateCandidates_in.enabled = generateEnabled;
  generateCandidates_in.parkingAction = resolveRequest_out.parkingAction;
  generateCandidates_in.slotKind = resolveRequest_out.targetSlotKind;
  GenerateCandidatesTraits::Output generateCandidates_out{};
  sub_.generateCandidates.run(generateCandidates_in, generateCandidates_out);

  /** @brief 汇总上游故障码并调度规划结果装配子模块 */
  const Boolean buildEnabled = input.enabled && regularMode;
  const Boolean planningDisabled = !input.enabled;
  const Boolean sceneRejected = !prepareScene_out.readyForPlanning;
  const Boolean requestRejected = !resolveRequest_out.isResolved;
  Integer upstreamError;
  if (planningDisabled) {
    upstreamError = 0;
  } else if (recoveryRequested) {
    upstreamError = recoveryPlan_out.errorCode;
  } else if (sceneRejected) {
    upstreamError = prepareScene_out.errorCode;
  } else if (requestRejected) {
    upstreamError = resolveRequest_out.errorCode;
  } else {
    upstreamError = generateCandidates_out.errorCode;
  }
  BuildPlanResultTraits::Input buildResult_in{};
  buildResult_in.localPath = generateCandidates_out.candidatePath;
  buildResult_in.task = input.task;
  buildResult_in.nativeResult = generateCandidates_out.result;
  buildResult_in.errorCode = upstreamError;
  buildResult_in.enabled = buildEnabled;
  BuildPlanResultTraits::Output buildResult_out{};
  sub_.buildResult.run(buildResult_in, buildResult_out);

  /** @brief 对已装配的世界坐标候选轨迹执行结构、扫掠与质量综合筛选 */
  const Boolean evalEnabled = buildEnabled && buildResult_out.resultValid;
  EvaluateCandidatesTraits::Input evaluateCandidates_in{};
  evaluateCandidates_in.candidatePath = buildResult_out.finalPath;
  evaluateCandidates_in.environment = prepareScene_out.preparedEnvironment;
  evaluateCandidates_in.enabled = evalEnabled;
  EvaluateCandidatesTraits::Output evaluateCandidates_out{};
  sub_.evaluateCandidates.run(evaluateCandidates_in, evaluateCandidates_out);

  /** @brief 显式合流恢复分支、通过安全门路径与失败兜底结果至顶层输出 */
  const Boolean resultValid = buildResult_out.resultValid;
  const Boolean evaluationPassed = evaluateCandidates_out.passedSafetyGate;
  Boolean selectedSuccess;
  Integer selectedError;
  if (recoveryRequested) {
    selectedSuccess = recoveryPlan_out.recoveryReady;
    output.plannedPath = recoveryPlan_out.recoveryPrefix;
    selectedError = recoveryPlan_out.errorCode;
  } else if (resultValid) {
    selectedSuccess = evaluationPassed;
    output.plannedPath = evaluateCandidates_out.evaluatedPath;
    selectedError = evaluateCandidates_out.errorCode;
  } else {
    selectedSuccess = false;
    output.plannedPath = buildResult_out.finalPath;
    selectedError = buildResult_out.errorCode;
  }
  /** @brief 归并规划使能关闭时的零错误码并映射成功标志与诊断明细 */
  Integer outError;
  if (planningDisabled) {
    outError = 0;
  } else {
    outError = selectedError;
  }
  const Boolean planningSuccess = input.enabled && selectedSuccess;
  output.planningSuccess = planningSuccess;
  output.errorCode = outError;
  output.diagnostics = buildResult_out.diagnostics;
}

} // namespace apa
