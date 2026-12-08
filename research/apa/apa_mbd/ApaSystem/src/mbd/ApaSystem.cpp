#include "ApaSystem.hpp"

namespace apa {

/**
 * @brief 纯顺序串联任务决策、条件使能规划与安全运动控制核心流水线
 * @cn_name 自动泊车系统编排组件
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 系统编排组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void ApaSystem::run(const Input& input, Output& output) {
  /** @brief 调度任务决策与恢复状态机子模块，更新规划许可与已接纳轨迹 */
  ApaDecisionTraits::Input apaDecision_in;
  apaDecision_in.feedback = input.feedback;
  apaDecision_in.task = input.task;
  apaDecision_in.plannedPath = input.plannedPath;
  apaDecision_in.pathReceived = input.pathReceived;
  apaDecision_in.trackingFinished = input.trackingFinished;
  apaDecision_in.emergencyTriggered = input.emergencyTriggered;
  apaDecision_in.resetTaskState = input.resetTaskState;
  ApaDecisionTraits::Output apaDecision_out;
  sub_.apaDecision.run(apaDecision_in, apaDecision_out);

  /** @brief 计算同步路径规划使能条件，并在允许时调度规划主干子模块 */
  const Boolean allowPlanning0 = apaDecision_out.allowPlanning;
  const Boolean runSyncPlanning0 = input.enableSyncPlanning && allowPlanning0;
  ApaPlanningTraits::Input apaPlanning_in;
  apaPlanning_in.feedback = input.feedback;
  apaPlanning_in.task = input.task;
  apaPlanning_in.environment = input.environment;
  apaPlanning_in.decisionContext = apaDecision_out.context;
  apaPlanning_in.enabled = runSyncPlanning0;
  ApaPlanningTraits::Output apaPlanning_out;
  sub_.apaPlanning.run(apaPlanning_in, apaPlanning_out);

  /** @brief 当任务复位或重新发起规划时重置控制器，并执行安全跟踪控制 */
  const Boolean ctrlReset0 = input.resetTaskState || allowPlanning0;
  ApaControlTraits::Input apaControl_in;
  apaControl_in.feedback = input.feedback;
  apaControl_in.path = apaDecision_out.acceptedPath;
  apaControl_in.environment = input.environment;
  apaControl_in.decisionContext = apaDecision_out.context;
  apaControl_in.resetTaskState = ctrlReset0;
  ApaControlTraits::Output apaControl_out;
  sub_.apaControl.run(apaControl_in, apaControl_out);

  /** @brief 汇总决策、同步规划及运动控制输出至顶层端口 */
  output.allowPlanning = apaDecision_out.allowPlanning;
  output.decisionContext = apaDecision_out.context;
  output.acceptedPath = apaDecision_out.acceptedPath;
  output.decisionErrorCode = apaDecision_out.errorCode;
  output.plannedPath = apaPlanning_out.plannedPath;
  output.planningSuccess = apaPlanning_out.planningSuccess;
  output.planningErrorCode = apaPlanning_out.errorCode;
  output.planningDiag = apaPlanning_out.diagnostics;
  output.controlCmd = apaControl_out.controlCmd;
  output.actuatorCmd = apaControl_out.actuatorCmd;
  output.trackingFinished = apaControl_out.trackingFinished;
  output.emergencyTriggered = apaControl_out.emergencyTriggered;
  output.controlErrorCode = apaControl_out.errorCode;
  output.committedProjectionValid = apaControl_out.committedProjectionValid;
  output.committedSegmentStartIndex = apaControl_out.committedSegmentStartIndex;
  output.committedSegmentEndIndex = apaControl_out.committedSegmentEndIndex;
  output.committedSegmentProgressM = apaControl_out.committedSegmentProgressM;
}

} // namespace apa
