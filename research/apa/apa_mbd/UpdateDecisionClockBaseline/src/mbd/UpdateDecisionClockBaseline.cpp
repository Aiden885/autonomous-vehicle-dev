#include "UpdateDecisionClockBaseline.hpp"

namespace apa {

/**
 * @brief 更新新任务基线、时钟增量与停稳时长
 * @cn_name 更新时钟基线
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void UpdateDecisionClockBaseline::run(const Input& input, Output& output) {
  /** @brief 命中缓存重放时保持重放上下文不变 */
  DecisionReplayContextData replayContext = input.replayContext;
  if (replayContext.useCache) {
    output.replayContext = replayContext;
    return;
  }

  /** @brief 更新新任务基线、时间增量、反馈契约与停稳累计时长 */
  const Boolean processingAllowed0 = replayContext.processingAllowed;
  if (input.newTask) {
    replayContext = DecisionReplayContextData{};
    replayContext.activeTaskId = input.task.taskId;
  }
  const Boolean accumulateTime0 = replayContext.clockInitialized && input.newTick;
  Real dt0 = 0.0;
  if (accumulateTime0) {
    dt0 = input.feedback.timestamp - replayContext.lastTimestamp;
  }
  const Boolean initializeMode0 = !replayContext.clockInitialized;
  if (initializeMode0) {
    replayContext.nativeMode = input.feedback.native.present;
  }
  if (input.clockValid) {
    replayContext.clockInitialized = true;
    replayContext.lastTimestamp = input.feedback.timestamp;
  }
  Real standstillTime0 = 0.0;
  if (input.stopped) {
    standstillTime0 = input.feedback.standstillDuration;
  }
  replayContext.standstillTimer = standstillTime0;
  replayContext.useCache = false;
  replayContext.processingAllowed = processingAllowed0;
  replayContext.dt = dt0;
  replayContext.enteringState = replayContext.currentState;
  output.replayContext = replayContext;
}

} // namespace apa
