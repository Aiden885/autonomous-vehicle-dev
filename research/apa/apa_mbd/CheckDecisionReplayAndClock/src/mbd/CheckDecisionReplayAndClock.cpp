#include "CheckDecisionReplayAndClock.hpp"

namespace apa {

/**
 * @brief 执行决策帧时钟、同帧重放与任务复位核验
 * @cn_name 核验决策重放
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void CheckDecisionReplayAndClock::run(const Input& input, Output& output) {
  /** @brief 判定新任务、时钟推进、契约模式与同帧重放命中 */
  DetectDecisionReplayTraits::Input detectReplay_in;
  detectReplay_in.feedback = input.feedback;
  detectReplay_in.task = input.task;
  detectReplay_in.emergencyTriggered = input.emergencyTriggered;
  detectReplay_in.resetTaskState = input.resetTaskState;
  detectReplay_in.clockValid = input.clockValid;
  detectReplay_in.inputsValid = input.inputsValid;
  detectReplay_in.currentState = input.currentState;
  detectReplay_in.activeTaskId = input.activeTaskId;
  detectReplay_in.standstillTimer = input.standstillTimer;
  detectReplay_in.recoveryTimer = input.recoveryTimer;
  detectReplay_in.pathAccepted = input.pathAccepted;
  detectReplay_in.storedPath = input.storedPath;
  detectReplay_in.lastTimestamp = input.lastTimestamp;
  detectReplay_in.clockInitialized = input.clockInitialized;
  detectReplay_in.nativeMode = input.nativeMode;
  detectReplay_in.latchedError = input.latchedError;
  detectReplay_in.recoveryId = input.recoveryId;
  detectReplay_in.pathVersion = input.pathVersion;
  detectReplay_in.recoveryRequestFrame = input.recoveryRequestFrame;
  detectReplay_in.nextRecoveryAttempt = input.nextRecoveryAttempt;
  detectReplay_in.failedRecoveryAttempts = input.failedRecoveryAttempts;
  detectReplay_in.consecutiveStallRecoveries = input.consecutiveStallRecoveries;
  detectReplay_in.totalRecoveryCycles = input.totalRecoveryCycles;
  DetectDecisionReplayTraits::Output detectReplay_out;
  sub_.detectReplay.run(detectReplay_in, detectReplay_out);

  /** @brief 更新新任务基线、时间增量、反馈契约与停稳累计时长 */
  UpdateDecisionClockBaselineTraits::Input updateBaseline_in;
  updateBaseline_in.feedback = input.feedback;
  updateBaseline_in.task = input.task;
  updateBaseline_in.clockValid = input.clockValid;
  updateBaseline_in.stopped = input.stopped;
  updateBaseline_in.replayContext = detectReplay_out.replayContext;
  updateBaseline_in.newTask = detectReplay_out.newTask;
  updateBaseline_in.newTick = detectReplay_out.newTick;
  UpdateDecisionClockBaselineTraits::Output updateBaseline_out;
  sub_.updateBaseline.run(updateBaseline_in, updateBaseline_out);

  output.replayContext = updateBaseline_out.replayContext;
}

} // namespace apa
