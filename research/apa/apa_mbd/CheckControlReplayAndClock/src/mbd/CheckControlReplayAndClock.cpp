#include "CheckControlReplayAndClock.hpp"
#include "ApaControlSteps.hpp"

namespace apa {

/**
 * @brief 执行控帧时钟、幂等重放与前置合法性核验
 * @cn_name 核验控帧重放
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void CheckControlReplayAndClock::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤完成时钟、重放、路径切换与前置门控核验 */
  control::stepCheckControlReplayAndClock(
      input.feedback, input.path, input.environment, input.decisionContext,
      input.resetTaskState, input.prepared, input.currentTargetIndex,
      input.segmentStartIndex, input.lastTimestamp, input.lastSteerOutput,
      input.clockInitialized, input.replayInvalid, input.liveSceneSeen,
      input.lastLiveSceneVersion, input.lastTypedNativeFrameId,
      input.cachedInput, input.cachedOutput, input.nativeLongitudinal,
      input.segmentStallElapsed, input.segmentStallTracking, nullptr,
      output.replayContext);
}

} // namespace apa
