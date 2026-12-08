#include "ArbitrateControlOutput.hpp"

namespace apa {

/**
 * @brief 保持故障制动并映射执行指令和已提交投影
 * @cn_name 控制输出仲裁
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ArbitrateControlOutput::run(const Input& input, Output& output) {
  /** @brief 原样保留提交诊断；非激活或故障输出不得驱动油门 */
  output.controlCmd = input.result.controlCmd;
  output.actuatorCmd = input.result.actuatorCmd;
  output.trackingFinished = input.result.trackingFinished;
  output.emergencyTriggered = input.result.emergencyTriggered;
  output.errorCode = input.result.errorCode;
  output.committedProjectionValid = input.result.committedProjectionValid;
  output.committedSegmentStartIndex = input.result.committedSegmentStartIndex;
  output.committedSegmentEndIndex = input.result.committedSegmentEndIndex;
  output.committedSegmentProgressM = input.result.committedSegmentProgressM;
  const Boolean inactive0 = !input.result.controlCmd.controlActive;
  const Boolean fault0 = input.result.errorCode != 0;
  const Boolean inactiveOrFault0 = inactive0 || fault0;
  const Boolean brakeHold0 = inactiveOrFault0 || input.result.emergencyTriggered;
  if (brakeHold0) {
    output.actuatorCmd.throttlePedal = 0.0;
    output.actuatorCmd.brakePedal = 1.0;
  }
}

} // namespace apa
