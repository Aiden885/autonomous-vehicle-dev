#include "CheckDecisionTimestampAndInput.hpp"

namespace apa {

/**
 * @brief 校验时间戳有限非负、输入有效性及车体航向有限性
 * @cn_name 校验时间戳与输入
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void CheckDecisionTimestampAndInput::run(const Input& input, Output& output) {
  /** @brief 仅检查时间戳有限且非负，跨帧单调性与同帧重放由推进状态元件负责 */
  const Boolean timestampFinite0 = std::isfinite(input.feedback.timestamp);
  const Boolean timestampNonNegative0 = input.feedback.timestamp >= 0.0;
  const Boolean clockValid0 = timestampFinite0 && timestampNonNegative0;
  const Boolean taskIdValid0 = input.task.taskId > 0;
  const Boolean taskValid0 = input.task.taskValid && taskIdValid0;
  const Boolean inputsValid0 = input.feedback.valid && taskValid0;
  const Boolean checkEnabled0 = inputsValid0 && clockValid0;
  const Boolean egoYawFinite0 = std::isfinite(input.feedback.vehicleYaw);

  output.clockValid = clockValid0;
  output.inputsValid = inputsValid0;
  output.checkEnabled = checkEnabled0;
  output.egoYawFinite = egoYawFinite0;
}

} // namespace apa
