#include "ConfirmStandstill.hpp"

namespace apa {

/**
 * @brief 根据底盘速度、停稳标志与持续时长确认车辆停稳
 * @cn_name 确认车辆停稳
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void ConfirmStandstill::run(const Input& input, Output& output) {
  /** @brief 核对车速绝对值 <= 0.02 m/s、停稳标志及持续时长门限 */
  const Real absSpeed0 = std::fabs(input.feedback.speed);
  const Boolean lowSpeed0 = absSpeed0 <= 0.02;
  const Boolean standstillDwell0 = input.feedback.standstillDuration >= param_.standstillThreshold;
  const Boolean reportsStop0 = input.feedback.standstill && lowSpeed0;
  output.stopped = reportsStop0 && standstillDwell0;
}

} // namespace apa
