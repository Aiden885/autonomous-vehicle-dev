#include "EvaluateStallGuard.hpp"

namespace apa {

/**
 * @brief 评估段尾/终点停滞保护 306 与短路径停滞计时
 * @cn_name 停滞保护评估
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateStallGuard::run(const Input& input, Output& output) {
  apa::control::stepEvaluateStallGuard(input.feedback, input.replayContext, input.trackingContext,
      input.proposalContext, input.commitStandstillThreshold, input.safetyContext,
      output.safetyContext);
}

} // namespace apa
