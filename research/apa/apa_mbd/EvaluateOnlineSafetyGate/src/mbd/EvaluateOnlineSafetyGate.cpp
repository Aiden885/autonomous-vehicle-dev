#include "EvaluateOnlineSafetyGate.hpp"

namespace apa {

/**
 * @brief 执行超速锁存与 1112 在线预测安全门判定
 * @cn_name 在线安全门评估
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateOnlineSafetyGate::run(const Input& input, Output& output) {
  apa::control::stepEvaluateOnlineSafetyGate(input.feedback, input.path, input.environment,
      input.replayContext, input.trackingContext, input.proposalContext, nullptr,
      output.safetyContext);
}

} // namespace apa
