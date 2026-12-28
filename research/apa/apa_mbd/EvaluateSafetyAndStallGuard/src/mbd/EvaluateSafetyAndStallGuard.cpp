#include "EvaluateSafetyAndStallGuard.hpp"

namespace apa {

/**
 * @brief 执行安全扫掠、超速锁存与段尾停滞 306 判定
 * @cn_name 安全停滞评估
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateSafetyAndStallGuard::run(const Input& input, Output& output) {
  /** @brief 执行超速锁存、前置有效性检查与 1112 在线预测安全门 */
  EvaluateOnlineSafetyGateTraits::Input onlineSafetyGate_in;
  onlineSafetyGate_in.feedback = input.feedback;
  onlineSafetyGate_in.path = input.path;
  onlineSafetyGate_in.environment = input.environment;
  onlineSafetyGate_in.replayContext = input.replayContext;
  onlineSafetyGate_in.trackingContext = input.trackingContext;
  onlineSafetyGate_in.proposalContext = input.proposalContext;
  EvaluateOnlineSafetyGateTraits::Output onlineSafetyGate_out;
  sub_.onlineSafetyGate.run(onlineSafetyGate_in, onlineSafetyGate_out);

  /** @brief 融合段尾/终点停滞保护 306 判定与短路径停滞计时 */
  EvaluateStallGuardTraits::Input stallGuard_in;
  stallGuard_in.feedback = input.feedback;
  stallGuard_in.replayContext = input.replayContext;
  stallGuard_in.trackingContext = input.trackingContext;
  stallGuard_in.proposalContext = input.proposalContext;
  stallGuard_in.commitStandstillThreshold = input.commitStandstillThreshold;
  stallGuard_in.safetyContext = onlineSafetyGate_out.safetyContext;
  EvaluateStallGuardTraits::Output stallGuard_out;
  sub_.stallGuard.run(stallGuard_in, stallGuard_out);

  output.safetyContext = stallGuard_out.safetyContext;
}

} // namespace apa
