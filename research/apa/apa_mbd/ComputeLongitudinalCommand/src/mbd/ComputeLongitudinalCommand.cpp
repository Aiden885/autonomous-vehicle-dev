#include "ComputeLongitudinalCommand.hpp"

namespace apa {

/**
 * @brief 执行本周期原生纵向指令试算
 * @cn_name 纵向指令试算
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void ComputeLongitudinalCommand::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤执行原版纵向踏板与目标车速试算 */
  control::stepComputeLongitudinalCommand(
      input.feedback, input.path, input.environment, input.decisionContext,
      input.proposeResetTaskState, input.prepared, input.replayContext,
      input.trackingContext, nullptr, output.longitudinalContext);
}

} // namespace apa
