#include "ProposeLongitudinalAndSteer.hpp"
#include "ApaControlSteps.hpp"

namespace apa {

/**
 * @brief 执行本周期纵横向控制量试算与限幅
 * @cn_name 试算纵横控制
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void ProposeLongitudinalAndSteer::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤执行原生纵向试算、末端航向权重与转向限幅 */
  control::stepProposeLongitudinalAndSteer(
      input.feedback, input.path, input.environment, input.decisionContext,
      input.proposeResetTaskState, input.prepared, input.replayContext,
      input.trackingContext, input.maxAllowedSteer, input.lateralKp,
      input.headingKp, nullptr, output.proposalContext);
}

} // namespace apa
