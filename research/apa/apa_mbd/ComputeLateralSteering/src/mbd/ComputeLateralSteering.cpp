#include "ComputeLateralSteering.hpp"

namespace apa {

/**
 * @brief 执行本周期横向转向控制量计算与限幅
 * @cn_name 横向转向计算
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void ComputeLateralSteering::run(const Input& input, Output& output) {
  /** @brief 委托共享控制步骤执行末端航向权重修正与前轮转角限幅 */
  control::stepComputeLateralSteering(
      input.decisionContext, input.replayContext, input.trackingContext,
      input.longitudinalContext, input.maxAllowedSteer, input.lateralKp,
      input.headingKp, output.proposalContext);
}

} // namespace apa
