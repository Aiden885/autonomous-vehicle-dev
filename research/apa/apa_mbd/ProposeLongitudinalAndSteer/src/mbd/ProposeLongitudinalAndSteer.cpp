#include "ProposeLongitudinalAndSteer.hpp"

namespace apa {

/**
 * @brief 执行本周期纵横向控制量试算与限幅
 * @cn_name 试算纵横控制
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void ProposeLongitudinalAndSteer::run(const Input& input, Output& output) {
  /** @brief 执行原版纵向踏板与目标车速试算 */
  ComputeLongitudinalCommandTraits::Input computeLongitudinal_in;
  computeLongitudinal_in.feedback = input.feedback;
  computeLongitudinal_in.path = input.path;
  computeLongitudinal_in.environment = input.environment;
  computeLongitudinal_in.decisionContext = input.decisionContext;
  computeLongitudinal_in.proposeResetTaskState = input.proposeResetTaskState;
  computeLongitudinal_in.prepared = input.prepared;
  computeLongitudinal_in.replayContext = input.replayContext;
  computeLongitudinal_in.trackingContext = input.trackingContext;
  ComputeLongitudinalCommandTraits::Output computeLongitudinal_out;
  sub_.computeLongitudinal.run(computeLongitudinal_in, computeLongitudinal_out);

  /** @brief 执行末端航向权重修正与前轮转角限幅 */
  ComputeLateralSteeringTraits::Input computeLateral_in;
  computeLateral_in.decisionContext = input.decisionContext;
  computeLateral_in.replayContext = input.replayContext;
  computeLateral_in.trackingContext = input.trackingContext;
  computeLateral_in.longitudinalContext = computeLongitudinal_out.longitudinalContext;
  computeLateral_in.maxAllowedSteer = input.maxAllowedSteer;
  computeLateral_in.lateralKp = input.lateralKp;
  computeLateral_in.headingKp = input.headingKp;
  ComputeLateralSteeringTraits::Output computeLateral_out;
  sub_.computeLateral.run(computeLateral_in, computeLateral_out);

  output.proposalContext = computeLateral_out.proposalContext;
}

} // namespace apa
