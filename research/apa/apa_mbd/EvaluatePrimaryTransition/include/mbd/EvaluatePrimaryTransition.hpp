#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "EvaluateStandbyAndPlan.hpp"
#include "EvaluateFollowingAndStall.hpp"

namespace apa {

/** @brief EvaluatePrimaryTransitionTraits 判定主状态迁移特征定义 */
struct EvaluatePrimaryTransitionTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};            ///< 校验后的底盘状态
    ParkingPathData plannedPath{};             ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;              ///< 本周期是否有新规划轨迹到达
    Boolean trackingFinished = false;          ///< 控制模块反馈当前段或整车跟踪结束
    Boolean emergencyTriggered = false;        ///< 控制或在线安全门触发急停
    Boolean stopped = false;                   ///< 底盘速度和停稳时长满足门限
    Boolean planValid = false;                 ///< 收到的规划路径通过结构校验
    Boolean pathStartMatches = false;          ///< 收到的合法路径起点与车辆位姿匹配
    Boolean atGoal = false;                    ///< 车辆位姿满足任务目标门限
    Integer planErrorCode = 0;                 ///< 规划无效时的错误码，缺省使用 101
    DecisionReplayContextData replayContext{}; ///< 决策时钟校验与重放上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionPrimaryContextData primaryContext{}; ///< 主状态迁移结果上下文
  };

  /** @brief 无状态复合组件无配置参数 */
  struct Param {};

  /** @brief 无状态复合组件无跨帧状态 */
  struct State {};

  /** @brief 子模块实例集合 */
  struct Sub {
    EvaluateStandbyAndPlan standbyAndPlan;       ///< 空闲、规划与无效输入迁移
    EvaluateFollowingAndStall followingAndStall; ///< 跟踪完成与两级停滞恢复计数迁移
  };
};

/**
 * @brief 编排空闲/规划态迁移与跟踪/停滞恢复迁移的无状态复合组件
 */
class EvaluatePrimaryTransition : public FuncModule<EvaluatePrimaryTransitionTraits> {
 public:
  EvaluatePrimaryTransition(Param param = Param{}, State state = State{})
      : FuncModule{Sub{EvaluateStandbyAndPlan{}, EvaluateFollowingAndStall{}},
                   std::move(param), std::move(state)} {}

  /**
   * @brief 判定决策空闲、规划、跟踪及故障迁移
   * @cn_name 判定主状态迁移
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-25
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
