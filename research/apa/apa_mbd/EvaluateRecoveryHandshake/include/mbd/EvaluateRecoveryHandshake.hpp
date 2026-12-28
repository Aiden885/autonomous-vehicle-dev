#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "CheckRecoveryBudget.hpp"
#include "ExecuteRecoveryHandshake.hpp"

namespace apa {

/** @brief EvaluateRecoveryHandshakeTraits 判定恢复握手特征定义 */
struct EvaluateRecoveryHandshakeTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};              ///< 校验后的底盘状态
    ParkingPathData plannedPath{};               ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;                ///< 本周期是否有新规划轨迹到达
    Boolean emergencyTriggered = false;          ///< 控制或在线安全门触发急停
    Boolean stopped = false;                     ///< 底盘速度和停稳时长满足门限
    Boolean pathStartMatches = false;            ///< 收到的合法路径起点与车辆位姿匹配
    DecisionPrimaryContextData primaryContext{}; ///< 主状态迁移阶段上下文
    Real standstillThreshold = 0.2;              ///< 恢复握手确认计时门限 (s)
    Real maxRecoveryDuration = 15.0;             ///< 净距恢复最大超时 (s)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionRecoveryContextData recoveryContext{}; ///< 恢复握手判定后的上下文
  };

  /** @brief 无状态复合组件无配置参数 */
  struct Param {};

  /** @brief 无状态复合组件无跨帧状态 */
  struct State {};

  /** @brief 子模块实例集合 */
  struct Sub {
    CheckRecoveryBudget checkBudget;             ///< 核验恢复耗时与重试次数预算
    ExecuteRecoveryHandshake executeHandshake;   ///< 执行原生停稳握手与离线重规划
  };
};

/**
 * @brief 编排恢复预算核验与停稳事务握手的无状态复合组件
 */
class EvaluateRecoveryHandshake : public FuncModule<EvaluateRecoveryHandshakeTraits> {
 public:
  EvaluateRecoveryHandshake(Param param = Param{}, State state = State{})
      : FuncModule{Sub{CheckRecoveryBudget{}, ExecuteRecoveryHandshake{}},
                   std::move(param), std::move(state)} {}

  /**
   * @brief 判定恢复超时与原生停稳事务握手
   * @cn_name 判定恢复握手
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
