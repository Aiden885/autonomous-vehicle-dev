#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief CheckRecoveryBudgetTraits 核验恢复预算特征定义 */
struct CheckRecoveryBudgetTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    DecisionPrimaryContextData primaryContext{}; ///< 主状态迁移阶段上下文
    Real maxRecoveryDuration = 15.0;             ///< 净距恢复最大超时 (s)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionRecoveryContextData recoveryContext{}; ///< 恢复预算核验后的上下文
    Boolean recoveryAllowed = false;               ///< 是否允许进入恢复停稳握手
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 核验恢复累计耗时与失败规划重试上限的无状态元件
 */
class CheckRecoveryBudget : public FuncModule<CheckRecoveryBudgetTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 累计恢复耗时并判定是否超限锁存 201
   * @cn_name 核验恢复预算
   * @type element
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
