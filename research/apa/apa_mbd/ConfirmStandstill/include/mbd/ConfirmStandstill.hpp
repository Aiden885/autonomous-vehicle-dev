#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>

namespace apa {

/** @brief 核对底盘停稳状态与持续时长门限的接口 */
struct ConfirmStandstillTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};      ///< 校验后的底盘状态
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean stopped = false;             ///< 底盘速度和停稳时长满足门限
  };

  /** @brief 参数配置 */
  struct Param {
    Real standstillThreshold = 0.2;      ///< 停稳确认计时门限 (s)，与 AdvanceDecisionState、ExecuteSafeTracking 同步
  };

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class ConfirmStandstill : public FuncModule<ConfirmStandstillTraits> {
 public:
  ConfirmStandstill(Param param = Param{}, State state = State{})
      : FuncModule{Sub{}, std::move(param), std::move(state)} {}

  /**
   * @brief 根据底盘速度、停稳标志与持续时长确认车辆停稳
   * @cn_name 确认车辆停稳
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
