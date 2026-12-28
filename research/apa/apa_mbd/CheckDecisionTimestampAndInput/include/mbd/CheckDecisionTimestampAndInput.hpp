#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>

namespace apa {

/** @brief 校验决策时间戳有限非负、输入有效性及车体航向有限性的接口 */
struct CheckDecisionTimestampAndInputTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};      ///< 校验后的底盘状态
    ParkingTaskData task{};              ///< 校验后的任务数据
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean clockValid = false;          ///< 时间戳有限且非负
    Boolean inputsValid = false;         ///< 车辆反馈有效且具有合法任务标识
    Boolean checkEnabled = false;        ///< 候选与目标位姿校验总使能
    Boolean egoYawFinite = false;        ///< 本车航向角是否有限
  };

  /** @brief 无参数配置 */
  struct Param {};

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class CheckDecisionTimestampAndInput : public FuncModule<CheckDecisionTimestampAndInputTraits> {
 public:
  CheckDecisionTimestampAndInput(Param param = Param{}, State state = State{})
      : FuncModule{Sub{}, std::move(param), std::move(state)} {}

  /**
   * @brief 校验时间戳有限非负、输入有效性及车体航向有限性
   * @cn_name 校验时间戳与输入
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
