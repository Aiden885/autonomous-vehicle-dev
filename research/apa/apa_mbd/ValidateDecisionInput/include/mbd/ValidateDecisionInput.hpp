#pragma once

#include "FuncModule.hpp"
#include "ApaDecisionSupport.hpp"
#include <cmath>

namespace apa {

/** @brief 校验任务、时钟、车辆停稳、候选路径及目标位姿的接口 */
struct ValidateDecisionInputTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback;        ///< 校验后的底盘状态
    ParkingTaskData task;                ///< 校验后的任务数据
    ParkingPathData plannedPath;         ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;        ///< 本周期是否有新规划轨迹到达
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean clockValid = false;        ///< 时间戳有限且非负
    Boolean inputsValid = false;       ///< 车辆反馈有效且具有合法任务标识
    Boolean stopped = false;           ///< 底盘速度和停稳时长满足门限
    Boolean planValid = false;         ///< 收到的规划路径通过结构校验
    Boolean pathStartMatches = false;  ///< 收到的合法路径起点与车辆位姿匹配
    Boolean atGoal = false;            ///< 车辆位姿满足任务目标门限
    Integer planErrorCode = 0;         ///< 规划无效时的错误码，缺省使用 101
  };

  /** @brief 参数配置 */
  struct Param {
    Real standstillThreshold = 0.2;       ///< 停稳确认计时门限 (s)
    Real goalDistTolerance = 0.10;        ///< 到位停车距离容差 (m)
    Real goalYawTolerance = 0.03490658503988659; ///< 到位停正角度容差 (rad)
  };

  /** @brief 跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class ValidateDecisionInput : public FuncModule<ValidateDecisionInputTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 校验任务、时钟、车辆停稳、候选路径及目标位姿
   * @cn_name 决策输入校验
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
