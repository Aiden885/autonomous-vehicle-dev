#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>
#include <ApaDecisionSupport.hpp>
namespace apa {

/** @brief 判定当前车辆位姿是否到达目标位姿容差范围内的接口 */
struct CheckGoalPoseReachedTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};      ///< 校验后的底盘状态
    ParkingTaskData task{};              ///< 校验后的任务数据
    Boolean checkEnabled = false;        ///< 上游时钟与基础输入使能门控
    Boolean egoYawFinite = false;        ///< 本车航向角是否有限
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean atGoal = false;              ///< 车辆位姿满足任务目标门限
  };

  /** @brief 参数配置 */
  struct Param {
    Real goalDistTolerance = 0.10;       ///< 到位停车距离容差 (m)
    Real goalYawTolerance = 0.03490658503988659; ///< 到位停正角度容差 (rad)
  };

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class CheckGoalPoseReached : public FuncModule<CheckGoalPoseReachedTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 在使能与航向有限前提下判定车辆是否满足 10 cm / 2° 目标到位门限
   * @cn_name 判定车辆到位
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-10
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
