#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <cmath>

namespace apa {

/** @brief BuildTargetConstraintsTraits 目标约束边界构建特征定义 */
struct BuildTargetConstraintsTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    NativeParkingRequest nativeRequest{}; ///< 含车位和障碍的目标坐标系请求
    ParkingTaskData task{};               ///< 任务与车位参数
    Real resolvedLength = 0.0;            ///< 已解析车位长
    Real resolvedWidth = 0.0;             ///< 已解析车位宽
    Boolean enabled = true;               ///< 目标约束构建使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    NativeParkingRequest nativeRequest{}; ///< 含车位和障碍的目标坐标系请求
    Real minTurningRadius = 4.8;          ///< 最小物理转弯半径约束 (m)
    Real goalPosTolerance = 0.15;         ///< 终点位置容差约束 (m)
    Real goalYawTolerance = 0.05;         ///< 终点航向容差约束 (rad)
    Integer targetSlotKind = 1;           ///< 确认的车位类型 (1:VT, 2:HT, 3:DTH, 4:VH)
    Integer parkingAction = 1;            ///< 确认的动作 (1:泊入, 2:泊出)
    Boolean constraintsReady = false;     ///< 约束构造就绪
  };

  /** @brief 默认运动学与终点容差参数集合 */
  struct Param {
    Real defaultMinRadius = 4.8;          ///< 标称最小转弯半径 (m)
    Real defaultPosTol = 0.15;            ///< 标称位置容差 (m)
    Real defaultYawTol = 0.05;            ///< 标称航向容差 (rad)
    Real controlSteerLimitRad = 0.6598714414429312; ///< 与控制组件一致的有效前轮转角上限 (rad)
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 目标边界、车辆最小运动学半径与容差边界生成原子组件
 */
class BuildTargetConstraints : public FuncModule<BuildTargetConstraintsTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 提取车位物理约束并绑定运动学转弯能力极值
   * @cn_name 目标约束边界构建元件
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
