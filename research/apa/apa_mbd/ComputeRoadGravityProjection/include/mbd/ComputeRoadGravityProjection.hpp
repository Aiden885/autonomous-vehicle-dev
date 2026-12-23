#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>

namespace apa {

/** @brief ComputeRoadGravityProjectionTraits 计算坡度重力投影特征定义 */
struct ComputeRoadGravityProjectionTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{}; ///< 经校验的后轴底盘反馈，含航向与道路重力分量
    Boolean nativePresent = false;  ///< 输入携带原生执行反馈标志
    Boolean telemetryValid = false; ///< 遥测契约校验通过标志
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlFramePreparationData prepared{}; ///< 原生反馈校核与重力投影结果
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 校核道路重力分量幅值并投影至车体纵向航向，组装控制帧准备结果
 */
class ComputeRoadGravityProjection : public FuncModule<ComputeRoadGravityProjectionTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 计算沿车体航向投影的道路重力分量并汇总样本匹配标志
   * @cn_name 计算坡度重力投影
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-21
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
