#pragma once

#include "FuncModule.hpp"
#include "ApaStaticSweep.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"

namespace apa {

/** @brief NormalizePlanningFrameTraits 规划坐标归一化转换特征定义 */
struct NormalizePlanningFrameTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 规划起点世界位姿
    ParkingTaskData task{};               ///< 目标车位世界位姿
    EnvironmentObstacleData environment{}; ///< 待归一化场景
    Boolean enabled = true;               ///< 坐标转换使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Real localStartX = 0.0;               ///< 车位入口局部系起点 X (m)
    Real localStartY = 0.0;               ///< 车位入口局部系起点 Y (m)
    Real localStartYaw = 0.0;             ///< 车位入口局部系起点航向 (rad)
    Real localTargetX = 0.0;              ///< 车位局部系目标停止点 X (m)
    Real localTargetY = 0.0;              ///< 车位局部系目标停止点 Y (m)
    Real localTargetYaw = 0.0;            ///< 车位局部系目标航向 (rad)
    Boolean isTransformValid = false;     ///< 坐标变换成功标志
    NativeParkingRequest nativeRequest{}; ///< 目标坐标系场景与起点
  };

  /** @brief 原子元件无配置参数 */
  struct Param {};

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 世界坐标系向车位标准化局部规划坐标系的齐次变换原子组件
 */
class NormalizePlanningFrame : public FuncModule<NormalizePlanningFrameTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行逆齐次变换，将当前自车位姿投影至车位入口规划基准系
   * @cn_name 规划坐标归一化转换元件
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
