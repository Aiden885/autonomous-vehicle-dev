#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaStaticSweep.hpp>
namespace apa {

/** @brief TransformSlotToLocalFrameTraits 转换车位坐标特征定义 */
struct TransformSlotToLocalFrameTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};        ///< 原始世界坐标系车辆反馈
    ParkingTaskData task{};                ///< 目标车位几何与任务参数
    EnvironmentObstacleData environment{}; ///< 待转换环境边界与障碍点集
    Real localStartX = 0.0;                ///< 局部系起点 X (m)
    Real localStartY = 0.0;                ///< 局部系起点 Y (m)
    Real localStartYaw = 0.0;              ///< 局部系起点航向 (rad)
    Boolean isTransformValid = false;      ///< 前置校验与起点变换有效标志
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    NativeParkingRequest nativeRequest{};  ///< 目标坐标系场景、起点与原始反馈
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 将车位四角点、边界线与障碍物点集转换至目标局部坐标系并装配原生规划请求
 */
class TransformSlotToLocalFrame : public FuncModule<TransformSlotToLocalFrameTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 在前置校验通过后转换车位与场景要素并装配原生规划请求
   * @cn_name 转换车位坐标
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-12-18
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
