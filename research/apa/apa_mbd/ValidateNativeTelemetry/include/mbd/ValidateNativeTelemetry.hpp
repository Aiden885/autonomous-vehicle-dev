#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>

namespace apa {

/** @brief ValidateNativeTelemetryTraits 核验原生遥测特征定义 */
struct ValidateNativeTelemetryTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};        ///< 经校验的后轴底盘反馈，含原生执行反馈
    EnvironmentObstacleData environment{}; ///< 环境障碍物与在线场景版本
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Boolean nativePresent = false;  ///< 输入携带原生执行反馈标志
    Boolean telemetryValid = false; ///< 遥测标识、帧号、场景版本与周期校验通过标志
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 校验原生执行反馈的标识长度、帧号、在线场景版本与物理步长周期
 */
class ValidateNativeTelemetry : public FuncModule<ValidateNativeTelemetryTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行原生遥测契约有效性核验
   * @cn_name 核验原生遥测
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
