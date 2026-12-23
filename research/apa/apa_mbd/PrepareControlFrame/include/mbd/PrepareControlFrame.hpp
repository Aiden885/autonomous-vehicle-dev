#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ValidateNativeTelemetry.hpp"
#include "ComputeRoadGravityProjection.hpp"

namespace apa {

/** @brief PrepareControlFrame 接口与组件特征 */
struct PrepareControlFrameTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback;       ///< 经校验的后轴底盘反馈，含带符号车速与前轮转角
    EnvironmentObstacleData environment;///< 环境障碍物
  };

  /** @brief 输出端口 */
  struct Output {
    ControlFramePreparationData prepared;  ///< 原生反馈的无状态校核结果
  };

  /** @brief 参数配置 */
  struct Param {};

  /** @brief 跨周期状态 */
  struct State {};

  /** @brief 子模块集合 */
  struct Sub {
    ValidateNativeTelemetry validateTelemetry;      ///< 核验原生遥测契约
    ComputeRoadGravityProjection projectGravity;    ///< 计算坡度重力投影
  };
};

/**
 * @brief 核验原生遥测并计算道路重力沿车体航向投影的无状态复合组件
 */
class PrepareControlFrame : public FuncModule<PrepareControlFrameTraits> {
 public:
  PrepareControlFrame(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ValidateNativeTelemetry(ValidateNativeTelemetryTraits::Param{},
                ValidateNativeTelemetryTraits::State{}),
            ComputeRoadGravityProjection(ComputeRoadGravityProjectionTraits::Param{},
                ComputeRoadGravityProjectionTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 核验物理反馈契约并计算沿车体方向的道路重力分量
   * @cn_name 准备控制帧
   * @type component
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
