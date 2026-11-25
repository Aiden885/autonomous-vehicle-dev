#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ValidateInputTraits 输入契约校验元件特征定义 */
struct ValidateInputTraits {
  /** @brief 外部输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 原始底盘反馈
    ParkingTaskData task{};               ///< 原始任务与车位数据
    EnvironmentObstacleData environment{};///< 原始障碍物数据
  };

  /** @brief 外部输出端口 */
  struct Output {
    Boolean valid = false;                ///< 综合输入合法性有效标志
    Integer errorCode = 0;                ///< 错误码 (0:正常, 1:底盘异常, 2:任务异常, 3:车位几何非法, 4:环境越界, 5:时钟异常)
    VehicleFeedbackData validatedFeedback{};    ///< 校验通过的底盘数据
    ParkingTaskData validatedTask{};            ///< 校验通过的任务数据
    EnvironmentObstacleData validatedEnvironment{}; ///< 校验通过的环境数据
  };

  /** @brief 模块标定参数 */
  struct Param {
    Real maxAllowedSpeed = 10.0;          ///< 最大允许车速 (m/s)
    Real maxAllowedYawRate = 1.5;         ///< 最大允许横摆角速度 (rad/s)
    Real minSlotLength = 3.5;             ///< 最小有效车位长度 (m)
    Real minSlotWidth = 1.8;              ///< 最小有效车位宽度 (m)
    Real maxClockJump = 0.5;              ///< 最大允许时钟跳跃 (s)
  };

  /** @brief 跨周期记忆状态 */
  struct State {
    Real lastTimestamp = 0.0;             ///< 上一周期时间戳
    Integer errorLatchCount = 0;          ///< 错误锁存计数
    Boolean isInitialized = false;        ///< 初始化标志
  };

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 输入契约与多源数据合法性校验原子组件
 */
class ValidateInput : public FuncModule<ValidateInputTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行高频底盘时钟、低频任务几何及动态障碍物边界契约校验
   * @cn_name 输入数据契约校验元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 接口包
   * @tag_level2 校验组
   * @tag_level3 输入契约
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
