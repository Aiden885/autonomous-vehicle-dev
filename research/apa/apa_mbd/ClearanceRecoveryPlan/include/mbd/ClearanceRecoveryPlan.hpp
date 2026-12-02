#pragma once

#include "FuncModule.hpp"
#include "ApaRecoverySupport.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ClearanceRecoveryPlanTraits 净距恢复规划特征定义 */
struct ClearanceRecoveryPlanTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Real startX = 0.0;                    ///< 局部起点 X (m)
    Real startY = 0.0;                    ///< 局部起点 Y (m)
    Real startYaw = 0.0;                  ///< 局部起点航向 (rad)
    Boolean requestRecovery = false;      ///< 决策模块下达的恢复请求
    DecisionContextData decisionContext{}; ///< 当前决策模块输出的状态机上下文
    VehicleFeedbackData feedback{};       ///< 同帧世界坐标系后轴车辆反馈
    ParkingTaskData task{};                ///< 当前生效的世界坐标系泊车任务请求
    EnvironmentObstacleData environment{}; ///< 同帧动态场景与静态地图约束
    Boolean enabled = true;                ///< 恢复规划使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ParkingPathData recoveryPrefix{};     ///< 经校验的完整世界坐标轨迹，而非孤立恢复前缀
    Boolean recoveryReady = false;        ///< 拼接恢复轨迹与常规重规划共用的就绪标志
    Integer errorCode = 0;                ///< 错误码 (65:被拒或不可用, 66:Worker 规划失败, 67:超时)
  };

  /** @brief 严格贯彻来自 apaTrackingPolicy.h 的标定红线 */
  struct Param {
    Real prefixLength = 0.8;              ///< 前缀最大脱困行程 (m)
    Real recoverySpeed = 0.15;            ///< 恢复前缀最高限速 (m/s) - 严格红线 0.15 m/s
    Real maxRecoveryTimeout = 15.0;       ///< 恢复最大允许耗时 (s) - 严格红线 15.0 s
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 停稳后规划净距恢复前缀与后续完整轨迹，或直接重规划
 */
class ClearanceRecoveryPlan : public FuncModule<ClearanceRecoveryPlanTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 根据原生停稳确认规划完整世界坐标轨迹
   * @cn_name 净距恢复前缀规划元件
   * @type element
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 恢复组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
