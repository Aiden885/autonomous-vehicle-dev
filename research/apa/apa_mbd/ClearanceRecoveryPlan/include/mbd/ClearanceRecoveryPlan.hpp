#pragma once

#include "ApaTypes.hpp"
#include "CheckRecoveryEligibility.hpp"
#include "PlanRecoveryTrajectory.hpp"
#include "AssembleRecoveryPath.hpp"

namespace apa {

/** @brief 净距恢复规划外部接口 */
struct ClearanceRecoveryPlanTraits {
  /** @brief 外部输入端口；三个局部起点字段为原接口保留 */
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

  /** @brief 参数由对应子元件持有 */
  struct Param {};

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 恢复规划子元件按流水线顺序声明 */
  struct Sub {
    CheckRecoveryEligibility checkEligibility;  ///< 资格检查
    PlanRecoveryTrajectory planTrajectory;  ///< 原生恢复规划
    AssembleRecoveryPath assemblePath;  ///< 世界坐标路径装配
  };
};

class ClearanceRecoveryPlan : public FuncModule<ClearanceRecoveryPlanTraits> {
 public:
  ClearanceRecoveryPlan(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            CheckRecoveryEligibility(CheckRecoveryEligibilityTraits::Param{
                .maxRecoveryTimeout = 15.0,
            }, CheckRecoveryEligibilityTraits::State{}),
            PlanRecoveryTrajectory(PlanRecoveryTrajectoryTraits::Param{
                .prefixLength = 0.8,
                .recoverySpeed = 0.15,
                .maxRecoveryTimeout = 15.0,
            }, PlanRecoveryTrajectoryTraits::State{}),
            AssembleRecoveryPath(AssembleRecoveryPathTraits::Param{
                .prefixLength = 0.8,
                .recoverySpeed = 0.15,
            }, AssembleRecoveryPathTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 编排恢复资格检查、原生轨迹规划和世界坐标路径装配
   * @cn_name 净距恢复规划
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 恢复组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
