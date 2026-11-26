#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ValidateInput.hpp"
#include "ApaDecision.hpp"
#include "ApaPlanning.hpp"
#include "ApaPlanningWorker.hpp"
#include "ApaControl.hpp"
#include "PublishOutput.hpp"

namespace apa {

/** @brief ApaSystemTraits 自动泊车顶层系统特征集合 */
struct ApaSystemTraits {
  /** @brief 顶层外部物理输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 原始底盘反馈位姿
    ParkingTaskData task{};               ///< 原始任务与车位定义
    EnvironmentObstacleData environment{};///< 原始感知环境与障碍物
  };

  /** @brief 顶层外部发布输出端口 */
  struct Output {
    PublishReportData report{};           ///< 状态发布与诊断汇总
    ActuatorCommand actuatorCmd{};        ///< 底层执行器油门/刹车/转向指令
    Boolean systemActive = false;         ///< 系统使能活跃标志
  };

  struct Param {
    Boolean usePlanningWorker = false;   ///< Select the optional isolated Linux executor
    Real planningWorkerTimeout = 5.0;    ///< Wall-clock worker timeout (s)
  };

  /** @brief 顶层跨周期记忆状态（解耦规划与控制时序） */
  struct State {
    ParkingPathData lastPlannedPath{};    ///< 锁存的最新规划轨迹
    Boolean hasNewPlan = false;           ///< Success or failure result pending for decision
    Boolean trackingFinished = false;  ///< 控制器报告跟踪结束，用于下一帧决策
    Boolean emergencyTriggered = false;  ///< 控制器报告紧急制动，用于下一帧决策
    Integer latchedInputError = 0;  ///< 顶层锁存的输入错误码 (0: 无错误)
    Boolean hasFrame = false;  ///< 是否已有处理过的物理反馈帧
    Real lastTimestamp = 0.0;  ///< 上一已处理物理帧的时间戳 (s)
    ParkingTaskData activeTask{};  ///< 当前激活任务及其冻结车位定义
    VehicleFeedbackData lastFeedback{};  ///< 上一帧车辆反馈，用于重放核对
    EnvironmentObstacleData lastScene{};  ///< 上一帧场景，用于版本和重放核对
    Output cachedOutput{};  ///< 上次处理的输出，供同帧重放
  };

  /** @brief 顶层 5 大一级模块实例 */
  struct Sub {
    ValidateInput validateInput;  ///< 车辆、任务、场景输入校验子组件
    ApaDecision apaDecision;  ///< 泊车任务和恢复决策子组件
    ApaPlanning apaPlanning;  ///< 可展开的路径规划子组件
    ApaControl apaControl;  ///< 运动控制和执行器计算子组件
    PublishOutput publishOutput;  ///< 系统状态和执行器指令汇总子组件
  };
};

/**
 * @brief 自动泊车全功能顶层系统级编排复合组件（Level 0 Block）
 */
class ApaSystem : public FuncModule<ApaSystemTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 全局串联输入校验、任务与恢复决策、路径规划、运动控制及发布协议全流水线
   * @cn_name 自动泊车系统编排组件
   * @type component
   * @tag_level0 自动泊车库
   * @tag_level1 系统包
   * @tag_level2 系统编排组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
  void resetState() override;
  void setState(const State& state) override;
  void setParam(const Param& param) override;
  void resetParam() override;

 private:
  planning::Worker planner_;  ///< 后台规划进程调度器
};

} // namespace apa
