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
    Boolean trackingFinished = false;
    Boolean emergencyTriggered = false;
    Integer latchedInputError = 0;
    Boolean hasFrame = false;
    Real lastTimestamp = 0.0;
    ParkingTaskData activeTask{};
    VehicleFeedbackData lastFeedback{};
    EnvironmentObstacleData lastScene{};
    Output cachedOutput{};
  };

  /** @brief 顶层 5 大一级模块实例 */
  struct Sub {
    ValidateInput validateInput;
    ApaDecision apaDecision;
    ApaPlanning apaPlanning;
    ApaControl apaControl;
    PublishOutput publishOutput;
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
   * @type block
   * @tag_level0 自动泊车库
   * @tag_level1 系统包
   * @tag_level2 系统编排组
   * @tag_level3 全局闭环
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
  void advanceWorker(const ApaPlanning::Input& input);
  planning::Worker planner_;
};

} // namespace apa
