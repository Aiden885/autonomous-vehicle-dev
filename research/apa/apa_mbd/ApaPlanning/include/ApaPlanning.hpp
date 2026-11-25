#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "PreparePlanningScene.hpp"
#include "ResolvePlanningRequest.hpp"
#include "ApaPlanningDiagnostics.hpp"
#include "EvaluateCandidates.hpp"
#include "ClearanceRecoveryPlan.hpp"
#include "BuildPlanResult.hpp"
#include "GenerateCandidates.hpp"

namespace apa {

/** @brief ApaPlanningTraits 异步路径规划主干复合组件特征集合 */
struct ApaPlanningTraits {
  struct Input {
    VehicleFeedbackData feedback{};       ///< 实时底盘反馈位姿
    ParkingTaskData task{};               ///< 目标车位与任务定义
    EnvironmentObstacleData environment{};///< 感知障碍物数据
    DecisionContextData decisionContext{};///< 决策状态机上下文 (含恢复使能等)
  };

  struct Output {
    ParkingPathData plannedPath{};        ///< 输出规划轨迹
    Boolean planningSuccess = false;      ///< 规划成功标志
    Integer errorCode = 0;                ///< 规划综合错误码
    ApaPlanningDiagnostics diagnostics{}; ///< 1112分支及故障明细
  };

  struct Param {};
  struct State {};

  struct Sub {
    PreparePlanningScene prepareScene;
    ResolvePlanningRequest resolveRequest;
    GenerateCandidates generateCandidates;
    EvaluateCandidates evaluateCandidates;
    ClearanceRecoveryPlan recoveryPlan;
    BuildPlanResult buildResult;
  };
};

/**
 * @brief 自动泊车全局路径规划总控复合组件
 */
class ApaPlanning : public FuncModule<ApaPlanningTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 编排场景准备、请求解析、1112几何及搜索、恢复前缀与世界坐标系安全门
   * @cn_name 异步路径规划主干组件
   * @type block
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 规划总控组
   * @tag_level3 全局规划流水线
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
