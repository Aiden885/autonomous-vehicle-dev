#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "PreparePlanningScene.hpp"
#include "ResolvePlanningRequest.hpp"
#include "ClearanceRecoveryPlan.hpp"
#include "GenerateCandidates.hpp"
#include "SelectUpstreamError.hpp"
#include "BuildPlanResult.hpp"
#include "EvaluateCandidates.hpp"
#include "SelectPlanOutput.hpp"

namespace apa {

/** @brief ApaPlanningTraits 异步路径规划主干复合组件特征集合 */
struct ApaPlanningTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 实时底盘反馈位姿
    ParkingTaskData task{};               ///< 目标车位与任务定义
    EnvironmentObstacleData environment{};///< 感知障碍物数据
    DecisionContextData decisionContext{};///< 决策状态机上下文 (含恢复使能等)
    Boolean enabled = true;               ///< 规划使能开关 (false 时零开销直通)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ParkingPathData plannedPath{};        ///< 输出规划轨迹
    Boolean planningSuccess = false;      ///< 规划成功标志
    Integer errorCode = 0;                ///< 规划综合错误码
    ApaPlanningDiagnostics diagnostics{}; ///< 1112分支及故障明细
  };

  /** @brief 无独立配置参数 */
  struct Param {};

  /** @brief 无跨帧状态记忆 */
  struct State {};

  /** @brief 规划主干级联子模块集合 */
  struct Sub {
    PreparePlanningScene prepareScene;  ///< 规划场景快照和起点检查子组件
    ResolvePlanningRequest resolveRequest;  ///< 车位与规划请求解析子组件
    ClearanceRecoveryPlan recoveryPlan;  ///< 净距恢复与续接路径规划子组件
    GenerateCandidates generateCandidates;  ///< 常规泊车候选生成子组件
    SelectUpstreamError selectUpstreamError;  ///< 上游规划阶段故障码选择元件
    BuildPlanResult buildResult;  ///< 规划结果组装子组件
    EvaluateCandidates evaluateCandidates;  ///< 候选路径评估子组件
    SelectPlanOutput selectOutput;  ///< 在恢复与常规规划之间选择规划输出
  };
};

/**
 * @brief 自动泊车全局路径规划总控复合组件
 */
class ApaPlanning : public FuncModule<ApaPlanningTraits> {
 public:
  ApaPlanning(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            PreparePlanningScene(PreparePlanningSceneTraits::Param{},
                PreparePlanningSceneTraits::State{}),
            ResolvePlanningRequest(ResolvePlanningRequestTraits::Param{},
                ResolvePlanningRequestTraits::State{}),
            ClearanceRecoveryPlan(ClearanceRecoveryPlanTraits::Param{}, ClearanceRecoveryPlanTraits::State{}),
            GenerateCandidates(GenerateCandidatesTraits::Param{},
                GenerateCandidatesTraits::State{}),
            SelectUpstreamError(SelectUpstreamErrorTraits::Param{},
                SelectUpstreamErrorTraits::State{}),
            BuildPlanResult(BuildPlanResultTraits::Param{}, BuildPlanResultTraits::State{}),
            EvaluateCandidates(EvaluateCandidatesTraits::Param{},
                EvaluateCandidatesTraits::State{}),
            SelectPlanOutput(SelectPlanOutputTraits::Param{}, SelectPlanOutputTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 编排场景准备、请求解析、1112几何及搜索、恢复前缀与世界坐标系安全门
   * @cn_name APA规划
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 规划总控组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
