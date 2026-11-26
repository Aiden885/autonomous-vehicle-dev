#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "InitializeScene.hpp"
#include "CheckSnapshotStart.hpp"

namespace apa {

/** @brief PreparePlanningSceneTraits 场景准备复合组件特征集合 */
struct PreparePlanningSceneTraits {
  struct Input {
    VehicleFeedbackData feedback{};       ///< 实时底盘反馈
    EnvironmentObstacleData environment{};///< 实时感知环境
  };

  struct Output {
    VehicleFeedbackData preparedFeedback{};       ///< 冻结的规划起点
    EnvironmentObstacleData preparedEnvironment{};///< 冻结的环境
    Boolean readyForPlanning = false;             ///< 场景就绪且起点安全
    Integer errorCode = 0;                        ///< 准备错误码
  };

  struct Param {};
  struct State {};

  /** @brief 级联依赖子模块（纯值语义） */
  struct Sub {
    InitializeScene initScene;  ///< 规划快照初始化子组件
    CheckSnapshotStart checkStart;  ///< 起点安全检查子组件
  };
};

/**
 * @brief 规划场景准备复合组件
 */
class PreparePlanningScene : public FuncModule<PreparePlanningSceneTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 调度场景深拷贝与起点安全检查
   * @cn_name 规划场景准备组件
   * @type component
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 准备组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
