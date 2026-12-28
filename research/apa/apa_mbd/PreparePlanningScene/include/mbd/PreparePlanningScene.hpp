#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "InitializeScene.hpp"
#include "CheckSnapshotStart.hpp"
#include "SelectSceneError.hpp"

namespace apa {

/** @brief PreparePlanningSceneTraits 场景准备复合组件特征集合 */
struct PreparePlanningSceneTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 实时底盘反馈
    EnvironmentObstacleData environment{};///< 实时感知环境
    Boolean enabled = true;               ///< 场景准备使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    VehicleFeedbackData preparedFeedback{};       ///< 冻结的规划起点
    EnvironmentObstacleData preparedEnvironment{};///< 冻结的环境
    Boolean readyForPlanning = false;             ///< 场景就绪且起点安全
    Integer errorCode = 0;                        ///< 准备错误码
  };

  /** @brief 无独立配置参数 */
  struct Param {};

  /** @brief 无跨帧状态记忆 */
  struct State {};

  /** @brief 级联依赖子模块（纯值语义） */
  struct Sub {
    InitializeScene initScene;  ///< 规划快照初始化子组件
    CheckSnapshotStart checkStart;  ///< 起点安全检查子组件
    SelectSceneError selectSceneError;  ///< 场景准备故障码选择元件
  };
};

/**
 * @brief 规划场景准备复合组件
 */
class PreparePlanningScene : public FuncModule<PreparePlanningSceneTraits> {
 public:
  PreparePlanningScene(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            InitializeScene(InitializeSceneTraits::Param{}, InitializeSceneTraits::State{}),
            CheckSnapshotStart(CheckSnapshotStartTraits::Param{
                .vehicleHalfWidth = 0.95,
                .minStartClearance = 0.15,
            }, CheckSnapshotStartTraits::State{}),
            SelectSceneError(SelectSceneErrorTraits::Param{}, SelectSceneErrorTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 调度场景深拷贝与起点安全检查
   * @cn_name 准备规划场景
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 准备组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
