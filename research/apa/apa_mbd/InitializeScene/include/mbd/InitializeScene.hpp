#pragma once

#include "FuncModule.hpp"
#include "ApaStaticSweep.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief InitializeSceneTraits 场景快照初始化特征定义 */
struct InitializeSceneTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 当前底盘位姿
    EnvironmentObstacleData environment{};///< 当前感知障碍物
    Boolean enabled = true;               ///< 快照初始化使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    VehicleFeedbackData snapshotFeedback{};     ///< 冻结的规划起点快照
    EnvironmentObstacleData snapshotEnvironment{}; ///< 冻结的环境障碍物快照
    Boolean snapshotReady = false;              ///< 快照就绪标志
    Integer snapshotErrorCode = 0; ///< 位姿或场景快照错误码
  };

  /** @brief 原子元件无配置参数 */
  struct Param {};

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 规划快照初始化与数据深拷贝原子组件
 */
class InitializeScene : public FuncModule<InitializeSceneTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 冻结当前车辆位姿与环境边界点列，隔离主线程动态干扰
   * @cn_name 场景快照初始化元件
   * @type element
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
