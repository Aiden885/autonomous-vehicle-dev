#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"

namespace apa {

/** @brief CheckSnapshotStartTraits 快照起点安全性检查特征定义 */
struct CheckSnapshotStartTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData snapshotFeedback{};       ///< 规划起点快照
    EnvironmentObstacleData snapshotEnvironment{};///< 环境快照
    Boolean enabled = true;                       ///< 起点检查使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Boolean isStartSafe = false;                  ///< 起点是否满足规划求解安全条件
    Real minDistanceToObstacle = 999.0;           ///< 起点到最近障碍物的物理净距 (m)
    Integer startErrorCode = 0;                   ///< 起点检查错误码 (0:正常, 1:直接干涉, 2:净距不足)
  };

  /** @brief 起点安全裕量参数集合 */
  struct Param {
    Real vehicleHalfWidth = 0.95;                 ///< 车身半宽 (m)
    Real minStartClearance = 0.15;                ///< 允许规划的最小起始净距 (m)
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 快照起点物理干涉与初始净距核验原子组件
 */
class CheckSnapshotStart : public FuncModule<CheckSnapshotStartTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 校验规划起点是否与静态障碍物重叠或初始净距不足
   * @cn_name 快照起点安全性检查元件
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
