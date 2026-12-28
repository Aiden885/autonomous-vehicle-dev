#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaCandidateEvaluation.hpp>
namespace apa {

/** @brief CompareCandidateQualityTraits 候选路径质量比选特征定义 */
struct CompareCandidateQualityTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData candidatePath{};      ///< 待评估候选路径
    Real minObstacleDistance = 999.0;     ///< 该候选最小静态障碍物净距 (m)
    Integer prerequisiteError = 0;        ///< 结构或扫掠检查错误
    Boolean enabled = true;               ///< 质量比选使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Real evaluatedCost = 0.0;             ///< 综合质量代价分数 (越低越优)
    Boolean accepted = false;             ///< 是否通过质量门限
    ParkingPathData evaluatedPath{}; ///< 通过筛选的路径或拒绝状态
    Integer errorCode = 0; ///< 质量门或上游安全门错误码
  };

  /** @brief 多目标代价权重参数集合 */
  struct Param {
    Real lengthWeight = 1.0;              ///< 路径长度代价权重
    Real segmentWeight = 3.0;             ///< 换向折返代价权重
    Real clearanceWeight = 2.0;           ///< 障碍物净距惩罚权重
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 综合长度、折返次数与安全净距的候选路径代价打分原子组件
 */
class CompareCandidateQuality : public FuncModule<CompareCandidateQualityTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 根据路径总长度、折返次数与障碍物最小净距综合加权评估轨迹综合代价
   * @cn_name 计算路径代价
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 筛选组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
