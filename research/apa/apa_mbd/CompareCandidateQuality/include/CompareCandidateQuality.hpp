#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief CompareCandidateQualityTraits 候选路径质量比选特征定义 */
struct CompareCandidateQualityTraits {
  struct Input {
    ParkingPathData candidatePath{};      ///< 待评估候选路径
    Real minObstacleDistance = 999.0;     ///< 该候选最小静态障碍物净距 (m)
    Integer prerequisiteError = 0;        ///< 结构或扫掠检查错误
  };

  struct Output {
    Real evaluatedCost = 0.0;             ///< 综合质量代价分数 (越低越优)
    Boolean accepted = false;             ///< 是否通过质量门限
    ParkingPathData evaluatedPath{}; ///< 通过筛选的路径或拒绝状态
    Integer errorCode = 0; ///< 质量门或上游安全门错误码
  };

  struct Param {
    Real lengthWeight = 1.0;              ///< 路径长度代价权重
    Real segmentWeight = 3.0;             ///< 换向折返代价权重
    Real clearanceWeight = 2.0;           ///< 障碍物净距惩罚权重
  };

  struct State {};
  struct Sub {};
};

/**
 * @brief 综合长度、折返次数与安全净距的候选路径代价打分原子组件
 */
class CompareCandidateQuality : public FuncModule<CompareCandidateQualityTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 计算候选轨迹多目标综合代价函数，筛除劣质解
   * @cn_name 候选路径质量比选元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 筛选组
   * @tag_level3 质量比选
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
