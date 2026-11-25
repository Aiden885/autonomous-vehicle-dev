#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "CheckPathStructure.hpp"
#include "CheckCandidateSweep.hpp"
#include "CompareCandidateQuality.hpp"

namespace apa {

/** @brief EvaluateCandidatesTraits 候选路径综合筛选复合组件特征集合 */
struct EvaluateCandidatesTraits {
  struct Input {
    ParkingPathData candidatePath{};      ///< 待筛选候选轨迹
    EnvironmentObstacleData environment{};///< 局部环境障碍物
  };

  struct Output {
    ParkingPathData evaluatedPath{};      ///< 经过安全门审核的合格轨迹
    Boolean passedSafetyGate = false;     ///< 安全门通过标志
    Integer errorCode = 0;                ///< 筛选错误码
  };

  struct Param {};
  struct State {};

  struct Sub {
    CheckPathStructure structureCheck;
    CheckCandidateSweep sweepCheck;
    CompareCandidateQuality qualityCompare;
  };
};

/**
 * @brief 候选轨迹多维安全门与综合评分筛选复合组件
 */
class EvaluateCandidates : public FuncModule<EvaluateCandidatesTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 串联结构合规检查、扫掠防撞核验与质量评分门控流水线
   * @cn_name 候选路径综合筛选组件
   * @type block
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 筛选组
   * @tag_level3 安全门与筛选流水线
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
