#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "CheckPathStructure.hpp"
#include "CheckCandidateSweep.hpp"
#include "SelectPrerequisiteError.hpp"
#include "CompareCandidateQuality.hpp"

namespace apa {

/** @brief EvaluateCandidatesTraits 候选路径综合筛选复合组件特征集合 */
struct EvaluateCandidatesTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData candidatePath{};      ///< 待筛选候选轨迹
    EnvironmentObstacleData environment{};///< 局部环境障碍物
    Boolean enabled = true;               ///< 综合筛选使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ParkingPathData evaluatedPath{};      ///< 经过安全门审核的合格轨迹
    Boolean passedSafetyGate = false;     ///< 安全门通过标志
    Integer errorCode = 0;                ///< 筛选错误码
  };

  /** @brief 无独立配置参数 */
  struct Param {};

  /** @brief 无跨帧状态记忆 */
  struct State {};

  /** @brief 候选筛选级联子模块集合 */
  struct Sub {
    CheckPathStructure structureCheck;  ///< 路径点列和挡位段的结构校验子组件
    CheckCandidateSweep sweepCheck;  ///< 候选路径车身扫掠校验子组件
    SelectPrerequisiteError selectPrereqError;  ///< 结构与扫掠前置故障码归并元件
    CompareCandidateQuality qualityCompare;  ///< 候选路径质量评分子组件
  };
};

/**
 * @brief 候选轨迹多维安全门与综合评分筛选复合组件
 */
class EvaluateCandidates : public FuncModule<EvaluateCandidatesTraits> {
 public:
  EvaluateCandidates(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            CheckPathStructure(CheckPathStructureTraits::Param{
                .maxAllowedSegments = 6,
                .minRequiredPoints = 2,
            }, CheckPathStructureTraits::State{}),
            CheckCandidateSweep(CheckCandidateSweepTraits::Param{
                .vehicleLength = 4.51352,
                .vehicleWidth = 2.00681,
                .safeClearanceThreshold = 0.04,
                .rearOverhang = 0.85551,
            }, CheckCandidateSweepTraits::State{}),
            SelectPrerequisiteError(SelectPrerequisiteErrorTraits::Param{}, SelectPrerequisiteErrorTraits::State{}),
            CompareCandidateQuality(CompareCandidateQualityTraits::Param{
                .lengthWeight = 1.0,
                .segmentWeight = 3.0,
                .clearanceWeight = 2.0,
            }, CompareCandidateQualityTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 串联结构合规检查、扫掠防撞核验与质量评分门控流水线
   * @cn_name 评估候选路径
   * @type component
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
