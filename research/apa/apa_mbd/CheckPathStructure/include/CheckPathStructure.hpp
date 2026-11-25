#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief CheckPathStructureTraits 路径结构完整性检查特征定义 */
struct CheckPathStructureTraits {
  struct Input {
    ParkingPathData candidatePath{};      ///< 待审核候选轨迹
  };

  struct Output {
    Boolean structureValid = false;       ///< 结构合法性标志
    Integer structureErrorCode = 0;       ///< 错误码 (0:正常, 51:折返段超限, 52:点数不足)
  };

  struct Param {
    Integer maxAllowedSegments = 6;       ///< 最大允许折返段数
    Integer minRequiredPoints = 2;        ///< 最小轨迹点数
  };

  struct State {};
  struct Sub {};
};

/**
 * @brief 轨迹曲率连续性、折返段数与换挡点合理性结构检查原子组件
 */
class CheckPathStructure : public FuncModule<CheckPathStructureTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 核验候选轨迹点列的拓扑结构、挡位序列与连续性约束
   * @cn_name 路径结构完整性检查元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 筛选组
   * @tag_level3 结构检查
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
