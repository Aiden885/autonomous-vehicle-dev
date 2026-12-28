#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaCandidateEvaluation.hpp>
namespace apa {

/** @brief CheckPathStructureTraits 路径结构完整性检查特征定义 */
struct CheckPathStructureTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData candidatePath{};      ///< 待审核候选轨迹
    Boolean enabled = true;               ///< 结构检查使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Boolean structureValid = false;       ///< 结构合法性标志
    Integer structureErrorCode = 0;       ///< 错误码 (0:正常, 51:折返段超限, 52:点数不足)
  };

  /** @brief 轨迹结构门限参数集合 */
  struct Param {
    Integer maxAllowedSegments = 6;       ///< 最大允许折返段数
    Integer minRequiredPoints = 2;        ///< 最小轨迹点数
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 轨迹曲率连续性、折返段数与换挡点合理性结构检查原子组件
 */
class CheckPathStructure : public FuncModule<CheckPathStructureTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 核验规划几何结构合规性，包括点数有效性、折返段数与曲率极值
   * @cn_name 校验路径结构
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
