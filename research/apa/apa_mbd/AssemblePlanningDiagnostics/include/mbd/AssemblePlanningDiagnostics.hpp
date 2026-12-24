#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaNativeCandidate.hpp>
namespace apa {

/** @brief AssemblePlanningDiagnosticsTraits 生成规划诊断特征定义 */
struct AssemblePlanningDiagnosticsTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    NativeParkingResult nativeResult{};   ///< 原生候选诊断
    Boolean resultValid = false;          ///< 规划结果有效性标志
    Boolean enabled = true;               ///< 诊断装配使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ApaPlanningDiagnostics diagnostics{}; ///< 原生规划来源和错误明细
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 装配原生规划分支来源与故障诊断明细的无状态元件
 */
class AssemblePlanningDiagnostics : public FuncModule<AssemblePlanningDiagnosticsTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 根据原生规划结果与有效标志装配诊断来源和故障明细
   * @cn_name 生成规划诊断
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 结果组
   * @version 2.0.0
   * @date 2026-12-18
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
