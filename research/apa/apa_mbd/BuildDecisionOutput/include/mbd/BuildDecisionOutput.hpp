#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief 将决策结果映射为规划许可、决策上下文、接纳路径及错误码的接口 */
struct BuildDecisionOutputTraits {
  /** @brief 输入端口 */
  struct Input {
    ApaDecisionOutputCache result;  ///< 状态机生成或重放的决策结果
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean allowPlanning = false;       ///< 显式输出给上层复合组件的规划许可门控信号
    DecisionContextData context;         ///< 决策状态机上下文
    ParkingPathData acceptedPath;        ///< 接纳并确认有效的执行路径
    Integer errorCode = 0;                ///< 决策错误诊断码
  };

  /** @brief 参数配置 */
  struct Param {};

  /** @brief 跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class BuildDecisionOutput : public FuncModule<BuildDecisionOutputTraits> {
 public:
  BuildDecisionOutput(Param param = Param{}, State state = State{})
      : FuncModule{Sub{}, std::move(param), std::move(state)} {}

  /**
   * @brief 将决策结果映射为规划许可、决策上下文、接纳路径及错误码
   * @cn_name 生成决策输出
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
