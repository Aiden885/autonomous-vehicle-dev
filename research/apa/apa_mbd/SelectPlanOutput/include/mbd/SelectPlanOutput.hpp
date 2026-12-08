#pragma once

#include "ApaTypes.hpp"

namespace apa {

/** @brief 规划结果选择接口契约 */
struct SelectPlanOutputTraits {
  /** @brief 分支状态和待选结果 */
  struct Input {
    Boolean enabled = false;  ///< 规划是否启用
    Boolean recoveryRequested = false;  ///< 选择恢复路径
    Boolean resultValid = false;  ///< 常规路径已通过装配
    Boolean recoveryReady = false;  ///< 恢复路径可用
    Integer recoveryError = 0;  ///< 恢复错误码
    ParkingPathData recoveryPath;  ///< 恢复路径
    Boolean regularSuccess = false;  ///< 常规路径通过安全门
    Integer evaluateError = 0;  ///< 评估错误码
    ParkingPathData evaluatedPath;  ///< 已评估常规路径
    Integer buildError = 0;  ///< 装配错误码
    ParkingPathData finalPath;  ///< 装配阶段结果路径
  };

  /** @brief 选中的分支输出 */
  struct Output {
    ParkingPathData plannedPath;  ///< 所选路径
    Boolean planningSuccess = false;  ///< 启用且所选结果成功
    Integer errorCode = 0;  ///< 所选错误码，禁用时为零
  };

  /** @brief 无可配置参数 */
  struct Param {};

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原件无子模块 */
  struct Sub {};
};

class SelectPlanOutput : public FuncModule<SelectPlanOutputTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择恢复、评估或装配路径并保留规划状态与错误语义
   * @cn_name 规划结果选择
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 规划总控组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
