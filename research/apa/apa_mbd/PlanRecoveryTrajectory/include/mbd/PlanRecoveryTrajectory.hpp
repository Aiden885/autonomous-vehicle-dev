#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaRecoverySupport.hpp>

namespace apa {

/** @brief 规划恢复轨迹接口 */
struct PlanRecoveryTrajectoryTraits {
  /** @brief 输入端口 */
  struct Input {
    RecoveryPlanningSnapshot snapshot;  ///< 世界坐标系停稳恢复快照
    Boolean requested = false;  ///< 本帧存在启用的恢复请求
    Boolean eligible = false;  ///< 允许发起原生规划
    Integer preflightError = 0;  ///< 资格校验错误码
  };

  /** @brief 输出端口 */
  struct Output {
    NativeRecoveryTrajectory nativeResult;  ///< 原生恢复结果的有符号里程采样
    Integer errorCode = 0;  ///< 恢复阶段错误码
  };

  /** @brief 配置参数 */
  struct Param {
    Real prefixLength = 0.8;  ///< 前缀最大脱困行程 (m)
    Real recoverySpeed = 0.15;  ///< 恢复前缀最高限速 (m/s)
    Real maxRecoveryTimeout = 15.0;  ///< 恢复最大允许耗时 (s)
  };

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原件无子模块 */
  struct Sub {};
};

class PlanRecoveryTrajectory : public FuncModule<PlanRecoveryTrajectoryTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 只在恢复资格通过后调用原生规划器并保留状态码
   * @cn_name 规划恢复轨迹
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 恢复组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
