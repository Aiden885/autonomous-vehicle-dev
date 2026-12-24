#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaRecoverySupport.hpp>
namespace apa {

/** @brief 组装恢复路径接口 */
struct AssembleRecoveryPathTraits {
  /** @brief 输入端口 */
  struct Input {
    Boolean requested = false;  ///< 本帧存在启用的恢复请求
    ParkingTaskData task;  ///< 世界坐标系泊车任务
    NativeRecoveryTrajectory nativeResult;  ///< 原生恢复结果的有符号里程采样
    Integer planError = 0;  ///< 上游恢复错误码
  };

  /** @brief 输出端口 */
  struct Output {
    ParkingPathData recoveryPrefix;  ///< 经校验的世界坐标完整轨迹
    Boolean recoveryReady = false;  ///< 恢复规划就绪
    Integer errorCode = 0;  ///< 恢复阶段错误码
  };

  /** @brief 配置参数 */
  struct Param {
    Real prefixLength = 0.8;  ///< 前缀最大脱困行程 (m)
    Real recoverySpeed = 0.15;  ///< 恢复前缀最高限速 (m/s)
  };

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原件无子模块 */
  struct Sub {};
};

class AssembleRecoveryPath : public FuncModule<AssembleRecoveryPathTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 装配世界坐标轨迹、限制恢复前缀速度并标记拒绝结果
   * @cn_name 组装恢复路径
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
