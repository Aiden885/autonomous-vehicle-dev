#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaRecoverySupport.hpp>
namespace apa {

/** @brief 判定恢复条件接口 */
struct CheckRecoveryEligibilityTraits {
  /** @brief 输入端口 */
  struct Input {
    Boolean enabled = true;  ///< 恢复规划使能开关
    Boolean requestRecovery = false;  ///< 恢复请求信号
    DecisionContextData decisionContext;  ///< 当前决策模块输出的状态机上下文
    VehicleFeedbackData feedback;  ///< 同帧后轴车辆反馈
    ParkingTaskData task;  ///< 世界坐标系泊车任务
    EnvironmentObstacleData environment;  ///< 同帧动态场景与静态约束
  };

  /** @brief 输出端口 */
  struct Output {
    RecoveryPlanningSnapshot snapshot;  ///< 世界坐标系停稳恢复快照
    Boolean requested = false;  ///< 本帧存在启用的恢复请求
    Boolean eligible = false;  ///< 允许发起原生规划
    Integer errorCode = 0;  ///< 恢复阶段错误码
  };

  /** @brief 配置参数 */
  struct Param {
    Real maxRecoveryTimeout = 15.0;  ///< 恢复最大允许耗时 (s)
  };

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原件无子模块 */
  struct Sub {};
};

class CheckRecoveryEligibility : public FuncModule<CheckRecoveryEligibilityTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 核验恢复使能、停稳事务、场景视图与超时预算
   * @cn_name 判定恢复条件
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
