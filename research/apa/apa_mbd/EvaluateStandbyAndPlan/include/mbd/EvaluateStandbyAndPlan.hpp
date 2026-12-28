#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaDecisionSupport.hpp>

namespace apa {

/** @brief EvaluateStandbyAndPlanTraits 空闲与规划迁移特征定义 */
struct EvaluateStandbyAndPlanTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};            ///< 校验后的底盘状态
    ParkingPathData plannedPath{};             ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;              ///< 本周期是否有新规划轨迹到达
    Boolean stopped = false;                   ///< 底盘速度和停稳时长满足门限
    Boolean planValid = false;                 ///< 收到的规划路径通过结构校验
    Boolean pathStartMatches = false;          ///< 收到的合法路径起点与车辆位姿匹配
    Integer planErrorCode = 0;                 ///< 规划无效时的错误码，缺省使用 101
    DecisionReplayContextData replayContext{}; ///< 决策时钟校验与重放上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionPrimaryContextData primaryContext{}; ///< 空闲、规划及无效输入迁移后的主状态上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行决策空闲态、规划态与无效输入锁存 101 迁移的无状态元件
 */
class EvaluateStandbyAndPlan : public FuncModule<EvaluateStandbyAndPlanTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 判定空闲态、规划态及无效帧故障迁移
   * @cn_name 空闲与规划迁移
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-25
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
