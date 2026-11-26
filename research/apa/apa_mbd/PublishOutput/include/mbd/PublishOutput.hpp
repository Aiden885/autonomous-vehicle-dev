#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief PublishOutputTraits 输出发布与诊断协议特征定义 */
struct PublishOutputTraits {
  /** @brief 外部输入端口 */
  struct Input {
    DecisionContextData decisionContext{};///< 决策状态机上下文
    ActuatorCommand actuatorCmd{};        ///< 底层执行器指令
    ParkingPathData acceptedPath{};       ///< 当前执行路径
    Integer validationErrorCode = 0;      ///< 校验模块错误码
    Integer decisionErrorCode = 0;        ///< 决策模块错误码
    Integer controlErrorCode = 0;         ///< 控制模块错误码
    Boolean committedProjectionValid = false; ///< Projection belongs to this committed path/tick.
    Integer committedSegmentStartIndex = -1;  ///< Inclusive, zero-based path index.
    Integer committedSegmentEndIndex = -1;    ///< Inclusive, zero-based path index.
    Real committedSegmentProgressM = 0.0;     ///< Native chart's committed segment progress (m).
    Boolean resetTaskState = false;           ///< Reset publication sequence for a new task.
  };

  /** @brief 外部输出端口 */
  struct Output {
    PublishReportData report{};           ///< 状态发布与诊断汇总数据
    Boolean publishValid = false;         ///< 发布报文有效标志
    Boolean systemActive = false;         ///< 系统使能活跃标志
  };

  /** @brief 参数配置 */
  struct Param {
    Integer systemId = 1;                 ///< 系统标识编号
  };

  /** @brief 跨周期发布状态 */
  struct State {
    Integer lastPublishedState = 0;       ///< 上一周期发布的主状态
    Integer publishSequence = 0;          ///< 报文自增流水号
  };

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 泊车类型化状态汇总、错误诊断与进度发布原子组件
 */
class PublishOutput : public FuncModule<PublishOutputTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行系统级错误仲裁并汇总类型化状态与已提交的轨迹进度
   * @cn_name 输出发布与诊断协议元件
   * @type element
   * @tag_level0 自动泊车库
   * @tag_level1 接口包
   * @tag_level2 输出组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
