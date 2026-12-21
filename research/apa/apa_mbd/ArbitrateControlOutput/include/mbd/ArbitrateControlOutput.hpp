#pragma once

#include "ApaTypes.hpp"

namespace apa {

/** @brief ArbitrateControlOutput 接口与组件特征 */
struct ArbitrateControlOutputTraits {
  /** @brief 输入端口 */
  struct Input {
    ApaControlOutputCache result;  ///< 本帧最终执行结果和已提交投影信息
  };

  /** @brief 输出端口 */
  struct Output {
    MotionControlCommand controlCmd;    ///< 跟踪控制指令
    ActuatorCommand actuatorCmd;        ///< 底层执行器油门/刹车/转向指令
    Boolean trackingFinished = false;     ///< 当前路径跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 在线安全扫掠触发紧急制动
    Integer errorCode = 0;                ///< 错误码 (301:阻断, 302:输入非法, 303:预测不可用, 304:超速, 305:恢复前缀不可执行, 306:段尾停稳未到位)
    Boolean committedProjectionValid = false; ///< 是否已接纳原生控制提案
    Integer committedSegmentStartIndex = -1;  ///< 已接纳路径段的闭区间起始索引
    Integer committedSegmentEndIndex = -1;    ///< 已接纳路径段的闭区间终止索引
    Real committedSegmentProgressM = 0.0;     ///< 原生沿当前路径段的投影进度 (m)
  };

  /** @brief 参数配置 */
  struct Param {};

  /** @brief 跨周期状态 */
  struct State {};

  /** @brief 子模块集合 */
  struct Sub {};
};

class ArbitrateControlOutput : public FuncModule<ArbitrateControlOutputTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 保持故障制动并映射执行指令和已提交投影
   * @cn_name 仲裁控制指令
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
