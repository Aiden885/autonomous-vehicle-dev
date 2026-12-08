#include "ApaControl.hpp"

namespace apa {

/**
 * @brief 依次准备控制帧、执行安全轨迹跟踪并装配输出
 * @cn_name 安全运动控制
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ApaControl::run(const Input& input, Output& output) {
  /** @brief 检查原生物理帧的无状态前置条件 */
  PrepareControlFrameTraits::Input prepareFrame_in;
  prepareFrame_in.feedback = input.feedback;
  prepareFrame_in.environment = input.environment;
  PrepareControlFrameTraits::Output prepareFrame_out;
  sub_.prepareFrame.run(prepareFrame_in, prepareFrame_out);

  /** @brief 将跟踪试算、安全检查和写回交给同一状态所有者 */
  ExecuteSafeTrackingTraits::Input executeTracking_in;
  executeTracking_in.feedback = input.feedback;
  executeTracking_in.path = input.path;
  executeTracking_in.environment = input.environment;
  executeTracking_in.decisionContext = input.decisionContext;
  executeTracking_in.resetTaskState = input.resetTaskState;
  executeTracking_in.prepared = prepareFrame_out.prepared;
  ExecuteSafeTrackingTraits::Output executeTracking_out;
  sub_.executeTracking.run(executeTracking_in, executeTracking_out);

  /** @brief 输出完整制动兜底、跟踪指令以及已提交的投影 */
  ArbitrateControlOutputTraits::Input arbitrateOutput_in;
  arbitrateOutput_in.result = executeTracking_out.result;
  ArbitrateControlOutputTraits::Output arbitrateOutput_out;
  sub_.arbitrateOutput.run(arbitrateOutput_in, arbitrateOutput_out);
  output.controlCmd = arbitrateOutput_out.controlCmd;
  output.actuatorCmd = arbitrateOutput_out.actuatorCmd;
  output.trackingFinished = arbitrateOutput_out.trackingFinished;
  output.emergencyTriggered = arbitrateOutput_out.emergencyTriggered;
  output.errorCode = arbitrateOutput_out.errorCode;
  output.committedProjectionValid = arbitrateOutput_out.committedProjectionValid;
  output.committedSegmentStartIndex = arbitrateOutput_out.committedSegmentStartIndex;
  output.committedSegmentEndIndex = arbitrateOutput_out.committedSegmentEndIndex;
  output.committedSegmentProgressM = arbitrateOutput_out.committedSegmentProgressM;
}

} // namespace apa
