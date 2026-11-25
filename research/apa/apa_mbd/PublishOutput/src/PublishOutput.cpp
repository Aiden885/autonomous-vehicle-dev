#include "PublishOutput.hpp"
#include <algorithm>
#include <cmath>

namespace apa {
namespace {

/** @brief Converts native cumulative XY distance to a bounded typed percentage. */
Real committedProgressPercent(const PublishOutputTraits::Input& input) {
  const auto& path = input.acceptedPath;
  const Integer start = input.committedSegmentStartIndex;
  const Integer end = input.committedSegmentEndIndex;
  const Integer count = path.pointCount;
  const Real progress = input.committedSegmentProgressM;
  const Boolean valid = input.committedProjectionValid && path.planOk && !path.candidateRejected &&
      count >= 2 && count <= static_cast<Integer>(path.pointX.size()) &&
      start >= 0 && start < end && end < count && std::isfinite(progress);
  Real percent = 0.0;
  if (valid) {
    Real prefix = 0.0;
    Real segment = 0.0;
    Real total = 0.0;
    for (Integer i = 1; i < count; ++i) {
      const Real distance = std::hypot(path.pointX[i] - path.pointX[i - 1],
                                      path.pointY[i] - path.pointY[i - 1]);
      total += distance;
      if (i <= start) {
        prefix += distance;
      } else if (i <= end) {
        segment += distance;
      }
    }
    if (std::isfinite(total) && segment > 0.0) {
      // Match ApaPathProgress's XY prefix, but do not count past the active segment.
      const Real distance = prefix + std::clamp(progress, 0.0, segment);
      percent = 100.0 * std::clamp(distance / total, 0.0, 1.0);
    }
  }
  return percent;
}

} // namespace

/**
 * @brief 执行系统级错误仲裁并汇总类型化状态与已提交的轨迹进度
 * @cn_name 输出发布与诊断协议元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 接口包
 * @tag_level2 输出组
 * @tag_level3 协议发布
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void PublishOutput::run(const Input& input, Output& output) {
  if (input.resetTaskState) state_ = State{};
  // 1. 系统级错误码优先级仲裁 (输入校验 > 控制急停 > 决策状态)
  Integer finalErrorCode0 = 0;
  if (input.validationErrorCode != 0) {
    finalErrorCode0 = input.validationErrorCode;
  } else if (input.controlErrorCode != 0) {
    finalErrorCode0 = input.controlErrorCode;
  } else if (input.decisionErrorCode != 0) {
    finalErrorCode0 = input.decisionErrorCode;
  }

  // 2. Only committed tracking or completion carries progress.
  Real progress0 = 0.0;
  const Integer currentState0 = input.decisionContext.apaState;
  if (finalErrorCode0 == 0 && currentState0 == 4) {
    progress0 = 100.0;
  } else if (finalErrorCode0 == 0 && currentState0 == 2) {
    progress0 = committedProgressPercent(input);
  }

  // 3. 跨周期流水号推进
  state_.publishSequence = state_.publishSequence + 1;
  state_.lastPublishedState = currentState0;

  // 4. 组装输出报文
  output.report.systemState = currentState0;
  output.report.recoveryState = input.decisionContext.recoveryState;
  output.report.recoveryId = input.decisionContext.recoveryId;
  output.report.pathVersion = input.decisionContext.pathVersion;
  output.report.errorCode = finalErrorCode0;
  output.report.progressPercent = progress0;
  output.report.actuator = input.actuatorCmd;
  output.report.active = finalErrorCode0 == 0 && currentState0 >= 1 && currentState0 <= 3;
  output.publishValid = true;
}

} // namespace apa
