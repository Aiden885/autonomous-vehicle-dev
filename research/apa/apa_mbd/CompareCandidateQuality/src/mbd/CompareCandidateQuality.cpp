#include "CompareCandidateQuality.hpp"

namespace apa {

/**
 * @brief 根据路径总长度、折返次数与障碍物最小净距综合加权评估轨迹综合代价
 * @cn_name 候选路径质量比选元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CompareCandidateQuality::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  if (!input.candidatePath.planOk) {
    output.evaluatedCost = 9999.0;
    output.accepted = false;
  } else {
    const Real len = input.candidatePath.totalLength;
    const Real segs = static_cast<Real>(input.candidatePath.segmentCount);
    const Real clear = input.minObstacleDistance;

    // 代价函数 = 长度权重*长度 + 折返权重*段数 + 净距惩罚
    Real clearPenalty = 0.0;
    if (clear < 0.5 && clear > 0.0) {
      clearPenalty = (0.5 - clear) * 10.0;
    }

    const Real totalCost = param_.lengthWeight * len + param_.segmentWeight * segs + param_.clearanceWeight * clearPenalty;

    output.evaluatedCost = totalCost;
    output.accepted = (totalCost < 100.0);
  }
  output.errorCode = input.prerequisiteError != 0 ? input.prerequisiteError :
      output.accepted ? 0 : 71;
  output.accepted = output.errorCode == 0;
  if (output.accepted) {
    output.evaluatedPath = input.candidatePath;
    output.evaluatedPath.candidateCost = output.evaluatedCost;
  }
  output.evaluatedPath.errorType = output.errorCode;
  output.evaluatedPath.candidateRejected = !output.accepted;
}

} // namespace apa
