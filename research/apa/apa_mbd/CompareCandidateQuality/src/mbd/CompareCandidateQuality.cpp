#include "CompareCandidateQuality.hpp"
#include "ApaCandidateEvaluation.hpp"

namespace apa {

/**
 * @brief 根据路径总长度、折返次数与障碍物最小净距综合加权评估轨迹综合代价
 * @cn_name 计算路径代价
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CompareCandidateQuality::run(const Input& input, Output& output) {
  candidate_eval::compareCandidateQuality(input.candidatePath, input.minObstacleDistance,
      input.prerequisiteError, input.enabled,
      param_.lengthWeight, param_.segmentWeight, param_.clearanceWeight,
      output.evaluatedCost, output.accepted, output.evaluatedPath, output.errorCode);
}

} // namespace apa
