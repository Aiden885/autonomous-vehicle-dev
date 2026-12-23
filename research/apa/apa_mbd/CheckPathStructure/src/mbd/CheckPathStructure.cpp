#include "CheckPathStructure.hpp"
#include "ApaCandidateEvaluation.hpp"

namespace apa {

/**
 * @brief 核验规划几何结构合规性，包括点数有效性、折返段数与曲率极值
 * @cn_name 校验路径结构
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CheckPathStructure::run(const Input& input, Output& output) {
  candidate_eval::checkPathStructure(input.candidatePath, input.enabled,
      param_.maxAllowedSegments, param_.minRequiredPoints,
      output.structureValid, output.structureErrorCode);
}

} // namespace apa
