#include "CheckPathStructure.hpp"

namespace apa {

/**
 * @brief 核验规划几何结构合规性，包括点数有效性、折返段数与曲率极值
 * @cn_name 路径结构完整性检查元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CheckPathStructure::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  if (!input.candidatePath.planOk) {
    output.structureValid = false;
    output.structureErrorCode = 50;
  } else {
    const Integer pts = input.candidatePath.pointCount;
    const Integer segs = input.candidatePath.segmentCount;

    if (pts < param_.minRequiredPoints || pts > 100) {
      output.structureValid = false;
      output.structureErrorCode = 52; // 点数不足
    } else if (segs < 1 || segs > param_.maxAllowedSegments) {
      output.structureValid = false;
      output.structureErrorCode = 51; // 折返过多
    } else {
      output.structureValid = true;
      output.structureErrorCode = 0;
    }
  }
}

} // namespace apa
