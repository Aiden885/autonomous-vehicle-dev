#include "ParallelParking.hpp"

namespace apa {

/**
 * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
 * @cn_name 平行泊入
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 候选生成组
 * @version 1.0
 * @date 2026-11-24
 * @author aide
 */
void ParallelParking::run(const Input& input, Output& output) {
  output = {};
  if (input.enabled && input.request.slotKind == 2) {
    output.result = planning::runCandidateStage(input.request, input.task,
        input.environment, planning::NativeParkingStage::Geometry);
  }
}

} // namespace apa
