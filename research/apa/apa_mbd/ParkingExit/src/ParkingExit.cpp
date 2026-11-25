#include "ParkingExit.hpp"
#include "ApaNativePathAssembly.hpp"

namespace apa {

/**
 * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
 * @cn_name 泊出规划
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 路径规划
 * @tag_level2 候选生成
 * @tag_level3 泊出候选
 * @version 1.0
 * @date 2026-11-24
 * @author aide
 */
void ParkingExit::run(const Input& input, Output& output) {
  output = {};
  if (input.enabled) {
    output.result = planning::runCandidateStage(input.request, input.task,
        input.environment, planning::NativeParkingStage::ParkOut);
    output.candidatePath = planning::assembleNativePath(output.result.path, input.task);
    output.errorCode = planning::candidateError(output.result, output.candidatePath.planOk);
  }
}

} // namespace apa
