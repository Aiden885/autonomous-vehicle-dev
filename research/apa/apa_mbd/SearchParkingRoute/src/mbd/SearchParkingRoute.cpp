#include "SearchParkingRoute.hpp"
#include "ApaNativePathAssembly.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

/**
 * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
 * @cn_name 搜索泊车路线
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-11-24
 * @author 赵煜坤
 */
void SearchParkingRoute::run(const Input& input, Output& output) {
  output = {};
  if (input.enabled) {
    output.result = planning::runCandidateStage(input.request, input.task,
        input.environment, planning::NativeParkingStage::Search, input.geometryResult.resolved,
        &input.geometryResult);
    output.result.geometryFault = input.geometryResult.geometryFault;
    output.result.collision = output.result.collision || input.geometryResult.collision;
    if (output.result.path.count == 0 && input.geometryResult.gateFault != 0 &&
        (output.result.gateFault == 0 || input.geometryResult.gateFault == 61)) {
      output.result.gateFault = input.geometryResult.gateFault;
    }
    output.candidatePath = planning::assembleNativePath(output.result.path, input.task);
    output.errorCode = planning::candidateError(output.result, output.candidatePath.planOk);
  }
}

} // namespace apa
