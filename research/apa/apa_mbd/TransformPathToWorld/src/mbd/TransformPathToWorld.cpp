#include "TransformPathToWorld.hpp"
#include "ApaCandidateEvaluation.hpp"

namespace apa {

/**
 * @brief 在使能与上游错误码门控下将局部轨迹转换至世界坐标系
 * @cn_name 还原世界坐标
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 结果组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void TransformPathToWorld::run(const Input& input, Output& output) {
  candidate_eval::transformPathToWorld(input.localPath, input.task, input.errorCode,
      input.enabled, output.finalPath, output.resultValid, output.errorCode);
}

} // namespace apa
