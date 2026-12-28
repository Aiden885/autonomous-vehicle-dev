#include "SelectUpstreamError.hpp"

namespace apa {

/**
 * @brief 选择常规规划上游故障码
 * @cn_name 选择上游故障
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 规划总控组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void SelectUpstreamError::run(const Input& input, Output& output) {
  /** @brief 准备失败优先，其次解析失败，二者均就绪则取候选生成故障码 */
  output.upstreamError = input.snapshotReady ? (input.requestResolved ? input.candidateErrorCode : input.resolveErrorCode) : input.prepareErrorCode;
}

} // namespace apa
