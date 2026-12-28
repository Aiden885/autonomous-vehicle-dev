#include "SelectSceneError.hpp"

namespace apa {

/**
 * @brief 选择场景准备阶段最终故障码
 * @cn_name 选择场景故障
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 准备组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void SelectSceneError::run(const Input& input, Output& output) {
  /** @brief 禁用清零，启用后快照成功取起点故障码否则取快照故障码 */
  output.errorCode = input.enabled ? (input.snapshotReady ? input.startErrorCode : input.snapshotErrorCode) : 0;
}

} // namespace apa
