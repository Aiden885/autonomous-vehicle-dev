#include "SelectRequestError.hpp"

namespace apa {

/**
 * @brief 选择规划请求解析阶段最终故障码
 * @cn_name 选择解析故障
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void SelectRequestError::run(const Input& input, Output& output) {
  /** @brief 禁用或全部通过返回 0，否则优先保留非零车位故障码并缺省为 11 */
  output.errorCode = (!input.enabled || input.overallSuccess) ? 0 : (input.slotErrorCode != 0 ? input.slotErrorCode : 11);
}

} // namespace apa
