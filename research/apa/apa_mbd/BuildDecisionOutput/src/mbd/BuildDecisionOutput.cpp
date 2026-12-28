#include "BuildDecisionOutput.hpp"

namespace apa {

/**
 * @brief 将决策结果映射为规划许可、决策上下文、接纳路径及错误码
 * @cn_name 生成决策输出
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void BuildDecisionOutput::run(const Input& input, Output& output) {
  /** @brief 展开状态机快照，不重复计算任何状态 */
  output.allowPlanning = input.result.allowPlanning;
  output.context = input.result.context;
  output.acceptedPath = input.result.acceptedPath;
  output.errorCode = input.result.errorCode;
}

} // namespace apa
