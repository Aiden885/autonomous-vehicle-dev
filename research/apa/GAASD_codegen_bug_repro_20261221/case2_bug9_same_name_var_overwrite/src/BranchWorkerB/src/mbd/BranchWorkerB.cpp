#include "BranchWorkerB.hpp"

namespace apa {

/**
 * @brief 使能时透传输入值，否则输出 0
 * @cn_name 分支计算B
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG9组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void BranchWorkerB::run(const Input& input, Output& output) {
  if (input.enabled) {
    output.result = input.value;
  } else {
    output.result = 0;
  }
}

} // namespace apa
