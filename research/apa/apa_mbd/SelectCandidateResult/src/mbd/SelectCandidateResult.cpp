#include "SelectCandidateResult.hpp"

namespace apa {

/**
 * @brief 按泊出、搜索和几何的原优先级选择候选，不改变规划算法
 * @cn_name 候选结果选择
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void SelectCandidateResult::run(const Input& input, Output& output) {
  /** @brief 泊出优先，其次是已启用的搜索，否则保留几何结果。 */
  const Boolean parkOut0 = input.parkOut;
  const Boolean searchEnabled0 = input.searchEnabled;
  Integer selectedError0;
  if (parkOut0) {
    output.result = input.exitResult;
    output.candidatePath = input.exitPath;
    selectedError0 = input.exitError;
  } else {
    if (searchEnabled0) {
      output.result = input.searchResult;
      output.candidatePath = input.searchPath;
      selectedError0 = input.searchError;
    } else {
      output.result = input.geometryResult;
      output.candidatePath = input.geometryPath;
      selectedError0 = input.geometryError;
    }
  }

  /** @brief 禁用时仅清零错误码，不另改路径或原生结果。 */
  const Boolean enabled0 = input.enabled;
  if (enabled0) {
    output.errorCode = selectedError0;
  } else {
    output.errorCode = 0;
  }
}

} // namespace apa
