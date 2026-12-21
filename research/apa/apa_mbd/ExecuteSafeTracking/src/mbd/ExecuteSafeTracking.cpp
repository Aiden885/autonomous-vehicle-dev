#include "ExecuteSafeTracking.hpp"
#include "ApaControlFrame.hpp"

namespace apa {

/**
 * @brief 独占控制状态，原子执行跟踪试算、安全判定和状态提交
 * @cn_name 安全跟踪轨迹
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ExecuteSafeTracking::run(const Input& input, Output& output) {
  /** @brief 原生实测必须先通过有状态的物理帧防重放校验 */
  control::runPreparedControlFrame<ExecuteSafeTrackingTraits>(input, param_, state_, nullptr, output.result);
}

} // namespace apa
