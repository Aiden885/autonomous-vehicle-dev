#include "AssembleRecoveryPath.hpp"
#include "ApaRecoverySupport.hpp"

namespace apa {

/**
 * @brief 装配世界坐标轨迹、限制恢复前缀速度并标记拒绝结果
 * @cn_name 恢复路径装配
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 恢复组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void AssembleRecoveryPath::run(const Input& input, Output& output) {
  /** @brief 无请求保持默认；成功时只限制恢复前缀，失败时统一标记。 */
  output = Output{};
  const Boolean requested0 = input.requested;
  if (requested0) {
    Integer errorCode0 = input.planError;
    const Boolean requiresAssembly0 = errorCode0 == 0;
    if (requiresAssembly0) {
      const ParkingPathData path = recovery_support::assembleRecoveryPath(input.nativeResult, input.task,
          param_.prefixLength, param_.recoverySpeed);
      const Boolean pathValid0 = path.planOk;
      if (pathValid0) {
        output.recoveryPrefix = path;
      } else {
        errorCode0 = 65;
      }
    }
    const Boolean recoveryReady0 = errorCode0 == 0;
    output.recoveryReady = recoveryReady0;
    output.errorCode = errorCode0;
    const Boolean rejected0 = !recoveryReady0;
    if (rejected0) {
      output.recoveryPrefix.errorType = errorCode0;
      output.recoveryPrefix.candidateRejected = true;
    }
  }
}

} // namespace apa
