#include "PlanRecoveryTrajectory.hpp"

namespace apa {

/**
 * @brief 只在恢复资格通过后调用原生规划器并保留状态码
 * @cn_name 规划恢复轨迹
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 恢复组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void PlanRecoveryTrajectory::run(const Input& input, Output& output) {
  /** @brief 无请求不规划；无效配置优先于超时，保持原错误码顺序。 */
  output = Output{};
  const Boolean requested0 = input.requested;
  if (requested0) {
    const recovery_support::RecoveryParams parameters{
        param_.prefixLength, param_.recoverySpeed, param_.maxRecoveryTimeout};
    const Boolean paramsValid0 = recovery_support::validRecoveryParams(parameters);
    output.errorCode = 65;
    if (paramsValid0) {
      const Boolean hasPreflightError0 = input.preflightError != 0;
      const Boolean eligible0 = input.eligible;
      if (hasPreflightError0) {
        output.errorCode = input.preflightError;
      } else {
        if (eligible0) {
          NativeRecoveryTrajectory nativeResult0{};
          const Integer errorCode0 = recovery_support::planRecoverySamples(input.snapshot, parameters, nativeResult0);
          output.nativeResult = nativeResult0;
          output.errorCode = errorCode0;
        }
      }
    }
  }
}

} // namespace apa
