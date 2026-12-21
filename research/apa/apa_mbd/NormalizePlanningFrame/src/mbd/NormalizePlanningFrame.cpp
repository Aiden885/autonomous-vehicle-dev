#include "NormalizePlanningFrame.hpp"

namespace apa {

/**
 * @brief 计算局部起点并转换车位坐标
 * @cn_name 统一规划坐标
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void NormalizePlanningFrame::run(const Input& input, Output& output) {
  /** @brief 统一校验输入并计算目标局部系下的自车起点位姿 */
  ComputeLocalStartPoseTraits::Input computeStartPose_in;
  computeStartPose_in.feedback = input.feedback;
  computeStartPose_in.task = input.task;
  computeStartPose_in.environment = input.environment;
  computeStartPose_in.enabled = input.enabled;
  ComputeLocalStartPoseTraits::Output computeStartPose_out;
  sub_.computeStartPose.run(computeStartPose_in, computeStartPose_out);

  /** @brief 将车位角点与障碍场景转换至目标局部系并装配请求 */
  TransformSlotToLocalFrameTraits::Input transformSlot_in;
  transformSlot_in.feedback = input.feedback;
  transformSlot_in.task = input.task;
  transformSlot_in.environment = input.environment;
  transformSlot_in.localStartX = computeStartPose_out.localStartX;
  transformSlot_in.localStartY = computeStartPose_out.localStartY;
  transformSlot_in.localStartYaw = computeStartPose_out.localStartYaw;
  transformSlot_in.isTransformValid = computeStartPose_out.isTransformValid;
  TransformSlotToLocalFrameTraits::Output transformSlot_out;
  sub_.transformSlot.run(transformSlot_in, transformSlot_out);

  output.localStartX = computeStartPose_out.localStartX;
  output.localStartY = computeStartPose_out.localStartY;
  output.localStartYaw = computeStartPose_out.localStartYaw;
  output.localTargetX = computeStartPose_out.localTargetX;
  output.localTargetY = computeStartPose_out.localTargetY;
  output.localTargetYaw = computeStartPose_out.localTargetYaw;
  output.isTransformValid = computeStartPose_out.isTransformValid;
  output.nativeRequest = transformSlot_out.nativeRequest;
}

} // namespace apa
