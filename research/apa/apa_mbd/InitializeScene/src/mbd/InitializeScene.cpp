#include "InitializeScene.hpp"

namespace apa {

/**
 * @brief 冻结当前车辆位姿与环境边界点列，隔离主线程动态干扰
 * @cn_name 场景快照初始化元件
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 准备组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void InitializeScene::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  // 深拷贝当前输入位姿与环境点列，形成只读独立快照
  output.snapshotFeedback = input.feedback;
  output.snapshotEnvironment = input.environment;
  const auto& f = input.feedback;
  const Boolean validFeedback = f.valid &&
      staticSweep::validPose({f.vehicleX, f.vehicleY, f.vehicleYaw});
  const Boolean validScene = staticSweep::validScene(input.environment);
  output.snapshotReady = validFeedback && validScene;
  output.snapshotErrorCode = !validFeedback ? 1 : !validScene ? 4 : 0;
}

} // namespace apa
