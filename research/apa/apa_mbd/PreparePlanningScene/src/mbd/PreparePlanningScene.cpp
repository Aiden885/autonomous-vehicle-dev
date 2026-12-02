#include "PreparePlanningScene.hpp"

namespace apa {

/**
 * @brief 调度场景深拷贝与起点安全检查
 * @cn_name 规划场景准备组件
 * @type component
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 准备组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void PreparePlanningScene::run(const Input& input, Output& output) {
  /** @brief 调度快照初始化子模块，冻结当前车辆位姿与感知环境 */
  InitializeSceneTraits::Input initScene_in{};
  initScene_in.feedback = input.feedback;
  initScene_in.environment = input.environment;
  initScene_in.enabled = input.enabled;
  InitializeSceneTraits::Output initScene_out{};
  sub_.initScene.run(initScene_in, initScene_out);

  /** @brief 调度快照起点安全性检查子模块，核验初始净距是否满足规划要求 */
  CheckSnapshotStartTraits::Input checkStart_in{};
  checkStart_in.snapshotFeedback = initScene_out.snapshotFeedback;
  checkStart_in.snapshotEnvironment = initScene_out.snapshotEnvironment;
  const Boolean checkStartEnabled = input.enabled && initScene_out.snapshotReady;
  checkStart_in.enabled = checkStartEnabled;
  CheckSnapshotStartTraits::Output checkStart_out{};
  sub_.checkStart.run(checkStart_in, checkStart_out);

  /** @brief 结构化合流就绪状态与错误码并映射准备阶段输出端口 */
  const Boolean ready = checkStartEnabled && checkStart_out.isStartSafe;
  const Boolean sceneDisabled = !input.enabled;
  const Boolean snapshotReady = initScene_out.snapshotReady;
  Integer planningSceneError;
  if (sceneDisabled) {
    planningSceneError = 0;
  } else if (snapshotReady) {
    planningSceneError = checkStart_out.startErrorCode;
  } else {
    planningSceneError = initScene_out.snapshotErrorCode;
  }
  output.preparedFeedback = initScene_out.snapshotFeedback;
  output.preparedEnvironment = initScene_out.snapshotEnvironment;
  output.readyForPlanning = ready;
  output.errorCode = planningSceneError;
}

} // namespace apa
