#include "PreparePlanningScene.hpp"

namespace apa {

/**
 * @brief 调度场景深拷贝与起点安全检查
 * @cn_name 规划场景准备组件
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 准备组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void PreparePlanningScene::run(const Input& input, Output& output) {
  /** @brief 调度快照初始化子模块，冻结当前车辆位姿与感知环境 */
  InitializeSceneTraits::Input initScene_in;
  initScene_in.feedback = input.feedback;
  initScene_in.environment = input.environment;
  initScene_in.enabled = input.enabled;
  InitializeSceneTraits::Output initScene_out;
  sub_.initScene.run(initScene_in, initScene_out);

  /** @brief 调度快照起点安全性检查子模块，核验初始净距是否满足规划要求 */
  const Boolean snapshotReady0 = initScene_out.snapshotReady;
  const Boolean checkStartEnabled0 = input.enabled && snapshotReady0;
  CheckSnapshotStartTraits::Input checkStart_in;
  checkStart_in.snapshotFeedback = initScene_out.snapshotFeedback;
  checkStart_in.snapshotEnvironment = initScene_out.snapshotEnvironment;
  checkStart_in.enabled = checkStartEnabled0;
  CheckSnapshotStartTraits::Output checkStart_out;
  sub_.checkStart.run(checkStart_in, checkStart_out);

  /** @brief 结构化合流就绪状态与错误码并映射准备阶段输出端口 */
  const Boolean startSafe0 = checkStart_out.isStartSafe;
  const Boolean ready0 = checkStartEnabled0 && startSafe0;
  const Boolean sceneDisabled0 = !input.enabled;
  const Integer startError0 = checkStart_out.startErrorCode;
  const Integer snapshotError0 = initScene_out.snapshotErrorCode;
  Integer sceneError0;
  if (snapshotReady0) {
    sceneError0 = startError0;
  } else {
    sceneError0 = snapshotError0;
  }
  Integer sceneError1;
  if (sceneDisabled0) {
    sceneError1 = 0;
  } else {
    sceneError1 = sceneError0;
  }
  output.preparedFeedback = initScene_out.snapshotFeedback;
  output.preparedEnvironment = initScene_out.snapshotEnvironment;
  output.readyForPlanning = ready0;
  output.errorCode = sceneError1;
}

} // namespace apa
