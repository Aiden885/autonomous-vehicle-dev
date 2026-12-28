#include "PreparePlanningScene.hpp"

namespace apa {

/**
 * @brief 调度场景深拷贝与起点安全检查
 * @cn_name 准备规划场景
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

  /** @brief 无分支合流就绪状态并经选择元件输出场景错误码 */
  const Boolean startSafe0 = checkStart_out.isStartSafe;
  const Boolean ready0 = checkStartEnabled0 && startSafe0;
  SelectSceneErrorTraits::Input selectSceneError_in;
  selectSceneError_in.enabled = input.enabled;
  selectSceneError_in.snapshotReady = snapshotReady0;
  selectSceneError_in.snapshotErrorCode = initScene_out.snapshotErrorCode;
  selectSceneError_in.startErrorCode = checkStart_out.startErrorCode;
  SelectSceneErrorTraits::Output selectSceneError_out;
  sub_.selectSceneError.run(selectSceneError_in, selectSceneError_out);
  output.preparedFeedback = initScene_out.snapshotFeedback;
  output.preparedEnvironment = initScene_out.snapshotEnvironment;
  output.readyForPlanning = ready0;
  output.errorCode = selectSceneError_out.errorCode;
}

} // namespace apa
