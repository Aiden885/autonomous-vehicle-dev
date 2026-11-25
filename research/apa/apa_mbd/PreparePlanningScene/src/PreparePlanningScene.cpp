#include "PreparePlanningScene.hpp"

namespace apa {

/**
 * @brief 调度场景深拷贝与起点安全检查
 * @cn_name 规划场景准备组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 准备组
 * @tag_level3 场景准备流水线
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void PreparePlanningScene::run(const Input& input, Output& output) {
  // 1. 执行快照初始化子模块
  InitializeSceneTraits::Input initIn{};
  initIn.feedback = input.feedback;
  initIn.environment = input.environment;
  InitializeSceneTraits::Output initOut{};
  sub_.initScene.run(initIn, initOut);

  // 2. 执行快照起点安全性检查子模块
  CheckSnapshotStartTraits::Input checkIn{};
  checkIn.snapshotFeedback = initOut.snapshotFeedback;
  checkIn.snapshotEnvironment = initOut.snapshotEnvironment;
  CheckSnapshotStartTraits::Output checkOut{};
  sub_.checkStart.run(checkIn, checkOut);

  // 3. 聚合输出结果（无 return，结构化合流）
  output.preparedFeedback = initOut.snapshotFeedback;
  output.preparedEnvironment = initOut.snapshotEnvironment;
  output.readyForPlanning = initOut.snapshotReady && checkOut.isStartSafe;
  output.errorCode = initOut.snapshotReady ? checkOut.startErrorCode : initOut.snapshotErrorCode;
}

} // namespace apa
