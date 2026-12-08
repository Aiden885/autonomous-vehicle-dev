#include "GenerateGeometry.hpp"

namespace apa {

/**
 * @brief 根据车位类型分派 VT/HT/DTH/VH 场景求解，并统一调度离散化装配
 * @cn_name 几何路径生成组合组件
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void GenerateGeometry::run(const Input& input, Output& output) {
  /** @brief 根据车位类型枚举计算 VT/HT/DTH/VH 四条几何子分支的使能标志 */
  const Integer kind0 = input.slotKind;
  const Boolean isVtSlot0 = kind0 == 1;
  const Boolean isHtSlot0 = kind0 == 2;
  const Boolean isDthSlot0 = kind0 == 3;
  const Boolean isVhSlot0 = kind0 == 4;
  const Boolean vtEnabled0 = input.enabled && isVtSlot0;
  const Boolean htEnabled0 = input.enabled && isHtSlot0;
  const Boolean dthEnabled0 = input.enabled && isDthSlot0;
  const Boolean vhEnabled0 = input.enabled && isVhSlot0;

  /** @brief 调度垂直尾入几何规划子模块 */
  VerticalTailInTraits::Input vtPlanner_in;
  vtPlanner_in.request = input.request;
  vtPlanner_in.task = input.task;
  vtPlanner_in.environment = input.environment;
  vtPlanner_in.enabled = vtEnabled0;
  VerticalTailInTraits::Output vtPlanner_out;
  sub_.vtPlanner.run(vtPlanner_in, vtPlanner_out);

  /** @brief 调度平行泊入几何规划子模块 */
  ParallelParkingTraits::Input htPlanner_in;
  htPlanner_in.request = input.request;
  htPlanner_in.task = input.task;
  htPlanner_in.environment = input.environment;
  htPlanner_in.enabled = htEnabled0;
  ParallelParkingTraits::Output htPlanner_out;
  sub_.htPlanner.run(htPlanner_in, htPlanner_out);

  /** @brief 调度斜列泊入几何规划子模块 */
  DiagonalParkingTraits::Input dthPlanner_in;
  dthPlanner_in.request = input.request;
  dthPlanner_in.task = input.task;
  dthPlanner_in.environment = input.environment;
  dthPlanner_in.enabled = dthEnabled0;
  DiagonalParkingTraits::Output dthPlanner_out;
  sub_.dthPlanner.run(dthPlanner_in, dthPlanner_out);

  /** @brief 调度垂直头入几何规划子模块 */
  VerticalHeadInTraits::Input vhPlanner_in;
  vhPlanner_in.request = input.request;
  vhPlanner_in.task = input.task;
  vhPlanner_in.environment = input.environment;
  vhPlanner_in.enabled = vhEnabled0;
  VerticalHeadInTraits::Output vhPlanner_out;
  sub_.vhPlanner.run(vhPlanner_in, vhPlanner_out);

  /** @brief 四路原生结果各接独立端口，由离散装配元件按车位类型选择 */
  DiscretizeParkingPathTraits::Input discretizer_in;
  discretizer_in.vtResult = vtPlanner_out.result;
  discretizer_in.htResult = htPlanner_out.result;
  discretizer_in.dthResult = dthPlanner_out.result;
  discretizer_in.vhResult = vhPlanner_out.result;
  discretizer_in.task = input.task;
  discretizer_in.slotKind = kind0;
  discretizer_in.geometryEnabled = input.enabled;
  DiscretizeParkingPathTraits::Output discretizer_out;
  sub_.discretizer.run(discretizer_in, discretizer_out);

  /** @brief 映射几何结果、离散轨迹与错误码至顶层输出端口 */
  output.result = discretizer_out.resolvedResult;
  output.geometricPath = discretizer_out.discretePath;
  output.generationSuccess = discretizer_out.discretizationSuccess;
  output.invalidSlot = discretizer_out.invalidSlot;
  output.gateFault = discretizer_out.gateFault;
  output.errorCode = discretizer_out.errorCode;
}

} // namespace apa
