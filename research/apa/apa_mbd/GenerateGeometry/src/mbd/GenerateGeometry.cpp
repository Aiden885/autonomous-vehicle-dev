#include "GenerateGeometry.hpp"

namespace apa {

/**
 * @brief 根据车位类型分派 VT/HT/DTH/VH 场景求解，并统一调度离散化装配
 * @cn_name 几何路径生成组合组件
 * @type component
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 候选生成组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void GenerateGeometry::run(const Input& input, Output& output) {
  const Integer kind = input.slotKind;
  const Boolean vtEnabled = input.enabled && kind == 1;
  const Boolean htEnabled = input.enabled && kind == 2;
  const Boolean dthEnabled = input.enabled && kind == 3;
  const Boolean vhEnabled = input.enabled && kind == 4;

  VerticalTailInTraits::Input vtIn{};
  vtIn.request = input.request;
  vtIn.task = input.task;
  vtIn.environment = input.environment;
  vtIn.enabled = vtEnabled;
  VerticalTailInTraits::Output vtOut{};
  sub_.vtPlanner.run(vtIn, vtOut);
  ParallelParkingTraits::Input htIn{};
  htIn.request = input.request;
  htIn.task = input.task;
  htIn.environment = input.environment;
  htIn.enabled = htEnabled;
  ParallelParkingTraits::Output htOut{};
  sub_.htPlanner.run(htIn, htOut);
  DiagonalParkingTraits::Input dthIn{};
  dthIn.request = input.request;
  dthIn.task = input.task;
  dthIn.environment = input.environment;
  dthIn.enabled = dthEnabled;
  DiagonalParkingTraits::Output dthOut{};
  sub_.dthPlanner.run(dthIn, dthOut);
  VerticalHeadInTraits::Input vhIn{};
  vhIn.request = input.request;
  vhIn.task = input.task;
  vhIn.environment = input.environment;
  vhIn.enabled = vhEnabled;
  VerticalHeadInTraits::Output vhOut{};
  sub_.vhPlanner.run(vhIn, vhOut);

  const Boolean validKind = vtEnabled || htEnabled || dthEnabled || vhEnabled;
  const NativeParkingResult selected = vtEnabled ? vtOut.result : htEnabled ? htOut.result :
      dthEnabled ? dthOut.result : vhOut.result;

  DiscretizeParkingPathTraits::Input discIn{};
  discIn.nativeResult = selected;
  discIn.task = input.task;
  discIn.fallbackInvalidSlot = input.enabled && !validKind;
  DiscretizeParkingPathTraits::Output discOut{};
  sub_.discretizer.run(discIn, discOut);
  output.result = discOut.resolvedResult;
  output.geometricPath = discOut.discretePath;
  output.generationSuccess = discOut.discretizationSuccess;
  output.invalidSlot = discOut.invalidSlot;
  output.gateFault = discOut.gateFault;
  output.errorCode = input.enabled ? discOut.errorCode : 0;
}

} // namespace apa
