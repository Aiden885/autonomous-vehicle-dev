#include "GenerateCandidates.hpp"

namespace apa {

/**
 * @brief 协调几何解析、混合A*启发式搜索与泊出分支，产出初步候选轨迹
 * @cn_name 泊车候选生成调度组件
 * @type component
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 候选生成组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void GenerateCandidates::run(const Input& input, Output& output) {
  /** @brief 判定当前请求的泊入与泊出动作分支使能信号 */
  const Boolean isParkOutAction = input.parkingAction == 2;
  const Boolean parkOut = input.enabled && isParkOutAction;
  const Boolean isParkInAction = input.parkingAction == 1;
  const Boolean parkIn = input.enabled && isParkInAction;

  /** @brief 调度泊出候选轨迹生成子模块 */
  ParkingExitTraits::Input parkingExit_in{};
  parkingExit_in.request = input.request;
  parkingExit_in.task = input.task;
  parkingExit_in.environment = input.environment;
  parkingExit_in.enabled = parkOut;
  ParkingExitTraits::Output parkingExit_out{};
  sub_.parkingExit.run(parkingExit_in, parkingExit_out);

  /** @brief 非泊出模式时调度几何路径生成子模块，非法动作传入 0 号车位类以触发拦截 */
  GenerateGeometryTraits::Input geometryGen_in{};
  geometryGen_in.request = input.request;
  geometryGen_in.task = input.task;
  geometryGen_in.environment = input.environment;
  const Boolean notParkOut = !parkOut;
  const Boolean geometryEnabled = input.enabled && notParkOut;
  geometryGen_in.enabled = geometryEnabled;
  Integer geometrySlotKind;
  if (parkIn) {
    geometrySlotKind = input.slotKind;
  } else {
    geometrySlotKind = 0;
  }
  geometryGen_in.slotKind = geometrySlotKind;
  GenerateGeometryTraits::Output geometryGen_out{};
  sub_.geometryGen.run(geometryGen_in, geometryGen_out);

  /** @brief 泊入几何无解、车位有效且在线安全后端可用（gateFault 不为 64）时回退路线搜索 */
  const Boolean geometryNotSolved = !geometryGen_out.generationSuccess;
  const Boolean slotIsValid = !geometryGen_out.invalidSlot;
  const Boolean safetyBackendReady = geometryGen_out.gateFault != 64;
  const Boolean needSearchAfterGeometry = parkIn && geometryNotSolved;
  const Boolean searchSlotAllowed = needSearchAfterGeometry && slotIsValid;
  const Boolean searchEnabled = searchSlotAllowed && safetyBackendReady;
  SearchParkingRouteTraits::Input routeSearch_in{};
  routeSearch_in.request = input.request;
  routeSearch_in.task = input.task;
  routeSearch_in.environment = input.environment;
  routeSearch_in.geometryResult = geometryGen_out.result;
  routeSearch_in.enabled = searchEnabled;
  SearchParkingRouteTraits::Output routeSearch_out{};
  sub_.routeSearch.run(routeSearch_in, routeSearch_out);

  /** @brief 显式合流泊出、搜索与几何分支的原生结果及候选轨迹至输出端口 */
  Integer candidateError;
  if (parkOut) {
    output.result = parkingExit_out.result;
    output.candidatePath = parkingExit_out.candidatePath;
    candidateError = parkingExit_out.errorCode;
  } else if (searchEnabled) {
    output.result = routeSearch_out.result;
    output.candidatePath = routeSearch_out.candidatePath;
    candidateError = routeSearch_out.errorCode;
  } else {
    output.result = geometryGen_out.result;
    output.candidatePath = geometryGen_out.geometricPath;
    candidateError = geometryGen_out.errorCode;
  }
  /** @brief 使能关闭时输出零错误码，否则透传所选分支错误码 */
  const Boolean candidatesEnabled = input.enabled;
  Integer generationError;
  if (candidatesEnabled) {
    generationError = candidateError;
  } else {
    generationError = 0;
  }
  output.errorCode = generationError;
}

} // namespace apa
