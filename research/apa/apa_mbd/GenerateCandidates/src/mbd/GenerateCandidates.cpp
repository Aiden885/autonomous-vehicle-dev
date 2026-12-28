#include "GenerateCandidates.hpp"

namespace apa {

/**
 * @brief 协调几何解析、混合A*启发式搜索与泊出分支，产出初步候选轨迹
 * @cn_name 生成候选路径
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void GenerateCandidates::run(const Input& input, Output& output) {
  /** @brief 判定当前请求的泊入与泊出动作分支使能信号 */
  const Boolean isParkOutAction0 = input.parkingAction == 2;
  const Boolean parkOut0 = input.enabled && isParkOutAction0;
  const Boolean isParkInAction0 = input.parkingAction == 1;
  const Boolean parkIn0 = input.enabled && isParkInAction0;

  /** @brief 调度泊出候选轨迹生成子模块 */
  ParkingExitTraits::Input parkingExit_in;
  parkingExit_in.request = input.request;
  parkingExit_in.task = input.task;
  parkingExit_in.environment = input.environment;
  parkingExit_in.enabled = parkOut0;
  ParkingExitTraits::Output parkingExit_out;
  sub_.parkingExit.run(parkingExit_in, parkingExit_out);

  /** @brief 经选择元件确定传入几何规划的车位类别编号（非泊入传 0 以触发拦截） */
  SelectGeometrySlotKindTraits::Input selectSlotKind_in;
  selectSlotKind_in.parkIn = parkIn0;
  selectSlotKind_in.slotKind = input.slotKind;
  SelectGeometrySlotKindTraits::Output selectSlotKind_out;
  sub_.selectSlotKind.run(selectSlotKind_in, selectSlotKind_out);

  /** @brief 非泊出模式时调度几何路径生成子模块 */
  const Boolean notParkOut0 = !parkOut0;
  const Boolean geometryEnabled0 = input.enabled && notParkOut0;
  GenerateGeometryTraits::Input geometryGen_in;
  geometryGen_in.request = input.request;
  geometryGen_in.task = input.task;
  geometryGen_in.environment = input.environment;
  geometryGen_in.enabled = geometryEnabled0;
  geometryGen_in.slotKind = selectSlotKind_out.geometrySlotKind;
  GenerateGeometryTraits::Output geometryGen_out;
  sub_.geometryGen.run(geometryGen_in, geometryGen_out);

  /** @brief 泊入几何无解或启用混合融合、车位有效且在线安全后端可用（gateFault 不为 64）时调度路线搜索 */
  const Boolean geometrySuccess0 = geometryGen_out.generationSuccess;
  const Boolean geometryNotSolved0 = !geometrySuccess0;
  const Boolean hybridFusionEnabled0 = input.task.needHybridFusion;
  const Boolean searchRequested0 = geometryNotSolved0 || hybridFusionEnabled0;
  const Boolean invalidSlot0 = geometryGen_out.invalidSlot;
  const Boolean slotIsValid0 = !invalidSlot0;
  const Integer gateFault0 = geometryGen_out.gateFault;
  const Boolean safetyBackendReady0 = gateFault0 != 64;
  const Boolean needSearchAfterGeometry0 = parkIn0 && searchRequested0;
  const Boolean searchSlotAllowed0 = needSearchAfterGeometry0 && slotIsValid0;
  const Boolean searchEnabled0 = searchSlotAllowed0 && safetyBackendReady0;
  SearchParkingRouteTraits::Input routeSearch_in;
  routeSearch_in.request = input.request;
  routeSearch_in.task = input.task;
  routeSearch_in.environment = input.environment;
  routeSearch_in.geometryResult = geometryGen_out.result;
  routeSearch_in.enabled = searchEnabled0;
  SearchParkingRouteTraits::Output routeSearch_out;
  sub_.routeSearch.run(routeSearch_in, routeSearch_out);

  /** @brief 将同源的原生结果、候选路径与诊断交给选择元件 */
  SelectCandidateResultTraits::Input selectResult_in;
  selectResult_in.enabled = input.enabled;
  selectResult_in.parkOut = parkOut0;
  selectResult_in.searchEnabled = searchEnabled0;
  selectResult_in.exitResult = parkingExit_out.result;
  selectResult_in.exitPath = parkingExit_out.candidatePath;
  selectResult_in.exitError = parkingExit_out.errorCode;
  selectResult_in.searchResult = routeSearch_out.result;
  selectResult_in.searchPath = routeSearch_out.candidatePath;
  selectResult_in.searchError = routeSearch_out.errorCode;
  selectResult_in.geometryResult = geometryGen_out.result;
  selectResult_in.geometryPath = geometryGen_out.geometricPath;
  selectResult_in.geometryError = geometryGen_out.errorCode;
  SelectCandidateResultTraits::Output selectResult_out;
  sub_.selectResult.run(selectResult_in, selectResult_out);
  output.result = selectResult_out.result;
  output.candidatePath = selectResult_out.candidatePath;
  output.errorCode = selectResult_out.errorCode;
}

} // namespace apa
