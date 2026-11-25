#include "GenerateCandidates.hpp"

namespace apa {

/**
 * @brief 协调几何解析、混合A*启发式搜索与泊出分支，产出初步候选轨迹
 * @cn_name 泊车候选生成调度组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 候选生成组
 * @tag_level3 候选生成流水线
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void GenerateCandidates::run(const Input& input, Output& output) {
  const Boolean parkOut = input.enabled && input.parkingAction == 2;
  const Boolean parkIn = input.enabled && input.parkingAction == 1;

  ParkingExitTraits::Input exitIn{};
  exitIn.request = input.request;
  exitIn.task = input.task;
  exitIn.environment = input.environment;
  exitIn.enabled = parkOut;
  ParkingExitTraits::Output exitOut{};
  sub_.parkingExit.run(exitIn, exitOut);
  GenerateGeometryTraits::Input geometryIn{};
  geometryIn.request = input.request;
  geometryIn.task = input.task;
  geometryIn.environment = input.environment;
  geometryIn.enabled = parkIn;
  geometryIn.slotKind = input.slotKind;
  GenerateGeometryTraits::Output geometryOut{};
  sub_.geometryGen.run(geometryIn, geometryOut);

  const Boolean searchEnabled = parkIn && !geometryOut.generationSuccess &&
      !geometryOut.invalidSlot && geometryOut.gateFault != 64;  // Live safety backend unavailable.
  SearchParkingRouteTraits::Input searchIn{};
  searchIn.request = input.request;
  searchIn.task = input.task;
  searchIn.environment = input.environment;
  searchIn.geometryResult = geometryOut.result;
  searchIn.enabled = searchEnabled;
  SearchParkingRouteTraits::Output searchOut{};
  sub_.routeSearch.run(searchIn, searchOut);

  const NativeParkingResult failed{.invalidSlot = input.enabled};
  const NativeParkingResult result = parkOut ? exitOut.result : searchEnabled ? searchOut.result :
      parkIn ? geometryOut.result : failed;
  const ParkingPathData path = parkOut ? exitOut.candidatePath :
      searchEnabled ? searchOut.candidatePath : geometryOut.geometricPath;
  const Integer error = parkOut ? exitOut.errorCode : searchEnabled ? searchOut.errorCode :
      parkIn ? geometryOut.errorCode : 11;
  output.result = result;
  output.candidatePath = path;
  output.errorCode = input.enabled ? error : 0;
}

} // namespace apa
