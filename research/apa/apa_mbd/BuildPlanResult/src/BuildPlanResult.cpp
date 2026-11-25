#include "BuildPlanResult.hpp"
#include "ApaNativeCandidate.hpp"
#include <cmath>

namespace apa {

/**
 * @brief 将车位局部系轨迹通过正齐次变换投影回世界坐标系，输出标准格式轨迹
 * @cn_name 组织规划结果元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 结果组
 * @tag_level3 结果装配
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void BuildPlanResult::run(const Input& input, Output& output) {
  output = {};
  output.diagnostics.nativePlannerCase = input.nativeResult.plannerCase;
  output.diagnostics.nativeGeometryFault = input.nativeResult.geometryFault;
  output.diagnostics.nativeFault = input.nativeResult.nativeFault;
  output.diagnostics.nativeSearchFault = input.nativeResult.searchFault;
  output.diagnostics.nativeSearchAttempted = input.nativeResult.searchAttempted;
  if (input.errorCode != 0 || !input.localPath.planOk || input.localPath.candidateRejected) {
    output.finalPath.errorType = input.errorCode != 0 ? input.errorCode : 42;
    output.errorCode = output.finalPath.errorType;
    output.finalPath.candidateRejected = true;
  } else {
    // 正齐次变换转换回世界坐标系
    const Real originX = input.task.targetX;
    const Real originY = input.task.targetY;
    const Real originTheta = input.task.targetYaw;

    const Real cosTh = std::cos(originTheta);
    const Real sinTh = std::sin(originTheta);

    ParkingPathData resPath = input.localPath;
    const Integer pts = input.localPath.pointCount;

    for (Integer i = 0; i < pts && i < 100; i = i + 1) {
      const Real lx = input.localPath.pointX[i];
      const Real ly = input.localPath.pointY[i];
      const Real lyaw = input.localPath.pointYaw[i];

      resPath.pointX[i] = originX + lx * cosTh - ly * sinTh;
      resPath.pointY[i] = originY + lx * sinTh + ly * cosTh;
      Real wyaw = originTheta + lyaw;
      while (wyaw > 3.1415926535) wyaw -= 6.283185307;
      while (wyaw < -3.1415926535) wyaw += 6.283185307;
      resPath.pointYaw[i] = wyaw;
    }

    output.finalPath = resPath;
    output.finalPath.planOk = true;
    output.resultValid = true;
    if (input.nativeResult.source == planning::kNativeGeometry) {
      output.diagnostics.source = PlanningCandidateSource::NativeGeometry;
    } else if (input.nativeResult.source == planning::kNativeSearch) {
      output.diagnostics.source = PlanningCandidateSource::NativeSearch;
    }
  }
}

} // namespace apa
