#include <ApaCandidateEvaluation.hpp>
#include <ApaStaticSweep.hpp>

#include <cmath>

namespace apa::candidate_eval {

void transformPathToWorld(const ParkingPathData& localPath, const ParkingTaskData& task,
    Integer upstreamErrorCode, Boolean enabled, ParkingPathData& finalPath,
    Boolean& resultValid, Integer& outErrorCode) {
  finalPath = {};
  resultValid = false;
  outErrorCode = 0;
  if (!enabled) {
    return;
  }
  const staticSweep::Pose goal{task.targetX, task.targetY, task.targetYaw};
  Integer error = upstreamErrorCode;
  if (error == 0) {
    if (!localPath.planOk || localPath.candidateRejected) {
      error = 42;
    } else if (localPath.pointCount < 2 || localPath.pointCount > 100) {
      error = 52;
    } else if (!staticSweep::validPose(goal)) {
      error = 42;
    }
  }

  // 只提交完整有效的轨迹，不让部分转换的坐标进入下游。
  ParkingPathData world = localPath;
  if (error == 0) {
    const Real cosTh = std::cos(goal.yaw);
    const Real sinTh = std::sin(goal.yaw);
    const Real pi = 3.141592653589793;
    for (Integer i = 0; i < localPath.pointCount && error == 0; i = i + 1) {
      const staticSweep::Pose local{localPath.pointX[i], localPath.pointY[i], localPath.pointYaw[i]};
      if (!staticSweep::validPose(local)) {
        error = 42;
      } else {
        world.pointX[i] = goal.x + local.x * cosTh - local.y * sinTh;
        world.pointY[i] = goal.y + local.x * sinTh + local.y * cosTh;
        Real yaw = std::fmod(goal.yaw + local.yaw, 2.0 * pi);
        if (yaw > pi) yaw -= 2.0 * pi;
        if (yaw < -pi) yaw += 2.0 * pi;
        world.pointYaw[i] = yaw;
        if (!staticSweep::validCoordinate(world.pointX[i]) ||
            !staticSweep::validCoordinate(world.pointY[i])) {
          error = 42;
        }
      }
    }
  }
  if (error != 0) {
    outErrorCode = error;
    finalPath.errorType = error;
    finalPath.candidateRejected = true;
  } else {
    world.hasTaskGoal = true;
    world.taskTargetX = goal.x;
    world.taskTargetY = goal.y;
    world.taskTargetYaw = goal.yaw;
    finalPath = world;
    resultValid = true;
  }
}

void checkPathStructure(const ParkingPathData& candidatePath, Boolean enabled,
    Integer maxAllowedSegments, Integer minRequiredPoints,
    Boolean& structureValid, Integer& structureErrorCode) {
  structureValid = false;
  structureErrorCode = 0;
  if (!enabled) {
    return;
  }
  if (!candidatePath.planOk) {
    structureValid = false;
    structureErrorCode = 50;
  } else {
    const Integer pts = candidatePath.pointCount;
    const Integer segs = candidatePath.segmentCount;

    if (pts < minRequiredPoints || pts > 100) {
      structureValid = false;
      structureErrorCode = 52; // 点数不足
    } else if (segs < 1 || segs > maxAllowedSegments) {
      structureValid = false;
      structureErrorCode = 51; // 折返过多
    } else {
      structureValid = true;
      structureErrorCode = 0;
    }
  }
}

void checkCandidateSweep(const ParkingPathData& candidatePath,
    const EnvironmentObstacleData& environment, Boolean enabled,
    Real vehicleLength, Real vehicleWidth, Real safeClearanceThreshold, Real rearOverhang,
    Boolean& isSweepCollisionFree, Real& minObstacleDistance, Integer& sweepErrorCode) {
  isSweepCollisionFree = false;
  minObstacleDistance = 999.0;
  sweepErrorCode = 0;
  if (!enabled) {
    return;
  }
  const Integer count = candidatePath.pointCount;
  const Boolean dimensionsValid = rearOverhang > 0.0 &&
      vehicleLength > rearOverhang && vehicleWidth > 0.0 &&
      safeClearanceThreshold >= 0.0;
  if (!candidatePath.planOk || count <= 0 || count > 100 || !dimensionsValid) {
    isSweepCollisionFree = false;
    minObstacleDistance = 0.0;
    sweepErrorCode = 60;
  } else {
    const staticSweep::Footprint body{vehicleLength - rearOverhang,
        rearOverhang, vehicleWidth * 0.5, safeClearanceThreshold};
    const Real minObsDist = staticSweep::pathClearance(environment, candidatePath, 0, body);
    const Boolean collisionDetected = minObsDist == 0.0;

    isSweepCollisionFree = !collisionDetected;
    minObstacleDistance = minObsDist;
    sweepErrorCode = collisionDetected ? 61 : 0;
  }
}

void compareCandidateQuality(const ParkingPathData& candidatePath, Real minObstacleDistance,
    Integer prerequisiteError, Boolean enabled,
    Real lengthWeight, Real segmentWeight, Real clearanceWeight,
    Real& evaluatedCost, Boolean& accepted, ParkingPathData& evaluatedPath, Integer& errorCode) {
  evaluatedCost = 0.0;
  accepted = false;
  evaluatedPath = {};
  errorCode = 0;
  if (!enabled) {
    return;
  }
  if (!candidatePath.planOk) {
    evaluatedCost = 9999.0;
    accepted = false;
  } else {
    const Real len = candidatePath.totalLength;
    const Real segs = static_cast<Real>(candidatePath.segmentCount);
    const Real clear = minObstacleDistance;

    // 代价函数 = 长度权重*长度 + 折返权重*段数 + 净距惩罚
    Real clearPenalty = 0.0;
    if (clear < 0.5 && clear > 0.0) {
      clearPenalty = (0.5 - clear) * 10.0;
    }

    const Real totalCost = lengthWeight * len + segmentWeight * segs + clearanceWeight * clearPenalty;

    evaluatedCost = totalCost;
    accepted = (totalCost < 100.0);
  }
  errorCode = prerequisiteError != 0 ? prerequisiteError :
      accepted ? 0 : 71;
  accepted = errorCode == 0;
  if (accepted) {
    evaluatedPath = candidatePath;
    evaluatedPath.candidateCost = evaluatedCost;
  }
  evaluatedPath.errorType = errorCode;
  evaluatedPath.candidateRejected = !accepted;
}

void transformLocalPathDefault(const ParkingPathData& localPath, const ParkingTaskData& task,
    ParkingPathData& finalPath, Boolean& resultValid) {
  Integer errorCode = 0;
  transformPathToWorld(localPath, task, 0, true, finalPath, resultValid, errorCode);
}

void evaluateWorldPathDefault(const ParkingPathData& candidatePath,
    const EnvironmentObstacleData& environment,
    ParkingPathData& evaluatedPath, Boolean& passedSafetyGate, Integer& errorCode) {
  Boolean structureValid = false;
  Integer structureError = 0;
  checkPathStructure(candidatePath, true, 6, 2, structureValid, structureError);

  Boolean sweepFree = false;
  Real minObsDist = 999.0;
  Integer sweepError = 0;
  checkCandidateSweep(candidatePath, environment, true,
      4.51352, 2.00681, 0.04, 0.85551, sweepFree, minObsDist, sweepError);

  const Integer prerequisiteError = !structureValid ? structureError :
      (!sweepFree ? sweepError : 0);
  Real evaluatedCost = 0.0;
  Boolean accepted = false;
  compareCandidateQuality(candidatePath, minObsDist, prerequisiteError, true,
      1.0, 3.0, 2.0, evaluatedCost, accepted, evaluatedPath, errorCode);
  passedSafetyGate = accepted;
}

} // namespace apa::candidate_eval
