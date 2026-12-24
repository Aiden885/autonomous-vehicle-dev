#pragma once

#include "ApaControlFrame.hpp"
#include "ApaSupportTypes.hpp"

namespace apa::control {

void stepCheckControlReplayAndClock(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, Integer currentTargetIndex,
    Integer segmentStartIndex, Real lastTimestamp, Real lastSteerOutput,
    Boolean clockInitialized, Boolean replayInvalid, Boolean liveSceneSeen,
    std::uint64_t lastLiveSceneVersion, std::uint64_t lastTypedNativeFrameId,
    const ApaControlInputCache& cachedInput, const ApaControlOutputCache& cachedOutput,
    const ApaNativeLongitudinalState& nativeLongitudinal, Real segmentStallElapsed,
    Boolean segmentStallTracking, const NativeLongitudinalFeedback* injected,
    ControlReplayContextData& out);

void stepComputeSegmentTrackingPose(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const DecisionContextData& decisionContext,
    const ControlReplayContextData& replayContext, Real maxSpeedNormal, Real recoverySpeed,
    Real lookaheadDistance, Real goalDistTolerance, Real goalYawTolerance,
    Real standstillThreshold, SegmentTrackingContextData& out);

void stepProposeLongitudinalAndSteer(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext, Real maxAllowedSteer, Real lateralKp,
    Real headingKp, const NativeLongitudinalFeedback* injected,
    ControlProposalContextData& out);

void stepCheckSafetyAndCommit(const VehicleFeedbackData& feedback, const ParkingPathData& path,
    const EnvironmentObstacleData& environment, const DecisionContextData& decisionContext,
    Boolean resetTaskState, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext, Real prevLateralIntegral,
    Real prevLastThrottleOutput, Real prevLastBrakeOutput,
    const ApaControlInputCache& prevCachedInput, const ApaControlOutputCache& prevCachedOutput,
    Real standstillThreshold, const NativeLongitudinalFeedback* injected,
    ApaControlOutputCache& outResult, Integer& nextCurrentTargetIndex,
    Integer& nextSegmentStartIndex, Real& nextLastTimestamp, Real& nextLateralIntegral,
    Real& nextLastSteerOutput, Real& nextLastThrottleOutput, Real& nextLastBrakeOutput,
    Boolean& nextClockInitialized, Boolean& nextReplayInvalid, Boolean& nextLiveSceneSeen,
    std::uint64_t& nextLastLiveSceneVersion, std::uint64_t& nextLastTypedNativeFrameId,
    ApaControlInputCache& nextCachedInput, ApaControlOutputCache& nextCachedOutput,
    ApaNativeLongitudinalState& nextNativeLongitudinal, Real& nextSegmentStallElapsed,
    Boolean& nextSegmentStallTracking);

} // namespace apa::control
