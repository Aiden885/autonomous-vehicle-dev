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

void stepComputeLongitudinalCommand(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext, const NativeLongitudinalFeedback* injected,
    LongitudinalCommandContextData& out);

void stepComputeLateralSteering(const DecisionContextData& decisionContext,
    const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const LongitudinalCommandContextData& longitudinalContext, Real maxAllowedSteer,
    Real lateralKp, Real headingKp, ControlProposalContextData& out);

void stepProposeLongitudinalAndSteer(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext, Real maxAllowedSteer, Real lateralKp,
    Real headingKp, const NativeLongitudinalFeedback* injected,
    ControlProposalContextData& out);

void stepEvaluateOnlineSafetyGate(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext,
    const NativeLongitudinalFeedback* injected, ControlSafetyGuardContextData& out);

void stepEvaluateStallGuard(const VehicleFeedbackData& feedback,
    const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext, Real standstillThreshold,
    const ControlSafetyGuardContextData& safetyContextIn,
    ControlSafetyGuardContextData& out);

void stepEvaluateSafetyAndStallGuard(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext, Real standstillThreshold,
    const NativeLongitudinalFeedback* injected, ControlSafetyGuardContextData& out);

void stepCommitTrackingCommand(const VehicleFeedbackData& feedback, const ParkingPathData& path,
    const EnvironmentObstacleData& environment, const DecisionContextData& decisionContext,
    Boolean resetTaskState, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext,
    const ControlSafetyGuardContextData& safetyContext, Real prevLateralIntegral,
    Real prevLastThrottleOutput, Real prevLastBrakeOutput,
    const ApaControlInputCache& prevCachedInput, const ApaControlOutputCache& prevCachedOutput,
    ApaControlOutputCache& outResult, Integer& nextCurrentTargetIndex,
    Integer& nextSegmentStartIndex, Real& nextLastTimestamp, Real& nextLateralIntegral,
    Real& nextLastSteerOutput, Real& nextLastThrottleOutput, Real& nextLastBrakeOutput,
    Boolean& nextClockInitialized, Boolean& nextReplayInvalid, Boolean& nextLiveSceneSeen,
    std::uint64_t& nextLastLiveSceneVersion, std::uint64_t& nextLastTypedNativeFrameId,
    ApaControlInputCache& nextCachedInput, ApaControlOutputCache& nextCachedOutput,
    ApaNativeLongitudinalState& nextNativeLongitudinal, Real& nextSegmentStallElapsed,
    Boolean& nextSegmentStallTracking);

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
