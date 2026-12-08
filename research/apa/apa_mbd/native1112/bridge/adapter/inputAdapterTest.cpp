#include "inputAdapter.hpp"
#include "ApaRuntimeHost.hpp"
#include "apa_config.pb.h"
#include "apaVehicleDefaults.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <string_view>

namespace {

using pangu::modules::ApaInput;
using apa::bridge1112::adaptInput;
using apa::bridge1112::MeasuredFeedback;
using apa::bridge1112::StandstillHistory;
using Host = apa::runtime::ApaRuntimeHost;

constexpr std::uint64_t frame = (std::uint64_t{1} << 40) + 17;
constexpr MeasuredFeedback measured{frame, -0.125, 0.1875};

ApaInput snapshot() {
  ApaInput source;
  source.set_frame_id(17);
  source.set_carla_frame_id(frame);
  source.set_session_id("adapter-experiment");
  source.set_task_id(37);
  source.set_vehicle_profile_id(APA_VEHICLE_PROFILE_ID);
  source.set_sim_time_sec(123.25);
  source.set_vehicle_x(19.125);
  source.set_vehicle_y(-8.25);
  source.set_vehicle_yaw(-1.125);
  source.set_vehicle_speed(-0.25);
  source.set_vehicle_motion_speed(0.375);
  source.set_vehicle_acceleration(-0.0625);
  source.set_road_gravity_x(0.125);
  source.set_road_gravity_y(-0.25);
  source.set_vehicle_steering_command_rad(0.25);
  source.set_cycle_time(0.01);
  source.set_gear_pos(2);
  source.set_parking_enabled(true);
  source.set_parking_action(1);
  source.set_target_slot_kind(3);
  source.set_target_x(12.125);
  source.set_target_y(-4.25);
  source.set_target_theta(-0.625);
  source.set_r_min(5.5);
  source.set_slot_entry(2);
  source.set_slot_point1_x(10.0); source.set_slot_point1_y(-8.0);
  source.set_slot_point2_x(10.0); source.set_slot_point2_y(-5.5);
  source.set_slot_point3_x(16.0); source.set_slot_point3_y(-5.5);
  source.set_slot_point4_x(16.0); source.set_slot_point4_y(-8.0);
  source.set_boundary_line_num(1);
  source.add_boundary_line_x1(1.25); source.add_boundary_line_y1(-2.5);
  source.add_boundary_line_x2(3.5); source.add_boundary_line_y2(-4.25);
  source.set_virtual_boundary_line_num(1);
  source.add_virtual_boundary_p1_x(5.25); source.add_virtual_boundary_p1_y(-6.5);
  source.add_virtual_boundary_p2_x(7.5); source.add_virtual_boundary_p2_y(-8.25);
  source.set_boundary_sep_point_num(1);
  source.add_boundary_sep_point_x(9.25); source.add_boundary_sep_point_y(-10.5);
  source.mutable_input_validation()->set_feedback_valid(true);
  source.mutable_input_validation()->set_request_valid(true);
  source.mutable_safety_state()->set_state("none");
  source.mutable_recovery()->mutable_stop()->set_state("none");
  auto* scene = source.mutable_scene();
  scene->set_version(frame);
  auto* obstacle = scene->add_obstacles();
  obstacle->set_id("map:" + std::string(92, 'a'));
  obstacle->set_velocity_x(-0.5);
  obstacle->set_velocity_y(0.25);
  const double x[] = {20.25, 22.25, 22.25, 20.25};
  const double y[] = {-12.75, -12.75, -10.75, -10.75};
  for (int i = 0; i < 4; ++i) {
    auto* point = obstacle->add_footprint();
    point->set_x(x[i]);
    point->set_y(y[i]);
  }
  return source;
}

void projectsWorldCoordinatesAndNativeFeedback() {
  auto source = snapshot();
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  assert(adaptInput(source, measured, history, typed, error));
  assert(error.empty());
  const auto& fb = typed.feedback;
  assert(fb.valid && fb.vehicleX == 19.125 && fb.vehicleY == -8.25 && fb.vehicleYaw == -1.125);
  assert(fb.speed == -0.25 && fb.timestamp == 123.25 && fb.gear == 2);
  assert(fb.yawRate == -0.125 && fb.steerAngle == 0.1875);
  assert(!fb.standstill && fb.standstillDuration == 0.0);
  assert(fb.native.present && fb.native.frameId == frame);
  assert(fb.native.vehicleProfileId.back() == '\0');
  assert(std::string_view(fb.native.vehicleProfileId.data()) == APA_VEHICLE_PROFILE_ID);
  assert(fb.native.motionSpeed == 0.375 && fb.native.longitudinalAcceleration == -0.0625);
  assert(fb.native.roadGravityX == 0.125 && fb.native.roadGravityY == -0.25);
  assert(fb.native.cycleTime == 0.01 && fb.native.steeringCommand == 0.25);
  assert(fb.native.maxAbsAcceleration == 1.5);
  const auto& task = typed.task;
  assert(task.taskValid && task.taskId == 37 && task.parkingAction == 1 && task.targetSlotKind == 3);
  assert(task.targetX == 12.125 && task.targetY == -4.25 && task.targetYaw == -0.625);
  assert(task.slotEntranceEdge == 2 && task.slotWidth == 2.5 && task.slotLength == 6.0);
  assert(task.minTurningRadius == 5.5 && !task.needHybridFusion);
  assert(task.slotPoint1X == 10.0 && task.slotPoint1Y == -8.0);
  assert(task.slotPoint2X == 10.0 && task.slotPoint2Y == -5.5);
  assert(task.slotPoint3X == 16.0 && task.slotPoint3Y == -5.5);
  assert(task.slotPoint4X == 16.0 && task.slotPoint4Y == -8.0);
  const auto& env = typed.environment;
  assert(env.environmentValid && env.liveScene.present && env.liveScene.version == frame);
  assert(env.boundaryLineCount == 1 && env.virtualLineCount == 1 && env.obstaclePointCount == 1);
  assert(env.lineStartX[0] == 1.25 && env.lineStartY[0] == -2.5);
  assert(env.lineEndX[0] == 3.5 && env.lineEndY[0] == -4.25);
  assert(env.virtualLineStartX[0] == 5.25 && env.virtualLineStartY[0] == -6.5);
  assert(env.virtualLineEndX[0] == 7.5 && env.virtualLineEndY[0] == -8.25);
  assert(env.pointX[0] == 9.25 && env.pointY[0] == -10.5);
  const auto& live = env.liveScene;
  assert(live.obstacleCount == 1 && live.obstacles[0].vertexCount == 4);
  assert(live.obstacles[0].sourceId.back() == '\0');
  assert(std::string_view(live.obstacles[0].sourceId.data()) == "map:" + std::string(92, 'a'));
  assert(live.obstacles[0].velocityX == -0.5 && live.obstacles[0].velocityY == 0.25);
  assert(live.obstacles[0].vertexX[2] == 22.25 && live.obstacles[0].vertexY[2] == -10.75);

  apa::ApaSystem system{};
  apa::ApaSystem::Output sysOutput{};
  system.run({typed.feedback, typed.task, typed.environment}, sysOutput);
  assert(sysOutput.decisionContext.recoveryId == 1 && sysOutput.actuatorCmd.throttlePedal == 0.0);

  Host host{};
  Host::Output output{};
  host.run(typed, output);
  assert(host.getState().hasFrame && host.getState().latchedInputError == 0);
  assert(output.actuatorCmd.throttlePedal == 0.0);
}

void preservesEmptyLiveSceneAndRecoveryStop() {
  auto source = snapshot();
  source.mutable_scene()->clear_obstacles();
  source.set_vehicle_speed(0.0);
  source.set_vehicle_motion_speed(0.0);
  auto* recovery = source.mutable_recovery();
  recovery->set_recovery_id(frame + 1);
  recovery->mutable_stop()->set_event_id(frame + 2);
  recovery->mutable_stop()->set_state("stopped");
  recovery->mutable_stop()->set_reason("initial_plan");
  recovery->mutable_stop()->set_standstill_sec(0.25);
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  for (int gear = 0; gear < 4; ++gear) {
    source.set_gear_pos(gear);
    assert(adaptInput(source, measured, history, typed, error));
    assert(typed.feedback.gear == gear && typed.environment.liveScene.present);
    assert(typed.environment.liveScene.obstacleCount == 0);
    assert(typed.feedback.standstill && typed.feedback.standstillDuration == 0.0);
    assert(typed.feedback.native.stopConfirmed && typed.feedback.native.recoveryId == frame + 1);
    assert(typed.feedback.native.stopEventId == frame + 2);
    assert(typed.feedback.native.stopStandstillDuration == 0.25);
  }
  recovery->mutable_stop()->set_state("braking");
  assert(adaptInput(source, measured, history, typed, error));
  assert(typed.feedback.standstill && typed.feedback.standstillDuration == 0.0);
  assert(!typed.feedback.native.stopConfirmed && typed.feedback.native.stopStandstillDuration == 0.25);
}

void measuresGeneralDwellWithoutARecoveryStop() {
  auto source = snapshot();
  source.set_vehicle_speed(0.0);
  source.set_vehicle_motion_speed(0.0);
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  const auto check = [&](std::uint64_t offset, double elapsed, bool stopped, double dwell) {
    const auto current = frame + offset;
    source.set_frame_id(static_cast<std::uint32_t>(current));
    source.set_carla_frame_id(current);
    source.mutable_scene()->set_version(current);
    source.set_sim_time_sec(123.25 + elapsed);
    assert(adaptInput(source, {current, measured.YawRate, measured.SteerAngle}, history, typed, error));
    assert(typed.feedback.standstill == stopped);
    assert(std::abs(typed.feedback.standstillDuration - dwell) < 1.e-10);
    assert(!typed.feedback.native.stopConfirmed);
  };
  check(0, 0.00, true, 0.00);
  check(0, 0.00, true, 0.00);
  check(1, 0.01, true, 0.01);
  check(1, 0.01, true, 0.01);
  check(21, 0.21, true, 0.00); // Never credit missing frames.
  for (std::uint64_t offset = 22; offset <= 42; ++offset) {
    check(offset, 0.01 * offset, true, 0.01 * (offset - 21));
  }
  source.set_vehicle_motion_speed(0.05); // Slide with zero longitudinal speed.
  check(43, 0.43, false, 0.00);
  source.set_vehicle_motion_speed(0.0);
  check(44, 0.44, true, 0.00);
  check(45, 0.46, true, 0.00); // One frame but discontinuous simulation time.
  check(46, 0.47, true, 0.01);
  source.set_task_id(38);
  check(47, 0.48, true, 0.00);
  check(48, 0.49, true, 0.01);
  source.set_session_id("another-session");
  check(49, 0.50, true, 0.00);
  source.mutable_input_validation()->set_feedback_valid(false);
  assert(!adaptInput(source, {frame + 49, 0.0, 0.0}, history, typed, error));
  source.mutable_input_validation()->set_feedback_valid(true);
  check(50, 0.51, true, 0.00);
}

void copiesTheLastEntryAtEachSceneCapacity() {
  auto source = snapshot();
  const auto polygon = source.scene().obstacles(0);
  source.set_boundary_line_num(64);
  source.set_virtual_boundary_line_num(64);
  source.set_boundary_sep_point_num(128);
  for (int i = 1; i < 64; ++i) {
    source.add_boundary_line_x1(3.0 + i); source.add_boundary_line_y1(-2.0);
    source.add_boundary_line_x2(4.0 + i); source.add_boundary_line_y2(-3.0);
    source.add_virtual_boundary_p1_x(6.0 + i); source.add_virtual_boundary_p1_y(-10.0);
    source.add_virtual_boundary_p2_x(7.0 + i); source.add_virtual_boundary_p2_y(-11.0);
    auto* obstacle = source.mutable_scene()->add_obstacles();
    *obstacle = polygon;
    obstacle->set_id("actor:" + std::to_string(i));
  }
  for (int i = 1; i < 128; ++i) {
    source.add_boundary_sep_point_x(9.0 + i);
    source.add_boundary_sep_point_y(-8.0);
  }
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  assert(adaptInput(source, measured, history, typed, error));
  const auto& env = typed.environment;
  assert(env.boundaryLineCount == 64 && env.lineEndX[63] == 67.0);
  assert(env.virtualLineCount == 64 && env.virtualLineEndX[63] == 70.0);
  assert(env.obstaclePointCount == 128 && env.pointX[127] == 136.0);
  assert(env.liveScene.obstacleCount == 64);
  assert(std::string_view(env.liveScene.obstacles[63].sourceId.data()) == "actor:63");
}

void rejectsWithoutKeepingAnEarlierValidSnapshot() {
  auto source = snapshot();
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  const auto rejects = [&](const MeasuredFeedback& sample = measured) {
    assert(adaptInput(snapshot(), measured, history, typed, error));
    assert(!adaptInput(source, sample, history, typed, error));
    assert(!error.empty() && !typed.feedback.valid && !typed.task.taskValid);
    assert(!typed.environment.environmentValid && !typed.environment.liveScene.present);
    assert(!typed.feedback.native.present && typed.task.taskId == 0);
    source = snapshot();
  };
  rejects({frame - 1, 0.0, 0.0});
  rejects({frame});
  rejects({frame, std::numeric_limits<double>::quiet_NaN(), 0.0});
  source.clear_input_validation(); rejects();
  source.mutable_input_validation()->set_request_valid(false); rejects();
  source.mutable_input_validation()->set_feedback_valid(false); rejects();
  source.clear_recovery(); rejects();
  source.clear_scene(); rejects();
  source.mutable_scene()->set_version(frame - 1); rejects();
  source.mutable_scene()->mutable_obstacles(0)->set_id(std::string("map:\0x", 6)); rejects();
  source.mutable_scene()->mutable_obstacles(0)->set_id(std::string(97, 'x')); rejects();
  source.mutable_scene()->mutable_obstacles(0)->mutable_footprint(0)
      ->set_x(std::numeric_limits<double>::infinity()); rejects();
  while (source.scene().obstacles(0).footprint_size() <= 8) {
    source.mutable_scene()->mutable_obstacles(0)->add_footprint();
  }
  rejects();
  const auto polygon = source.scene().obstacles(0);
  for (int i = 1; i < 65; ++i) *source.mutable_scene()->add_obstacles() = polygon;
  rejects();
  source.set_task_id(std::uint64_t{1} << 31); rejects();
  source.set_gear_pos(4); rejects();
  source.set_cycle_time(0.0); rejects();
  source.set_vehicle_profile_id(std::string(64, '0')); rejects();
  (*source.mutable_vehicle_profile_id())[7] = '\0'; rejects();
  source.set_virtual_boundary_line_num(65); rejects();
  source.clear_virtual_boundary_p2_y(); rejects();
  source.set_stopper_point_num(1);
  source.add_stopper_point_x(0.0); source.add_stopper_point_y(0.0);
  rejects();
  source.set_planning_only(true); rejects();
  source.mutable_recovery()->set_recovery_id(1);
  auto* stop = source.mutable_recovery()->mutable_stop();
  stop->set_state("stopped");
  stop->set_event_id(2);
  stop->set_reason("initial_plan");
  stop->set_standstill_sec(0.25);
  rejects(); // The current snapshot is moving despite the old stop acknowledgement.
  source.mutable_safety_state()->set_state("braking");
  source.mutable_safety_state()->set_event_id(1);
  source.mutable_safety_state()->set_reason("safety_fault");
  rejects();
}

void acceptsValidCancellationWithoutAPlanRequest() {
  auto source = snapshot();
  Host host;
  Host::Input typed;
  Host::Output output;
  StandstillHistory history;
  std::string error;
  assert(adaptInput(source, measured, history, typed, error));
  host.run(typed, output);
  assert(output.systemActive && output.report.recoveryId == 1);

  source.set_parking_enabled(false);
  source.mutable_input_validation()->set_request_valid(false);
  source.mutable_safety_state()->set_state("braking");
  source.mutable_safety_state()->set_reason("cancelled");
  source.mutable_safety_state()->set_event_id(1);
  assert(adaptInput(source, measured, history, typed, error));
  assert(error.empty() && typed.feedback.valid && !typed.parkingEnabled);
  host.run(typed, output);
  assert(!output.systemActive && output.report.systemState == 0 && output.report.errorCode == 0);
  assert(output.actuatorCmd.throttlePedal == 0.0 && output.actuatorCmd.brakePedal == 1.0);
  assert(output.actuatorCmd.gearCommand == source.gear_pos() && !output.actuatorCmd.handbrake);
  assert(!host.workerRunning() && host.getState().latchedInputError == 0);
  assert(!host.getState().hasNewPlan && host.getState().activeTaskId == 0);
  const auto& resetDecision = host.system().getSub().apaDecision.getSub().advanceState.getState();
  assert(resetDecision.recoveryId == 0 && resetDecision.pathVersion == 0);
  assert(!resetDecision.clockInitialized && !resetDecision.cachedOutput.acceptedPath.planOk);
  const auto& resetControl = host.system().getSub().apaControl.getSub().executeTracking.getState();
  assert(!resetControl.clockInitialized && resetControl.lastTypedNativeFrameId == 0);
  assert(!resetControl.nativeLongitudinal.selected && resetControl.lastSteerOutput == 0.0);

  source = snapshot();
  source.set_carla_frame_id(frame + 1);
  source.mutable_scene()->set_version(frame + 1);
  source.set_sim_time_sec(source.sim_time_sec() + source.cycle_time());
  assert(adaptInput(source, {frame + 1, measured.YawRate, measured.SteerAngle}, history, typed, error));
  host.run(typed, output);
  assert(output.systemActive && output.report.errorCode == 0 && output.report.recoveryId == 1);
  assert(host.getState().activeTaskId == static_cast<apa::Integer>(source.task_id()));

  source.set_parking_enabled(false);
  source.mutable_safety_state()->set_state("braking");
  source.mutable_safety_state()->set_reason("safety_fault");
  source.mutable_safety_state()->set_event_id(2);
  assert(!adaptInput(source, {frame + 1, measured.YawRate, measured.SteerAngle}, history, typed, error));
  assert(error == "bridge_safety_stop");
  host.run(typed, output);
  assert(output.report.systemState == 6 && output.report.errorCode != 0);

  source.mutable_safety_state()->set_reason("cancelled");
  source.mutable_safety_state()->set_state("unconfirmed");
  assert(!adaptInput(source, {frame + 1, measured.YawRate, measured.SteerAngle}, history, typed, error));
  assert(error == "bridge_safety_stop");
}

void forwardsRequestedRadiusAndHybridFusionFlag() {
  auto source = snapshot();
  source.set_r_min(6.25);
  source.set_need_hybrid_algorithm_fusion(true);
  Host::Input typed;
  StandstillHistory history;
  std::string error;
  assert(adaptInput(source, measured, history, typed, error));
  assert(typed.task.minTurningRadius == 6.25 && typed.task.needHybridFusion);
}

} // namespace

int main() {
  projectsWorldCoordinatesAndNativeFeedback();
  preservesEmptyLiveSceneAndRecoveryStop();
  measuresGeneralDwellWithoutARecoveryStop();
  copiesTheLastEntryAtEachSceneCapacity();
  rejectsWithoutKeepingAnEarlierValidSnapshot();
  acceptsValidCancellationWithoutAPlanRequest();
  forwardsRequestedRadiusAndHybridFusionFlag();
}
