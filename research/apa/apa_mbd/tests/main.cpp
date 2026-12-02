#include <cassert>
#include <chrono>
#include <iostream>
#include "fixture.hpp"

int main() {
  std::cout << "========================================" << std::endl;
  std::cout << "[TEST] Starting APA MBD Runtime & System Integration Test..." << std::endl;

  apa::runtime::ApaRuntimeHost apaHost;
  auto input = clearSlot();
  apa::runtime::ApaRuntimeHost::Output output{};

  // Cycle 1: 外部校验与编排触发决策进入规划阶段并完成同步路径求解
  apaHost.run(input, output);
  std::cout << "[Cycle 1 - Planning] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal << std::endl;
  assert(output.report.systemState == 1);
  assert(output.actuatorCmd.throttlePedal == 0.0);

  // Cycle 2: 下一时间步，状态机确认车辆静止并接纳路径，迁移至控制阶段
  input.feedback.timestamp = 100.05;
  apaHost.run(input, output);
  std::cout << "[Cycle 2 - Controlling] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal
            << ", SteerAngle: " << output.actuatorCmd.targetSteerWheelAngle << std::endl;
  assert(output.report.systemState == 2);
  assert(output.report.errorCode == 0);
  assert(output.actuatorCmd.actuatorValid == true);
  assert(output.actuatorCmd.throttlePedal > 0.0);

  // Cycle 3: 输入校验失败时的宿主 Fail-Safe 紧急制动机制
  input.feedback.timestamp = 100.10;
  input.feedback.valid = false;
  apaHost.run(input, output);
  std::cout << "[Cycle 3 - FailSafe] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal
            << ", Handbrake: " << output.actuatorCmd.handbrake << std::endl;
  assert(output.report.systemState == 6);
  assert(output.report.errorCode == 1);
  assert(output.actuatorCmd.throttlePedal == 0.0);
  assert(output.actuatorCmd.brakePedal == 1.0);
  assert(output.report.actuator.brakePedal == 1.0);
  assert(output.report.actuator.throttlePedal == 0.0);

  // 直接验证纯 MBD 顶层组件 ApaSystem 的同步/异步快路径与路径接纳跟踪
  const auto slot = clearSlot();
  apa::ApaSystem syncSys;
  apa::ApaSystem::Input sysIn{};
  sysIn.feedback = slot.feedback;
  sysIn.task = slot.task;
  sysIn.environment = slot.environment;
  sysIn.enableSyncPlanning = true;
  apa::ApaSystem::Output sysOut{};
  syncSys.run(sysIn, sysOut);
  assert(sysOut.allowPlanning);
  assert(sysOut.planningSuccess);
  assert(sysOut.planningErrorCode == 0);
  assert(sysOut.decisionContext.apaState == 1);
  assert(sysOut.actuatorCmd.throttlePedal == 0.0);

  apa::ApaSystem asyncSys;
  sysIn.enableSyncPlanning = false;
  const auto t0 = std::chrono::steady_clock::now();
  asyncSys.run(sysIn, sysOut);
  const auto asyncMs = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  assert(asyncMs < 5.0);
  assert(sysOut.allowPlanning);
  assert(!sysOut.planningSuccess);
  assert(sysOut.planningErrorCode == 0);

  sysIn.feedback.timestamp += 0.05;
  sysIn.pathReceived = true;
  sysIn.plannedPath.planOk = true;
  sysIn.plannedPath.segmentCount = 1;
  sysIn.plannedPath.totalLength = 5.0;
  sysIn.plannedPath.pointCount = 3;
  sysIn.plannedPath.pointX = {0.0, 2.5, 5.0};
  sysIn.plannedPath.pointY = {0.0, 0.0, 0.0};
  sysIn.plannedPath.pointYaw = {0.0, 0.0, 0.0};
  sysIn.plannedPath.gear = {1, 1, 1};
  sysIn.plannedPath.targetSpeed = {0.4, 0.4, 0.0};
  asyncSys.run(sysIn, sysOut);
  assert(sysOut.decisionContext.apaState == 2);
  assert(sysOut.controlErrorCode == 0);
  assert(sysOut.actuatorCmd.actuatorValid);
  assert(sysOut.actuatorCmd.throttlePedal > 0.0);

  std::cout << "[TEST] All APA MBD & Runtime components verified successfully!" << std::endl;
  std::cout << "========================================" << std::endl;
  return 0;
}
