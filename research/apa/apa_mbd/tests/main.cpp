#include <iostream>
#include <cassert>
#include "fixture.hpp"

int main() {
  std::cout << "========================================" << std::endl;
  std::cout << "[TEST] Starting APA MBD System Integration Test..." << std::endl;

  apa::ApaSystem apaSys;

  auto input = clearSlot();

  apa::ApaSystemTraits::Output output{};

  // Cycle 1: 触发输入契约校验，任务决策进入规划阶段并完成路径求解
  apaSys.run(input, output);
  std::cout << "[Cycle 1 - Planning] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal << std::endl;
  assert(output.report.systemState == 1); // 规划求解阶段
  assert(output.actuatorCmd.throttlePedal == 0.0); // 规划期间车辆保持制动停稳

  // Cycle 2: 下一时间步，状态机确认车辆静止并正式接纳路径，平滑迁移至控制阶段
  input.feedback.timestamp = 100.05;
  apaSys.run(input, output);
  std::cout << "[Cycle 2 - Controlling] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal
            << ", SteerAngle: " << output.actuatorCmd.targetSteerWheelAngle << std::endl;
  assert(output.report.systemState == 2); // 控制执行阶段
  assert(output.report.errorCode == 0);
  assert(output.actuatorCmd.actuatorValid == true);
  assert(output.actuatorCmd.throttlePedal > 0.0);

  // Cycle 3: 测试输入校验失败时的系统级 Fail-Safe 紧急制动机制
  input.feedback.timestamp = 100.10;
  input.feedback.valid = false; // 模拟传感器断链或时钟跳跃异常
  apaSys.run(input, output);
  std::cout << "[Cycle 3 - FailSafe] System State: " << output.report.systemState
            << ", ErrorCode: " << output.report.errorCode
            << ", Throttle: " << output.actuatorCmd.throttlePedal
            << ", Brake: " << output.actuatorCmd.brakePedal
            << ", Handbrake: " << output.actuatorCmd.handbrake << std::endl;
  assert(output.report.systemState == 6); // 故障状态
  assert(output.report.errorCode == 1);   // 底盘反馈失效
  assert(output.actuatorCmd.throttlePedal == 0.0); // 油门必须清零
  assert(output.actuatorCmd.brakePedal == 1.0);
  assert(output.report.actuator.brakePedal == 1.0);
  assert(output.report.actuator.throttlePedal == 0.0);

  std::cout << "[TEST] All APA MBD components & Fail-Safe mechanisms verified successfully!" << std::endl;
  std::cout << "========================================" << std::endl;
  return 0;
}
