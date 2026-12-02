#pragma once

#include "ApaRuntimeHost.hpp"

// Same clear slot used by the 1112 wire-level regression.
inline apa::runtime::ApaRuntimeHost::Input clearSlot() {
  apa::runtime::ApaRuntimeHost::Input in{};
  in.feedback.valid = true;
  in.feedback.timestamp = 100.0;
  in.feedback.gear = 1;
  in.feedback.standstill = true;
  in.feedback.standstillDuration = 0.5;
  in.task.taskValid = true;
  in.task.taskId = 1001;
  in.task.targetX = 5.0;
  in.task.slotLength = 7.0;
  in.task.slotWidth = 4.0;
  in.task.slotEntranceEdge = 1;
  in.task.slotPoint1X = in.task.slotPoint2X = 3.0;
  in.task.slotPoint3X = in.task.slotPoint4X = 10.0;
  in.task.slotPoint1Y = in.task.slotPoint4Y = -2.0;
  in.task.slotPoint2Y = in.task.slotPoint3Y = 2.0;
  in.environment.environmentValid = true;
  return in;
}
