#pragma once

#include "ApaTypes.hpp"
#include <array>
#include <cstdint>

namespace apa {

/** @brief Target-frame geometry with the original world-frame feedback for execution. */
struct NativeParkingRequest {
  Real startX = 0.0;
  Real startY = 0.0;
  Real startYaw = 0.0;
  Real minRadius = 0.0;
  Integer parkingAction = 0;
  Integer slotKind = 0;
  Integer entranceEdge = 0;
  Real corner1X = 0.0;
  Real corner1Y = 0.0;
  Real corner2X = 0.0;
  Real corner2Y = 0.0;
  Real corner3X = 0.0;
  Real corner3Y = 0.0;
  Real corner4X = 0.0;
  Real corner4Y = 0.0;
  Integer lineCount = 0;
  Integer pointCount = 0;
  std::array<Real, 64> lineStartX{};
  std::array<Real, 64> lineStartY{};
  std::array<Real, 64> lineEndX{};
  std::array<Real, 64> lineEndY{};
  std::array<Real, 128> pointX{};
  std::array<Real, 128> pointY{};
  VehicleFeedbackData worldFeedback{};
};

/** @brief Signed outgoing intervals and poses as produced by 1112. */
struct NativeParkingSamples {
  Integer count = 0;
  std::array<Real, 100> x{};
  std::array<Real, 100> y{};
  std::array<Real, 100> yaw{};
  std::array<Real, 100> odo{};
};

/** @brief Native branch output and status. */
struct NativeParkingPrelude {
  Boolean valid = false;
  Integer slotKind = 0;
  Integer entranceEdge = 0;
  Integer parkingSide = 0;
  Real startX = 0.0;
  Real startY = 0.0;
  Real startYaw = 0.0;
  Real targetYaw = 0.0;
  Real entranceX = 0.0;
  Real entranceY = 0.0;
  Real minRadius = 0.0;
  std::uint64_t requestFingerprint = 0;
};

struct NativeParkingResult {
  NativeParkingSamples path{};
  NativeParkingPrelude resolved{};
  Integer source = 0;
  Integer plannerCase = 0;
  Integer geometryFault = 0;
  Integer nativeFault = 0;
  Integer searchFault = 0;
  Boolean searchAttempted = false;
  Boolean invalidSlot = false;
  Boolean collision = false;
  Integer gateFault = 0;
};

} // namespace apa
