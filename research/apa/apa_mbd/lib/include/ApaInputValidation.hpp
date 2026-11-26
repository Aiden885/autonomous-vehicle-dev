#pragma once

#include "ApaTypes.hpp"

namespace apa::input_detail {

/** @brief Checks the slot fields shared with 1112 ValidateApaRequest. */
Boolean validSlotGeometry(const ParkingTaskData& task);

/** @brief Checks the footprint and velocity subset of 1112 ValidateApaFeedback. */
Boolean validLiveObstacle(const EnvironmentObstacleData::LiveObstacle& obstacle);

/** @brief Checks a declared live snapshot without inventing a feedback frame ID. */
Boolean validLiveScene(const EnvironmentObstacleData::LiveScene& scene);

/** @brief Reject a malformed or mixed-frame 1112 sample before dispatch. */
Boolean validNativeFrame(const VehicleFeedbackData& feedback,
    const EnvironmentObstacleData::LiveScene& scene);

/** @brief Checks virtual line coordinates bounded by the schema capacity. */
Boolean validVirtualLines(const EnvironmentObstacleData& scene);

} // namespace apa::input_detail
