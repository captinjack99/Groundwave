/**
 * @file air_status.cpp
 * @brief The "too weak" rule (air_status.hpp).
 */
#include "air_status.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gw {

AirPayloadResult airPayloadResult(const AirStreamFrameReport& report) {
    if (report.decoded > 0) return AirPayloadResult::Success;
    if (report.failed > 0) return AirPayloadResult::Failure;
    return AirPayloadResult::Skipped;
}

AirStatusRule::AirStatusRule(double frame_seconds)
    : weight_(std::min(1.0, frame_seconds / kAirStatusFullWeightSeconds)) {
    if (!(frame_seconds > 0.0))
        throw std::invalid_argument("AirStatusRule: the frame duration must be more than 0 s");
}

bool AirStatusRule::feed(AirPayloadResult result) {
    if (result == AirPayloadResult::Skipped) return false;
    const bool success = result == AirPayloadResult::Success;
    // The steps: logarithms of the ratio of the two decoding shares each sum
    // tells apart (0.35 against 0.05 while the mode is shown, 0.60 against 0.25
    // while "too weak" is shown).
    const double step = too_weak_ ? std::log(success ? 0.60 / 0.25 : 0.40 / 0.75)
                                  : std::log(success ? 0.05 / 0.35 : 0.95 / 0.65);
    sum_ = std::max(0.0, sum_ + weight_ * step);
    if (sum_ < kAirStatusThreshold) return false;
    too_weak_ = !too_weak_;
    sum_ = 0.0;
    return true;
}

void AirStatusRule::reset() {
    sum_ = 0.0;
    too_weak_ = false;
}

} // namespace gw
