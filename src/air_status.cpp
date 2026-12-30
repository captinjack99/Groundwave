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
    if (held_ && success) {
        reset();
        return true;
    }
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
    held_ = false;
    hold_left_ = 0.0;
}

void AirStatusRule::lock() {
    if (!held_) reset();
    else sum_ = 0.0;
}

void AirStatusRule::lockLost() {
    if (!too_weak_) {
        reset();
        return;
    }
    sum_ = 0.0;
    held_ = true;
    hold_left_ = kAirStatusHoldSeconds;
}

void AirStatusRule::unlocked(double seconds) {
    if (!held_) return;
    hold_left_ -= seconds;
    if (hold_left_ <= 0.0) reset();
}

// The codewords of the last `seconds`; false when less than that was heard.
bool AirStereoRule::over(double seconds, uint64_t& tried, uint64_t& decoded) const {
    double sum = 0.0;
    tried = decoded = 0;
    for (size_t i = 0; i < n_; ++i) {
        const Heard& h = heard_[(at_ + kHeld - 1 - i) % kHeld];
        sum += h.seconds;
        tried += h.tried;
        decoded += h.decoded;
        if (sum >= seconds) return true;
    }
    return false;
}

bool AirStereoRule::feed(double seconds, const AirStreamFrameReport& weak) {
    heard_[at_] = {seconds, weak.decoded + weak.failed, weak.decoded};
    at_ = (at_ + 1) % kHeld;
    n_ = std::min(n_ + 1, kHeld);
    uint64_t tried = 0, decoded = 0;
    if (!over(too_weak_ ? kAirStereoClearSeconds : kAirStereoShowSeconds, tried, decoded) || tried == 0) return false;
    if (too_weak_ ? 10 * decoded < 9 * tried : 2 * decoded >= tried) return false;
    too_weak_ = !too_weak_;
    return true;
}

void AirStereoRule::reset() {
    n_ = at_ = 0;
    too_weak_ = false;
}

} // namespace gw
