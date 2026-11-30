/**
 * @file device_rate_test.cpp
 * @brief The automatic device rate: resolveAutomaticDeviceRate() on lists of
 *        native rates (no device needed) and HWAudioDevice::resolveDeviceRate()
 *        on a device that was never initialised.
 */
#include "hw_audio.hpp"

#include <cstdio>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL: %s\n", what);
    }
}

using Rates = std::vector<uint32_t>;

} // namespace

int main() {
    std::printf("=== Automatic device rate ===\n");

    {
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(
            {44100, 48000, 96000, 192000}, {48000, 96000, 192000, 384000});
        check(c.rate == 192000 && c.message.empty(), "highest common rate of two lists");
    }
    {
        // Order and duplicates do not matter.
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(
            {192000, 48000, 48000, 96000}, {96000, 192000, 96000, 48000});
        check(c.rate == 192000 && c.message.empty(), "unsorted lists with duplicates");
    }
    {
        // The playback device runs higher than the capture device: the lower
        // top rate wins.
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(
            {48000, 96000, 192000, 384000}, {44100, 48000});
        check(c.rate == 48000, "capture device limits the rate");
    }
    {
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate({48000}, {48000});
        check(c.rate == 48000 && c.message.empty(), "single shared rate");
    }
    {
        // No shared rate: the higher top rate wins and the other direction is
        // named as resampled, both ways round.
        const gw::DeviceRateChoice a = gw::resolveAutomaticDeviceRate({48000}, {192000});
        check(a.rate == 192000 && a.message.empty(), "48000 against 192000 opens at 192000");
        check(a.playback_resampled_from == 48000 && a.capture_resampled_from == 0,
              "the playback side is the resampled one");
        check(a.resample_notice.find("playback") != std::string::npos &&
              a.resample_notice.find("48000 Hz and 192000 Hz") != std::string::npos,
              "the notice names the playback device and both rates");
        const gw::DeviceRateChoice b = gw::resolveAutomaticDeviceRate({192000}, {48000});
        check(b.rate == 192000 && b.message.empty(), "192000 against 48000 opens at 192000");
        check(b.capture_resampled_from == 48000 && b.playback_resampled_from == 0,
              "the capture side is the resampled one");
        check(b.resample_notice.find("capture") != std::string::npos &&
              b.resample_notice.find("48000 Hz and 192000 Hz") != std::string::npos,
              "the notice names the capture device and both rates");
        // Several rates each, none shared: the highest of all wins, the other
        // side is resampled from its own highest.
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(
            {44100, 88200}, {48000, 96000});
        check(c.rate == 96000 && c.playback_resampled_from == 88200 &&
              c.capture_resampled_from == 0, "several rates each, none shared");
        // A shared rate means nothing is resampled.
        const gw::DeviceRateChoice d = gw::resolveAutomaticDeviceRate(
            {48000, 96000}, {44100, 96000, 192000});
        check(d.rate == 96000 && d.playback_resampled_from == 0 &&
              d.capture_resampled_from == 0 && d.resample_notice.empty(),
              "a shared rate is not resampled even when a side lists higher");
        const gw::DeviceRateChoice e = gw::resolveAutomaticDeviceRate({48000}, {48000});
        check(e.resample_notice.empty(), "a common rate has no resampling notice");
    }
    {
        // A direction that reported nothing does not limit the other.
        const gw::DeviceRateChoice a = gw::resolveAutomaticDeviceRate(
            {}, {44100, 48000, 96000});
        check(a.rate == 96000 && a.message.empty() && a.resample_notice.empty(),
              "empty playback list: capture decides");
        const gw::DeviceRateChoice b = gw::resolveAutomaticDeviceRate(
            {48000, 192000}, {});
        check(b.rate == 192000 && b.message.empty() && b.resample_notice.empty(),
              "empty capture list: playback decides");
    }
    {
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate({}, {});
        check(c.rate == 0 && c.message.find("pick a rate by hand") != std::string::npos,
              "both lists empty is refused with a sentence");
    }
    {
        // A zero entry is not a rate.
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate({0}, {0});
        check(c.rate == 0 && !c.message.empty(), "a list of zeros is refused with a sentence");
        const gw::DeviceRateChoice d = gw::resolveAutomaticDeviceRate({0, 96000}, {0, 96000});
        check(d.rate == 96000, "a zero entry beside a real rate is ignored");
        const gw::DeviceRateChoice e = gw::resolveAutomaticDeviceRate({0}, {48000});
        check(e.rate == 48000 && e.resample_notice.empty(),
              "a list of zeros does not limit the other side");
    }
    {
        // The device object: never initialised, it lists nothing and says why.
        gw::HWAudioDevice dev;
        gw::HWAudioConfig sel;
        const gw::DeviceRateChoice c = dev.resolveDeviceRate(sel);
        check(c.rate == 0 && !c.message.empty(),
              "a device that was not initialised gives no rate and a sentence");
        Rates pb{1}, cap{2};
        check(!dev.nativeRates(sel, pb, cap) && pb.empty() && cap.empty(),
              "nativeRates on an uninitialised device is false and clears both lists");
    }

    std::printf("\n--- device_rate_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
