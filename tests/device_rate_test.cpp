/**
 * @file device_rate_test.cpp
 * @brief The automatic device rate: resolveAutomaticDeviceRate() on lists of
 *        native rates (no device needed) and HWAudioDevice::resolveDeviceRate()
 *        on a device that was never initialized.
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
        // Rates outside the supported list (44100, 88200, 176400): the lowest
        // supported rate at or above, both directions resampled, a notice
        // with both figures. The supported list is 48000, 96000, 192000, ...
        struct Row { uint32_t dev; uint32_t want; };
        const Row rows[] = { {44100, 48000}, {88200, 96000}, {176400, 192000} };
        for (const Row& row : rows) {
            const gw::DeviceRateChoice c =
                gw::resolveAutomaticDeviceRate({row.dev}, {row.dev});
            check(c.rate == row.want && c.message.empty(),
                  "an unsupported device rate lifts to the next supported rate");
            check(c.playback_resampled_from == row.dev &&
                  c.capture_resampled_from == row.dev,
                  "both directions are named as resampled from the device rate");
            const std::string both = std::to_string(row.dev) + " Hz and " +
                                     std::to_string(row.want) + " Hz";
            check(c.resample_notice.find("playback between " + both) != std::string::npos &&
                  c.resample_notice.find("capture between " + both) != std::string::npos,
                  "the notice carries both figures for each direction");
            check(gw::isSupportedSampleRate(c.rate),
                  "the chosen rate is one the program supports");
        }
        // Whatever the lists, a non-zero choice is a supported rate.
        const Rates lists[] = { {44100}, {44100, 88200}, {88200, 176400},
                                {22050, 32000}, {44100, 48000}, {44100, 96000},
                                {176400, 384000}, {8000} };
        for (const Rates& a : lists) {
            for (const Rates& b : lists) {
                const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(a, b);
                check(c.rate != 0 && gw::isSupportedSampleRate(c.rate),
                      "every pair of lists resolves to a supported rate");
            }
        }
        // A supported rate wins over a higher unsupported one both list.
        const gw::DeviceRateChoice m = gw::resolveAutomaticDeviceRate(
            {44100, 48000, 88200}, {44100, 48000, 88200});
        check(m.rate == 48000 && m.resample_notice.empty(),
              "a common supported rate beats a higher common unsupported one");
        // Mixed: one device lists a supported rate, the other only 44100.
        const gw::DeviceRateChoice x = gw::resolveAutomaticDeviceRate({44100, 48000}, {44100});
        check(x.rate == 48000 && x.playback_resampled_from == 0 &&
              x.capture_resampled_from == 44100 &&
              x.resample_notice.find("capture between 44100 Hz and 48000 Hz") !=
                  std::string::npos,
              "mixed lists: only the direction without the rate is resampled");
        const gw::DeviceRateChoice y = gw::resolveAutomaticDeviceRate({44100}, {88200, 96000});
        check(y.rate == 96000 && y.playback_resampled_from == 44100 &&
              y.capture_resampled_from == 0, "unsupported against a supported top");
        const gw::DeviceRateChoice z = gw::resolveAutomaticDeviceRate({}, {44100});
        check(z.rate == 48000 && z.playback_resampled_from == 0 &&
              z.capture_resampled_from == 44100,
              "an empty direction does not limit an unsupported other one");
        // Above every supported rate: the highest supported one.
        const gw::DeviceRateChoice h = gw::resolveAutomaticDeviceRate({1536000}, {1536000});
        check(h.rate == 768000 && h.playback_resampled_from == 1536000,
              "devices above every supported rate open at the highest supported one");
    }
    {
        // The next choice below a rate that would not open.
        const Rates top{48000, 96000, 192000};
        const gw::DeviceRateChoice a = gw::resolveAutomaticDeviceRate(top, top, 192000);
        check(a.rate == 96000, "below 192000 the next rate is 96000");
        const gw::DeviceRateChoice b = gw::resolveAutomaticDeviceRate(top, top, 96000);
        check(b.rate == 48000, "below 96000 the next rate is 48000");
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(top, top, 48000);
        check(c.rate == 0 && !c.message.empty(),
              "nothing below the lowest listed rate: refused with a sentence");
        const gw::DeviceRateChoice d = gw::resolveAutomaticDeviceRate({44100}, {44100}, 48000);
        check(d.rate == 0 && !d.message.empty(),
              "the unsupported-device case has nothing below 48000 either");
        const gw::DeviceRateChoice e = gw::resolveAutomaticDeviceRate({44100}, {44100}, 96000);
        check(e.rate == 48000, "below 96000 a 44100 device is lifted to 48000");
    }
    {
        // A read-back is quiet only for the resampling that was announced.
        const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate({48000}, {192000});
        gw::HWAudioRates r;
        r.requested = 192000; r.playback = 48000; r.capture = 192000;
        check(gw::checkDeviceRates(r, 10000, 6000).verdict == gw::RateVerdict::Resampled,
              "the read-back without a prediction reports the resampling");
        check(gw::checkDeviceRates(r, 10000, 6000, c).verdict == gw::RateVerdict::Ok,
              "the announced resampling is quiet");
        r.capture = 96000;   // the other direction now also differs
        const gw::RateCheck loud = gw::checkDeviceRates(r, 10000, 6000, c);
        check(loud.verdict == gw::RateVerdict::Resampled &&
              loud.message.find("capture") != std::string::npos &&
              loud.message.find("playback") == std::string::npos,
              "an unannounced resampled direction is still reported");
        r.capture = 192000; r.playback = 44100;   // not the announced rate
        const gw::RateCheck other = gw::checkDeviceRates(r, 10000, 6000, c);
        check(other.verdict == gw::RateVerdict::Resampled &&
              other.message.find("playback") != std::string::npos,
              "the announced direction at another rate is reported");
        r.playback = 8000;   // the band no longer fits: a refusal is never quiet
        check(gw::checkDeviceRates(r, 10000, 6000, c).verdict == gw::RateVerdict::Refuse,
              "a refusal is not silenced by a prediction");
    }
    {
        // The device object: never initialized, it lists nothing and says why.
        gw::HWAudioDevice dev;
        gw::HWAudioConfig sel;
        const gw::DeviceRateChoice c = dev.resolveDeviceRate(sel);
        check(c.rate == 0 && !c.message.empty(),
              "a device that was not initialized gives no rate and a sentence");
        Rates pb{1}, cap{2};
        check(!dev.nativeRates(sel, pb, cap) && pb.empty() && cap.empty(),
              "nativeRates on an uninitialized device is false and clears both lists");
    }

    // ---- caps rule: exclusive branch, shared branch, notices ----
    {
        // This machine's lists from the driver probe (no stream opened).
        const uint32_t s16s24 = gw::formatBit(gw::DeviceSampleFormat::S16) |
                                gw::formatBit(gw::DeviceSampleFormat::S24);
        const uint32_t cable_rates[] = {11025, 12000, 16000, 22050, 24000, 32000, 44100,
                                        48000, 88200, 96000, 176400, 192000};
        gw::DeviceDirectionCaps cable;
        cable.queried = true; cable.exclusive_capable = true;
        for (uint32_t r : cable_rates)
            for (uint16_t ch : {uint16_t(1), uint16_t(2)})
                cable.exclusive.push_back({r, ch, s16s24});
        cable.mix_rate = 192000; cable.mix_channels = 2; cable.device_channels = 2;
        cable.shared_rates = {192000};
        gw::DeviceCaps pair;
        pair.playback = cable; pair.capture = cable;

        for (uint16_t pbc : {uint16_t(0), uint16_t(1), uint16_t(2)}) {
            for (uint16_t cpc : {uint16_t(0), uint16_t(1), uint16_t(2)}) {
                const gw::DeviceRateChoice c = gw::resolveAutomaticDeviceRate(pair, pbc, cpc);
                check(c.rate == 192000 && c.policy == gw::DeviceStreamPolicy::ExclusiveThenShared &&
                      c.message.empty() && c.shared_notice.empty() && c.resample_notice.empty() &&
                      c.playback_resampled_from == 0 && c.capture_resampled_from == 0,
                      "cable pair: 192000 exclusive for any channel count, no notice");
            }
        }
        const gw::DeviceRateChoice b1 = gw::resolveAutomaticDeviceRate(pair, 2, 2, 192000);
        check(b1.rate == 96000 && b1.policy == gw::DeviceStreamPolicy::ExclusiveThenShared,
              "cable pair below 192000: 96000 exclusive");
        const gw::DeviceRateChoice b2 = gw::resolveAutomaticDeviceRate(pair, 2, 2, 48000);
        check(b2.rate == 0 && !b2.message.empty() &&
              b2.message.find("no sample rate below 48000 Hz") != std::string::npos,
              "cable pair below 48000: rate 0 and the usual sentence");
        check(gw::exclusiveRatesFor(cable, 1).size() == 12 &&
              gw::exclusiveRatesFor(cable, 0).size() == 12 &&
              gw::exclusiveRatesFor(cable, 8).empty(),
              "exclusiveRatesFor: sorted unique, channel count filters");

        // Realtek speakers (2 ch only) and microphone (2 ch only), mix 48000.
        gw::DeviceDirectionCaps spk, mic;
        spk.queried = true; spk.exclusive_capable = true;
        for (uint32_t r : {44100u, 48000u, 96000u, 192000u}) spk.exclusive.push_back({r, 2, s16s24});
        spk.mix_rate = 48000; spk.mix_channels = 2; spk.device_channels = 2; spk.shared_rates = {48000};
        mic.queried = true; mic.exclusive_capable = true;
        for (uint32_t r : {44100u, 48000u})
            mic.exclusive.push_back({r, 2, gw::formatBit(gw::DeviceSampleFormat::S16)});
        mic.mix_rate = 48000; mic.mix_channels = 2; mic.device_channels = 2; mic.shared_rates = {48000};
        gw::DeviceCaps rt;
        rt.playback = spk; rt.capture = mic;
        const gw::DeviceRateChoice r0 = gw::resolveAutomaticDeviceRate(rt, 0, 0);
        check(r0.rate == 48000 && r0.policy == gw::DeviceStreamPolicy::ExclusiveThenShared &&
              r0.shared_notice.empty() && r0.resample_notice.empty(),
              "Realtek pair, mono path: 48000 exclusive (44100 is not a program rate)");
        const gw::DeviceRateChoice r1 = gw::resolveAutomaticDeviceRate(rt, 1, 0);
        // Old value: rate 48000 with a shared notice. A shared open takes the
        // device's mix channel count only (2 here), so a one-channel
        // whole-frame request cannot open shared; the rule now says so
        // instead of choosing a rate the open then refuses.
        check(r1.rate == 0 && r1.policy == gw::DeviceStreamPolicy::SharedOnly &&
              r1.message.find("playback device runs with 2 channels") != std::string::npos &&
              r1.message.find("1 requested") != std::string::npos,
              "Realtek pair, one playback channel: shared branch refused (mix has 2 channels), sentence says why");
        // The same pair with a channel count equal to the mix count that no exclusive rate
        // is common to: shared branch with a rate and the notice.
        gw::DeviceDirectionCaps spk4 = spk;
        spk4.exclusive.clear();
        for (uint32_t r : {96000u}) spk4.exclusive.push_back({r, 2, s16s24});
        gw::DeviceDirectionCaps mic4 = mic;
        mic4.exclusive.clear();
        mic4.exclusive.push_back({44100, 2, gw::formatBit(gw::DeviceSampleFormat::S16)});
        gw::DeviceCaps nocommon;
        nocommon.playback = spk4; nocommon.capture = mic4;
        const gw::DeviceRateChoice n1 = gw::resolveAutomaticDeviceRate(nocommon, 2, 2);
        check(n1.rate == 48000 && n1.policy == gw::DeviceStreamPolicy::SharedOnly &&
              n1.shared_notice.rfind("No sample rate the program runs at", 0) == 0 &&
              n1.shared_notice.find("at 48000 Hz") != std::string::npos &&
              n1.shared_notice.find("not passed bit for bit") != std::string::npos,
              "no common exclusive rate, channels equal the mix: shared branch, 48000, notice set");
        const gw::DeviceRateChoice n2 = gw::resolveAutomaticDeviceRate(nocommon, 2, 4);
        check(n2.rate == 0 && n2.message.find("capture device runs with 2 channels") != std::string::npos &&
              n2.message.find("4 requested") != std::string::npos,
              "no common exclusive rate, 4 capture channels on a 2 channel mix: rate 0, capture named");
        const gw::DeviceRateChoice n3 = gw::resolveAutomaticDeviceRate(nocommon, 0, 0);
        check(n3.rate == 48000 && n3.policy == gw::DeviceStreamPolicy::SharedOnly,
              "the mono start() path (0 channels) is not refused by the mix channel count");

        // Exclusive control turned off or refused: not a rate problem.
        gw::DeviceDirectionCaps spk_off = spk;
        spk_off.exclusive.clear();
        spk_off.exclusive_refused = true;
        spk_off.error = "refused";
        gw::DeviceCaps off_both;
        off_both.playback = spk_off; off_both.capture = spk_off;
        const gw::DeviceRateChoice o1 = gw::resolveAutomaticDeviceRate(off_both, 2, 2);
        check(o1.rate == 48000 && o1.policy == gw::DeviceStreamPolicy::SharedOnly &&
              o1.shared_notice.find("does not allow exclusive control") != std::string::npos &&
              o1.shared_notice.find("rates") == std::string::npos &&
              o1.shared_notice.find("No sample rate") == std::string::npos,
              "exclusive control off on both: shared at the mix rate, the notice says control is off, not that rates differ");
        gw::DeviceCaps off_pb;
        off_pb.playback = spk_off; off_pb.capture = spk;
        const gw::DeviceRateChoice o2 = gw::resolveAutomaticDeviceRate(off_pb, 2, 2);
        check(o2.rate == 192000 && o2.policy == gw::DeviceStreamPolicy::ExclusiveThenShared,
              "playback refused, capture exclusive: the exclusive branch runs on capture alone, playback falls back at open");
        const gw::DeviceRateChoice r2 = gw::resolveAutomaticDeviceRate(rt, 2, 2);
        check(r2.rate == 48000 && r2.policy == gw::DeviceStreamPolicy::ExclusiveThenShared,
              "Realtek pair, 2 and 2 channels: 48000 exclusive");

        // 44.1 kHz family only, in both modes.
        gw::DeviceDirectionCaps fam;
        fam.queried = true; fam.exclusive_capable = true;
        fam.exclusive.push_back({44100, 2, s16s24});
        fam.exclusive.push_back({88200, 2, s16s24});
        fam.mix_rate = 44100; fam.mix_channels = 2; fam.device_channels = 2; fam.shared_rates = {44100};
        gw::DeviceCaps f44;
        f44.playback = fam; f44.capture = fam;
        const gw::DeviceRateChoice f = gw::resolveAutomaticDeviceRate(f44, 0, 0);
        check(f.rate == 48000 && f.policy == gw::DeviceStreamPolicy::SharedOnly &&
              f.playback_resampled_from == 44100 && f.capture_resampled_from == 44100 &&
              !f.shared_notice.empty() && !f.resample_notice.empty() &&
              f.shared_notice.find(f.resample_notice) != std::string::npos,
              "44.1 kHz-only pair: 48000 shared, both resampled from 44100, both notices set");

        // A direction that was not queried does not limit; neither queried: rate 0.
        gw::DeviceCaps half;
        half.playback = cable;
        const gw::DeviceRateChoice h = gw::resolveAutomaticDeviceRate(half, 2, 2);
        check(h.rate == 192000 && h.policy == gw::DeviceStreamPolicy::ExclusiveThenShared,
              "an unqueried capture direction does not limit");
        gw::DeviceCaps half2;
        half2.capture = cable;
        check(gw::resolveAutomaticDeviceRate(half2, 2, 2).rate == 192000,
              "an unqueried playback direction does not limit");
        const gw::DeviceRateChoice none = gw::resolveAutomaticDeviceRate(gw::DeviceCaps{}, 0, 0);
        check(none.rate == 0 && none.message.find("pick a rate by hand") != std::string::npos &&
              none.shared_notice.empty(), "neither direction queried: rate 0 and a sentence");

        // Exclusive directions whose lists are empty fall to the shared branch.
        gw::DeviceDirectionCaps nox = cable;
        nox.exclusive.clear();
        gw::DeviceCaps nopair;
        nopair.playback = nox; nopair.capture = nox;
        const gw::DeviceRateChoice nx = gw::resolveAutomaticDeviceRate(nopair, 2, 2);
        check(nx.rate == 192000 && nx.policy == gw::DeviceStreamPolicy::SharedOnly &&
              !nx.shared_notice.empty(),
              "no exclusive rates at all: shared at the mix rate, notice set");
    }
    {
        // exclusive_capable = false reproduces the shared rule on the lists, no notice.
        const std::vector<Rates> lists = { {48000, 96000}, {44100}, {44100, 48000, 88200},
                                           {192000}, {}, {8000}, {176400, 384000} };
        bool same = true;
        for (const Rates& a : lists) {
            for (const Rates& b : lists) {
                const gw::DeviceRateChoice x = gw::resolveAutomaticDeviceRate(
                    gw::capsFromRateLists(a, b, false), 0, 0);
                const gw::DeviceRateChoice y = gw::resolveSharedDeviceRate(a, b);
                if (x.rate != y.rate || x.message != y.message ||
                    x.playback_resampled_from != y.playback_resampled_from ||
                    x.capture_resampled_from != y.capture_resampled_from ||
                    x.resample_notice != y.resample_notice || !x.shared_notice.empty() ||
                    x.policy != gw::DeviceStreamPolicy::SharedOnly) same = false;
            }
        }
        check(same, "exclusive_capable false: today's results, empty shared_notice, SharedOnly");
        const gw::DeviceRateChoice b = gw::resolveAutomaticDeviceRate(
            gw::capsFromRateLists({48000, 96000}, {96000}, false), 0, 0, 96000);
        check(b.rate == 48000 && b.policy == gw::DeviceStreamPolicy::SharedOnly,
              "exclusive_capable false honors below");
        // capsFromRateLists itself.
        const gw::DeviceCaps c = gw::capsFromRateLists({96000, 48000, 48000}, {}, true);
        check(c.playback.queried && !c.capture.queried && c.playback.exclusive_capable &&
              c.playback.mix_rate == 96000 && c.playback.shared_rates == Rates{48000, 96000} &&
              c.playback.exclusive.size() == 2 && c.playback.exclusive[0].rate == 48000 &&
              c.playback.exclusive[0].channels == 0 &&
              c.playback.exclusive[0].formats == gw::formatBit(gw::DeviceSampleFormat::S24),
              "capsFromRateLists: sorted entries for any channel count, mix = highest");
        // The wrapper equals the caps form.
        const gw::DeviceRateChoice w = gw::resolveAutomaticDeviceRate({48000, 192000}, {48000, 96000});
        const gw::DeviceRateChoice v = gw::resolveAutomaticDeviceRate(
            gw::capsFromRateLists({48000, 192000}, {48000, 96000}, true), 0, 0);
        check(w.rate == 48000 && w.rate == v.rate && w.policy == v.policy,
              "the list wrapper is the caps rule on capsFromRateLists");
    }
    {
        // The announced skip in checkDeviceRates.
        gw::HWAudioRates r;
        r.requested = 96000; r.playback = 192000; r.capture = 192000;
        r.playback_announced = 192000; r.capture_announced = 192000;
        check(gw::checkDeviceRates(r, 10000, 6000).verdict == gw::RateVerdict::Ok,
              "announced device rates are quiet");
        r.requested = 192000; r.playback = 96000; r.playback_announced = 192000;
        r.capture = 192000;
        const gw::RateCheck loud = gw::checkDeviceRates(r, 10000, 6000);
        check(loud.verdict == gw::RateVerdict::Resampled &&
              loud.message.find("playback") != std::string::npos,
              "a direction at another rate than announced is still reported");
        r.playback = 192000; r.capture = 96000; r.capture_announced = 0;
        check(gw::checkDeviceRates(r, 10000, 6000).verdict == gw::RateVerdict::Resampled,
              "an unannounced difference is reported");
        r.playback = 8000;   // the band does not fit: refused whatever is announced
        r.playback_announced = 8000;
        check(gw::checkDeviceRates(r, 10000, 6000).verdict == gw::RateVerdict::Refuse,
              "a refusal is not silenced by an announcement");
    }

#ifdef GW_ENABLE_AUDIO
    {
        // This machine's devices, no stream started. With System Default
        // selected for both directions the lists are the default devices'
        // rates, and the automatic rate is not 0 when a default device exists.
        gw::HWAudioDevice dev;
        gw::HWAudioConfig sel;   // both directions: -1, System Default
        if (!dev.init()) {
            std::printf("  note: the audio system could not be initialized; "
                        "the default-device case is not run\n");
        } else {
            auto hasDefault = [](const std::vector<gw::AudioDeviceInfo>& v) {
                for (const gw::AudioDeviceInfo& d : v) if (d.is_default) return true;
                return false;
            };
            const bool pb_default  = hasDefault(dev.playbackDevices());
            const bool cap_default = hasDefault(dev.captureDevices());
            Rates pb, cap;
            check(dev.nativeRates(sel, pb, cap), "nativeRates reads a default selection");
            const gw::DeviceRateChoice c = dev.resolveDeviceRate(sel);
            if (!pb_default && !cap_default) {
                std::printf("  note: no default device on this machine; the "
                            "default-device case is not gated\n");
            } else {
                std::printf("  default selection: playback %zu rate(s), capture "
                            "%zu rate(s), automatic rate %u Hz\n",
                            pb.size(), cap.size(), static_cast<unsigned>(c.rate));
                if (pb_default)  check(!pb.empty(),  "a default playback device lists its rates");
                if (cap_default) check(!cap.empty(), "a default capture device lists its rates");
                check(c.rate != 0 && c.message.empty(),
                      "System Default on both sides resolves to a non-zero automatic rate");
                check(c.rate == 0 || gw::isSupportedSampleRate(c.rate),
                      "the automatic rate of the default devices is a supported rate");
            }
        }
    }
#endif

    std::printf("\n--- device_rate_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
