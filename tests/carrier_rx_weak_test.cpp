// A stream without preambles that is too weak to decode, then strong enough.
// Such a signal gives locks that do not hold. None may be made for ever from
// the samples held, and the stream has to be heard once it is loud enough.
//
//   carrier_rx_weak_test PLAN [SEED [WEAK_DB]]
#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <random>

using namespace cltest;
using namespace pilotstart;

namespace {

int g_failed = 0;
void check(bool ok, const char* what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    g_failed += !ok;
}

void weakThenStrong(size_t plan, uint64_t seed, double weak_db, size_t max_frames) {
    constexpr double kWeak = 40.0;
    airtest::SignalConfig sc;
    sc.ofdm = ofdmOf(plan); sc.mode = 48; sc.fill_bytes = 1u << 20; sc.preambles = false;
    CarrierModes modes;
    modes.declared = {sc.mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(sc.ofdm, modes);
    cfg.tx_mode = sc.mode;
    cfg.search_without_preamble = true;
    sc.preamble_long_syms = cfg.air.preamble_long_syms;
    const double fs = sc.ofdm.sample_rate;
    const double noise = noiseAt0dB(sc) * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(sc.mode)) + weak_db));
    const size_t frame = cfg.air.frame.symbols * cfg.ofdm.symbolLength();
    const double strong_s = std::max(15.0, 12.0 * static_cast<double>(frame) / fs);
    std::mt19937_64 rng(seed);
    sc.first_frame = rng() % 640;
    airtest::Signal sig(sc);
    const size_t cut = rng() % frame;
    ComplexBuf x;
    while (static_cast<double>(x.size()) < (kWeak + strong_s) * fs + static_cast<double>(cut)) sig.appendFrames(1, x);
    x.erase(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(cut));
    const float up = static_cast<float>(std::pow(10.0, 0.05 * (6.0 - weak_db)));
    for (size_t i = static_cast<size_t>(kWeak * fs); i < x.size(); ++i) x[i] *= up;
    const double offset = (static_cast<double>(rng() % 1000) / 125.0 - 4.0) * fs / static_cast<double>(sc.ofdm.fft_size);
    const ComplexBuf y = heard(x, sc.ofdm, Channel::Still, offset, noise, rng);

    CarrierRx rx(cfg);
    CarrierRx::TrackingForTest t;
    t.no_preambles = true;
    rx.setTrackingForTest(t);
    const size_t part = std::max<size_t>(256, static_cast<size_t>(0.01 * fs)), weak_end = static_cast<size_t>(kWeak * fs);
    uint64_t weak_locks = 0, weak_ok = 0, most = 0;
    size_t held = 0;
    for (size_t k = 0; k < y.size(); k += part) {
        const uint64_t before = rx.stats().acquisitions;
        rx.process(y.data() + k, std::min(part, y.size() - k), max_frames);
        for (int i = 1; max_frames != 0 && i < 4 && rx.process(nullptr, 0, max_frames) != 0; ++i) {}
        rx.takeFrames();
        most = std::max(most, rx.stats().acquisitions - before);
        held = std::max(held, rx.buffered());
        if (k < weak_end) { weak_locks = rx.stats().acquisitions; weak_ok = rx.stats().codewords_ok; }
    }
    const CarrierRxStats& st = rx.stats();
    std::printf("%s, %.0f s at %+.1f dB, then %.0f s at +6 dB, %s: %llu locks while weak, at most %llu in 10 ms, %.1f s held, %llu codewords decoded after it\n",
                kNames[plan], kWeak, weak_db, strong_s, max_frames != 0 ? "a frame a call" : "calls without a limit",
                static_cast<unsigned long long>(weak_locks), static_cast<unsigned long long>(most), static_cast<double>(held) / fs,
                static_cast<unsigned long long>(st.codewords_ok - weak_ok));
    check(static_cast<double>(weak_locks) <= kWeak / 2.0 && most <= 4, "no lock is made again and again");
    check(rx.state() == CarrierRxState::Locked && st.codewords_ok > weak_ok + 2, "the stream is heard once it is loud enough");
}

} // namespace

int main(int argc, char** argv) {
    const size_t plan = argc > 1 ? static_cast<size_t>(std::atoi(argv[1])) : 1;
    const uint64_t seed = argc > 2 ? static_cast<uint64_t>(std::atoll(argv[2])) : 101;
    const double weak = argc > 3 ? std::atof(argv[3]) : -7.0;
    if (plan >= kPlans) return 2;
    for (const size_t max_frames : {size_t{0}, size_t{1}}) weakThenStrong(plan, seed, weak, max_frames);
    return g_failed == 0 ? 0 : 1;
}
