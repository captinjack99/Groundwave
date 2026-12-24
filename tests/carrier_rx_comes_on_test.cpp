// A station that comes on while the receiver waits, without preambles and with:
// the lock begins at its first whole frame, not in the noise before it.
//   carrier_rx_comes_on_test P     0 to 10 (pilot_start_common.hpp)
//   carrier_rx_comes_on_test dense 64-QAM 3/4 and 256-QAM 2/3 on 5 kHz
#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace cltest;
using namespace pilotstart;

namespace {

int failures = 0;

struct Case {
    double over_db;    ///< over the loss point of the mode
    double joined;     ///< frames of the stream that are over when it is heard first
    double drop_db;    ///< how far a gain ahead falls once the station is there, half a dB a symbol
    bool   preambles;
};

void run(const char* name, const OFDMParams& ofdm, uint8_t mode, const Case& c, size_t runs, uint64_t seed) {
    airtest::SignalConfig sc;
    sc.ofdm = ofdm; sc.mode = mode; sc.fill_bytes = 65536; sc.preambles = c.preambles;
    CarrierModes m;
    m.declared = {mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, m);
    cfg.tx_mode = mode;
    cfg.search_without_preamble = true;
    sc.preamble_long_syms = cfg.air.preamble_long_syms;
    airtest::Signal sig(sc);
    const size_t sym = sig.symbolSamples(), frame = sig.symbols() * sym;
    ComplexBuf x;
    sig.appendFrames(14, x);
    const double noise = noiseAt0dB(sc) * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(mode)) + c.over_db));
    CarrierRx rx(cfg);
    if (!c.preambles) { CarrierRx::TrackingForTest t; t.no_preambles = true; rx.setTrackingForTest(t); }
    std::mt19937_64 rng(seed);
    size_t locked = 0, first = 0, ok = 0, bad = 0;
    double wait = 0.0;
    for (size_t i = 0; i < runs; ++i) {
        const double off = std::uniform_real_distribution<double>(-5.0, 5.0)(rng) * ofdm.sample_rate / static_cast<double>(ofdm.fft_size);
        const size_t quiet = static_cast<size_t>(std::uniform_real_distribution<double>(1.0, 3.0)(rng) * static_cast<double>(frame));
        ComplexBuf in(quiet);
        in.insert(in.end(), x.begin() + static_cast<std::ptrdiff_t>(c.joined * static_cast<double>(frame)), x.end());
        ComplexBuf y = heard(in, ofdm, Channel::Still, off, noise, rng);
        for (size_t k = 0; k < y.size(); ++k) {
            const double s = k < quiet ? 0.0 : static_cast<double>(k - quiet) / static_cast<double>(sym);
            y[k] *= static_cast<float>(std::pow(10.0, 0.05 * std::max(0.0, c.drop_db - 0.5 * s)));
        }
        rx.reset();
        int counter = -1;
        size_t good = 0, failed = 0;
        const size_t part = std::max<size_t>(sym / 2, 64);
        bool there = false;
        for (size_t k = 0; k < y.size(); k += part) {
            rx.process(y.data() + k, std::min(part, y.size() - k));
            if (!there && rx.state() == CarrierRxState::Locked) { there = true; wait += (static_cast<double>(k) - static_cast<double>(quiet)) / static_cast<double>(frame); }
            for (const CarrierRxFrame& f : rx.takeFrames()) {
                if (counter < 0) counter = f.counter;
                good += f.stream.decoded; failed += f.stream.failed;
            }
            LinkPacket p;
            while (rx.pop(p)) {}
        }
        // Noticed later, at a low level, it is read from the next whole frame on.
        const double begun = (static_cast<double>(rx.acquisition().at_preamble) - static_cast<double>(quiet)) / static_cast<double>(frame) + c.joined;
        const unsigned expected = static_cast<unsigned>(std::ceil(std::max(c.joined, c.preambles ? 0.0 : begun - 0.05)));
        const bool one = there && rx.stats().acquisitions == 1 && rx.stats().locks_lost == 0 && rx.state() == CarrierRxState::Locked;
        locked += one;
        first += counter == static_cast<int>(expected);
        ok += good; bad += failed;
        // Codewords of the first frame may fail while the gain settles.
        if (!one || (!c.preambles && counter != static_cast<int>(expected)) || good < 3 * failed + 3) {
            ++failures;
            std::printf("  FAIL: run %zu: locks %llu, lost %llu, first frame %d for %u, %zu codewords decoded, %zu failed\n", i,
                        static_cast<unsigned long long>(rx.stats().acquisitions), static_cast<unsigned long long>(rx.stats().locks_lost), counter, expected, good, failed);
            for (size_t f = 0; f < std::size(rx.stats().air_failed); ++f)
                if (rx.stats().air_failed[f]) std::printf("        attempts that failed for reason %zu: %llu\n", f, static_cast<unsigned long long>(rx.stats().air_failed[f]));
        }
    }
    std::printf("  %s, mode %u, %g dB over, joined at %g frames, gain falls %g dB, %s: %zu of %zu locked, %zu at the first whole frame, %.2f frames after it came on; %zu codewords decoded, %zu failed\n",
                name, mode, c.over_db, c.joined, c.drop_db, c.preambles ? "preambles" : "no preambles", locked, runs, first, wait / static_cast<double>(runs), ok, bad);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const std::string what = argv[1];
    if (what == "dense") {
        OFDMParams p = airtest::ofdmOf(128, 12000, CyclicPrefix::CP_1_4, 0);
        p.target_bw_hz = 5000.f;
        p.pilot_spacing = 4;
        for (const int mode : {linkModeFor(Modulation::QAM64, FECRate::Rate_3_4), linkModeFor(Modulation::QAM256, FECRate::Rate_2_3)})
            // A gain ahead stands still from the alignment on, some 25 symbols
            // after the station came on.
            for (const Case& c : {Case{8.0, 0.0, 0.0, false}, Case{8.0, 0.0, 11.0, false}, Case{8.0, 0.4, 11.0, false}, Case{8.0, 0.0, 14.0, false}, Case{8.0, 0.0, 11.0, true}})
                run("5 kHz", p, static_cast<uint8_t>(mode), c, 6, 3);
    } else {
        const size_t plan = static_cast<size_t>(std::atoi(argv[1]));
        if (plan >= kPlans) return 2;
        const size_t runs = plan < 8 ? 4 : 2;
        // The noise can be as loud as the station with its noise, no louder.
        for (const Case& c : {Case{2.0, 0.0, 0.0, false}, Case{2.0, 0.4, 1.5, false}, Case{2.0, 0.0, 1.5, true}})
            run(kNames[plan], ofdmOf(plan), 48, c, runs, 40 + plan);
    }
    if (failures == 0) std::printf("ok\n");
    return failures ? 1 : 0;
}
