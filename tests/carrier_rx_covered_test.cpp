/**
 * @file carrier_rx_covered_test.cpp
 * @brief A station stands over another one for half a second and goes: the lock
 *        that was held decodes again.
 *
 *   carrier_rx_covered_test P [all]       P: 0 to 10 (pilot_start_common.hpp)
 *   carrier_rx_covered_test P one D DRAW  one run, frame by frame
 *
 * Pilots s carriers apart read a delay and the same delay N / s samples on
 * alike, so the second station's symbols begin near those delays (with "all":
 * at every 16th of a symbol as well).
 */
#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace cltest;
using namespace pilotstart;

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const size_t plan = static_cast<size_t>(std::atoi(argv[1]));
    const bool all = argc > 2 && !std::strcmp(argv[2], "all");
    const bool one = argc > 4 && !std::strcmp(argv[2], "one");
    const uint8_t mode = 48;
    CarrierModes m;
    m.declared = {mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdmOf(plan), m);
    cfg.tx_mode = mode;
    const size_t fl = carrierFrameSamples(cfg), sym = cfg.ofdm.symbolLength();
    const double image = static_cast<double>(cfg.ofdm.fft_size) / static_cast<double>(cfg.ofdm.pilot_spacing);
    const size_t before = 12, over = 5, after = 32;   // held samples and a new search take up to 20 frames
    const auto station = [&](uint32_t seed, size_t skip, size_t frames) {
        CarrierTx tx(cfg);
        Packets pk(seed);
        ComplexBuf s, waste;
        for (size_t f = 0; f < skip + frames; ++f) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(f < skip ? waste : s);
        }
        return s;
    };
    const ComplexBuf own = station(1, 1, before + over + after);   // the start's preamble is in what is skipped
    const ComplexBuf other = station(2, 9, over + 2);
    const double pw = meanPower(own);
    std::vector<long> at;
    for (const double k : {-1.0, 1.0})
        for (long d = -3; d <= 3; ++d) at.push_back(std::lround(k * image) + d);
    if (all) for (size_t d = 0; d < sym; d += std::max<size_t>(sym / 16, 1)) at.push_back(static_cast<long>(d));
    if (one) at = {std::atol(argv[3])};
    int dead = 0, runs = 0;
    for (const long d : at)
        for (int draw = 0; draw < 3; ++draw) {
            if (one && draw != std::atoi(argv[4])) continue;
            ComplexBuf x = own;
            const size_t from = before * fl + static_cast<size_t>(draw) * fl / 3 / sym * sym;
            const size_t skip = static_cast<size_t>((-d % static_cast<long>(sym) + static_cast<long>(sym)) % static_cast<long>(sym));
            for (size_t i = 0; i < over * fl; ++i) x[from + i] += 10.f * other[skip + i];
            x.resize(x.size() + 4 * sym);
            addNoise(x, sigma2For(cfg, static_cast<double>(linkModeLossPointDb(mode)) + 11.0), 10u * static_cast<uint32_t>(draw) + 7u);
            CarrierRx rx(cfg);
            uint64_t good = 0, bad = 0, lost = 0;
            const size_t late = x.size() - 7 * fl;
            for (size_t i = 0; i < x.size(); i += fl / 5) {
                rx.process(x.data() + i, std::min(fl / 5, x.size() - i));
                for (const CarrierRxFrame& f : rx.takeFrames()) {
                    if (one) std::printf("  at %5.1f: counter %2d, preamble %d, %.1f dB, %llu decode, %llu do not\n", static_cast<double>(i) / static_cast<double>(fl),
                                         f.counter, f.had_preamble, static_cast<double>(f.snr_db), static_cast<unsigned long long>(f.stream.decoded),
                                         static_cast<unsigned long long>(f.stream.failed + f.stream.lost));
                    if (i >= late) { good += f.stream.decoded; bad += f.stream.failed + f.stream.lost; }
                }
                if (one && rx.stats().locks_lost != lost) std::printf("  at %5.1f: lock lost (%d)\n", static_cast<double>(i) / static_cast<double>(fl), static_cast<int>(rx.lastLockLoss()));
                lost = rx.stats().locks_lost;
            }
            ++runs;
            if (good < 2 || bad > good) {
                ++dead;
                std::printf("  FAIL: plan %zu, the other station %ld samples off, draw %d: of the last codewords %llu decode, %llu do not, locks lost %llu\n",
                            plan, d, draw, static_cast<unsigned long long>(good), static_cast<unsigned long long>(bad),
                            static_cast<unsigned long long>(rx.stats().locks_lost));
            }
        }
    std::printf("plan %zu: %d of %d runs do not decode again (false delay %.1f samples off, symbol %zu, power %.2f)\n", plan, dead,
                runs, image, sym, pw);
    return dead ? 1 : 0;
}
