// The pilots' tracker (OFDMDemodulator::refreshFromPilots) driven directly, with a
// signal whose delay, drift, and offset are known.
//
//   pilot_refresh_test held      symbols held at the end of a frame, or all of
//                                it, do not set the delay back
//   pilot_refresh_test offset    the offset is read with two symbols a frame
//   pilot_refresh_test certain   the error it claims for the offset is the one it has

#include "fft_engine.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace gw;
using cd = std::complex<double>;

namespace {

int g_checks = 0, g_failed = 0;
void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failed; std::printf("  FAIL: %s\n", what.c_str()); }
}

constexpr double kPi = 3.14159265358979323846;

OFDMParams plan(uint16_t fft, int carriers) {
    OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = 48000;
    p.pilot_spacing = 8;
    p.modulation = Modulation::QPSK;
    CarrierRun r;
    r.first_freq = -carriers / 2;
    r.count = static_cast<size_t>(carriers);
    p.explicit_runs = {r};
    return p;
}

/// One path whose delay drifts, with an offset, at 20 dB unless `noise` says otherwise,
/// and fading when `doppler`, in turns a symbol, is not 0.
struct Source {
    OFDMParams p;
    OFDMDemodulator rx;
    FFTEngine fft;
    std::mt19937 rng;
    std::normal_distribution<double> g{0.0, std::sqrt(0.5)};
    double delay = 0.0, drift = 0.0, offset_sc = 0.0;
    double symbols = 0.0;
    double noise = 0.1, doppler = 0.0;
    cd gain{1.0, 0.0};
    std::vector<std::pair<double, double>> waves;   ///< turns a symbol and phase

    Source(const OFDMParams& q, uint32_t seed) : p(q), rx(q), fft(q.fft_size), rng(seed) {
        const size_t np = rx.allocation().pilotCount();
        rx.setPilotSignSource([np](auto, auto& v) { v.assign(np, 1.f); });
        rx.setPilotTracking(true);
        delay = 0.4 * static_cast<double>(p.cpLength());
    }
    double delayNow() const { return delay + drift * symbols; }
    ComplexBuf symbol() {
        symbols += 1.0;
        if (doppler > 0.0) {
            if (waves.empty()) {
                std::uniform_real_distribution<double> turn(0.0, 2.0 * kPi);
                for (int i = 0; i < 24; ++i) { const double a = turn(rng); waves.push_back({doppler * std::cos(a), turn(rng)}); }
            }
            gain = 0.0;
            for (const auto& w : waves) gain += std::polar(1.0 / std::sqrt(24.0), 2.0 * kPi * w.first * symbols + w.second);
        }
        const size_t N = p.fft_size, cp = p.cpLength();
        const auto& al = rx.allocation();
        ComplexBuf bins(N, ComplexSample(0.f, 0.f)), x(N);
        const auto put = [&](size_t b, cd v) {
            const double f = b < N / 2 ? static_cast<double>(b) : static_cast<double>(b) - static_cast<double>(N);
            v *= std::polar(1.0, 0.3 + 2.0 * kPi / static_cast<double>(N) *
                                     (offset_sc * symbols * static_cast<double>(p.symbolLength()) - f * delayNow()));
            bins[b] = ComplexSample(v * gain + noise * cd(g(rng), g(rng)));
        };
        for (const size_t b : al.data_indices) {
            const uint32_t r = static_cast<uint32_t>(rng());
            put(b, cd((r & 1u) != 0 ? 1.0 : -1.0, (r & 2u) != 0 ? 1.0 : -1.0) * std::sqrt(0.5));
        }
        for (size_t i = 0; i < al.pilot_indices.size(); ++i) put(al.pilot_indices[i], cd(al.pilot_values[i]));
        fft.inverse(bins, x);
        ComplexBuf out(x.end() - static_cast<std::ptrdiff_t>(cp), x.end());
        out.insert(out.end(), x.begin(), x.end());
        return out;
    }
    /// A frame of n symbols, those from `hold` on held, or symbol `cut` marked as cut by a step.
    OFDMDemodulator::PilotRefresh frame(size_t n, size_t hold, size_t cut) {
        ComplexBuf eq;
        for (size_t s = 0; s < n; ++s) {
            eq.clear();
            if (s >= hold) rx.holdNextSymbol();
            if (s == cut) rx.markDiscontinuity();
            rx.demodulate(symbol(), eq);
        }
        return rx.refreshFromPilots();
    }
};

constexpr size_t kNone = static_cast<size_t>(-1);

/// 100 ppm of clock error. In frame 8 symbols are held, as in a burst of noise,
/// or one is cut: the delay goes on with the drift, and so do the frames after.
void held() {
    struct C { size_t S, hold, cut; const char* name; };
    for (const C& c : {C{20, 10, kNone, "10 of 20 symbols held"}, C{20, 0, kNone, "a frame of 20 held"}, C{5, 3, kNone, "2 of 5 held"},
                       C{5, 0, kNone, "a frame of 5 held"}, C{20, kNone, 7, "a symbol of 20 cut"}, C{5, kNone, 4, "the last of 5 cut"}}) {
        Source s(plan(1024, 800), 3);
        s.drift = 100e-6 * static_cast<double>(s.p.symbolLength());
        double worst_before = 0.0, at = 0.0, worst_after = 0.0;
        for (int f = 0; f < 16; ++f) {
            s.frame(c.S, f == 8 ? c.hold : kNone, f == 8 ? c.cut : kNone);
            const double e = std::fabs(s.rx.pilotHold({}).delay - s.delayNow());
            if (f == 7) worst_before = e;
            if (f == 8) at = e;
            if (f > 8) worst_after = std::max(worst_after, e);
        }
        std::printf("  %s: delay off by %.3f samples before, %.3f at the end of the frame, at most %.3f after\n", c.name, worst_before, at, worst_after);
        check(at < 0.1, std::string(c.name) + ": the delay goes on with the drift");
        check(worst_after < 0.1, std::string(c.name) + ": and in the frames after");
    }
}

/// With two symbols a frame there is one pair of neighbors, and it is read.
void offset() {
    for (const size_t S : {size_t(2), size_t(5)}) {
        Source s(plan(1024, 800), 5);
        s.offset_sc = 0.004;
        const double truth = s.offset_sc * 48000.0 / 1024.0;
        double sum = 0.0; int read = 0, frames = 0;
        for (int f = 0; f < 60; ++f) {
            const OFDMDemodulator::PilotRefresh r = s.frame(S, kNone, kNone);
            if (f < 10) continue;
            ++frames;
            if (r.ok && r.offset_pairs > 0) { ++read; sum += r.offset_hz; }
        }
        const double mean = read > 0 ? sum / read : 0.0;
        std::printf("  %zu symbols a frame: read in %d of %d frames, mean %.4f Hz of %.4f\n", S, read, frames, mean, truth);
        check(read == frames, std::to_string(S) + " symbols a frame: the offset is read in every frame");
        check(std::fabs(mean - truth) < 0.05, std::to_string(S) + " symbols a frame: it is the true one");
    }
}

/// The correction leaves an offset alone while it could be an error of the
/// reading. So an error claimed too large leaves offsets standing for good, and
/// one claimed too small makes the correction follow noise and fades.
void certain() {
    struct C { uint16_t fft; int carriers; double db, doppler; const char* name; };
    for (const C& c : {C{512, 42, 32.0, 0.0, "few pilots, 32 dB, still"}, C{512, 42, 12.0, 0.0, "few pilots, 12 dB, still"},
                       C{1024, 800, 32.0, 0.0, "many pilots, 32 dB, still"}, C{1024, 800, 12.0, 0.0, "many pilots, 12 dB, still"},
                       C{512, 42, 32.0, 0.01, "few pilots, 32 dB, fading"}, C{512, 42, 12.0, 0.05, "few pilots, 12 dB, faster fading"},
                       C{1024, 800, 32.0, 0.01, "many pilots, 32 dB, fading"}}) {
        std::vector<double> claimed;
        double sum = 0.0;
        for (uint32_t lock = 0; lock < 30; ++lock) {
            Source s(plan(c.fft, c.carriers), 100 + lock);
            s.noise = std::pow(10.0, -0.05 * c.db); s.doppler = c.doppler;
            s.offset_sc = 0.001;
            const double truth = s.offset_sc * 48000.0 / static_cast<double>(c.fft);
            for (int f = 0; f < 8; ++f) {
                const OFDMDemodulator::PilotRefresh r = s.frame(70, kNone, kNone);
                if (!r.ok || r.offset_pairs == 0) continue;
                claimed.push_back(r.offset_sigma);
                sum += (r.offset_hz - truth) * (r.offset_hz - truth);
            }
        }
        if (claimed.empty()) { check(false, std::string(c.name) + ": the offset is read"); continue; }
        const double real = std::sqrt(sum / static_cast<double>(claimed.size()));
        std::sort(claimed.begin(), claimed.end());
        const double mid = claimed[claimed.size() / 2], high = claimed[claimed.size() * 9 / 10];
        std::printf("  %s: error %.4f Hz, claimed %.4f in the middle, %.4f at 90 %%\n", c.name, real, mid, high);
        if (c.doppler == 0.0) check(high < 4.0 * real, std::string(c.name) + ": the claimed error is not far above the real one");
        check(mid > 0.5 * real, std::string(c.name) + ": nor below it");
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    if (what == "held") held();
    else if (what == "offset") offset();
    else if (what == "certain") certain();
    else { std::printf("no such section\n"); return 2; }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
