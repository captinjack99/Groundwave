// What the carrier receiver keeps and what it gives back when a lock is lost or
// an attempt to tune in fails.
//
//   carrier_rx_recover_test afc P [RUNS] [PPM [PPM2]]
//                                               resampler on: a transmission,
//                                               noise, a second transmission
//   carrier_rx_recover_test afc_old [RUNS]      the same without the stream air
//                                               interface
//   carrier_rx_recover_test demod P             after a failed attempt the
//                                               receiver is as a new one
//   carrier_rx_recover_test retune P            a front-end step on samples that
//                                               a failed attempt held
//   carrier_rx_recover_test held                a transmission inside what a
//                                               failed attempt held, late in the
//                                               buffer
//
// Plans: 0 FFT 64, 1 SSB, 2 FFT 128, 3 FFT 256, 4 FFT 1024.

#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kTwoPi = 6.283185307179586476925;

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

std::vector<airtest::Plan> plans() {
    std::vector<airtest::Plan> p = airtest::measuredPlans();
    p.push_back({"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)});
    return p;
}

/// A transmission without noise.
struct Stream {
    CarrierLinkConfig cfg;
    ComplexBuf x;
    double sigma2 = 0.0;   ///< noise for 3 dB over the loss point, a sample

    size_t preLen() const { return carrierPreambleSamples(cfg); }
    size_t frameLen() const { return static_cast<size_t>(cfg.air.frame.symbols) * cfg.ofdm.symbolLength(); }
    double fs() const { return cfg.ofdm.sample_rate; }
    double spacing() const { return fs() / cfg.ofdm.fft_size; }
};

Stream makeStream(const OFDMParams& ofdm, size_t n_frames, double ppm) {
    constexpr uint8_t mode = 48;
    Stream s;
    CarrierModes modes;
    modes.declared = {mode};
    s.cfg = makeCarrierLinkConfig(ofdm, modes);
    airtest::SignalConfig sc;
    sc.ofdm = ofdm;
    sc.mode = mode;
    sc.preamble_long_syms = s.cfg.air.preamble_long_syms;
    sc.clock_ppm = ppm;
    sc.fill_bytes = 20000;
    airtest::Signal sig(sc);
    for (size_t i = 0; i < n_frames; ++i) sig.appendFrames(1, s.x);
    sc.esn0_db = static_cast<double>(linkModeLossPointDb(mode)) + 3.0;
    s.sigma2 = airtest::Signal(sc).noiseVariance();
    return s;
}

void addNoise(ComplexBuf& y, double sigma2, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
    for (ComplexSample& v : y) {
        const float re = g(rng), im = g(rng);
        v += ComplexSample(re, im);
    }
}

/// y turned by `off` Hz, and by off - delta from sample `step` on, phase
/// continuous.
void turn(ComplexBuf& y, double off, size_t step, double delta, double fs) {
    for (size_t i = 0; i < y.size(); ++i) {
        const double t = off / fs * static_cast<double>(i) -
                         (i > step ? delta / fs * static_cast<double>(i - step) : 0.0);
        const std::complex<double> w = std::polar(1.0, kTwoPi * (t - std::floor(t)));
        y[i] *= ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag()));
    }
}

struct Result {
    std::vector<uint32_t> ids;
    std::vector<CarrierRxFrame> frames;
    CarrierRxStats st;
    CarrierAcquireInfo info;
};

void feed(CarrierRx& rx, const ComplexSample* y, size_t n, size_t chunk, Result& r) {
    LinkPacket p;
    for (size_t at = 0; at < n; at += chunk) {
        rx.process(y + at, std::min(chunk, n - at));
        while (rx.pop(p)) r.ids.push_back(airtest::testPacketId(p));
        const std::vector<CarrierRxFrame> f = rx.takeFrames();
        r.frames.insert(r.frames.end(), f.begin(), f.end());
    }
    r.st = rx.stats();
    r.info = rx.acquisition();
}

uint64_t failedCount(const CarrierRxStats& st) {
    uint64_t n = 0;
    for (const uint64_t v : st.acq_failed) n += v;
    return n;
}

// ---------------------------------------------------------------------------
// The resampler's ratio after a lost lock
// ---------------------------------------------------------------------------

/// A transmission of 16 frames, noise until well after the lock is given up
/// (longer on SSB, whose frames are long), and a transmission of 60 frames, with
/// the two senders' clocks `ppm` and `ppm_back` off.
void afc(size_t pi, size_t runs, double ppm, double ppm_back) {
    const airtest::Plan plan = plans()[pi];
    const Stream first = makeStream(plan.p, 16, ppm), back = makeStream(plan.p, 60, ppm_back);
    CarrierLinkConfig cfg = first.cfg;
    cfg.afc = true;
    size_t locked = 0, attempts = 0;
    uint64_t codewords = 0;
    double worst_ppm = 0.0;
    for (size_t run = 0; run < runs; ++run) {
        ComplexBuf y = first.x;
        y.resize(y.size() + static_cast<size_t>((pi == 1 ? 20.0 : 8.0) * first.fs()), ComplexSample(0.f, 0.f));
        const size_t second = y.size();
        y.insert(y.end(), back.x.begin(), back.x.end());
        addNoise(y, first.sigma2, 100 + run);
        CarrierRx rx(cfg);
        Result r;
        feed(rx, y.data(), second, 480, r);
        const uint64_t a0 = r.st.acquisitions, t0 = r.st.acq_attempts, c0 = r.st.codewords_ok;
        const double left = static_cast<double>(rx.clockPpm());
        check(r.st.locks_lost >= 1 && rx.state() != CarrierRxState::Locked,
              std::string(plan.name) + ": the first lock is gone before the second transmission");
        worst_ppm = std::max(worst_ppm, std::fabs(left));
        feed(rx, y.data() + second, y.size() - second, 480, r);
        locked += r.st.acquisitions > a0;
        attempts += r.st.acq_attempts - t0;
        codewords += r.st.codewords_ok - c0;
    }
    std::printf("  %s, %.0f ppm: second transmission locked in %zu of %zu runs, %zu attempts, %llu codewords; "
                "clock left at %.1f ppm at most\n", plan.name, ppm, locked, runs, attempts,
                static_cast<unsigned long long>(codewords), worst_ppm);
    check(locked == runs, std::string(plan.name) + ": the second transmission is locked in every run");
    check(attempts == runs, std::string(plan.name) + ": at the first attempt");
    check(worst_ppm < 1.0, std::string(plan.name) + ": noise does not leave the clock ratio off");
}

/// The same without the stream air interface.
void afcOld(size_t runs) {
    const OFDMParams ofdm = plans()[0].p;
    constexpr uint8_t mode = 8;
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, mode, 0.100, 1.0);
    cfg.afc = true;
    CarrierTx tx(cfg);
    std::mt19937 rng(5);
    ComplexBuf one;
    for (size_t i = 0; i < 40; ++i) {
        while (tx.queuedBytes() < 2 * tx.framePayloadBytes()) {
            std::vector<uint8_t> d(40);
            for (uint8_t& b : d) b = static_cast<uint8_t>(rng());
            tx.push(0, d.data(), d.size());
        }
        tx.emitFrame(one);
    }
    double power = 0.0;
    for (const ComplexSample& v : one) power += std::norm(v);
    power /= static_cast<double>(one.size());
    const double sigma2 = power / std::pow(10.0, (static_cast<double>(linkModeLossPointDb(mode)) + 3.0) / 10.0);
    size_t locked = 0;
    double worst_ppm = 0.0;
    for (size_t run = 0; run < runs; ++run) {
        ComplexBuf y = one;
        y.resize(y.size() + static_cast<size_t>(8.0 * ofdm.sample_rate), ComplexSample(0.f, 0.f));
        const size_t second = y.size();
        y.insert(y.end(), one.begin(), one.end());
        y.resize(y.size() + 4096, ComplexSample(0.f, 0.f));
        addNoise(y, sigma2, 100 + run);
        CarrierRx rx(cfg);
        Result r;
        feed(rx, y.data(), second, 480, r);
        const uint64_t c0 = r.st.codewords_ok;
        worst_ppm = std::max(worst_ppm, std::fabs(static_cast<double>(rx.clockPpm())));
        feed(rx, y.data() + second, y.size() - second, 480, r);
        locked += r.st.codewords_ok > c0;
    }
    std::printf("  old format: second transmission decoded in %zu of %zu runs; clock left at %.1f ppm at most\n",
                locked, runs, worst_ppm);
    check(locked == runs, "old format: the second transmission is decoded in every run");
    check(worst_ppm < 1.0, "old format: noise does not leave the clock ratio off");
}

// ---------------------------------------------------------------------------
// What a failed attempt leaves behind
// ---------------------------------------------------------------------------

/// A preamble with nothing behind it, and a transmission that begins inside the
/// stretch the attempt holds. `begins` is where the transmission's preamble
/// starts.
ComplexBuf loneThenStream(const Stream& s, size_t lead, size_t& begins, bool lone) {
    ComplexBuf x(lead, ComplexSample(0.f, 0.f));
    x.insert(x.end(), s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(s.preLen()));
    if (!lone) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
    x.resize(x.size() + (s.cfg.air.preamble_every_frames == 1 ? s.frameLen() / 3 : s.frameLen() * 5 / 2),
             ComplexSample(0.f, 0.f));
    begins = x.size();
    x.insert(x.end(), s.x.begin(), s.x.end());
    x.resize(x.size() + 2 * s.frameLen(), ComplexSample(0.f, 0.f));
    return x;
}

/// The receiver after the failed attempt against a new receiver given the
/// samples from one after the first body of the preamble it failed on.
void demodAfterFailure(size_t pi) {
    const airtest::Plan plan = plans()[pi];
    const Stream s = makeStream(plan.p, 30, 0.0);
    const size_t cp = s.cfg.ofdm.cpLength();
    size_t compared = 0, differ = 0;
    for (uint64_t seed = 1; seed <= 30; ++seed) {
        size_t begins = 0;
        ComplexBuf y = loneThenStream(s, 700, begins, true);
        addNoise(y, s.sigma2, seed);
        // One frame a call, so that the failed attempt is seen before the next
        // one has replaced its record.
        CarrierRx rx(s.cfg);
        Result r;
        LinkPacket p;
        size_t at_preamble = 0;
        auto call = [&](const ComplexSample* x, size_t n) {
            const CarrierAcquireInfo before = rx.acquisition();
            const uint64_t failed = failedCount(rx.stats());
            rx.process(x, n, 1);
            if (failed == 0 && failedCount(rx.stats()) != 0) at_preamble = before.at_preamble;
            while (rx.pop(p)) r.ids.push_back(airtest::testPacketId(p));
            const std::vector<CarrierRxFrame> f = rx.takeFrames();
            r.frames.insert(r.frames.end(), f.begin(), f.end());
        };
        for (size_t at = 0; at < y.size(); at += 40) call(y.data() + at, std::min<size_t>(40, y.size() - at));
        for (int i = 0; i < 200; ++i) call(nullptr, 0);
        check(failedCount(rx.stats()) == 1 && at_preamble != 0, std::string(plan.name) + ": one failed attempt");
        const size_t from = at_preamble - s.cfg.air.preamble_long_syms * s.cfg.ofdm.symbolLength() +
                            cp + cp / 2 + 1;
        CarrierRx fresh(s.cfg);
        Result f;
        feed(fresh, y.data() + from, y.size() - from, 40, f);
        ++compared;
        bool same = r.ids == f.ids && r.frames.size() == f.frames.size();
        for (size_t i = 0; same && i < r.frames.size(); ++i) {
            const CarrierRxFrame &a = r.frames[i], &b = f.frames[i];
            auto eq = [](float u, float v) { return (std::isnan(u) && std::isnan(v)) || std::fabs(u - v) <= 1e-3f; };
            same = a.counter == b.counter && a.stream.decoded == b.stream.decoded &&
                   a.stream.failed == b.stream.failed && eq(a.evm_db, b.evm_db) && eq(a.snr_db, b.snr_db);
        }
        differ += !same;
    }
    std::printf("  %s: frame records differ from a new receiver's in %zu of %zu runs\n", plan.name, differ, compared);
    check(differ == 0, std::string(plan.name) + ": a failed attempt leaves the demodulator as it was");
}

/// The front end steps inside the transmission that a failed attempt holds: the
/// packets are those of the same stream without the preamble that failed.
void retune(size_t pi) {
    const airtest::Plan plan = plans()[pi];
    const Stream s = makeStream(plan.p, 40, 0.0);
    for (const double delta_sc : {0.4, 1.5}) {
        for (const double where : {0.5, 1.5, 3.0}) {
            const double delta = delta_sc * s.spacing();
            std::vector<uint32_t> ids[3];
            uint64_t tries = 0;
            for (int v = 0; v < 3; ++v) {   // chunks of 480, one call, no lone preamble
                size_t begins = 0;
                ComplexBuf y = loneThenStream(s, 700, begins, v != 2);
                const size_t step = begins + s.preLen() + static_cast<size_t>(where * static_cast<double>(s.frameLen()));
                turn(y, 0.3 * s.spacing(), step, delta, s.fs());
                addNoise(y, s.sigma2, 5);
                CarrierRx rx(s.cfg);
                const size_t chunk = v == 1 ? y.size() : 480;
                Result r;
                LinkPacket p;
                bool told = false;
                for (size_t at = 0; at < y.size(); at += chunk) {
                    if (!told && at + chunk > step) { rx.frontEndRetuned(delta, step); told = true; }
                    feed(rx, y.data() + at, std::min(chunk, y.size() - at), chunk, r);
                }
                ids[v] = r.ids;
                if (v == 0) tries = r.st.acq_attempts;
            }
            char tag[160];
            std::snprintf(tag, sizeof tag, "%s, step %.1f subcarrier %.1f frames in", plan.name, delta_sc, where);
            std::printf("  %s: packets %zu and %zu, %zu without the failed attempt (%llu attempts)\n", tag,
                        ids[0].size(), ids[1].size(), ids[2].size(), static_cast<unsigned long long>(tries));
            check(!ids[2].empty() && ids[0] == ids[2] && ids[1] == ids[2],
                  std::string(tag) + ": no packet is lost to the failed attempt");
        }
    }
}

/// About 30,000 samples of noise, a preamble whose attempt fails, and a
/// transmission that begins inside what that attempt held.
void held() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const airtest::Plan plan = plans()[pi];
        const Stream s = makeStream(plan.p, 26, 0.0);
        size_t begins = 0;
        ComplexBuf y = loneThenStream(s, 30000, begins, true);
        addNoise(y, s.sigma2, 77 + pi);
        CarrierRx rx(s.cfg);
        Result r;
        feed(rx, y.data(), y.size(), 480, r);
        const double at = static_cast<double>(r.info.at_preamble) - static_cast<double>(begins + s.preLen());
        check(failedCount(r.st) == 1 && r.st.acquisitions == 1, std::string(plan.name) + ": one failed attempt, one lock");
        check(std::fabs(at) <= static_cast<double>(s.cfg.ofdm.cpLength()),
              std::string(plan.name) + ": the lock is on the transmission's first preamble (" + std::to_string(at) + ")");
        std::printf("  %s: locked %.0f samples from the first preamble's end\n", plan.name, at);
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    auto arg = [&](int i, double dflt) { return argc > i ? std::atof(argv[i]) : dflt; };
    const size_t pi = static_cast<size_t>(arg(2, 0));
    if (what == "afc") afc(pi, static_cast<size_t>(arg(3, 10)), arg(4, 0.0), arg(5, arg(4, 0.0)));
    else if (what == "afc_old") afcOld(static_cast<size_t>(arg(2, 10)));
    else if (what == "demod") demodAfterFailure(pi);
    else if (what == "retune") retune(pi);
    else if (what == "held") held();
    else { std::printf("unknown section\n"); return 2; }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 && g_checks > 0 ? 0 : 1;
}
