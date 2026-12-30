// What the locked receiver follows: a transmitter whose sample clock is off,
// and a carrier that drifts.
//
//   carrier_rx_track_test clock P     every codeword with the clock 100 and 200 ppm off, on plan P
//   carrier_rx_track_test drift       every codeword with the carrier drifting
//   carrier_rx_track_test preambles   a drift with one preamble missing, faded, or misread
//   carrier_rx_track_test still       no drift, at the loss point: how far the correction wanders
//   carrier_rx_track_test rate        the drift rate that is read off a clean signal
//   carrier_rx_track_test filter      64-QAM 9/10 through the filter of an SSB radio
//   carrier_rx_track_test images      an echo that comes up in a lock, on pilots all 8 carriers apart
//   carrier_rx_track_test held        the resampler's loop leaves the frames of the attempt alone
//   carrier_rx_track_test measure PLAN MODE OVER_DB PPM DRIFT AFC RUNS SECONDS [SEED] [POOL_DB] [CUBIC]
//       prints codewords decoded, tried, and sent; DRIFT in Hz/s. CUBIC 1: the
//       clock error is taken out ahead of the receiver by SFOResampler at the
//       exact ratio
//
// Plans: 0 FFT 64, 1 SSB (two runs), 2 FFT 128, 3 FFT 256, 4 FFT 1024, 5 SSB (one run).

#include "air_test_signal.hpp"
#include "carrier_link_test_common.hpp"
#include "sfo_resampler.hpp"

#include <cstdlib>
#include <map>

using namespace cltest;

namespace {

std::vector<airtest::Plan> plans() {
    std::vector<airtest::Plan> p = airtest::measuredPlans();
    p.push_back({"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)});
    p.push_back({"SSB one run", ssbOfdm()});
    return p;
}

/// The signal as a receiver takes it whose clock runs `ppm` slow against the
/// transmitter's (each received sample is 1 + ppm / 10^6 sent ones).
ComplexBuf resampled(const ComplexBuf& x, double ppm) {
    if (ppm == 0.0) return x;
    constexpr long kHalf = 16;
    ComplexBuf y;
    y.reserve(x.size());
    const double step = 1.0 + ppm * 1e-6;
    for (double t = kHalf; t < static_cast<double>(x.size()) - kHalf - 1; t += step) {
        const long c = static_cast<long>(std::floor(t));
        const double fr = t - static_cast<double>(c);
        const double s0 = std::sin(kPi * fr) / kPi;   // sin(pi (k - fr)) = -(-1)^k sin(pi fr)
        std::complex<double> a(0.0, 0.0);
        for (long k = 1 - kHalf; k <= kHalf; ++k) {
            const double u = static_cast<double>(k) - fr;
            const double w = 0.5 + 0.5 * std::cos(kPi * u / (kHalf + 1.0));
            const double h = std::fabs(u) < 1e-9 ? 1.0 : ((k & 1) ? s0 : -s0) / u;
            a += std::complex<double>(x[static_cast<size_t>(c + k)]) * (h * w);
        }
        y.push_back(ComplexSample(a));
    }
    return y;
}

/// The carrier `off_hz` high at the start and moving by `rate` Hz/s.
void drift(ComplexBuf& x, double off_hz, double rate, double fs) {
    for (size_t n = 0; n < x.size(); ++n) {
        const double t = static_cast<double>(n) / fs;
        const double a = 2.0 * kPi * std::fmod(off_hz * t + 0.5 * rate * t * t, 1.0);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

/// Through the filter of an SSB radio, 300 to 2700 Hz with the signal's middle at
/// 1500: edges 200 Hz wide, a ripple of 2 dB every 700 Hz, and a delay that grows
/// toward the edges by 1 ms. The ripple alone is a pair of echoes 25 dB down.
ComplexBuf throughRadio(const ComplexBuf& x, double fs) {
    constexpr long kTaps = 512, kHalf = kTaps / 2;
    std::vector<std::complex<double>> h(kTaps);
    for (long n = 0; n < kTaps; ++n)
        for (long k = -kHalf; k < kHalf; ++k) {
            const double f = 1500.0 + fs * static_cast<double>(k) / kTaps;
            const double up = 0.5 - 0.5 * std::cos(kPi * std::clamp((f - 200.0) / 200.0, 0.0, 1.0));
            const double down = 0.5 + 0.5 * std::cos(kPi * std::clamp((f - 2600.0) / 200.0, 0.0, 1.0));
            const double level = std::max(up * down, 1e-3) * std::pow(10.0, 0.05 * std::cos(2.0 * kPi * f / 700.0));
            const double late = -2.0 * kPi * 1e-3 * std::pow(f - 1500.0, 3.0) / (3.0 * 1200.0 * 1200.0);
            h[static_cast<size_t>(n)] += std::polar(level / kTaps, late + 2.0 * kPi * static_cast<double>(k * (n - kHalf)) / kTaps);
        }
    ComplexBuf y(x.size());
    for (long i = 0; i < static_cast<long>(x.size()); ++i) {
        std::complex<double> a(0.0, 0.0);
        for (long n = 0; n < kTaps; ++n) {
            const long j = i - (n - kHalf);
            if (j >= 0 && j < static_cast<long>(x.size())) a += h[static_cast<size_t>(n)] * std::complex<double>(x[static_cast<size_t>(j)]);
        }
        y[static_cast<size_t>(i)] = ComplexSample(a);
    }
    return y;
}

struct Case {
    OFDMParams ofdm;
    uint8_t mode = 48;
    double  over_db = 3.0;      ///< over the mode's loss point
    double  ppm = 0.0;
    double  drift_hz_s = 0.0;
    double  offset_hz = 0.0;
    bool    afc = false;
    double  seconds = 10.0;
    size_t  chunk = 4096;
    bool    told = true;        ///< word and counter given; false: the receiver tunes in by itself
    float   pool_db = kPooledEstimateDefaultThresholdDb;
    bool    ahead = false;      ///< the clock error taken out by SFOResampler ahead of the receiver
    double  tone_hz = 0.0, tone_db = 0.0;       ///< a tone at tone_hz, tone_db over the signal (0 Hz: none)
    double  tone_from = 0.0, tone_to = 0.0;     ///< seconds
    bool radio = false;         ///< throughRadio()
    double echo_db = 0.0, echo_from = 0.0;      ///< an echo this far under the signal (0 dB: none), from the second on
    long   echo_late = 0;       ///< and this many samples behind it
    bool by_reads = false;   ///< the lock by the second reads alone, without the decode of the held frames
    AirPreambles sent = kCarrierPreamblesDefault;
};

CarrierLinkConfig configOf(const Case& c) {
    CarrierModes m;
    m.declared = {c.mode};
    m.preambles = c.sent;
    CarrierLinkConfig cfg = makeCarrierLinkConfig(c.ofdm, m);
    cfg.search_without_preamble = !c.by_reads;   // which are those of a preamble's attempt
    cfg.tx_mode = c.mode;
    cfg.afc = c.afc;
    cfg.pooled_estimate_threshold_db = c.pool_db;
    return cfg;
}

/// What is done to one preamble on the way.
enum class Harm {
    None,
    Payload,    ///< payload-like noise at the signal's own level in its place: nothing to detect
    Fade,       ///< the preamble 12 dB down
    Misread     ///< its long symbols turned by a third of a subcarrier: detected, and read that far off
};

struct Out {
    size_t sent = 0;            ///< codewords the transmitter began
    std::vector<double> correction;   ///< coarseOffsetHz() after each part of the input that gave a frame
    std::vector<double> rate;         ///< driftRateHzPerS() there
    std::vector<double> clock;        ///< clockPpm() there
    double clock_at_lock = 0.0;       ///< clockPpm() after the call that brought the lock and its held frames
    size_t frames_at_lock = 0, held_at_lock = 0;
    CarrierRxStats st;
    std::vector<CarrierRxFrame> frames;
    CarrierLockLoss loss = CarrierLockLoss::None;
    float ppm = 0.f;
};

void damage(ComplexBuf& x, size_t at, const CarrierLinkConfig& cfg, Harm h, uint32_t seed) {
    const size_t n = carrierPreambleSamples(cfg);
    const size_t longs = cfg.air.preamble_long_syms;
    const size_t long_at = at + n - longs * cfg.ofdm.symbolLength();
    if (h == Harm::Payload) {
        const double p = meanPower(ComplexBuf(x.begin() + static_cast<std::ptrdiff_t>(at),
                                              x.begin() + static_cast<std::ptrdiff_t>(at + n)));
        std::fill(x.begin() + static_cast<std::ptrdiff_t>(at), x.begin() + static_cast<std::ptrdiff_t>(at + n), ComplexSample(0.f, 0.f));
        ComplexBuf w(n);
        addNoise(w, p, seed);
        for (size_t i = 0; i < n; ++i) x[at + i] = w[i];
    } else if (h == Harm::Fade) {
        for (size_t i = 0; i < n; ++i) x[at + i] *= 0.25f;
    } else if (h == Harm::Misread) {
        for (size_t i = long_at; i < at + n; ++i) {
            const double a = 2.0 * kPi * (static_cast<double>(i - long_at) / static_cast<double>(cfg.ofdm.fft_size)) / 3.0;
            x[i] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    }
}

/// `hurt` is the preamble (counted from the first, 0) that `harm` is done to.
Out runCase(const Case& c, uint32_t seed, Harm harm = Harm::None, size_t hurt = 0) {
    const CarrierLinkConfig cfg = configOf(c);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    CarrierTx tx(cfg);
    Packets pk(seed);
    const size_t nf = static_cast<size_t>(std::ceil(c.seconds * fs / static_cast<double>(carrierFrameSamples(cfg))));
    ComplexBuf sent;
    std::vector<size_t> preambles;
    for (size_t f = 0; f < nf; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        if (tx.nextFrameHasPreamble()) preambles.push_back(sent.size());
        tx.emitFrame(sent);
    }
    if (harm != Harm::None && hurt < preambles.size()) damage(sent, preambles[hurt], cfg, harm, 77 + seed);
    ComplexBuf x = resampled(sent, c.ppm);
    if (c.drift_hz_s != 0.0 || c.offset_hz != 0.0) drift(x, c.offset_hz, c.drift_hz_s, fs);
    if (c.radio) x = throughRadio(x, fs);
    if (c.echo_db != 0.0) {
        const ComplexBuf from = x;
        const ComplexSample a(std::polar(std::pow(10.0, 0.05 * c.echo_db), 1.3 * static_cast<double>(seed) + static_cast<double>(c.echo_late)));
        for (long n = static_cast<long>(c.echo_from * fs); n < static_cast<long>(x.size()); ++n) {
            const long j = n - c.echo_late;
            if (j >= 0 && j < static_cast<long>(x.size())) x[static_cast<size_t>(n)] += a * from[static_cast<size_t>(j)];
        }
    }
    if (c.tone_hz != 0.0) {
        const double a = std::sqrt(meanPower(sent) * std::pow(10.0, c.tone_db / 10.0));
        const double hz = c.tone_hz + 1.7 * static_cast<double>(seed % 7);
        for (size_t n = static_cast<size_t>(c.tone_from * fs); n < std::min(x.size(), static_cast<size_t>(c.tone_to * fs)); ++n)
            x[n] += ComplexSample(std::polar(a, 2.0 * kPi * std::fmod(hz / fs * static_cast<double>(n), 1.0) + static_cast<double>(seed)));
    }
    x.resize(x.size() + 4 * cfg.ofdm.symbolLength());
    addNoise(x, sigma2For(cfg, static_cast<double>(linkModeLossPointDb(c.mode)) + c.over_db), 1000 + seed);
    if (c.ahead) {
        SFOResampler rs;
        rs.setStep(1.0 / (1.0 + c.ppm * 1e-6));
        ComplexBuf y;
        rs.process(x.data(), x.size(), y);
        x.swap(y);
    }
    CarrierRx rx(cfg);
    if (c.by_reads) rx.setPayloadConfirmForTest(false);
    if (c.told) rx.setAcquisitionForTest(airWordEncode(c.mode, 0), 0);
    Out o;
    bool locked = false;
    for (size_t i = 0; i < x.size(); i += c.chunk) {
        rx.process(x.data() + i, std::min(c.chunk, x.size() - i));
        const std::vector<CarrierRxFrame> got = rx.takeFrames();
        if (!locked && rx.state() == CarrierRxState::Locked) {
            locked = true;
            o.clock_at_lock = static_cast<double>(rx.clockPpm());
            o.frames_at_lock = got.size();
            for (const CarrierRxFrame& f : got) o.held_at_lock += f.from_hold ? 1 : 0;
        }
        if (!got.empty()) {
            o.correction.push_back(rx.coarseOffsetHz());
            o.rate.push_back(rx.driftRateHzPerS());
            o.clock.push_back(static_cast<double>(rx.clockPpm()));
        }
        o.frames.insert(o.frames.end(), got.begin(), got.end());
    }
    o.sent = static_cast<size_t>(tx.stats().codewords);
    o.st = rx.stats();
    o.loss = rx.lastLockLoss();
    o.ppm = rx.clockPpm();
    return o;
}

double deviation(const std::vector<double>& v) {
    double m = 0.0, q = 0.0;
    for (const double x : v) m += x;
    m /= static_cast<double>(std::max<size_t>(v.size(), 1));
    for (const double x : v) q += (x - m) * (x - m);
    return std::sqrt(q / static_cast<double>(std::max<size_t>(v.size(), 1)));
}

std::string nameOf(const airtest::Plan& p, const Case& c) {
    char b[160];
    std::snprintf(b, sizeof b, "%s mode %d, %+.0f ppm, %+.1f Hz/s", p.name, c.mode,
                  c.ppm, c.drift_hz_s);
    return b;
}

/// Every codeword tried is decoded, in one lock.
void allDecode(const airtest::Plan& p, const Case& c, uint32_t seeds, size_t at_least, size_t may_lose = 0) {
    size_t ok = 0, tried = 0, lost = 0;
    for (uint32_t r = 1; r <= seeds; ++r) {
        const Out o = runCase(c, r);
        ok += static_cast<size_t>(o.st.codewords_ok);
        tried += static_cast<size_t>(o.st.codewords);
        lost += static_cast<size_t>(o.st.locks_lost);
    }
    const std::string n = nameOf(p, c);
    std::printf("  %s: %zu of %zu codewords, %zu locks lost\n", n.c_str(), ok, tried, lost);
    check(tried >= at_least, n + ": enough codewords tried");
    check(ok == tried, n + ": every codeword decodes");
    check(lost <= may_lose, n + ": the lock is kept");
}

// A clock error moves the window by a fixed step each symbol, 0.23 sample at
// 200 ppm on FFT 1024. Without the drift term in the pooled estimate that plan
// lost 285 of 1122 codewords at 150 ppm and 569 at 200 (mode 48), and nearly
// all of mode 8's at 200.
void clock(size_t pi) {
    const airtest::Plan p = plans()[pi];
    for (const int mode : {48, 8})
        for (const double ppm : {-200.0, 100.0, 200.0}) {
            Case c;
            c.ofdm = p.p; c.mode = static_cast<uint8_t>(mode); c.ppm = ppm;
            c.seconds = pi == 4 ? 12.0 : 15.0;
            allDecode(p, c, 2, 20, 0);
        }
}

// With the correction held to 0.15 subcarrier a preamble, whatever the drift
// followed so far, the stream format lost the lock from 3 Hz/s on (SSB) and
// from 22 Hz/s on (FFT 64).
void drifts() {
    struct Row { size_t plan; double rate; };
    for (const Row r : {Row{5, 5.0}, Row{5, -5.0}, Row{1, 5.0}, Row{0, 25.0}, Row{0, -25.0}}) {
        const airtest::Plan p = plans()[r.plan];
        Case c;
        c.ofdm = p.p; c.mode = 8; c.over_db = 9.6; c.drift_hz_s = r.rate; c.seconds = 40.0;
        allDecode(p, c, 2, 100);
    }
}

// One damaged preamble in a drift. Its neighbors are whole, so the lock must
// hold and nothing fail outside the two intervals beside it.
void preambles() {
    struct Row { size_t plan; double rate; };
    for (const Row r : {Row{5, 5.0}, Row{5, 0.0}, Row{0, 25.0}, Row{0, 0.0}})
        for (const Harm h : {Harm::Payload, Harm::Fade, Harm::Misread}) {
            const airtest::Plan p = plans()[r.plan];
            Case c;
            c.sent = AirPreambles::Cadence;   // one of them is damaged
            c.ofdm = p.p; c.mode = 8; c.over_db = 9.6; c.drift_hz_s = r.rate; c.seconds = 30.0;
            const double cap = 0.15 * static_cast<double>(p.p.sample_rate) / static_cast<double>(p.p.fft_size);
            const char* what = h == Harm::Payload ? "missing" : h == Harm::Fade ? "12 dB down" : "misread by a third of a subcarrier";
            for (uint32_t seed = 1; seed <= 2; ++seed) {
                const Out o = runCase(c, seed, h, 6), ref = runCase(c, seed);
                double away = 0.0;   // farthest the correction stands from an undamaged run's
                for (size_t i = 0; i < std::min(o.correction.size(), ref.correction.size()); ++i)
                    away = std::max(away, std::fabs(o.correction[i] - ref.correction[i]));
                const std::string n = nameOf(p, c) + ", preamble 6 " + what;
                std::printf("  %s: %llu of %llu codewords, %llu locks lost, %llu missed, correction off by %.1f Hz at most\n", n.c_str(),
                            static_cast<unsigned long long>(o.st.codewords_ok), static_cast<unsigned long long>(o.st.codewords),
                            static_cast<unsigned long long>(o.st.locks_lost), static_cast<unsigned long long>(o.st.preambles_missed), away);
                check(o.st.locks_lost == 0 && o.st.acquisitions == 1, n + ": the lock is kept");
                check(o.st.codewords >= 40 && o.st.codewords_ok == o.st.codewords, n + ": every codeword decodes");
                check((h == Harm::Payload) == (o.st.preambles_missed == 1), n + ": the preamble is missed only when it is not there");
                // One reading far from what the pilots of every frame say is
                // set down as a bad one: it may move the correction a little.
                if (h == Harm::Misread) check(away < 0.5 * cap, n + ": the misreading moves the correction by half the cap at most");
            }
        }
}

// No drift, at the loss point: the correction moves on the noise of the readings
// alone. Over 24 runs the largest spread of one was 0.032 of a spacing on SSB
// and 0.028 on FFT 64, the same as before a followed drift could widen the step;
// frames fail from 0.25 of a spacing on.
void still() {
    struct Row { size_t plan; int mode; };
    for (const Row r : {Row{5, 48}, Row{5, 8}, Row{0, 48}, Row{0, 8}}) {
        const airtest::Plan p = plans()[r.plan];
        Case c;
        c.ofdm = p.p; c.mode = static_cast<uint8_t>(r.mode); c.over_db = 0.0; c.seconds = 60.0;
        double sd = 0.0;
        size_t lost = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            const Out o = runCase(c, seed);
            sd = std::max(sd, deviation(o.correction));
            lost += static_cast<size_t>(o.st.locks_lost);
        }
        const std::string n = nameOf(p, c) + ", at the loss point";
        const double limit = 0.06 * static_cast<double>(p.p.sample_rate) / static_cast<double>(p.p.fft_size);
        std::printf("  %s: correction wanders by %.4f Hz at most (standard deviation of one run, limit %.4f), %zu locks lost\n",
                    n.c_str(), sd, limit, lost);
        // At the loss point a lock is lost in about one run of 100 (7 of 640).
        check(sd <= limit && lost <= 1, n + ": the correction stays near where it was, one lock lost at most");
    }
}

// Interference over the signal makes the preambles' offset read wrong, the same
// way each time. The first such reading looks like a drift; the second does not
// show the movement that drift predicts, and must not widen the step. When it
// did, the correction went 0.42 of a spacing off and 10 of 24 locks were lost.
void tone() {
    const airtest::Plan p = plans()[0];
    Case c;
    c.ofdm = p.p; c.mode = 8; c.over_db = 6.0; c.seconds = 18.0;
    c.tone_hz = 405.0; c.tone_db = 4.0; c.tone_from = 8.0; c.tone_to = 11.0;
    size_t ok = 0, tried = 0, lost = 0;
    for (uint32_t seed = 201; seed <= 212; ++seed) {
        const Out o = runCase(c, seed);
        ok += static_cast<size_t>(o.st.codewords_ok);
        tried += static_cast<size_t>(o.st.codewords);
        lost += static_cast<size_t>(o.st.locks_lost);
    }
    const std::string n = nameOf(p, c) + ", a tone 4 dB over the signal for 3 s";
    std::printf("  %s: %zu of %zu codewords, %zu locks lost\n", n.c_str(), ok, tried, lost);
    check(lost <= 1, n + ": the locks are kept");
    check(ok * 100 >= tried * 84, n + ": what the tone does not cover decodes");
}

// The ripple of a radio's filter is an echo 25 dB down on either side. Pilots 8
// carriers apart hardly tell it from its image 32 samples away, and with the
// image taken every carrier between them is wrong by -19 dB: the tracker looked
// for images in the wrong place, and lost 229 codewords of 2112 here with one
// compiler's noise, 46 with another's.
void filter() {
    airtest::Plan p = plans()[5];
    struct Row { double off, over, ppm; };
    size_t ok = 0, tried = 0, lost = 0;
    for (const Row& r : {Row{37.0, 6.0, 30.0}, Row{37.0, 6.0, -80.0}, Row{20.0, 6.0, 80.0}, Row{0.0, 6.0, -80.0}})
        for (uint32_t seed = 1; seed <= 3; ++seed) {
            Case c;
            c.ofdm = p.p; c.mode = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_9_10, 1));
            c.over_db = r.over; c.ppm = r.ppm; c.offset_hz = r.off; c.radio = true; c.seconds = 45.0;
            const Out o = runCase(c, seed);
            std::printf("  %.0f Hz off, %+.0f ppm, seed %u: %zu of %zu codewords\n", r.off, r.ppm, seed, static_cast<size_t>(o.st.codewords_ok), static_cast<size_t>(o.st.codewords));
            ok += static_cast<size_t>(o.st.codewords_ok); tried += static_cast<size_t>(o.st.codewords); lost += static_cast<size_t>(o.st.locks_lost);
        }
    std::printf("  in all %zu of %zu codewords, %zu locks lost\n", ok, tried, lost);
    check(tried >= 2000, "enough codewords tried");
    check(ok == tried, "every codeword decodes");
    check(lost == 0, "the lock is kept");
}

// Pilots all 8 carriers apart, no closer pair among them: they tell nothing of
// which of two paths has moved by 32 samples, and neither does the power of the
// data carriers. An echo taken for its image must not take the path the window
// stands on with it. The last two rows lose a frame or so where the echo comes
// up; unless it is held against its image, whatever its strength, they lose a
// third and a sixth.
void images() {
    struct Row { int mode; double snr, echo; uint32_t seeds; double least; };
    const double loss = static_cast<double>(linkModeLossPointDb(14));
    for (const Row& r : {Row{8, 20.0, -26.0, 2, 1.0}, Row{8, 20.0, -15.0, 2, 1.0}, Row{8, 20.0, -8.0, 2, 1.0}, Row{8, 8.0, -10.0, 1, 1.0},
                         Row{25, 26.0, -26.0, 2, 1.0}, Row{25, 26.0, -18.0, 2, 0.95}, Row{14, loss + 6.0, -7.0, 2, 0.92}}) {
        size_t ok = 0, tried = 0, lost = 0;
        for (const long late : {-20L, -14L, -9L, -5L, 5L, 9L, 14L, 20L, 24L, 28L})
            for (uint32_t seed = 1; seed <= r.seeds; ++seed) {
                Case c;
                c.ofdm = ssbOfdm(); c.ofdm.explicit_runs = {run(5, 65)};
                c.mode = static_cast<uint8_t>(r.mode); c.over_db = r.snr - static_cast<double>(linkModeLossPointDb(c.mode));
                c.seconds = 20.0; c.echo_db = r.echo; c.echo_from = 4.0; c.echo_late = late;
                const Out o = runCase(c, seed);
                if (o.st.codewords_ok != o.st.codewords) std::printf("    %ld samples, seed %u: %zu of %zu\n", late, seed, static_cast<size_t>(o.st.codewords_ok), static_cast<size_t>(o.st.codewords));
                ok += static_cast<size_t>(o.st.codewords_ok); tried += static_cast<size_t>(o.st.codewords); lost += static_cast<size_t>(o.st.locks_lost);
            }
        char n[96];
        std::snprintf(n, sizeof n, "mode %d at %.0f dB, an echo of %.0f dB", r.mode, r.snr, r.echo);
        std::printf("  %s: %zu of %zu codewords, %zu locks lost\n", n, ok, tried, lost);
        check(tried >= 250 * r.seeds, std::string(n) + ": enough codewords tried");
        check(static_cast<double>(ok) >= r.least * static_cast<double>(tried) && lost == 0,
              std::string(n) + (r.least < 1.0 ? ": what follows its start decodes" : ": every codeword decodes"));
    }
}

// The delay the pilots can tell apart is N / spacing samples. Where the clock
// moves the window further than half of that between two preambles, the drift
// read from one frame alone has two answers, and the wrong one was taken in a
// third of the frames.
void aliases() {
    struct Row { uint16_t fft; uint8_t spacing; double ppm; int mode; double least; };
    for (const Row& r : {Row{128, 16, 200.0, 48, 0.9}, Row{256, 32, -150.0, 48, 0.8}, Row{128, 16, -200.0, 0, 0.8}}) {
        airtest::Plan p = plans()[0];
        p.p = airtest::ofdmOf(r.fft, 48000, CyclicPrefix::CP_1_8, 0);
        p.p.pilot_spacing = r.spacing;
        Case c;
        c.ofdm = p.p; c.mode = static_cast<uint8_t>(r.mode); c.over_db = 0.5; c.ppm = r.ppm; c.seconds = 8.0;
        size_t ok = 0, tried = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            const Out o = runCase(c, seed);
            ok += static_cast<size_t>(o.st.codewords_ok);
            tried += static_cast<size_t>(o.st.codewords);
        }
        const std::string n = "FFT " + std::to_string(r.fft) + ", a pilot every " + std::to_string(r.spacing) + ", mode " +
                              std::to_string(r.mode) + ", " + std::to_string(static_cast<int>(r.ppm)) + " ppm";
        std::printf("  %s: %zu of %zu codewords\n", n.c_str(), ok, tried);
        check(tried > 0 && static_cast<double>(ok) >= r.least * static_cast<double>(tried), n + ": the drift is read on the right side");
    }
}

// The drift rate comes from the offsets of two preambles and the time between
// them. The offset belongs to the middle of the long symbols: taken from
// anywhere else in the preamble the time is wrong by the short block's pad, 224
// of the 13824 samples between two preambles on SSB, and the rate reads 1.6 % low.
void rate() {
    for (const double hz_s : {2.0, -3.0}) {
        const airtest::Plan p = plans()[5];
        Case c;
        c.ofdm = p.p; c.mode = 8; c.over_db = 50.0; c.drift_hz_s = hz_s; c.seconds = 40.0;
        c.sent = AirPreambles::Cadence;
        const Out o = runCase(c, 1);
        double worst = 0.0;
        for (size_t i = 8; i < o.rate.size(); ++i) worst = std::max(worst, std::fabs(o.rate[i] / hz_s - 1.0));
        const std::string n = nameOf(p, c) + ", clean";
        std::printf("  %s: rate read within %.3f %% from the ninth frame on\n", n.c_str(), 100.0 * worst);
        check(o.rate.size() > 15 && o.st.locks_lost == 0, n + ": one lock");
        check(worst < 0.005, n + ": the rate is the carrier's");
    }
}

// The frames held while the receiver tuned in went through the resampler at the
// ratio of that time. Their window error is not the loop's doing, and a new
// ratio does not reach them: a loop that runs on them winds up.
void held() {
    for (const size_t pi : {size_t{0}, size_t{3}, size_t{4}})
        for (const bool by_reads : {true, false}) for (const double ppm : {150.0, -150.0}) {
            const airtest::Plan p = plans()[pi];
            Case c;
            c.ofdm = p.p; c.mode = 48; c.over_db = 6.0; c.ppm = ppm; c.afc = true; c.told = false; c.chunk = 480;
            c.by_reads = by_reads;
            c.seconds = pi == 0 ? 60.0 : 20.0;
            const Out o = runCase(c, 1);
            double most = 0.0;
            for (const double v : o.clock) most = std::max(most, std::fabs(v));
            const double end = o.clock.empty() ? 0.0 : o.clock.back();
            const std::string n = nameOf(p, c) + ", resampler on" + (by_reads ? ", by the second reads" : "");
            std::printf("  %s: %zu frames at the lock, %zu of them held, clock %.1f ppm there, %.1f at most, %.1f at the end\n",
                        n.c_str(), o.frames_at_lock, o.held_at_lock, o.clock_at_lock, most, end);
            check(o.st.acquisitions == 1 && o.st.locks_lost == 0, n + ": one lock");
            check(o.held_at_lock >= (by_reads ? 5u : 3u) && o.frames_at_lock == o.held_at_lock, n + ": the lock comes with its held frames");
            check(o.clock_at_lock == 0.0, n + ": the loop has not run on them");
        }
}

// The clock loop on: its resampler takes the clock error out and leaves the
// signal as it was, out to the edges of the band and at every place between two
// samples. With a 4-tap interpolator 64-QAM 2/3 lost 3 to 18 of 100 codewords here.
void loop() {
    for (const size_t pi : {size_t{3}, size_t{4}})
        for (const double ppm : {5.0, -100.0}) {
            Case c;
            c.ofdm = plans()[pi].p; c.mode = 20; c.ppm = ppm; c.afc = true; c.told = false; c.chunk = 480;
            c.over_db = 38.0 - static_cast<double>(linkModeLossPointDb(20));
            c.seconds = 25.0;
            allDecode(plans()[pi], c, 1, 500);
        }
}

int measure(int argc, char** argv) {
    if (argc < 10) { std::printf("measure PLAN MODE OVER_DB PPM DRIFT AFC RUNS SECONDS [SEED]\n"); return 2; }
    Case c;
    const airtest::Plan p = plans()[static_cast<size_t>(std::atoi(argv[2]))];
    c.ofdm = p.p;
    c.mode = static_cast<uint8_t>(std::atoi(argv[3]));
    c.over_db = std::atof(argv[4]);
    c.ppm = std::atof(argv[5]);
    c.drift_hz_s = std::atof(argv[6]);
    c.afc = std::atoi(argv[7]) != 0;
    const int runs = std::atoi(argv[8]);
    c.seconds = std::atof(argv[9]);
    const uint32_t seed0 = argc > 10 ? static_cast<uint32_t>(std::atoi(argv[10])) : 1u;
    if (argc > 11) c.pool_db = static_cast<float>(std::atof(argv[11]));
    if (argc > 12) c.ahead = std::atoi(argv[12]) != 0;
    const CarrierLinkConfig cfg = configOf(c);
    const size_t S = carrierFrameSamples(cfg) / cfg.ofdm.symbolLength();
    size_t ok = 0, tried = 0, sent = 0, lost = 0, missed = 0, retunes = 0, realigned = 0;
    double sd = 0.0, sr = 0.0;
    std::map<uint32_t, size_t> fails, first;
    const uint32_t every = cfg.air.preamble_every_frames;
    for (int r = 0; r < runs; ++r) {
        const Out o = runCase(c, seed0 + static_cast<uint32_t>(r));
        sd += deviation(o.correction) / runs;
        sr += deviation(o.rate) / runs;
        ok += static_cast<size_t>(o.st.codewords_ok);
        tried += static_cast<size_t>(o.st.codewords);
        sent += o.sent;
        lost += static_cast<size_t>(o.st.locks_lost);
        missed += static_cast<size_t>(o.st.preambles_missed);
        retunes += static_cast<size_t>(o.st.drift_retunes);
        realigned += static_cast<size_t>(o.st.window_realigned);
        for (size_t i = 0; i < o.frames.size(); ++i)
            if (o.frames[i].stream.failed) {
                fails[static_cast<uint32_t>(i) % every] += o.frames[i].stream.failed;
                if (i < 4 * every) first[static_cast<uint32_t>(i)] += o.frames[i].stream.failed;
            }
    }
    std::printf("%s mode %d +%.2f dB %+.0f ppm %.2f Hz/s afc %d (S %zu, sym %zu, preamble every %u): ok %zu of %zu tried, %zu sent, "
                "lost %zu, missed %zu, retunes %zu, realigned %zu, correction sd %.4f Hz, rate sd %.4f Hz/s\n",
                p.name, c.mode, c.over_db, c.ppm, c.drift_hz_s, c.afc ? 1 : 0, S,
                cfg.ofdm.symbolLength(), every, ok, tried, sent, lost, missed, retunes, realigned, sd, sr);
    if (!fails.empty()) {
        std::printf("  failed by frame since a preamble:");
        for (const auto& f : fails) std::printf(" %u:%zu", f.first, f.second);
        std::printf("\n  failed by frame of the run (first four intervals):");
        for (const auto& f : first) std::printf(" %u:%zu", f.first, f.second);
        std::printf("\n");
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    if (what == "measure") return measure(argc, argv);
    if (what == "clock" && argc > 2) clock(static_cast<size_t>(std::atoi(argv[2])));
    else if (what == "drift") drifts();
    else if (what == "preambles") preambles();
    else if (what == "still") still();
    else if (what == "tone") tone();
    else if (what == "aliases") aliases();
    else if (what == "filter") filter();
    else if (what == "images") images();
    else if (what == "rate") rate();
    else if (what == "held") held();
    else if (what == "loop") loop();
    else { std::printf("no section '%s'\n", what.c_str()); return 2; }
    std::printf("%s: %d checks, %d failed\n", what.c_str(), g_checks, g_failures);
    return g_failures ? 1 : 0;
}
