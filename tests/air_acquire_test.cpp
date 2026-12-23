// air_acquire_test: the thresholds of the frame counter decision, and the
// decisions from pilot values to a confirmed lock, on made pilot values (sign,
// channel, and noise; no OFDM).
//
//   air_acquire_test                     every section (several minutes)
//   air_acquire_test thresholds          the closed-form thresholds
//   air_acquire_test plan I              every decision case on plan I (0 .. 5)
//   air_acquire_test deep I RUNS SEED    RUNS tune-ins at -7.37 dB on plan I;
//                                        parts with different seeds are independent
//
// The level is Es/N0 per data cell; a pilot is 3 dB above a data cell.
#include "air_acquire.hpp"
#include "air_pilots.hpp"
#include "link_frame.hpp"
#include "ofdm.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_fail = 0;
int g_checks = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

// -------------------------------------------------------------------------
// The plans: the four every threshold was measured on, then two that are not
// in the table of known seeds.
// -------------------------------------------------------------------------
OFDMParams mk(uint16_t fft, uint32_t fs, CyclicPrefix cp, uint32_t cps) {
    OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = fs;
    p.cyclic_prefix = cp;
    p.cp_samples = cps;
    p.target_bw_hz = 0.f;
    p.modulation = Modulation::QPSK;
    return p;
}

OFDMParams ssbPlan() {   // two runs of 38
    OFDMParams p = mk(256, 8000, CyclicPrefix::CP_1_8, 32);
    CarrierRun a; a.first_freq = -38; a.count = 38;
    CarrierRun b; b.first_freq = 1; b.count = 38;
    p.explicit_runs = {a, b};
    return p;
}

OFDMParams ssbOneRun() {   // one run of 77
    OFDMParams p = mk(256, 8000, CyclicPrefix::CP_1_8, 0);
    CarrierRun a; a.first_freq = -38; a.count = 77;
    p.explicit_runs = {a};
    return p;
}

constexpr size_t kPlans = 6;
constexpr size_t kMeasuredPlans = 4;

struct Named { const char* name; OFDMParams p; uint32_t P_pre; };

// Symbol durations of the padded preamble, at the length of the mode 48 floor.
uint32_t preambleSymbols(const OFDMParams& p) {
    return static_cast<uint32_t>(kAirPreambleShortSymbols + linkPreambleLongSymsFor(48, p));
}

Named planAt(size_t i) {
    switch (i) {
    case 0: return {"FFT 64 at 12 kHz", mk(64, 12000, CyclicPrefix::CP_1_8, 8), 4};
    case 1: return {"SSB (two runs of 38)", ssbPlan(), 1};
    case 2: return {"FFT 128 at 24 kHz", mk(128, 24000, CyclicPrefix::CP_1_8, 16), 8};
    case 3: return {"FFT 256 at 48 kHz", mk(256, 48000, CyclicPrefix::CP_1_8, 0), 8};
    case 4: return {"FFT 1024 at 48 kHz", mk(1024, 48000, CyclicPrefix::CP_1_8, 0), 8};
    default: return {"SSB (one run of 77)", ssbOneRun(), 1};
    }
}

std::shared_ptr<const AirPilotPlan> planOf(const OFDMParams& p) {
    auto q = std::make_shared<AirPilotPlan>();
    std::string why;
    if (!makeAirPilotPlan(p, *q, why)) {
        std::printf("  plan refused: %s\n", why.c_str());
        std::exit(2);
    }
    return q;
}

// -------------------------------------------------------------------------
// Thresholds
// -------------------------------------------------------------------------
void testThresholds() {
    std::printf("=== counter thresholds ===\n");
    // The measured 1 - 1e-4 quantiles on noise, K = 2, 3, 4.
    const double coherent[kMeasuredPlans][3] = {{0.6424, 0.5350, 0.4676}, {0.5664, 0.4618, 0.4019},
                                                {0.4577, 0.3683, 0.3163}, {0.2606, 0.2034, 0.1703}};
    const double sub_block[kMeasuredPlans][3] = {{0.1957, 0.1798, 0.1654}, {0.1843, 0.1622, 0.1514},
                                                 {0.1618, 0.1378, 0.1265}, {0.1061, 0.0882, 0.0795}};
    const int want_points[kMeasuredPlans] = {17, 15, 15, 19};
    double hi = -1.0, lo = 1.0, control_hi = -1.0;
    for (size_t i = 0; i < kMeasuredPlans; ++i) {
        const Named n = planAt(i);
        const auto plan = planOf(n.p);
        const AirSlipGrid g = airSlipGrid(*plan);
        check(g.points == want_points[i], std::string(n.name) + ": slip points " + std::to_string(g.points));
        const size_t blocks = plan->symbols / kSubBlockSymbols;
        for (size_t form = 0; form < 2; ++form)
            for (size_t K = 2; K <= 4; ++K) {
                const double table = (form == 0 ? coherent : sub_block)[i][K - 2];
                const size_t terms = form == 0 ? K : K * blocks;
                const double t = airCounterThreshold(plan->pilots, terms, static_cast<size_t>(g.points));
                const double rel = t / table - 1.0;
                hi = std::max(hi, rel);
                lo = std::min(lo, rel);
                std::printf("  %-22s %s K %zu: table %.4f, closed form %.4f (%+.2f %%)\n", n.name,
                            form == 0 ? "tauJ" : "tauN", K, table, t, 100.0 * rel);
                check(rel <= 0.035 && rel >= -0.02, std::string(n.name) + ": threshold against the table");
                // Control: without the union over the slips the value must not pass the same gate.
                const double one = airCounterThreshold(plan->pilots, terms, 1) / table - 1.0;
                control_hi = std::max(control_hi, one);
            }
    }
    std::printf("  worst: %+.2f %% above, %+.2f %% below the table\n", 100.0 * hi, 100.0 * lo);
    std::printf("  control (one slip point): highest is %+.2f %% against the table\n", 100.0 * control_hi);
    check(control_hi < -0.02, "control: one slip point lands under every table value");

    // On noise the threshold passes about 2 of 20,000 decisions at most.
    const auto plan = planOf(planAt(3).p);
    const AirSlipGrid g = airSlipGrid(*plan);
    const double tau = airCounterThreshold(plan->pilots, 2, static_cast<size_t>(g.points));
    std::mt19937 rng(0x5448u);
    std::normal_distribution<double> nd;
    std::vector<PilotValues> e(2, PilotValues(plan->pilots));
    int passes = 0;
    double top = 0.0;
    for (int draw = 0; draw < 20000; ++draw) {
        for (auto& v : e)
            for (auto& z : v) {
                const double re = nd(rng);
                const double im = nd(rng);
                z = {re, im};
            }
        const double x = decideCounter(*plan, e, g.dmax, g.step).x;
        top = std::max(top, x);
        if (x >= tau) ++passes;
    }
    std::printf("  noise, FFT 256, K 2: %d of 20000 pass tau %.4f (largest x %.4f)\n", passes, tau, top);
    check(passes <= 10, "noise passes at K 2");
}

// -------------------------------------------------------------------------
// Made pilot values
// -------------------------------------------------------------------------
constexpr double kPilotBoostDb = 3.0;
constexpr double kLossPointLess3Db = -7.37;
constexpr double kHighSnrDb = 30.0;
constexpr double kPi2 = 6.283185307179586;

// The legal words a test sends: version 0 and a defined mode.
std::vector<uint8_t> legalWords() {
    std::vector<uint8_t> out;
    for (int m = 0; m < 256; ++m) {
        unsigned mode = 0, version = 0;
        airWordDecode(static_cast<uint8_t>(m), mode, version);
        if (version == 0 && linkMode(static_cast<uint8_t>(mode))) out.push_back(static_cast<uint8_t>(m));
    }
    return out;
}

struct Signal {
    std::shared_ptr<const AirPilotPlan> plan;
    std::mt19937 rng{1};
    std::normal_distribution<double> nd;
    std::vector<std::complex<double>> h;   // one static path gain a pilot
    double amp = 1.0, sd = 0.0;
    uint8_t word = 192;
    uint32_t f0 = 0;                       // frame counter of frame 0
    double slip = 0.0;                     // samples per S symbols the window moves
    size_t p_pre = 0;                      // frames between preambles; 0: the stream holds none
    size_t pre_symbols = 0;                // symbol durations of one preamble
    size_t word_from = static_cast<size_t>(-1);   // symbol from which `word_after` is sent
    uint8_t word_after = 0;
    size_t jump_frame = static_cast<size_t>(-1);  // frame from which the counter is off by `jump`
    uint32_t jump = 0;
    bool noise_only = false;
    size_t scramble_from = static_cast<size_t>(-1);   // frame from which each pilot's phase is redrawn
    size_t scramble_every = kSubBlockSymbols;          // symbols a drawn phase lasts, counted in the frame
    std::vector<std::complex<double>> scramble;

    Signal(std::shared_ptr<const AirPilotPlan> p, uint64_t seed, double snr_db) : plan(std::move(p)) {
        std::seed_seq seq{static_cast<uint32_t>(seed), static_cast<uint32_t>(seed >> 32), 0x4143u};
        rng.seed(seq);
        amp = std::pow(10.0, kPilotBoostDb / 20.0);
        sd = std::sqrt(std::pow(10.0, -snr_db / 10.0) / 2.0);
        h.resize(plan->pilots);
        for (auto& g : h) g = std::polar(1.0, kPi2 * static_cast<double>(rng() >> 8) / 16777216.0);
    }

    // Symbol m of the stream.
    PilotValues at(size_t m) {
        const size_t S = plan->symbols;
        const uint32_t s = static_cast<uint32_t>(m % S);
        const size_t i = m / S;
        const uint32_t f = f0 + static_cast<uint32_t>(i) + (i >= jump_frame ? jump : 0u);
        const uint8_t w = m >= word_from ? word_after : word;
        PilotValues q(plan->pilots);
        if (i >= scramble_from && s % scramble_every == 0) {
            scramble.resize(plan->pilots);
            for (auto& g : scramble) g = std::polar(1.0, kPi2 * static_cast<double>(rng() >> 8) / 16777216.0);
        }
        for (size_t k = 0; k < plan->pilots; ++k) {
            const double re = nd(rng);
            const double im = nd(rng);
            q[k] = std::complex<double>(re * sd, im * sd);
            if (noise_only) continue;
            // Symbol durations since symbol 0, the preambles between included.
            const size_t j = m + (p_pre ? i / p_pre * pre_symbols : 0);
            const double turn = kPi2 * plan->stream_bin[k] * slip * (static_cast<double>(j) / static_cast<double>(S)) /
                                static_cast<double>(plan->fft_size);
            std::complex<double> v = h[k] * std::polar(amp * airPilotSign(*plan, w, f, s, k), turn);
            if (i >= scramble_from) v *= scramble[k];
            q[k] += v;
        }
        return q;
    }
};

struct Outcome {
    AirAcquire::Status status = AirAcquire::Status::Running;
    size_t symbols = 0;                      // symbols pushed
    size_t word_at = 0, counter_at = 0;      // symbols pushed when each became known; 0 = never
    CarrierAcquireInfo info;
};

// Run one attempt. `first` is the stream symbol given as symbol 0.
Outcome attempt(AirAcquire& acq, Signal& sig, size_t first = 0) {
    Outcome o;
    acq.reset();
    const size_t limit = (kAirAcquireEndFrames + 2) * sig.plan->symbols;
    while (o.status == AirAcquire::Status::Running && o.symbols < limit) {
        o.status = acq.push(sig.at(first + o.symbols));
        ++o.symbols;
        if (!o.word_at && acq.info().word_known) o.word_at = o.symbols;
        if (!o.counter_at && acq.info().counter_known) o.counter_at = o.symbols;
    }
    o.info = acq.info();
    return o;
}

const char* failName(CarrierAcquireFail f) {
    static const char* n[] = {"None", "WordDeadline", "CounterDeadline", "CounterOffPreamble", "CounterDisagrees",
                              "WordDisagrees", "RepeatDeadline", "Timing", "PreambleAbsent", "SamplesLost", "Requested"};
    return n[static_cast<int>(f)];
}

// -------------------------------------------------------------------------
// (1) Tune-ins at 3 dB under the loss point
// -------------------------------------------------------------------------
struct Times {
    std::vector<double> v;
    std::string text() const {
        if (v.empty()) return "none";
        std::vector<double> t = v;
        std::sort(t.begin(), t.end());
        double sum = 0.0;
        for (double x : t) sum += x;
        const auto at = [&](double q) { return t[std::min(t.size() - 1, static_cast<size_t>(q * static_cast<double>(t.size())))]; };
        char buf[160];
        std::snprintf(buf, sizeof buf, "mean %.2f, median %.2f, p90 %.2f, p99 %.2f, max %.2f", sum / static_cast<double>(t.size()),
                      at(0.5), at(0.9), at(0.99), t.back());
        return buf;
    }
};

void testTuneIns(size_t index, size_t runs, uint64_t seed) {
    const Named n = planAt(index);
    const auto plan = planOf(n.p);
    const std::vector<uint8_t> words = legalWords();
    AirAcquire acq(plan, n.P_pre, preambleSymbols(n.p));
    std::mt19937 pick(static_cast<uint32_t>(seed * 2654435761u + index));
    Times word, counter, confirmed;
    size_t ok = 0, wrong_word = 0, wrong_counter = 0;
    size_t fails[11] = {};
    const double S = static_cast<double>(plan->symbols);
    for (size_t r = 0; r < runs; ++r) {
        Signal sig(plan, (seed << 32) ^ (static_cast<uint64_t>(index) << 24) ^ r, kLossPointLess3Db);
        sig.word = words[pick() % words.size()];
        sig.f0 = n.P_pre * (pick() % (kPilotSuperframeFrames / n.P_pre));
        const Outcome o = attempt(acq, sig);
        unsigned mode = 0, version = 0;
        airWordDecode(sig.word, mode, version);
        if (o.info.word_known && o.info.mode != mode) ++wrong_word;
        if (o.info.counter_known && o.info.counter != sig.f0) ++wrong_counter;
        if (o.word_at) word.v.push_back(static_cast<double>(o.word_at) / S);
        if (o.counter_at) counter.v.push_back(static_cast<double>(o.counter_at) / S);
        if (o.status == AirAcquire::Status::Confirmed) {
            ++ok;
            confirmed.v.push_back(static_cast<double>(o.symbols) / S);
        } else {
            ++fails[static_cast<int>(o.info.last_fail)];
        }
    }
    std::printf("  %s, %.2f dB, %zu tune-ins (seed %llu): %zu confirmed, %zu wrong word, %zu wrong counter\n", n.name,
                kLossPointLess3Db, runs, static_cast<unsigned long long>(seed), ok, wrong_word, wrong_counter);
    for (int f = 0; f < 11; ++f)
        if (fails[f]) std::printf("    not confirmed, %s: %zu\n", failName(static_cast<CarrierAcquireFail>(f)), fails[f]);
    if (ok == runs)
        std::printf("    share not confirmed: under %.2f %% at 95 %% confidence\n", 100.0 * 3.0 / static_cast<double>(runs));
    std::printf("    frames to word:      %s\n", word.text().c_str());
    std::printf("    frames to counter:   %s\n", counter.text().c_str());
    std::printf("    frames to confirmed: %s\n", confirmed.text().c_str());
    check(wrong_word == 0 && wrong_counter == 0, std::string(n.name) + ": no wrong word or counter");
    check(ok == runs, std::string(n.name) + ": every tune-in confirmed");
}

// -------------------------------------------------------------------------
// Tune-ins under a clock offset: the values are not rewritten, so both counter
// decisions search the slip, each boundary at its own.
// -------------------------------------------------------------------------
void testClockTuneIns(size_t index, double ppm) {
    const Named n = planAt(index);
    const auto plan = planOf(n.p);
    const std::vector<uint8_t> words = legalWords();
    const AirSlipGrid g = airSlipGrid(*plan);
    AirAcquire acq(plan, n.P_pre, preambleSymbols(n.p));
    std::mt19937 pick(static_cast<uint32_t>(0x434Cu + index));
    const size_t runs = 200;
    const double slip = ppm * 1e-6 * static_cast<double>(plan->symbols * plan->symbol_samples);
    size_t ok = 0, wrong_word = 0, wrong_counter = 0;
    double worst_first = 0.0, worst_again = 0.0;
    for (size_t r = 0; r < runs; ++r) {
        Signal sig(plan, 0xA00000000ull + (static_cast<uint64_t>(index) << 24) + (ppm > 0 ? 0u : 100000u) + r, -4.37);
        sig.word = words[pick() % words.size()];
        sig.f0 = n.P_pre * (pick() % (kPilotSuperframeFrames / n.P_pre));
        sig.slip = slip;
        sig.p_pre = n.P_pre;
        sig.pre_symbols = preambleSymbols(n.p);
        const Outcome o = attempt(acq, sig);
        unsigned mode = 0, version = 0;
        airWordDecode(sig.word, mode, version);
        wrong_word += o.info.word_known && o.info.mode != mode;
        wrong_counter += o.info.counter_known && o.info.counter != sig.f0;
        if (o.status != AirAcquire::Status::Confirmed) continue;
        ++ok;
        worst_first = std::max(worst_first, std::fabs(o.info.slip_samples - slip));
        worst_again = std::max(worst_again, std::fabs(o.info.slip_again_samples - slip));
    }
    const double factor = static_cast<double>(plan->symbols + preambleSymbols(n.p)) / static_cast<double>(plan->symbols);
    std::printf("  %s %+4.0f ppm at -4.37 dB, %zu tune-ins: %zu confirmed, %zu wrong word, %zu wrong counter; slip %+.3f "
                "of dmax %.3f (with a preamble %+.3f), worst error %.3f and %.3f of a step %.3f\n",
                n.name, ppm, runs, ok, wrong_word, wrong_counter, slip, g.dmax, factor * slip, worst_first, worst_again,
                g.step);
    check(ok == runs && wrong_word == 0 && wrong_counter == 0,
          std::string(n.name) + ": every tune-in under a clock offset confirmed, none wrong");
}

// What the grid's step costs: noiseless boundaries at every slip between grid
// points, over the windows a decision can take.
void testGridLoss(size_t index) {
    const Named n = planAt(index);
    const auto plan = planOf(n.p);
    const AirSlipGrid g = airSlipGrid(*plan);
    const size_t P = plan->pilots;
    const double factor = static_cast<double>(plan->symbols + preambleSymbols(n.p)) / static_cast<double>(plan->symbols);
    double worst = 0.0, worst_alone = 0.0;
    for (size_t K = 1; K <= kAirCounterMaxBoundaries; ++K)
        for (size_t first = 0; first < n.P_pre; ++first) {
            std::vector<double> f;
            for (size_t b = first; b < first + K; ++b) f.push_back((b + 1) % n.P_pre == 0 ? factor : 1.0);
            for (int t = 0; t <= 100; ++t) {
                const double d = (static_cast<double>(t) / 100.0 - 0.5) * g.step;   // about the grid point 0
                std::vector<PilotValues> e(K, PilotValues(P));
                for (size_t b = 0; b < K; ++b)
                    for (size_t k = 0; k < P; ++k)
                        e[b][k] = static_cast<double>(plan->signatureSign(first + b, k)) *
                                  std::polar(1.0, kPi2 * plan->stream_bin[k] * f[b] * d / static_cast<double>(plan->fft_size));
                const AirCounterDecision r = decideCounter(*plan, e, g.dmax, g.step, static_cast<int>(first), nullptr, &f);
                const double loss = 1.0 - r.x;
                if (K >= kAirCounterMinBoundaries) worst = std::max(worst, loss);
                else worst_alone = std::max(worst_alone, loss);
            }
        }
    std::printf("  %s: preamble factor %.3f, worst loss between grid points %.2f %% over 2 to 4 boundaries, %.2f %% on "
                "one boundary\n", n.name, factor, 100.0 * worst, 100.0 * worst_alone);
    check(worst < 0.05, std::string(n.name) + ": the step costs under 5 %");
}

// -------------------------------------------------------------------------
// (2), (4) to (7), and the two other ways in: payload and timing
// -------------------------------------------------------------------------
void testRules(size_t index) {
    const Named n = planAt(index);
    const std::string name = n.name;
    const auto plan = planOf(n.p);
    const size_t S = plan->symbols;
    AirAcquire acq(plan, n.P_pre, preambleSymbols(n.p));
    using Status = AirAcquire::Status;

    // (2) High SNR: the word at the end of frame 0, the counter at the end of
    // frame 2, confirmed at the last symbol of frame 4.
    const uint8_t words[4] = {11, 54, 192, airWordEncode(51, 0)};
    for (int i = 0; i < 4; ++i) {
        Signal sig(plan, 100u + static_cast<uint64_t>(i), kHighSnrDb);
        sig.word = words[i];
        const uint32_t starts[4] = {0, 1, 2, 7};
        sig.f0 = n.P_pre * starts[i] % kPilotSuperframeFrames;
        if (i == 3) sig.f0 = static_cast<uint32_t>(kPilotSuperframeFrames) - n.P_pre;   // over the wrap
        const Outcome o = attempt(acq, sig);
        unsigned mode = 0, version = 0;
        airWordDecode(words[i], mode, version);
        check(version == 0 && linkMode(static_cast<uint8_t>(mode)), name + ": test word is legal");
        check(o.status == Status::Confirmed && o.info.mode == mode && o.info.counter == sig.f0 &&
                  acq.frame0Counter() == sig.f0,
              name + ": high SNR confirms the word and the counter sent");
        check(o.word_at == S && o.counter_at == 3 * S && o.symbols == 5 * S && o.info.frames_read == 5,
              name + ": word after 1 frame, counter after 3, confirmed after 5 (" + std::to_string(o.word_at) + ", " +
                  std::to_string(o.counter_at) + ", " + std::to_string(o.symbols) + " symbols)");
        check(acq.push(sig.at(o.symbols)) == Status::Confirmed, name + ": a confirmed attempt stays confirmed");
        check(acq.failTiming() == Status::Failed && acq.info().last_fail == CarrierAcquireFail::Timing,
              name + ": the timing check can refuse a confirmed lock");
    }

    // A word of the legal set whose mode no table entry defines is not declared.
    {
        unsigned mode = 0, version = 0;
        airWordDecode(253, mode, version);
        check(version == 0 && !linkMode(static_cast<uint8_t>(mode)), name + ": word 253 names an undefined mode");
        Signal sig(plan, 150u, kHighSnrDb);
        sig.word = 253;
        const Outcome o = attempt(acq, sig);
        check(!o.info.word_known && o.info.last_fail == CarrierAcquireFail::WordDeadline,
              name + ": an undefined mode is not declared (" + failName(o.info.last_fail) + ")");
    }

    // (4) A start counter that puts no preamble at frame 0.
    if (n.P_pre > 1) {
        for (const uint32_t off : {1u, n.P_pre - 1}) {
            Signal sig(plan, 200u + off, kHighSnrDb);
            sig.f0 = n.P_pre + off;
            const Outcome o = attempt(acq, sig);
            check(o.status == Status::Failed && o.info.last_fail == CarrierAcquireFail::CounterOffPreamble &&
                      o.symbols == 3 * S,
                  name + ": counter off the preamble interval (" + failName(o.info.last_fail) + ")");
        }
    }

    // (5) Values shifted by one symbol, either way: no word.
    for (const size_t first : {static_cast<size_t>(1), S - 1}) {
        for (const double snr : {kHighSnrDb, -4.37}) {
            Signal sig(plan, 300u + first, snr);
            const Outcome o = attempt(acq, sig, first);
            check(!o.info.word_known && o.status == Status::Failed,
                  name + ": no word when shifted by a symbol (" + failName(o.info.last_fail) + ")");
        }
    }

    // (6) The word changes on the symbol after it was declared.
    AirAcquire mutant(plan, n.P_pre, preambleSymbols(n.p));
    mutant.reuseFirstWordForTest();
    size_t mutant_confirmed = 0;
    for (const uint8_t other : {static_cast<uint8_t>(54), static_cast<uint8_t>(11)}) {
        Signal sig(plan, 400u + other, kHighSnrDb);
        sig.word = 192;
        sig.word_from = S;
        sig.word_after = other;
        const Outcome o = attempt(acq, sig);
        check(o.word_at == S && o.status == Status::Failed && o.info.last_fail == CarrierAcquireFail::WordDisagrees,
              name + ": a word that changes is not confirmed (" + failName(o.info.last_fail) + ")");
        Signal again(plan, 400u + other, kHighSnrDb);
        again.word = 192;
        again.word_from = S;
        again.word_after = other;
        if (attempt(mutant, again).status == Status::Confirmed) ++mutant_confirmed;
    }
    // Control: reading the word again from the first accumulator confirms case (6).
    std::printf("  %s: control, second read from the first accumulator confirms %zu of 2 changed words\n", name.c_str(),
                mutant_confirmed);
    check(mutant_confirmed == 2, name + ": the control must confirm a changed word");

    // (7) The counter jumps after frame 2.
    for (const uint32_t jump : {1u, 17u}) {
        Signal sig(plan, 500u + jump, kHighSnrDb);
        sig.f0 = n.P_pre;
        sig.jump_frame = 3;
        sig.jump = jump;
        const Outcome o = attempt(acq, sig);
        check(o.status == Status::Failed && o.info.last_fail == CarrierAcquireFail::CounterDisagrees,
              name + ": a counter jump is not confirmed (" + failName(o.info.last_fail) + ")");
        size_t confirmed = 0;
        for (uint64_t r = 0; r < 20; ++r) {
            Signal low(plan, 600u + jump * 100u + r, kLossPointLess3Db);
            low.f0 = n.P_pre;
            low.jump_frame = 3;
            low.jump = jump;
            if (attempt(acq, low).status == Status::Confirmed) ++confirmed;
        }
        check(confirmed == 0, name + ": a counter jump at -7.37 dB is never confirmed");
    }

    // Frames that carry the word but no usable boundary (a new phase on every
    // pilot every sub-block): from the start, no counter; from frame 3 on, a
    // counter that is never decided again.
    {
        Signal sig(plan, 650u, kHighSnrDb);
        sig.scramble_from = 0;
        const Outcome o = attempt(acq, sig);
        check(o.info.word_known && o.info.last_fail == CarrierAcquireFail::CounterDeadline &&
                  o.symbols == kAirCounterDeadlineFrames * S + 1,
              name + ": no counter ends at 12 S (" + failName(o.info.last_fail) + ")");
        Signal later(plan, 660u, kHighSnrDb);
        later.scramble_from = 3;
        const Outcome p = attempt(acq, later);
        check(p.info.counter_known && p.info.last_fail == CarrierAcquireFail::RepeatDeadline &&
                  p.symbols == kAirRepeatDeadlineFrames * S + 1,
              name + ": no second counter ends at 18 S (" + failName(p.info.last_fail) + ")");
    }

    // Measured, not gated: a new phase on every pilot every frame. Boundaries
    // then carry no counter, but the sub-blocks of one boundary are equal, so
    // the sub-block statistic equals the coherent one and meets a threshold
    // made for independent sub-blocks.
    {
        size_t counters = 0, confirmed = 0;
        for (uint64_t r = 0; r < 200; ++r) {
            Signal sig(plan, 6000u + r, kHighSnrDb);
            sig.scramble_from = 0;
            sig.scramble_every = S;
            const Outcome o = attempt(acq, sig);
            counters += o.counter_at != 0;
            confirmed += o.status == Status::Confirmed;
        }
        std::printf("  %s: phases new every frame, 200 attempts: %zu read a counter, %zu confirmed\n", name.c_str(),
                    counters, confirmed);
    }

    // A decoded codeword confirms once word and counter are known, not before.
    {
        Signal sig(plan, 700u, kHighSnrDb);
        sig.f0 = 0;
        acq.reset();
        bool early = false;
        for (size_t m = 0; m < 3 * S; ++m) {
            if (m + 1 < 3 * S) early = early || acq.confirmByPayload() != Status::Running;
            acq.push(sig.at(m));
        }
        check(!early, name + ": no confirmation by payload before the counter is known");
        check(acq.confirmByPayload() == Status::Confirmed, name + ": payload confirms when word and counter are known");
    }

    // A clock offset: the decision reports the slip, and the values rewritten
    // without it still confirm.
    for (const double ppm : {200.0, -200.0}) {
        Signal sig(plan, 800u, kHighSnrDb);
        sig.slip = ppm * 1e-6 * static_cast<double>(S * plan->symbol_samples);
        sig.p_pre = n.P_pre;
        sig.pre_symbols = preambleSymbols(n.p);
        acq.reset();
        std::vector<std::vector<PilotValues>> kept;
        double rate = 0.0;   // samples a symbol taken out of the values
        const auto referenced = [&](PilotValues q, size_t m) {
            const size_t j = m + m / S / n.P_pre * preambleSymbols(n.p);
            for (size_t k = 0; k < plan->pilots; ++k)
                q[k] *= std::polar(1.0, -kPi2 * plan->stream_bin[k] * rate * static_cast<double>(j) /
                                            static_cast<double>(plan->fft_size));
            return q;
        };
        std::vector<PilotValues> raw;
        Status st = Status::Running;
        bool rewritten = false;
        for (size_t m = 0; st == Status::Running && m < 21 * S; ++m) {
            raw.push_back(sig.at(m));
            st = acq.push(referenced(raw.back(), m));
            if (!rewritten && acq.info().counter_known) {
                rate = acq.info().slip_samples / static_cast<double>(S);
                kept.clear();
                for (size_t j = 0; j <= m; ++j) {
                    if (j % S == 0) kept.emplace_back();
                    kept.back().push_back(referenced(raw[j], j));
                }
                acq.replaceStored(kept);
                rewritten = true;
            }
        }
        check(st == Status::Confirmed && acq.info().counter == 0, name + ": confirms with a 200 ppm clock offset");
        check(std::fabs(acq.info().slip_samples - sig.slip) <= 0.25 * airSlipGrid(*plan).step,
              name + ": slip " + std::to_string(acq.info().slip_samples) + " against " + std::to_string(sig.slip));
        check(rewritten && std::fabs(acq.info().slip_again_samples) <= 0.25 * airSlipGrid(*plan).step,
              name + ": the second decision reads no slip left after the rewrite (" +
                  std::to_string(acq.info().slip_again_samples) + ")");
    }
}

// -------------------------------------------------------------------------
// (3) Noise only
// -------------------------------------------------------------------------
void testNoise(size_t index) {
    const Named n = planAt(index);
    const auto plan = planOf(n.p);
    AirAcquire acq(plan, n.P_pre, preambleSymbols(n.p));
    const size_t attempts = 2000, S = plan->symbols;
    size_t confirmed = 0, at_deadline = 0, off_preamble = 0, counters = 0, words = 0;
    for (size_t r = 0; r < attempts; ++r) {
        Signal sig(plan, 0x900000000ull + (static_cast<uint64_t>(index) << 24) + r, 0.0);
        sig.noise_only = true;
        const Outcome o = attempt(acq, sig);
        confirmed += o.status == AirAcquire::Status::Confirmed;
        words += o.info.word_known;
        counters += o.info.counter_known;
        // Symbol 8 S is the last that may still declare the word.
        at_deadline += o.info.last_fail == CarrierAcquireFail::WordDeadline && o.symbols == kAirWordDeadlineFrames * S + 1;
        off_preamble += o.info.last_fail == CarrierAcquireFail::CounterOffPreamble;
    }
    std::printf("  %s, noise: %zu attempts, %zu confirmed, %zu words, %zu chance counters (%zu of them off the "
                "preamble interval), %zu end as WordDeadline at 8 S\n",
                n.name, attempts, confirmed, words, counters, off_preamble, at_deadline);
    check(confirmed == 0 && words == 0, std::string(n.name) + ": nothing declared or confirmed on noise");
    // A counter passes on noise at the threshold's design rate: at most
    // 6 looks x 2 forms x 1e-4 an attempt, under 3 of 2000 expected. Such an
    // attempt may end early on the preamble rule; every other one must end at
    // the word deadline.
    check(at_deadline + off_preamble == attempts, std::string(n.name) + ": every noise attempt ends by the word deadline");
    check(counters <= 8, std::string(n.name) + ": chance counters stay at the design rate");
}

void testPlan(size_t index) {
    std::printf("=== %s ===\n", planAt(index).name);
    testRules(index);
    testGridLoss(index);
    testTuneIns(index, 500, 1);
    for (const double ppm : {200.0, -200.0}) testClockTuneIns(index, ppm);
    testNoise(index);
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "all";
    if (what == "all" || what == "thresholds") testThresholds();
    if (what == "all")
        for (size_t i = 0; i < kPlans; ++i) testPlan(i);
    if (what == "plan" && argc > 2) {
        const size_t i = static_cast<size_t>(std::strtoul(argv[2], nullptr, 10));
        if (i < kPlans) testPlan(i);
    }
    if (what == "deep" && argc > 4) {
        const size_t i = static_cast<size_t>(std::strtoul(argv[2], nullptr, 10));
        if (i < kPlans)
            testTuneIns(i, static_cast<size_t>(std::strtoul(argv[3], nullptr, 10)), std::strtoull(argv[4], nullptr, 10));
    }
    std::printf("air_acquire_test %s: %d checks, %d failures\n", what.c_str(), g_checks, g_fail);
    return g_fail == 0 && g_checks > 0 ? 0 : 1;
}
