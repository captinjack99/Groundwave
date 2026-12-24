// air_search_test: finding the stream air interface from its cyclic prefix and
// its pilots, on the transmitter's own signal and on noise.
//
//   air_search_test                        every section
//   air_search_test units                  stage 1 against a direct sum, block
//                                          sizes, input that is not finite,
//                                          silence, refusals
//   air_search_test filter                 the filter against an interferer: what
//                                          it takes for one, its response, and
//                                          stage 1 through it against a direct sum
//   air_search_test align I                tune-ins on plan I, and the checks
//                                          that fail when a stage is broken
//   air_search_test noise I                white noise on plan I
//   air_search_test paths I                stage 2 with and without the vector
//                                          kernel on the same samples, plan I
//   air_search_test against I              the rule for the thresholds against
//                                          noise and another plan's signal
//   air_search_test rule I                 the rule's thresholds for plan I
//   air_search_test null I SECONDS SEED [KIND [gate|bare]]  both stages at
//                                          every look of noise of a kind (see
//                                          Kind), counted; stage 1 alone, or
//                                          stage 2 for a stream without preambles
//   air_search_test deep I RUNS SEED SNR [TIMES]  RUNS tune-ins on plan I at SNR
//                                          dB, TIMES the stated rate of false
//                                          alignments; 0: the measured sets
//   air_search_test quiet I SECONDS SEED   SECONDS of white noise on plan I
//   air_search_test forced I SECONDS SEED  the same with stage 2 run at every
//                                          look, whatever stage 1 says
//   air_search_test time I                 processor time on plan I
//
// Plans 0 .. 3 are the four that thresholds with preambles were measured on;
// 4 .. 10 are the factory presets (slot I - 4); 11 is an odd one. The level is Es/N0 per data
// cell. The noise has passed the band filter a receiver has in front of the
// search: flat to 17 subcarriers beyond the outermost carrier, so that every
// offset searched is inside it. A plan that fills its sample rate has none.
//
// The thresholds are those of airSearchThresholds(). The measured sets it is
// held against (deep, null) are tail fits over white noise for stage 1, and
// 1.25 times the largest ratio on white noise, pink noise, and another plan's
// signal for stage 2. Plans 0 .. 3 have stage 2 sets taken with preambles in
// the stream; the presets only have sets taken without them.
#include "air_search.hpp"

#include "air_test_signal.hpp"
#include "link_modes.hpp"
#include "simd_helpers.hpp"
#include "types.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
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

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Plans and thresholds
// ---------------------------------------------------------------------------

struct PlanCase {
    const char* name;
    uint16_t fft;
    uint32_t rate;
    CyclicPrefix cp;
    uint32_t cp_samples;
    float bandwidth_hz;
    double loss_db;      ///< Es/N0 of the plan's tune-ins: its mode 48 loss point
    AirSearchThresholds measured;
};

constexpr size_t kPlans = 12;

const PlanCase& planCase(size_t i) {
    // Stage 1: logs m3/thr_*_h1.txt. Stage 2: gp1/thrP_p0 .. p3 (with
    // preambles) and m6d/thrB_p4 .. p10 (without).
    static const PlanCase cases[kPlans] = {
        {"FFT 64", 64, 12000, CyclicPrefix::CP_1_8, 8, 0.f, -4.37,
         {{0.205303311, 0.133359154, 0.111665536, 0.0761394665, 0.0591089825, 0.0390952363, 0.0318008266, 0.0208382616, 0.0156936191, 0.010193824, 0.00785370056, 0.00502636157, 0.0036076524, 0.00241910111, 0.00182379302},
          {2.67198116, 3.20533503, 2.41671004, 2.16376509, 2.10779525, 2.29866456, 2.09326734, 2.21568661, 2.27314597, 2.19241182, 2.09299966, 2.02180721, 2.33370929, 2.18335481, 1.98741906}}},
        {"SSB", 256, 8000, CyclicPrefix::CP_1_8, 32, 0.f, -4.37,
         {{0.110737487, 0.0743803638, 0.0580143994, 0.0380761627, 0.0294107374, 0.0190293416, 0.0153670743, 0.00950596816, 0.00725146629, 0.00473811006, 0.00364323664, 0.0025364281, 0.00187280233, 0.00123148865, 0.0009559629},
          {1.8755507, 2.22126764, 1.88035069, 1.8959258, 2.06618901, 1.95347012, 2.10147328, 1.94096934, 1.8171776, 2.30370584, 2.82047529, 2.04366541, 2.11700175, 2.16314713, 2.09271513}}},
        {"FFT 128", 128, 24000, CyclicPrefix::CP_1_8, 16, 0.f, -4.37,
         {{0.115354483, 0.08100401, 0.060638925, 0.0402526494, 0.0316809663, 0.0214067469, 0.0154088213, 0.0103089429, 0.0075738761, 0.00517155517, 0.00387435221, 0.00260554133, 0.00194697955, 0.00127921835, 0.000993791727},
          {2.49340694, 2.5257193, 2.52624136, 2.23530286, 2.20457554, 2.24434722, 2.34880959, 2.56907735, 2.52738099, 2.34276107, 2.25118821, 2.04687484, 2.08706976, 2.08723419, 2.08739015}}},
        {"FFT 256", 256, 48000, CyclicPrefix::CP_1_8, 0, 0.f, -4.37,
         {{0.0670536538, 0.0451571742, 0.0341483572, 0.0220985773, 0.0162916264, 0.0107850199, 0.0079750711, 0.00546952201, 0.0040949322, 0.00277089477, 0.00215067775, 0.00137506315, 0.00103213669, 0.000722052868, 0.000520672642},
          {2.49471887, 2.56133601, 2.52669692, 2.47340224, 2.18887393, 2.3848451, 2.25022815, 2.61419359, 2.2345229, 2.11751974, 2.10148215, 2.20210629, 2.06763429, 2.067677, 2.05573783}}},
        {"Robust", 256, 48000, CyclicPrefix::CP_1_4, 0, 8000.f, -4.37,
         {{0.0883804147, 0.0620927412, 0.0449328688, 0.0277193749, 0.0262596397, 0.014932594, 0.0118267792, 0.00766926236, 0.00580029718, 0.00407756238, 0.00303041492, 0.00192271598, 0.00141229628, 0.000954464764, 0.000781403003},
          {2.34015465, 2.37452946, 2.2918789, 2.22223249, 2.19066547, 2.23289366, 2.39666369, 2.34161794, 2.583563, 2.20618873, 2.07386513, 2.15288029, 2.10040293, 2.08420907, 2.08665272}}},
        {"Standard", 256, 48000, CyclicPrefix::CP_1_8, 0, 16000.f, -4.37,
         {{0.115763083, 0.0792615553, 0.063390347, 0.0435163107, 0.0308539524, 0.0217652058, 0.0167148056, 0.0114512707, 0.00806704297, 0.00552913338, 0.00429977179, 0.00289528496, 0.00214740599, 0.00139055778, 0.0010111494},
          {2.13085079, 2.23652346, 2.2054497, 2.36509651, 2.36244771, 2.76432724, 2.32567694, 2.64640195, 2.59567861, 2.24209726, 2.2836127, 2.203694, 2.22409446, 2.10379369, 2.33328814}}},
        {"HD Audio", 512, 48000, CyclicPrefix::CP_1_8, 0, 16000.f, -4.37,
         {{0.0730843445, 0.0487802704, 0.0373929169, 0.0243850952, 0.0183847008, 0.0131885762, 0.00982494078, 0.00646448757, 0.0049075298, 0.0031740025, 0.00239489533, 0.00160953674, 0.001176924, 0.000813323753, 0.00058490231},
          {2.20533924, 2.18826399, 2.08351577, 2.30868387, 2.56637518, 2.11387562, 2.34555102, 2.21740242, 2.07919044, 2.15848506, 1.98885019, 2.30447276, 2.18256646, 2.39640929, 2.06709664}}},
        {"High Capacity", 1024, 48000, CyclicPrefix::CP_1_16, 0, 20000.f, -4.37,
         {{0.0704480593, 0.0449429952, 0.035343631, 0.0242022574, 0.0189807579, 0.0128034855, 0.00879726426, 0.00531342384, 0.00401295103, 0.00292418178, 0.00205774831, 0.00145665898, 0.0010736003, 0.000697361088, 0.000520160413},
          {2.0384298, 2.37462401, 2.2703569, 2.97895601, 2.11282452, 2.15887057, 2.73399454, 2.22906227, 2.25509086, 2.12263921, 2.02416851, 2.19370187, 2.168437, 2.0763494, 2.28850779}}},
        {"Ultra HD", 2048, 96000, CyclicPrefix::CP_1_32, 0, 40000.f, -4.37,
         {{0.0707466462, 0.0520939938, 0.0410076099, 0.0239640847, 0.0188619162, 0.0132465396, 0.00929813422, 0.00620073822, 0.00528023828, 0.00336126321, 0.00255681678, 0.0017777009, 0.00121078754, 0.000856760959, 0.000600626683},
          {2.36445585, 2.34960095, 2.21719836, 2.22707966, 2.33310274, 2.43311579, 2.51855744, 2.44553331, 2.82136375, 2.30096359, 2.05953279, 2.05059093, 2.07019098, 2.12401209, 2.12006125}}},
        {"Broadcast Studio", 4096, 192000, CyclicPrefix::CP_1_32, 0, 80000.f, -4.37,
         {{0.0394253344, 0.0260555741, 0.0197850802, 0.01412048, 0.0105749052, 0.00645522383, 0.00508678684, 0.0036351074, 0.00256874027, 0.00204417972, 0.00123171764, 0.000826168591, 0.00061921634, 0.000411941829, 0.000297546821},
          {2.36123645, 2.15019431, 2.25983064, 2.02410576, 2.14004398, 2.0786839, 2.42271222, 2.37017715, 2.15885095, 2.25032835, 2.1118957, 2.17760978, 2.02226813, 2.35861926, 2.07887046}}},
        {"Emergency", 512, 48000, CyclicPrefix::CP_1_4, 0, 6000.f, -4.37,
         {{0.0669160142, 0.0451935592, 0.0318376272, 0.0217515492, 0.0168732494, 0.0116389815, 0.00849410494, 0.00569291326, 0.00417138244, 0.00262698027, 0.00213409096, 0.00137773795, 0.000989312642, 0.000710866593, 0.000536990308},
          {2.08901355, 2.55276965, 2.12072251, 2.07042284, 2.04593782, 2.33366864, 2.2789101, 2.3017684, 2.31590324, 2.12028516, 2.41213615, 2.35852245, 2.45055725, 2.26820049, 2.29772108}}},
        // Two uneven runs beside 0 Hz and an odd prefix; no measured set.
        {"Odd", 1024, 44100, CyclicPrefix::CP_1_8, 76, 0.f, -4.37, {}},
    };
    return cases[i];
}

OFDMParams ofdmOf(size_t i) {
    if (i < 4) return airtest::measuredPlans()[i].p;
    const PlanCase& c = planCase(i);
    OFDMParams p = airtest::ofdmOf(c.fft, c.rate, c.cp, c.cp_samples);
    p.target_bw_hz = c.bandwidth_hz;
    if (i == 11) {
        CarrierRun a, b;
        a.first_freq = -190; a.count = 101;
        b.first_freq = 23; b.count = 58;
        p.explicit_runs = {a, b};
    }
    return p;
}

// ---------------------------------------------------------------------------
// One superframe of the transmitter's signal, read around and around
// ---------------------------------------------------------------------------

struct Stream {
    ComplexBuf samples;          ///< noiseless, one superframe
    std::shared_ptr<const AirPilotPlan> plan;
    AirPreamblePattern preamble;
    OFDMParams ofdm;
    size_t Ls = 0, L = 0, N = 0;
    uint32_t period = 0;         ///< symbol positions of the preamble pattern
    double noise_at_0db = 0.0;   ///< variance of a noise sample at Es/N0 = 0 dB
    std::vector<float> band;     ///< taps of the band filter; empty: none
};

Stream makeStream(size_t index, uint64_t seed) {
    Stream st;
    airtest::SignalConfig c;
    c.ofdm = ofdmOf(index);
    c.fill_bytes = 4096;
    c.seed = seed;
    airtest::Signal sig(c);
    sig.appendSuperframe(st.samples);
    c.esn0_db = 0.0;
    st.noise_at_0db = airtest::Signal(c).noiseVariance();
    st.plan = sig.plan();
    st.ofdm = c.ofdm;
    st.Ls = c.ofdm.symbolLength();
    st.L = c.ofdm.cpLength();
    st.N = c.ofdm.fft_size;
    st.preamble.interval_frames = sig.P_pre();
    st.preamble.long_symbols = sig.K();
    st.preamble.short_samples = static_cast<uint32_t>(kAirPreambleShortSymbols * st.Ls);
    st.period = sig.P_pre() * static_cast<uint32_t>(sig.symbols()) + sig.preambleSymbols();
    // The band filter: a windowed sinc cut off 17.5 subcarriers beyond the
    // outermost carrier.
    const SubcarrierAllocation alloc = computeAllocation(c.ofdm);
    int outer = 0;
    for (const auto* list : {&alloc.data_indices, &alloc.pilot_indices})
        for (const size_t bin : *list) {
            const int k = bin < st.N / 2 ? static_cast<int>(bin) : static_cast<int>(bin) - static_cast<int>(st.N);
            outer = std::max(outer, std::abs(k));
        }
    const double cut = (outer + 17.5) / static_cast<double>(st.N);
    if (cut < 0.5) {
        const int half = 127;
        for (int i = -half; i <= half; ++i) {
            const double x = 2.0 * kPi * cut * i;
            const double sinc = i == 0 ? 2.0 * cut : 2.0 * cut * std::sin(x) / x;
            st.band.push_back(static_cast<float>(sinc * (0.54 + 0.46 * std::cos(kPi * i / half))));
        }
    }
    return st;
}

/** Complex Gaussian noise of variance `variance` a sample before the band
 *  filter, which leaves its density in the band as it was. */
class Noise {
public:
    Noise(const std::vector<float>& taps, double variance, std::mt19937_64& rng)
        : taps_(taps), rng_(rng), g_(0.f, static_cast<float>(std::sqrt(variance / 2.0))) {
        for (size_t i = 1; i < taps_.size(); ++i) held_.push_back(white());
    }
    /** The next `n` samples. */
    void make(size_t n, ComplexBuf& out) {
        out.resize(n);
        if (taps_.empty()) {
            for (auto& v : out) v = white();
            return;
        }
        for (size_t i = 0; i < n; ++i) held_.push_back(white());
        for (size_t i = 0; i < n; ++i) {
            float re = 0.f, im = 0.f;
            for (size_t k = 0; k < taps_.size(); ++k) {
                re += taps_[k] * held_[i + k].real();
                im += taps_[k] * held_[i + k].imag();
            }
            out[i] = ComplexSample(re, im);
        }
        held_.erase(held_.begin(), held_.begin() + static_cast<std::ptrdiff_t>(n));
    }

private:
    ComplexSample white() {
        const float re = g_(rng_), im = g_(rng_);
        return ComplexSample(re, im);
    }
    const std::vector<float>& taps_;
    std::mt19937_64& rng_;
    std::normal_distribution<float> g_;
    ComplexBuf held_;
};

/** The rule's thresholds for the stream, at `times` the stated rate of false
 *  alignments. */
AirSearchThresholds ruleFor(const Stream& st, double times = 1.0) {
    AirSearchRates rates;
    rates.false_alignments_per_hour *= times;
    return airSearchThresholds(*st.plan, st.preamble, rates);
}

// ---------------------------------------------------------------------------
// One tune-in
// ---------------------------------------------------------------------------

struct TuneIn {
    bool aligned = false;
    bool right = false;          ///< timing within a quarter prefix, offset, and the true phase handed on
    bool first = false;          ///< and it is the best one
    bool settled = false;        ///< stage 1's timing, once it has summed kSettled symbols, is within a quarter prefix
    bool timing = false, carrier = false, phase_held = false;
    size_t cycles = 0;
    uint32_t symbols = 0;        ///< stage 1 symbols at the look that aligned
    size_t phases = 0;
};

/** Symbols after which stage 1's timing is read a second time. At the look that
 *  aligns it can be more than a quarter of the prefix out: 19 of 3,000 tune-ins
 *  at the loss point on plans 0, 2, and 3, none of them at 64 symbols. */
constexpr uint32_t kSettled = 64;

/** Listen from a random place of the stream, at a random carrier offset within
 *  16 subcarriers, until stage 2 aligns or `max_cycles` are over. */
TuneIn tuneIn(const Stream& st, const AirSearchThresholds& thr, AirPrefixSearch& s1, AirAligner& s2,
              double snr_db, std::mt19937_64& rng, size_t max_cycles, const AirSearchThresholds* measured = nullptr) {
    TuneIn out;
    bool measured_gate = false;
    const size_t total = st.samples.size();
    const size_t start = std::uniform_int_distribution<size_t>(0, total - 1)(rng);
    const double offset = std::uniform_real_distribution<double>(-16.0, 16.0)(rng);
    const double phase = std::uniform_real_distribution<double>(0.0, 2.0 * kPi)(rng);
    Noise noise(st.band, st.noise_at_0db * std::pow(10.0, -snr_db / 10.0), rng);
    ComplexBuf added;
    const double step = 2.0 * kPi * offset / static_cast<double>(st.N);

    s1.reset();
    ComplexBuf heard;
    const size_t limit = max_cycles * kAirSearchCycleSymbols * st.Ls + st.Ls + st.N;
    heard.reserve(limit);
    size_t fed = 0;
    while (fed < limit) {
        if (fed == heard.size()) {
            const size_t n = heard.size();
            const size_t more = std::min(limit - n, 16 * st.Ls);
            noise.make(more, added);
            for (size_t i = n; i < n + more; ++i) {
                const double a = std::fmod(phase + step * static_cast<double>(i), 2.0 * kPi);
                heard.push_back(st.samples[(start + i) % total] *
                                    ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a))) +
                                added[i - n]);
            }
        }
        bool ready = false;
        AirPrefixLook look;
        fed += s1.push(heard.data() + fed, heard.size() - fed, ready, look);
        if (!ready) continue;
        // The superframe is a whole number of symbols and of patterns, so the
        // grid and the pattern run on across its end.
        const long long Ls = static_cast<long long>(st.Ls);
        const long long where = static_cast<long long>((start + look.window_start % total) % total);
        const long long slot = (where + Ls / 2) / Ls;
        const bool timing = std::llabs(where - slot * Ls) * 4 <= static_cast<long long>(st.L);
        if (out.aligned) {
            if (look.symbols < kSettled) continue;
            out.settled = timing;
            break;
        }
        if (measured) {   // the measured sets' gate is on u squared itself
            measured_gate = (look.look > 0 && measured_gate) || look.u * look.u >= measured->gate[look.look];
            look.gate = measured_gate;
        }
        if (!look.gate) continue;
        const size_t at = static_cast<size_t>(look.window_start);
        const AirAlignment a = s2.align(heard.data() + at, heard.size() - at, look.fraction, look.symbols,
                                        (measured ? *measured : thr).align[look.look], measured ? 0.0 : thr.own[look.look], s1.taps());
        if (!a.aligned) continue;

        out.aligned = true;
        out.symbols = look.symbols;
        out.phases = a.phase_count;
        out.cycles = static_cast<size_t>(look.window_start / (kAirSearchCycleSymbols * st.Ls)) + 1;
        const bool carrier = std::fabs(a.offset + look.fraction - offset) < 0.25;
        const uint32_t truth = static_cast<uint32_t>((slot % static_cast<long long>(total / st.Ls)) %
                                                     static_cast<long long>(st.period));
        bool held = false;
        for (size_t k = 0; k < a.phase_count; ++k) held = held || a.phases[k] == truth;
        out.timing = timing;
        out.carrier = carrier;
        out.phase_held = held;
        out.right = timing && carrier && held;
        out.first = out.right && a.phase == truth;
        if (look.symbols < kSettled) continue;
        out.settled = timing;
        break;
    }
    return out;
}

struct Tally {
    size_t runs = 0, aligned = 0, right = 0, first = 0, late = 0, most_phases = 0;
    size_t off_timing = 0, off_carrier = 0, off_settled = 0, off_phase = 0;
    std::vector<uint32_t> symbols;
};

/** `times` the stated rate of false alignments; 0: the measured sets, as they
 *  were used. */
Tally tuneIns(size_t index, size_t runs, uint64_t seed, double snr_db, double times) {
    const Stream st = makeStream(index, 1000 + seed);
    const AirSearchThresholds thr = ruleFor(st, times > 0.0 ? times : 1.0);
    const AirSearchThresholds* measured = times > 0.0 ? nullptr : &planCase(index).measured;
    AirPrefixSearch s1(*st.plan, thr.gate);
    AirAligner s2(st.plan, st.preamble);
    std::mt19937_64 rng(seed * 977 + index);
    Tally t;
    for (size_t i = 0; i < runs; ++i) {
        const TuneIn r = tuneIn(st, thr, s1, s2, snr_db, rng, 4, measured);
        ++t.runs;
        t.aligned += r.aligned;
        t.right += r.right;
        t.first += r.first;
        t.off_timing += r.aligned && !r.timing;
        t.off_carrier += r.aligned && !r.carrier;
        t.off_settled += r.aligned && !r.settled;
        t.off_phase += r.aligned && !r.phase_held;
        t.late += r.aligned && r.cycles > 1;
        t.most_phases = std::max(t.most_phases, r.phases);
        if (r.aligned) t.symbols.push_back(r.symbols);
    }
    std::sort(t.symbols.begin(), t.symbols.end());
    return t;
}

void printTally(size_t index, double snr_db, uint64_t seed, const Tally& t) {
    const auto at = [&](double q) -> unsigned {
        return t.symbols.empty() ? 0u : t.symbols[static_cast<size_t>(q * static_cast<double>(t.symbols.size() - 1))];
    };
    double mean = 0.0;
    for (const uint32_t v : t.symbols) mean += v;
    mean /= std::max<double>(1.0, static_cast<double>(t.symbols.size()));
    std::printf("plan %zu (%s) %.2f dB seed %llu: %zu tune-ins, %zu aligned, %zu right, %zu wrong, "
                "%zu after the first cycle; true phase best in %zu; wrong timing %zu (%zu once settled), offset %zu, "
                "phase %zu; look median %u, mean %.1f, 99 %% %u symbols; most phases %zu\n",
                index, planCase(index).name, snr_db, static_cast<unsigned long long>(seed), t.runs, t.aligned,
                t.right, t.aligned - t.right, t.late, t.first, t.off_timing, t.off_settled, t.off_carrier, t.off_phase, at(0.5), mean, at(0.99),
                t.most_phases);
}

// ---------------------------------------------------------------------------
// Noise
// ---------------------------------------------------------------------------

struct Quiet {
    uint64_t samples = 0, looks = 0, gated = 0, aligned = 0;
    uint64_t filtered = 0;  ///< looks through a filter
    double highest = 0.0;   ///< largest ratio over its threshold
    std::array<uint64_t, kAirSearchLookCount> tried{}, passed{};   ///< stage 2 runs and alignments a look
    std::array<double, kAirSearchLookCount> ratio{};               ///< largest ratio a look
};

/** `forced`: stage 2 runs at every look, whatever stage 1 says. */
Quiet quiet(size_t index, double seconds, uint64_t seed, bool forced = false) {
    const Stream st = makeStream(index, 1);
    const AirSearchThresholds thr = ruleFor(st);
    std::array<double, kAirSearchLookCount> gate = thr.gate;
    if (forced) gate.fill(-1.0);
    AirPrefixSearch s1(*st.plan, gate);
    AirAligner s2(st.plan, st.preamble);
    std::mt19937_64 rng(seed * 7919 + index);
    Noise noise(st.band, 2.0, rng);
    ComplexBuf added;
    Quiet q;
    const uint64_t want = static_cast<uint64_t>(seconds * st.ofdm.sample_rate);
    const size_t cycle = static_cast<size_t>(kAirSearchCycleSymbols) * st.Ls;
    ComplexBuf heard;
    size_t fed = 0;
    uint64_t dropped = 0;
    while (q.samples < want) {
        if (fed == heard.size()) {
            // Keep the cycle in progress and the one before it.
            if (heard.size() > 3 * cycle) {
                const size_t cut = (heard.size() / cycle - 2) * cycle;
                heard.erase(heard.begin(), heard.begin() + static_cast<std::ptrdiff_t>(cut));
                fed -= cut;
                dropped += cut;
            }
            noise.make(4096, added);
            heard.insert(heard.end(), added.begin(), added.end());
        }
        bool ready = false;
        AirPrefixLook look;
        const size_t used = s1.push(heard.data() + fed, heard.size() - fed, ready, look);
        fed += used;
        q.samples += used;
        if (!ready) continue;
        ++q.looks;
        q.filtered += !s1.taps().empty();
        if (!look.gate) continue;
        ++q.gated;
        const size_t at = static_cast<size_t>(look.window_start - dropped);
        const AirAlignment a = s2.align(heard.data() + at, heard.size() - at, look.fraction, look.symbols,
                                        thr.align[look.look], thr.own[look.look], s1.taps());
        q.aligned += a.aligned;
        q.highest = std::max(q.highest, a.ratio / thr.align[look.look]);
        ++q.tried[look.look];
        q.passed[look.look] += a.aligned;
        q.ratio[look.look] = std::max(q.ratio[look.look], a.ratio);
    }
    return q;
}

void printQuiet(size_t index, uint64_t seed, const Quiet& q) {
    std::printf("plan %zu (%s) noise seed %llu: %.0f s, %llu looks, %llu filtered, %llu gated, %llu aligned, "
                "largest ratio over its threshold %.3f\n",
                index, planCase(index).name, static_cast<unsigned long long>(seed),
                static_cast<double>(q.samples) / ofdmOf(index).sample_rate,
                static_cast<unsigned long long>(q.looks), static_cast<unsigned long long>(q.filtered),
                static_cast<unsigned long long>(q.gated),
                static_cast<unsigned long long>(q.aligned), q.highest);
}

void printForced(size_t index, const Quiet& q) {
    const AirSearchThresholds thr = ruleFor(makeStream(index, 1));
    for (size_t l = 0; l < kAirSearchLookCount; ++l)
        std::printf("  look %2zu, %3u symbols: %6llu runs, %llu aligned, largest ratio %.3f, threshold %.3f, %.3f of it\n",
                    l, kAirSearchLooks[l], static_cast<unsigned long long>(q.tried[l]),
                    static_cast<unsigned long long>(q.passed[l]), q.ratio[l], thr.align[l], q.ratio[l] / thr.align[l]);
}

// ---------------------------------------------------------------------------
// Stage 1 alone
// ---------------------------------------------------------------------------

std::vector<AirPrefixLook> looksOf(AirPrefixSearch& s1, const ComplexBuf& x, size_t block, std::mt19937_64* sizes) {
    std::vector<AirPrefixLook> out;
    s1.reset();
    size_t i = 0;
    while (i < x.size()) {
        const size_t n = std::min(x.size() - i,
                                  sizes ? std::uniform_int_distribution<size_t>(0, block)(*sizes) : block);
        size_t done = 0;
        while (done < n) {
            bool ready = false;
            AirPrefixLook look;
            done += s1.push(x.data() + i + done, n - done, ready, look);
            if (ready) out.push_back(look);
        }
        i += n;
    }
    return out;
}

double middleOf(std::vector<double> v) {
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
}

/** The look after `symbols` symbols of the cycle that starts at `from`, summed
 *  directly. `uneven`: what all phases have in common is taken out when it is
 *  more than chance. */
AirPrefixLook directLook(const ComplexBuf& x, size_t N, size_t L, size_t from, uint32_t symbols, bool uneven = false) {
    const size_t Ls = N + L;
    std::vector<double> r(Ls, 0.0), re(Ls, 0.0), im(Ls, 0.0);
    std::vector<std::complex<double>> each(Ls);
    double power = 0.0, scatter = 0.0;
    for (size_t th = 0; th < Ls; ++th) {
        std::complex<double> g;
        double pw = 0.0;
        for (uint32_t m = 0; m < symbols; ++m) {
            std::complex<double> one;
            for (size_t i = 0; i < L; ++i) {
                const std::complex<double> a(x[from + th + m * Ls + i]), b(x[from + th + m * Ls + i + N]);
                one += a * std::conj(b);
                pw += 0.5 * (std::norm(a) + std::norm(b));
            }
            g += one;
            scatter += std::norm(one);
        }
        each[th] = pw > 0.0 ? g / pw : std::complex<double>();
        re[th] = each[th].real();
        im[th] = each[th].imag();
        power += pw;
    }
    std::complex<double> common(middleOf(re), middleOf(im));
    if (!uneven || std::norm(common) <= scatter * static_cast<double>(Ls) / (power * power)) common = 0.0;
    AirPrefixLook best;
    double top = -1.0;
    for (size_t th = 0; th < Ls; ++th) {
        const std::complex<double> g = each[th] - common;
        r[th] = std::abs(g);
        if (r[th] > top) {
            top = r[th];
            best.theta = static_cast<uint32_t>(th);
            best.fraction = -std::arg(g) / (2.0 * kPi);
        }
    }
    std::nth_element(r.begin(), r.begin() + static_cast<std::ptrdiff_t>(Ls / 2), r.end());
    best.r2 = top * top;
    best.u = top - r[Ls / 2];
    return best;
}

bool sameLook(const AirPrefixLook& a, const AirPrefixLook& b) {
    return a.theta == b.theta && std::fabs(a.fraction - b.fraction) < 1e-9 && std::fabs(a.r2 - b.r2) < 1e-9 &&
           std::fabs(a.u - b.u) < 1e-9;
}

void testUnits() {
    std::printf("=== units ===\n");
    const std::array<double, kAirSearchLookCount> never = [] {
        std::array<double, kAirSearchLookCount> g{};
        g.fill(std::numeric_limits<double>::infinity());
        return g;
    }();
    std::mt19937_64 rng(5);
    std::normal_distribution<float> n(0.f, 1.f);
    // A short symbol, so that two whole cycles are quick.
    const size_t N = 64, L = 5, Ls = N + L;
    AirPrefixSearch s1(N, L, never);
    ComplexBuf x(2 * kAirSearchCycleSymbols * Ls + 2 * Ls);
    for (auto& v : x) {
        const float re = n(rng), im = n(rng);
        v = ComplexSample(re, im);
    }
    const std::vector<AirPrefixLook> whole = looksOf(s1, x, x.size(), nullptr);
    check(whole.size() == 2 * kAirSearchLookCount, "two cycles give thirty looks");
    bool direct = whole.size() == 2 * kAirSearchLookCount;
    for (size_t c = 0; c < 2 && direct; ++c)
        for (size_t l = 0; l < 9; ++l) {   // to 64 symbols
            const AirPrefixLook& got = whole[c * kAirSearchLookCount + l];
            const size_t from = c * kAirSearchCycleSymbols * Ls;
            AirPrefixLook want = directLook(x, N, L, from, kAirSearchLooks[l]);
            direct = direct && got.symbols == kAirSearchLooks[l] && got.window_start == from + got.theta &&
                     sameLook(got, want) && !got.gate;
        }
    check(direct, "the running sums give what a direct sum gives, in both cycles");

    for (const size_t block : {size_t{1}, size_t{7}, size_t{1000}}) {
        std::mt19937_64 sizes(block);
        const std::vector<AirPrefixLook> pieces = looksOf(s1, x, block, &sizes);
        bool same = pieces.size() == whole.size();
        for (size_t i = 0; same && i < pieces.size(); ++i)
            same = sameLook(pieces[i], whole[i]) && pieces[i].window_start == whole[i].window_start;
        check(same, "blocks of any size give the same looks, up to " + std::to_string(block));
    }

    // Samples that are not finite, and one so large that it swamps the sums, in
    // the first cycle only.
    ComplexBuf bad = x;
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    bad[100] = ComplexSample(nan, 0.f);
    bad[2000] = ComplexSample(inf, -inf);
    bad[3000] = ComplexSample(1e30f, 1e30f);
    const std::vector<AirPrefixLook> after = looksOf(s1, bad, bad.size(), nullptr);
    bool finite = after.size() == whole.size(), untouched = finite;
    for (size_t i = 0; finite && i < after.size(); ++i)
        finite = std::isfinite(after[i].r2) && std::isfinite(after[i].u) && std::isfinite(after[i].fraction);
    for (size_t i = kAirSearchLookCount; untouched && i < after.size(); ++i)
        untouched = sameLook(after[i], whole[i]);
    check(finite, "input that is not finite gives finite looks");
    check(untouched, "the next cycle is as if it had never been there");

    const ComplexBuf silence(kAirSearchCycleSymbols * Ls + Ls, ComplexSample(0.f, 0.f));
    const std::vector<AirPrefixLook> quietLooks = looksOf(s1, silence, silence.size(), nullptr);
    bool zero = quietLooks.size() == kAirSearchLookCount;
    for (const auto& l : quietLooks) zero = zero && l.r2 == 0.0 && l.u == 0.0;
    check(zero, "silence reads zero");

    const auto refuses = [](const std::function<void()>& f) {
        try {
            f();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    check(refuses([&] { AirPrefixSearch bad1(64, 0, never); }), "no prefix is refused");
    check(refuses([&] { AirAligner a(nullptr, {}); }), "no plan is refused");

    // Stage 2 on silence and on a window that is not finite.
    const Stream st = makeStream(0, 1);
    AirAligner s2(st.plan, st.preamble);
    ComplexBuf w(16 * st.Ls, ComplexSample(0.f, 0.f));
    AirAlignment a = s2.align(w.data(), w.size(), 0.0, 16, 2.0);
    check(!a.aligned && a.ratio == 0.0 && a.phase_count == 0, "silence does not align");
    w.assign(w.size(), ComplexSample(nan, inf));
    a = s2.align(w.data(), w.size(), std::numeric_limits<double>::quiet_NaN(), 16, 2.0);
    check(!a.aligned && std::isfinite(a.ratio), "a window that is not finite does not align");
    a = s2.align(w.data(), st.Ls, 0.0, 16, 0.0);
    check(!a.aligned, "one symbol is not enough");
    check(refuses([&] { AirAligner b(st.plan, {4, 2, 3}); }), "a preamble off the symbol grid is refused");
}

// ---------------------------------------------------------------------------
// The committed tune-ins and noise, fixed seeds
// ---------------------------------------------------------------------------

/** White noise, and a tone at `frequency` of the sample rate whose power is
 *  `times` the noise's. */
ComplexBuf noiseAndTone(size_t count, double frequency, double times, std::mt19937_64& rng) {
    std::normal_distribution<float> n(0.f, static_cast<float>(std::sqrt(0.5)));
    ComplexBuf x(count);
    for (size_t i = 0; i < count; ++i) {
        const float re = n(rng), im = n(rng);
        x[i] = ComplexSample(re, im) + ComplexSample(std::polar(std::sqrt(times),
                                                                2.0 * kPi * std::fmod(frequency * static_cast<double>(i), 1.0)));
    }
    return x;
}

void testFilter() {
    std::printf("=== filter ===\n");
    for (const double edge : {0.0, -0.1, 0.51, std::numeric_limits<double>::quiet_NaN()}) {
        bool refused = false;
        try {
            AirLoudFilter bad(edge);
        } catch (const std::invalid_argument&) {
            refused = true;
        }
        check(refused, "a band that is none is refused");
    }

    // What is taken for an interferer: never noise, and no slope of a receiver.
    std::mt19937_64 rng(41);
    size_t filtered = 0, uneven = 0, sloped = 0, missed = 0;
    for (const size_t count : {size_t{288}, size_t{1152}, size_t{4352}})
        for (const double edge : {0.12, 0.42})
            for (int i = 0; i < 200; ++i) {
                AirLoudFilter f(edge);
                ComplexBuf x = noiseAndTone(count, 0.0, 0.0, rng);
                filtered += f.design(x.data(), x.size());
                uneven += f.uneven();
                // One pole: one edge of the wide band 6 dB over its middle.
                ComplexSample last(0.f, 0.f);
                for (auto& v : x) last = v = v + ComplexSample(std::polar(0.45f, 2.6f)) * last;
                sloped += edge > 0.4 && f.design(x.data(), x.size());
                x = noiseAndTone(count, 0.7 * edge, 4.0, rng);
                missed += !f.design(x.data(), x.size());
            }
    std::printf("  1200 pieces: noise filtered %zu, uneven %zu, tone missed %zu; 600 of sloped noise: filtered %zu\n", filtered,
                uneven, missed, sloped);
    check(filtered == 0, "white noise is not filtered");
    check(uneven <= 12, "and at most one in a hundred counts as uneven");
    check(sloped <= 20, "noise that slopes hardly ever is, and only in the shortest pieces");
    check(missed == 0, "a tone 6 dB over the noise always is");

    // The filter itself.
    const double tone = 0.171;
    const ComplexBuf x = noiseAndTone(4352, tone, 30.0, rng);
    AirLoudFilter f(0.42);
    check(f.design(x.data(), x.size()) && !f.taps().empty(), "a strong tone gives a filter");
    const ComplexBuf taps = f.taps();
    double least = 1e9, most = 0.0;
    for (double u = -0.42; u <= 0.42; u += 0.01) {
        if (std::fabs(u - tone) < 0.08) continue;
        const double h = std::norm(AirLoudFilter::response(taps, u));
        least = std::min(least, h);
        most = std::max(most, h);
    }
    const double at = std::norm(AirLoudFilter::response(taps, tone));
    std::printf("  %zu taps, %.1f dB on the tone, %.1f to %.1f dB away from it\n", taps.size(), 10.0 * std::log10(at),
                10.0 * std::log10(least), 10.0 * std::log10(most));
    check(at < 0.01, "it takes the tone down by 20 dB");
    check(most < 10.0 * least, "and leaves the rest of the band alike");
    bool same = true, blank = true;
    for (const size_t skip : {size_t{0}, size_t{3}, taps.size(), size_t{100}}) {
        ComplexBuf y(1000);
        AirLoudFilter::run(taps, x.data(), skip, y.size(), y.data());
        for (size_t i = 0; i < y.size(); ++i) {
            if (i + skip < taps.size()) {
                blank = blank && y[i] == ComplexSample(0.f, 0.f);
                continue;
            }
            std::complex<double> sum(x[skip + i]);
            for (size_t k = 0; k < taps.size(); ++k) sum += std::complex<double>(taps[k]) * std::complex<double>(x[skip + i - k - 1]);
            same = same && std::abs(sum - std::complex<double>(y[i])) < 1e-4;
        }
    }
    check(same, "run() is the sum over the taps");
    check(blank, "and blank where samples before the first are missing");

    // Stage 1 beside a tone, the first cycle through the filter and the second
    // beside one too weak for it, against a direct sum.
    const Stream st = makeStream(0, 1);
    std::array<double, kAirSearchLookCount> never{};
    never.fill(std::numeric_limits<double>::infinity());
    AirPrefixSearch s1(*st.plan, never);
    const size_t cycle = kAirSearchCycleSymbols * st.Ls, length = cycle + 2 * st.Ls;
    for (const bool strong : {true, false}) {
        const ComplexBuf heard = noiseAndTone(length, 0.21, strong ? 8.0 : 0.25, rng);
        const std::vector<AirPrefixLook> looks = looksOf(s1, heard, 64 * st.Ls, nullptr);
        check(looks.size() == kAirSearchLookCount, "one cycle gives fifteen looks");
        s1.reset();
        bool ready = false;
        AirPrefixLook first;
        s1.push(heard.data(), heard.size(), ready, first);
        const ComplexBuf used = s1.taps();
        check(used.empty() != strong, strong ? "a strong tone is filtered" : "a weak one is not");
        ComplexBuf clean(heard.size());
        AirLoudFilter::run(used, heard.data(), 0, heard.size(), clean.data());
        bool direct = looks.size() == kAirSearchLookCount;
        for (size_t l = 0; direct && l < 9; ++l) direct = sameLook(looks[l], directLook(clean, st.N, st.L, 0, kAirSearchLooks[l], true));
        check(direct, "stage 1 gives what a direct sum gives");
        bool alike = true;
        for (const size_t block : {size_t{1}, size_t{50}, size_t{3000}}) {
            std::mt19937_64 sizes(block);
            const std::vector<AirPrefixLook> pieces = looksOf(s1, heard, block, &sizes);
            alike = alike && pieces.size() == looks.size();
            for (size_t i = 0; alike && i < pieces.size(); ++i) alike = sameLook(pieces[i], looks[i]);
        }
        check(alike, "and blocks of any size the same");
    }
}

void testAlign(size_t index) {
    std::printf("=== align %zu ===\n", index);
    const size_t runs = index == 1 ? 30 : 60;
    const PlanCase& c = planCase(index);
    const Tally t = tuneIns(index, runs, 1, c.loss_db, 1.0);
    printTally(index, c.loss_db, 1, t);
    check(t.aligned == runs, "every tune-in aligns");
    check(t.off_carrier == 0 && t.off_phase == 0, "at the true offset, with the true phase among those handed on");
    check(t.off_settled == 0, "stage 1's timing is within a quarter prefix once it has summed 64 symbols");
    // Measured at the look that aligns: under 1 % outside a quarter prefix.
    check(t.off_timing <= 2, "and at the look that aligns in all but a few");

    // Stage 1 broken: the correlation taken over the wrong symbol length. The
    // rule's gate opens by chance in some cycles, and stage 2 then finds the
    // signal, so this is asked of a gate that chance opens once in 1e5 cycles.
    const Stream st = makeStream(index, 1001);
    const AirSearchThresholds thr = ruleFor(st);
    AirPrefixSearch s1(*st.plan, thr.gate);
    AirSearchRates rare;
    rare.gate_openings_per_cycle = 1e-5;
    const AirSearchThresholds strict = airSearchThresholds(*st.plan, st.preamble, rare);
    AirPrefixSearch right_lag(st.N, st.L, strict.gate), wrong_lag(st.N * 3 / 4, st.L, strict.gate);
    AirAligner s2(st.plan, st.preamble);
    std::mt19937_64 rng(11);
    size_t passed = 0, found = 0;
    for (size_t i = 0; i < 5; ++i) passed += tuneIn(st, thr, wrong_lag, s2, c.loss_db, rng, 1).aligned;
    check(passed == 0, "with the wrong symbol length nothing is found");
    for (size_t i = 0; i < 5; ++i) found += tuneIn(st, thr, right_lag, s2, c.loss_db, rng, 1).aligned;
    check(found == 5, "with the right one the same gate lets every signal through");

    // Stage 2 broken: the pilot signs of another plan.
    auto other = std::make_shared<AirPilotPlan>();
    std::string why;
    check(makeAirPilotPlan(st.ofdm, *other, why, kPilotPlanInterleaverSeed + 1), "the other plan is made: " + why);
    AirAligner wrong_signs(other, st.preamble);
    size_t aligned = 0;
    for (size_t i = 0; i < 5; ++i) aligned += tuneIn(st, thr, s1, wrong_signs, c.loss_db, rng, 1).aligned;
    check(aligned == 0, "with the wrong pilot signs nothing aligns");
}

void testNoise(size_t index) {
    std::printf("=== noise %zu ===\n", index);
    const Quiet q = quiet(index, 120.0, 1);
    printQuiet(index, 1, q);
    check(q.looks > 0 && q.aligned == 0, "white noise does not align");
    check(q.filtered == 0, "nor does it go through a filter");
}

// ---------------------------------------------------------------------------
// The vector kernel and the portable code
// ---------------------------------------------------------------------------

/** Both paths of stage 2 at every look of one cycle, on a tune-in at the plan's
 *  loss point and on noise alone. Scores differ by rounding only (the kernel
 *  multiplies and adds in one step); every decision must be the same. Without
 *  AVX2 both are the portable code. */
void testPaths(size_t index) {
    std::printf("=== paths %zu (%s) ===\n", index, simd::avx2Available() ? "AVX2" : "no AVX2: one path");
    const PlanCase& c = planCase(index);
    const Stream st = makeStream(index, 1002);
    const AirSearchThresholds thr = ruleFor(st);
    std::array<double, kAirSearchLookCount> open{};
    open.fill(-1.0);
    AirPrefixSearch s1(*st.plan, open);
    AirAligner vector(st.plan, st.preamble), portable(st.plan, st.preamble);
    portable.useVectorCode(false);
    std::mt19937_64 rng(23 + index);
    const size_t total = st.samples.size();
    const size_t length = kAirSearchCycleSymbols * st.Ls + 2 * st.Ls;
    size_t looks = 0, aligned = 0, decisions = 0;
    double worst = 0.0;
    for (int signal = 1; signal >= 0; --signal) {
        const size_t start = std::uniform_int_distribution<size_t>(0, total - 1)(rng);
        const double step = 2.0 * kPi * std::uniform_real_distribution<double>(-16.0, 16.0)(rng) /
                            static_cast<double>(st.N);
        Noise noise(st.band, st.noise_at_0db * std::pow(10.0, -c.loss_db / 10.0), rng);
        ComplexBuf heard;
        noise.make(length, heard);
        for (size_t i = 0; signal && i < length; ++i) {
            const double a = std::fmod(step * static_cast<double>(i), 2.0 * kPi);
            heard[i] += st.samples[(start + i) % total] *
                        ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        s1.reset();
        size_t fed = 0;
        while (fed < heard.size()) {
            bool ready = false;
            AirPrefixLook look;
            fed += s1.push(heard.data() + fed, heard.size() - fed, ready, look);
            if (!ready) continue;
            const size_t at = static_cast<size_t>(look.window_start);
            const AirAlignment a = vector.align(heard.data() + at, heard.size() - at, look.fraction, look.symbols,
                                                thr.align[look.look]);
            const AirAlignment b = portable.align(heard.data() + at, heard.size() - at, look.fraction, look.symbols,
                                                  thr.align[look.look]);
            ++looks;
            aligned += a.aligned;
            bool same = a.aligned == b.aligned && a.offset == b.offset && a.phase == b.phase &&
                        a.phase_count == b.phase_count;
            for (size_t k = 0; same && k < a.phase_count; ++k) same = a.phases[k] == b.phases[k];
            decisions += !same;
            worst = std::max(worst, std::fabs(a.score - b.score) / std::max(b.score, 1e-30));
            worst = std::max(worst, std::fabs(a.ratio - b.ratio) / std::max(b.ratio, 1e-30));
        }
    }
    std::printf("plan %zu (%s): %zu looks, %zu aligned, %zu decisions differ, score and ratio differ by %.2g at most\n",
                index, c.name, looks, aligned, decisions, worst);
    check(looks == 2 * kAirSearchLookCount, "stage 2 ran at every look of both");
    check(aligned > 0, "some looks align, so the phase lists are compared");
    check(decisions == 0, "both paths decide the same");
    check(worst < 1e-5, "and their scores differ by rounding only");
}

// ---------------------------------------------------------------------------
// Processor time
// ---------------------------------------------------------------------------

void timePlan(size_t index) {
    const Stream st = makeStream(index, 1);
    const AirSearchThresholds thr = ruleFor(st);
    const double fs = st.ofdm.sample_rate, symbol_s = static_cast<double>(st.Ls) / fs;
    std::mt19937_64 rng(3);
    std::normal_distribution<float> noise(0.f, 1.f);
    ComplexBuf x(kAirSearchCycleSymbols * st.Ls + 2 * st.Ls);
    for (auto& v : x) {
        const float re = noise(rng), im = noise(rng);
        v = ComplexSample(re, im);
    }
    const auto now = [] { return std::chrono::steady_clock::now(); };
    const auto since = [&](std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double>(now() - t).count();
    };
    AirPrefixSearch s1(*st.plan, thr.gate);
    size_t turns = 0;
    auto t0 = now();
    do {
        looksOf(s1, x, 4096, nullptr);
        ++turns;
    } while (since(t0) < 1.0);
    const double stage1 = since(t0) / static_cast<double>(turns) / (static_cast<double>(x.size()) / fs);
    // The same beside a tone 15 dB over the noise, through the filter.
    ComplexBuf loud = x;
    for (size_t i = 0; i < loud.size(); ++i)
        loud[i] += ComplexSample(std::polar(8.0f, static_cast<float>(std::fmod(0.05 * static_cast<double>(i), 2.0 * kPi))));
    turns = 0;
    t0 = now();
    do {
        looksOf(s1, loud, 4096, nullptr);
        ++turns;
    } while (since(t0) < 1.0);
    const double filtered = since(t0) / static_cast<double>(turns) / (static_cast<double>(x.size()) / fs);
    const ComplexBuf taps = s1.taps();

    AirAligner s2(st.plan, st.preamble);
    std::printf("plan %zu (%s): period %u, stage 1 %.3f %% of real time, %.3f %% through a filter of %zu taps\n", index,
                planCase(index).name, st.period, 100.0 * stage1, 100.0 * filtered, taps.size());
    for (int with = 0; with < 2; ++with) {
        double all = 0.0, worst = 0.0;
        std::printf("  stage 2%s ms a look:", with ? " through the filter" : "");
        for (size_t l = 0; l < kAirSearchLookCount; ++l) {
            size_t n = 0;
            t0 = now();
            do {
                if (with) s2.align(loud.data(), loud.size(), 0.1, kAirSearchLooks[l], thr.align[l], 0.0, taps);
                else s2.align(x.data(), x.size(), 0.1, kAirSearchLooks[l], thr.align[l]);
                ++n;
            } while (since(t0) < 0.2);
            const double s = since(t0) / static_cast<double>(n);
            std::printf(" %u:%.2f", kAirSearchLooks[l], 1000.0 * s);
            all += s;
            // Against the time the receiver has until the next look.
            const uint32_t next = l + 1 < kAirSearchLookCount ? kAirSearchLooks[l + 1] : 512 + kAirSearchLooks[0];
            worst = std::max(worst, s / ((next - kAirSearchLooks[l]) * symbol_s));
        }
        std::printf("\n  all fifteen looks of a cycle %.3f %% of the cycle; the worst look %.2f %% of the time to the next\n",
                    100.0 * all / (kAirSearchCycleSymbols * symbol_s), 100.0 * worst);
    }
}

// ---------------------------------------------------------------------------
// The rule for the thresholds, on noise of several kinds
// ---------------------------------------------------------------------------

enum class Kind { White, Step, Narrow6, Narrow15, Half, Loud6, Loud15, Tone15, Other, OtherLow };

/** Noise as the search hears it: white over the band, or with one step of 10 dB
 *  a cycle, or with an interferer of 1 % of the occupied band whose density is
 *  6 or 15 dB over the noise, somewhere else every cycle, or with half of the
 *  band 10 dB louder, or with the interferer's whole power 6 or 15 dB over the
 *  noise in the band, or a tone 15 dB over it. */
class Sound {
public:
    Sound(const Stream& st, Kind kind, std::mt19937_64& rng)
        : st_(st), kind_(kind), rng_(rng), noise_(st.band, 2.0, rng), g_(0.f, 1.f),
          cycle_(static_cast<size_t>(kAirSearchCycleSymbols) * st.Ls) {
        const SubcarrierAllocation alloc = computeAllocation(st.ofdm);
        int outer = 1;
        for (const size_t bin : alloc.pilot_indices) {
            const int k = bin < st.N / 2 ? static_cast<int>(bin) : static_cast<int>(bin) - static_cast<int>(st.N);
            outer = std::max(outer, std::abs(k));
        }
        edge_ = static_cast<double>(outer) / static_cast<double>(st.N);
        const double width = kind == Kind::Half ? edge_ : 0.02 * edge_;   // of the sample rate, both sides
        double lo = 0.0, hi = 1.0;
        for (int i = 0; i < 60; ++i) {
            pole_ = 0.5 * (lo + hi);
            const double b = 1.0 - pole_, e = 1.0 - pole_ * pole_;
            (b * b * b * b * (1.0 + pole_ * pole_) / (e * e * e) > width ? lo : hi) = pole_;
        }
        const double db = kind == Kind::Narrow6 || kind == Kind::Loud6 ? 6.0 : kind == Kind::Half ? 10.0 : 15.0;
        extra_ = std::sqrt(std::pow(10.0, db / 10.0) - (kind == Kind::Half ? 1.0 : 0.0));
        if (kind == Kind::Loud6 || kind == Kind::Loud15) extra_ *= 10.0;
        if (kind == Kind::Tone15) extra_ *= std::sqrt(2.0 * 2.0 * edge_);
    }
    void make(size_t n, ComplexBuf& out) {
        noise_.make(n, out);
        if (kind_ == Kind::White || kind_ >= Kind::Other) return;
        std::uniform_real_distribution<double> any(0.0, 1.0);
        for (size_t i = 0; i < n; ++i, ++at_) {
            if (at_ % cycle_ == 0) {
                step_at_ = static_cast<size_t>(any(rng_) * static_cast<double>(cycle_));
                center_ = kind_ == Kind::Half ? (any(rng_) < 0.5 ? -0.5 : 0.5) * edge_ : (2.0 * any(rng_) - 1.0) * edge_;
                turn_ = std::polar(1.0, 2.0 * kPi * center_);
            }
            if (kind_ == Kind::Step) {
                if (at_ % cycle_ == step_at_) loud_ = !loud_;
                if (loud_) out[i] *= 3.16227766f;
                continue;
            }
            if (kind_ == Kind::Tone15) {
                angle_ *= turn_;
                if (at_ % 4096 == 0) angle_ /= std::abs(angle_);
                out[i] += std::complex<float>(extra_ * angle_);
                continue;
            }
            const double re = g_(rng_), im = g_(rng_);
            one_ += (1.0 - pole_) * (std::complex<double>(re, im) - one_);
            two_ += (1.0 - pole_) * (one_ - two_);
            angle_ *= turn_;
            if (at_ % 4096 == 0) angle_ /= std::abs(angle_);
            out[i] += std::complex<float>(extra_ * two_ * angle_);
        }
    }

private:
    const Stream& st_;
    Kind kind_;
    std::mt19937_64& rng_;
    Noise noise_;
    std::normal_distribution<float> g_;
    size_t cycle_, at_ = 0, step_at_ = 0;
    bool loud_ = false;
    double edge_ = 0.0, pole_ = 0.0, extra_ = 0.0, center_ = 0.0;
    std::complex<double> one_, two_, angle_{1.0, 0.0}, turn_{1.0, 0.0};
};

constexpr std::array<double, 4> kTimes = {1.0, 10.0, 100.0, 1000.0};

struct Null {
    uint64_t cycles = 0;
    std::array<uint64_t, kAirSearchLookCount> looks{}, gate{}, old_align{};
    std::array<std::array<uint64_t, kAirSearchLookCount>, kTimes.size()> align{};
    uint64_t opened = 0, old_opened = 0;     ///< cycles in which a gate opened
    uint64_t filtered = 0;                   ///< cycles through a filter
    uint64_t passed = 0, old_passed = 0;     ///< looks through both stages
    uint64_t fooled = 0, unheld = 0;         ///< cycles with an alignment, and with one but for the ratio at the same offset
    uint64_t lower = 0;                      ///< ratios over 0.93 of the threshold for 1000 times the rate
    double hours = 0.0;
};

/** Both stages at every look of `seconds` of noise, counted against the rule
 *  at 1, 10, 100, and 1000 times the stated rate and against the old sets.
 *  Kind::Other is the plan's own signal, 10 dB over the noise (OtherLow: 4 dB
 *  under it), heard by a
 *  receiver whose plan differs in the pilots' signs, another one every cycle. */
Null nullRun(size_t index, double seconds, uint64_t seed, Kind kind, bool gate_only, bool bare = false) {
    Stream st = makeStream(index, 1);
    if (bare) st.preamble = {};
    AirSearchThresholds old = planCase(index).measured;
    if (old.align[0] == 0.0) {
        old.gate.fill(std::numeric_limits<double>::infinity());
        old.align = old.gate;
    }
    std::array<AirSearchThresholds, kTimes.size()> rule;
    for (size_t i = 0; i < kTimes.size(); ++i) rule[i] = ruleFor(st, kTimes[i]);
    std::array<double, kAirSearchLookCount> open{};
    open.fill(-1.0);
    AirPrefixSearch s1(*st.plan, open);
    auto s2 = std::make_unique<AirAligner>(st.plan, st.preamble);
    std::mt19937_64 rng(seed * 104729 + index);
    Sound sound(st, kind, rng);
    Null n;
    const size_t cycle = static_cast<size_t>(kAirSearchCycleSymbols) * st.Ls;
    n.cycles = static_cast<uint64_t>(std::ceil(seconds * st.ofdm.sample_rate / static_cast<double>(cycle)));
    n.hours = static_cast<double>(n.cycles) * static_cast<double>(cycle) / st.ofdm.sample_rate / 3600.0;
    ComplexBuf heard, added;
    const size_t whole = cycle + st.Ls + st.N;
    for (uint64_t c = 0; c < n.cycles; ++c) {
        // Every cycle starts stage 1 again on its own samples.
        if (c == 0) sound.make(whole, heard);
        else {
            heard.erase(heard.begin(), heard.begin() + static_cast<std::ptrdiff_t>(cycle));
            sound.make(cycle, added);
            heard.insert(heard.end(), added.begin(), added.end());
        }
        if (kind >= Kind::Other) {
            auto other = std::make_shared<AirPilotPlan>();
            std::string why;
            uint32_t salt = static_cast<uint32_t>(rng());
            while (!makeAirPilotPlan(st.ofdm, *other, why, salt)) ++salt;
            s2 = std::make_unique<AirAligner>(other, st.preamble);
            const size_t start = std::uniform_int_distribution<size_t>(0, st.samples.size() - 1)(rng);
            const double turn = 2.0 * kPi * std::uniform_real_distribution<double>(-16.0, 16.0)(rng) / static_cast<double>(st.N);
            const float gain = static_cast<float>(std::sqrt(2.0 * (kind == Kind::Other ? 10.0 : 0.4) / st.noise_at_0db));
            sound.make(whole, heard);
            for (size_t i = 0; i < heard.size(); ++i)
                heard[i] += gain * st.samples[(start + i) % st.samples.size()] *
                            std::complex<float>(std::polar(1.0, std::fmod(turn * static_cast<double>(i), 2.0 * kPi)));
        }
        s1.reset();
        size_t fed = 0;
        bool gate = false, old_gate = false, fooled = false, unheld = false;
        for (size_t l = 0; l < kAirSearchLookCount; ++l) {
            bool ready = false;
            AirPrefixLook look;
            fed += s1.push(heard.data() + fed, heard.size() - fed, ready, look);
            if (!ready) break;
            const size_t at = static_cast<size_t>(look.window_start);
            const AirAlignment a = gate_only ? AirAlignment()
                                             : s2->align(heard.data() + at, heard.size() - at, look.fraction, look.symbols, 1e9, 0.0,
                                                         s1.taps());
            ++n.looks[l];
            const double u2 = look.u * look.u;
            const bool over = u2 >= rule[0].gate[l] * look.spread;
            n.gate[l] += over;
            gate = gate || over;
            old_gate = old_gate || u2 >= old.gate[l];
            // The rule speaks of the ratio alone; the signal of another plan is
            // what the ratio at the same offset is there for.
            const bool own = a.own_ratio >= rule[0].own[l];
            for (size_t i = 0; i < kTimes.size(); ++i)
                n.align[i][l] += a.ratio >= rule[i].align[l] && (kind < Kind::Other || own);
            n.lower += a.ratio >= 0.93 * rule.back().align[l];
            n.old_align[l] += a.ratio >= old.align[l];
            n.passed += gate && own && a.ratio >= rule[0].align[l];
            fooled = fooled || (gate && own && a.ratio >= rule[0].align[l]);
            unheld = unheld || (gate && a.ratio >= rule[0].align[l]);
            n.old_passed += old_gate && a.ratio >= old.align[l];
        }
        n.opened += gate;
        n.filtered += !s1.taps().empty();
        n.fooled += fooled;
        n.unheld += unheld;
        n.old_opened += old_gate;
    }
    return n;
}

/** An interferer with nothing else to be found. */
void testLoudNoise(size_t index) {
    for (const Kind kind : {Kind::Loud15, Kind::Tone15}) {
        const Null n = nullRun(index, 30.0, 2, kind, false);
        check(n.filtered == n.cycles, "an interferer alone is filtered");
        check(n.fooled == 0, "and does not align");
    }
}

void printNull(size_t index, uint64_t seed, int kind, const Null& n) {
    // One line a run, made to be added up: index, kind, 0, seed, hours,
    // cycles, then opened, old opened, passed, old passed, then per look the
    // gate, the four rates, and the old set; last the cycles that aligned and
    // those that went through a filter.
    std::printf("NULL %zu %d 0 %llu %.4f %llu %llu %llu %llu %llu", index, kind,
                static_cast<unsigned long long>(seed), n.hours, static_cast<unsigned long long>(n.cycles),
                static_cast<unsigned long long>(n.opened), static_cast<unsigned long long>(n.old_opened),
                static_cast<unsigned long long>(n.passed), static_cast<unsigned long long>(n.old_passed));
    const auto row = [](const std::array<uint64_t, kAirSearchLookCount>& r) {
        for (const uint64_t v : r) std::printf(" %llu", static_cast<unsigned long long>(v));
    };
    row(n.gate);
    for (const auto& r : n.align) row(r);
    row(n.old_align);
    std::printf(" %llu %llu\n", static_cast<unsigned long long>(n.fooled), static_cast<unsigned long long>(n.filtered));
}

/** The rule against noise: at 1000 times the stated rate the false alignments
 *  can be counted. And another plan's signal, which it does not speak of. */
void testRule(size_t index) {
    std::printf("=== rule %zu (%s) ===\n", index, planCase(index).name);
    const Null n = nullRun(index, index == 1 ? 900.0 : 300.0, 1, Kind::White, false);
    uint64_t counted = 0;
    for (const uint64_t v : n.align.back()) counted += v;
    const double wanted = kTimes.back() * AirSearchRates().false_alignments_per_hour * n.hours;
    std::printf("noise, %.3f h: %llu ratios over the thresholds for 1000 times the rate, %.0f predicted (%llu with 7 %% "
                "lower thresholds); stage 1 open in %llu of %llu cycles\n", n.hours,
                static_cast<unsigned long long>(counted), wanted, static_cast<unsigned long long>(n.lower),
                static_cast<unsigned long long>(n.opened), static_cast<unsigned long long>(n.cycles));
    check(static_cast<double>(counted) > 0.6 * wanted && static_cast<double>(counted) < 1.5 * wanted,
          "the false alignments are as many as the rule says");
    check(static_cast<double>(n.lower) > 1.5 * wanted, "thresholds 7 % lower would not pass that check");
    check(static_cast<double>(n.opened) <= 0.15 * static_cast<double>(n.cycles), "stage 1 stays shut in most cycles");

    const Null o = nullRun(index, index == 1 ? 1500.0 : 240.0, 1, Kind::Other, false);
    std::printf("the signal of %llu other plans: %llu align, %llu would but for the ratio at the same offset\n",
                static_cast<unsigned long long>(o.cycles), static_cast<unsigned long long>(o.fooled),
                static_cast<unsigned long long>(o.unheld));
    // Stated: 0.001 a plan, so 0.08 expected here at most.
    check(o.fooled <= 1, "the pilots of another plan align as seldom as stated");
}

void testRuleUnits() {
    std::printf("=== rule ===\n");
    const Stream st = makeStream(0, 1);
    const auto refuses = [&](const AirPilotPlan& plan, const AirSearchRates& rates) {
        try {
            airSearchThresholds(plan, st.preamble, rates);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    check(refuses(AirPilotPlan(), {}), "an empty plan is refused");
    check(refuses(*st.plan, {0.0, 0.1}) && refuses(*st.plan, {1.0, std::numeric_limits<double>::quiet_NaN()}),
          "rates that are not above zero are refused");
    bool sound = true, falls = true, bare = true;
    for (size_t i = 0; i < kPlans; ++i) {
        const Stream s = makeStream(i, 1);
        const AirSearchThresholds a = ruleFor(s), b = ruleFor(s, 10.0);
        const AirSearchThresholds none = airSearchThresholds(*s.plan, {});
        for (size_t l = 0; l < kAirSearchLookCount; ++l) {
            sound = sound && a.align[l] > 1.3 && a.align[l] < 4.0 && a.gate[l] > 1.0 && a.gate[l] < 12.0;
            falls = falls && b.align[l] < a.align[l];
            bare = bare && none.align[l] > 1.3 && none.align[l] < 4.0;
        }
    }
    check(sound, "every plan has thresholds in a sensible range");
    check(falls, "more false alignments allowed, lower thresholds");
    check(bare, "and without preambles");
}

void printRule(size_t index) {
    const Stream st = makeStream(index, 1);
    const auto t0 = std::chrono::steady_clock::now();
    const AirSearchThresholds r = airSearchThresholds(*st.plan, st.preamble);
    for (int i = 0; i < 19; ++i) airSearchThresholds(*st.plan, st.preamble);
    const double ms = 50.0 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    size_t carrying = 0;
    for (const int g : st.plan->group) carrying += g >= 0;
    std::printf("plan %zu (%s): FFT %zu, prefix %zu, %zu pilots with the word, %zu groups, %zu symbols a frame, period %u, "
                "rule %.2f ms\n", index, planCase(index).name, st.N, st.L, carrying, st.plan->groups, st.plan->symbols,
                st.period, ms);
    const AirSearchThresholds& old = planCase(index).measured;
    std::printf("  align rule");
    for (const double v : r.align) std::printf(" %.2f", v);
    std::printf("\n  own rule  ");
    for (const double v : r.own) std::printf(" %.2f", v);
    std::printf("\n  align old ");
    for (const double v : old.align) std::printf(" %.2f", v);
    std::printf("\n  gate rule ");
    for (const double v : r.gate) std::printf(" %.2f", v);
    std::printf("\n");
    if (old.align[0] == 0.0) return;
    // The rate the rule gives the measured set: each look's times the stated one.
    double sum = 0.0;
    std::printf("  old set, times the stated rate");
    for (size_t l = 0; l < kAirSearchLookCount; ++l) {
        double lo = -12.0, hi = 5.0;   // powers of ten
        for (int i = 0; i < 16; ++i) {
            const double mid = 0.5 * (lo + hi);
            (ruleFor(st, std::pow(10.0, mid)).align[l] > old.align[l] ? lo : hi) = mid;
        }
        std::printf(" %.2g", std::pow(10.0, lo));
        sum += std::pow(10.0, lo) / static_cast<double>(kAirSearchLookCount);
    }
    std::printf("; all looks %.3g\n", sum);
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "all";
    const size_t index = argc > 2 ? static_cast<size_t>(std::strtoul(argv[2], nullptr, 10)) : 0;
    if (index >= kPlans) {
        std::printf("no plan %zu\n", index);
        return 2;
    }
    if (what == "all" || what == "filter") testFilter();
    if (what == "all" || what == "units") {
        testUnits();
        testRuleUnits();
    }
    if (what == "all") {
        for (size_t i = 0; i < 4; ++i) {
            testAlign(i);
            testNoise(i);
            testPaths(i);
            testRule(i);
        }
    }
    if (what == "align" && argc > 2) testAlign(index);
    if (what == "noise" && argc > 2) {
        testNoise(index);
        testLoudNoise(index);
    }
    if (what == "paths" && argc > 2) testPaths(index);
    if (what == "deep" && argc > 5) {
        const size_t runs = static_cast<size_t>(std::strtoul(argv[3], nullptr, 10));
        const uint64_t seed = std::strtoull(argv[4], nullptr, 10);
        const double snr = std::strtod(argv[5], nullptr);
        const double times = argc > 6 ? std::strtod(argv[6], nullptr) : 1.0;
        const Tally t = tuneIns(index, runs, seed, snr, times);
        std::printf("rate x%g ", times);
        printTally(index, snr, seed, t);
        check(t.right == runs, "every tune-in aligns at the truth");
    }
    if (what == "quiet" && argc > 4) {
        const uint64_t seed = std::strtoull(argv[4], nullptr, 10);
        const Quiet q = quiet(index, std::strtod(argv[3], nullptr), seed);
        printQuiet(index, seed, q);
        check(q.aligned == 0, "white noise does not align");
    }
    if (what == "forced" && argc > 4) {
        const uint64_t seed = std::strtoull(argv[4], nullptr, 10);
        const Quiet q = quiet(index, std::strtod(argv[3], nullptr), seed, true);
        printQuiet(index, seed, q);
        printForced(index, q);
        check(q.aligned == 0, "white noise does not align with the gate forced open");
    }
    if (what == "against" && argc > 2) testRule(index);
    if (what == "rule" && argc > 2) {
        printRule(index);
        check(true, "printed");
    }
    if (what == "null" && argc > 4) {
        const uint64_t seed = std::strtoull(argv[4], nullptr, 10);
        const int kind = argc > 5 ? std::atoi(argv[5]) : 0;
        printNull(index, seed, kind,
                  nullRun(index, std::strtod(argv[3], nullptr), seed, static_cast<Kind>(kind),
                          argc > 6 && std::string(argv[6]) == "gate", argc > 6 && std::string(argv[6]) == "bare"));
        check(true, "counted");
    }
    if (what == "time" && argc > 2) {
        timePlan(index);
        check(true, "timed");
    }
    std::printf("air_search_test %s: %d checks, %d failures\n", what.c_str(), g_checks, g_fail);
    return g_fail == 0 && g_checks > 0 ? 0 : 1;
}
