// air_tune_in_test: word, counter, and timing from any symbol of a
// transmission, with the search in front, on the transmitter's own signal and
// on noise.
//
//   air_tune_in_test                      every section below that checks
//   air_tune_in_test units                refusals, an attempt through AirTuneIn
//                                         against a reader and decisions alone,
//                                         a start inside a preamble, failed places
//   air_tune_in_test plan I               a few tune-ins on plan I and noise with
//                                         the readers forced to start
//   air_tune_in_test loud I                a few beside strong and weak interferers,
//                                         and over a sloping receiver, where the
//                                         filter must stay out
//   air_tune_in_test run I RUNS SEED SNR PRE [PPM] [PATHS]
//                                         RUNS tune-ins from random places at SNR dB
//                                         a data cell; PRE 1: preambles in the
//                                         stream, 0: none; PPM clock offset; PATHS
//                                         0: one path, 1: two still paths of equal
//                                         power, 2: the same, fading at 1 Hz; 3 .. 5
//                                         one path into a receiver with a notch at
//                                         0 Hz, with a filter 5 dB down at both edges
//                                         of the band, with one that falls by 12 dB
//                                         across it; 6: six still paths of random
//                                         gains, 7: the same, fading at 1 Hz
//   air_tune_in_test noise I SECONDS SEED SECONDS of white noise, 15 phases
//                                         started again whenever they end
//   air_tune_in_test cpu I                processor time with 15 phases
//   air_tune_in_test beside I RUNS SEED OVER KIND DB [PATHS]
//                                         RUNS listeners OVER dB above the loss
//                                         point of mode 48 beside an interferer in
//                                         the band, DB over the noise of the whole
//                                         sample rate: KIND 0 none, 1 noise through
//                                         one pole, 2 a tone. How many get through
//                                         each stage, given the truth from the one
//                                         before, and through all of them
//
// Plans 0 .. 3 are FFT 64, SSB, FFT 128, and FFT 256; 4 .. 10 the factory
// presets (slot I - 4).
#include "air_tune_in.hpp"

#include "air_test_signal.hpp"
#include "fft_engine.hpp"
#include "link_modes.hpp"

#include <algorithm>
#include <chrono>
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

constexpr double kPi2 = 6.28318530717958647692;
constexpr size_t kPlans = 11;

int g_fail = 0;
int g_checks = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

const char* kNames[kPlans] = {"FFT 64", "SSB", "FFT 128", "FFT 256", "Robust", "Standard", "HD Audio",
                              "High Capacity", "Ultra HD", "Broadcast Studio", "Emergency"};

OFDMParams ofdmOf(size_t i) {
    if (i < 4) return airtest::measuredPlans()[i].p;
    struct Preset { uint16_t fft; uint32_t rate; CyclicPrefix cp; float bw; };
    static const Preset p[7] = {{256, 48000, CyclicPrefix::CP_1_4, 8000.f},   {256, 48000, CyclicPrefix::CP_1_8, 16000.f},
                                {512, 48000, CyclicPrefix::CP_1_8, 16000.f},  {1024, 48000, CyclicPrefix::CP_1_16, 20000.f},
                                {2048, 96000, CyclicPrefix::CP_1_32, 40000.f}, {4096, 192000, CyclicPrefix::CP_1_32, 80000.f},
                                {512, 48000, CyclicPrefix::CP_1_4, 6000.f}};
    OFDMParams q = airtest::ofdmOf(p[i - 4].fft, p[i - 4].rate, p[i - 4].cp, 0);
    q.target_bw_hz = p[i - 4].bw;
    return q;
}

// ---------------------------------------------------------------------------
// The stream and what a receiver hears of it
// ---------------------------------------------------------------------------

struct Stream {
    OFDMParams ofdm;
    std::unique_ptr<airtest::Signal> sig;
    ComplexBuf samples;          ///< noiseless, two superframes
    std::shared_ptr<const AirPilotPlan> plan;
    AirPreamblePattern pattern;  ///< as the receiver is told it
    bool preambles = true;
    double clock_ppm = 0.0;
    size_t Ls = 0, L = 0, N = 0, S = 0, super = 0;
    double noise_at_0db = 0.0;
    double edge = 0.0;           ///< outermost carrier, of the sample rate
    std::vector<float> band;     ///< band filter of the noise; empty: none
};

Stream makeStream(size_t index, uint64_t seed, bool preambles, double ppm) {
    Stream st;
    airtest::SignalConfig c;
    c.ofdm = ofdmOf(index);
    c.fill_bytes = 4096;
    c.seed = seed;
    c.preambles = preambles;
    c.clock_ppm = ppm;
    st.sig = std::make_unique<airtest::Signal>(c);
    st.sig->appendSuperframe(st.samples);
    st.super = st.samples.size();
    st.sig->appendSuperframe(st.samples);
    c.esn0_db = 0.0;
    st.noise_at_0db = airtest::Signal(c).noiseVariance();
    st.ofdm = c.ofdm;
    st.plan = st.sig->plan();
    st.preambles = preambles;
    st.clock_ppm = ppm;
    st.Ls = c.ofdm.symbolLength();
    st.L = c.ofdm.cpLength();
    st.N = c.ofdm.fft_size;
    st.S = st.sig->symbols();
    st.pattern.interval_frames = preambles ? st.sig->P_pre() : 0;
    st.pattern.long_symbols = st.sig->K();
    st.pattern.short_samples = static_cast<uint32_t>(kAirPreambleShortSymbols * st.Ls);
    // The band filter: a windowed sinc cut off 17.5 subcarriers beyond the
    // outermost carrier.
    const SubcarrierAllocation alloc = computeAllocation(c.ofdm);
    int outer = 0;
    for (const auto* list : {&alloc.data_indices, &alloc.pilot_indices})
        for (const size_t bin : *list) {
            const int k = bin < st.N / 2 ? static_cast<int>(bin) : static_cast<int>(bin) - static_cast<int>(st.N);
            outer = std::max(outer, std::abs(k));
        }
    st.edge = outer / static_cast<double>(st.N);
    const double cut = (outer + 17.5) / static_cast<double>(st.N);
    if (cut < 0.5) {
        const int half = 127;
        for (int i = -half; i <= half; ++i) {
            const double x = 0.5 * kPi2 * 2.0 * cut * i;
            const double sinc = i == 0 ? 2.0 * cut : 2.0 * cut * std::sin(x) / x;
            st.band.push_back(static_cast<float>(sinc * (0.54 + 0.46 * std::cos(0.5 * kPi2 * i / half))));
        }
    }
    return st;
}

/** A narrow interferer inside the band: noise through one pole at radius 0.97
 *  (3 % of the sample rate wide), or a steady tone. */
enum class Beside { None, Band, Tone };

struct Interferer {
    Beside kind = Beside::None;
    double db = 0.0;             ///< its power over the noise of the whole sample rate
    double center = 0.0;         ///< of the sample rate
};

class Noise {
public:
    Noise(const std::vector<float>& taps, double variance, std::mt19937_64& rng, const Interferer& beside = {})
        : taps_(taps), rng_(rng), g_(0.f, static_cast<float>(std::sqrt(variance / 2.0))), kind_(beside.kind),
          turn_(std::polar(1.0, kPi2 * beside.center)) {
        const double times = std::pow(10.0, 0.1 * beside.db);
        level_ = kind_ == Beside::Tone ? std::sqrt(variance * times) : std::sqrt(times * (1.0 - kRadius * kRadius));
        if (kind_ == Beside::Band)
            for (int i = 0; i < 400; ++i) white();
        for (size_t i = 1; i < taps_.size(); ++i) held_.push_back(white());
    }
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
    static constexpr double kRadius = 0.97;
    ComplexSample white() {
        const float re = g_(rng_), im = g_(rng_);
        if (kind_ == Beside::None) return ComplexSample(re, im);
        if (kind_ == Beside::Tone) {
            other_ = std::polar(level_, std::arg(other_ == 0.0 ? turn_ : other_ * turn_));
        } else {
            const float re2 = g_(rng_), im2 = g_(rng_);
            other_ = kRadius * turn_ * other_ + level_ * std::complex<double>(re2, im2);
        }
        return ComplexSample(re, im) + ComplexSample(other_);
    }
    const std::vector<float>& taps_;
    std::mt19937_64& rng_;
    std::normal_distribution<float> g_;
    Beside kind_;
    std::complex<double> turn_, other_{0.0, 0.0};
    double level_ = 0.0;
    ComplexBuf held_;
};

/** A Gaussian Doppler spectrum of spread fd Hz as a sum of sinusoids; fd 0: one
 *  gain of random phase. */
struct Path {
    std::vector<double> f, ph;
    double a = 0.0;
    Path() = default;
    Path(std::mt19937_64& r, double fd, double power) {
        std::normal_distribution<double> n;
        std::uniform_real_distribution<double> u(0.0, kPi2);
        const int M = fd > 0.0 ? 16 : 1;
        for (int i = 0; i < M; ++i) {
            f.push_back(n(r) * fd * 0.5);
            ph.push_back(u(r));
        }
        a = std::sqrt(power / M);
    }
    std::complex<double> at(double t) const {
        std::complex<double> s(0.0, 0.0);
        for (size_t i = 0; i < f.size(); ++i) s += std::polar(a, kPi2 * f[i] * t + ph[i]);
        return s;
    }
};

size_t echoSamples(const Stream& st) {
    // 2 ms at 8 kHz, 0.42 ms at the other rates.
    return st.ofdm.sample_rate == 8000 ? 16u : static_cast<size_t>(20 * st.ofdm.sample_rate / 48000);
}

bool hasEchoes(int paths) { return paths == 1 || paths == 2 || paths >= 6; }

/** Taps around the middle one of a receive filter whose level over the band is
 *  `db(f)`, f running from -1 to 1 over it, and stays what it is at the edges
 *  outside it. No longer than half a prefix. */
template <class F> ComplexBuf receiveFilter(const Stream& st, F db) {
    const int half = std::max(2, static_cast<int>(st.L) / 4), n = 1024;
    ComplexBuf h;
    for (int k = -half; k <= half; ++k) {
        std::complex<double> sum(0.0, 0.0);
        for (int i = 0; i < n; ++i) {
            const double f = (i - n / 2) / static_cast<double>(n);
            sum += std::pow(10.0, 0.05 * db(std::clamp(f / st.edge, -1.0, 1.0))) * std::polar(1.0, kPi2 * f * k);
        }
        h.push_back(ComplexSample(sum * ((0.54 + 0.46 * std::cos(0.5 * kPi2 * k / (half + 1))) / n)));
    }
    return h;
}

/** What one listener hears, made as far as it is asked for. */
class Heard {
public:
    Heard(const Stream& st, double snr_db, int paths, std::mt19937_64& rng, const Interferer& beside = {})
        : st_(st), rng_(rng), paths_(paths),
          noise_(st.band, st.noise_at_0db * std::pow(10.0, -snr_db / 10.0), rng, beside) {
        start = std::uniform_int_distribution<size_t>(echoSamples(st), st.super - 1)(rng);
        offset = std::uniform_real_distribution<double>(-16.0, 16.0)(rng);
        phase_ = std::uniform_real_distribution<double>(0.0, kPi2)(rng);
        if (paths == 1 || paths == 2) {
            a_ = Path(rng, paths == 2 ? 1.0 : 0.0, 0.5);
            b_ = Path(rng, paths == 2 ? 1.0 : 0.0, 0.5);
        }
        if (paths == 4) filter_ = receiveFilter(st, [](double f) { return -5.0 * f * f; });
        if (paths == 5) filter_ = receiveFilter(st, [](double f) { return -6.0 * f; });
        for (int k = 0; paths >= 6 && k < 6; ++k) {
            std::exponential_distribution<double> power(6.0);
            many_.emplace_back(rng, paths == 7 ? 1.0 : 0.0, paths == 7 ? 1.0 / 6.0 : power(rng));
        }
    }
    /** At least `n` samples, as far as the stream goes. */
    bool upTo(size_t n) {
        if (n <= x.size()) return true;
        if (start + n > st_.samples.size()) return false;
        const size_t want = std::min(st_.samples.size() - start, n + 16 * st_.Ls);
        if (paths_ < 3 || paths_ > 5) {
            receive(x, want);
            return true;
        }
        // Through the receiver's own hardware, signal and noise alike.
        if (paths_ == 3) {
            const size_t was = x.size();
            receive(x, want);
            const double r = 1.0 - 0.5 * kPi2 / static_cast<double>(st_.N);
            for (size_t i = was; i < want; ++i) {
                const std::complex<double> in(x[i]);
                notch_ = in - last_ + r * notch_;
                last_ = in;
                x[i] = ComplexSample(notch_);
            }
            return true;
        }
        const size_t half = filter_.size() / 2;
        receive(raw_, std::min(st_.samples.size() - start, want + half));
        for (size_t i = x.size(); i < want; ++i) {
            ComplexSample v(0.f, 0.f);
            for (size_t k = 0; k < filter_.size(); ++k)
                if (i + half >= k && i + half - k < raw_.size()) v += filter_[k] * raw_[i + half - k];
            x.push_back(v);
        }
        return true;
    }
    ComplexBuf x;
    size_t start = 0;
    double offset = 0.0;   ///< subcarriers

private:
    /** The signal over its paths and the noise, on to `total` samples. */
    void receive(ComplexBuf& y, size_t total) {
        const size_t was = y.size(), more = total - was;
        noise_.make(more, added_);
        y.resize(total);
        const double step = kPi2 * offset / static_cast<double>(st_.N);
        const size_t d = echoSamples(st_);
        std::complex<double> ga, gb;
        for (size_t i = was; i < was + more; ++i) {
            const double turn = std::fmod(phase_ + step * static_cast<double>(i), kPi2);
            std::complex<float> v = st_.samples[start + i];
            if (paths_ >= 6) {
                if (i == was || (i & 63) == 0) {
                    gains_.clear();
                    for (const Path& p : many_) gains_.push_back(ComplexSample(p.at(static_cast<double>(i) / st_.ofdm.sample_rate)));
                }
                v = 0.f;
                for (size_t k = 0; k < gains_.size(); ++k) v += gains_[k] * st_.samples[start + i - k * d / 5];
            } else if (paths_ > 0 && paths_ < 3) {
                if (i == was || (i & 63) == 0) {
                    const double t = static_cast<double>(i) / st_.ofdm.sample_rate;
                    ga = a_.at(t);
                    gb = b_.at(t);
                }
                v = std::complex<float>(ga) * v + std::complex<float>(gb) * st_.samples[start + i - d];
            }
            y[i] = v * ComplexSample(static_cast<float>(std::cos(turn)), static_cast<float>(std::sin(turn))) +
                   added_[i - was];
        }
    }
    const Stream& st_;
    std::mt19937_64& rng_;
    int paths_;
    Noise noise_;
    ComplexBuf added_, raw_, filter_, gains_;
    Path a_, b_;
    std::vector<Path> many_;
    std::complex<double> last_{0.0, 0.0}, notch_{0.0, 0.0};
    double phase_ = 0.0;
};

/** The frame of the stream that holds the symbol whose prefix starts at about
 *  `at` (a position in the stream's samples), and that symbol. */
struct Truth { uint32_t counter = 0, symbol = 0; double error = 0.0; };

Truth truthAt(const Stream& st, double at) {
    const auto& frames = st.sig->frames();
    const double Ls = static_cast<double>(st.Ls) * (1.0 + st.clock_ppm * 1e-6);
    size_t lo = 0, hi = frames.size() - 1;
    while (lo < hi) {
        const size_t mid = (lo + hi + 1) / 2;
        if (st.sig->rxPosition(static_cast<double>(frames[mid].tx_start)) <= at + 0.5 * Ls) lo = mid;
        else hi = mid - 1;
    }
    Truth t;
    const double first = st.sig->rxPosition(static_cast<double>(frames[lo].tx_start));
    const long s = std::lround((at - first) / Ls);
    t.counter = static_cast<uint32_t>(frames[lo].A % kAirSuperframeFrames);
    t.symbol = s < 0 || s >= static_cast<long>(st.S) ? 0xFFFFu : static_cast<uint32_t>(s);
    t.error = at - (first + static_cast<double>(s) * Ls);
    return t;
}

// ---------------------------------------------------------------------------
// One tune-in: search, then every phase
// ---------------------------------------------------------------------------

struct Receiver {
    AirSearchThresholds thr;
    AirPrefixSearch s1;
    AirAligner align;
    AirTuneIn tune;
    Receiver(const Stream& st)
        : thr(airSearchThresholds(*st.plan, st.pattern)), s1(*st.plan, thr.gate), align(st.plan, st.pattern),
          tune(st.ofdm, st.plan, st.pattern) {}
};

struct Result {
    bool confirmed = false;
    bool wrong_word = false, wrong_counter = false, wrong_place = false, wrong_offset = false;
    bool echo_in = false;        ///< the window takes in a neighbor symbol through one path
    double seconds = 0.0;        ///< from the first sample heard to the confirming symbol's end
    size_t attempts = 0, phases = 0;
    CarrierAcquireFail fail = CarrierAcquireFail::None;   ///< of the first attempt
    bool ambiguous = false;
    double timing_error = 0.0;   ///< samples, when confirmed
    uint64_t transforms = 0;
    // The first alignment.
    double align_seconds = 0.0;
    double align_timing = 0.0;   ///< error, samples
    double align_offset = 0.0;   ///< error, subcarriers
    bool   align_right = false;  ///< timing, offset, and the true phase among those handed on
};

/** The position in the pattern of the symbol that starts at about `at` (a
 *  position in the stream's samples), and its timing error. */
uint32_t truePhase(const Stream& st, double at, double& error) {
    const auto& frames = st.sig->frames();
    const double Ls = static_cast<double>(st.Ls) * (1.0 + st.clock_ppm * 1e-6);
    const uint32_t every = std::max<uint32_t>(st.pattern.interval_frames, 1);
    const uint32_t slots = st.pattern.interval_frames == 0 ? 0u : static_cast<uint32_t>(st.sig->preambleSymbols());
    for (const airtest::FrameInfo& f : frames) {
        const double first = st.sig->rxPosition(static_cast<double>(f.tx_start));
        const long s = std::lround((at - first) / Ls);
        if (s >= static_cast<long>(st.S)) continue;
        error = at - (first + static_cast<double>(s) * Ls);
        const long p = static_cast<long>(slots + (f.A % every) * st.S) + s;
        const long period = static_cast<long>(slots + every * st.S);
        return static_cast<uint32_t>(((p % period) + period) % period);
    }
    error = 0.0;
    return 0xFFFFFFFFu;
}

bool rightAlignment(const Stream& st, const Heard& h, size_t at, double fraction, const AirAlignment& a, double& timing,
                    double& offset) {
    const uint32_t p = truePhase(st, static_cast<double>(h.start + at), timing);
    offset = a.offset + fraction - h.offset;
    bool among = false;
    for (size_t i = 0; i < a.phase_count; ++i) among = among || a.phases[i] == p;
    return among && std::fabs(offset) < 0.25 && std::fabs(timing) <= 0.5 * static_cast<double>(st.L) + 1.0;
}

/** Symbols up to which the search's later readings of the timing are handed on. */
constexpr uint32_t kSettled = 64;

void judge(const Stream& st, const Heard& h, const AirTuneInResult& r, int paths, double offset_found, Result& out) {
    out.confirmed = true;
    out.seconds = static_cast<double>(r.info.at_confirmed) / st.ofdm.sample_rate;
    out.wrong_word = r.info.mode != 48;
    const Truth t = truthAt(st, static_cast<double>(h.start) + static_cast<double>(r.next_symbol_start));
    out.wrong_counter = t.counter != r.next_counter;
    out.timing_error = t.error;
    const double half = 0.5 * static_cast<double>(st.L);
    const double echo = hasEchoes(paths) ? static_cast<double>(echoSamples(st)) : 0.0;
    out.wrong_place = t.symbol != r.next_symbol || t.error < -half - 1.0 || t.error > half + echo + 1.0;
    out.echo_in = t.error < echo - half - 1.0 || t.error > half + 1.0;
    out.wrong_offset = std::fabs(offset_found - h.offset) >= 0.25;
}

Result tuneIn(const Stream& st, Receiver& rx, Heard& h, int paths) {
    Result out;
    size_t base = 0;                     // where the search began
    const size_t limit = st.samples.size() - h.start;
    rx.s1.reset();
    size_t fed = 0;
    while (true) {
        if (!h.upTo(fed + st.Ls)) return out;
        bool ready = false;
        AirPrefixLook look;
        fed += rx.s1.push(h.x.data() + fed, h.x.size() - fed, ready, look);
        if (!ready || !look.gate) continue;
        const size_t at = base + static_cast<size_t>(look.window_start);
        const AirAlignment a =
            rx.align.align(h.x.data() + at, h.x.size() - at, look.fraction, look.symbols, rx.thr.align[look.look],
                           rx.thr.own[look.look], rx.s1.taps());
        if (!a.aligned) continue;

        const double offset = a.offset + look.fraction;
        if (++out.attempts == 1) {
            out.align_seconds = static_cast<double>(fed) / st.ofdm.sample_rate;
            out.align_right = rightAlignment(st, h, at, look.fraction, a, out.align_timing, out.align_offset);
        }
        out.phases = std::max(out.phases, a.phase_count);
        rx.tune.start(static_cast<int64_t>(at), offset * st.ofdm.sample_rate / static_cast<double>(st.N),
                      look.symbols, a.phases.data(), a.phase_count, rx.s1.taps());
        AirPrefixLook later = look;     // the search's latest reading of the cycle
        while (rx.tune.status() == AirTuneIn::Status::Running) {
            const int64_t end = rx.tune.needEnd();
            if (later.symbols < kSettled &&
                end > static_cast<int64_t>(at + static_cast<size_t>(kAirSearchLooks[later.look + 1]) * st.Ls)) {
                // The search goes on over the same cycle, and every look up to
                // the one at 64 symbols gives the timing again.
                const size_t was = later.look;
                while (later.look == was) {
                    if (!h.upTo(fed + st.Ls)) return out;
                    bool more = false;
                    AirPrefixLook next;
                    fed += rx.s1.push(h.x.data() + fed, h.x.size() - fed, more, next);
                    if (more) later = next;
                }
                const long long Ls = static_cast<long long>(st.Ls);
                long long d = (static_cast<long long>(later.window_start) - static_cast<long long>(look.window_start)) % Ls;
                if (d < 0) d += Ls;
                if (d >= Ls / 2) d -= Ls;
                rx.tune.retime(d, 0.5 * later.symbols);
                continue;
            }
            if (end > static_cast<int64_t>(limit) || !h.upTo(static_cast<size_t>(end))) {
                out.transforms += rx.tune.transforms();
                return out;
            }
            rx.tune.step(h.x.data(), 0, h.x.size());
        }
        out.transforms += rx.tune.transforms();
        if (rx.tune.status() == AirTuneIn::Status::Confirmed) {
            judge(st, h, rx.tune.result(), paths, offset, out);
            return out;
        }
        if (out.attempts == 1) {
            out.fail = rx.tune.failure();
            out.ambiguous = rx.tune.ambiguous();
        }
        if (out.attempts >= 6) return out;
        base = fed;                     // a fresh window at the failure
        rx.s1.reset();
    }
}

/** A start at the first preamble after the same sample, found without error and
 *  at the true carrier offset: the receiver as it is. Seconds to confirmation,
 *  or a negative number. */
double atPreamble(const Stream& st, Receiver& rx, Heard& h) {
    size_t from = h.start;
    for (size_t attempt = 0; attempt < 3; ++attempt) {
        int64_t at = -1;
        for (const airtest::FrameInfo& f : st.sig->frames()) {
            if (!f.preamble) continue;
            const double p = st.sig->rxPosition(static_cast<double>(f.tx_start - st.sig->preambleSymbols() * st.Ls));
            if (p >= static_cast<double>(from)) {
                at = std::llround(p) - static_cast<int64_t>(h.start);
                break;
            }
        }
        if (at < 0) return -1.0;
        const uint32_t phase = 0;
        rx.tune.start(at, h.offset * st.ofdm.sample_rate / static_cast<double>(st.N),
                      2 * static_cast<uint32_t>(st.sig->preambleSymbols()), &phase, 1);
        while (rx.tune.status() == AirTuneIn::Status::Running) {
            const int64_t end = rx.tune.needEnd();
            if (!h.upTo(static_cast<size_t>(end))) return -1.0;
            rx.tune.step(h.x.data(), 0, h.x.size());
        }
        if (rx.tune.status() == AirTuneIn::Status::Confirmed)
            return static_cast<double>(rx.tune.result().info.at_confirmed) / st.ofdm.sample_rate;
        from = h.start + static_cast<size_t>(rx.tune.needEnd());
    }
    return -1.0;
}

double quantile(std::vector<double> v, double q) {
    if (v.empty()) return -1.0;
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1) + 0.5)];
}

struct Tally {
    size_t runs = 0, confirmed = 0, first_try = 0, wrong_word = 0, wrong_counter = 0, wrong_place = 0,
           wrong_offset = 0, ambiguous = 0, most_phases = 0, today_missed = 0, echo_in = 0;
    size_t fails[11] = {};
    double worst_timing = 0.0;
    std::vector<double> time, today;
};

Tally tuneIns(size_t index, size_t runs, uint64_t seed, double snr, bool pre, double ppm, int paths, bool print) {
    const Stream st = makeStream(index, 1000 + seed, pre, ppm);
    Receiver rx(st);
    // Today's receiver needs preambles: it is run on a stream that has them.
    std::unique_ptr<Stream> with;
    std::unique_ptr<Receiver> rx_with;
    if (!pre) {
        with = std::make_unique<Stream>(makeStream(index, 1000 + seed, true, ppm));
        rx_with = std::make_unique<Receiver>(*with);
    }
    const Stream& ref = pre ? st : *with;
    Receiver& ref_rx = pre ? rx : *rx_with;
    Tally t;
    for (size_t i = 0; i < runs; ++i) {
        const uint64_t mix = (seed * 1000003 + i) * 31 + index;
        std::mt19937_64 rng(mix);
        Heard h(st, snr, paths, rng);
        const Result r = tuneIn(st, rx, h, paths);
        std::mt19937_64 rng2(mix);
        Heard h2(ref, snr, paths, rng2);
        const double today = atPreamble(ref, ref_rx, h2);
        ++t.runs;
        t.most_phases = std::max(t.most_phases, r.phases);
        t.ambiguous += r.ambiguous;
        if (today >= 0.0) t.today.push_back(today);
        else ++t.today_missed;
        if (r.attempts > 0 && !(r.confirmed && r.attempts == 1)) ++t.fails[static_cast<int>(r.fail)];
        if (r.confirmed) {
            ++t.confirmed;
            t.first_try += r.attempts == 1;
            t.wrong_word += r.wrong_word;
            t.wrong_counter += r.wrong_counter;
            t.wrong_place += r.wrong_place;
            t.wrong_offset += r.wrong_offset;
            t.echo_in += r.echo_in;
            if (std::fabs(r.timing_error) > std::fabs(t.worst_timing)) t.worst_timing = r.timing_error;
            t.time.push_back(r.seconds);
            if (print && (r.wrong_word || r.wrong_counter || r.wrong_place || r.wrong_offset))
                std::printf("    wrong: run %zu word %d counter %d place %d offset %d, timing %.1f samples\n", i,
                            r.wrong_word, r.wrong_counter, r.wrong_place, r.wrong_offset, r.timing_error);
        }
    }
    return t;
}

void printTally(size_t index, uint64_t seed, double snr, bool pre, double ppm, int paths, const Tally& t) {
    std::printf("plan %zu (%s) %.2f dB seed %llu pre %d ppm %.0f paths %d: %zu tune-ins, %zu confirmed (%zu at the first "
                "alignment), wrong word %zu, counter %zu, place %zu, offset %zu, ambiguous %zu, most phases %zu, worst "
                "timing %.1f samples, echo in the window %zu; time median %.3f s, p90 %.3f s; today median %.3f s, p90 %.3f s, missed %zu",
                index, kNames[index], snr, static_cast<unsigned long long>(seed), pre, ppm, paths, t.runs, t.confirmed,
                t.first_try, t.wrong_word, t.wrong_counter, t.wrong_place, t.wrong_offset, t.ambiguous, t.most_phases,
                t.worst_timing, t.echo_in, quantile(t.time, 0.5), quantile(t.time, 0.9), quantile(t.today, 0.5),
                quantile(t.today, 0.9), t.today_missed);
    static const char* names[] = {"None", "WordDeadline", "CounterDeadline", "CounterOffPreamble", "CounterDisagrees",
                                  "WordDisagrees", "RepeatDeadline", "Timing", "PreambleAbsent", "SamplesLost", "Requested"};
    for (int f = 0; f < 11; ++f)
        if (t.fails[f]) std::printf(", first attempt %s %zu", names[f], t.fails[f]);
    std::printf("\nT");
    for (const double v : t.time) std::printf(" %.4f", v);
    std::printf("\nB");
    for (const double v : t.today) std::printf(" %.4f", v);
    std::printf("\n");
}

// ---------------------------------------------------------------------------
// Beside an interferer, stage by stage
// ---------------------------------------------------------------------------

struct Stages {
    size_t runs = 0;
    size_t gate = 0;             ///< stage 1 opens within a cycle
    size_t timing = 0;           ///< its timing is right at the last look, whatever the gate says
    size_t forced = 0;           ///< stage 2 aligns right within a cycle with the gate held open
    size_t told = 0;             ///< the same from the true timing and offset fraction
    size_t false_align = 0;      ///< the first alignment of `forced` was wrong
    size_t read = 0;             ///< word and counter confirmed from the true place
    size_t aligned = 0, align_right = 0;   ///< the whole chain: an alignment, and the first one right
    size_t confirmed = 0, wrong = 0;       ///< and a confirmation, and one that is wrong
    size_t fails[11] = {};       ///< of `read`
    size_t filtered = 0;         ///< the first cycle went through a filter
    /** Listeners to whom the interferer leaves enough for mode 48 to decode, and
     *  those of them who were confirmed. */
    size_t reach = 0, reach_confirmed = 0;
    std::vector<double> loss, time, align_time, offset_error, timing_error;
};

/** What the interferer costs a decoder that weighs every carrier by its own
 *  noise, dB: the mean over the carriers of one over the noise, against that
 *  without the interferer. */
double idealLoss(const Stream& st, const Interferer& other, uint64_t seed) {
    if (other.kind == Beside::None) return 0.0;
    std::mt19937_64 rng(seed);
    const std::vector<float> flat;
    Noise noise(flat, 1.0, rng, other);
    FFTEngine fft(st.N);
    std::vector<double> power(st.N, 0.0);
    ComplexBuf in, out(st.N);
    const int symbols = 100;
    for (int m = 0; m < symbols; ++m) {
        noise.make(st.N, in);
        fft.forward(in, out);
        for (size_t b = 0; b < st.N; ++b) power[b] += static_cast<double>(std::norm(out[b]));
    }
    const SubcarrierAllocation alloc = computeAllocation(st.ofdm);
    double sum = 0.0;
    for (const size_t b : alloc.data_indices) sum += static_cast<double>(st.N) * (symbols - 1) / power[b];
    return -10.0 * std::log10(sum / static_cast<double>(alloc.data_indices.size()));
}

Stages beside(size_t index, size_t runs, uint64_t seed, double snr, Beside kind, double db, int paths) {
    const Stream st = makeStream(index, 1000 + seed, true, 0.0);
    Receiver rx(st);
    AirTuneIn told(st.ofdm, st.plan, st.pattern);
    Stages t;
    for (size_t i = 0; i < runs; ++i) {
        const uint64_t mix = (seed * 1000003 + i) * 31 + index;
        std::mt19937_64 rng(mix);
        std::mt19937_64 place(mix ^ 0x5bd1e995u);
        const Interferer other{kind, db, std::uniform_real_distribution<double>(-0.9, 0.9)(place) * st.edge};
        Heard h(st, snr, paths, rng, other);
        ++t.runs;
        t.loss.push_back(idealLoss(st, other, mix + 1));
        const bool reach = t.loss.back() <= snr - static_cast<double>(linkModeLossPointDb(48));
        t.reach += reach;
        const Result r = tuneIn(st, rx, h, paths);
        if (r.attempts > 0) {
            ++t.aligned;
            t.align_right += r.align_right;
            t.align_time.push_back(r.align_seconds);
            if (r.align_right) {
                t.offset_error.push_back(std::fabs(r.align_offset));
                t.timing_error.push_back(std::fabs(r.align_timing));
            }
        }
        if (r.confirmed) {
            ++t.confirmed;
            t.reach_confirmed += reach;
            t.wrong += r.wrong_word || r.wrong_counter || r.wrong_place || r.wrong_offset;
            if (r.wrong_word || r.wrong_counter || r.wrong_place || r.wrong_offset)
                std::printf("    wrong: run %zu word %d counter %d place %d offset %d, timing %.1f samples, loss %.1f dB\n", i,
                            r.wrong_word, r.wrong_counter, r.wrong_place, r.wrong_offset, r.timing_error, t.loss.back());
            t.time.push_back(r.seconds);
        }

        // One cycle, stage by stage.
        if (!h.upTo((kAirSearchCycleSymbols + 3) * st.Ls)) continue;
        rx.s1.reset();
        size_t fed = 0;
        bool gate = false, timing = false, forced = false, forced_right = false, told_right = false, told_done = false;
        double off = 0.0;
        const uint32_t first = truePhase(st, static_cast<double>(h.start), off);
        (void)first;
        const size_t exact = static_cast<size_t>(std::llround(off <= 0.0 ? -off : static_cast<double>(st.Ls) - off));
        const double fraction = h.offset - std::round(h.offset);
        for (size_t l = 0; l < kAirSearchLookCount; ++l) {
            bool ready = false;
            AirPrefixLook look;
            fed += rx.s1.push(h.x.data() + fed, h.x.size() - fed, ready, look);
            if (!ready) break;
            const size_t at = static_cast<size_t>(look.window_start);
            gate = gate || look.gate;
            double e = 0.0, f = 0.0;
            truePhase(st, static_cast<double>(h.start + at), e);
            f = look.fraction - fraction;
            timing = std::fabs(e) <= 0.5 * static_cast<double>(st.L) + 1.0 && std::fabs(f - std::round(f)) < 0.25;
            if (!forced) {
                const AirAlignment a = rx.align.align(h.x.data() + at, h.x.size() - at, look.fraction, look.symbols,
                                                      rx.thr.align[l], rx.thr.own[l], rx.s1.taps());
                forced = a.aligned;
                forced_right = a.aligned && rightAlignment(st, h, at, look.fraction, a, e, f);
            }
            if (!told_done) {
                const AirAlignment a = rx.align.align(h.x.data() + exact, h.x.size() - exact, fraction, look.symbols,
                                                      rx.thr.align[l], rx.thr.own[l], rx.s1.taps());
                told_done = a.aligned;
                told_right = a.aligned && rightAlignment(st, h, exact, fraction, a, e, f);
            }
        }
        t.gate += gate;
        t.timing += timing;
        t.forced += forced_right;
        t.false_align += forced && !forced_right;
        t.told += told_right;

        rx.s1.reset();
        bool ready = false;
        AirPrefixLook look;
        rx.s1.push(h.x.data(), h.x.size(), ready, look);
        t.filtered += !rx.s1.taps().empty();
        // Word and counter from the first whole frame, everything else known.
        for (const airtest::FrameInfo& f : st.sig->frames()) {
            const double at = st.sig->rxPosition(static_cast<double>(f.tx_start));
            if (at < static_cast<double>(h.start)) continue;
            double e = 0.0;
            const uint32_t phase = truePhase(st, at, e);
            told.start(std::llround(at) - static_cast<int64_t>(h.start),
                       h.offset * st.ofdm.sample_rate / static_cast<double>(st.N), 16, &phase, 1, rx.s1.taps());
            while (told.status() == AirTuneIn::Status::Running && h.upTo(static_cast<size_t>(told.needEnd())))
                told.step(h.x.data(), 0, h.x.size());
            if (told.status() == AirTuneIn::Status::Confirmed) ++t.read;
            else ++t.fails[static_cast<int>(told.failure())];
            break;
        }
    }
    return t;
}

void printStages(size_t index, double over, Beside kind, double db, int paths, const Stages& t) {
    static const char* kinds[] = {"none", "band", "tone"};
    std::printf("%-16s +%.0f dB %s %2.0f paths %d runs %zu | gate %3zu timing %3zu | stage 2 forced %3zu (wrong %zu) told %3zu | "
                "read %3zu | chain: aligned %3zu right %3zu confirmed %3zu wrong %zu | loss dB %.1f in reach %3zu confirmed %3zu | align s %.3f confirm s %.3f %.3f | "
                "offset err med %.3f p90 %.3f | filtered %zu | read fails",
                kNames[index], over, kinds[static_cast<int>(kind)], db, paths, t.runs, t.gate, t.timing, t.forced,
                t.false_align, t.told, t.read, t.aligned, t.align_right, t.confirmed, t.wrong, quantile(t.loss, 0.5), t.reach, t.reach_confirmed, quantile(t.align_time, 0.5),
                quantile(t.time, 0.5), quantile(t.time, 0.9), quantile(t.offset_error, 0.5), quantile(t.offset_error, 0.9),
                t.filtered);
    for (int f = 0; f < 11; ++f)
        if (t.fails[f]) std::printf(" %d:%zu", f, t.fails[f]);
    std::printf("\n");
}

// ---------------------------------------------------------------------------
// Noise, with the readers forced to start
// ---------------------------------------------------------------------------

struct Forced {
    uint64_t samples = 0, attempts = 0, phases = 0, words = 0, counters = 0, both = 0, confirmed = 0;
    double busy = 0.0;           ///< seconds spent in step()
    uint64_t transforms = 0, symbols = 0;
};

Forced forcedNoise(size_t index, double seconds, uint64_t seed, const ComplexBuf& taps = {}) {
    const Stream st = makeStream(index, 1, true, 0.0);
    AirTuneIn tune(st.ofdm, st.plan, st.pattern);
    std::mt19937_64 rng(seed * 7919 + index);
    Noise noise(st.band, 2.0, rng);
    Forced f;
    const uint64_t want = static_cast<uint64_t>(seconds * st.ofdm.sample_rate);
    ComplexBuf x, added;
    int64_t first = 0;           // index of x[0]
    int64_t now = 0;
    std::vector<uint32_t> all(tune.period());
    for (uint32_t i = 0; i < tune.period(); ++i) all[i] = i;
    while (f.samples < want) {
        const size_t n = std::min<size_t>(kAirAlignMaxPhases, all.size());
        for (size_t i = 0; i < n; ++i)
            std::swap(all[i], all[i + rng() % (all.size() - i)]);
        tune.start(now, 0.0, 16, all.data(), n, taps);
        ++f.attempts;
        f.phases += n;
        std::vector<uint8_t> word(n, 0), counter(n, 0);
        while (tune.status() == AirTuneIn::Status::Running) {
            const int64_t end = tune.needEnd();
            while (first + static_cast<int64_t>(x.size()) < end) {
                noise.make(16 * st.Ls, added);
                x.insert(x.end(), added.begin(), added.end());
            }
            const auto t0 = std::chrono::steady_clock::now();
            tune.step(x.data(), first, x.size());
            f.busy += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            ++f.symbols;
            for (size_t i = 0; i < n; ++i) {
                const CarrierAcquireInfo& info = tune.info(i);
                word[i] = word[i] || info.word_known ? 1 : 0;
                counter[i] = counter[i] || info.counter_known ? 1 : 0;
            }
            now = end;
            if (x.size() > 256 * st.Ls && tune.status() == AirTuneIn::Status::Running) {
                const int64_t keep = tune.needFrom();
                x.erase(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(keep - first));
                first = keep;
            }
        }
        f.transforms += tune.transforms();
        f.confirmed += tune.status() == AirTuneIn::Status::Confirmed;
        for (size_t i = 0; i < n; ++i) {
            f.words += word[i];
            f.counters += counter[i];
            f.both += word[i] && counter[i];
        }
        f.samples = static_cast<uint64_t>(now);
        x.erase(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(std::min<int64_t>(now - first, static_cast<int64_t>(x.size()))));
        first = now;
    }
    return f;
}

/** Taps of the filter the search uses on a plan. */
size_t filterTaps(size_t index) {
    const Stream st = makeStream(index, 1, true, 0.0);
    AirPrefixSearch s1(*st.plan, {});
    ComplexBuf x;
    for (size_t i = 0; i < 6 * st.Ls; ++i) x.push_back(ComplexSample(std::polar(1.0f, 0.05f * static_cast<float>(i))));
    bool ready = false;
    AirPrefixLook look;
    s1.push(x.data(), x.size(), ready, look);
    return s1.taps().size();
}

void printForced(size_t index, uint64_t seed, const Forced& f) {
    const double rate = ofdmOf(index).sample_rate;
    std::printf("plan %zu (%s) noise seed %llu: %.0f s, %llu attempts, %llu phases started, %llu read a word, "
                "%llu a counter, %llu both, %llu confirmed; %.1f s in step(), %.3f %% of real time, %.2f transforms a symbol\n",
                index, kNames[index], static_cast<unsigned long long>(seed), static_cast<double>(f.samples) / rate,
                static_cast<unsigned long long>(f.attempts), static_cast<unsigned long long>(f.phases),
                static_cast<unsigned long long>(f.words), static_cast<unsigned long long>(f.counters),
                static_cast<unsigned long long>(f.both), static_cast<unsigned long long>(f.confirmed), f.busy,
                100.0 * f.busy * rate / static_cast<double>(f.samples),
                static_cast<double>(f.transforms) / static_cast<double>(std::max<uint64_t>(f.symbols, 1)));
}

// ---------------------------------------------------------------------------
// Checks
// ---------------------------------------------------------------------------

void testLoud(size_t index) {
    std::printf("=== loud %zu (%s) ===\n", index, kNames[index]);
    const struct { Beside kind; double db, over; int paths; bool filter; } cases[] = {{Beside::Band, 15.0, 6.0, 0, true},
                                                                                     {Beside::Tone, 15.0, 3.0, 0, true},
                                                                                     {Beside::Tone, -8.0, 1.0, 0, false},
                                                                                     {Beside::None, 0.0, 15.0, 5, false}};
    const Stream st = makeStream(index, 77, true, 0.0);
    Receiver rx(st);
    const size_t runs = 12;
    for (const auto& c : cases) {
        size_t confirmed = 0, wrong = 0, filtered = 0;
        for (size_t i = 0; i < runs; ++i) {
            std::mt19937_64 rng(9000 + 31 * i + index);
            const Interferer other{c.kind, c.db, std::uniform_real_distribution<double>(-0.9, 0.9)(rng) * st.edge};
            Heard h(st, static_cast<double>(linkModeLossPointDb(48)) + c.over, c.paths, rng, other);
            const Result r = tuneIn(st, rx, h, c.paths);
            confirmed += r.confirmed;
            wrong += r.wrong_word || r.wrong_counter || r.wrong_place || r.wrong_offset;
            filtered += !rx.s1.taps().empty();
        }
        static const char* kinds[] = {"no interferer", "a band", "a tone"};
        const std::string what = std::string(kNames[index]) + " beside " + kinds[static_cast<int>(c.kind)] + " " +
                                 std::to_string(static_cast<int>(c.db)) + " dB";
        std::printf("  %s: %zu of %zu confirmed, %zu wrong, %zu filtered\n", what.c_str(), confirmed, runs, wrong, filtered);
        check(confirmed == runs && wrong == 0, what + ": every one confirmed, and right");
        if (c.kind != Beside::Tone || c.filter) check(filtered == (c.filter ? runs : 0), what + ": filtered or not");
    }
}

template <class F> bool throws(F f) {
    try { f(); } catch (const std::exception&) { return true; }
    return false;
}

void testUnits() {
    std::printf("=== units ===\n");
    const Stream st = makeStream(3, 5, true, 0.0);
    AirTuneIn tune(st.ofdm, st.plan, st.pattern);
    // Beyond the pattern stand the positions of a frame read without preambles.
    const uint32_t zero = 0, beyond = tune.period() + static_cast<uint32_t>(st.S);
    check(throws([&] { tune.start(0, 0.0, 16, &zero, 0); }), "no phase is refused");
    check(throws([&] { tune.start(0, 0.0, 16, &beyond, 1); }), "a phase outside the pattern is refused");
    AirPilotReader reader(st.ofdm, st.plan, st.sig->P_pre(), st.sig->preambleSymbols());
    AirAcquire acq(st.plan, st.sig->P_pre(), st.sig->preambleSymbols());
    check(throws([&] { reader.reset(0.0, static_cast<uint32_t>(st.S), 0); }), "a reader start beyond the frame");
    check(throws([&] { acq.reset(0, st.sig->P_pre()); }), "a frame index beyond the preamble interval");

    // Noiseless, from the first preamble: AirTuneIn's one phase against a reader
    // and decisions alone, every number.
    const size_t F0 = st.sig->preambleSymbols() * st.Ls - st.L / 2;
    reader.reset();
    acq.reset();
    while (acq.status() == AirAcquire::Status::Running) {
        const PilotValues q = reader.read(st.samples.data() + F0 + reader.nextStart());
        acq.push(q);
        if (acq.info().counter_known && reader.rate() == 0.0 && acq.info().slip_samples != 0.0) {
            reader.setRate(-acq.info().slip_samples / static_cast<double>(st.S));
            acq.replaceStored(reader.referencedFrames());
        }
    }
    check(acq.status() == AirAcquire::Status::Confirmed, "alone: confirmed");
    tune.start(0, 0.0, 0, &zero, 1);
    check(tune.needFrom() == static_cast<int64_t>(F0 + st.L), "the first window is half a prefix into the prefix");
    check(tune.step(st.samples.data(), 0, 10) == AirTuneIn::Status::NeedSamples, "too few samples: nothing done");
    while (tune.status() == AirTuneIn::Status::Running) tune.step(st.samples.data(), 0, st.samples.size());
    check(tune.status() == AirTuneIn::Status::Confirmed, "through AirTuneIn: confirmed");
    const AirTuneInResult& r = tune.result();
    check(r.info.mode == acq.info().mode && r.info.counter == acq.info().counter &&
              r.info.frames_read == acq.info().frames_read && tune.transforms() == reader.symbolsRead(),
          "the same word, counter, and length");
    const Truth t = truthAt(st, static_cast<double>(r.next_symbol_start));
    check(t.counter == r.next_counter && t.symbol == r.next_symbol && std::fabs(t.error) <= 1.0,
          "the next symbol is where the result says");
    std::vector<uint32_t> twice = {0, 0};
    tune.start(0, 0.0, 0, twice.data(), 2);
    while (tune.status() == AirTuneIn::Status::Running) tune.step(st.samples.data(), 0, st.samples.size());
    check(tune.status() == AirTuneIn::Status::Failed && tune.ambiguous(), "two that confirm together: neither is taken");

    // From inside the preamble, and from inside a frame, both among wrong phases.
    for (const uint32_t at : {2u, static_cast<uint32_t>(st.sig->preambleSymbols() + 2 * st.S + 7)}) {
        const std::vector<uint32_t> phases = {(at + 3) % tune.period(), at, (at + static_cast<uint32_t>(st.S)) % tune.period()};
        tune.start(static_cast<int64_t>(at * st.Ls), 0.0, 16, phases.data(), phases.size());
        while (tune.status() == AirTuneIn::Status::Running) tune.step(st.samples.data(), 0, st.samples.size());
        check(tune.status() == AirTuneIn::Status::Confirmed && tune.result().phase == at,
              "the true phase of " + std::to_string(at) + " is taken");
        if (tune.status() == AirTuneIn::Status::Confirmed) {
            const Truth u = truthAt(st, static_cast<double>(tune.result().next_symbol_start));
            check(u.counter == tune.result().next_counter && u.symbol == tune.result().next_symbol &&
                      std::fabs(u.error) <= 1.0,
                  "and its place is right");
        }
    }

    // Symbols far louder than the others: the first four, as from before a gain
    // ahead has stepped by 30 dB, and three of noise in the middle. Neither may
    // decide for the rest, so the attempt ends about as soon as without them.
    {
        const uint32_t at = static_cast<uint32_t>(st.sig->preambleSymbols() + 2 * st.S + 7);
        const auto reads = [&](const ComplexBuf& x) -> uint64_t {
            tune.start(static_cast<int64_t>(at * st.Ls), 0.0, 6, &at, 1);
            while (tune.status() == AirTuneIn::Status::Running) tune.step(x.data(), 0, x.size());
            if (tune.status() != AirTuneIn::Status::Confirmed) return 0;
            const Truth u = truthAt(st, static_cast<double>(tune.result().next_symbol_start));
            return u.counter == tune.result().next_counter && u.symbol == tune.result().next_symbol ? tune.transforms() : 0;
        };
        std::mt19937 rng(5);
        std::normal_distribution<float> normal(0.f, 1.f);
        const float rms = static_cast<float>(std::sqrt(st.noise_at_0db));
        ComplexBuf even = st.samples;
        for (ComplexSample& v : even) v += 0.3f * rms * ComplexSample(normal(rng), normal(rng));
        const uint64_t usual = reads(even);
        check(usual > 0, "evenly loud: confirmed");
        ComplexBuf step = even;
        for (size_t i = (at - 1) * st.Ls; i < (at + 4) * st.Ls; ++i) step[i] *= 31.6f;
        const uint64_t after_step = reads(step);
        ComplexBuf click = even;
        for (size_t i = (at + 20) * st.Ls; i < (at + 23) * st.Ls; ++i) click[i] = 1e4f * rms * ComplexSample(normal(rng), normal(rng));
        const uint64_t after_click = reads(click);
        std::printf("  confirmed after %llu symbols; the first four 30 dB louder: %llu; three of loud noise: %llu\n",
                    static_cast<unsigned long long>(usual), static_cast<unsigned long long>(after_step),
                    static_cast<unsigned long long>(after_click));
        check(after_step > 0 && after_step <= usual + 2 * st.S, "a step of the gain does not hold it up");
        check(after_click > 0 && after_click <= usual + 2 * st.S, "nor does a click");
    }

    // A mode the caller refuses.
    tune.setModeCheck([](uint8_t) { return false; });
    tune.start(0, 0.0, 0, &zero, 1);
    while (tune.status() == AirTuneIn::Status::Running) tune.step(st.samples.data(), 0, st.samples.size());
    check(tune.status() == AirTuneIn::Status::Failed && !tune.sawWord(), "a refused mode ends the phase");

    // Failed places.
    const size_t Ls = 100;
    AirFailedPlaces places(1000000, Ls, 40);
    const uint32_t phases[2] = {3, 11};
    places.remember(7, 2.3, 50000, phases, 2, 60000);
    const int64_t cycle = 40 * 100;
    check(places.known(7, 2.3, 50000, 3, 60000), "the same place");
    check(places.known(7, 2.6, 50000 + 5 * cycle + 30, 3, 90000), "five patterns later, a little off");
    check(places.known(7, 2.3, 50000 + 8 * 100, 11, 70000), "the other phase, seen at another window");
    check(places.known(7, 2.3, 50000 + 100, 4, 70000), "the same pattern start from the next symbol");
    check(!places.known(7, 2.3, 50000 + 100, 3, 70000), "another place in the pattern");
    check(!places.known(8, 2.3, 50000, 3, 60000), "another plan");
    check(!places.known(7, 3.3, 50000, 3, 60000), "another offset");
    check(!places.known(7, 2.3, 50000, 3, 60000 + 1000000), "after the hold time");
    for (size_t i = 0; i < kAirFailedPlaces; ++i) places.remember(9, 0.0, 0, phases, 1, 60000);
    check(!places.known(7, 2.3, 50000, 3, 60000), "the oldest gives way");
}

void testPlan(size_t index) {
    std::printf("=== plan %zu (%s) ===\n", index, kNames[index]);
    const double snr = index < 4 ? -4.37 : -3.37;
    const struct { bool pre; double ppm; int paths; } cases[] = {
        {true, 0.0, 0}, {false, 0.0, 0}, {true, 200.0, 0}, {true, -200.0, 0}, {true, 0.0, 1}};
    for (const auto& c : cases) {
        const size_t runs = c.ppm == 0.0 && c.paths == 0 ? 20 : 10;
        const Tally t = tuneIns(index, runs, 1, snr, c.pre, c.ppm, c.paths, true);
        const std::string what = std::string(kNames[index]) + " pre " + std::to_string(c.pre) + " ppm " +
                                 std::to_string(static_cast<int>(c.ppm)) + " paths " + std::to_string(c.paths);
        std::printf("  %s: %zu of %zu confirmed, median %.3f s (today %.3f s)\n", what.c_str(), t.confirmed, t.runs,
                    quantile(t.time, 0.5), quantile(t.today, 0.5));
        check(t.wrong_word + t.wrong_counter + t.wrong_place + t.wrong_offset == 0, what + ": nothing wrong");
        check(t.confirmed >= (c.paths ? runs - 3 : runs - 1), what + ": confirmed");
    }
    const Forced f = forcedNoise(index, 60.0, 1);
    printForced(index, 1, f);
    check(f.both == 0 && f.confirmed == 0, "noise gives no word and counter together");
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "all";
    const size_t index = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    if (index >= kPlans) {
        std::printf("no such plan\n");
        return 2;
    }
    if (what == "run") {
        if (argc < 7) return 2;
        const size_t runs = static_cast<size_t>(std::atoi(argv[3]));
        const uint64_t seed = static_cast<uint64_t>(std::atoi(argv[4]));
        const double snr = std::atof(argv[5]);
        const bool pre = std::atoi(argv[6]) != 0;
        const double ppm = argc > 7 ? std::atof(argv[7]) : 0.0;
        const int paths = argc > 8 ? std::atoi(argv[8]) : 0;
        printTally(index, seed, snr, pre, ppm, paths, tuneIns(index, runs, seed, snr, pre, ppm, paths, true));
        return 0;
    }
    if (what == "noise") {
        const double seconds = argc > 3 ? std::atof(argv[3]) : 60.0;
        const uint64_t seed = argc > 4 ? static_cast<uint64_t>(std::atoi(argv[4])) : 1;
        printForced(index, seed, forcedNoise(index, seconds, seed));
        return 0;
    }
    if (what == "beside") {
        if (argc < 8) return 2;
        const size_t runs = static_cast<size_t>(std::atoi(argv[3]));
        const uint64_t seed = static_cast<uint64_t>(std::atoi(argv[4]));
        const double over = std::atof(argv[5]), db = std::atof(argv[7]);
        const Beside kind = static_cast<Beside>(std::clamp(std::atoi(argv[6]), 0, 2));
        const int paths = argc > 8 ? std::atoi(argv[8]) : 0;
        printStages(index, over, kind, db, paths,
                    beside(index, runs, seed, static_cast<double>(linkModeLossPointDb(48)) + over, kind, db, paths));
        return 0;
    }
    if (what == "cpu") {
        printForced(index, 3, forcedNoise(index, 20.0, 3));
        std::printf("through a filter: ");
        printForced(index, 3, forcedNoise(index, 20.0, 3, ComplexBuf(filterTaps(index), ComplexSample(0.01f, 0.f))));
        return 0;
    }
    if (what == "units" || what == "all") testUnits();
    if (what == "plan") testPlan(index);
    if (what == "loud") testLoud(index);
    if (what == "all")
        for (size_t i = 0; i < 4; ++i) testPlan(i);
    std::printf("%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
