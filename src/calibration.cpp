/**
 * @file calibration.cpp
 * @brief Pilot detector, injection arithmetic, spectrum check, and the
 *        calibration tone. The contracts are in include/calibration.hpp.
 */
#include "calibration.hpp"
#include "power_ramp.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <limits>
#include <stdexcept>

#if defined(__GNUC__)
#define GW_PRINTF_FMT(a, b) __attribute__((format(printf, a, b)))
#else
#define GW_PRINTF_FMT(a, b)
#endif

namespace gw {
namespace {

constexpr double kPi = 3.14159265358979323846;
using cd = std::complex<double>;

GW_PRINTF_FMT(1, 2)
std::string fmt(const char* f, ...) {
    va_list ap;
    va_start(ap, f);
    va_list ap2;
    va_copy(ap2, ap);
    const int n = std::vsnprintf(nullptr, 0, f, ap);
    va_end(ap);
    std::string s;
    if (n > 0) {
        s.resize(static_cast<size_t>(n) + 1);
        std::vsnprintf(&s[0], s.size(), f, ap2);
        s.resize(static_cast<size_t>(n));
    }
    va_end(ap2);
    return s;
}

double dbPower(double p) { return 10.0 * std::log10(std::max(p, 1e-20)); }

/** Four-term Blackman-Harris window, periodic form (length n, DFT-even). */
std::vector<double> blackmanHarris(size_t n) {
    std::vector<double> w(n);
    const double a0 = 0.35875, a1 = 0.48829, a2 = 0.14128, a3 = 0.01168;
    for (size_t i = 0; i < n; ++i) {
        const double x = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        w[i] = a0 - a1 * std::cos(x) + a2 * std::cos(2.0 * x) - a3 * std::cos(3.0 * x);
    }
    return w;
}

/** Radix-2 complex FFT in double precision. */
class Fft {
public:
    explicit Fft(size_t n) : n_(n), rev_(n), tw_(n / 2) {
        size_t bits = 0;
        while ((size_t(1) << bits) < n) ++bits;
        for (size_t i = 0; i < n; ++i) {
            size_t r = 0;
            for (size_t b = 0; b < bits; ++b)
                if (i & (size_t(1) << b)) r |= size_t(1) << (bits - 1 - b);
            rev_[i] = r;
        }
        for (size_t k = 0; k < n / 2; ++k)
            tw_[k] = std::polar(1.0, -2.0 * kPi * static_cast<double>(k) / static_cast<double>(n));
    }
    void forward(std::vector<cd>& a) const {
        for (size_t i = 0; i < n_; ++i)
            if (rev_[i] > i) std::swap(a[i], a[rev_[i]]);
        for (size_t len = 2; len <= n_; len <<= 1) {
            const size_t half = len / 2, step = n_ / len;
            for (size_t i = 0; i < n_; i += len)
                for (size_t k = 0; k < half; ++k) {
                    const cd t = a[i + k + half] * tw_[k * step];
                    a[i + k + half] = a[i + k] - t;
                    a[i + k] += t;
                }
        }
    }
private:
    size_t n_;
    std::vector<size_t> rev_;
    std::vector<cd> tw_;
};

} // namespace

// =========================================================================
// Pilot detector
// =========================================================================

struct PilotDetector::Impl {
    struct Block {
        cd c;          ///< correlation at the pilot frequency, block start k * H
        cd cq;         ///< same, block start k * H - Q (coarse frequency); 0 for k = 0
        double p_lo;   ///< |correlation|^2 at pilot - noise offset
        double p_hi;   ///< |correlation|^2 at pilot + noise offset
    };

    uint32_t fs = 0;
    PilotDetectorConfig cfg;
    size_t N = 0, H = 0, Q = 0, M = 0;
    std::vector<double> win;
    double sw = 0.0, sw2 = 0.0;
    std::vector<double> tc[3], ts[3];   ///< window x cos / sin tables: pilot, lo, hi
    std::vector<float> buf;
    uint64_t base = 0;                  ///< absolute index of buf[0]
    uint64_t fed = 0;
    uint64_t total_blocks = 0;
    std::deque<Block> ring;

    Impl(uint32_t rate, const PilotDetectorConfig& c) : fs(rate), cfg(c) {
        const double dfs = static_cast<double>(rate);
        if (!(c.pilot_hz > 0.0) || !(c.noise_offset_hz > 0.0) ||
            !(c.pilot_hz > c.noise_offset_hz) || !std::isfinite(c.pilot_hz) ||
            !std::isfinite(c.noise_offset_hz))
            throw std::invalid_argument(fmt(
                "The pilot detector needs a pilot frequency above its noise offset, "
                "and both above 0 Hz (pilot %.6g Hz, offset %.6g Hz).",
                c.pilot_hz, c.noise_offset_hz));
        if (!(dfs > 2.0 * (c.pilot_hz + c.noise_offset_hz)))
            throw std::invalid_argument(fmt(
                "The pilot detector needs a device rate above twice the pilot frequency "
                "plus the noise offset (rate %u Hz, pilot %.6g Hz).", rate, c.pilot_hz));
        const bool ok = std::isfinite(c.window_s) && std::isfinite(c.hop_s) &&
                        std::isfinite(c.average_s) && c.window_s > 0.0 && c.hop_s > 0.0 &&
                        c.average_s > 0.0 && c.hop_s <= c.window_s && c.average_s >= c.window_s;
        if (!ok)
            throw std::invalid_argument(
                "The pilot detector's window, hop, and average must be above 0 s, with the "
                "hop at most the window and the average at least the window.");
        N = static_cast<size_t>(std::llround(c.window_s * dfs));
        H = static_cast<size_t>(std::llround(c.hop_s * dfs));
        const size_t avg = static_cast<size_t>(std::llround(c.average_s * dfs));
        if (N < 16 || H < 1 || H > N || avg < N)
            throw std::invalid_argument(
                "The pilot detector's window, hop, and average must be above 0 s, with the "
                "hop at most the window and the average at least the window.");
        Q = std::max<size_t>(1, H / 4);
        M = (avg - N) / H + 1;
        win = blackmanHarris(N);
        for (double w : win) { sw += w; sw2 += w * w; }
        const double fr[3] = {c.pilot_hz, c.pilot_hz - c.noise_offset_hz,
                              c.pilot_hz + c.noise_offset_hz};
        for (int j = 0; j < 3; ++j) {
            tc[j].resize(N);
            ts[j].resize(N);
            for (size_t m = 0; m < N; ++m) {
                const double ph = 2.0 * kPi *
                    std::fmod(fr[j] * static_cast<double>(m), dfs) / dfs;
                tc[j][m] = win[m] * std::cos(ph);
                ts[j][m] = win[m] * std::sin(ph);
            }
        }
    }

    cd corr(const float* x, int j) const {
        double re = 0.0, im = 0.0;
        for (size_t m = 0; m < N; ++m) {
            re += static_cast<double>(x[m]) * tc[j][m];
            im += static_cast<double>(x[m]) * ts[j][m];
        }
        return cd(re, -im);
    }

    void process(const float* x, size_t n) {
        if (n == 0) return;
        buf.insert(buf.end(), x, x + n);
        fed += n;
        for (;;) {
            const uint64_t start = total_blocks * H;
            if (start + N > fed) break;
            const float* p = buf.data() + (start - base);
            Block b;
            b.c  = corr(p, 0);
            b.cq = (start >= Q) ? corr(p - Q, 0) : cd(0.0, 0.0);
            b.p_lo = std::norm(corr(p, 1));
            b.p_hi = std::norm(corr(p, 2));
            ring.push_back(b);
            if (ring.size() > M) ring.pop_front();
            ++total_blocks;
        }
        const uint64_t keep_from = (total_blocks * H >= Q) ? total_blocks * H - Q : 0;
        if (keep_from > base) {
            buf.erase(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(keep_from - base));
            base = keep_from;
        }
    }

    /** Window response at an offset of d Hz from the pilot, relative to 0 Hz. */
    double response(double d) const {
        double re = 0.0, im = 0.0;
        for (size_t m = 0; m < N; ++m) {
            const double ph = 2.0 * kPi * d * static_cast<double>(m) / static_cast<double>(fs);
            re += win[m] * std::cos(ph);
            im += win[m] * std::sin(ph);
        }
        return std::hypot(re, im) / sw;
    }

    double enbw() const { return static_cast<double>(fs) * sw2 / (sw * sw); }

    PilotReading reading() const {
        PilotReading r;
        const size_t nb = ring.size();
        r.blocks = nb;
        if (nb < M) {
            const double measured = static_cast<double>(fed) / static_cast<double>(fs);
            r.problem = fmt("The pilot measurement needs %.3g s of composite; %.3g s have been measured.",
                            cfg.average_s, measured);
            return r;
        }
        r.valid = true;

        double sum_amp = 0.0, sum_pp = 0.0, sum_lo = 0.0, sum_hi = 0.0;
        std::vector<double> db(nb);
        for (size_t i = 0; i < nb; ++i) {
            const double a = 2.0 * std::abs(ring[i].c) / sw;
            sum_amp += a;
            sum_pp += std::norm(ring[i].c);
            sum_lo += ring[i].p_lo;
            sum_hi += ring[i].p_hi;
            db[i] = 20.0 * std::log10(std::max(a, 1e-30));
        }
        const double dn = static_cast<double>(nb);
        const double mean_amp = sum_amp / dn;
        const double p_pilot = sum_pp / dn;
        const double p_noise = 0.5 * (sum_lo + sum_hi) / dn;
        r.snr_db = 10.0 * std::log10(std::max(p_pilot, 1e-300) / std::max(p_noise, 1e-300));
        double mdb = 0.0;
        for (double v : db) mdb += v;
        mdb /= dn;
        double var = 0.0;
        for (double v : db) var += (v - mdb) * (v - mdb);
        r.spread_db = std::sqrt(var / dn);

        // Frequency: the coarse offset from the phase advance over Q samples
        // (unambiguous within +/- fs / (2 Q) of the nominal), the fine offset
        // from the advance over one hop, wrapped to the coarse one.
        const double dfs = static_cast<double>(fs);
        cd zq(0.0, 0.0);
        for (const Block& b : ring) zq += b.c * std::conj(b.cq);
        zq *= std::polar(1.0, -2.0 * kPi * cfg.pilot_hz * static_cast<double>(Q) / dfs);
        const double dq = 2.0 * kPi * static_cast<double>(Q) / dfs;
        double delta = std::arg(zq) / dq;
        if (nb > 1) {
            cd z(0.0, 0.0);
            for (size_t i = 1; i < nb; ++i) z += ring[i].c * std::conj(ring[i - 1].c);
            z *= std::polar(1.0, -2.0 * kPi * cfg.pilot_hz * static_cast<double>(H) / dfs);
            const double dh = 2.0 * kPi * static_cast<double>(H) / dfs;
            const double fine0 = std::arg(z) / dh;
            const double period = dfs / static_cast<double>(H);
            delta = fine0 + period * std::round((delta - fine0) / period);
        }
        const double tol = 0.5 * enbw();
        const bool in_tol = std::fabs(delta) <= tol;
        const bool snr_ok = r.snr_db >= cfg.min_snr_db;
        r.present = snr_ok && in_tol;
        if (!r.present) {
            if (!snr_ok)
                r.problem = fmt("No pilot at %.6g Hz: it is %.1f dB above the noise near it "
                                "(at least %.1f dB is needed). Check that the composite input "
                                "carries the stereo pilot.",
                                cfg.pilot_hz, r.snr_db, cfg.min_snr_db);
            else
                r.problem = fmt("No pilot at %.6g Hz: the strongest tone near it is at %.6g Hz, "
                                "outside the +/-%.3g Hz this detector reads. Check the pilot "
                                "frequency setting.",
                                cfg.pilot_hz, cfg.pilot_hz + delta, tol);
            return r;
        }
        r.frequency_hz = cfg.pilot_hz + delta;
        // Divide out the window's loss at the measured offset.
        r.amplitude_fs = mean_amp / std::max(response(delta), 1e-3);
        r.amplitude_dbfs_peak = 20.0 * std::log10(std::max(r.amplitude_fs, 1e-10));
        return r;
    }

    void reset() {
        buf.clear();
        base = 0;
        fed = 0;
        total_blocks = 0;
        ring.clear();
    }
};

PilotDetector::PilotDetector(uint32_t device_rate_hz, const PilotDetectorConfig& cfg)
    : impl_(std::make_unique<Impl>(device_rate_hz, cfg)) {}
PilotDetector::~PilotDetector() = default;
PilotDetector::PilotDetector(PilotDetector&&) noexcept = default;
PilotDetector& PilotDetector::operator=(PilotDetector&&) noexcept = default;
void PilotDetector::process(const float* x, size_t n) { impl_->process(x, n); }
PilotReading PilotDetector::reading() const { return impl_->reading(); }
double PilotDetector::measurementBandwidthHz() const { return impl_->enbw(); }
void PilotDetector::reset() { impl_->reset(); }

// =========================================================================
// Injection arithmetic
// =========================================================================

namespace {

InjectionReference makeRef(double peak_fs, double percent, double volts_peak) {
    InjectionReference r;
    r.ok = true;
    r.fs_per_percent = peak_fs / percent;
    r.reference_percent = percent;
    r.reference_peak_fs = peak_fs;
    r.volts_per_percent = (volts_peak > 0.0) ? r.fs_per_percent * volts_peak : 0.0;
    return r;
}

bool percentOk(double p) { return p > 0.0 && p <= 100.0; }

} // namespace

InjectionReference injectionFromPilot(const PilotReading& reading, double pilot_percent,
                                      double full_scale_volts_peak) {
    InjectionReference r;
    if (!reading.present) {
        r.refusal = "The pilot was not measured: " + reading.problem;
        return r;
    }
    if (!percentOk(pilot_percent)) {
        r.refusal = fmt("The pilot injection must be between 0 and 100 %% (entered %.6g %%).",
                        pilot_percent);
        return r;
    }
    if (!(reading.amplitude_fs > 0.0) || !std::isfinite(reading.amplitude_fs)) {
        r.refusal = fmt("The pilot was not measured: its amplitude reads %.6g of full scale.",
                        reading.amplitude_fs);
        return r;
    }
    return makeRef(reading.amplitude_fs, pilot_percent, full_scale_volts_peak);
}

InjectionReference injectionFromTone(double tone_peak_fs, double monitor_percent,
                                     double full_scale_volts_peak) {
    InjectionReference r;
    if (!percentOk(monitor_percent)) {
        r.refusal = fmt("The modulation monitor reading must be between 0 and 100 %% (entered %.6g %%).",
                        monitor_percent);
        return r;
    }
    if (!(tone_peak_fs > 0.0 && tone_peak_fs <= 1.0)) {
        r.refusal = fmt("The calibration tone peak must be above 0 and at most 1 of full scale (%.6g given).",
                        tone_peak_fs);
        return r;
    }
    return makeRef(tone_peak_fs, monitor_percent, full_scale_volts_peak);
}

double carrierGainForInjection(const InjectionReference& ref, double carrier_percent,
                               double peak_at_unit_gain_fs, size_t carrier_index,
                               std::string& why) {
    why.clear();
    if (!ref.ok || !(ref.fs_per_percent > 0.0)) {
        why = ref.refusal.empty()
            ? std::string("The injection reference has not been set: measure the pilot or "
                          "calibrate with the tone first.")
            : ref.refusal;
        return 0.0;
    }
    if (!percentOk(carrier_percent)) {
        why = fmt("Carrier %zu injection must be between 0 and 100 %% (entered %.6g %%).",
                  carrier_index + 1, carrier_percent);
        return 0.0;
    }
    if (!(peak_at_unit_gain_fs > 0.0) || !std::isfinite(peak_at_unit_gain_fs)) {
        why = fmt("Carrier %zu has no peak at unit gain to scale from (%.3g).",
                  carrier_index + 1, peak_at_unit_gain_fs);
        return 0.0;
    }
    const double target = carrier_percent * ref.fs_per_percent;
    if (target > 1.0) {
        why = fmt("Carrier %zu at %.6g %% injection would peak at %.3g of full scale (%.1f dBFS); "
                  "the converter cannot send it. Lower the injection, or lower the gain ahead of "
                  "the converter's input.",
                  carrier_index + 1, carrier_percent, target, 20.0 * std::log10(target));
        return 0.0;
    }
    return target / peak_at_unit_gain_fs;
}

double injectionPercentOf(const InjectionReference& ref, double peak_fs) {
    if (!ref.ok || !(ref.fs_per_percent > 0.0)) return 0.0;
    return peak_fs / ref.fs_per_percent;
}

double peakFromClipLevel(double rms_fs, double papr_db) {
    return rms_fs * std::pow(10.0, papr_db / 20.0);
}

double measuredPeak(const float* x, size_t n, double probability, std::string& why) {
    why.clear();
    if (!(probability > 0.0 && probability < 1.0)) {
        why = fmt("The peak probability must be between 0 and 1 (%.6g given).", probability);
        return 0.0;
    }
    const double need_d = std::ceil(10.0 / probability);
    const size_t need = need_d < 1e15 ? static_cast<size_t>(need_d) : std::numeric_limits<size_t>::max();
    if (n < need) {
        why = fmt("The peak measurement needs %zu samples; %zu were given.", need, n);
        return 0.0;
    }
    std::vector<float> a(n);
    for (size_t i = 0; i < n; ++i) {
        if (!std::isfinite(x[i])) {
            why = fmt("The peak measurement found a sample that is not a number (index %zu).", i);
            return 0.0;
        }
        a[i] = std::fabs(x[i]);
    }
    size_t idx = static_cast<size_t>(std::floor((1.0 - probability) * static_cast<double>(n)));
    if (idx >= n) idx = n - 1;
    std::nth_element(a.begin(), a.begin() + static_cast<std::ptrdiff_t>(idx), a.end());
    return static_cast<double>(a[idx]);
}

// =========================================================================
// Spectrum check
// =========================================================================

std::vector<SpectrumBand> spectrumBandsFor(const std::vector<BandSegment>& segments,
                                           size_t carrier, double guard_hz,
                                           uint32_t device_rate_hz) {
    if (device_rate_hz == 0)
        throw std::invalid_argument("The spectrum bands need a device rate above 0 Hz.");
    if (!(guard_hz >= 0.0) || !std::isfinite(guard_hz))
        throw std::invalid_argument(fmt("The spectrum guard must be 0 Hz or more (%.6g Hz given).", guard_hz));
    const double nyq = 0.5 * static_cast<double>(device_rate_hz);
    for (const BandSegment& s : segments)
        if (!(s.f_low_hz >= 0.0) || !(s.f_high_hz > s.f_low_hz) || s.f_high_hz > nyq)
            throw std::invalid_argument(fmt(
                "The segment %.6g to %.6g Hz does not lie inside 0 Hz to half the device rate (%.6g Hz).",
                s.f_low_hz, s.f_high_hz, nyq));
    std::vector<BandSegment> sorted = segments;
    std::sort(sorted.begin(), sorted.end(),
              [](const BandSegment& a, const BandSegment& b) { return a.f_low_hz < b.f_low_hz; });
    std::vector<SpectrumBand> out;
    for (size_t i = 0; i < sorted.size(); ++i) {
        const BandSegment& s = sorted[i];
        // A guard stops at the middle of the gap to the next segment when the
        // gap is shorter than two guards, so no bin is counted twice.
        double glo = s.f_low_hz - guard_hz;
        if (i > 0) glo = std::max(glo, 0.5 * (sorted[i - 1].f_high_hz + s.f_low_hz));
        glo = std::max(glo, 0.0);
        double ghi = s.f_high_hz + guard_hz;
        if (i + 1 < sorted.size()) ghi = std::min(ghi, 0.5 * (s.f_high_hz + sorted[i + 1].f_low_hz));
        ghi = std::min(ghi, nyq);
        if (glo < s.f_low_hz)
            out.push_back({glo, s.f_low_hz, SpectrumBandKind::Guard, carrier});
        out.push_back({s.f_low_hz, s.f_high_hz, SpectrumBandKind::Segment, carrier});
        if (ghi > s.f_high_hz)
            out.push_back({s.f_high_hz, ghi, SpectrumBandKind::Guard, carrier});
    }
    return out;
}

constexpr size_t kMinFloorBins = 32;
constexpr size_t kMinSegments = 8;

struct SpectrumCheck::Impl {
    uint32_t fs = 0;
    std::vector<SpectrumBand> bands;
    SpectrumCheckConfig cfg;
    size_t L = 0, hop = 0;
    double bin_hz = 0.0;
    std::vector<double> win;
    double sw2 = 0.0;
    std::vector<std::vector<size_t>> band_bins;
    std::vector<size_t> uniq;
    std::vector<size_t> floor_bins;
    uint64_t needed = 0;
    std::vector<double> acc;
    size_t nseg = 0;
    uint64_t fed = 0;
    std::vector<float> pend;
    Fft fft;
    std::vector<cd> work;

    /** Bins whose centers fall inside a band at length len (the same rule the
     *  constructor uses for every band). */
    static std::vector<size_t> binsOf(const SpectrumBand& b, uint32_t rate, size_t len) {
        std::vector<size_t> out;
        const double bin = static_cast<double>(rate) / static_cast<double>(len);
        const double nyq = 0.5 * static_cast<double>(rate);
        for (size_t k = 0; k <= len / 2; ++k) {
            const double f = static_cast<double>(k) * bin;
            if (f >= b.low_hz && (f < b.high_hz || (b.high_hz >= nyq && f <= nyq))) out.push_back(k);
        }
        return out;
    }

    /** The bins of every Guard band that no Segment band holds, ascending:
     *  the bins the floor is taken from. */
    static std::vector<size_t> floorBinsAt(uint32_t rate, size_t len, const std::vector<SpectrumBand>& b) {
        std::vector<char> in_seg(len / 2 + 1, 0), in_guard(len / 2 + 1, 0);
        for (const SpectrumBand& x : b)
            for (size_t k : binsOf(x, rate, len))
                (x.kind == SpectrumBandKind::Segment ? in_seg : in_guard)[k] = 1;
        std::vector<size_t> out;
        for (size_t k = 0; k <= len / 2; ++k)
            if (in_guard[k] && !in_seg[k]) out.push_back(k);
        return out;
    }

    /** Smallest power of two (from 256) that gives at least 8 bins in the
     *  narrowest band, then longer while the floor has fewer than kMinFloorBins
     *  bins, but never so long that fewer than kMinSegments Welch segments
     *  are averaged and never past 65536. */
    static size_t chooseLength(uint32_t rate, const std::vector<SpectrumBand>& b, double average_s) {
        double wmin = std::numeric_limits<double>::max();
        for (const SpectrumBand& x : b) wmin = std::min(wmin, x.high_hz - x.low_hz);
        const double want = 8.0 * static_cast<double>(rate) / wmin;
        size_t len = 256;
        while (static_cast<double>(len) < want && len < 65536) len <<= 1;
        const double total = std::max(std::ceil(average_s * static_cast<double>(rate)), static_cast<double>(len));
        while (floorBinsAt(rate, len, b).size() < kMinFloorBins && len < 65536 &&
               2.0 * total / static_cast<double>(len << 1) - 1.0 >= static_cast<double>(kMinSegments))
            len <<= 1;
        return len;
    }

    Impl(uint32_t rate, const std::vector<SpectrumBand>& b, const SpectrumCheckConfig& c)
        : fs(rate), bands(b), cfg(c), L(chooseLength(rate, b, c.average_s)), fft(L) {
        hop = L / 2;
        bin_hz = static_cast<double>(fs) / static_cast<double>(L);
        win = blackmanHarris(L);
        for (double w : win) sw2 += w * w;
        band_bins.resize(bands.size());
        std::vector<char> used(L / 2 + 1, 0);
        for (size_t i = 0; i < bands.size(); ++i) {
            band_bins[i] = binsOf(bands[i], fs, L);
            for (size_t k : band_bins[i]) used[k] = 1;
        }
        for (size_t k = 0; k <= L / 2; ++k)
            if (used[k]) uniq.push_back(k);
        floor_bins = floorBinsAt(fs, L, bands);
        const double want = std::ceil(cfg.average_s * static_cast<double>(fs));
        needed = std::max<uint64_t>(static_cast<uint64_t>(want), L);
        acc.assign(L / 2 + 1, 0.0);
        work.resize(L);
    }

    void process(const float* x, size_t n) {
        if (fed >= needed || n == 0) return;
        const size_t take = static_cast<size_t>(std::min<uint64_t>(n, needed - fed));
        pend.insert(pend.end(), x, x + take);
        fed += take;
        while (pend.size() >= L) {
            for (size_t i = 0; i < L; ++i) work[i] = cd(static_cast<double>(pend[i]) * win[i], 0.0);
            fft.forward(work);
            for (size_t k = 0; k <= L / 2; ++k) {
                const double scale = (k == 0 || k == L / 2) ? 1.0 : 2.0;
                acc[k] += scale * std::norm(work[k]) / (static_cast<double>(fs) * sw2);
            }
            ++nseg;
            pend.erase(pend.begin(), pend.begin() + static_cast<std::ptrdiff_t>(hop));
        }
    }

    SpectrumCheckResult result() const {
        SpectrumCheckResult res;
        res.resolution_hz = bin_hz;
        res.complete = fed >= needed;
        if (!res.complete) {
            res.refusal = fmt("The spectrum check needs %.3g s of composite; %.3g s have been measured.",
                              static_cast<double>(needed) / static_cast<double>(fs),
                              static_cast<double>(fed) / static_cast<double>(fs));
            return res;
        }
        if (nseg == 0 || uniq.size() < 32) {
            res.refusal = fmt("The spectrum check cannot judge the composite: only %zu bins fall inside "
                              "the planned segments and guards at %.4g Hz resolution (at least 32 are needed).",
                              uniq.size(), bin_hz);
            return res;
        }
        std::vector<double> psd(acc.size());
        for (size_t k = 0; k < acc.size(); ++k) psd[k] = acc[k] / static_cast<double>(nseg);

        if (floor_bins.size() < kMinFloorBins) {
            res.refusal = fmt("The spectrum check cannot judge the composite: the guards and reference bands "
                              "hold only %zu bins at %.4g Hz resolution (at least %zu are needed to find the "
                              "floor outside the segments). Widen the guards, or add a reference band that "
                              "is not part of any segment.",
                              floor_bins.size(), bin_hz, kMinFloorBins);
            return res;
        }
        std::vector<double> vals;
        vals.reserve(floor_bins.size());
        for (size_t k : floor_bins) vals.push_back(psd[k]);
        std::sort(vals.begin(), vals.end());
        const size_t fi = static_cast<size_t>(cfg.floor_percentile * static_cast<double>(vals.size() - 1));
        const double floor_lin = vals[fi];
        if (!(floor_lin > 1e-20)) {
            res.floor_psd_dbfs_hz = -200.0;
            res.refusal = "The spectrum check cannot judge the composite: the planned segments and "
                          "guards hold digital silence (the floor is at -200 dBFS/Hz), so there is "
                          "nothing to compare against. Check that the composite input is connected.";
            return res;
        }
        const double floor_db = dbPower(floor_lin);
        res.floor_psd_dbfs_hz = floor_db;

        res.clear = true;
        for (size_t i = 0; i < bands.size(); ++i) {
            SpectrumBandPower bp;
            bp.band = bands[i];
            const std::vector<size_t>& bins = band_bins[i];
            if (bins.empty()) {
                if (bands[i].kind == SpectrumBandKind::Segment) {
                    res.clear = false;
                    res.bands.push_back(bp);
                    res.refusal = fmt("The spectrum check cannot judge the composite: segment %.6g to %.6g Hz "
                                      "holds no bin at %.4g Hz resolution.",
                                      bands[i].low_hz, bands[i].high_hz, bin_hz);
                    return res;
                }
                res.bands.push_back(bp);
                continue;
            }
            double sum = 0.0, peak = 0.0;
            size_t peak_k = bins.front();
            for (size_t k : bins) {
                sum += psd[k];
                if (psd[k] > peak) { peak = psd[k]; peak_k = k; }
            }
            bp.power_dbfs = dbPower(sum * bin_hz);
            bp.mean_psd_dbfs_hz = dbPower(sum / static_cast<double>(bins.size()));
            bp.peak_psd_dbfs_hz = dbPower(peak);
            bp.peak_hz = static_cast<double>(peak_k) * bin_hz;
            bp.excess_db = bp.mean_psd_dbfs_hz - floor_db;
            bp.peak_excess_db = bp.peak_psd_dbfs_hz - floor_db;
            const bool by_mean = bp.excess_db > cfg.segment_excess_db;
            const bool by_tone = bp.peak_excess_db > cfg.tone_excess_db;
            bp.occupied = by_mean || by_tone;
            if (bp.occupied) {
                if (bands[i].kind == SpectrumBandKind::Segment) {
                    res.clear = false;
                    if (res.refusal.empty())
                        res.refusal = fmt(
                            "Carrier %zu is not keyed: segment %.6g to %.6g Hz already holds a signal "
                            "(%.1f dBFS in the segment, %.1f dB above the floor of the plan's empty parts, "
                            "limit %.1f dB; strongest at %.6g Hz, %.1f dB above the floor). "
                            "Check what else is on the composite, or move the segment.",
                            bands[i].carrier + 1, bands[i].low_hz, bands[i].high_hz, bp.power_dbfs,
                            by_mean ? bp.excess_db : bp.peak_excess_db,
                            by_mean ? cfg.segment_excess_db : cfg.tone_excess_db,
                            bp.peak_hz, bp.peak_excess_db);
                } else {
                    res.notes.push_back(fmt(
                        "The guard %.6g to %.6g Hz next to carrier %zu holds %.1f dB above the floor; "
                        "the carrier may hear it.",
                        bands[i].low_hz, bands[i].high_hz, bands[i].carrier + 1,
                        by_mean ? bp.excess_db : bp.peak_excess_db));
                }
            }
            res.bands.push_back(bp);
        }
        return res;
    }

    void reset() {
        std::fill(acc.begin(), acc.end(), 0.0);
        nseg = 0;
        fed = 0;
        pend.clear();
    }
};

SpectrumCheck::SpectrumCheck(uint32_t device_rate_hz, const std::vector<SpectrumBand>& bands,
                             const SpectrumCheckConfig& cfg) {
    if (device_rate_hz == 0)
        throw std::invalid_argument("The spectrum check needs a device rate above 0 Hz.");
    if (bands.empty())
        throw std::invalid_argument("The spectrum check needs at least one band to measure.");
    const double nyq = 0.5 * static_cast<double>(device_rate_hz);
    for (size_t i = 0; i < bands.size(); ++i) {
        const SpectrumBand& b = bands[i];
        if (!std::isfinite(b.low_hz) || !std::isfinite(b.high_hz) || b.low_hz < 0.0 ||
            b.high_hz > nyq || !(b.low_hz < b.high_hz))
            throw std::invalid_argument(fmt(
                "The spectrum band %zu (%.6g to %.6g Hz) is empty or lies outside 0 Hz to half "
                "the device rate (%.6g Hz).", i + 1, b.low_hz, b.high_hz, nyq));
    }
    if (!(cfg.average_s > 0.0) || !std::isfinite(cfg.average_s))
        throw std::invalid_argument(fmt("The spectrum check averaging time must be above 0 s (%.6g given).",
                                        cfg.average_s));
    if (!(cfg.segment_excess_db > 0.0) || !(cfg.tone_excess_db > 0.0))
        throw std::invalid_argument("The spectrum check thresholds must be above 0 dB.");
    if (!(cfg.floor_percentile > 0.0 && cfg.floor_percentile <= 0.5))
        throw std::invalid_argument(fmt("The spectrum check floor percentile must be above 0 and at most "
                                        "0.5 (%.6g given).", cfg.floor_percentile));
    impl_ = std::make_unique<Impl>(device_rate_hz, bands, cfg);
}
SpectrumCheck::~SpectrumCheck() = default;
SpectrumCheck::SpectrumCheck(SpectrumCheck&&) noexcept = default;
SpectrumCheck& SpectrumCheck::operator=(SpectrumCheck&&) noexcept = default;
void SpectrumCheck::process(const float* x, size_t n) { impl_->process(x, n); }
bool SpectrumCheck::complete() const { return impl_->fed >= impl_->needed; }
size_t SpectrumCheck::samplesNeeded() const { return static_cast<size_t>(impl_->needed); }
SpectrumCheckResult SpectrumCheck::result() const { return impl_->result(); }
void SpectrumCheck::reset() { impl_->reset(); }

// =========================================================================
// Calibration tone
// =========================================================================

CalibrationTone::CalibrationTone(uint32_t device_rate_hz, const CalibrationToneConfig& cfg)
    : cfg_(cfg), rate_(device_rate_hz) {
    const double nyq = 0.5 * static_cast<double>(device_rate_hz);
    const double f = cfg.frequency_hz;
    if (device_rate_hz == 0)
        throw std::invalid_argument("The calibration tone needs a device rate above 0 Hz.");
    if (cfg.complex_output) {
        if (!(std::fabs(f) < nyq))
            throw std::invalid_argument(fmt(
                "The calibration tone must lie between minus and plus half the device rate "
                "(%.6g Hz asked, device %u Hz).", f, device_rate_hz));
    } else if (!(f > 0.0 && f < nyq)) {
        throw std::invalid_argument(fmt(
            "The calibration tone must lie between 0 Hz and half the device rate "
            "(%.6g Hz asked, device %u Hz).", f, device_rate_hz));
    }
    if (!(cfg.level_dbfs_peak <= 0.0) || !std::isfinite(cfg.level_dbfs_peak))
        throw std::invalid_argument(fmt(
            "The calibration tone level must be at most 0 dBFS peak (%.3g asked).",
            cfg.level_dbfs_peak));
    if (!(cfg.ramp_s >= 0.0) || !std::isfinite(cfg.ramp_s))
        throw std::invalid_argument(fmt(
            "The calibration tone ramp must be 0 s or more (%.3g s asked).", cfg.ramp_s));
    step_ = f / static_cast<double>(device_rate_hz);
    amplitude_ = std::pow(10.0, cfg.level_dbfs_peak / 20.0);
    const double rl = static_cast<double>(std::llround(cfg.ramp_s * static_cast<double>(device_rate_hz)));
    ramp_len_ = static_cast<uint32_t>(std::max(1.0, std::min(rl, 4.0e9)));
}

void CalibrationTone::start() { keyed_ = true; }
void CalibrationTone::stop() { keyed_ = false; }
bool CalibrationTone::active() const { return keyed_ || ramp_pos_ > 0; }
double CalibrationTone::peakFs() const { return std::pow(10.0, cfg_.level_dbfs_peak / 20.0); }

void CalibrationTone::generate(float* out, size_t n) {
    if (cfg_.complex_output)
        throw std::logic_error("The calibration tone is configured for I/Q output; ask it for complex samples.");
    for (size_t i = 0; i < n; ++i) {
        if (!keyed_ && ramp_pos_ == 0) { out[i] = 0.0f; continue; }
        // Same envelope arithmetic as PowerRamp::step().
        if (keyed_) { if (ramp_pos_ < ramp_len_) ++ramp_pos_; }
        else        { if (ramp_pos_ > 0) --ramp_pos_; }
        const float t = static_cast<float>(ramp_pos_) / static_cast<float>(ramp_len_);
        const float g = std::sin(0.5f * static_cast<float>(M_PI) * t);
        out[i] = static_cast<float>(amplitude_ * static_cast<double>(g) *
                                    std::sin(2.0 * kPi * phase_));
        phase_ += step_;
        if (phase_ >= 1.0) phase_ -= 1.0;
        else if (phase_ < 0.0) phase_ += 1.0;
    }
}

void CalibrationTone::generate(ComplexSample* out, size_t n) {
    if (!cfg_.complex_output)
        throw std::logic_error("The calibration tone is configured for real output; ask it for real samples.");
    for (size_t i = 0; i < n; ++i) {
        if (!keyed_ && ramp_pos_ == 0) { out[i] = ComplexSample(0.0f, 0.0f); continue; }
        if (keyed_) { if (ramp_pos_ < ramp_len_) ++ramp_pos_; }
        else        { if (ramp_pos_ > 0) --ramp_pos_; }
        const float t = static_cast<float>(ramp_pos_) / static_cast<float>(ramp_len_);
        const float g = std::sin(0.5f * static_cast<float>(M_PI) * t);
        const double a = amplitude_ * static_cast<double>(g);
        const double ph = 2.0 * kPi * phase_;
        out[i] = ComplexSample(static_cast<float>(a * std::cos(ph)), static_cast<float>(a * std::sin(ph)));
        phase_ += step_;
        if (phase_ >= 1.0) phase_ -= 1.0;
        else if (phase_ < 0.0) phase_ += 1.0;
    }
}

} // namespace gw
