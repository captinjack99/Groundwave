// pilot_start_common.hpp: the plans and the channel of the tests that start a
// receiver from pilots alone.
#pragma once

#include "air_test_signal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <random>
#include <vector>

namespace pilotstart {

constexpr size_t kPlans = 11;
inline const char* const kNames[kPlans] = {"FFT 64", "SSB", "FFT 128", "FFT 256", "Robust", "Standard", "HD Audio",
                                           "High Capacity", "Ultra HD", "Broadcast Studio", "Emergency"};

/** The four measured plans and the seven presets. */
inline gw::OFDMParams ofdmOf(size_t i) {
    using CP = gw::CyclicPrefix;
    if (i < 4) return airtest::measuredPlans()[i].p;
    struct Preset { uint16_t fft; uint32_t rate; CP cp; float bw; };
    static const Preset p[7] = {{256, 48000, CP::CP_1_4, 8000.f},    {256, 48000, CP::CP_1_8, 16000.f},
                                {512, 48000, CP::CP_1_8, 16000.f},   {1024, 48000, CP::CP_1_16, 20000.f},
                                {2048, 96000, CP::CP_1_32, 40000.f}, {4096, 192000, CP::CP_1_32, 80000.f},
                                {512, 48000, CP::CP_1_4, 6000.f}};
    gw::OFDMParams q = airtest::ofdmOf(p[i - 4].fft, p[i - 4].rate, p[i - 4].cp, 0);
    q.target_bw_hz = p[i - 4].bw;
    return q;
}

/** One path of mean power `power`; still for doppler_hz 0. */
class Path {
public:
    Path() = default;
    Path(std::mt19937_64& rng, double doppler_hz, double power) : doppler_(doppler_hz) {
        std::uniform_real_distribution<double> turn(0.0, kTurn);
        for (size_t i = 0; i < kWaves; ++i) {
            f_[i] = doppler_hz * std::cos((kTurn * static_cast<double>(i) + turn(rng)) / static_cast<double>(kWaves));
            ph_[i] = turn(rng);
        }
        a_ = std::sqrt(doppler_hz > 0.0 ? power / static_cast<double>(kWaves) : power);
    }
    std::complex<double> at(double t) const {
        if (!(doppler_ > 0.0)) return std::polar(a_, ph_[0]);
        std::complex<double> s(0.0, 0.0);
        for (size_t i = 0; i < kWaves; ++i) s += std::polar(a_, ph_[i] + kTurn * f_[i] * t);
        return s;
    }
private:
    static constexpr double kTurn = 6.283185307179586;
    static constexpr size_t kWaves = 16;
    std::array<double, kWaves> f_{}, ph_{};
    double a_ = 1.0, doppler_ = 0.0;
};

/** Still: one path. Two: two still paths of like power, the second 3/4 of the
 *  prefix later. Slow and Fast: the same two, each fading at 1 and at 5 Hz.
 *  Notch and Edge: one still path into a receiver that takes out 0 Hz, 3 dB down
 *  half a carrier beside it, and into one whose filter is 5 dB down at the
 *  outermost carriers. */
enum class Channel { Still = 0, Two = 1, Slow = 2, Fast = 3, Notch = 4, Edge = 5 };

/** What the receiver's own hardware does to the signal and to the noise. */
inline void hardware(gw::ComplexBuf& y, const gw::OFDMParams& ofdm, Channel ch) {
    constexpr double pi = 3.14159265358979323846;
    if (ch == Channel::Notch) {
        const double r = 1.0 - pi / static_cast<double>(ofdm.fft_size);
        std::complex<double> last(0.0, 0.0), out(0.0, 0.0);
        for (gw::ComplexSample& v : y) {
            const std::complex<double> in(v);
            out = in - last + r * out;
            last = in;
            v = gw::ComplexSample(out);
        }
    }
    if (ch != Channel::Edge) return;
    int top = 0;
    for (const gw::CarrierRun& q : gw::computeAllocation(ofdm).runs)
        top = std::max({top, std::abs(q.first_freq), std::abs(q.first_freq + static_cast<int>(q.count) - 1)});
    const double edge = static_cast<double>(top) / static_cast<double>(ofdm.fft_size);
    const int half = std::max(2, static_cast<int>(ofdm.cpLength()) / 4);
    std::vector<double> h(static_cast<size_t>(2 * half + 1));
    const auto levelAtEdge = [&](double fc) {   // a windowed sinc cut off at fc, its gain at 0 Hz one
        double sum = 0.0, at = 0.0;
        for (int i = -half; i <= half; ++i) {
            const double u = static_cast<double>(i) / (half + 1);
            double& q = h[static_cast<size_t>(i + half)];
            q = (0.42 + 0.5 * std::cos(pi * u) + 0.08 * std::cos(2.0 * pi * u)) * (i != 0 ? std::sin(2.0 * pi * fc * i) / (pi * i) : 2.0 * fc);
            sum += q; at += q * std::cos(2.0 * pi * edge * i);
        }
        for (double& q : h) q /= sum;
        return at / sum;
    };
    double lo = 0.2 * edge, hi = 0.5;
    for (int i = 0; i < 40; ++i) { const double m = 0.5 * (lo + hi); (levelAtEdge(m) < std::pow(10.0, -5.0 / 20.0) ? lo : hi) = m; }
    levelAtEdge(hi);
    const gw::ComplexBuf x = y;
    for (size_t i = 0; i < x.size(); ++i) {   // no delay: the start of a frame stays where it was
        std::complex<double> v(0.0, 0.0);
        for (size_t k = 0; k < h.size(); ++k) if (k <= i + static_cast<size_t>(half) && i + static_cast<size_t>(half) - k < x.size()) v += h[k] * std::complex<double>(x[i + static_cast<size_t>(half) - k]);
        y[i] = gw::ComplexSample(v);
    }
}

/** `x` through the channel, turned by `offset_hz`, with white noise of variance
 *  `noise` a sample. */
inline gw::ComplexBuf heard(const gw::ComplexBuf& x, const gw::OFDMParams& ofdm, Channel ch, double offset_hz,
                            double noise, std::mt19937_64& rng) {
    const double fs = ofdm.sample_rate, dop = ch == Channel::Slow ? 1.0 : ch == Channel::Fast ? 5.0 : 0.0;
    const size_t d = 3 * ofdm.cpLength() / 4;
    const bool one = ch == Channel::Still || ch == Channel::Notch || ch == Channel::Edge;
    const Path a(rng, dop, one ? 1.0 : 0.5), b(rng, dop, 0.5);
    std::normal_distribution<float> g(0.f, 1.f);
    const float sd = static_cast<float>(std::sqrt(0.5 * noise));   // 0 without noise
    gw::ComplexBuf y(x.size());
    std::complex<double> ga, gb;
    for (size_t i = 0; i < x.size(); ++i) {
        const double t = static_cast<double>(i) / fs;
        if (i % 16 == 0) { ga = a.at(t); gb = one ? 0.0 : b.at(t); }
        std::complex<double> v = ga * std::complex<double>(x[i]);
        if (i >= d) v += gb * std::complex<double>(x[i - d]);
        if (offset_hz != 0.0) v *= std::polar(1.0, 2.0 * 3.14159265358979323846 * std::fmod(offset_hz * t, 1.0));
        const float re = sd * g(rng), im = sd * g(rng);
        y[i] = gw::ComplexSample(static_cast<float>(v.real()) + re, static_cast<float>(v.imag()) + im);
    }
    hardware(y, ofdm, ch);
    return y;
}

/** Variance of the noise on a sample at Es/N0 0 dB of a data cell. */
inline double noiseAt0dB(const airtest::SignalConfig& of) {
    airtest::SignalConfig c = of;
    c.esn0_db = 0.0;
    return airtest::Signal(c).noiseVariance();
}

} // namespace pilotstart
