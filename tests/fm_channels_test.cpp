/*
 * The two widest FM channels beside the station's own signals: 61 to 99 kHz
 * above a stereo program with its pilot and RDS, and 20 to 99 kHz above a mono
 * program. Each runs the whole way, transmitter, channel filter at 384 kHz, the
 * station and noise added, receiver, in the fastest mode there is.
 */
#include "band_plan.hpp"
#include "carrier_link.hpp"
#include "channelizer.hpp"
#include "fcc_sca.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDevice = 384000.0;
constexpr int kTopMode = 43;               // 4096-QAM 9/10
constexpr double kMarginDb = 3.0;          // noise this far over the mode's need

int g_failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++g_failures;
}

struct Channel {
    const char* name;
    uint32_t ofdm_rate;
    uint16_t fft;
    double   center_hz, width_hz;
    bool     stereo;                        // the station's program, with pilot and RDS
    double   peak_pct;                      // of the 75 kHz deviation
};

/** Lowpass of Blackman-windowed sinc, flat to `pass` and gone by `stop`, of unit gain at 0 Hz. */
std::vector<double> lowpass(double pass, double stop) {
    const int half = static_cast<int>(2.9 * kDevice / (stop - pass));
    std::vector<double> h(static_cast<size_t>(2 * half + 1));
    double sum = 0.0;
    for (int k = -half; k <= half; ++k) {
        const double u = kPi * k / (half + 1.0), a = 2.0 * kPi * 0.5 * (pass + stop) / kDevice;
        double& v = h[static_cast<size_t>(k + half)];
        v = (k == 0 ? a / kPi : std::sin(a * k) / (kPi * k)) * (0.42 + 0.5 * std::cos(u) + 0.08 * std::cos(2.0 * u));
        sum += v;
    }
    for (double& v : h) v /= sum;
    return h;
}

/** `z`, one value every `step` samples, through `h`; n samples of it. */
std::vector<double> shaped(const std::vector<double>& z, size_t step, const std::vector<double>& h, size_t n) {
    std::vector<double> out(n, 0.0);
    for (size_t i = 0; i < n; ++i)
        for (size_t k = i % step; k < h.size() && k <= i; k += step)
            if ((i - k) / step < z.size()) out[i] += h[k] * z[(i - k) / step] * static_cast<double>(step);
    return out;
}

/** Audio as a station sends it: noise that falls 3 dB an octave, 75 us of pre-emphasis, limited,
 *  nothing above 15 kHz. Peak near 1. */
std::vector<double> program(std::mt19937& rng, size_t n) {
    std::normal_distribution<double> white(0.0, 1.0);
    std::vector<double> z(n / 8 + 1);
    double b0 = 0.0, b1 = 0.0, b2 = 0.0, last = 0.0, power = 0.0;
    const double keep = std::exp(-1.0 / (48000.0 * 75e-6));
    for (double& v : z) {
        const double u = white(rng);
        b0 = 0.99765 * b0 + 0.0990460 * u;
        b1 = 0.96300 * b1 + 0.2965164 * u;
        b2 = 0.57000 * b2 + 1.0526913 * u;
        const double pink = b0 + b1 + b2 + 0.1848 * u;
        v = (pink - keep * last) / (1.0 - keep);
        last = pink;
        power += v * v;
    }
    const double rms = std::sqrt(power / static_cast<double>(z.size()));
    for (double& v : z) v = std::tanh(v / rms / 1.6);
    return shaped(z, 8, lowpass(15000.0, 16500.0), n);
}

/** What the station sends besides, in percent of its deviation. */
std::vector<double> station(const Channel& c, std::mt19937& rng, size_t n) {
    std::vector<double> y = program(rng, n);
    if (!c.stereo) {
        for (double& v : y) v *= 82.0;
        return y;
    }
    const std::vector<double> side = program(rng, n);
    // RDS: 1187.5 bits a second, each a pair of opposite pulses, no wider than 2.4 kHz.
    std::vector<double> half_bits(static_cast<size_t>(static_cast<double>(n) / kDevice * 2375.0) + 2);
    double bit = 1.0;
    for (size_t k = 0; k + 1 < half_bits.size(); k += 2) {
        if (rng() & 1u) bit = -bit;
        half_bits[k] = bit;
        half_bits[k + 1] = -bit;
    }
    std::vector<double> pulses(n, 0.0);
    for (size_t k = 0; k < half_bits.size(); ++k) {
        const size_t at = static_cast<size_t>(static_cast<double>(k) * kDevice / 2375.0);
        if (at < n) pulses[at] = half_bits[k];
    }
    std::vector<double> rds = shaped(pulses, 1, lowpass(600.0, 2400.0), n);
    double most = 0.0;
    for (const double v : rds) most = std::max(most, std::fabs(v));
    for (size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / kDevice;
        const auto tone = [t](double hz) { return std::sin(2.0 * kPi * std::fmod(hz * t, 1.0)); };
        y[i] = 53.0 * y[i] + 27.0 * side[i] * tone(38000.0) + 9.0 * tone(19000.0) + 4.0 * rds[i] / most * tone(57000.0);
    }
    return y;
}

/** Power of x between two frequencies over all of it, dB (Blackman windows of 8192). */
double bandDb(const std::vector<float>& x, double from_hz, double to_hz) {
    constexpr size_t N = 8192;
    FFTEngine fft(N);
    ComplexBuf in(N), out(N);
    double part = 0.0, all = 0.0;
    for (size_t at = x.size() / 3; at + N <= x.size(); at += N / 2) {
        for (size_t i = 0; i < N; ++i) {
            const double u = 2.0 * kPi * (static_cast<double>(i) + 0.5) / static_cast<double>(N);
            in[i] = ComplexSample(x[at + i] * static_cast<float>(0.42 - 0.5 * std::cos(u) + 0.08 * std::cos(2.0 * u)), 0.f);
        }
        fft.forward(in, out);
        for (size_t k = 0; k <= N / 2; ++k) {
            const double hz = static_cast<double>(k) * kDevice / static_cast<double>(N), p = std::norm(out[k]);
            all += p;
            if (hz >= from_hz && hz < to_hz) part += p;
        }
    }
    return 10.0 * std::log10(std::max(part, 1e-30) / all);
}

void run(const Channel& c) {
    std::printf("\n=== %s ===\n", c.name);
    OFDMParams o;
    o.sample_rate   = c.ofdm_rate;
    o.fft_size      = c.fft;
    o.cyclic_prefix = CyclicPrefix::CP_1_8;
    o.pilot_spacing = 8;
    o.target_bw_hz  = static_cast<float>(c.width_hz);
    CarrierModes modes;
    modes.declared = {static_cast<uint8_t>(kTopMode)};
    const CarrierLinkConfig cfg = makeCarrierLinkConfig(o, modes);
    const std::string why = validateCarrierLinkConfig(cfg);
    check(why.empty(), "the carrier is one the link takes " + why);
    if (!why.empty()) return;

    ChannelFilterRequest q;
    q.device_rate_hz = static_cast<uint32_t>(kDevice);
    q.ofdm_rate_hz   = c.ofdm_rate;
    q.center_hz      = c.center_hz;
    q.pass_edge_hz   = channelPassEdgeHz(cfg.ofdm);
    q.acquisition_range_hz = cfg.cfo_acquisition_range_hz;
    q.cp_samples     = cfg.ofdm.cpLength();
    q.subcarrier_spacing_hz = static_cast<double>(c.ofdm_rate) / static_cast<double>(c.fft);
    q.image_required_rejection_db = requiredRejectionDb(kTopMode, 0.0, false);
    const ChannelFilterPlan filters = planChannelFilters(q);
    check(filters.ok, "the channel filters are planned " + filters.refusal);
    if (!filters.ok) return;

    // Transmit.
    TxChannelizerConfig tc;
    tc.filters = filters;
    tc.center_hz = c.center_hz;
    tc.short_period_samples = c.fft / 4u;
    tc.fft_size = c.fft;
    TxChannelizer up(tc);
    up.keyUp();
    CarrierTx tx(cfg);
    std::mt19937 rng(0x5CA0u);
    std::vector<uint8_t> packet(200);
    ComplexBuf frame;
    std::vector<float> x;
    while (static_cast<double>(x.size()) < 2.5 * kDevice) {
        while (tx.queuedBytes() < tx.framePayloadBytes() + 8000) {
            for (uint8_t& b : packet) b = static_cast<uint8_t>(rng());
            if (!tx.push(static_cast<uint8_t>(rng() % 7u), packet.data(), packet.size())) break;
        }
        frame.clear();
        tx.emitFrame(frame);
        up.process(frame.data(), frame.size(), x);
    }
    const double half = channelPassEdgeHz(cfg.ofdm) - q.subcarrier_spacing_hz;
    const ScaBand allowed = fccScaBand(c.center_hz - half);
    check(allowed.mono == !c.stereo && c.center_hz - half > allowed.low_hz && c.center_hz + half < allowed.high_hz,
          "every carrier is inside what the FCC leaves to subcarriers");
    const double above = bandDb(x, allowed.high_hz, 0.5 * kDevice + 1.0), below = bandDb(x, 0.0, allowed.low_hz);
    std::printf("  carriers %.0f to %.0f Hz, %.1f kb/s; power above 99 kHz %.1f dB, below %.0f kHz %.1f dB\n",
                c.center_hz - half, c.center_hz + half, carrierNetBitrate(cfg, static_cast<uint8_t>(kTopMode)) / 1000.0, above,
                allowed.low_hz / 1000.0, below);
    check(above < -32.0 && below < -32.0, "and all but a two-thousandth of the power");

    // The station and the noise.
    double power = 0.0, peak = 0.0;
    for (size_t i = x.size() / 3; i < x.size(); ++i) {
        power += static_cast<double>(x[i]) * x[i];
        peak = std::max(peak, static_cast<double>(std::fabs(x[i])));
    }
    power /= static_cast<double>(x.size() - x.size() / 3);
    const std::vector<double> other = station(c, rng, x.size());
    const double density = power / (2.0 * half) / std::pow(10.0, (linkModeRequiredEsN0DbByIndex(kTopMode) + kMarginDb) / 10.0);
    std::normal_distribution<double> noise(0.0, std::sqrt(density * kDevice / 2.0));
    for (size_t i = 0; i < x.size(); ++i) x[i] += static_cast<float>(peak / c.peak_pct * other[i] + noise(rng));

    // Receive.
    RxChannelizerConfig rc;
    rc.filters = filters;
    rc.center_hz = c.center_hz;
    rc.symbol_samples = cfg.ofdm.symbolLength();
    RxChannelizer down(rc);
    CarrierRx rx(cfg);
    ComplexBuf base;
    LinkPacket got;
    bool locked = false;
    uint64_t all0 = 0, ok0 = 0;
    constexpr size_t kBlock = 7680;
    for (size_t at = 0; at < x.size(); at += kBlock) {
        down.process(x.data() + at, std::min(kBlock, x.size() - at), base);
        rx.process(base.data(), base.size());
        while (rx.pop(got)) {}
        if (!locked && rx.state() != CarrierRxState::Searching) { down.lockAgc(true); locked = true; }
        if (at < x.size() / 3) { all0 = rx.stats().codewords; ok0 = rx.stats().codewords_ok; }
    }
    const uint64_t all = rx.stats().codewords - all0, ok = rx.stats().codewords_ok - ok0;
    std::printf("  codewords %llu of %llu, SNR read %.1f dB (the mode needs %.1f)\n", static_cast<unsigned long long>(ok),
                static_cast<unsigned long long>(all), rx.snrDb(), linkModeRequiredEsN0DbByIndex(kTopMode));
    check(all > 100 && ok == all, "4096-QAM 9/10 decodes beside the station's own signals");
}

} // namespace

int main() {
    run({"61 to 99 kHz above stereo, pilot, and RDS", 48000, 512, 79950.0, 37800.0, true, 10.0});
    run({"20 to 99 kHz above a mono program", 96000, 1024, 59500.0, 78400.0, false, 18.0});
    std::printf("\n%s\n", g_failures == 0 ? "ALL PASS" : "FAILURES");
    return g_failures == 0 ? 0 : 1;
}
