/*
 * How the receiver cuts a symbol out of the signal (OFDMDemodulator::softEdge):
 * hard to begin with, soft beside a strong neighbor, from a preamble or from the
 * pilots, and hard again under an echo that reaches into the edge.
 */
#include "fft_engine.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kPi = 3.14159265358979323846;
int g_failures = 0;
void check(bool ok, const std::string& what, double v = 0.0) {
    std::printf("  [%s] %s (%.3g)\n", ok ? "PASS" : "FAIL", what.c_str(), v);
    if (!ok) ++g_failures;
}
double db(double v) { return 10.0 * std::log10(std::max(v, 1e-30)); }

struct Part {
    size_t symbols;
    double neighbor;        ///< power over the signal's; five tones in 1.2 kHz, their middle 27 spacings past the band
    double echo;            ///< amplitude of an echo at 7/8 of the prefix
};
struct Seen {
    bool   soft;            ///< the cut in use at the end
    double error_db;        ///< of the last half of the part, over the cells
    double hard_db;         ///< what a hard cut lets in of the neighbor there
};

/** Symbols through the channel of each part in turn, one receiver for all. */
std::vector<Seen> pass(const std::vector<Part>& parts, double noise, uint32_t seed) {
    OFDMParams o;
    o.sample_rate = 48000;
    o.fft_size = 512;
    o.cyclic_prefix = CyclicPrefix::CP_1_8;
    o.pilot_spacing = 8;
    o.target_bw_hz = 34500.f;
    o.modulation = Modulation::QAM64;
    const size_t N = o.fft_size, cp = o.cpLength(), sym = o.symbolLength();
    OFDMModulator mod(o);
    OFDMDemodulator dem(o);
    SymbolMapper map(o.modulation);
    const size_t cells = mod.allocation().dataCount();
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0.0, std::sqrt(0.5));

    ComplexBuf x = mod.generatePreamble();
    const size_t pre = x.size() - 2 * sym;
    size_t total = 0;
    for (const Part& p : parts) total += p.symbols;
    ComplexBuf sent(cells * (total + 1)), y;
    for (ComplexSample& s : sent) s = map.constellation()[rng() % map.constellation().size()];
    mod.modulateSymbols(sent.data(), sent.size(), y);
    x.insert(x.end(), y.begin(), y.end());
    double power = 0.0;
    for (const ComplexSample& s : y) power += std::norm(s);
    power /= static_cast<double>(y.size());

    ComplexBuf r(x.size()), beside(x.size());
    double phase[5];
    for (double& v : phase) v = 2.0 * kPi * static_cast<double>(rng() % 1000u) / 1000.0;
    for (size_t i = 0; i < x.size(); ++i) {
        size_t at = i < pre + 2 * sym ? 0 : (i - pre - 2 * sym) / sym, k = 0;
        while (k + 1 < parts.size() && at >= parts[k].symbols) at -= parts[k++].symbols;
        std::complex<double> tones(0.0, 0.0);
        for (int j = 0; j < 5; ++j) {
            const double hz = 0.5 * 34500.0 + 27.0 * 93.75 + 300.0 * (j - 2) + 7.0 * j * j;
            tones += std::polar(1.0 / std::sqrt(5.0), std::fmod(2.0 * kPi * hz * static_cast<double>(i) / 48000.0, 2.0 * kPi) + phase[j]);
        }
        beside[i] = ComplexSample(tones * std::sqrt(parts[k].neighbor * power));
        r[i] = x[i] + beside[i] + ComplexSample(static_cast<float>(std::sqrt(noise * power) * g(rng)), static_cast<float>(std::sqrt(noise * power) * g(rng)));
        const size_t d = cp * 7 / 8;
        if (i >= d) r[i] += static_cast<float>(parts[k].echo) * x[i - d];
    }

    // The window opens half a prefix before the first path, as the link's does.
    const size_t start = pre - cp / 2;
    dem.processPreamble(ComplexBuf(r.begin() + static_cast<ptrdiff_t>(start), r.begin() + static_cast<ptrdiff_t>(start + 2 * sym)),
                        PreambleUse::Acquire, 2);
    std::vector<Seen> out;
    FFTEngine fft(N);
    ComplexBuf body(N), bins(N);
    // Power of one cell as the transform gives it: the signal's over its carriers.
    const double cell = power * static_cast<double>(N * N) / static_cast<double>(cells + mod.allocation().pilotCount());
    size_t s = 0;
    for (const Part& p : parts) {
        double e = 0.0, leak = 0.0;
        size_t n = 0;
        for (size_t j = 0; j < p.symbols; ++j, ++s) {
            const size_t a = start + (2 + s) * sym;
            ComplexBuf got;
            dem.demodulate(ComplexBuf(r.begin() + static_cast<ptrdiff_t>(a), r.begin() + static_cast<ptrdiff_t>(a + sym)), got);
            if (2 * j < p.symbols) continue;
            std::copy_n(beside.begin() + static_cast<ptrdiff_t>(a + cp), N, body.begin());
            fft.forward(body, bins);
            for (size_t c = 0; c < cells; ++c) {
                e += std::norm(got[c] - sent[s * cells + c]);
                leak += std::norm(bins[mod.allocation().data_indices[c]]) / cell;
                ++n;
            }
        }
        out.push_back({dem.softEdge(), db(e / static_cast<double>(n)), db(leak / static_cast<double>(n))});
        std::printf("    neighbor %.0f dB, echo %.2f: %s edge, error %.1f dB (a hard cut lets in %.1f dB)\n", db(p.neighbor),
                    p.echo, dem.softEdge() ? "soft" : "hard", out.back().error_db, out.back().hard_db);
    }
    return out;
}

struct Plan { float bw_hz; int spacing; CyclicPrefix cp; };
enum class Upset { None, ClickInBody, ClickInEdge, Step, Ramp };

/** Symbols of a signal in noise with no neighbor. How many of `locks` receivers
 *  took the soft cut at any time (`from_soft`: beside a neighbor at first, the
 *  hard cut after it, while the neighbor is there). */
struct Count { size_t pilots; int turned; };
Count turned(const Plan& plan, double noise, size_t symbols, int locks, Upset upset, bool from_soft) {
    OFDMParams o;
    o.sample_rate = 48000;
    o.fft_size = 512;
    o.cyclic_prefix = plan.cp;
    o.pilot_spacing = static_cast<decltype(o.pilot_spacing)>(plan.spacing);
    o.target_bw_hz = plan.bw_hz;
    o.modulation = Modulation::QPSK;
    const size_t N = o.fft_size, cp = o.cpLength(), sym = o.symbolLength(), W = cp / 4;
    OFDMModulator mod(o);
    SymbolMapper map(o.modulation);
    const size_t cells = mod.allocation().dataCount();
    Count out{mod.allocation().pilotCount(), 0};
    for (int lock = 0; lock < locks; ++lock) {
        std::mt19937 rng(static_cast<uint32_t>(1000 * lock + plan.spacing));
        std::normal_distribution<double> g(0.0, std::sqrt(0.5));
        mod.reset();
        ComplexBuf x = mod.generatePreamble(), sent(cells * (symbols + 1)), y;
        const size_t pre = x.size() - 2 * sym, start = pre - cp / 2;
        for (ComplexSample& s : sent) s = map.constellation()[rng() % 4u];
        mod.modulateSymbols(sent.data(), sent.size(), y);
        x.insert(x.end(), y.begin(), y.end());
        double power = 0.0;
        for (const ComplexSample& s : y) power += std::norm(s);
        power /= static_cast<double>(y.size());
        const double hz = 0.5 * plan.bw_hz + 27.0 * 93.75;
        for (size_t i = 0; i < x.size(); ++i) {
            if (upset == Upset::Ramp && i < pre + 2 * sym) x[i] *= static_cast<float>(1.0 + 0.5 * static_cast<double>(i) / static_cast<double>(pre + 2 * sym));
            if (upset == Upset::Ramp && i >= pre + 2 * sym) x[i] *= 1.5f;
            x[i] += ComplexSample(static_cast<float>(std::sqrt(noise * power) * g(rng)), static_cast<float>(std::sqrt(noise * power) * g(rng)));
            if (from_soft) x[i] += ComplexSample(std::polar(std::sqrt(power), std::fmod(2.0 * kPi * hz * static_cast<double>(i) / 48000.0, 2.0 * kPi)));
        }
        // A click of 30 dB over the signal in the second symbol of a pair, late in
        // the run: in the end of its body, which the hard cut alone takes whole, or
        // in the edge, which the soft cut alone takes.
        const size_t hit = start + (2 + 81) * sym;
        if (upset == Upset::ClickInBody) x[hit + sym - W / 8 - 1] += static_cast<float>(std::sqrt(1e3 * power * static_cast<double>(N)));
        if (upset == Upset::ClickInEdge) x[hit + cp - W / 8 - 1] += static_cast<float>(std::sqrt(1e3 * power * static_cast<double>(N)));
        OFDMDemodulator dem(o);
        dem.processPreamble(ComplexBuf(x.begin() + static_cast<ptrdiff_t>(start), x.begin() + static_cast<ptrdiff_t>(start + 2 * sym)),
                            PreambleUse::Acquire, 2);
        bool other = false;
        for (size_t s = 0; s + 1 < symbols; ++s) {
            size_t a = start + (2 + s) * sym;
            if (upset == Upset::Step && s >= 65) { if (s == 65) dem.notifyWindowShift(1); ++a; }
            ComplexBuf got;
            dem.demodulate(ComplexBuf(x.begin() + static_cast<ptrdiff_t>(a), x.begin() + static_cast<ptrdiff_t>(a + sym)), got);
            other = other || (from_soft ? s >= 64 && !dem.softEdge() : dem.softEdge());
        }
        out.turned += other;
    }
    return out;
}

} // namespace

int main() {
    std::printf("=== noise alone, few pilots and many ===\n");
    for (const Plan& plan : {Plan{1500.f, 16, CyclicPrefix::CP_1_4}, Plan{3000.f, 8, CyclicPrefix::CP_1_4}, Plan{6000.f, 8, CyclicPrefix::CP_1_4},
                             Plan{6000.f, 8, CyclicPrefix::CP_1_8}, Plan{34500.f, 8, CyclicPrefix::CP_1_4}}) {
        const Count c = turned(plan, 0.05, 200, 150, Upset::None, false);
        check(c.turned <= 1, std::to_string(c.pilots) + " pilots: 150 receivers keep the hard cut, one apart at most", c.turned);
    }
    std::printf("=== one upset does not turn the choice ===\n");
    {
        const Plan plan{34500.f, 8, CyclicPrefix::CP_1_8};
        check(turned(plan, 1e-3, 200, 10, Upset::ClickInBody, false).turned == 0, "a click in the end of a body leaves the hard cut");
        check(turned(plan, 1e-3, 200, 10, Upset::ClickInEdge, true).turned == 0, "a click in the edge leaves the soft cut beside a neighbor");
        check(turned(plan, 1e-3, 200, 10, Upset::Step, false).turned == 0, "a window moved by a sample leaves the hard cut");
        check(turned(plan, 1e-3, 200, 10, Upset::Step, true).turned == 0, "and the soft one beside a neighbor");
        check(turned(plan, 1e-3, 200, 10, Upset::Ramp, false).turned == 0, "a level that settles over the preamble leaves the hard cut");
    }
    std::printf("=== noise alone ===\n");
    for (uint32_t seed = 1; seed <= 3; ++seed) {
        const Seen a = pass({{320, 0.0, 0.0}}, 1e-3, seed)[0];
        check(!a.soft, "noise alone leaves the hard cut it starts with", a.error_db);
        check(a.error_db < -27.0, "and costs nothing", a.error_db);
    }
    std::printf("=== a neighbor as strong as the signal, 27 spacings away ===\n");
    for (uint32_t seed = 1; seed <= 3; ++seed) {
        // It comes up after the preamble, whose offset estimate a bare demodulator has no filter to keep clean.
        const Seen a = pass({{64, 0.0, 0.0}, {320, 1.0, 0.0}}, 1e-5, seed)[1];
        const Seen b = pass({{8, 1.0, 0.0}}, 1e-5, seed)[0];
        check(b.soft, "the preamble shows it: the edge is soft from the first symbols on", b.error_db);
        check(a.soft && a.error_db < a.hard_db - 12.0, "it stays outside, 12 dB and more under what a hard cut lets in", a.hard_db - a.error_db);
    }
    std::printf("=== an echo into the edge, then a neighbor, then the echo again ===\n");
    for (uint32_t seed = 1; seed <= 3; ++seed) {
        const std::vector<Seen> a = pass({{320, 0.0, 0.3}, {480, 1.0, 0.0}, {480, 0.0, 0.3}}, 1e-5, seed);
        check(!a[0].soft, "the echo takes the hard edge", a[0].error_db);
        check(a[1].soft, "the neighbor the soft one", a[1].error_db);
        check(!a[2].soft && a[2].error_db < a[0].error_db + 1.0, "and the echo the hard one again", a[2].error_db);
    }
    std::printf("\n%s\n", g_failures == 0 ? "ALL PASS" : "FAILURES");
    return g_failures == 0 ? 0 : 1;
}
