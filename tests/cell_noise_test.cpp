// The noise of every carrier read from the data cells (CellNoise): known levels
// found again, what a carrier's gain is wrong by, and the arithmetic of four floats at a time. Built twice, with
// the vector instructions and with the plain loop (GW_CELL_NOISE_PLAIN).

#include "cell_noise.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_checks = 0, g_failed = 0;
void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failed; std::printf("  FAIL: %s\n", what.c_str()); }
}

void exponential() {
    double worst = 0.0;
    for (int i = 0; i <= 80000; ++i) {
        const float x = -0.001f * static_cast<float>(i);
        const float in[4] = {x, 0.f, -400.f, x};
        float out[4];
        Four::exp(Four::at(in)).to(out);
        const double want = std::exp(static_cast<double>(x));
        worst = std::max({worst, std::fabs(out[0] / want - 1.0), std::fabs(out[3] / want - 1.0)});
        if (out[1] != 1.f || !(out[2] > 0.f) || out[2] > 2e-35f) { check(false, "e^0 is 1 and e^-400 is next to nothing"); return; }
    }
    std::printf("  exponential: off by %.1e at most\n", worst);
    check(worst < 1e-6, "the exponential is right to one part in a million");
}

/// 400 carriers, noise `down` dB under the cells, 10 dB more on 60 of them, and the
/// channel 6 dB weaker on 100. After 40 frames of 5 symbols the figure stands on
/// all but the carriers at the two edges. Over 200 seeds 256-QAM comes to 0.34 to
/// 0.50 dB rms and 1.46 dB at most, with up to 48 carriers off by more than 1 dB.
void levels(int side, double down, double rms, double most, const char* name) {
    ComplexBuf points;
    double p = 0.0;
    for (int i = 0; i < side; ++i)
        for (int q = 0; q < side; ++q) {
            const float a = static_cast<float>(2 * i - side + 1), b = static_cast<float>(2 * q - side + 1);
            points.push_back({a, b}); p += a * a + b * b;
        }
    const float scale = static_cast<float>(std::sqrt(static_cast<double>(points.size()) / p));
    for (ComplexSample& c : points) c *= scale;

    constexpr size_t K = 400, S = 5;
    const auto variance = [down](size_t k) { return (k >= 150 && k < 210 ? 10.0 : 1.0) * std::pow(10.0, -0.1 * down); };
    const auto channel = [](size_t k) { return k >= 250 && k < 350 ? 0.25f : 1.f; };
    std::vector<int> freq, data;
    for (size_t k = 0; k < K; ++k) { freq.push_back(static_cast<int>(k) - 200); data.push_back(static_cast<int>(k)); }
    CellNoise n;
    n.setCarriers(freq, data);
    n.setPoints(points);
    std::mt19937 rng(7);
    std::normal_distribution<double> g(0.0, std::sqrt(0.5));
    ComplexBuf cells(K * S);
    std::vector<float> h2(K * S);
    for (int f = 0; f < 40; ++f) {
        for (size_t s = 0; s < S; ++s)
            for (size_t k = 0; k < K; ++k) {
                const double sd = std::sqrt(variance(k) / channel(k));
                cells[s * K + k] = points[rng() % points.size()] + ComplexSample(static_cast<float>(sd * g(rng)), static_cast<float>(sd * g(rng)));
                h2[s * K + k] = channel(k);
            }
        n.feedCells(cells.data(), h2.data(), S, K, 0.02);
        n.settle();
    }
    double worst = 0.0, sum = 0.0;
    size_t off = 0;
    for (size_t k = 0; k < K; ++k) {
        const double e = 10.0 / std::log(10.0) * (n.lnVar(k) - std::log(variance(k)));
        const bool edge = std::min(k > 150 ? k - 150 : 150 - k, k > 210 ? k - 210 : 210 - k) < 3;
        if (!edge) { worst = std::max(worst, std::fabs(e)); sum += e * e; off += std::fabs(e) > 1.0 ? 1 : 0; }
    }
    std::printf("  %s: %.2f dB rms, at most %.2f dB, %zu carriers off by more than 1 dB\n", name, std::sqrt(sum / K), worst, off);
    check(std::sqrt(sum / K) < rms, std::string(name) + ": the level is right on average");
    check(worst < most, std::string(name) + ": and on every carrier");
}

}  // namespace

/// Symbols of 48 cells, 32 a frame, noise `down` dB under the cells. Three in a
/// row 8 dB over the cells are found and their noise is told to 2 dB; frames of
/// even noise have none, and neither has a frame whose channel is `gain` times
/// what it was taken for, or that much less.
void loud(int side, double down, double by, const char* name) {
    ComplexBuf points;
    double p = 0.0;
    for (int i = 0; i < side; ++i)
        for (int q = 0; q < side; ++q) {
            const float a = static_cast<float>(2 * i - side + 1), b = static_cast<float>(2 * q - side + 1);
            points.push_back({a, b}); p += a * a + b * b;
        }
    const float scale = static_cast<float>(std::sqrt(static_cast<double>(points.size()) / p));
    for (ComplexSample& c : points) c *= scale;
    constexpr size_t K = 48, S = 32;
    std::vector<int> freq, data;
    for (size_t k = 0; k < K; ++k) { freq.push_back(static_cast<int>(k) - 24); data.push_back(static_cast<int>(k)); }
    CellNoise n;
    n.setCarriers(freq, data);
    n.setPoints(points);
    std::mt19937 rng(11);
    std::normal_distribution<double> g(0.0, std::sqrt(0.5));
    ComplexBuf cells(K * S);
    const std::vector<float> h2(K * S, 1.f);
    const double quiet = std::pow(10.0, -0.1 * down), crash = std::pow(10.0, 0.8);
    const auto frame = [&](double gain, bool burst) {
        for (size_t s = 0; s < S; ++s)
            for (size_t k = 0; k < K; ++k) {
                const double sd = std::sqrt(quiet + (burst && s >= 9 && s < 12 ? crash : 0.0));
                cells[s * K + k] = points[rng() % points.size()] * static_cast<float>(gain) + ComplexSample(static_cast<float>(sd * g(rng)), static_cast<float>(sd * g(rng)));
            }
    };
    std::vector<double> w;
    size_t false_loud = 0, off = 0, moved = 0;
    for (int f = 0; f < 200; ++f) {
        frame(1.0, false);
        n.loudSymbols(cells.data(), h2.data(), S, K, quiet, w);
        for (double x : w) false_loud += x > quiet;
        n.feedCells(cells.data(), h2.data(), S, K, quiet);
        n.settle();
    }
    for (int f = 0; f < 50; ++f) {
        frame(1.0, true);
        n.loudSymbols(cells.data(), h2.data(), S, K, quiet, w);
        for (size_t s = 0; s < S; ++s) {
            if (s >= 9 && s < 12) off += std::fabs(10.0 * std::log10(std::max(w[s], 1e-9) / crash)) > 2.0;
            else false_loud += w[s] > quiet;
        }
        for (const double gain : {1.0 / by, by}) {
            frame(gain, false);
            n.loudSymbols(cells.data(), h2.data(), S, K, quiet, w);
            for (double x : w) moved += x > quiet;
        }
    }
    std::printf("  %s: %zu of 150 loud symbols told wrong by over 2 dB, %zu of 7850 others taken for loud, %zu of 3200 of a channel off by %.1f dB\n", name, off, false_loud, moved, 20.0 * std::log10(by));
    check(off <= 12 && false_loud == 0 && moved == 0, std::string(name) + ": loud symbols are found, and no other");
}

/// 62 carriers of 42 symbols, the first 20 of them 6 dB weaker and only there as
/// neighbors, noise `down` dB under the cells of the others, each carrier's gain
/// off by an error of `wrong` dB that swings from carrier to carrier, as between
/// pilots 8 apart. What is left of it once the cells have told it, and what is
/// made up where there is none, both in dB under the cells.
void gains(int side, double down, double wrong, double left_most, double made_most, const char* name) {
    ComplexBuf points;
    double p = 0.0;
    for (int i = 0; i < side; ++i)
        for (int q = 0; q < side; ++q) {
            const float a = static_cast<float>(2 * i - side + 1), b = static_cast<float>(2 * q - side + 1);
            points.push_back({a, b}); p += a * a + b * b;
        }
    const float scale = static_cast<float>(std::sqrt(static_cast<double>(points.size()) / p));
    for (ComplexSample& c : points) c *= scale;
    constexpr size_t K = 62, S = 42;
    std::vector<int> freq, data;
    for (size_t k = 0; k < K; ++k) { freq.push_back(static_cast<int>(k) - 31); data.push_back(static_cast<int>(k)); }
    CellNoise n;
    n.setCarriers(freq, data);
    n.setPoints(points);
    std::mt19937 rng(5);
    std::normal_distribution<double> g(0.0, std::sqrt(0.5));
    const double v = std::pow(10.0, -0.1 * down);
    double left = 0.0, made = 0.0;
    ComplexBuf cells(K * S);
    std::vector<float> h2(K * S);
    std::vector<std::complex<double>> got;
    constexpr int kFrames = 100;
    for (int f = 0; f < kFrames; ++f)
        for (const bool off : {true, false}) {
            const double turn = 0.37 * f;
            const auto gain = [&](size_t k) {
                return off ? 1.0 + std::sqrt(2.0) * std::pow(10.0, 0.05 * wrong) * std::sin(0.3927 * static_cast<double>(k) + turn) * std::polar(1.0, 0.1 * static_cast<double>(k) + turn)
                           : std::complex<double>(1.0, 0.0);
            };
            for (size_t s = 0; s < S; ++s)
                for (size_t k = 0; k < K; ++k) {
                    const double pw = k < 20 ? 0.25 : 1.0;   // a channel 6 dB weaker, and so much more noise
                    const std::complex<double> y = gain(k) * std::complex<double>(points[rng() % points.size()]) + std::sqrt(v / pw) * std::complex<double>(g(rng), g(rng));
                    cells[s * K + k] = ComplexSample(y); h2[s * K + k] = static_cast<float>(pw);
                }
            n.gains(cells.data(), h2.data(), S, K, v, got);
            double e = 0.0;
            for (size_t k = 20; k < K; ++k) e += std::norm(got[k] - gain(k)) / static_cast<double>(K - 20) / kFrames;
            (off ? left : made) += e;
        }
    left = 10.0 * std::log10(left); made = 10.0 * std::log10(made);
    std::printf("  %s: a gain error of %.0f dB, %.1f dB left; where there is none, %.1f dB made up\n", name, wrong, left, made);
    check(left < left_most, std::string(name) + ": the gains are read from the cells");
    check(made < made_most, std::string(name) + ": and none are made up");
}

int main() {
    exponential();
    gains(8, 20.0, -24.0, -34.0, -43.0, "64-QAM");
    gains(16, 26.0, -28.0, -37.0, -48.0, "256-QAM");
    gains(4, 14.0, -18.0, -28.0, -37.0, "16-QAM");
    gains(2, 3.0, -14.0, -16.5, -27.0, "QPSK");
    levels(2, 20.0, 0.2, 0.6, "QPSK");
    levels(4, 20.0, 0.2, 0.6, "16-QAM");
    levels(16, 30.0, 0.65, 2.0, "256-QAM");
    loud(2, 8.0, 1.25, "QPSK");
    loud(8, 22.0, 1.06, "64-QAM");
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
