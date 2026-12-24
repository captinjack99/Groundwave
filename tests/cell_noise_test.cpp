// The noise of every carrier read from the data cells (CellNoise): known levels
// found again, and the arithmetic of four floats at a time. Built twice, with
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
/// channel 6 dB weaker on 100. After 40 frames of 5 symbols the figure stands
/// within 1 dB on all but the carriers at the two edges.
void levels(int side, double down, const char* name) {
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
    check(std::sqrt(sum / K) < 0.5, std::string(name) + ": the level is right to half a decibel");
    check(off <= 4, std::string(name) + ": and on nearly every carrier to one");
}

}  // namespace

int main() {
    exponential();
    levels(2, 20.0, "QPSK");
    levels(4, 20.0, "16-QAM");
    levels(16, 30.0, "256-QAM");
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
