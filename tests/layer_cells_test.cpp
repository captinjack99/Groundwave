// The cells of a layered mode: the levels, the 16 points, and the split.
#include "layer_cells.hpp"
#include "link_modes.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

using namespace gw;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { std::printf("FAIL: %s\n", what); ++failures; }
}

ComplexSample qpsk(SymbolMapper& m, unsigned bits) {
    const uint8_t byte = static_cast<uint8_t>(bits << 6);
    ComplexBuf out;
    m.mapBytes(&byte, 2, out);
    return out[0];
}

void testMap() {
    SymbolMapper q(Modulation::QPSK), q16(Modulation::QAM16);
    const double want[2][2] = {{0.948683, 0.316228}, {0.894427, 0.447214}};
    for (int alpha = 1; alpha <= 2; ++alpha) {
        const LayerLevels a = layerLevels(alpha);
        check(std::fabs(a.outer - want[alpha - 1][0]) < 1e-6 && std::fabs(a.inner - want[alpha - 1][1]) < 1e-6,
              "the two levels of an axis");
        double power = 0.0;
        for (unsigned h = 0; h < 4; ++h)
            for (unsigned l = 0; l < 4; ++l) {
                const ComplexSample hc = qpsk(q, h), lc = qpsk(q, l);
                ComplexSample x;
                layerJoin(&hc, &lc, alpha, &x, 1);
                power += std::norm(x) / 16.0;
                const float re = ((h >> 1) ? -1.f : 1.f) * ((l >> 1) ? a.inner : a.outer);
                const float im = ((h & 1) ? -1.f : 1.f) * ((l & 1) ? a.inner : a.outer);
                check(std::abs(x - ComplexSample(re, im)) < 1e-6f, "a 0 is positive (strong) and outer (weak)");
                if (alpha == 1) {
                    // Cell bit order: real (strong 0, weak 0), imaginary (strong 1, weak 1).
                    const unsigned bits = ((h >> 1) << 3) | ((l >> 1) << 2) | ((h & 1) << 1) | (l & 1);
                    const uint8_t byte = static_cast<uint8_t>(bits << 4);
                    ComplexBuf ref;
                    q16.mapBytes(&byte, 4, ref);
                    check(std::abs(x - ref[0]) < 1e-6f, "at alpha 1 the cell is the 16-QAM map's");
                }
            }
        check(std::fabs(power - 1.0) < 1e-6, "mean power 1");
        const ComplexBuf pts = layerConstellation(alpha);
        double p = 0.0;
        for (const auto& z : pts) p += std::norm(z) / 16.0;
        check(pts.size() == 16 && std::fabs(p - 1.0) < 1e-6, "the constellation: 16 points, mean power 1");
    }
}

// Max-log ratio of one axis straight from the four levels.
double direct(double y, double v, const LayerLevels& a, bool weak) {
    double d[2] = {1e30, 1e30};
    for (int h = 0; h < 2; ++h)
        for (int l = 0; l < 2; ++l) {
            const double x = (h ? -1.0 : 1.0) * (l ? a.inner : a.outer);
            double& best = d[weak ? l : h];
            best = std::min(best, (y - x) * (y - x));
        }
    return (d[1] - d[0]) / v;
}

void testSplit() {
    std::mt19937 rng(5);
    std::uniform_real_distribution<float> u(-2.f, 2.f), uv(0.01f, 3.f);
    const size_t n = 4000;
    ComplexBuf y(n), h(n), l(n);
    for (int alpha = 1; alpha <= 2; ++alpha) {
        const LayerLevels a = layerLevels(alpha);
        for (auto& z : y) z = ComplexSample(u(rng), u(rng));
        layerSplit(y.data(), alpha, h.data(), l.data(), n);
        double worst = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double v = uv(rng);
            const double got[4] = {2.0 * std::sqrt(2.0) * h[i].real() / v, 2.0 * std::sqrt(2.0) * h[i].imag() / v,
                                   2.0 * std::sqrt(2.0) * l[i].real() / v, 2.0 * std::sqrt(2.0) * l[i].imag() / v};
            const double ref[4] = {direct(y[i].real(), v, a, false), direct(y[i].imag(), v, a, false),
                                   direct(y[i].real(), v, a, true), direct(y[i].imag(), v, a, true)};
            for (int k = 0; k < 4; ++k)
                worst = std::max(worst, std::fabs(got[k] - ref[k]) / std::max(std::fabs(ref[k]), 1.0));
        }
        check(worst < 1e-4, "the virtual cells hold the direct max-log ratios");
    }
    // An erased cell: its variance goes to both layers, so both sanitize it away.
    ComplexSample e(std::numeric_limits<float>::quiet_NaN(), 0.5f), eh, el;
    layerSplit(&e, 2, &eh, &el, 1);
    for (ComplexSample z : {eh, el}) {
        float nv = std::numeric_limits<float>::infinity();
        linkSanitizeCell(z, nv);
        check(z == ComplexSample(0.f, 0.f) && nv >= 1e6f, "an erased cell is erased in both layers");
    }
}

void measure() {
    const size_t n = 4096;
    const int rounds = 20000;
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> u(-1.f, 1.f);
    ComplexBuf y(n), h(n), l(n);
    for (auto& z : y) z = ComplexSample(u(rng), u(rng));
    using clock = std::chrono::steady_clock;
    volatile float keep = 0.f;
    auto t0 = clock::now();
    for (int r = 0; r < rounds; ++r) {
        layerSplit(y.data(), 2, h.data(), l.data(), n);
        keep = keep + h[static_cast<size_t>(r) % n].real();
    }
    auto t1 = clock::now();
    for (int r = 0; r < rounds; ++r) {
        layerJoin(h.data(), l.data(), 2, y.data(), n);
        keep = keep + y[static_cast<size_t>(r) % n].real();
    }
    auto t2 = clock::now();
    const double cells = static_cast<double>(n) * rounds;
    std::printf("split %.3f ns a cell, join %.3f ns a cell\n",
                std::chrono::duration<double, std::nano>(t1 - t0).count() / cells,
                std::chrono::duration<double, std::nano>(t2 - t1).count() / cells);
}

} // namespace

int main() {
    testMap();
    testSplit();
    measure();
    std::printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
