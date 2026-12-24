/**
 * @file layer_cells.cpp
 * @brief Joining and splitting the cells of a layered mode (layer_cells.hpp).
 */
#include "layer_cells.hpp"

#include <cmath>

namespace gw {

LayerLevels layerLevels(int alpha) {
    const float rho = static_cast<float>(alpha) + 1.f;
    const float unit = 1.f / std::sqrt(2.f * (rho * rho + 1.f));
    return {(rho + 1.f) * unit, (rho - 1.f) * unit};
}

ComplexBuf layerConstellation(int alpha) {
    const LayerLevels a = layerLevels(alpha);
    const float axis[4] = {a.outer, a.inner, -a.outer, -a.inner};
    ComplexBuf pts;
    pts.reserve(16);
    for (float re : axis)
        for (float im : axis) pts.emplace_back(re, im);
    return pts;
}

void layerJoin(const ComplexSample* h, const ComplexSample* l, int alpha, ComplexSample* out, size_t n) {
    const LayerLevels a = layerLevels(alpha);
    // A complex array is an array of its parts, real and imaginary in turn.
    const float* hf = reinterpret_cast<const float*>(h);
    const float* lf = reinterpret_cast<const float*>(l);
    float* of = reinterpret_cast<float*>(out);
    for (size_t k = 0; k < 2 * n; ++k) {
        const float level = lf[k] < 0.f ? a.inner : a.outer;
        of[k] = hf[k] < 0.f ? -level : level;
    }
}

void layerSplit(const ComplexSample* y, int alpha, ComplexSample* hp, ComplexSample* lp, size_t n) {
    const LayerLevels a = layerLevels(alpha);
    // With v the noise variance and d the difference of the two smallest
    // squared distances, the ratio is d / v and the QPSK cell that has it is
    // d / (2 sqrt 2), whatever v is.
    const float scale = 1.f / (2.f * std::sqrt(2.f));
    const float inner4 = 4.f * a.inner * scale;
    const float gap2 = 2.f * (a.outer - a.inner) * scale;
    const float mid = 0.5f * (a.outer + a.inner);
    const float* yf = reinterpret_cast<const float*>(y);
    float* hf = reinterpret_cast<float*>(hp);
    float* lf = reinterpret_cast<float*>(lp);
    for (size_t k = 0; k < 2 * n; ++k) {
        const float v = yf[k];
        const float m = v < 0.f ? -v : v;
        const float past = m - mid;
        const float h = inner4 * m + gap2 * (past > 0.f ? past : 0.f);
        hf[k] = v < 0.f ? -h : h;
        lf[k] = gap2 * past;
    }
}

} // namespace gw
