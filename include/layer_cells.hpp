/**
 * @file layer_cells.hpp
 * @brief The cells of a layered mode: a strong and a weak QPSK cell joined into
 *        one of 16 points, and a received cell split into two QPSK cells.
 *
 * With h the strong cell and l the weak cell of one position, and
 * rho = alpha + 1, each axis of the sent cell is
 *
 *     x = sgn(h) (rho + sgn(l)) / sqrt(2 (rho^2 + 1))
 *
 * so a weak bit 0 takes the outer level and a 1 the inner one, and at alpha = 1
 * the points are those of the 16-QAM map. The split is max-log over the four
 * levels of an axis: each layer gets a QPSK cell whose log likelihood ratios,
 * with the received cell's noise variance, are those of its bits.
 */
#pragma once

#include "types.hpp"

#include <cstddef>

namespace gw {

/** The outer and inner level of one axis at ratio `alpha` (1 or 2). */
struct LayerLevels { float outer = 0.f, inner = 0.f; };
LayerLevels layerLevels(int alpha);

/** The 16 points at ratio `alpha`, mean power 1. */
ComplexBuf layerConstellation(int alpha);

/** Join `n` strong cells `h` and weak cells `l` into `out`. `out` may be `h`
 *  or `l`. */
void layerJoin(const ComplexSample* h, const ComplexSample* l, int alpha, ComplexSample* out, size_t n);

/** Split `n` received cells `y` into the cells of the two layers. Both take the
 *  noise variance of `y`, which the caller hands to each as it is, so an erased
 *  cell stays erased in both. */
void layerSplit(const ComplexSample* y, int alpha, ComplexSample* hp, ComplexSample* lp, size_t n);

} // namespace gw
