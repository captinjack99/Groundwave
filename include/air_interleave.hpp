/**
 * @file air_interleave.hpp
 * @brief The two cell interleavers of the stream air interface and their
 *        de-interleavers: a block interleaver over whole codewords (dense
 *        broadcast modes and two-way bursts) and a convolutional interleaver
 *        over the continuous cell stream (robust broadcast modes).
 *
 * Cells in, cells out. No codeword contents, frames, or carriers are touched,
 * and no filler value is generated: where the transmitter's stream holds
 * filler, the classes only mark the position and the caller writes the value.
 *
 * Memory and allocation. Every object sizes its buffers when it is built or
 * configured; the per-cell and per-chunk calls never allocate. The block
 * stream holds two block buffers (cell and variance) and the distinct
 * permutations of a period; the convolutional objects hold one ring of
 * D_il + 1 cells (and, at the receiver, their variances).
 *
 * Block interleaver. A block of L_b cells passes the permutation
 *   perm = linkPermutation(L_b, airBlockSeed(interleaver_seed, L_b))
 * as out[t] = in[perm[t]] (codeword order to channel order); the inverse is
 * out[perm[t]] = in[t].
 *
 * Convolutional interleaver. The input cell at continuous stream position Q
 * goes to channel position Q + (Q mod B_c) P. A channel position is carried by
 * exactly one input, and the one-in, one-out stream means channel position X
 * is emitted as soon as input X has been fed. The receiver delays branch
 * j = Q mod B_c by (B_c - 1 - j) P cells, so input Q leaves the receiver when
 * channel position Q + D_il has arrived.
 */
#pragma once

#include "air_frame.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace gw {

// =========================================================================
// Block interleaver
// =========================================================================

/** The permutation of one block of `L_b` cells. */
class AirBlockPerm {
public:
    AirBlockPerm() = default;
    AirBlockPerm(uint32_t interleaver_seed, uint64_t L_b);

    uint64_t length() const { return perm_.size(); }
    uint32_t seed() const { return seed_; }
    /** perm[t]: the block-order cell that channel cell t holds. */
    const std::vector<uint32_t>& perm() const { return perm_; }

    /** out[t] = in[perm[t]] for t < length(). `in` and `out` do not overlap. */
    template <class T>
    void forward(const T* in, T* out) const {
        const size_t n = perm_.size();
        for (size_t t = 0; t < n; ++t) out[t] = in[perm_[t]];
    }
    /** out[perm[t]] = in[t]: the inverse of forward. */
    template <class T>
    void inverse(const T* in, T* out) const {
        const size_t n = perm_.size();
        for (size_t t = 0; t < n; ++t) out[perm_[t]] = in[t];
    }

private:
    uint32_t seed_ = 0;
    std::vector<uint32_t> perm_;
};

/** A cell with the noise variance that travels with it at the receiver. */
struct AirCellVar {
    ComplexSample value{};
    float         var = 0.0f;
};

/**
 * The blocks of one restart period, `block b` covering period cells
 * [b K_b C, min((b + 1) K_b C, N)), as a streaming object that repeats the
 * period without a reset. Used the same way at both ends: `push` takes cells
 * in order and `pull` returns the permuted block once it is complete.
 *
 * transmit: input is codeword order, output channel order (forward).
 * receive:  input is channel order, output codeword order (inverse).
 *
 * Latency is one block: the first output cell is available only when the
 * first block is whole.
 */
class AirBlockStream {
public:
    enum class Direction { Transmit, Receive };

    AirBlockStream() = default;
    /** `block_lengths` is airBlockLengths(N, K_b, C) of the period. Throws
     *  std::invalid_argument for an empty list or a zero length. */
    AirBlockStream(Direction dir, uint32_t interleaver_seed,
                   const std::vector<uint64_t>& block_lengths);

    /** Start again at the first cell of the first block of a period. Buffered
     *  cells are dropped. */
    void reset();

    /** Take up to `n` cells and, when `var` is not null, their variances (a
     *  null `var` stores zero variances). 
     *  Returns the number taken. It takes fewer than `n` only when a block
     *  just completed and the previous block has not been pulled in full;
     *  pull, then push the rest. */
    size_t push(const ComplexSample* cells, const float* var, size_t n);

    /** Cells ready to pull. */
    size_t ready() const { return out_len_ - out_pos_; }

    /** Copy up to `cap` ready cells (variances when `var` is not null).
     *  Returns the number copied. */
    size_t pull(ComplexSample* cells, float* var, size_t cap);

    /** Index of the block being collected, within the period. */
    size_t collectingBlock() const { return collect_block_; }
    /** Cells collected so far in that block. */
    uint64_t collected() const { return collect_len_; }
    size_t blocksPerPeriod() const { return lengths_.size(); }

private:
    Direction dir_ = Direction::Transmit;
    std::vector<uint64_t>     lengths_;
    std::vector<AirBlockPerm> perms_;       // one per distinct length
    std::vector<uint32_t>     perm_of_block_;
    std::vector<ComplexSample> in_cells_, out_cells_;
    std::vector<float>         in_var_, out_var_;
    size_t   collect_block_ = 0;
    uint64_t collect_len_ = 0;
    size_t   out_len_ = 0, out_pos_ = 0;
};

// =========================================================================
// Convolutional interleaver, transmit side
// =========================================================================

/**
 * Streaming transmit side. Feed input cells in order, in chunks of any size;
 * each call returns the same number of channel cells, in channel order, from
 * channel position Q_s (the stream position at which the transmitter
 * started). A channel cell whose input lies below Q_s is start-up filler. A
 * caller may also mark input cells as filler (the D_il flush cells before a
 * parameter change): the mark follows the cell to its channel position.
 *
 * Filler cells come out with value 0 and `filler[i] = 1`; the caller writes the
 * filler value there.
 */
class AirConvInterleaver {
public:
    AirConvInterleaver() = default;
    /** Sizes the ring: (B_c - 1) P + 1 cells. Throws std::invalid_argument
     *  for B_c < 2, P = 0, or P not a multiple of B_c. */
    AirConvInterleaver(uint64_t B_c, uint64_t P);

    /** Same parameters, new start (no allocation). The next input fed is
     *  stream position Q_s. */
    void start(uint64_t Q_s);

    uint64_t B_c() const { return B_c_; }
    uint64_t P() const { return P_; }
    uint64_t delayCells() const { return (B_c_ - 1) * P_; }
    /** Stream position of the next input (and the next channel position). */
    uint64_t nextPosition() const { return next_; }
    uint64_t startPosition() const { return Q_s_; }

    /** Feed `n` input cells. `in_filler` (may be null) marks inputs that are
     *  filler. Writes `n` channel cells to `out` and, when `out_filler` is not
     *  null, their filler marks (1 filler, 0 real). */
    void push(const ComplexSample* in, const uint8_t* in_filler, size_t n,
              ComplexSample* out, uint8_t* out_filler);

    /** Feed `n` filler inputs (the flush before a parameter change is
     *  delayCells() of them). The outputs are written as in push. */
    void pushFiller(size_t n, ComplexSample* out, uint8_t* out_filler);

private:
    uint64_t B_c_ = 0, P_ = 0, R_ = 0;
    uint64_t Q_s_ = 0, next_ = 0;
    std::vector<ComplexSample> ring_;
    std::vector<uint8_t>       ring_filler_;
};

// =========================================================================
// Convolutional interleaver, receive side
// =========================================================================

/** One input cell released by the de-interleaver. */
struct AirConvCell {
    ComplexSample value{};
    float         var = 0.0f;       ///< infinity for a missing cell
    uint64_t      input = 0;        ///< stream position Q of the input cell
    uint64_t      arrival = 0;      ///< channel position it arrived at; the arrival
                                    ///< symbol is arrival / D
    bool          missing = false;  ///< its channel cell came before the receiver's first
};

/**
 * Streaming receive side. Take channel cells (value and variance) in order
 * from channel position X0; release input cells in order, one input per
 * channel cell once the delay is full. Input Q is released when channel
 * position Q + D_il has arrived; it is read from the channel cell
 * Q + (Q mod B_c) P, so a released cell is tagged with the position it arrived
 * at. An input whose channel cell came before X0 is reported with
 * `missing` set, value 0, and an infinite variance, not invented.
 *
 * Releases start at stream position `first_input`: the first input the
 * caller wants. At a stream start (a transmitter that started at Q_s, and the
 * receiver from its first channel cell) both are Q_s. A receiver that joins
 * mid-stream at X0 passes first_input = X0 - D_il to see the inputs that are
 * partly missing, or X0 to see only whole ones (the first D_il channel cells
 * then release nothing).
 */
class AirConvDeinterleaver {
public:
    AirConvDeinterleaver() = default;
    /** Sizes the ring. Same validity rule as AirConvInterleaver. */
    AirConvDeinterleaver(uint64_t B_c, uint64_t P);

    /** The first channel cell fed next is at channel position X0. A
     *  first_input below X0 - D_il is raised to it (nothing earlier can have
     *  arrived). No allocation. */
    void start(uint64_t X0, uint64_t first_input);

    uint64_t B_c() const { return B_c_; }
    uint64_t P() const { return P_; }
    uint64_t delayCells() const { return (B_c_ - 1) * P_; }
    /** Channel position of the next cell to feed. */
    uint64_t nextPosition() const { return next_; }
    /** Stream position of the next input to be released. */
    uint64_t nextInput() const {
        const uint64_t n = next_ >= delayCells() ? next_ - delayCells() : 0;
        return n > first_ ? n : first_;
    }

    /** Feed `n` channel cells; writes the released inputs to `out` (at most
     *  `n`, so `out` holds `n`) and returns how many. */
    size_t push(const ComplexSample* cells, const float* var, size_t n, AirConvCell* out);

private:
    uint64_t B_c_ = 0, P_ = 0, R_ = 0;
    uint64_t X0_ = 0, first_ = 0, next_ = 0;
    std::vector<ComplexSample> ring_;
    std::vector<float>         ring_var_;
};

} // namespace gw
