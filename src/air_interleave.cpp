/**
 * @file air_interleave.cpp
 * @brief Block and convolutional cell interleavers of the stream air
 *        interface (air_interleave.hpp).
 */
#include "air_interleave.hpp"

#include "link_modes.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace gw {

// =========================================================================
// Block interleaver
// =========================================================================

AirBlockPerm::AirBlockPerm(uint32_t interleaver_seed, uint64_t L_b)
    : seed_(airBlockSeed(interleaver_seed, L_b)),
      perm_(linkPermutation(static_cast<size_t>(L_b), seed_)) {}

AirBlockStream::AirBlockStream(Direction dir, uint32_t interleaver_seed,
                               const std::vector<uint64_t>& block_lengths)
    : dir_(dir), lengths_(block_lengths) {
    if (lengths_.empty()) throw std::invalid_argument("AirBlockStream: no blocks");
    uint64_t longest = 0;
    perm_of_block_.reserve(lengths_.size());
    std::vector<uint64_t> distinct;
    for (uint64_t L : lengths_) {
        if (L == 0) throw std::invalid_argument("AirBlockStream: empty block");
        longest = std::max(longest, L);
        size_t at = 0;
        while (at < distinct.size() && distinct[at] != L) ++at;
        if (at == distinct.size()) {
            distinct.push_back(L);
            perms_.emplace_back(interleaver_seed, L);
        }
        perm_of_block_.push_back(static_cast<uint32_t>(at));
    }
    in_cells_.assign(static_cast<size_t>(longest), ComplexSample{});
    out_cells_.assign(static_cast<size_t>(longest), ComplexSample{});
    in_var_.assign(static_cast<size_t>(longest), 0.0f);
    out_var_.assign(static_cast<size_t>(longest), 0.0f);
}

void AirBlockStream::reset() {
    collect_block_ = 0;
    collect_len_ = 0;
    out_len_ = 0;
    out_pos_ = 0;
}

size_t AirBlockStream::push(const ComplexSample* cells, const float* var, size_t n) {
    if (lengths_.empty()) return 0;
    size_t taken = 0;
    while (taken < n) {
        const uint64_t space = lengths_[collect_block_] - collect_len_;
        uint64_t take = std::min<uint64_t>(n - taken, space);
        // The last cell of a block completes it, which needs the output buffer
        // free: hold that cell back until the previous block has been pulled.
        if (take == space && ready() > 0) take = space - 1;
        if (take == 0) break;
        const size_t at = static_cast<size_t>(collect_len_);
        std::copy(cells + taken, cells + taken + take, in_cells_.begin() + at);
        if (var) std::copy(var + taken, var + taken + take, in_var_.begin() + at);
        else std::fill(in_var_.begin() + at, in_var_.begin() + at + static_cast<size_t>(take), 0.0f);
        collect_len_ += take;
        taken += static_cast<size_t>(take);
        if (collect_len_ == lengths_[collect_block_]) {
            const AirBlockPerm& pm = perms_[perm_of_block_[collect_block_]];
            const size_t L = static_cast<size_t>(collect_len_);
            if (dir_ == Direction::Transmit) {
                pm.forward(in_cells_.data(), out_cells_.data());
                pm.forward(in_var_.data(), out_var_.data());
            } else {
                pm.inverse(in_cells_.data(), out_cells_.data());
                pm.inverse(in_var_.data(), out_var_.data());
            }
            out_len_ = L;
            out_pos_ = 0;
            collect_len_ = 0;
            collect_block_ = (collect_block_ + 1) % lengths_.size();
        }
    }
    return taken;
}

size_t AirBlockStream::pull(ComplexSample* cells, float* var, size_t cap) {
    const size_t k = std::min(cap, ready());
    std::copy(out_cells_.begin() + out_pos_, out_cells_.begin() + out_pos_ + k, cells);
    if (var) std::copy(out_var_.begin() + out_pos_, out_var_.begin() + out_pos_ + k, var);
    out_pos_ += k;
    return k;
}

// =========================================================================
// Convolutional interleaver
// =========================================================================

namespace {

void checkConv(uint64_t B_c, uint64_t P) {
    if (B_c < 2 || P == 0 || P % B_c != 0)
        throw std::invalid_argument("convolutional interleaver: need B_c >= 2 and P a multiple of B_c");
}

}  // namespace

AirConvInterleaver::AirConvInterleaver(uint64_t B_c, uint64_t P) : B_c_(B_c), P_(P) {
    checkConv(B_c, P);
    R_ = (B_c_ - 1) * P_ + 1;
    ring_.assign(static_cast<size_t>(R_), ComplexSample{});
    ring_filler_.assign(static_cast<size_t>(R_), 0);
}

void AirConvInterleaver::start(uint64_t Q_s) {
    Q_s_ = Q_s;
    next_ = Q_s;
}

void AirConvInterleaver::push(const ComplexSample* in, const uint8_t* in_filler, size_t n,
                              ComplexSample* out, uint8_t* out_filler) {
    for (size_t i = 0; i < n; ++i) {
        const uint64_t X = next_++;
        const size_t slot = static_cast<size_t>(X % R_);
        ring_[slot] = in ? in[i] : ComplexSample{};
        ring_filler_[slot] = in_filler ? (in_filler[i] ? 1 : 0) : 0;
        // Channel position X carries input X - j P, j = X mod B_c.
        const uint64_t back = (X % B_c_) * P_;
        uint8_t filler = 0;
        ComplexSample v{};
        if (back > X || X - back < Q_s_) {
            filler = 1;
        } else {
            const size_t s2 = static_cast<size_t>((X - back) % R_);
            filler = ring_filler_[s2];
            if (!filler) v = ring_[s2];
        }
        out[i] = v;
        if (out_filler) out_filler[i] = filler;
    }
}

void AirConvInterleaver::pushFiller(size_t n, ComplexSample* out, uint8_t* out_filler) {
    for (size_t i = 0; i < n; ++i) {
        const uint8_t one = 1;
        const ComplexSample zero{};
        push(&zero, &one, 1, out + i, out_filler ? out_filler + i : nullptr);
    }
}

AirConvDeinterleaver::AirConvDeinterleaver(uint64_t B_c, uint64_t P) : B_c_(B_c), P_(P) {
    checkConv(B_c, P);
    R_ = (B_c_ - 1) * P_ + 1;
    ring_.assign(static_cast<size_t>(R_), ComplexSample{});
    ring_var_.assign(static_cast<size_t>(R_), 0.0f);
}

void AirConvDeinterleaver::start(uint64_t X0, uint64_t first_input) {
    X0_ = X0;
    next_ = X0;
    first_ = first_input;
}

size_t AirConvDeinterleaver::push(const ComplexSample* cells, const float* var, size_t n,
                                  AirConvCell* out) {
    const uint64_t D_il = (B_c_ - 1) * P_;
    size_t released = 0;
    for (size_t i = 0; i < n; ++i) {
        const uint64_t X = next_++;
        const size_t slot = static_cast<size_t>(X % R_);
        ring_[slot] = cells[i];
        ring_var_[slot] = var[i];
        if (X < D_il) continue;
        const uint64_t Q = X - D_il;
        if (Q < first_) continue;
        const uint64_t XQ = Q + (Q % B_c_) * P_;
        AirConvCell& o = out[released++];
        o.input = Q;
        o.arrival = XQ;
        if (XQ < X0_) {
            o.value = ComplexSample{};
            o.var = std::numeric_limits<float>::infinity();
            o.missing = true;
        } else {
            const size_t s2 = static_cast<size_t>(XQ % R_);
            o.value = ring_[s2];
            o.var = ring_var_[s2];
            o.missing = false;
        }
    }
    return released;
}

} // namespace gw
