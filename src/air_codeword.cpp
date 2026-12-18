#include "air_codeword.hpp"

#include <algorithm>
#include <cstring>

namespace gw {

namespace {

constexpr size_t kAirBpIterations = 25;   // belief-propagation iterations, as the frame codec

inline unsigned getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1u;
}
inline void setBit(uint8_t* d, size_t i, unsigned v) {
    const uint8_t m = static_cast<uint8_t>(1u << (7 - (i & 7)));
    if (v) d[i >> 3] |= m; else d[i >> 3] &= static_cast<uint8_t>(~m);
}

// Block bit b of the information vector: the first p0 bits stay, the Delta
// known zeros come next, then the rest of the block.
inline size_t infoPosition(size_t b, size_t p0, size_t delta) {
    return b < p0 ? b : b + delta;
}

} // namespace

AirCodewordCodec::AirCodewordCodec(uint8_t mode, uint32_t interleaver_seed)
    : mode_(mode), seed_(interleaver_seed) {
    info_ = airModeInfo(mode);
    if (!info_.defined) return;
    const LinkMode* m = linkMode(mode);
    if (!m) return;
    lm_ = *m;
    n_ = static_cast<size_t>(info_.n_tx);
    k_ = static_cast<size_t>(info_.k);
    p0_ = static_cast<size_t>(info_.p0);
    bps_ = static_cast<size_t>(info_.bps);
    info_bytes_ = (k_ + 7) / 8;
    n_bytes_ = (n_ + 7) / 8;
    enc_ = std::make_unique<LDPCEncoder>(lm_.rate, lm_.block, lm_.construction);
    dec_ = std::make_unique<LDPCDecoder>(lm_.rate, lm_.block, kAirBpIterations, lm_.construction);
    if (enc_->codewordBits() != n_ || enc_->infoBits() != k_) { enc_.reset(); dec_.reset(); return; }
    mapper_ = std::make_unique<SymbolMapper>(lm_.mod);
    const AirCwShape full = shape(0);
    if (!full.ok || !tablesFor(full)) return;

    const size_t cells = static_cast<size_t>(full.cells);
    block_.reserve(info_bytes_ + 1);
    info_buf_.reserve(info_bytes_ + 1);
    cw_.reserve(n_bytes_ + 1);
    pbits_.reserve(n_bytes_ + 1);
    rep_bits_.reserve(cells * bps_ / 8 + 2);
    payload_.reserve(info_bytes_ + 1);
    word_cells_.reserve(static_cast<size_t>(info_.U));
    rep_cells_buf_.reserve(cells);
    dem_cells_.reserve(cells);
    dem_nv_.reserve(cells);
    llrs_.reserve(cells * bps_ + bps_);
    rep_llrs_.reserve(cells * bps_ + bps_);
    acc_.reserve(n_);
    llr_tx_.reserve(n_);
    ok_ = true;
}

AirCodewordCodec::~AirCodewordCodec() = default;

AirCwShape AirCodewordCodec::shape(uint64_t delta) const {
    AirCwShape s;
    if (!info_.defined) { s.reason = "mode is not defined in the mode table"; return s; }
    if (delta % 8 != 0) { s.reason = "the bits removed are not a whole number of bytes"; return s; }
    if (delta > info_.k - info_.p0) { s.reason = "more bits removed than the word has information bits"; return s; }
    s.Delta = delta;
    s.n_t = info_.n_tx - delta;
    s.k_t = info_.k - info_.p0 - delta;
    s.U = (s.n_t + info_.bps - 1) / info_.bps;
    s.cells = s.U * info_.r;
    const size_t blk = static_cast<size_t>(info_.k / 8 - delta / 8);
    const RSOuterPlan rs = planRSOuter(blk, lm_.rs_outer);
    if (info_.rs_outer && !rs.active()) { s.reason = "outer code does not fit the shortened block"; return s; }
    s.container_bytes = rs.data_bytes;
    if (s.container_bytes <= kLinkContainerOverhead) { s.reason = "container has no room for data"; return s; }
    s.payload_bytes = s.container_bytes - kLinkContainerOverhead;
    s.ok = true;
    return s;
}

AirCwShape AirCodewordCodec::shapeOfTail(const AirPeriod& period) const {
    if (period.tail != AirTail::Shortened) return shape(0);
    AirCwShape s = shape(period.Delta);
    if (!s.ok) return s;
    if (s.n_t != period.n_sh || s.cells != period.C_sh || s.payload_bytes != period.B_sh) {
        s.ok = false;
        s.reason = "the period's shortened word disagrees with the codec's shape";
    }
    return s;
}

const AirCodewordCodec::Tables* AirCodewordCodec::tablesFor(const AirCwShape& shape) {
    if (!shape.ok) return nullptr;
    auto it = tables_.find(shape.Delta);
    if (it != tables_.end()) return &it->second;
    Tables t;
    if (shape.Delta == 0) {
        t.perm = linkModeBitPermutation(mode_, seed_);
    } else {
        t.perm = linkPermutation(static_cast<size_t>(shape.n_t),
                                 mix32(seed_, static_cast<uint32_t>(shape.n_t), kAirBitPermTag));
    }
    if (t.perm.size() != shape.n_t) return nullptr;
    t.block_bytes = static_cast<size_t>(info_.k / 8 - shape.Delta / 8);
    t.rs = planRSOuter(t.block_bytes, lm_.rs_outer);
    return &tables_.emplace(shape.Delta, std::move(t)).first->second;
}

bool AirCodewordCodec::prepare(const AirCwShape& shape) {
    return ok_ && tablesFor(shape) != nullptr;
}

bool AirCodewordCodec::encode(const AirCwShape& shape, const uint8_t* container, uint8_t f_r,
                              uint16_t w, ComplexSample* cells, ComplexSample* rep_cells,
                              size_t rep_count) {
    if (!ok_ || !shape.ok || !container || !cells || (rep_count > 0 && !rep_cells)) return false;
    const Tables* t = tablesFor(shape);
    if (!t) return false;
    const size_t cont = static_cast<size_t>(shape.container_bytes);
    const size_t delta = static_cast<size_t>(shape.Delta);
    const size_t n_t = static_cast<size_t>(shape.n_t);
    const size_t k_t = static_cast<size_t>(shape.k_t);
    const size_t blk = t->block_bytes;

    // Container, scrambled, then the outer code.
    block_.assign(std::max(t->rs.block_bytes, blk) + 1, static_cast<uint8_t>(0));
    std::memcpy(block_.data(), container, cont);
    linkScramble(block_.data(), cont, f_r, w);
    if (!rsOuterEncode(rs_, t->rs, block_.data())) return false;

    // Information vector: the first p0 bits, Delta zero bits, the rest of the
    // block, the spare zero bits.
    info_buf_.assign(info_bytes_ + 1, static_cast<uint8_t>(0));
    if (delta == 0) {
        std::memcpy(info_buf_.data(), block_.data(), blk);
    } else if (p0_ % 8 == 0) {
        std::memcpy(info_buf_.data(), block_.data(), p0_ / 8);
        std::memcpy(info_buf_.data() + (p0_ + delta) / 8, block_.data() + p0_ / 8, blk - p0_ / 8);
    } else {
        for (size_t b = 0; b < blk * 8; ++b)
            setBit(info_buf_.data(), infoPosition(b, p0_, delta), getBit(block_.data(), b));
    }
    cw_.assign(n_bytes_ + 1, static_cast<uint8_t>(0));
    if (!enc_->encode(info_buf_.data(), cw_.data())) return false;

    // Sent bit i = word bit perm[i] = transmitted bit delta + perm[i].
    pbits_.assign((n_t + 7) / 8 + 1, static_cast<uint8_t>(0));
    for (size_t i = 0; i < n_t; ++i)
        setBit(pbits_.data(), i, getBit(cw_.data(), delta + t->perm[i]));
    mapper_->mapBytes(pbits_.data(), n_t, word_cells_);
    const size_t U = static_cast<size_t>(shape.U);
    for (size_t r = 0; r < info_.r; ++r)
        std::copy(word_cells_.begin(), word_cells_.begin() + static_cast<std::ptrdiff_t>(U),
                  cells + r * U);

    // Repetition: e[i] = t[(k_t + i) mod n_t], in codeword order.
    if (rep_count > 0) {
        const size_t nb = rep_count * bps_;
        rep_bits_.assign((nb + 7) / 8 + 1, static_cast<uint8_t>(0));
        for (size_t i = 0; i < nb; ++i)
            setBit(rep_bits_.data(), i, getBit(cw_.data(), delta + (k_t + i) % n_t));
        mapper_->mapBytes(rep_bits_.data(), nb, rep_cells_buf_);
        std::copy(rep_cells_buf_.begin(),
                  rep_cells_buf_.begin() + static_cast<std::ptrdiff_t>(rep_count), rep_cells);
    }
    return true;
}

AirCwDecodeResult AirCodewordCodec::decode(const AirCwShape& shape, const ComplexSample* cells,
                                           const float* noise_var, const ComplexSample* rep_cells,
                                           const float* rep_noise_var, size_t rep_count,
                                           uint8_t f_r, uint16_t w, uint8_t* container_out) {
    AirCwDecodeResult res;
    if (!ok_ || !shape.ok || !cells || !noise_var || !container_out ||
        (rep_count > 0 && (!rep_cells || !rep_noise_var)))
        return res;
    const Tables* t = tablesFor(shape);
    if (!t) return res;
    const size_t cont = static_cast<size_t>(shape.container_bytes);
    const size_t delta = static_cast<size_t>(shape.Delta);
    const size_t n_t = static_cast<size_t>(shape.n_t);
    const size_t k_t = static_cast<size_t>(shape.k_t);
    const size_t U = static_cast<size_t>(shape.U);
    const size_t cpw = static_cast<size_t>(shape.cells);
    const size_t blk = t->block_bytes;

    // The word's cells, sanitized, demapped; the copies added.
    dem_cells_.resize(cpw);
    dem_nv_.resize(cpw);
    for (size_t i = 0; i < cpw; ++i) {
        ComplexSample y = cells[i];
        float nv = noise_var[i];
        linkSanitizeCell(y, nv);
        dem_cells_[i] = y;
        dem_nv_[i] = nv;
    }
    if (use_pwl_) mapper_->demapSoftPWL(dem_cells_, dem_nv_, llrs_);
    else          mapper_->demapSoft(dem_cells_, dem_nv_, llrs_);
    const size_t stride = U * bps_;
    acc_.resize(n_t);
    for (size_t j = 0; j < n_t; ++j) {
        float s = 0.f;
        for (size_t rp = 0; rp < info_.r; ++rp) s += llrs_[rp * stride + j];
        acc_[j] = s;
    }

    // Back to codeword order; the dropped bits are known zeros.
    llr_tx_.assign(n_, 0.f);
    for (size_t i = 0; i < n_t; ++i) llr_tx_[delta + t->perm[i]] = acc_[i];

    // The repetition cells add to the bits they repeat.
    if (rep_count > 0) {
        dem_cells_.resize(rep_count);
        dem_nv_.resize(rep_count);
        for (size_t i = 0; i < rep_count; ++i) {
            ComplexSample y = rep_cells[i];
            float nv = rep_noise_var[i];
            linkSanitizeCell(y, nv);
            dem_cells_[i] = y;
            dem_nv_[i] = nv;
        }
        if (use_pwl_) mapper_->demapSoftPWL(dem_cells_, dem_nv_, rep_llrs_);
        else          mapper_->demapSoft(dem_cells_, dem_nv_, rep_llrs_);
        const size_t nb = rep_count * bps_;
        for (size_t i = 0; i < nb; ++i) llr_tx_[delta + (k_t + i) % n_t] += rep_llrs_[i];
    }
    for (size_t j = 0; j < delta; ++j) llr_tx_[j] = LDPCDecoder::kKnownBitLLR;

    payload_.assign(info_bytes_ + 1, static_cast<uint8_t>(0));
    const LDPCDecodeResult dr = dec_->decodePayload(llr_tx_.data(), payload_.data());
    res.converged = dr.converged;
    res.unsatisfied_checks = dr.unsatisfied_checks;
    res.iterations = dr.iterations;
    res.avg_magnitude = dr.avg_magnitude;

    // The block out of the information bits, then the outer code.
    block_.assign(std::max(t->rs.block_bytes, blk) + 1, static_cast<uint8_t>(0));
    if (delta == 0) {
        std::memcpy(block_.data(), payload_.data(), blk);
    } else if (p0_ % 8 == 0) {
        std::memcpy(block_.data(), payload_.data(), p0_ / 8);
        std::memcpy(block_.data() + p0_ / 8, payload_.data() + (p0_ + delta) / 8, blk - p0_ / 8);
    } else {
        for (size_t b = 0; b < blk * 8; ++b)
            setBit(block_.data(), b, getBit(payload_.data(), infoPosition(b, p0_, delta)));
    }
    res.outer_ok = true;
    if (t->rs.active()) {
        const int rc = rsOuterDecode(rs_, t->rs, block_.data());
        res.outer_ok = rc >= 0;
        res.rs_corrected = std::max(rc, 0);
    }
    std::memcpy(container_out, block_.data(), cont);
    linkScramble(container_out, cont, f_r, w);
    return res;
}

void airFillerCells(uint8_t f, uint64_t first, size_t count, ComplexBuf& out) {
    linkFillerCells(f, static_cast<size_t>(first), count, out);
}

ComplexSample airFillerCell(uint8_t f, uint64_t cell_number) {
    ComplexBuf one;
    linkFillerCells(f, static_cast<size_t>(cell_number), 1, one);
    return one.empty() ? ComplexSample(0.f, 0.f) : one[0];
}

} // namespace gw
