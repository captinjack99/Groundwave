/**
 * @file air_stream.cpp
 * @brief The broadcast stream encoder and decoder (air_stream.hpp).
 */
#include "air_stream.hpp"

#include "layer_cells.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace gw {

namespace {

constexpr uint32_t kRecvRing = 128;   ///< frames whose arrival the decoder remembers

uint64_t ceilDiv(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

/** A codeword or filler index of one layer. */
uint16_t layerIndex(uint8_t layer, uint64_t index) {
    return static_cast<uint16_t>(index + (layer ? 0x8000u : 0u));
}

/** The mean posterior magnitude at which a weak layer's confidence is 0 and 1. */
struct ConfidenceScale { float a0, a1; };
ConfidenceScale confidenceScale(FECRate rate) {
    switch (rate) {
        case FECRate::Rate_1_4: return {9.5f, 14.f};
        case FECRate::Rate_1_3: return {11.9f, 18.f};
        case FECRate::Rate_2_3: return {12.5f, 19.f};
        default:                return {11.5f, 18.f};
    }
}
constexpr size_t kConfidenceWords = 8;

// =========================================================================
// The grid of one period for one mode
// =========================================================================

/** The arithmetic of a restart period of `N` cells whose last `flush` cells are
 *  flush filler (the grid itself covers `Ng = N - flush`): no tables, so it is
 *  cheap to make. */
struct Grid {
    uint64_t N = 0, flush = 0, Ng = 0;
    AirPeriod per;
    uint64_t C = 0;
    uint64_t B_full = 0;                 ///< payload bytes of a full codeword
    uint64_t K_b = 0;                    ///< dense modes: codewords a block

    /** The codeword that holds period cell `u` (u < Ng). */
    uint64_t unitIndexAt(uint64_t u) const {
        uint64_t i = u / C;
        if (per.tail == AirTail::Repeat && i >= per.F) i = per.F - 1;
        if (per.tail == AirTail::Shortened && i > per.F) i = per.F;
        return i;
    }
    uint64_t unitRep(uint64_t i) const {
        if (per.tail == AirTail::Repeat && i + 1 == per.F) return per.repetition_cells;
        if (per.tail == AirTail::Shortened && i == per.F) return per.repetition_cells;
        return 0;
    }
    uint64_t unitBytes(uint64_t i) const { return i < per.F ? B_full : per.B_sh; }
};

/** The grid with the codewords' shapes and the block interleaver's tables. */
struct Layout : Grid {
    AirCwShape full, tail;               ///< the full word; the shortened tail word
    uint64_t units = 0;                  ///< codewords of the period: F, and the shortened word
    std::vector<uint64_t> blocks;        ///< dense modes: block lengths
    std::vector<AirBlockPerm> perms;     ///< one per distinct block length
    std::vector<uint32_t> perm_of_block;
    uint64_t max_block = 0;

    const AirCwShape& shapeOf(uint64_t i) const { return i < per.F ? full : tail; }
    uint64_t unitLen(uint64_t i) const { return shapeOf(i).cells + unitRep(i); }
};

/** Everything one mode needs, kept for the object's life. */
struct ModeCtx {
    uint8_t mode = 0;
    uint32_t seed = 0;
    AirModeInfo info;
    AirInterleaver il;
    std::unique_ptr<AirCodewordCodec> codec;
    std::vector<std::unique_ptr<Layout>> layouts;
    std::unique_ptr<AirDetector> det;     ///< decoder, robust modes
    int64_t det_base = 0;                 ///< stream symbol of the detector's symbol 0
    int64_t det_next = -1;                ///< stream symbol the detector expects next

    bool robust() const { return il.ok && il.kind == AirInterleaverKind::Convolutional; }

    Grid grid(uint64_t N, uint64_t flush) const {
        Grid g;
        g.N = N;
        g.flush = flush;
        g.Ng = N - flush;
        g.C = info.C;
        g.B_full = info.B_full;
        g.K_b = robust() ? 0 : il.K_b;
        g.per = airPeriod(info, g.Ng);
        return g;
    }

    bool init(const AirPlan& plan, uint8_t m, uint32_t interleaver_seed, bool decoder,
              uint64_t SD, std::string& why) {
        mode = m;
        seed = interleaver_seed;
        info = airModeInfo(m);
        if (!info.defined) { why = "The mode is not defined or cannot carry a payload."; return false; }
        il = airInterleaver(plan, info, AirFraming::Broadcast);
        if (!il.ok) { why = il.reason; return false; }
        codec = std::make_unique<AirCodewordCodec>(m, interleaver_seed);
        if (!codec->ok()) { why = "The codeword codec refuses the mode."; return false; }
        if (decoder && robust()) {
            const uint64_t span = (2 * info.C + il.conv.D_il) / SD + 4;
            if (span >= kRecvRing) {
                why = "A codeword and the interleaver delay span more frames than the decoder remembers.";
                return false;
            }
            SymbolMapper mapper(linkMode(m)->mod);
            det = std::make_unique<AirDetector>(mapper.constellation(), plan.data_cells);
        }
        return true;
    }

    /** The grid of a period of `N` cells with `flush` flush cells at its end, built
     *  (and its tables prepared) the first time it is asked for. */
    const Layout* layout(uint64_t N, uint64_t flush, std::string& why) {
        for (const auto& l : layouts)
            if (l->N == N && l->flush == flush) return l.get();
        if (flush >= N) { why = "The flush is as long as the period."; return nullptr; }
        auto L = std::make_unique<Layout>();
        static_cast<Grid&>(*L) = grid(N, flush);
        if (!L->per.ok) { why = L->per.reason; return nullptr; }
        if (L->per.tail == AirTail::Filler) {
            why = "The period holds no full codeword and is too short to shorten; a broadcast period never does.";
            return nullptr;
        }
        L->full = codec->shape(0);
        if (!L->full.ok) { why = L->full.reason; return nullptr; }
        if (!codec->prepare(L->full)) { why = "The codec cannot prepare the full word."; return nullptr; }
        if (L->per.tail == AirTail::Shortened) {
            L->tail = codec->shapeOfTail(L->per);
            if (!L->tail.ok) { why = L->tail.reason; return nullptr; }
            if (!codec->prepare(L->tail)) { why = "The codec cannot prepare the shortened word."; return nullptr; }
        }
        L->units = L->per.F + (L->per.tail == AirTail::Shortened ? 1 : 0);
        if (!robust()) {
            if (flush != 0) { why = "Only a convolutional interleaver is flushed."; return nullptr; }
            L->blocks = airBlockLengths(L->Ng, L->K_b, info.C);
            std::vector<uint64_t> distinct;
            for (uint64_t len : L->blocks) {
                size_t at = 0;
                while (at < distinct.size() && distinct[at] != len) ++at;
                if (at == distinct.size()) {
                    distinct.push_back(len);
                    L->perms.emplace_back(seed, len);
                }
                L->perm_of_block.push_back(static_cast<uint32_t>(at));
                L->max_block = std::max(L->max_block, len);
            }
        }
        layouts.push_back(std::move(L));
        return layouts.back().get();
    }
};

/** A parameter change of the convolutional interleaver, or a move to or from a
 *  dense mode, flushes the old interleaver. */
bool needsFlush(const ModeCtx& old_m, const ModeCtx& new_m) {
    if (!old_m.robust()) return false;
    if (!new_m.robust()) return true;
    return old_m.il.conv.B_c != new_m.il.conv.B_c || old_m.il.conv.P != new_m.il.conv.P;
}

/** The restart period that holds absolute frame `A`. */
struct PeriodInfo {
    bool     ok = false;
    uint64_t Z = 0;
    uint64_t A_r = 0;      ///< absolute frame of the restart point
    uint32_t f_r = 0;
    uint32_t frames = 0;
    uint64_t N = 0;
    bool     last_of_superframe = false;
};

PeriodInfo periodOf(const AirFrame& fr, bool pre, uint32_t P_pre, uint64_t A) {
    PeriodInfo p;
    const uint32_t f = static_cast<uint32_t>(A % kAirSuperframeFrames);
    p.Z = A / kAirSuperframeFrames;
    const AirRestart r = airRestart(fr, f, pre, P_pre);
    if (!r.ok) return p;
    p.A_r = p.Z * kAirSuperframeFrames + r.f_r;
    p.f_r = r.f_r;
    p.frames = r.frames;
    p.N = r.N;
    p.last_of_superframe = (r.f_r + r.frames == kAirSuperframeFrames);
    p.ok = true;
    return p;
}

/** The cells of start-up filler at the head of a period that a transmitter
 *  enters at its cell `u`: up to the first codeword (robust) or block (dense)
 *  it can fill from there; 0 at the period's start. */
uint64_t startFillerEnd(const Grid& g, bool robust, uint64_t u) {
    if (u == 0) return 0;
    if (robust) {
        const uint64_t units = g.per.F + (g.per.tail == AirTail::Shortened ? 1 : 0);
        const uint64_t i = ceilDiv(u, g.C);
        return i < units ? i * g.C : g.N;
    }
    const uint64_t len = g.K_b * g.C;
    const uint64_t k = ceilDiv(u, len);
    const uint64_t blocks = airBlockCount(g.Ng, g.K_b, g.C);
    // A last block of repetition cells alone repeats a codeword that is never
    // sent, so a start that reaches only that block sends filler to the end of
    // the period.
    const bool rep_only = g.per.tail == AirTail::Repeat && g.per.F % g.K_b == 0 && k + 1 == blocks;
    return (k < blocks && !rep_only) ? k * len : g.N;
}

/** The payload bytes of the containers that filling the period cells [a, b)
 *  pulls, when codewords up to `loaded` (-1: none) are already built; advances
 *  `loaded`. */
uint64_t pullBytes(const Grid& g, uint64_t a, uint64_t b, uint64_t pre_end, int64_t& loaded,
                   LinkServiceShare* share) {
    a = std::max(a, pre_end);
    b = std::min(b, g.Ng);
    if (a >= b) return 0;
    const uint64_t first = std::max(g.unitIndexAt(a), static_cast<uint64_t>(loaded + 1));
    const uint64_t last = g.unitIndexAt(b - 1);
    uint64_t bytes = 0;
    for (uint64_t i = first; i <= last; ++i) {
        bytes += g.unitBytes(i);
        if (share) share->container(static_cast<size_t>(g.unitBytes(i)));
    }
    loaded = std::max(loaded, static_cast<int64_t>(last));
    return bytes;
}

} // namespace

// =========================================================================
// Encoder
// =========================================================================

struct AirStreamEncoder::Impl {
    struct Conv {
        uint64_t B_c = 0, P = 0;
        AirConvInterleaver c;
    };

    AirStreamConfig cfg;
    AirFrame fr;
    bool ok = false;
    std::string why;
    uint64_t SD = 0, D = 0;

    std::vector<std::unique_ptr<ModeCtx>> modes;
    ModeCtx* cur = nullptr;
    ModeCtx* pend = nullptr;
    uint64_t pend_Z = 0;
    std::vector<std::unique_ptr<Conv>> convs;
    Conv* cur_conv = nullptr;

    bool started = false, fresh = false, laid = false;
    uint64_t end_Z = std::numeric_limits<uint64_t>::max();   ///< no frames from this superframe on
    uint64_t Zn = 0;
    uint32_t fn = 0;
    uint8_t seq = 0;

    // the period in progress
    PeriodInfo pi;
    const Layout* lay = nullptr;
    uint64_t u = 0, pre_end = 0;
    LinkPacketizer* src = nullptr;

    // the codeword in progress
    ComplexBuf unit_buf;
    int64_t unit_idx = -1;
    uint64_t unit_start = 0, unit_len = 0;
    std::vector<uint8_t> container;
    // the block in progress (dense modes)
    ComplexBuf blk_in, blk_out;
    uint64_t blk_pos = 0, blk_len = 0;
    // one frame
    ComplexBuf in_cells, filler;
    std::vector<uint8_t> in_fl, out_fl;

    AirStreamEncoderStats st;
    /** Absolute frame before which the last container that took packet bytes
     *  is complete at a receiver. */
    uint64_t sent_end = 0;

    /** The mode of the next frame: a scheduled change applies from the first
     *  frame of its superframe, before that frame's period is laid out. */
    const ModeCtx* nextMode() const { return (pend && fn == 0 && pend_Z == Zn) ? pend : cur; }

    /** The mode of the period `p`, and the flush cells at its end. */
    const ModeCtx* modeOf(const PeriodInfo& p) const {
        return (p.f_r == 0 && pend && pend_Z == p.Z) ? pend : cur;
    }
    uint64_t flushOf(const PeriodInfo& p, const ModeCtx& m) const {
        const ModeCtx& next = (pend && pend_Z == p.Z + 1) ? *pend : m;
        const bool ends = p.Z + 1 == end_Z;
        return (p.last_of_superframe && (ends ? m.robust() : needsFlush(m, next))) ? m.il.conv.D_il : 0;
    }

    size_t nextPayload(LinkServiceShare* share) const;

    /** The last period before superframe `Z` has been laid out. */
    bool laidBefore(uint64_t Z) const {
        if (Z > Zn + 1) return false;
        if (Z <= Zn) return true;
        const PeriodInfo last = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, Z * kAirSuperframeFrames - 1);
        return fn >= last.f_r && laid;
    }

    Conv* convFor(uint64_t B_c, uint64_t P) {
        for (auto& c : convs)
            if (c->B_c == B_c && c->P == P) return c.get();
        try {
            auto c = std::make_unique<Conv>();
            c->B_c = B_c;
            c->P = P;
            c->c = AirConvInterleaver(B_c, P);
            convs.push_back(std::move(c));
        } catch (const std::exception& e) {
            why = e.what();
            return nullptr;
        }
        return convs.back().get();
    }

    /** A ModeCtx for `mode`, with its first period built and the buffers that
     *  mode needs. */
    ModeCtx* addMode(uint8_t mode, std::string& why_out) {
        auto m = std::make_unique<ModeCtx>();
        if (!m->init(cfg.plan, mode, cfg.interleaver_seed, false, SD, why_out)) return nullptr;
        if (m->robust() && !convFor(m->il.conv.B_c, m->il.conv.P)) { why_out = why; return nullptr; }
        const PeriodInfo p0 = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, 0);
        if (!p0.ok) { why_out = "The restart choice is refused."; return nullptr; }
        if (!m->layout(p0.N, 0, why_out)) return nullptr;
        unit_buf.resize(std::max<size_t>(unit_buf.size(), static_cast<size_t>(2 * m->info.C)));
        container.resize(std::max<size_t>(container.size(), static_cast<size_t>(m->info.B_full + kAirContainerOverheadBytes)));
        if (!m->robust()) {
            const size_t need = static_cast<size_t>(m->il.K_b * m->info.C);
            blk_in.resize(std::max(blk_in.size(), need));
            blk_out.resize(std::max(blk_out.size(), need));
        }
        modes.push_back(std::move(m));
        return modes.back().get();
    }

    /** Lay out the period that holds the frame about to be emitted. */
    bool beginPeriod(uint64_t Z, uint32_t f) {
        pi = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, Z * kAirSuperframeFrames + f);
        if (!pi.ok) { why = "The restart choice is refused."; return false; }
        // The change is taken at its superframe, also when it names the mode
        // in force, so that none stays pending for good.
        if (pend && pi.f_r == 0 && pend_Z == pi.Z) {
            cur = pend;
            pend = nullptr;
        }
        const uint64_t flush = flushOf(pi, *cur);
        lay = cur->layout(pi.N, flush, why);
        if (!lay) return false;
        if (flush) st.flush_cells += flush;

        if (cur->robust()) {
            Conv* c = convFor(cur->il.conv.B_c, cur->il.conv.P);
            if (!c) return false;
            if (fresh) c->c.start(Z * kAirSuperframeFrames * SD + static_cast<uint64_t>(f) * SD);
            else if (c != cur_conv) c->c.start(pi.A_r * SD);
            cur_conv = c;
        } else {
            cur_conv = nullptr;
        }

        u = static_cast<uint64_t>(f - pi.f_r) * SD;
        pre_end = fresh ? startFillerEnd(*lay, cur->robust(), u) : 0;
        unit_idx = -1;
        blk_pos = blk_len = 0;
        laid = true;
        return true;
    }

    /** Pull a container and encode codeword `i` of the period into `unit_buf`. */
    void loadUnit(uint64_t i) {
        const AirCwShape& shape = lay->shapeOf(i);
        const uint64_t rep = lay->unitRep(i);
        uint8_t* c = container.data();
        uint16_t pointer = kLinkNoPointer;
        const size_t taken =
            src->fillContainer(c + 2, static_cast<size_t>(shape.container_bytes) - kLinkContainerOverhead, pointer);
        linkContainerSeal(c, static_cast<size_t>(shape.container_bytes), pointer, seq);
        seq = static_cast<uint8_t>((seq + 1) & 31u);
        ++st.containers;
        st.container_bytes += shape.container_bytes;
        cur->codec->encode(shape, c, static_cast<uint8_t>(pi.f_r), layerIndex(cfg.layer, i),
                           unit_buf.data(), unit_buf.data() + shape.cells, static_cast<size_t>(rep));
        unit_idx = static_cast<int64_t>(i);
        unit_start = i * lay->C;
        unit_len = shape.cells + rep;
        if (taken > 0) {
            // A receiver releases a robust mode's cell D_il cells after its
            // input position, and a dense mode's cells with the whole block.
            uint64_t last = unit_start + unit_len - 1;
            if (cur->robust()) {
                last += cur->il.conv.D_il;
            } else {
                const uint64_t block = lay->K_b * lay->C;
                last = std::min((last / block + 1) * block, lay->N) - 1;
            }
            sent_end = std::max(sent_end, (pi.A_r * SD + last) / SD + 1);
        }
    }

    /** The next `n` cells of the period's input stream: start-up filler (flagged), the
     *  grid's cells, then the flush filler (flagged). */
    void produce(ComplexSample* cells, uint8_t* fl, size_t n) {
        size_t got = 0;
        while (got < n) {
            size_t take = 0;
            if (u < pre_end) {
                take = static_cast<size_t>(std::min<uint64_t>(n - got, pre_end - u));
                std::fill(cells + got, cells + got + take, ComplexSample{});
                if (fl) std::fill(fl + got, fl + got + take, uint8_t(1));
            } else if (u >= lay->Ng) {
                take = static_cast<size_t>(std::min<uint64_t>(n - got, lay->N - u));
                std::fill(cells + got, cells + got + take, ComplexSample{});
                if (fl) std::fill(fl + got, fl + got + take, uint8_t(1));
            } else {
                const uint64_t i = lay->unitIndexAt(u);
                if (unit_idx != static_cast<int64_t>(i)) loadUnit(i);
                take = static_cast<size_t>(std::min<uint64_t>(n - got, unit_start + unit_len - u));
                std::copy_n(unit_buf.begin() + static_cast<std::ptrdiff_t>(u - unit_start), take, cells + got);
                if (fl) std::fill(fl + got, fl + got + take, uint8_t(0));
            }
            u += take;
            got += take;
        }
    }
};

/** The walk of emitFrame and produce() over the next frame, with the grid
 *  arithmetic alone: nothing is built and nothing changes. */
size_t AirStreamEncoder::Impl::nextPayload(LinkServiceShare* share) const {
    if (!ok || !started) return 0;
    const PeriodInfo p = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, Zn * kAirSuperframeFrames + fn);
    if (!p.ok) return 0;
    const bool new_period = fn == p.f_r || fresh;
    const ModeCtx& m = new_period ? *modeOf(p) : *cur;
    Grid g;
    uint64_t at = u, filler_end = pre_end, held = blk_len - blk_pos;
    int64_t loaded = unit_idx;
    if (new_period) {
        g = m.grid(p.N, flushOf(p, m));
        if (!g.per.ok) return 0;
        at = static_cast<uint64_t>(fn - p.f_r) * SD;
        filler_end = fresh ? startFillerEnd(g, m.robust(), at) : 0;
        held = 0;
        loaded = -1;
    } else {
        g = *lay;
    }
    if (m.robust()) return static_cast<size_t>(pullBytes(g, at, at + SD, filler_end, loaded, share));

    uint64_t bytes = 0;
    uint64_t left = SD - std::min(SD, held);
    while (left > 0) {
        if (at < filler_end) {
            const uint64_t take = std::min(left, filler_end - at);
            at += take;
            left -= take;
            continue;
        }
        const uint64_t len = airBlockLength(g.Ng, g.K_b, g.C, at / (g.K_b * g.C));
        if (len == 0) break;
        bytes += pullBytes(g, at, at + len, filler_end, loaded, share);
        at += len;
        left -= std::min(left, len);
    }
    return static_cast<size_t>(bytes);
}

AirStreamEncoder::AirStreamEncoder(const AirStreamConfig& cfg) : impl_(std::make_unique<Impl>()) {
    Impl& m = *impl_;
    m.cfg = cfg;
    m.fr = airFrame(cfg.plan);
    if (!m.fr.ok) { m.why = m.fr.reason; return; }
    m.SD = m.fr.cells_per_frame;
    m.D = cfg.plan.data_cells;
    m.in_cells.assign(static_cast<size_t>(m.SD), ComplexSample{});
    m.in_fl.assign(static_cast<size_t>(m.SD), 0);
    m.out_fl.assign(static_cast<size_t>(m.SD), 0);
    m.filler.reserve(static_cast<size_t>(m.SD));
    m.cur = m.addMode(cfg.mode, m.why);
    m.ok = m.cur != nullptr;
}

AirStreamEncoder::~AirStreamEncoder() = default;

bool AirStreamEncoder::ok() const { return impl_->ok; }
const std::string& AirStreamEncoder::reason() const { return impl_->why; }
const AirFrame& AirStreamEncoder::frame() const { return impl_->fr; }
uint64_t AirStreamEncoder::nextSuperframe() const { return impl_->Zn; }
uint32_t AirStreamEncoder::nextFrame() const { return impl_->fn; }
uint8_t AirStreamEncoder::currentMode() const { return impl_->cur ? impl_->nextMode()->mode : 0; }
uint8_t AirStreamEncoder::sequence() const { return impl_->seq; }
const AirStreamEncoderStats& AirStreamEncoder::stats() const { return impl_->st; }

size_t AirStreamEncoder::nextFramePayloadBytes() const { return impl_->nextPayload(nullptr); }

size_t AirStreamEncoder::nextFramePayloadBytes(const LinkPacketizer& src) const {
    LinkServiceShare share = src.serviceShare();
    const size_t room = impl_->nextPayload(&share);
    return room - static_cast<size_t>(share.taken);
}

size_t AirStreamEncoder::framesUntilSent() const {
    const Impl& m = *impl_;
    const uint64_t A = m.Zn * kAirSuperframeFrames + m.fn;
    return m.sent_end > A ? static_cast<size_t>(m.sent_end - A) : 0;
}

bool AirStreamEncoder::start(uint64_t Z, uint32_t f) {
    return impl_->ok && start(Z, f, impl_->nextMode()->mode);
}

bool AirStreamEncoder::start(uint64_t Z, uint32_t f, uint8_t mode) {
    Impl& m = *impl_;
    if (!m.ok || f >= kAirSuperframeFrames) return false;
    ModeCtx* nm = nullptr;
    for (auto& c : m.modes) if (c->mode == mode) nm = c.get();
    if (!nm) {
        std::string why;
        nm = m.addMode(mode, why);
        if (!nm) { m.why = why; return false; }
    }
    // A fresh stream.
    m.cur = nm;
    m.pend = nullptr;
    m.cur_conv = nullptr;
    m.started = true;
    m.end_Z = std::numeric_limits<uint64_t>::max();
    m.fresh = true;
    m.laid = false;
    m.Zn = Z;
    m.fn = f;
    m.seq = 0;
    m.unit_idx = -1;
    m.lay = nullptr;
    m.sent_end = 0;
    return true;
}

bool AirStreamEncoder::scheduleModeChange(uint8_t mode, uint64_t& Z_effective) {
    Impl& m = *impl_;
    if (!m.ok || !m.started || m.pend) return false;
    ModeCtx* nm = nullptr;
    if (mode == m.cur->mode) {
        nm = m.cur;
    } else {
        for (auto& c : m.modes) if (c->mode == mode) nm = c.get();
        if (!nm) {
            std::string why;
            nm = m.addMode(mode, why);
            if (!nm) { m.why = why; return false; }
        }
    }
    const PeriodInfo last = periodOf(m.fr, m.cfg.preamble_restarts, m.cfg.P_pre,
                                     m.Zn * kAirSuperframeFrames + (kAirSuperframeFrames - 1));
    const uint64_t Z_e = m.Zn + (m.laidBefore(m.Zn + 1) ? 2 : 1);
    // Build the flush layout of the last old period now, off the real-time path.
    if (needsFlush(*m.cur, *nm)) {
        std::string why;
        if (!m.cur->layout(last.N, m.cur->il.conv.D_il, why)) { m.why = why; return false; }
    }
    m.pend = nm;
    m.pend_Z = Z_e;
    Z_effective = Z_e;
    return true;
}

bool AirStreamEncoder::canCancelModeChange() const {
    const Impl& m = *impl_;
    return m.ok && m.started && m.pend && !m.laidBefore(m.pend_Z);
}

bool AirStreamEncoder::cancelModeChange() {
    if (!canCancelModeChange()) return false;
    impl_->pend = nullptr;
    return true;
}

bool AirStreamEncoder::cancelEnd() {
    Impl& m = *impl_;
    constexpr uint64_t kNever = std::numeric_limits<uint64_t>::max();
    if (m.end_Z == kNever || m.laidBefore(m.end_Z)) return false;
    m.end_Z = kNever;
    return true;
}

bool AirStreamEncoder::scheduleEnd(uint64_t Z_end) {
    Impl& m = *impl_;
    if (!m.ok || !m.started || Z_end <= m.Zn) return false;
    const PeriodInfo last = periodOf(m.fr, m.cfg.preamble_restarts, m.cfg.P_pre,
                                     Z_end * kAirSuperframeFrames - 1);
    if (m.laidBefore(Z_end)) return false;
    // Build the flush layout now, off the real-time path.
    const ModeCtx& mode = (m.pend && m.pend_Z < Z_end) ? *m.pend : *m.cur;
    if (mode.robust()) {
        std::string why;
        ModeCtx* mc = nullptr;
        for (auto& c : m.modes) if (c.get() == &mode) mc = c.get();
        if (!mc || !mc->layout(last.N, mc->il.conv.D_il, why)) { m.why = why; return false; }
    }
    m.end_Z = Z_end;
    return true;
}

bool AirStreamEncoder::emitFrame(uint64_t Z, uint32_t f, LinkPacketizer& src, ComplexSample* out) {
    Impl& m = *impl_;
    if (!m.ok || !m.started || !out || Z != m.Zn || f != m.fn) return false;
    m.src = &src;
    const PeriodInfo p = periodOf(m.fr, m.cfg.preamble_restarts, m.cfg.P_pre, Z * kAirSuperframeFrames + f);
    if (!p.ok) return false;
    if (f == p.f_r || m.fresh) {
        if (!m.beginPeriod(Z, f)) return false;
    }
    m.fresh = false;

    const size_t SD = static_cast<size_t>(m.SD);
    std::fill(m.out_fl.begin(), m.out_fl.end(), uint8_t(0));
    if (m.cur->robust()) {
        m.produce(m.in_cells.data(), m.in_fl.data(), SD);
        m.cur_conv->c.push(m.in_cells.data(), m.in_fl.data(), SD, out, m.out_fl.data());
    } else {
        const Layout& L = *m.lay;
        size_t pos = 0;
        while (pos < SD) {
            if (m.blk_pos == m.blk_len) {
                if (m.u < m.pre_end) {
                    const size_t take = static_cast<size_t>(std::min<uint64_t>(SD - pos, m.pre_end - m.u));
                    std::fill(out + pos, out + pos + take, ComplexSample{});
                    std::fill(m.out_fl.begin() + static_cast<std::ptrdiff_t>(pos),
                              m.out_fl.begin() + static_cast<std::ptrdiff_t>(pos + take), uint8_t(1));
                    m.u += take;
                    pos += take;
                    continue;
                }
                const uint64_t b = m.u / (L.K_b * L.C);
                const uint64_t len = L.blocks[static_cast<size_t>(b)];
                m.produce(m.blk_in.data(), nullptr, static_cast<size_t>(len));
                L.perms[L.perm_of_block[static_cast<size_t>(b)]].forward(m.blk_in.data(), m.blk_out.data());
                m.blk_pos = 0;
                m.blk_len = len;
            }
            const size_t take = static_cast<size_t>(std::min<uint64_t>(SD - pos, m.blk_len - m.blk_pos));
            std::copy_n(m.blk_out.begin() + static_cast<std::ptrdiff_t>(m.blk_pos), take, out + pos);
            m.blk_pos += take;
            pos += take;
        }
    }

    // Filler cells take the filler sequence's value at their place in the frame.
    bool any = false;
    for (size_t i = 0; i < SD && !any; ++i) any = m.out_fl[i] != 0;
    if (any) {
        linkFillerCells(static_cast<uint8_t>(f), 0, SD, m.filler, layerIndex(m.cfg.layer, kAirFillerIndex));
        for (size_t i = 0; i < SD; ++i)
            if (m.out_fl[i]) { out[i] = m.filler[i]; ++m.st.filler_cells; }
    }

    ++m.st.frames;
    // The next frame.
    const uint64_t A = Z * kAirSuperframeFrames + f + 1;
    m.Zn = A / kAirSuperframeFrames;
    m.fn = static_cast<uint32_t>(A % kAirSuperframeFrames);
    if (f + 1 == p.f_r + p.frames) m.laid = false;
    return true;
}

// =========================================================================
// Decoder
// =========================================================================

struct AirStreamDecoder::Impl {
    struct Conv {
        uint64_t B_c = 0, P = 0;
        AirConvDeinterleaver d;
    };

    AirStreamConfig cfg;
    AirFrame fr;
    bool ok = false;
    std::string why;
    uint64_t SD = 0, D = 0, S = 0;
    bool det_en = true;
    bool erasures = false;

    std::vector<std::unique_ptr<ModeCtx>> modes;
    /** From superframe `Z` on: `mode`, or nothing when it is null. */
    struct Entry {
        uint64_t Z;
        ModeCtx* mode;
        bool layered;
    };
    std::vector<Entry> sched;      ///< ascending
    bool tag_layered = false;      ///< a layered decoder owns this: tell the sink each container's kind
    bool judged = false;           ///< the cells fed were judged by the caller's detector
    float mags[kConfidenceWords] = {};
    size_t mag_n = 0, mag_at = 0;
    float conf = 0.f;
    std::vector<std::unique_ptr<Conv>> convs;

    bool started = false;
    uint64_t A_next = 0, Q0 = 0;
    bool tuning = false;
    std::vector<uint8_t> recv;     ///< frame received, by absolute frame mod kRecvRing

    // the period the channel cells are in
    bool cp_valid = false;
    PeriodInfo cp;
    ModeCtx* cp_mode = nullptr;
    const Layout* cp_lay = nullptr;
    Conv* cp_conv = nullptr;
    uint64_t cp_end_A = 0;
    // dense blocks
    uint64_t cu = 0, skip_end = 0;
    uint64_t b_idx = 0, b_pos = 0, b_len = 0;
    ComplexBuf bi_c, bo_c;
    std::vector<float> bi_v, bo_v;
    std::vector<uint8_t> bi_b, bo_b;
    // robust releases
    std::vector<AirConvCell> rel;
    ComplexBuf gap_cells;
    std::vector<float> gap_var;

    // the codeword assembler (its own period: inputs trail the channel by the interleaver delay)
    bool ap_valid = false;
    PeriodInfo ap;
    ModeCtx* ap_mode = nullptr;
    const Layout* ap_lay = nullptr;
    uint64_t ap_Q_r = 0, ap_end_Q = 0;
    uint64_t ap_seen = 0;           ///< period cells [0, ap_seen) have reached the assembler
    int64_t a_unit = -1;
    bool a_ok = false;
    uint64_t a_start_Q = 0, a_bad = 0;
    int64_t a_lastsym = 0;
    ComplexBuf ucells;
    std::vector<float> uvar;
    std::vector<int64_t> usym;
    std::vector<uint8_t> cont;

    LinkDepacketizer* sink = nullptr;
    AirStreamFrameReport* rep = nullptr;
    uint32_t pend_lost = 0;
    AirStreamDecoderStats st;

    Conv* convFor(uint64_t B_c, uint64_t P) {
        for (auto& c : convs)
            if (c->B_c == B_c && c->P == P) return c.get();
        try {
            auto c = std::make_unique<Conv>();
            c->B_c = B_c;
            c->P = P;
            c->d = AirConvDeinterleaver(B_c, P);
            convs.push_back(std::move(c));
        } catch (const std::exception& e) {
            why = e.what();
            return nullptr;
        }
        return convs.back().get();
    }

    ModeCtx* addMode(uint8_t mode, std::string& why_out) {
        for (auto& c : modes) if (c->mode == mode) return c.get();
        auto m = std::make_unique<ModeCtx>();
        if (!m->init(cfg.plan, mode, cfg.interleaver_seed, true, SD, why_out)) return nullptr;
        if (m->robust() && !convFor(m->il.conv.B_c, m->il.conv.P)) { why_out = why; return nullptr; }
        const PeriodInfo p0 = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, 0);
        if (!p0.ok) { why_out = "The restart choice is refused."; return nullptr; }
        if (!m->layout(p0.N, 0, why_out)) return nullptr;
        const size_t uc = static_cast<size_t>(2 * m->info.C);
        if (ucells.size() < uc) {
            ucells.resize(uc);
            uvar.resize(uc);
            usym.resize(uc);
        }
        cont.resize(std::max<size_t>(cont.size(), static_cast<size_t>(m->info.B_full + kAirContainerOverheadBytes)));
        if (!m->robust()) {
            const size_t need = static_cast<size_t>(m->il.K_b * m->info.C);
            if (bi_c.size() < need) {
                bi_c.resize(need); bo_c.resize(need);
                bi_v.resize(need); bo_v.resize(need);
                bi_b.resize(need); bo_b.resize(need);
            }
        }
        modes.push_back(std::move(m));
        return modes.back().get();
    }

    ModeCtx* modeForZ(uint64_t Z) const {
        ModeCtx* m = sched.front().mode;
        for (const auto& e : sched) if (e.Z <= Z) m = e.mode;
        return m;
    }

    bool layeredFor(uint64_t Z) const {
        bool l = sched.front().layered;
        for (const auto& e : sched) if (e.Z <= Z) l = e.layered;
        return l;
    }

    /** Add or replace the schedule's entry from `Z_from`. */
    bool schedule(uint64_t Z_from, ModeCtx* nm, bool layered) {
        if (Z_from < sched.back().Z) return false;
        // Build the flush layout of the last period before the change, off the real-time path.
        const bool replace = Z_from == sched.back().Z && sched.size() > 1;
        ModeCtx* old = sched[sched.size() - (replace ? 2 : 1)].mode;
        if (old && (nm ? needsFlush(*old, *nm) : old->robust())) {
            std::string w;
            const PeriodInfo last = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, kAirSuperframeFrames - 1);
            if (!old->layout(last.N, old->il.conv.D_il, w)) { why = w; return false; }
        }
        if (replace) sched.back() = {Z_from, nm, layered};
        else sched.push_back({Z_from, nm, layered});
        relayPeriod();
        return true;
    }

    /** The mode, grid, and flush of the period that holds frame `A`. */
    const Layout* layoutOf(const PeriodInfo& p, ModeCtx*& mode) {
        mode = modeForZ(p.Z);
        if (!mode) return nullptr;
        const ModeCtx* next = modeForZ(p.Z + 1);
        const bool flushes = next ? needsFlush(*mode, *next) : mode->robust();
        const uint64_t flush = (p.last_of_superframe && flushes) ? mode->il.conv.D_il : 0;
        std::string w;
        const Layout* l = mode->layout(p.N, flush, w);
        if (!l) why = w;
        return l;
    }

    void addLost(uint32_t n) { pend_lost += n; }
    void flushLost() {
        if (pend_lost) {
            sink->onLost(pend_lost);
            rep->reported_lost += pend_lost;
            st.reported_lost += pend_lost;
            pend_lost = 0;
        }
    }

    // ---------------------------------------------------------------------
    // the assembler: grid cells in order, codewords out
    // ---------------------------------------------------------------------

    bool beginAsmPeriod(uint64_t Q) {
        if (a_unit >= 0 && a_ok) {      // a codeword the period change cut short
            addLost(1);
            ++rep->lost; ++rep->completed; ++st.lost; ++st.completed;
        }
        a_unit = -1;
        ap_seen = 0;
        ap = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, Q / SD);
        if (!ap.ok) return false;
        ap_lay = layoutOf(ap, ap_mode);
        if (!ap_lay) return false;
        ap_Q_r = ap.A_r * SD;
        ap_end_Q = (ap.A_r + ap.frames) * SD;
        ap_valid = true;
        return true;
    }

    void onGridCell(uint64_t Q, ComplexSample y, float nv, int64_t sym, bool bad) {
        if (!ap_valid || Q >= ap_end_Q) {
            if (!beginAsmPeriod(Q)) { ap_valid = false; return; }
        }
        const uint64_t u = Q - ap_Q_r;
        ap_seen = u + 1;
        if (u >= ap_lay->Ng) { a_unit = -1; return; }
        const uint64_t i = ap_lay->unitIndexAt(u);
        const uint64_t start = i * ap_lay->C;
        const uint64_t pos = u - start;
        if (a_unit != static_cast<int64_t>(i)) {
            a_unit = static_cast<int64_t>(i);
            a_ok = (pos == 0 && Q >= Q0);
            a_bad = 0;
            a_lastsym = 0;
            a_start_Q = Q - pos;
        }
        if (a_ok) {
            ucells[static_cast<size_t>(pos)] = y;
            uvar[static_cast<size_t>(pos)] = nv;
            usym[static_cast<size_t>(pos)] = sym;
            if (bad) ++a_bad;
            a_lastsym = std::max(a_lastsym, sym);
        }
        if (pos + 1 == ap_lay->unitLen(i)) {
            if (a_ok) finishUnit(i);
            a_unit = -1;
        }
    }

    void finishUnit(uint64_t i) {
        const Layout& L = *ap_lay;
        const AirCwShape& shape = L.shapeOf(i);
        const size_t repn = static_cast<size_t>(L.unitRep(i));
        ++rep->completed;
        ++st.completed;
        if (st.first_index < 0) {
            st.first_index = static_cast<int64_t>(i);
            st.first_period_frame = ap.A_r;
            st.first_start_cell = a_start_Q;
        }
        if (rep->first_codeword < 0) rep->first_codeword = static_cast<int64_t>(i);
        if (a_bad > 0 && !erasures) {
            addLost(1);
            ++rep->lost;
            ++st.lost;
            return;
        }
        const size_t total = static_cast<size_t>(shape.cells) + repn;

        // The detector's verdict on each cell, by the symbol it arrived in.
        if (det_en && ap_mode->robust() && ap_mode->det) {
            AirDetector& det = *ap_mode->det;
            const int64_t base = ap_mode->det_base;
            const int64_t newest = base + det.pushed() - 1;
            const int64_t last = std::min(a_lastsym, newest);
            int64_t cs[2] = {-1, -1};
            AirDetResult cr[2];
            int rr = 0;
            for (size_t k = 0; k < total; ++k) {
                const int64_t s = usym[k];
                if (s < base || s > newest) continue;
                int slot = -1;
                if (cs[0] == s) slot = 0;
                else if (cs[1] == s) slot = 1;
                if (slot < 0) {
                    if (!det.known(s - base)) continue;
                    slot = rr;
                    rr ^= 1;
                    cs[slot] = s;
                    cr[slot] = det.judge(s - base, std::max<int64_t>(s, last) - base);
                }
                const AirDetResult& r = cr[slot];
                if (r.state == AirDetState::Clean) continue;
                AirDetector::apply(r, &ucells[k], &uvar[k], 1);
                if (r.state == AirDetState::Impulse) ++st.cells_impulse;
                else if (r.state == AirDetState::Rescaled) ++st.cells_rescaled;
                else ++st.cells_erased;
            }
        }

        const AirCwDecodeResult dr = ap_mode->codec->decode(
            shape, ucells.data(), uvar.data(), ucells.data() + shape.cells, uvar.data() + shape.cells,
            repn, static_cast<uint8_t>(ap.f_r), layerIndex(cfg.layer, i), cont.data());
        if (cfg.layer) {
            mags[mag_at] = dr.avg_magnitude;
            mag_at = (mag_at + 1) % kConfidenceWords;
            mag_n = std::min(mag_n + 1, kConfidenceWords);
            float sum = 0.f;
            for (size_t k = 0; k < mag_n; ++k) sum += mags[k];
            const ConfidenceScale cs2 = confidenceScale(linkMode(ap_mode->mode)->rate);
            conf = std::min(1.f, std::max(0.f, (sum / static_cast<float>(mag_n) - cs2.a0) / (cs2.a1 - cs2.a0)));
        }
        uint16_t pointer = 0;
        uint8_t sq = 0;
        const bool accepted = dr.outer_ok &&
            linkContainerOpen(cont.data(), static_cast<size_t>(shape.container_bytes), pointer, sq);
        if (accepted) {
            flushLost();
            if (tag_layered) {
                sink->setLayered(layeredFor(ap.Z));
                sink->setLayer(cfg.layer);
            }
            sink->onContainer(cont.data() + 2, static_cast<size_t>(shape.container_bytes) - kLinkContainerOverhead,
                              pointer, sq, ap.Z, cfg.layer ? conf : 1.f);
            ++rep->decoded;
            ++st.decoded;
        } else {
            addLost(1);
            ++rep->failed;
            ++st.failed;
        }
    }

    /** The schedule changed: lay out the period being assembled again, which
     *  moves the end of a superframe's last period when a flush comes or goes.
     *  Every codeword before the last one is the same in both layouts, so this
     *  holds as long as the last codeword of neither has begun; later than
     *  that, the period keeps the layout it has. */
    void relayPeriod() {
        if (!ap_valid) return;
        ModeCtx* mode = nullptr;
        const Layout* l = layoutOf(ap, mode);
        if (!l || mode != ap_mode || l == ap_lay) return;
        const uint64_t last_old = (ap_lay->units - 1) * ap_lay->C;
        const uint64_t last_new = (l->units - 1) * l->C;
        if (ap_seen <= std::min(last_old, last_new)) ap_lay = l;
    }

    // ---------------------------------------------------------------------
    // the channel side
    // ---------------------------------------------------------------------

    bool beginChannelPeriod(uint64_t A) {
        cp = periodOf(fr, cfg.preamble_restarts, cfg.P_pre, A);
        if (!cp.ok) { why = "The restart choice is refused."; return false; }
        cp_lay = layoutOf(cp, cp_mode);
        if (!cp_lay) return false;
        cp_end_A = cp.A_r + cp.frames;
        cp_valid = true;
        if (cp_mode->robust()) {
            Conv* c = convFor(cp_mode->il.conv.B_c, cp_mode->il.conv.P);
            if (!c) return false;
            if (tuning || c != cp_conv) c->d.start(A * SD, A * SD);
            cp_conv = c;
        } else {
            cp_conv = nullptr;
            cu = (A - cp.A_r) * SD;
            skip_end = 0;
            if (tuning && cu > 0) {
                const uint64_t len = cp_lay->K_b * cp_lay->C;
                const uint64_t k = ceilDiv(cu, len);
                skip_end = k < cp_lay->blocks.size() ? k * len : cp_lay->N;
            }
            b_len = b_pos = 0;
        }
        tuning = false;
        return true;
    }

    void completeBlock() {
        const Layout& L = *cp_lay;
        const AirBlockPerm& pm = L.perms[L.perm_of_block[static_cast<size_t>(b_idx)]];
        pm.inverse(bi_c.data(), bo_c.data());
        pm.inverse(bi_v.data(), bo_v.data());
        pm.inverse(bi_b.data(), bo_b.data());
        ++rep->blocks_completed;
        const uint64_t Qb = cp.A_r * SD + b_idx * L.K_b * L.C;
        for (uint64_t j = 0; j < b_len; ++j)
            onGridCell(Qb + j, bo_c[static_cast<size_t>(j)], bo_v[static_cast<size_t>(j)], 0,
                       bo_b[static_cast<size_t>(j)] != 0);
        b_len = b_pos = 0;
    }

    /** One frame's cells (or a frame that never came, `present` false). */
    bool feedOne(uint64_t A, const ComplexSample* cells, const float* var, bool present) {
        recv[static_cast<size_t>(A % kRecvRing)] = present ? 1 : 0;
        if (!cp_valid || A == cp_end_A) {
            if (!beginChannelPeriod(A)) return false;
        }
        if (!present) {
            cells = gap_cells.data();
            var = gap_var.data();
        }
        if (cp_mode->robust()) {
            ModeCtx& mc = *cp_mode;
            if (det_en && present && !judged) {
                const int64_t s0 = static_cast<int64_t>(A * S);
                if (mc.det_next != s0) {
                    mc.det->reset();
                    mc.det_base = s0;
                }
                for (uint64_t s = 0; s < S; ++s) mc.det->push(cells + s * D, var + s * D);
                mc.det_next = s0 + static_cast<int64_t>(S);
            }
            const size_t n = cp_conv->d.push(cells, var, static_cast<size_t>(SD), rel.data());
            for (size_t k = 0; k < n; ++k) {
                const AirConvCell& c = rel[k];
                const bool bad = c.missing || !recv[static_cast<size_t>((c.arrival / SD) % kRecvRing)];
                onGridCell(c.input, c.value, c.var, static_cast<int64_t>(c.arrival / D), bad);
            }
            if (det_en && present && mc.det_next >= 0) {
                // Symbols older than the oldest codeword still being assembled are not needed.
                const uint64_t from_Q = a_unit >= 0 ? a_start_Q : cp_conv->d.nextInput();
                const int64_t w = static_cast<int64_t>(mc.det->windowSymbols());
                const int64_t rel_sym = static_cast<int64_t>(from_Q / D) - w - 2 - mc.det_base;
                if (rel_sym > 0) mc.det->release(rel_sym);
            }
        } else {
            for (uint64_t i = 0; i < SD; ++i) {
                if (cu < skip_end) { ++cu; continue; }
                if (b_len == 0) {
                    b_idx = cu / (cp_lay->K_b * cp_lay->C);
                    b_len = cp_lay->blocks[static_cast<size_t>(b_idx)];
                    b_pos = 0;
                }
                bi_c[static_cast<size_t>(b_pos)] = cells[i];
                bi_v[static_cast<size_t>(b_pos)] = var[i];
                bi_b[static_cast<size_t>(b_pos)] = present ? 0 : 1;
                ++b_pos;
                ++cu;
                if (b_pos == b_len) completeBlock();
            }
        }
        return true;
    }
};

AirStreamDecoder::AirStreamDecoder(const AirStreamConfig& cfg) : impl_(std::make_unique<Impl>()) {
    Impl& m = *impl_;
    m.cfg = cfg;
    m.fr = airFrame(cfg.plan);
    if (!m.fr.ok) { m.why = m.fr.reason; return; }
    m.SD = m.fr.cells_per_frame;
    m.D = cfg.plan.data_cells;
    m.S = m.fr.symbols;
    m.recv.assign(kRecvRing, 0);
    m.rel.resize(static_cast<size_t>(m.SD));
    m.gap_cells.assign(static_cast<size_t>(m.SD), ComplexSample{});
    m.gap_var.assign(static_cast<size_t>(m.SD), std::numeric_limits<float>::infinity());
    ModeCtx* first = m.addMode(cfg.mode, m.why);
    if (!first) return;
    m.sched.reserve(64);
    m.sched.push_back({0, first, false});
    m.ok = true;
}

AirStreamDecoder::~AirStreamDecoder() = default;

bool AirStreamDecoder::ok() const { return impl_->ok; }
const std::string& AirStreamDecoder::reason() const { return impl_->why; }
const AirFrame& AirStreamDecoder::frame() const { return impl_->fr; }
const AirStreamDecoderStats& AirStreamDecoder::stats() const { return impl_->st; }
void AirStreamDecoder::setDetectorEnabled(bool on) { impl_->det_en = on; }
bool AirStreamDecoder::detectorEnabled() const { return impl_->det_en; }
void AirStreamDecoder::setDecodeWithErasures(bool on) { impl_->erasures = on; }

bool AirStreamDecoder::setMode(uint64_t Z_from, uint8_t mode) {
    return setMode(Z_from, mode, false);
}

bool AirStreamDecoder::setMode(uint64_t Z_from, uint8_t mode, bool layered) {
    Impl& m = *impl_;
    if (!m.ok || Z_from < m.sched.back().Z) return false;
    std::string why;
    ModeCtx* nm = m.addMode(mode, why);
    if (!nm) { m.why = why; return false; }
    if (layered) m.tag_layered = true;
    return m.schedule(Z_from, nm, layered);
}

bool AirStreamDecoder::endStream(uint64_t Z_from) {
    Impl& m = *impl_;
    return m.ok && m.schedule(Z_from, nullptr, false);
}

bool AirStreamDecoder::prepareMode(uint8_t mode) {
    Impl& m = *impl_;
    std::string why;
    if (!m.ok) return false;
    if (m.addMode(mode, why)) return true;
    m.why = why;
    return false;
}

bool AirStreamDecoder::restart(uint8_t mode) {
    Impl& m = *impl_;
    if (!m.ok || !prepareMode(mode)) return false;
    reset();
    std::string why;
    m.tag_layered = true;
    m.sched.front() = {0, m.addMode(mode, why), true};
    return true;
}

void AirStreamDecoder::setCellsJudged(bool judged) { impl_->judged = judged; }
float AirStreamDecoder::confidence() const { return impl_->conf; }

void AirStreamDecoder::reset() {
    Impl& m = *impl_;
    m.started = false;
    m.cp_valid = false;
    m.ap_valid = false;
    m.a_unit = -1;
    m.cp_conv = nullptr;
    m.pend_lost = 0;
    // The superframe count starts again with the next tune-in, so an old entry
    // would change the mode a second time.
    m.sched.erase(m.sched.begin() + 1, m.sched.end());
    m.mag_n = m.mag_at = 0;
    m.conf = 0.f;
    for (auto& c : m.modes) { c->det_next = -1; if (c->det) c->det->reset(); }
    std::fill(m.recv.begin(), m.recv.end(), uint8_t(0));
}

bool AirStreamDecoder::provisional(uint64_t symbol, AirDetResult& out) const {
    const Impl& m = *impl_;
    if (!m.cp_valid || !m.cp_mode || !m.cp_mode->robust() || !m.cp_mode->det || !m.det_en) return false;
    const int64_t s = static_cast<int64_t>(symbol) - m.cp_mode->det_base;
    if (s < 0 || !m.cp_mode->det->known(s)) return false;
    out = m.cp_mode->det->provisional(s);
    return true;
}

AirStreamFrameReport AirStreamDecoder::feedFrame(uint64_t Z, uint32_t f, const ComplexSample* cells,
                                                 const float* noise_var, LinkDepacketizer& sink) {
    Impl& m = *impl_;
    AirStreamFrameReport rep;
    if (!m.ok || f >= kAirSuperframeFrames || !cells || !noise_var) return rep;
    const uint64_t A = Z * kAirSuperframeFrames + f;
    if (m.started && A < m.A_next) return rep;
    m.sink = &sink;
    m.rep = &rep;
    if (!m.started) {
        m.started = true;
        m.tuning = true;
        m.A_next = A;
        m.Q0 = A * m.SD;
        m.cp_valid = false;
        m.ap_valid = false;
        m.a_unit = -1;
        m.cp_conv = nullptr;
    } else if (A > m.A_next) {
        rep.frames_missing = static_cast<uint32_t>(std::min<uint64_t>(A - m.A_next, 0xFFFFFFFFu));
        m.st.frames_missing += A - m.A_next;
        for (uint64_t g = m.A_next; g < A; ++g)
            if (!m.feedOne(g, nullptr, nullptr, false)) { m.flushLost(); return rep; }
    }
    if (!m.feedOne(A, cells, noise_var, true)) { m.flushLost(); return rep; }
    m.A_next = A + 1;
    ++m.st.frames;
    rep.accepted = true;
    m.flushLost();
    return rep;
}


// =========================================================================
// Layered modes
// =========================================================================

namespace {

/** The mode of each layer: the mode itself and none for a uniform one. */
struct LayerModes {
    bool    defined = false;
    int     alpha = 0;      ///< 0: uniform
    uint8_t strong = 0, weak = 0;
};

LayerModes layerModes(uint8_t mode) {
    LayerModes r;
    const LinkMode* m = linkMode(mode);
    if (!m) return r;
    r.defined = true;
    r.alpha = m->hierarchy;
    r.strong = r.alpha ? m->hp_mode : mode;
    r.weak = r.alpha ? m->lp_mode : mode;
    return r;
}

AirStreamConfig strongConfig(AirStreamConfig c) {
    const LayerModes l = layerModes(c.mode);
    if (l.defined) c.mode = l.strong;
    c.layer = 0;
    return c;
}

AirStreamConfig weakConfig(AirStreamConfig c, uint8_t weak_mode) {
    c.mode = weak_mode;
    c.interleaver_seed = airWeakLayerSeed(c.interleaver_seed);
    c.layer = 1;
    return c;
}

} // namespace

struct AirLayeredEncoder::Impl {
    AirStreamConfig cfg;
    AirStreamEncoder hp;
    std::unique_ptr<AirStreamEncoder> lp;
    std::string why;
    bool ok = false, started = false;
    uint8_t cur = 0, pend = 0;
    bool has_pend = false;
    uint64_t pend_Z = 0;
    size_t SD = 0;
    ComplexBuf hc, lc;

    explicit Impl(const AirStreamConfig& c) : cfg(c), hp(strongConfig(c)), cur(c.mode) {}

    bool makeWeak(uint8_t weak_mode) {
        if (lp) return true;
        lp = std::make_unique<AirStreamEncoder>(weakConfig(cfg, weak_mode));
        if (lp->ok()) return true;
        why = lp->reason();
        lp.reset();
        return false;
    }
    uint8_t nextMode() const {
        return (has_pend && hp.nextFrame() == 0 && hp.nextSuperframe() == pend_Z) ? pend : cur;
    }
};

AirLayeredEncoder::AirLayeredEncoder(const AirStreamConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {
    Impl& m = *impl_;
    const LayerModes l = layerModes(cfg.mode);
    if (!m.hp.ok()) { m.why = m.hp.reason(); return; }
    m.SD = static_cast<size_t>(m.hp.frame().cells_per_frame);
    m.hc.assign(m.SD, ComplexSample{});
    m.lc.assign(m.SD, ComplexSample{});
    m.ok = l.alpha == 0 || m.makeWeak(l.weak);
}

AirLayeredEncoder::~AirLayeredEncoder() = default;

bool AirLayeredEncoder::ok() const { return impl_->ok; }
const std::string& AirLayeredEncoder::reason() const { return impl_->why; }
const AirFrame& AirLayeredEncoder::frame() const { return impl_->hp.frame(); }
uint8_t AirLayeredEncoder::currentMode() const { return impl_->nextMode(); }
bool AirLayeredEncoder::layered() const { return layerModes(impl_->nextMode()).alpha != 0; }
const AirStreamEncoder& AirLayeredEncoder::strong() const { return impl_->hp; }
const AirStreamEncoder* AirLayeredEncoder::weak() const { return impl_->lp.get(); }

size_t AirLayeredEncoder::framesUntilSent() const {
    const Impl& m = *impl_;
    size_t n = m.hp.framesUntilSent();
    if (m.lp && layered()) n = std::max(n, m.lp->framesUntilSent());
    return n;
}

bool AirLayeredEncoder::start(uint64_t Z, uint32_t f) {
    return impl_->ok && start(Z, f, impl_->nextMode());
}

bool AirLayeredEncoder::start(uint64_t Z, uint32_t f, uint8_t mode) {
    Impl& m = *impl_;
    const LayerModes l = layerModes(mode);
    if (!m.ok || !l.defined || f >= kAirSuperframeFrames) return false;
    if (l.alpha && !m.makeWeak(l.weak)) return false;
    if (!m.hp.start(Z, f, l.strong)) { m.why = m.hp.reason(); return false; }
    if (l.alpha && !m.lp->start(Z, f, l.weak)) { m.why = m.lp->reason(); return false; }
    m.cur = mode;
    m.has_pend = false;
    m.started = true;
    return true;
}

bool AirLayeredEncoder::scheduleModeChange(uint8_t mode, uint64_t& Z_effective) {
    Impl& m = *impl_;
    const LayerModes to = layerModes(mode), from = layerModes(m.cur);
    if (!m.ok || !m.started || m.has_pend || !to.defined) return false;
    if (to.alpha && !m.makeWeak(to.weak)) return false;
    uint64_t Z = 0;
    if (!m.hp.scheduleModeChange(to.strong, Z)) { m.why = m.hp.reason(); return false; }
    if (to.alpha && from.alpha) {
        uint64_t Zw = 0;
        if (!m.lp->scheduleModeChange(to.weak, Zw)) { m.why = m.lp->reason(); return false; }
    } else if (to.alpha) {
        // The weak layer begins there like a new transmitter.
        if (!m.lp->start(Z, 0, to.weak)) { m.why = m.lp->reason(); return false; }
    } else if (from.alpha) {
        if (!m.lp->scheduleEnd(Z)) { m.why = m.lp->reason(); return false; }
    }
    m.pend = mode;
    m.pend_Z = Z;
    m.has_pend = true;
    Z_effective = Z;
    return true;
}

bool AirLayeredEncoder::canCancelModeChange() const {
    const Impl& m = *impl_;
    return m.has_pend && m.hp.canCancelModeChange();
}

bool AirLayeredEncoder::cancelModeChange() {
    Impl& m = *impl_;
    if (!canCancelModeChange()) return false;
    // The layers lay out the same periods at the same frames, so the weak one
    // can go back whenever the strong one can. One that was to begin with the
    // change is started anew by the next layered mode.
    if (layerModes(m.cur).alpha &&
        !(layerModes(m.pend).alpha ? m.lp->cancelModeChange() : m.lp->cancelEnd()))
        return false;
    m.hp.cancelModeChange();
    m.has_pend = false;
    return true;
}

bool AirLayeredEncoder::emitFrame(uint64_t Z, uint32_t f, LinkPacketizer& strong, LinkPacketizer& weak,
                                  ComplexSample* out) {
    Impl& m = *impl_;
    if (!m.ok || !m.started || !out || Z != m.hp.nextSuperframe() || f != m.hp.nextFrame()) return false;
    if (m.has_pend && Z >= m.pend_Z) {
        m.cur = m.pend;
        m.has_pend = false;
    }
    const LayerModes l = layerModes(m.cur);
    strong.setLayered(l.alpha != 0);
    weak.setLayered(true);
    if (!l.alpha) return m.hp.emitFrame(Z, f, strong, out);
    if (!m.hp.emitFrame(Z, f, strong, m.hc.data())) return false;
    if (!m.lp->emitFrame(Z, f, weak, m.lc.data())) return false;
    layerJoin(m.hc.data(), m.lc.data(), l.alpha, out, m.SD);
    return true;
}

struct AirLayeredDecoder::Impl {
    AirStreamConfig cfg;
    AirStreamDecoder hp;
    std::unique_ptr<AirStreamDecoder> lp;
    std::string why;
    bool ok = false, det_en = true, erasures = false;
    struct Entry { uint64_t Z; uint8_t mode; };
    std::vector<Entry> sched;      ///< (first superframe, mode), ascending
    size_t SD = 0, D = 0, S = 0;
    bool started = false, weak_on = false;
    bool weak_wanted = true, weak_asked = true;
    uint64_t A_next = 0, weak_next = 0;
    std::unique_ptr<AirDetector> det[2];   ///< by alpha - 1
    int det_alpha = 0;
    int64_t det_base = 0, det_next = -1;
    uint64_t judged = 0;
    ComplexBuf yc, hc, lc, gap;
    std::vector<float> vc, gap_var;
    AirStreamDecoderStats none;

    explicit Impl(const AirStreamConfig& c) : cfg(c), hp(strongConfig(c)) {}

    uint8_t modeForZ(uint64_t Z) const {
        uint8_t m = sched.front().mode;
        for (const auto& e : sched) if (e.Z <= Z) m = e.mode;
        return m;
    }

    /** What the streams need for `l`, built off the real-time path. */
    bool prepare(const LayerModes& l) {
        if (!l.alpha) return true;
        if (!lp) {
            lp = std::make_unique<AirStreamDecoder>(weakConfig(cfg, l.weak));
            if (!lp->ok()) { why = lp->reason(); lp.reset(); return false; }
            lp->setDetectorEnabled(false);
            lp->setDecodeWithErasures(erasures);
        }
        if (!lp->prepareMode(l.weak)) { why = lp->reason(); return false; }
        auto& d = det[l.alpha - 1];
        if (!d) d = std::make_unique<AirDetector>(layerConstellation(l.alpha), cfg.plan.data_cells);
        return true;
    }

    /** One detector for both layers, on the received 16-point cells. */
    void judge(uint64_t A, int alpha) {
        AirDetector& d = *det[alpha - 1];
        const int64_t s0 = static_cast<int64_t>(A * S);
        if (det_next != s0 || det_alpha != alpha) {
            d.reset();
            det_base = s0;
            det_alpha = alpha;
        }
        for (size_t s = 0; s < S; ++s) d.push(yc.data() + s * D, vc.data() + s * D);
        det_next = s0 + static_cast<int64_t>(S);
        const int64_t first = s0 - det_base, newest = d.pushed() - 1;
        for (size_t s = 0; s < S; ++s) {
            const AirDetResult r = d.judge(first + static_cast<int64_t>(s), newest);
            if (r.state == AirDetState::Clean) continue;
            AirDetector::apply(r, yc.data() + s * D, vc.data() + s * D, D);
            judged += D;
        }
        const int64_t keep = newest - static_cast<int64_t>(S + d.windowSymbols()) - 2;
        if (keep > 0) d.release(keep);
    }

    /** The first uniform superframe in (Z_after, Z_to], or 0 when there is none. */
    uint64_t weakEnd(uint64_t Z_after, uint64_t Z_to) const {
        uint64_t end = 0;
        for (const auto& e : sched)
            if (!layerModes(e.mode).alpha && e.Z <= Z_to && (end == 0 || e.Z < end) && e.Z > Z_after) end = e.Z;
        return end;
    }
};

AirLayeredDecoder::AirLayeredDecoder(const AirStreamConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {
    Impl& m = *impl_;
    if (!m.hp.ok()) { m.why = m.hp.reason(); return; }
    m.SD = static_cast<size_t>(m.hp.frame().cells_per_frame);
    m.D = cfg.plan.data_cells;
    m.S = m.hp.frame().symbols;
    m.yc.assign(m.SD, ComplexSample{});
    m.hc.assign(m.SD, ComplexSample{});
    m.lc.assign(m.SD, ComplexSample{});
    m.gap.assign(m.SD, ComplexSample{});
    m.vc.assign(m.SD, 0.f);
    m.gap_var.assign(m.SD, std::numeric_limits<float>::infinity());
    m.sched.reserve(64);
    m.sched.push_back({0, cfg.mode});
    const LayerModes l = layerModes(cfg.mode);
    // As the first entry of the schedule, which reset() keeps.
    if (l.alpha && !m.hp.restart(l.strong)) { m.why = m.hp.reason(); return; }
    m.ok = m.prepare(l);
}

AirLayeredDecoder::~AirLayeredDecoder() = default;

bool AirLayeredDecoder::ok() const { return impl_->ok; }
const std::string& AirLayeredDecoder::reason() const { return impl_->why; }
const AirFrame& AirLayeredDecoder::frame() const { return impl_->hp.frame(); }
uint64_t AirLayeredDecoder::layeredCellsJudged() const { return impl_->judged; }
const AirStreamDecoderStats& AirLayeredDecoder::strongStats() const { return impl_->hp.stats(); }
const AirStreamDecoderStats& AirLayeredDecoder::weakStats() const {
    return impl_->lp ? impl_->lp->stats() : impl_->none;
}

void AirLayeredDecoder::setDetectorEnabled(bool on) {
    impl_->det_en = on;
    impl_->hp.setDetectorEnabled(on);
}

void AirLayeredDecoder::setDecodeWithErasures(bool on) {
    impl_->erasures = on;
    impl_->hp.setDecodeWithErasures(on);
    if (impl_->lp) impl_->lp->setDecodeWithErasures(on);
}

bool AirLayeredDecoder::setMode(uint64_t Z_from, uint8_t mode) {
    Impl& m = *impl_;
    const LayerModes l = layerModes(mode);
    if (!m.ok || !l.defined || Z_from < m.sched.back().Z) return false;
    if (!m.prepare(l)) return false;
    if (!m.hp.setMode(Z_from, l.strong, l.alpha != 0)) { m.why = m.hp.reason(); return false; }
    if (Z_from == m.sched.back().Z && m.sched.size() > 1) m.sched.back().mode = mode;
    else m.sched.push_back({Z_from, mode});
    if (m.weak_on) {
        const bool told = l.alpha ? m.lp->setMode(Z_from, l.weak, true) : m.lp->endStream(Z_from);
        // A change told too late for the running stream: it tunes in again.
        if (!told) m.weak_on = false;
    }
    return true;
}

void AirLayeredDecoder::setWeakWanted(bool on) { impl_->weak_asked = on; }

void AirLayeredDecoder::reset() {
    Impl& m = *impl_;
    m.weak_wanted = m.weak_asked;
    m.hp.reset();
    if (m.lp) m.lp->reset();
    m.sched.erase(m.sched.begin() + 1, m.sched.end());
    m.started = m.weak_on = false;
    m.det_next = -1;
}

bool AirLayeredDecoder::provisional(uint64_t symbol, AirDetResult& out) const {
    const Impl& m = *impl_;
    if (!m.det_alpha || !layerModes(m.modeForZ((m.A_next ? m.A_next - 1 : 0) / kAirSuperframeFrames)).alpha)
        return m.hp.provisional(symbol, out);
    if (!m.det_en) return false;
    const AirDetector& d = *m.det[m.det_alpha - 1];
    const int64_t s = static_cast<int64_t>(symbol) - m.det_base;
    if (s < 0 || !d.known(s)) return false;
    out = d.provisional(s);
    return true;
}

AirLayeredFrameReport AirLayeredDecoder::feedFrame(uint64_t Z, uint32_t f, const ComplexSample* cells,
                                                   const float* noise_var, LinkDepacketizer& strong,
                                                   LinkDepacketizer& weak) {
    Impl& m = *impl_;
    AirLayeredFrameReport rep;
    if (!m.ok || f >= kAirSuperframeFrames || !cells || !noise_var) return rep;
    const uint64_t A = Z * kAirSuperframeFrames + f;
    if (m.started && A < m.A_next) return rep;
    const LayerModes l = layerModes(m.modeForZ(Z));
    rep.layered = l.alpha != 0;

    // A weak layer whose end has passed: the frames that never came are fed as
    // one erased last frame, so that its codewords are accounted for.
    if (m.weak_on) {
        const uint64_t end = m.weakEnd((m.weak_next - 1) / kAirSuperframeFrames, Z);
        if (end) {
            const uint64_t last = end * kAirSuperframeFrames - 1;
            if (last >= m.weak_next)
                rep.weak = m.lp->feedFrame(end - 1, kAirSuperframeFrames - 1, m.gap.data(), m.gap_var.data(), weak);
            weak.onStreamBreak();
            m.weak_on = false;
        }
    }

    const ComplexSample* hc = cells;
    const float* hv = noise_var;
    if (l.alpha) {
        std::copy_n(cells, m.SD, m.yc.begin());
        std::copy_n(noise_var, m.SD, m.vc.begin());
        if (m.det_en && linkMode(l.strong) && airInterleaver(m.cfg.plan, airModeInfo(l.strong), AirFraming::Broadcast).kind ==
                            AirInterleaverKind::Convolutional)
            m.judge(A, l.alpha);
        layerSplit(m.yc.data(), l.alpha, m.hc.data(), m.lc.data(), m.SD);
        hc = m.hc.data();
        hv = m.vc.data();
    }

    m.hp.setCellsJudged(l.alpha != 0);
    rep.strong = m.hp.feedFrame(Z, f, hc, hv, strong);
    rep.accepted = rep.strong.accepted;
    if (!rep.accepted) return rep;
    m.started = true;
    m.A_next = A + 1;

    if (l.alpha && m.weak_wanted) {
        if (!m.weak_on) {
            m.lp->restart(l.weak);
            for (const auto& e : m.sched) {
                if (e.Z <= Z) continue;
                const LayerModes n = layerModes(e.mode);
                if (n.alpha) m.lp->setMode(e.Z, n.weak, true);
                else m.lp->endStream(e.Z);
            }
            m.weak_on = true;
        }
        rep.weak = m.lp->feedFrame(Z, f, m.lc.data(), m.vc.data(), weak);
        m.weak_next = A + 1;
    }
    rep.weak_confidence = m.lp ? m.lp->confidence() : 0.f;
    return rep;
}

} // namespace gw
