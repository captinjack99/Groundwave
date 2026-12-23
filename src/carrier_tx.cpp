/**
 * @file carrier_tx.cpp
 * @brief CarrierTx: queued packets to complex-baseband frames (carrier_link.hpp).
 */
#include "carrier_link.hpp"

#include "air_stream.hpp"

#include <array>
#include <stdexcept>
#include <string>

namespace gw {

namespace {

// The transmitter of the stream air interface: the cells of AirStreamEncoder,
// pilots that carry the mode word and the frame counter, and the padded
// preamble before every frame with f mod P_pre = 0. The position on the air is
// the encoder's. It drives the modulator and the packet queue of its owner.
struct StreamTx {
    const CarrierLinkConfig& cfg;
    OFDMModulator&    mod;
    LinkPacketizer&   pk;
    CarrierTxStats&   stats;
    AirStreamEncoder  enc;
    // The pilot signs of every word that may go on the air, each built when its
    // mode is asked for, so that the frame on which the word changes only has
    // to point at another one.
    std::array<std::unique_ptr<AirPilotSigns>, 256> words;
    AirPilotSigns*    signs = nullptr;   // those of the frame being modulated
    // A mode change in the making. The encoder holds one, `pending`, for the
    // superframe `pending_Z`; a later request waits in `queued` until that one
    // is on the air. `held` is true while the encoder is still to be told of
    // `pending`, after a jump over a hole.
    int      pending   = -1;
    uint64_t pending_Z = 0;
    int      queued    = -1;
    bool     held      = false;
    bool     fresh     = true;   // nothing emitted since the last start
    ComplexBuf        cells;   // the data cells of one frame
    ComplexBuf        body;    // its symbols; modulateSymbols() replaces it

    static AirStreamConfig streamConfig(const CarrierLinkConfig& c) {
        AirStreamConfig sc;
        sc.plan             = c.air.plan;
        sc.mode             = c.tx_mode;
        sc.interleaver_seed = c.air.interleaver_seed;
        sc.P_pre            = c.air.preamble_every_frames;
        return sc;
    }

    static uint8_t wordOf(uint8_t mode) { return airWordEncode(mode, 0); }

    // Everything emitFrame needs of its own is allocated here. One frame and
    // one preamble go through the modulator so that the buffers it keeps have
    // their size (the padded preamble is built once and cached).
    StreamTx(const CarrierLinkConfig& c, OFDMModulator& m, LinkPacketizer& p, CarrierTxStats& st)
        : cfg(c), mod(m), pk(p), stats(st), enc(streamConfig(c)) {
        if (!enc.ok()) throw std::invalid_argument(enc.reason());
        prepare(c.tx_mode);
        signs = words[wordOf(c.tx_mode)].get();
        mod.setPilotSignSource([this](uint32_t s, std::vector<float>& out) { signs->fill(s, out); });
        cells.assign(static_cast<size_t>(cfg.air.frame.cells_per_frame), ComplexSample(0.f, 0.f));
        ComplexBuf scratch;
        scratch.reserve(carrierPreambleSamples(cfg));
        mod.appendPreamble(cfg.air.preamble_long_syms, carrierPreambleShortSamples(cfg), scratch);
        mod.beginFrame();
        mod.modulateSymbols(cells.data(), cells.size(), body);
        startAt(AirTxPosition{}, cfg.tx_mode);
    }

    void prepare(uint8_t mode) {
        std::unique_ptr<AirPilotSigns>& w = words[wordOf(mode)];
        if (!w) w = std::make_unique<AirPilotSigns>(cfg.air.pilots, wordOf(mode), 0);
    }

    // The stream starts (again) at `at` in `mode`. What was pulled and not yet
    // sent is dropped, and so are a pending cyclic postfix and mode change.
    void startAt(AirTxPosition at, uint8_t mode) {
        prepare(mode);
        if (!enc.start(at.superframe, at.frame, mode))
            throw std::logic_error("CarrierTx: the stream encoder refused the start: " + enc.reason());
        mod.reset();
        pending = queued = -1;
        held = false;
        fresh = true;
    }

    // Tell the encoder of a change. It names the superframe.
    bool schedule(uint8_t mode) {
        uint64_t Z = 0;
        if (!enc.scheduleModeChange(mode, Z)) return false;
        pending   = mode;
        pending_Z = Z;
        return true;
    }
    void mustSchedule(uint8_t mode) {
        if (!schedule(mode))
            throw std::logic_error("CarrierTx: the stream encoder refused the mode change: " + enc.reason());
    }

    // `mode` can be sent (the caller has asked).
    bool setMode(uint8_t mode) {
        prepare(mode);
        if (pending >= 0) {
            queued = mode == pending ? -1 : mode;
            return true;
        }
        if (mode == enc.currentMode()) return true;
        if (fresh) {
            startAt({enc.nextSuperframe(), enc.nextFrame()}, mode);
            return true;
        }
        return schedule(mode);
    }

    // The mode asked for last.
    uint8_t latestMode() const {
        if (queued >= 0) return static_cast<uint8_t>(queued);
        if (pending >= 0) return static_cast<uint8_t>(pending);
        return enc.currentMode();
    }

    // A hole in the sample stream: the next frame needs a preamble. Where one
    // is due anyway the stream runs on. Elsewhere it starts again at the next
    // preamble slot, keeping a change that was asked for.
    void markDiscontinuity() {
        const uint32_t P_pre = cfg.air.preamble_every_frames;
        const uint32_t f = enc.nextFrame();
        if (f % P_pre == 0) {
            mod.reset();
            return;
        }
        const uint64_t A = enc.nextSuperframe() * kAirSuperframeFrames + f - f % P_pre + P_pre;
        const AirTxPosition at{A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames)};
        const int was_pending = pending, was_queued = queued;
        const uint64_t was_Z = pending_Z;
        const bool due = was_pending >= 0 && was_Z <= at.superframe;   // the jump reaches it
        startAt(at, due ? static_cast<uint8_t>(was_pending) : enc.currentMode());
        const int next = due ? was_queued : was_pending;
        if (next < 0) return;
        queued = due ? -1 : was_queued;
        if (!due && was_Z == at.superframe + 1) {
            mustSchedule(static_cast<uint8_t>(next));
        } else {
            // Told now, the encoder would take the superframe after this one.
            // Told after the first frame, it takes the one after that.
            pending   = next;
            pending_Z = at.superframe + 2;
            held      = true;
        }
    }

    bool preambleDue() const { return enc.nextFrame() % cfg.air.preamble_every_frames == 0; }

    size_t nextFrameSamples() const {
        return carrierFrameSamples(cfg) + (preambleDue() ? carrierPreambleSamples(cfg) : 0);
    }

    size_t emitFrame(ComplexBuf& out) {
        const uint64_t Z = enc.nextSuperframe();
        const uint32_t f = enc.nextFrame();
        // Read before the encoder moves on: the mode of this frame, not of the
        // one after it.
        const uint8_t word = wordOf(enc.currentMode());
        const bool pre = preambleDue();
        const size_t expected = nextFrameSamples();

        const AirStreamEncoderStats was = enc.stats();
        const size_t before = pk.queuedBytes();
        if (!enc.emitFrame(Z, f, pk, cells.data()))
            throw std::logic_error("CarrierTx::emitFrame: the stream encoder refused the frame");
        const AirStreamEncoderStats& now = enc.stats();

        fresh = false;
        signs = words[word].get();
        if (!signs) throw std::logic_error("CarrierTx::emitFrame: no pilot signs for the frame's word");
        signs->setFrame(f);

        const size_t start = out.size();
        if (pre) {
            mod.appendPreamble(cfg.air.preamble_long_syms, carrierPreambleShortSamples(cfg), out);
            ++stats.preambles;
        }
        mod.beginFrame();   // the pilot signs count the symbols of the frame
        mod.modulateSymbols(cells.data(), cells.size(), body);
        out.insert(out.end(), body.begin(), body.end());
        const size_t added = out.size() - start;
        if (added != expected)
            throw std::logic_error("CarrierTx::emitFrame: the modulator produced an unexpected sample count");

        const uint64_t containers = now.containers - was.containers;
        const uint64_t data = now.container_bytes - was.container_bytes - containers * kLinkContainerOverhead;
        const uint64_t taken = before - pk.queuedBytes();
        stats.payload_bytes += taken;
        stats.padding_bytes += data - taken;
        stats.codewords     += containers;
        stats.filler_cells  += now.filler_cells - was.filler_cells;
        stats.flush_cells   += now.flush_cells - was.flush_cells;
        ++stats.frames;

        if (held) {
            held = false;
            mustSchedule(static_cast<uint8_t>(pending));
        } else if (pending >= 0 && Z >= pending_Z) {
            // The change is on the air; a request that waited for it goes next.
            pending = -1;
            if (queued >= 0) mustSchedule(static_cast<uint8_t>(queued));
            queued = -1;
        }
        return added;
    }
};

}  // namespace

struct CarrierTx::Impl {
    CarrierLinkConfig    cfg;
    SubcarrierAllocation alloc;
    OFDMModulator        mod;
    LinkFrameEncoder     enc;
    LinkPacketizer       pk;
    CarrierTxStats       stats;
    uint8_t  mode          = 0;
    uint8_t  counter       = 0;   // 6-bit counter of the next frame
    bool     need_preamble = true;
    uint32_t since_preamble = 0;  // frames sent since (and including) the last preamble frame
    // Set when cfg.air.on: every method that depends on the frame format goes
    // to it, and the header-frame members above are not used.
    std::unique_ptr<StreamTx> air;

    explicit Impl(const CarrierLinkConfig& c)
        : cfg(c), alloc(computeAllocation(c.ofdm)), mod(c.ofdm), enc(c.frame),
          mode(c.tx_mode) {
        if (cfg.air.on) air = std::make_unique<StreamTx>(cfg, mod, pk, stats);
    }

    bool preambleDue() const {
        if (need_preamble) return true;
        return cfg.preamble_every_frames > 0 &&
               since_preamble >= cfg.preamble_every_frames;
    }
};

CarrierTx::CarrierTx(const CarrierLinkConfig& cfg) {
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) throw std::invalid_argument(why);
    impl_ = std::make_unique<Impl>(cfg);
}

CarrierTx::~CarrierTx() = default;

bool CarrierTx::push(uint8_t stream, const uint8_t* data, size_t len) {
    if (stream > 6) return false;
    // A bounded queue: a producer that outruns a stopped or slow transmitter
    // is refused, not left to grow memory (kLinkMaxQueuedBytes, with the
    // 4 bytes of header and CRC a packet adds).
    if (len > kLinkMaxPacketBytes ||
        impl_->pk.queuedBytes() + len + 2 + kLinkPacketCrcBytes > kLinkMaxQueuedBytes)
        return false;
    return impl_->pk.push(stream, data, len);
}

size_t CarrierTx::queuedBytes() const { return impl_->pk.queuedBytes(); }

size_t CarrierTx::framePayloadBytes() const {
    if (impl_->air) return impl_->air->enc.nextFramePayloadBytes();
    return linkFrameGeometry(impl_->cfg.frame, impl_->mode).payload_bytes_per_frame;
}

// With the header frames every byte pulled is on the air when emitFrame
// returns, no mode ever waits, and there is no superframe.
size_t CarrierTx::framesUntilSent() const {
    if (impl_->air) return impl_->air->enc.framesUntilSent();
    return 0;
}

int CarrierTx::pendingMode() const { return impl_->air ? impl_->air->pending : -1; }

uint64_t CarrierTx::pendingSuperframe() const {
    return impl_->air && impl_->air->pending >= 0 ? impl_->air->pending_Z : 0;
}

bool CarrierTx::restart(AirTxPosition at, int mode) {
    if (!impl_->air) return false;
    StreamTx& t = *impl_->air;
    if (at.frame >= kAirSuperframeFrames || at.frame % impl_->cfg.air.preamble_every_frames != 0) return false;
    if (mode != -1 &&
        (mode < 0 || mode > 255 || !carrierModeProblem(impl_->cfg, static_cast<uint8_t>(mode)).empty()))
        return false;
    t.startAt(at, mode == -1 ? t.latestMode() : static_cast<uint8_t>(mode));
    ++impl_->stats.restarts;
    return true;
}

uint64_t CarrierTx::superframe() const {
    return impl_->air ? impl_->air->enc.nextSuperframe() : 0;
}

bool CarrierTx::setMode(uint8_t mode) {
    if (impl_->air)
        return carrierModeProblem(impl_->cfg, mode).empty() && impl_->air->setMode(mode);
    if (!linkFrameGeometry(impl_->cfg.frame, mode).ok) return false;
    impl_->mode = mode;
    return true;
}

uint8_t CarrierTx::mode() const { return impl_->air ? impl_->air->enc.currentMode() : impl_->mode; }

void CarrierTx::markDiscontinuity() {
    if (impl_->air) {
        impl_->air->markDiscontinuity();
        return;
    }
    impl_->need_preamble = true;
    // A pending cyclic postfix belongs to a signal that is no longer
    // contiguous with what follows.
    impl_->mod.reset();
}

bool CarrierTx::nextFrameHasPreamble() const {
    return impl_->air ? impl_->air->preambleDue() : impl_->preambleDue();
}

size_t CarrierTx::nextFrameSamples() const {
    if (impl_->air) return impl_->air->nextFrameSamples();
    return carrierFrameSamples(impl_->cfg) +
           (impl_->preambleDue() ? carrierPreambleSamples(impl_->cfg) : 0);
}

size_t CarrierTx::emitFrame(ComplexBuf& out) {
    Impl& s = *impl_;
    if (s.air) return s.air->emitFrame(out);
    const LinkFrameGeometry g = linkFrameGeometry(s.cfg.frame, s.mode);
    if (!g.ok)
        throw std::logic_error("CarrierTx::emitFrame: frame geometry no longer fits: " + g.reason);

    const size_t before_q = s.pk.queuedBytes();
    ComplexBuf cells;
    if (!s.enc.encodeFrame(s.mode, s.counter, s.pk, cells))
        throw std::logic_error("CarrierTx::emitFrame: the frame encoder refused a frame that fits");
    if (cells.size() != g.cells)
        throw std::logic_error("CarrierTx::emitFrame: the frame encoder returned a wrong cell count");

    const size_t start = out.size();
    const bool pre = s.preambleDue();
    if (pre) {
        const ComplexBuf p = s.mod.generatePreamble(s.cfg.frame.preamble_long_syms);
        out.insert(out.end(), p.begin(), p.end());
        s.since_preamble = 0;
        s.need_preamble  = false;
        ++s.stats.preambles;
    }
    ComplexBuf body;   // modulateSymbols() replaces its output buffer
    s.mod.beginFrame();   // the frame's first symbol (the PLS) is symbol 0 of the pilot polarity
    s.mod.modulateSymbols(cells.data(), cells.size(), body);
    out.insert(out.end(), body.begin(), body.end());
    const size_t added = out.size() - start;
    if (added != carrierFrameSamples(s.cfg) + (pre ? carrierPreambleSamples(s.cfg) : 0))
        throw std::logic_error("CarrierTx::emitFrame: the modulator produced an unexpected sample count");

    const size_t taken = before_q - s.pk.queuedBytes();
    s.stats.payload_bytes += taken;
    s.stats.padding_bytes += g.codewords * g.payload_bytes_per_codeword - taken;
    s.stats.codewords     += g.codewords;
    ++s.stats.frames;
    ++s.since_preamble;
    s.counter = static_cast<uint8_t>((s.counter + 1) & 0x3F);
    return added;
}

void CarrierTx::reset() {
    Impl& s = *impl_;
    s.mod.reset();
    s.enc.reset();
    s.pk.clear();
    s.stats = CarrierTxStats{};
    s.mode = s.cfg.tx_mode;
    s.counter = 0;
    s.need_preamble = true;
    s.since_preamble = 0;
    if (s.air) s.air->startAt(AirTxPosition{}, s.cfg.tx_mode);
}

const CarrierLinkConfig&    CarrierTx::config() const { return impl_->cfg; }
const SubcarrierAllocation& CarrierTx::allocation() const { return impl_->alloc; }
const CarrierTxStats&       CarrierTx::stats() const { return impl_->stats; }
uint8_t                     CarrierTx::frameCounter() const {
    return impl_->air ? static_cast<uint8_t>(impl_->air->enc.nextFrame()) : impl_->counter;
}

void CarrierTx::setPAPRReducer(PAPRReducer* reducer) { impl_->mod.setPAPRReducer(reducer); }

} // namespace gw
