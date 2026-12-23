/**
 * @file carrier_tx.cpp
 * @brief CarrierTx: queued packets to complex-baseband frames (carrier_link.hpp).
 */
#include "carrier_link.hpp"

#include "air_stream.hpp"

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
    AirPilotSigns     signs;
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
        : cfg(c), mod(m), pk(p), stats(st), enc(streamConfig(c)),
          signs(c.air.pilots, wordOf(c.tx_mode), 0) {
        if (!enc.ok()) throw std::invalid_argument(enc.reason());
        mod.setPilotSignSource(signs.source());
        cells.assign(static_cast<size_t>(cfg.air.frame.cells_per_frame), ComplexSample(0.f, 0.f));
        ComplexBuf scratch;
        scratch.reserve(carrierPreambleSamples(cfg));
        mod.appendPreamble(cfg.air.preamble_long_syms, carrierPreambleShortSamples(cfg), scratch);
        mod.beginFrame();
        mod.modulateSymbols(cells.data(), cells.size(), body);
        startAt(AirTxPosition{}, cfg.tx_mode);
    }

    // The stream starts (again) at `at` in `mode`. What was pulled and not yet
    // sent is dropped, and so is a pending cyclic postfix.
    void startAt(AirTxPosition at, uint8_t mode) {
        if (!enc.start(at.superframe, at.frame, mode))
            throw std::logic_error("CarrierTx: the stream encoder refused the start: " + enc.reason());
        mod.reset();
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
        const size_t queued = pk.queuedBytes();
        if (!enc.emitFrame(Z, f, pk, cells.data()))
            throw std::logic_error("CarrierTx::emitFrame: the stream encoder refused the frame");
        const AirStreamEncoderStats& now = enc.stats();

        if (word != signs.word()) signs.setWord(word);
        signs.setFrame(f);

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
        const uint64_t taken = queued - pk.queuedBytes();
        stats.payload_bytes += taken;
        stats.padding_bytes += data - taken;
        stats.codewords     += containers;
        stats.filler_cells  += now.filler_cells - was.filler_cells;
        stats.flush_cells   += now.flush_cells - was.flush_cells;
        ++stats.frames;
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

    // What the stream transmitter cannot do yet refuses, so that no caller
    // takes a change or a restart for done.
    void requireHeaderFrames(const char* method) const {
        if (cfg.air.on)
            throw std::logic_error(std::string("CarrierTx::") + method +
                                   ": the transmitter of the stream air interface does not do this yet.");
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

int CarrierTx::pendingMode() const {
    impl_->requireHeaderFrames("pendingMode");
    return -1;
}

uint64_t CarrierTx::pendingSuperframe() const {
    impl_->requireHeaderFrames("pendingSuperframe");
    return 0;
}

bool CarrierTx::restart(AirTxPosition, int) {
    impl_->requireHeaderFrames("restart");
    return false;
}

uint64_t CarrierTx::superframe() const {
    return impl_->air ? impl_->air->enc.nextSuperframe() : 0;
}

bool CarrierTx::setMode(uint8_t mode) {
    impl_->requireHeaderFrames("setMode");
    if (!linkFrameGeometry(impl_->cfg.frame, mode).ok) return false;
    impl_->mode = mode;
    return true;
}

uint8_t CarrierTx::mode() const { return impl_->air ? impl_->air->enc.currentMode() : impl_->mode; }

void CarrierTx::markDiscontinuity() {
    impl_->requireHeaderFrames("markDiscontinuity");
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
