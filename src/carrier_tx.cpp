/**
 * @file carrier_tx.cpp
 * @brief CarrierTx: queued packets to complex-baseband frames (carrier_link.hpp).
 */
#include "carrier_link.hpp"

#include <stdexcept>
#include <string>

namespace gw {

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

    explicit Impl(const CarrierLinkConfig& c)
        : cfg(c), alloc(computeAllocation(c.ofdm)), mod(c.ofdm), enc(c.frame),
          mode(c.tx_mode) {}

    // The transmitter of the stream air interface is not built yet: whatever
    // depends on the frame format refuses, so no frame with a header goes out
    // under a configuration that says otherwise.
    void requireHeaderFrames(const char* method) const {
        if (cfg.air.on)
            throw std::logic_error(std::string("CarrierTx::") + method +
                                   ": the transmitter of the stream air interface is not built yet.");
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
    impl_->requireHeaderFrames("framePayloadBytes");
    return linkFrameGeometry(impl_->cfg.frame, impl_->mode).payload_bytes_per_frame;
}

// With the header frames every byte pulled is on the air when emitFrame
// returns, no mode ever waits, and there is no superframe.
size_t CarrierTx::framesUntilSent() const {
    impl_->requireHeaderFrames("framesUntilSent");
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
    impl_->requireHeaderFrames("superframe");
    return 0;
}

bool CarrierTx::setMode(uint8_t mode) {
    impl_->requireHeaderFrames("setMode");
    if (!linkFrameGeometry(impl_->cfg.frame, mode).ok) return false;
    impl_->mode = mode;
    return true;
}

uint8_t CarrierTx::mode() const { return impl_->mode; }

void CarrierTx::markDiscontinuity() {
    impl_->requireHeaderFrames("markDiscontinuity");
    impl_->need_preamble = true;
    // A pending cyclic postfix belongs to a signal that is no longer
    // contiguous with what follows.
    impl_->mod.reset();
}

bool CarrierTx::nextFrameHasPreamble() const {
    impl_->requireHeaderFrames("nextFrameHasPreamble");
    return impl_->preambleDue();
}

size_t CarrierTx::nextFrameSamples() const {
    impl_->requireHeaderFrames("nextFrameSamples");
    return carrierFrameSamples(impl_->cfg) +
           (impl_->preambleDue() ? carrierPreambleSamples(impl_->cfg) : 0);
}

size_t CarrierTx::emitFrame(ComplexBuf& out) {
    Impl& s = *impl_;
    s.requireHeaderFrames("emitFrame");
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
}

const CarrierLinkConfig&    CarrierTx::config() const { return impl_->cfg; }
const SubcarrierAllocation& CarrierTx::allocation() const { return impl_->alloc; }
const CarrierTxStats&       CarrierTx::stats() const { return impl_->stats; }
uint8_t                     CarrierTx::frameCounter() const { return impl_->counter; }

void CarrierTx::setPAPRReducer(PAPRReducer* reducer) { impl_->mod.setPAPRReducer(reducer); }

} // namespace gw
