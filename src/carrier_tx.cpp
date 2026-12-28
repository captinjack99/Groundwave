/**
 * @file carrier_tx.cpp
 * @brief CarrierTx: queued packets to complex-baseband frames (carrier_link.hpp).
 */
#include "carrier_link.hpp"

#include "air_control.hpp"
#include "air_stream.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace gw {

namespace {

// Payload bytes of one interleaving unit of uniform mode `base`, and its time
// on the air.
struct LayerUnit {
    size_t bytes = 0;
    double seconds = 0.0;
};

LayerUnit layerUnit(const AirPlan& plan, uint8_t base) {
    const AirModeInfo info = airModeInfo(base);
    const AirInterleaver il = airInterleaver(plan, info, AirFraming::Broadcast);
    const uint64_t words = il.robust ? 1u : il.K_b;
    LayerUnit u;
    u.bytes = static_cast<size_t>(words * (info.B_full + kAirContainerOverheadBytes - kLinkContainerOverhead));
    u.seconds = airCellsToSeconds(plan, words * info.C);
    return u;
}

// The frames of a CarrierTx: the cells of AirLayeredEncoder,
// pilots that carry the mode word and the frame counter, and the padded
// preamble before the frames cfg.air.preambles names, and before the first of a
// transmission. The position on the air is
// the encoder's. It drives the modulator and the two packet queues of its owner.
struct StreamTx {
    const CarrierLinkConfig& cfg;
    OFDMModulator&    mod;
    LinkPacketizer&   pk;     // the strong layer's, and a uniform mode's
    LinkPacketizer&   weak;   // the weak layer's
    CarrierTxStats&   stats;
    AirLayeredEncoder enc;
    // The pilot signs of every word that may go on the air, each built when its
    // mode is asked for, so that the frame on which the word changes only has
    // to point at another one.
    std::array<std::unique_ptr<AirPilotSigns>, 256> words;
    AirPilotSigns*    signs = nullptr;   // those of the frame being modulated
    // A mode change in the making. The encoder holds one, `pending`, for the
    // superframe `pending_Z`; a later request takes its place while no listener
    // has been told of it, and then waits in `queued` until that one is on the air. `held` is true while the encoder is still to be told of
    // `pending`, after a jump over a hole.
    int      pending   = -1;
    uint64_t pending_Z = 0;
    int      queued    = -1;
    bool     held      = false;
    // True until a frame goes out after a start: a request then applies at
    // once. A start that puts an announced change into force clears it.
    bool     fresh     = true;
    bool     begun     = false;  // a frame has gone out since the last start
    // The announcement of a change. `copies` messages naming `copies_mode` have
    // left the slot; 0 again once a change is on the air. A listener may hold
    // any one of them and cannot be told to forget it.
    bool      announce    = false;
    uint32_t  copies      = 0;
    uint8_t   copies_mode = 0;
    int       air_mode    = -1;   // that of the last frame emitted
    // The service descriptor. `slot_describes`: what waits in the slot is one
    // of its messages. The next is due once `desc_wait` more frames are out.
    // `desc_msg` is the one being sent, kept until its header has left.
    ServiceDescriptorWriter desc;
    std::vector<uint8_t> desc_msg;
    bool      slot_describes = false;
    uint32_t  desc_wait   = 0;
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
    StreamTx(const CarrierLinkConfig& c, OFDMModulator& m, LinkPacketizer& p, LinkPacketizer& w,
             CarrierTxStats& st)
        : cfg(c), mod(m), pk(p), weak(w), stats(st), enc(streamConfig(c)) {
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
        begun = false;
        start_pre = true;
        // What waits in the slot was written for the old schedule.
        pk.clearService();
        desc_wait = 0;
        desc.rewind();
        desc_msg.clear();
        describe();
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

    // The same right after a start, before its first frame. A start inside a
    // superframe leaves only the rest of it to announce the change in, perhaps
    // no frame that carries a copy: the change then waits for the superframe
    // after the next one, as after a hole.
    void scheduleAfterStart(uint8_t mode) {
        if (nextFrame() == 0) {
            mustSchedule(mode);
            return;
        }
        pending   = mode;
        pending_Z = nextSuperframe() + 2;
        held      = true;
    }

    // The pending change can be taken back: changes are announced, no copy of
    // this one's announcement has left, and no cell depends on it.
    bool canWithdraw() const {
        return pending >= 0 && announce && copies == 0 && (held || enc.canCancelModeChange());
    }

    // `mode` can be sent (the caller has asked).
    bool setMode(uint8_t mode) {
        prepare(mode);
        if (pending >= 0) {
            if (mode == pending || !canWithdraw()) {
                queued = mode == pending ? -1 : mode;
                return true;
            }
            if (!held && !enc.cancelModeChange())
                throw std::logic_error("CarrierTx: the stream encoder kept a mode change it could take back");
            held = false;
            pending = queued = -1;
            dropCopy();
        }
        if (mode == enc.currentMode()) return true;
        if (fresh) {
            startAt({nextSuperframe(), nextFrame()}, mode);
            return true;
        }
        if (!begun) scheduleAfterStart(mode);
        else if (!schedule(mode)) return false;
        arm();
        return true;
    }

    // Put the service slot right for the next frame. It holds a copy of the
    // announcement before every kCarrierAnnounceEveryFrames-th frame of the
    // superframe before the change, and nothing from the change on: a header
    // that left in the target superframe would name the one after it. Called
    // after whatever moves the position or the schedule, so that the message
    // is already waiting when framePayloadBytes() is asked about that frame.
    uint64_t nextSuperframe() const { return enc.strong().nextSuperframe(); }
    uint32_t nextFrame() const { return enc.strong().nextFrame(); }

    void arm() {
        armChange();
        describe();
    }

    // Take a copy of the announcement out of the slot. A message of the
    // descriptor stays.
    void dropCopy() {
        if (!slot_describes) pk.clearService();
    }

    // Put a message of the descriptor in the slot, if one is due and the slot is
    // free. A copy of an announcement that comes takes its place, and it is due
    // again as soon as that has left.
    void describe() {
        if (desc.descriptor().empty() || desc_wait > 0 || pk.serviceWaiting()) return;
        if (desc_msg.empty())
            desc_msg = desc.next(carrierDescriptorPlan(cfg, enc.currentMode(), desc).max_bytes);
        if (!pk.pushService(desc_msg.data(), desc_msg.size()))
            throw std::logic_error("CarrierTx: the service descriptor was refused");
        slot_describes = true;
    }

    bool setDescriptor(const ServiceDescriptor& d) {
        const uint8_t was = desc.tag();
        const bool had = !desc.descriptor().empty();
        if (!desc.set(d)) return false;
        if (had == !desc.descriptor().empty() && desc.tag() == was) return true;
        if (slot_describes) pk.clearService();
        desc_msg.clear();
        desc_wait = 0;
        describe();
        return true;
    }

    void armChange() {
        if (pending < 0) return;
        const uint64_t Z = nextSuperframe();
        if (Z >= pending_Z) {
            dropCopy();
            return;
        }
        if (!announce || Z + 1 != pending_Z || nextFrame() % kCarrierAnnounceEveryFrames != 0 ||
            (pk.serviceWaiting() && !slot_describes))
            return;
        AirLinkControl msg;
        msg.pending = true;
        msg.wraps = 1;
        msg.word = wordOf(static_cast<uint8_t>(pending));
        uint8_t data[kAirLinkControlBytes];
        if (!airLinkControlPack(msg, data) || !pk.pushService(data, sizeof data))
            throw std::logic_error("CarrierTx: the link-control message was refused");
        slot_describes = false;
    }

    void setAnnounce(bool on) {
        announce = on;
        if (on) arm();
        else dropCopy();
    }

    // Start again at `at` when a copy of a change has gone out and the change is
    // not on the air yet. A listener switches at the superframe the copy named.
    // Where the start stays before it (later in the superframe before it), the
    // change keeps that superframe; anywhere else the announced mode is in
    // force from the start on, so that no listener switches ahead of the
    // transmitter. `wanted`, when it is another mode, follows as a request.
    void restartTold(AirTxPosition at, uint8_t wanted) {
        const uint8_t told = copies_mode;
        const uint64_t next = nextSuperframe() * kAirSuperframeFrames + nextFrame();
        const bool keep = pending == told && at.superframe + 1 == pending_Z &&
                          at.superframe * kAirSuperframeFrames + at.frame >= next;
        startAt(at, keep ? enc.currentMode() : told);
        prepare(wanted);   // it may be named here for the first time
        if (keep) {
            mustSchedule(told);
            if (wanted != told) queued = wanted;
        } else {
            fresh = false;
            if (wanted != told) scheduleAfterStart(wanted);
        }
    }

    bool toldAhead() const { return copies > 0 && air_mode != copies_mode; }

    // `mode` can be sent (the caller has asked), or is -1.
    void restart(AirTxPosition at, int mode) {
        const uint8_t wanted = mode == -1 ? latestMode() : static_cast<uint8_t>(mode);
        if (toldAhead()) restartTold(at, wanted);
        else startAt(at, wanted);
        arm();
    }

    size_t framesUntilChange() const {
        if (pending < 0) return 0;
        const uint64_t next = nextSuperframe() * kAirSuperframeFrames + nextFrame();
        const uint64_t target = pending_Z * kAirSuperframeFrames;
        return target > next ? static_cast<size_t>(target - next) : 0;
    }

    double secondsUntilChange() const {
        const size_t frames = framesUntilChange();
        size_t preambles = 0;
        if (send_preambles && frames > 0) {
            preambles = static_cast<size_t>(carrierPreamblesIn(cfg, nextFrame(), frames));
            if (start_pre && !carrierPreambleBefore(cfg, nextFrame())) ++preambles;
        }
        return static_cast<double>(frames * carrierFrameSamples(cfg) + preambles * carrierPreambleSamples(cfg)) /
               static_cast<double>(cfg.ofdm.sample_rate);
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
        const uint32_t f = nextFrame();
        if (f % P_pre == 0) {
            mod.reset();
            start_pre = true;
            return;
        }
        const uint64_t A = nextSuperframe() * kAirSuperframeFrames + f - f % P_pre + P_pre;
        const AirTxPosition at{A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames)};
        const int was_pending = pending, was_queued = queued;
        const uint64_t was_Z = pending_Z;
        const bool due = was_pending >= 0 && was_Z <= at.superframe;   // the jump reaches it
        const bool told = toldAhead();
        startAt(at, due ? static_cast<uint8_t>(was_pending) : enc.currentMode());
        if (due && told) fresh = false;   // listeners expect this mode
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
        arm();
    }

    bool send_preambles = true;   ///< false: test seam, a stream that carries none
    bool start_pre = true;        ///< the next frame is the first of a transmission: a preamble goes before it
    bool preambleDue() const { return send_preambles && (start_pre || carrierPreambleBefore(cfg, nextFrame())); }

    size_t nextFrameSamples() const {
        return carrierFrameSamples(cfg) + (preambleDue() ? carrierPreambleSamples(cfg) : 0);
    }

    // Count what one layer's stream took from its queue in the frame.
    void count(int layer, const AirStreamEncoderStats& was, const AirStreamEncoderStats& now, size_t taken) {
        const uint64_t containers = now.containers - was.containers;
        const uint64_t data = now.container_bytes - was.container_bytes - containers * kLinkContainerOverhead;
        const uint64_t filler = now.filler_cells - was.filler_cells;
        const uint64_t flush = now.flush_cells - was.flush_cells;
        CarrierTxLayerStats& l = stats.layer[layer];
        l.codewords     += containers;
        l.payload_bytes += taken;
        l.padding_bytes += data - taken;
        l.filler_cells  += filler;
        l.flush_cells   += flush;
        stats.codewords     += containers;
        stats.payload_bytes += taken;
        stats.padding_bytes += data - taken;
        stats.filler_cells  += filler;
        stats.flush_cells   += flush;
    }

    // Whether a Side that ends `side_end` bytes into the weak queue comes too long
    // after its Mid, which ends `mid_end` bytes into the strong one. Both layers cut
    // their units at the same cells, so a packet's finish is the number of the unit
    // that takes its last byte. The receiver's hold covers one unit rounded up to
    // whole frames, and no more.
    bool sideLate(size_t side_end, size_t mid_end) const {
        const LinkMode& m = *linkMode(enc.currentMode());
        const LayerUnit hp = layerUnit(cfg.air.plan, m.hp_mode), lp = layerUnit(cfg.air.plan, m.lp_mode);
        const size_t mid_unit = (mid_end - 1) / hp.bytes, side_unit = (side_end - 1) / lp.bytes;
        const double frame_s = static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
        const double reach_s = std::ceil(lp.seconds / frame_s - 1e-9) * frame_s;
        return side_unit > mid_unit && static_cast<double>(side_unit - mid_unit) * lp.seconds > reach_s + 1e-9;
    }

    // Whether a Side that ends `side_end` bytes into the weak queue comes after a Mid that is
    // pushed `plays_s` from now. That Mid goes with the next frame then, in a unit that starts
    // with it or later; and the units of both layers start at the same cells, the first of them
    // up to one unit from now.
    bool sideAfter(size_t side_end, double plays_s) const {
        constexpr double kTick = 0.01;   // s: what the audio may come early
        const LayerUnit lp = layerUnit(cfg.air.plan, linkMode(enc.currentMode())->lp_mode);
        const double frame_s = static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
        const double next_s = std::ceil((plays_s - kTick) / frame_s) * frame_s;
        return static_cast<double>((side_end - 1) / lp.bytes) * lp.seconds >= next_s;
    }

    // Pairs queued while the mode was uniform lie in one queue. In a layered mode
    // the Sides among them that have not started go to the weak layer.
    void splitPairs() {
        if (!enc.layered() || pk.waitingSides() == 0) return;
        for (const LinkPacketizer::TakenSide& s : pk.takeSides()) {
            const bool late = s.mid_end == 0 ||
                sideLate(weak.queuedBytes() + s.data.size() + 2 + kLinkPacketCrcBytes, s.mid_end);
            weak.pushPair(s.stream, late ? &kCarrierSideNotSent : s.data.data(), late ? 1 : s.data.size(),
                          PacketRole::Side, s.n);
        }
    }

    size_t emitFrame(ComplexBuf& out) {
        splitPairs();
        const uint64_t Z = nextSuperframe();
        const uint32_t f = nextFrame();
        // Read before the encoder moves on: the mode of this frame, not of the
        // one after it.
        const uint8_t mode = enc.currentMode();
        const uint8_t word = wordOf(mode);
        const bool pre = preambleDue();
        const size_t expected = nextFrameSamples();
        start_pre = false;

        if (air_mode >= 0 && mode != air_mode) {   // a change goes on the air
            stats.change_copies = copies_mode == mode ? copies : 0;
            if (announce && stats.change_copies == 0) ++stats.changes_unannounced;
            copies = 0;
        }
        air_mode = mode;

        const bool waiting = pk.serviceWaiting();
        const size_t message = pk.serviceShare().waiting;
        const bool layered = enc.layered();
        // The weak layer has ended: nothing will carry what waits for it.
        if (!layered && !weak.empty()) {
            stats.weak_packets_dropped += weak.queuedPackets();
            weak.clear();
        }
        const AirStreamEncoderStats was = enc.strong().stats();
        const AirStreamEncoderStats weak_was = layered ? enc.weak()->stats() : AirStreamEncoderStats{};
        const size_t before = pk.queuedBytes(), weak_before = weak.queuedBytes();
        if (!enc.emitFrame(Z, f, pk, weak, cells.data()))
            throw std::logic_error("CarrierTx::emitFrame: the stream encoder refused the frame");

        fresh = false;
        begun = true;
        const bool left = waiting && !pk.serviceWaiting();   // the message's header is out
        if (desc_wait > 0) --desc_wait;
        if (left && slot_describes) {
            ++stats.descriptors;
            stats.descriptor_bytes += message;
            desc_msg.clear();
            desc_wait = carrierDescriptorPlan(cfg, mode, desc).every_frames - 1;
        } else if (left && pending >= 0) {   // a copy's
            ++copies;
            copies_mode = static_cast<uint8_t>(pending);
        }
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

        count(0, was, enc.strong().stats(), before - pk.queuedBytes());
        if (layered) count(1, weak_was, enc.weak()->stats(), weak_before - weak.queuedBytes());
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
        arm();
        return added;
    }
};

}  // namespace

CarrierDescriptorPlan carrierDescriptorPlan(const CarrierLinkConfig& cfg, uint8_t mode,
                                            const ServiceDescriptorWriter& writer) {
    CarrierDescriptorPlan p;
    const double rate = layerNetBitrate(cfg, mode, 0) / 8.0;   // bytes a second
    if (writer.descriptor().empty() || !(rate > 0.0)) return p;
    constexpr size_t kOver = 2 + kLinkPacketCrcBytes;
    const double hold = kDescriptorHoldSeconds * rate;
    p.max_bytes = hold > static_cast<double>(kServiceMaxBytes + kOver) ? kServiceMaxBytes
                : hold > static_cast<double>(kOver)                    ? static_cast<size_t>(hold) - kOver
                                                                       : 0;
    p.air_bytes = writer.longest(p.max_bytes) + kOver;
    // A frame's time with its part of the preambles this station sends.
    const uint32_t every = airPreambleEvery(cfg.air.preambles, cfg.air.preamble_every_frames);
    const double pre = every ? static_cast<double>(carrierPreambleSamples(cfg)) / every : 0.0;
    const double frame_s = (static_cast<double>(carrierFrameSamples(cfg)) + pre) / cfg.ofdm.sample_rate;
    const double air = static_cast<double>(p.air_bytes);
    const double every_s = std::max(kDescriptorEverySeconds, air / (kDescriptorMostShare * rate));
    p.every_frames = static_cast<uint32_t>(std::clamp(std::ceil(every_s / frame_s - 1e-9), 1.0, 1e9));
    p.seconds = p.every_frames * frame_s;
    p.share = air / (rate * p.seconds);
    return p;
}

struct CarrierTx::Impl {
    CarrierLinkConfig    cfg;
    SubcarrierAllocation alloc;
    OFDMModulator        mod;
    LinkPacketizer       pk;
    LinkPacketizer       weak;
    CarrierTxStats       stats;
    StreamTx             air;   // uses the members above

    explicit Impl(const CarrierLinkConfig& c)
        : cfg(c), alloc(computeAllocation(c.ofdm)), mod(c.ofdm), air(cfg, mod, pk, weak, stats) {}

    bool layered() const { return air.enc.layered(); }

    // Room under the limit for a packet of `len` bytes in `q`, which holds
    // `ahead` bytes already spoken for.
    static bool fits(const LinkPacketizer& q, size_t len, size_t ahead = 0) {
        return len > 0 && len <= kLinkMaxPacketBytes &&
               q.queuedBytes() + ahead + len + 2 + kLinkPacketCrcBytes <= kLinkMaxQueuedBytes;
    }
};

CarrierTx::CarrierTx(const CarrierLinkConfig& cfg) {
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) throw std::invalid_argument(why);
    impl_ = std::make_unique<Impl>(cfg);
}

CarrierTx::~CarrierTx() = default;

bool CarrierTx::push(uint8_t stream, const uint8_t* data, size_t len, uint8_t flags, int layer) {
    Impl& s = *impl_;
    if (stream > 6 || !data || layer < 0 || layer > 1 || flags > 3) return false;
    s.air.splitPairs();
    if (!s.layered() && (layer == 1 || flags == 3)) return false;
    LinkPacketizer& q = layer ? s.weak : s.pk;
    // A bounded queue: a producer that outruns a stopped or slow transmitter
    // is refused, not left to grow memory (kLinkMaxQueuedBytes, with the
    // 4 bytes of header and CRC a packet adds).
    return Impl::fits(q, len) && q.push(stream, data, len, flags);
}

CarrierPairPush CarrierTx::pushPair(uint8_t stream, const uint8_t* mid, size_t mid_len,
                                    const uint8_t* side, size_t side_len, uint64_t n, double opus_frame_s,
                                    double waiting_s) {
    Impl& s = *impl_;
    if (stream > 6 || !mid || !side || !(opus_frame_s > 0.0)) return CarrierPairPush::Refused;
    s.air.splitPairs();
    if (!s.layered()) {
        const size_t side_bytes = side_len + 2 + kLinkPacketCrcBytes;
        if (!Impl::fits(s.pk, side_len) || !Impl::fits(s.pk, mid_len, side_bytes))
            return CarrierPairPush::Refused;
        s.pk.pushPair(stream, side, side_len, PacketRole::Side, n);
        s.pk.pushPair(stream, mid, mid_len, PacketRole::Mid, n);
        return CarrierPairPush::Both;
    }
    if (!Impl::fits(s.pk, mid_len) || !Impl::fits(s.weak, side_len) || !Impl::fits(s.weak, 1))
        return CarrierPairPush::Refused;
    s.pk.pushPair(stream, mid, mid_len, PacketRole::Mid, n);
    const size_t side_end = s.weak.queuedBytes() + side_len + 2 + kLinkPacketCrcBytes;
    const double plays_s = static_cast<double>(pairHoldPackets(s.cfg, opus_frame_s)) * opus_frame_s - waiting_s;
    const bool late = s.air.sideLate(side_end, s.pk.queuedBytes()) && s.air.sideAfter(side_end, plays_s);
    s.weak.pushPair(stream, late ? &kCarrierSideNotSent : side, late ? 1 : side_len, PacketRole::Side, n);
    return late ? CarrierPairPush::SideMarked : CarrierPairPush::Both;
}

size_t CarrierTx::queuedBytes(int layer) const {
    if (layer == 1) return impl_->weak.queuedBytes();
    return layer == 0 ? impl_->pk.queuedBytes() - impl_->pk.serviceBytes() : 0;
}

size_t CarrierTx::framePayloadBytes(int layer) const {
    const AirLayeredEncoder& e = impl_->air.enc;
    if (layer == 0) return e.strong().nextFramePayloadBytes(impl_->pk);
    return layer == 1 && e.layered() ? e.weak()->nextFramePayloadBytes(impl_->weak) : 0;
}

size_t CarrierTx::framesUntilSent(int layer) const {
    const AirLayeredEncoder& e = impl_->air.enc;
    if (layer == 0) return e.strong().framesUntilSent();
    return layer == 1 && e.layered() ? e.weak()->framesUntilSent() : 0;
}

int CarrierTx::pendingMode() const { return impl_->air.pending; }

int CarrierTx::queuedMode() const { return impl_->air.queued; }

bool CarrierTx::canWithdraw() const { return impl_->air.canWithdraw(); }

uint64_t CarrierTx::pendingSuperframe() const {
    return impl_->air.pending >= 0 ? impl_->air.pending_Z : 0;
}

bool CarrierTx::restart(AirTxPosition at, int mode) {
    StreamTx& t = impl_->air;
    if (at.frame >= kAirSuperframeFrames || at.frame % impl_->cfg.air.preamble_every_frames != 0) return false;
    if (mode != -1 &&
        (mode < 0 || mode > 255 || !carrierModeProblem(impl_->cfg, static_cast<uint8_t>(mode)).empty()))
        return false;
    t.restart(at, mode);
    t.splitPairs();
    ++impl_->stats.restarts;
    return true;
}

uint64_t CarrierTx::superframe() const { return impl_->air.nextSuperframe(); }

bool CarrierTx::setMode(uint8_t mode) {
    if (!carrierModeProblem(impl_->cfg, mode).empty() || !impl_->air.setMode(mode)) return false;
    impl_->air.splitPairs();   // before the first frame a mode is in force at once
    return true;
}

uint8_t CarrierTx::mode() const { return impl_->air.enc.currentMode(); }

void CarrierTx::setAnnounce(bool on) { impl_->air.setAnnounce(on); }

bool CarrierTx::announce() const { return impl_->air.announce; }

bool CarrierTx::setDescriptor(const ServiceDescriptor& d) { return impl_->air.setDescriptor(d); }

const ServiceDescriptor& CarrierTx::descriptor() const { return impl_->air.desc.descriptor(); }

CarrierDescriptorPlan CarrierTx::descriptorPlan() const {
    return carrierDescriptorPlan(impl_->cfg, impl_->air.enc.currentMode(), impl_->air.desc);
}

size_t CarrierTx::framesUntilModeChange() const { return impl_->air.framesUntilChange(); }

double CarrierTx::secondsUntilModeChange() const { return impl_->air.secondsUntilChange(); }

void CarrierTx::markDiscontinuity() { impl_->air.markDiscontinuity(); }

bool CarrierTx::nextFrameHasPreamble() const { return impl_->air.preambleDue(); }
void CarrierTx::setPreambles(AirPreambles how) { impl_->cfg.air.preambles = how; }
AirPreambles CarrierTx::preambles() const { return impl_->cfg.air.preambles; }
void CarrierTx::setPreamblesForTest(bool on) { impl_->air.send_preambles = on; }

size_t CarrierTx::nextFrameSamples() const { return impl_->air.nextFrameSamples(); }

size_t CarrierTx::emitFrame(ComplexBuf& out) {
    const size_t n = impl_->air.emitFrame(out);
    impl_->air.splitPairs();   // the next frame may be the first of a layered mode
    return n;
}

void CarrierTx::reset() {
    Impl& s = *impl_;
    s.mod.reset();
    s.pk.clear();
    s.weak.clear();
    s.stats = CarrierTxStats{};
    s.air.copies = 0;
    s.air.air_mode = -1;
    s.air.startAt(AirTxPosition{}, s.cfg.tx_mode);
}

const CarrierLinkConfig&    CarrierTx::config() const { return impl_->cfg; }
const SubcarrierAllocation& CarrierTx::allocation() const { return impl_->alloc; }
const CarrierTxStats&       CarrierTx::stats() const { return impl_->stats; }
uint8_t                     CarrierTx::frameCounter() const {
    return static_cast<uint8_t>(impl_->air.nextFrame());
}

void CarrierTx::setPAPRReducer(PAPRReducer* reducer) { impl_->mod.setPAPRReducer(reducer); }

} // namespace gw
