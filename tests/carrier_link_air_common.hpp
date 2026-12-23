/**
 * @file carrier_link_air_common.hpp
 * @brief What carrier_link_basic_test and carrier_link_recovery_test need on top
 *        of carrier_link_test_common.hpp for the stream air interface: the
 *        configuration, a transmitter that keeps its queue filled, and the
 *        drain that sends out every packet pushed.
 *
 *  Codewords run across frames here, and a robust mode's leave the interleaver
 *  frames after they went in. A test that ends its signal calls drain(), so
 *  that every packet sent can come back.
 */
#pragma once

#include "carrier_link_test_common.hpp"

namespace airlink_a {

using namespace gw;

/** The carrier on the stream air interface, sending `mode`. `declared` empty:
 *  `mode` alone. Exits on a refusal, as cltest::makeCfg does. */
inline CarrierLinkConfig makeAir(const OFDMParams& o, uint8_t mode, std::vector<uint8_t> declared = {}) {
    CarrierModes m;
    m.declared = declared.empty() ? std::vector<uint8_t>{mode} : std::move(declared);
    try {
        CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
        c.tx_mode = mode;
        const std::string why = validateCarrierLinkConfig(c);
        if (why.empty()) return c;
        std::printf("config refused: %s\n", why.c_str());
    } catch (const std::invalid_argument& e) {
        std::printf("config refused: %s\n", e.what());
    }
    std::exit(2);
}

inline double frameSeconds(const CarrierLinkConfig& cfg) {
    return static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
}

/** Queue bytes that no frame of the current mode can use up. */
inline size_t fillBytes(const CarrierTx& tx) {
    const double frame = carrierNetBitrate(tx.config(), tx.mode()) * frameSeconds(tx.config()) / 8.0;
    return 2 * std::max(static_cast<size_t>(frame), tx.framePayloadBytes()) + 256;
}

/** One frame with the queue kept filled. */
inline void emitFull(CarrierTx& tx, cltest::Packets& pk, cltest::Sig& s) {
    pk.topUp(tx, fillBytes(tx));
    if (tx.nextFrameHasPreamble()) ++s.preambles;
    tx.emitFrame(s.x);
    ++s.frames;
}

inline cltest::Sig transmit(CarrierTx& tx, cltest::Packets& pk, size_t nframes) {
    cltest::Sig s;
    for (size_t f = 0; f < nframes; ++f) emitFull(tx, pk, s);
    return s;
}

/** Frames with nothing new pushed, until every packet queued is on the air,
 *  and `tail` more. */
inline void drain(CarrierTx& tx, cltest::Sig& s, size_t tail = 3) {
    size_t more = tail;
    for (size_t guard = 0; guard < 100000; ++guard) {
        if (tx.queuedBytes() == 0 && tx.framesUntilSent() == 0) {
            if (more == 0) return;
            --more;
        }
        if (tx.nextFrameHasPreamble()) ++s.preambles;
        tx.emitFrame(s.x);
        ++s.frames;
    }
    cltest::check(false, "the transmitter never finished its queue");
}

/** Codewords of a frame that were decoded and rejected, or never came. */
inline uint32_t badCodewords(const CarrierRxFrame& f) { return f.stream.failed + f.stream.lost; }

inline size_t badCodewords(const std::vector<CarrierRxFrame>& v) {
    size_t n = 0;
    for (const CarrierRxFrame& f : v) n += badCodewords(f);
    return n;
}

/** True when the ids delivered are 0, 1, 2, ... and there are `sent` of them. */
inline bool allBack(const cltest::Delivered& d, size_t sent) {
    if (d.ids.size() != sent || d.corrupt != 0) return false;
    for (size_t i = 0; i < d.ids.size(); ++i)
        if (d.ids[i] != i) return false;
    return true;
}

}  // namespace airlink_a
