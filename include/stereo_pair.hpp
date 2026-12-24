#pragma once
// stereo_pair.hpp
// Holds the packets of one stream until the Side of each Mid has had its time,
// and mixes Mid and Side to left and right. Both classes allocate only when
// constructed, and each object is used from one thread.

#include "layer_pairing.hpp"
#include "side_reconstructor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace gw {

/**
 * The hold of one stream. Mids and ordinary packets leave in order, each when
 * more than `hold` wait; the count does not depend on a clock or on the Sides,
 * so a layer that fails never opens a gap.
 */
class PairQueue {
public:
    static constexpr size_t kMaxPacketBytes = 2047;

    /** What leaves the queue. The pointers are valid until the next push. */
    struct Out {
        PairPacket     packet;              ///< the Mid or ordinary packet
        const uint8_t* data = nullptr;
        size_t         len = 0;
        const uint8_t* side = nullptr;      ///< null when its Side is not there
        size_t         side_len = 0;
        float          confidence = 0.0f;   ///< of the Side, 0 without one
    };

    explicit PairQueue(size_t max_hold);

    /** Packets to hold, at most max_hold. 0 passes every packet through. */
    void setHold(size_t hold);
    size_t hold() const { return hold_; }
    size_t size() const { return count_; }

    /** A Mid or ordinary packet. False when it is too long. A push onto a full
     *  queue drops the oldest packet and counts it in overflows(). */
    bool pushMain(const PairPacket& packet, const uint8_t* data, size_t len);

    /** A Side packet, numbered or not yet. */
    bool pushSide(const PairPacket& packet, const uint8_t* data, size_t len,
                  float confidence);

    /** A later word on a packet pushed before, found by its tag. Give the
     *  amendments of a PairResult before the next pop(). */
    void amendMain(const PairPacket& packet);
    void amendSide(const PairPacket& packet);

    /** The oldest packet if more than hold() wait, or, with `drain`, if any
     *  does. The caller drains when the strong layer has brought nothing for
     *  two of its longest container times. */
    bool pop(Out& out, bool drain = false);

    uint64_t sideLate() const { return side_late_; }
    uint64_t overflows() const { return overflows_; }
    void reset();

private:
    struct Slot {
        PairPacket packet;
        size_t     len = 0;
        float      confidence = 0.0f;
        bool       used = false;      // Side slots only
        uint64_t   order = 0;         // Side slots only
        std::array<uint8_t, kMaxPacketBytes> data{};
    };

    bool isPast(uint32_t pair) const;

    std::vector<Slot> main_;          // ring
    std::vector<Slot> sides_;         // any order
    size_t   max_hold_;
    size_t   hold_ = 0;
    size_t   head_ = 0;
    size_t   count_ = 0;
    bool     have_left_ = false;
    uint32_t left_ = 0;               // number of the last Mid that left
    uint64_t order_ = 0;
    uint64_t side_late_ = 0;
    uint64_t overflows_ = 0;
};

/**
 * Mid and Side to left and right at 48 kHz:
 *
 *   S = sin(w pi/2) * S_received + g * cos(w pi/2) * S_synthesized
 *   L = M + S,  R = M - S
 *
 * The weight w follows the confidence in the received Side, down in 20 ms and
 * up in 50 ms at the fastest. The level g matches the synthesized Side to the
 * received one. Everything moves per sample, so the output does not depend on
 * the block size.
 */
class SideMixer {
public:
    static constexpr uint32_t kSampleRate = 48000;

    SideMixer();

    /** `n` samples of a pair stream. `side` is the decoder's output for them,
     *  received or concealed, or null when it has none. For the first lost Side
     *  give the concealed block with confidence 0, so that the fall of the
     *  weight runs over real samples; if null comes while the weight is still
     *  up, the last Side samples are mirrored to carry the fall. */
    void processPair(const float* mid, const float* side, float confidence,
                     size_t n, float* left, float* right);

    /** An ordinary mono program: left and right are `mono`, bit for bit,
     *  except for the 20 ms after a pair, in which the Side fades out. */
    void processOrdinary(const float* mono, size_t n, float* left, float* right);

    /** An Opus stereo program (interleaved), handled the same way. */
    void processStereo(const float* interleaved, size_t n, float* left,
                       float* right);

    float weight() const { return w_; }
    float level() const { return g_; }
    void reset();

private:
    static constexpr size_t kChunk = 480;
    static constexpr size_t kHistory = 1024;

    void synthesize(const float* mid, size_t n);
    float mirrored();
    float sideSample(float received_or_mirrored, float synth) const;
    void ordinary(const float* in, size_t channels, size_t n, float* left,
                  float* right);

    SideReconstructor  recon_;
    std::vector<float> synth_;
    std::array<float, kChunk> mono_{};
    std::array<float, kHistory> history_{};
    size_t   history_pos_ = 0;      // next to write
    size_t   history_count_ = 0;
    size_t   mirror_ = 0;           // samples mirrored since the last real one

    bool     pair_ = false;         // a pair stream plays, or fades out
    float    w_ = 0.0f;
    float    fade_ = 1.0f;          // the whole Side, 0 for ordinary programs
    float    onset_ = 0.0f;         // the synthesized Side after a start
    float    g_;
    float    power_received_ = 0.0f;
    float    power_synth_ = 0.0f;
    uint64_t without_side_ = 0;
};

} // namespace gw
