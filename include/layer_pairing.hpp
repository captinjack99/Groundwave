#pragma once
// layer_pairing.hpp
// Numbers the Mid and Side packets of one audio stream.
//
// In a layered mode each layer has one PairNumberer per stream, and the two of a
// stream share one PairClock. In a uniform mode one UniformPairer per stream
// does the work. Every class is used from one thread and never allocates.

#include "packet_role.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gw {

/** What is known about one packet. `tag` is the caller's handle for it. */
struct PairPacket {
    uint64_t   tag = 0;
    PacketRole role = PacketRole::Ordinary;
    bool       pair_known = false;
    uint32_t   pair = 0;      ///< valid when pair_known
};

/** The packet just given, and the earlier packets whose role or number has
 *  become certain with it (oldest first). */
struct PairResult {
    static constexpr size_t kMaxAmended = 3;
    PairPacket now;
    size_t     n_amended = 0;
    std::array<PairPacket, kMaxAmended> amended{};
};

/** The full pair count of one stream against the container count, shared by the
 *  numberers of its two layers so that both take the same multiple of 64. When
 *  the sender's count starts again, one layer sees it first, and the other still
 *  runs on in the old count for a while: only the layer that fixed its numbers
 *  last moves the clock. */
struct PairClock {
    bool     set = false;
    double   offset = 0.0;    ///< pair number minus position, in packets
    uint64_t term = 0;        ///< goes up each time a layer fixes its numbers
    void reset() { set = false; offset = 0.0; ++term; }
};

/**
 * Numbers one stream in one layer from the flag bits of its packet headers.
 *
 * The caller reports every container of the layer in order: container() before
 * the packets of a received container, lost() for containers that did not
 * arrive. A number is given only when the flags leave one choice. With `slack`
 * above 0 the position also counts: of the numbers that fit the flags, one alone
 * within `slack` packets of where the last numbered packet of this layer puts it
 * is taken. The caller states `slack` only if it can bound that error.
 */
class PairNumberer {
public:
    static constexpr int kStrongLayer = 0;
    static constexpr int kWeakLayer = 1;

    /** @param layer kStrongLayer carries Mids and ordinary packets, kWeakLayer
     *  carries only Sides.
     *  @param packets_per_container container duration / Opus frame duration */
    PairNumberer(PairClock& clock, int layer, double packets_per_container,
                 unsigned slack = 0);

    void setPacketsPerContainer(double v) { ppc_ = v; }

    void container();
    void lost(size_t containers);
    /** Packets may be missing though every container came: the numbers open. */
    void gap() { breakRun(); }

    /** @param opus_stereo the stereo bit of the packet's Opus header */
    PairResult push(uint8_t flags, bool opus_stereo, uint64_t tag);



    /** True once the stream is taken for a pair stream. */
    bool isPair() const { return weak_ || pair_; }

    void reset();

private:
    struct Held {
        uint64_t tag;
        uint8_t  flags;
        bool     known;       // number already given
        bool     reported_mid;
        double   position;
    };

    void breakRun();
    void advance(size_t containers);
    double position() const { return base_ + static_cast<double>(index_); }
    void anchor(uint32_t n, double pos);

    PairClock* clock_;
    bool       weak_;
    double     ppc_;
    unsigned   slack_;

    // Position in packets: containers so far plus packets in this one.
    double   base_ = 0.0;
    bool     started_ = false;
    unsigned index_ = 0;

    bool     pair_ = false;       // strong layer: recognized as a pair stream
    unsigned zeros_ = 0;          // zero flags in a row

    // The unbroken run: its last packets, and the numbers mod 64 that fit them.
    std::array<Held, PairResult::kMaxAmended> held_{};
    size_t   n_held_ = 0;
    uint64_t candidates_ = 0;     // bit r: the last packet may be r mod 64
    bool     run_nonzero_ = false;
    bool     numbered_ = false;   // the run's numbers are fixed
    uint32_t last_ = 0;           // number of the last packet of a numbered run
    uint64_t term_ = 0;           // the clock's when this run was fixed

    bool     anchored_ = false;   // this layer has numbered a packet before
    uint32_t anchor_n_ = 0;
    double   anchor_pos_ = 0.0;
};

/**
 * Pairs one stream in a uniform mode, where the Side of a frame is sent right
 * before its Mid. The flag bits are the role. A Side gets its number with the
 * Mid that follows it (as an amendment); a Side that no Mid follows directly is
 * counted and dropped.
 */
class UniformPairer {
public:
    /** Containers were lost between the last packet and the next. */
    void lost();

    /** Flags 3 are refused: the packet is reported as ordinary with
     *  pair_known false, and counted. */
    PairResult push(uint8_t flags, uint64_t tag);

    uint64_t droppedSides() const { return dropped_; }
    uint64_t refused() const { return refused_; }
    void reset();

private:
    bool     side_waiting_ = false;
    uint64_t side_tag_ = 0;
    uint32_t next_ = 0;
    uint64_t dropped_ = 0;
    uint64_t refused_ = 0;
};

} // namespace gw
