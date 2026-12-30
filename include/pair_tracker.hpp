/**
 * @file pair_tracker.hpp
 * @brief Role and pair number of every packet a carrier receives, from the
 *        containers and packets its two packet readers read.
 *
 * One PairNumberer a stream and layer in layered modes, with one PairClock for
 * the two layers of a stream, and one UniformPairer a stream in uniform modes.
 * This class feeds them every container of each layer, received or lost, and
 * joins their counts into one:
 *
 *   The number of a stream rises by one with each Opus frame and never goes
 *   back, through losses, mode changes, and lost locks. The Mid and the Side of
 *   a frame have the same number. After a loss the step says how many frames
 *   are missing; where the time without a lock is not known it is an estimate.
 *   Where the count starts means nothing.
 *
 * A change between a uniform and a layered mode goes on with the next number.
 * The strong layer alone ties the numberers' counts to the numbers given out:
 * a Side whose own number is known before that waits for it.
 *
 * Used from one thread. Allocates only while amendments wait for popAmended().
 */
#pragma once

#include "layer_pairing.hpp"
#include "link_modes.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>

namespace gw {

/** A later word on a packet already handed out, found by its tag. */
struct PairAmendment {
    uint8_t    stream = 0;
    uint8_t    layer = 0;
    PairPacket packet;
};

class PairTracker {
public:
    /** Listens to both readers for as long as it lives. */
    PairTracker(LinkDepacketizer& strong, LinkDepacketizer& weak);
    ~PairTracker();
    PairTracker(const PairTracker&) = delete;
    PairTracker& operator=(const PairTracker&) = delete;

    /** The mode of the containers that follow, by the mean duration of a
     *  container of each layer in seconds (`weak_s` is read only when layered). */
    void setMode(bool layered, double strong_s, double weak_s);

    /** The time of the containers that follow, in seconds of the stream, and
     *  how long the frame is that completes them. */
    void setTime(double seconds, double frame) { now_ = seconds; step_ = frame; }

    /** The stream broke, and how many containers are missing is not known: a new
     *  lock, or a lock moved. */
    void restart();

    /** The next later word on a packet that was popped before it was certain,
     *  oldest first. Those on packets that still wait are written into them. */
    bool popAmended(PairAmendment& out);

    uint64_t sides() const { return sides_; }                  ///< Side packets received
    uint64_t sidesNumbered() const { return sides_numbered_; } ///< those that got their number

    void reset();

private:
    struct Reader : LinkReadObserver {
        PairTracker* owner = nullptr;
        int layer = 0;
        void container() override { owner->container(layer); }
        void lost(unsigned count) override { owner->lost(layer, count); }
        void gap() override { owner->gap(layer); }
        void packet(LinkPacket& p) override { owner->packet(layer, p); }
    };

    struct Stream {
        Stream() : strong(clock, PairNumberer::kStrongLayer, 1.0), weak(clock, PairNumberer::kWeakLayer, 1.0) {}
        Stream(const Stream&) = delete;
        Stream& operator=(const Stream&) = delete;

        PairClock     clock;
        PairNumberer  strong, weak;
        UniformPairer uniform;
        double   frame_s = 0.020;     ///< duration of a packet

        bool     layered = false;     ///< the kind of the last strong packet
        // number given = count of the numberer + shift
        bool     tied = false;        ///< shift is known
        int64_t  shift = 0;
        bool     same_count = false;  ///< not tied, but shift is right up to a multiple of 64
        bool     broken = true;       ///< not tied because of a break, not of a change of kind
        bool     any = false;
        uint32_t last = 0;            ///< highest number of the strong layer
        double   last_s = 0.0;        ///< when it was given
        double   lost_s = 0.0;        ///< duration of the strong layer's containers lost since then
        bool     any_side = false;
        uint32_t last_side = 0;
        std::array<PairPacket, 8> waiting{};   ///< Sides with a count and no shift
        size_t   n_waiting = 0;
    };

    void container(int layer);
    void lost(int layer, unsigned count);
    void gap(int layer);
    void packet(int layer, LinkPacket& p);
    void setDurations(Stream& s);
    void tie(uint8_t stream, uint32_t count);
    bool numberSide(Stream& s, PairPacket& p);
    void amend(uint8_t stream, int layer, const PairPacket& p);

    LinkDepacketizer* reader_[2];
    Reader   told_[2];
    std::array<Stream, kLinkMaxStreams> streams_;
    bool     layered_ = false;
    double   container_s_[2] = {1.0, 1.0};
    double   now_ = 0.0, step_ = 0.0;
    uint64_t tag_ = 0;
    uint64_t sides_ = 0, sides_numbered_ = 0;
    std::deque<PairAmendment> amended_;
};

} // namespace gw
