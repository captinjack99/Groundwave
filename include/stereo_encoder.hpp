#pragma once
// stereo_encoder.hpp
// Left and right to one Mid and one Side Opus packet per frame.

#include "opus_codec.hpp"
#include "packet_role.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace gw {

/** The two packets of one frame. Send the Side first where both travel in one
 *  layer. */
struct StereoFrame {
    uint32_t             pair = 0;    ///< Opus frames before this one
    std::vector<uint8_t> mid;         ///< role PacketRole::Mid
    std::vector<uint8_t> side;        ///< role PacketRole::Side
    double               waiting_s = 0.0;  ///< audio of the stream that waits behind this frame
};

/** The flag bits of a pair packet: the role in a uniform mode, the flag
 *  sequence in a layered one. */
inline uint8_t pairPacketFlags(PacketRole role, uint32_t pair, bool layered) {
    return layered ? kPairFlagSequence[pair % 64] : static_cast<uint8_t>(role);
}

/**
 * Mid = (L + R) / 2 and Side = (L - R) / 2, each to its own mono encoder. The
 * Mid encoder is the one a mono stream of the same settings has. The Side has
 * the same frame duration and content, constant bit rate, DTX, and no FEC or
 * redundancy. After 200 ms of silent Side, and whenever Opus has nothing to send
 * for it, its packet is the marker kCarrierSideSilent.
 * Used from one thread; after construction only the caller's StereoFrame can
 * allocate, and only the first time it is filled.
 */
class StereoEncoder {
public:
    /** @param stream the settings of the stream; channels and bitrate in it are
     *  replaced. */
    StereoEncoder(const OpusConfig& stream, uint32_t mid_bitrate,
                  uint32_t side_bitrate);

    /** Samples per channel in a frame. */
    size_t frameSamples() const { return mid_.config().frameSamples(); }

    /** One frame of interleaved left and right, frameSamples() of each. The
     *  frame is counted even when encoding fails. */
    bool encode(const float* interleaved, StereoFrame& out);

    /** One frame as an ordinary mono packet, (L + R) / 2 through the Mid
     *  encoder. The next pair starts at number 0, which is what a receiver
     *  expects behind ordinary packets. */
    bool encodeMono(const float* interleaved, std::vector<uint8_t>& packet);

    /** Rates for the frames that follow. */
    void setBitrates(uint32_t mid_bitrate, uint32_t side_bitrate);

    const OpusAudioEncoder& mid() const { return mid_; }
    const OpusAudioEncoder& side() const { return side_; }

    /** A frame that was thrown away without being encoded still counts, except
     *  behind mono packets: the first pair after those has number 0. */
    void discard() { if (in_pairs_) ++pair_; }

    /** The number of the next pair. An encoder that takes over from another in a
     *  running stream goes on with its count. */
    uint32_t nextPair() const { return pair_; }
    void     startAt(uint32_t pair) { pair_ = pair; in_pairs_ = pair != 0; }

private:
    float split(const float* interleaved);

    OpusAudioEncoder   mid_;
    OpusAudioEncoder   side_;
    std::vector<float> mid_pcm_;
    std::vector<float> side_pcm_;
    uint32_t pair_ = 0;
    bool     in_pairs_ = false;
    uint32_t quiet_frames_ = 0;
    uint32_t hangover_frames_;
};

} // namespace gw
