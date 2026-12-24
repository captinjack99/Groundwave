#pragma once
/**
 * The receiving end of one audio stream: mono and two-channel Opus packets,
 * out as L, R frames.
 *
 * The packet says what it is (the stereo bit of its first byte, RFC 6716), so
 * the listener sets nothing. Mono packets go to a one-channel decoder, and the
 * result is L = R. From the first two-channel packet on, every packet of the
 * stream goes to a two-channel decoder, because Opus may code a quiet passage
 * of a stereo program in one channel. At that change the old decoder conceals
 * 10 ms, and the two are crossfaded over it with equal power.
 *
 * Every output is interleaved L, R. A "frame" below is one L, R pair.
 */

#include "opus_codec.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace gw {

class StereoDecoder {
public:
    /** `cfg` states the output rate and the frame duration expected before the
     *  first packet. Its channel count is not used. */
    explicit StereoDecoder(const OpusConfig& cfg);

    /** True if the packet's first byte says two channels. */
    static bool isStereoPacket(const uint8_t* packet, size_t len) {
        return packet != nullptr && len > 0 && (packet[0] & 0x04) != 0;
    }

    /** Decode one packet. Returns frames, 0 on error. */
    size_t decode(const uint8_t* packet, size_t len, std::vector<float>& lr);
    /** Conceal one packet's duration. Returns frames. */
    size_t decodePLC(std::vector<float>& lr);
    /** OpusAudioDecoder::decodeFromFEC, in frames. */
    size_t decodeFromFEC(const uint8_t* next_packet, size_t len, std::vector<float>& lr);
    /** OpusAudioDecoder::decodeFromDRED: returns the lost packets filled. */
    size_t decodeFromDRED(const uint8_t* recv_packet, size_t len, int lost,
                          std::vector<float>& lr);
    size_t lastDredFrames() const { return current().lastDredFrames(); }
    bool dredAvailable() const { return current().dredAvailable(); }

    /** True while the last second of decoded packets holds a two-channel one. */
    bool stereo() const { return mono_run_ < static_cast<size_t>(cfg_.sample_rate); }
    /** Duration of the stream's packets, from the last packet's first byte. */
    double frameMs() const { return static_cast<double>(frame_ms_); }

private:
    OpusAudioDecoder& current() const { return two_ ? *two_ : *one_; }
    void readDuration(const uint8_t* packet, size_t len);
    /** Native decoder output to L, R, with what is left of a crossfade. */
    size_t toFrames(size_t frames, std::vector<float>& lr);

    OpusConfig cfg_;
    float frame_ms_;
    std::unique_ptr<OpusAudioDecoder> one_;
    std::unique_ptr<OpusAudioDecoder> two_;
    bool used_ = false;             ///< the one-channel decoder has made audio
    size_t mono_run_ = SIZE_MAX;    ///< frames decoded since the last two-channel packet
    std::vector<float> pcm_;        ///< native decoder output
    std::vector<float> old_;        ///< L, R of the outgoing decoder, to be faded out
    size_t faded_ = 0;              ///< frames of old_ already used
};

} // namespace gw
