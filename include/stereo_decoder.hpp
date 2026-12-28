#pragma once
/**
 * The receiving end of one audio stream: mono, two-channel, and Mid and Side
 * Opus packets, out as L, R frames.
 *
 * The packet says what it is, so the listener sets nothing: its role (ordinary,
 * Mid, or Side), and for an ordinary one the stereo bit of its first byte
 * (RFC 6716). Mids and mono packets go to one one-channel decoder, so a mono
 * stream is bit for bit that decoder's output with L = R. From a two-channel
 * packet on, every ordinary packet goes to a two-channel decoder, because Opus
 * may code a quiet passage of a stereo program in one channel; a Mid ends that.
 * At a change of decoder the old one conceals 10 ms, and the two are crossfaded
 * over it with equal power. A Mid is joined with its Side by SideMixer, which
 * also covers the Sides that did not come.
 *
 * Every output is interleaved L, R. A "frame" below is one L, R pair, a
 * "packet" one Opus frame duration of the stream.
 */

#include "link_modes.hpp"
#include "opus_codec.hpp"
#include "stereo_pair.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace gw {

/** What a listener hears of a stream. */
enum class StreamAudio : uint8_t {
    None = 0,
    Mono,
    Stereo,            ///< Opus stereo, or a pair whose Sides arrive
    PartStereo,        ///< a pair with part of its Sides
    MonoSynthesized    ///< a pair without its Sides: the width is made up
};

struct StreamImage {
    StreamAudio kind = StreamAudio::None;
    float       part = 0.f;    ///< share of the true Side, 0 to 1 (PartStereo)
};

/** Left and right can differ. */
inline bool twoChannels(StreamAudio k) {
    return k != StreamAudio::None && k != StreamAudio::Mono;
}

/** The readout of a stream. */
inline std::string streamHeardText(const StreamImage& i) {
    switch (i.kind) {
        case StreamAudio::None:            break;
        case StreamAudio::Mono:            return "Mono";
        case StreamAudio::Stereo:          return "Stereo";
        case StreamAudio::MonoSynthesized: return "Mono (width synthesized)";
        case StreamAudio::PartStereo:
            return "Part stereo " + std::to_string(static_cast<int>(100.f * i.part + 0.5f)) + " %";
    }
    return std::string();
}

/** What a stream has brought since its decoder was made. */
struct StereoTotals {
    uint64_t pairs = 0;          ///< Mids played
    uint64_t sides_lost = 0;     ///< of them, played without their Side
    uint64_t sides_late = 0;     ///< Sides that came after their Mid had played
    uint64_t rejected = 0;       ///< Mids and ordinary packets Opus would not decode
    double   side_share = 0.0;   ///< mean weight of the received Side over the pairs' audio, 0 to 1
};

class StereoDecoder {
public:
    /** Most lost packets concealed before the next one. */
    static constexpr int MAX_RECOVER_PACKETS = 16;
    /** Most audio concealed at once for a hold that grows, ms. */
    static constexpr double kMostConcealedMs = 1000.0;
    /** Packets a stream holds back for its Sides, for a packet duration in s. */
    using Hold = std::function<size_t(double opus_frame_s)>;

    /** `cfg` states the output rate, which is 48 kHz where pairs come, and the
     *  packet duration expected before the first packet. Its channel count is
     *  not used. */
    explicit StereoDecoder(const OpusConfig& cfg);

    /** True if the packet's first byte says two channels. */
    static bool isStereoPacket(const uint8_t* packet, size_t len) {
        return packet != nullptr && len > 0 && (packet[0] & 0x04) != 0;
    }

    /** The hold from the next packet on. An empty function holds nothing (the
     *  default). A hold that grows while the stream plays is filled with
     *  concealed audio, once, and never with more than the stream has played
     *  since the last time. When the packets change their duration, those held
     *  play at once.
     *  @param fill false: nothing is concealed for the hold. For a player that
     *  has a reserve and calls conceal() when it runs out. */
    void setHold(Hold hold, bool fill = true) {
        hold_ = std::move(hold);
        fill_ = fill;
        hold_changed_ = true;
    }

    /** The sound goes on for about `ms` without a packet, fading as it is made
     *  up. Returns the frames appended, 0 before the first packet has played. */
    size_t conceal(double ms, std::vector<float>& lr);

    /** This many packets of audio were lost before the next Mid or ordinary
     *  packet. Fractions add up. The loss is concealed when that packet plays,
     *  from its redundancy where it has some. */
    void lose(double packets);
    /** The same for a gap of `seconds` in the packets of a link that carries
     *  `link_bytes_per_second` (0: not known). A Mid or ordinary packet that
     *  lies only partly in the gap is lost whole: that adds the air time of
     *  one such packet, on average. */
    void loseGap(double seconds, double link_bytes_per_second);

    /** One packet as the link delivers it. Appends to `lr` what plays with it,
     *  and returns the frames appended. A Side plays with its Mid. */
    size_t receive(const LinkPacket& packet, std::vector<float>& lr);

    /** A later word on the role or the number of a packet given before, found by
     *  its tag (CarrierRx::popAmended()). */
    void amend(const PairPacket& packet) {
        queue_->amendMain(packet);
        queue_->amendSide(packet);
    }

    /** The packets that follow come from a new receiver, which numbers its pairs
     *  from the start: what is held plays with the next packet. */
    void newLink() { new_link_ = true; }

    /** Play the oldest packet held back, for a stream that brings nothing more.
     *  Returns the frames appended, and 0 when none is held. */
    size_t drainOne(std::vector<float>& lr);
    size_t held() const { return queue_->size(); }

    /** Play the received Side alone: nothing is synthesized or crossfaded, and
     *  a pair without its Side plays as Mid on both sides. For measuring. */
    void setReceivedSideOnly(bool on) { received_only_ = on; }

    StereoTotals totals() const;
    /** Over the last second of audio. */
    StreamImage image() const;
    /** Duration of the stream's packets, from the last packet's first byte. */
    /** The packet length the station announces, for the time before its first
     *  packet. Every packet that arrives says its own. */
    void expectPacketMs(float ms) { frame_ms_ = ms; }
    double frameMs() const { return static_cast<double>(frame_ms_); }
    /** Lost packets rebuilt from redundancy since the last call. */
    size_t takeDredPackets() { return std::exchange(dred_packets_, size_t{0}); }
    /** Sides that could not be used: no Opus packet and no known marker. */
    uint64_t sidesRefused() const { return sides_refused_; }

private:
    enum class Program : uint8_t { None, Mono, Wide, Pair };
    enum class SideState : uint8_t { Rest, Live, Silent };

    OpusAudioDecoder& current() const { return use_two_ ? *two_ : *one_; }
    void readDuration(const uint8_t* packet, size_t len);
    void updateHold(std::vector<float>& lr, bool other_duration);
    size_t play(const PairQueue::Out& out, std::vector<float>& lr);
    void recover(const PairQueue::Out& out, int lost, bool from_packet, std::vector<float>& lr);
    void change(bool two);
    const float* side(const PairQueue::Out& out, size_t n, float& confidence);
    const float* lostSide(size_t n);
    /** Native decoder output (pcm_) of the program that plays, to L, R. */
    void put(size_t frames, bool concealed, std::vector<float>& lr);
    void putPair(const float* mid, const float* side, float confidence, size_t n,
                 std::vector<float>& lr);
    void fade(size_t from, std::vector<float>& lr);
    void noteWeight(size_t frames, float weight);

    OpusConfig cfg_;
    float frame_ms_;
    std::unique_ptr<OpusAudioDecoder> one_;    ///< Mids and mono packets
    std::unique_ptr<OpusAudioDecoder> two_;    ///< two-channel packets
    std::unique_ptr<OpusAudioDecoder> side_;
    bool    use_two_ = false;
    bool    used_ = false;          ///< audio has been made
    double  may_conceal_ms_ = 0.0;  ///< for a hold: grows with the audio played
    Program program_ = Program::None;

    std::unique_ptr<PairQueue> queue_;
    size_t   capacity_ = 0;         ///< the most queue_ can hold
    Hold     hold_;
    bool     hold_changed_ = false;
    bool     fill_ = true;          ///< conceal what a hold that grows leaves open
    float    arriving_ms_ = 0.f;    ///< duration of the packets that come in
    size_t   arriving_bytes_ = 0;   ///< of the last Mid or ordinary packet
    bool     new_link_ = false;
    std::deque<int> lost_before_;   ///< of each packet in queue_
    bool     have_pair_ = false;
    uint32_t last_pair_ = 0;        ///< number of the last Mid received
    double   lost_part_ = 0.0;
    int      lost_run_ = 0;

    std::unique_ptr<SideMixer> mix_;
    SideState side_state_ = SideState::Rest;
    float     side_confidence_ = 0.f;
    std::deque<std::pair<size_t, float>> weights_;   ///< frames and Side weight, last second
    size_t    weighed_ = 0;         ///< frames in weights_
    bool      rising_ = false;      ///< a pair starts: its weight is not there yet
    size_t    mono_run_ = SIZE_MAX; ///< frames since the last two-channel packet
    size_t    dred_packets_ = 0;
    uint64_t  sides_refused_ = 0;
    bool      received_only_ = false;
    StereoTotals totals_;                ///< sides_late: of the queues given up
    double    weight_sum_ = 0.0;         ///< frames times weight, all pairs
    uint64_t  weight_frames_ = 0;

    std::vector<float> pcm_, side_pcm_;   ///< decoder output
    std::vector<float> l_, r_;
    std::vector<float> old_;        ///< L, R of the outgoing decoder, to be faded out
    size_t faded_ = 0;              ///< frames of old_ already used
};

} // namespace gw
