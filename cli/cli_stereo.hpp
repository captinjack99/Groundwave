/**
 * @file cli_stereo.hpp
 * @brief The two ends of an audio stream in the command-line tools: how a
 *        one-channel or two-channel program goes on the air, and how it comes
 *        back.
 *
 * The choice of form and the packets are those of the library (stereo_form.hpp,
 * StereoEncoder, CarrierTx::pushPair, StereoDecoder), so the tools and the
 * modem application send and hear the same stream.
 */
#pragma once

#include "cli_link.hpp"
#include "carrier_link.hpp"
#include "opus_codec.hpp"
#include "stereo_decoder.hpp"
#include "stereo_encoder.hpp"
#include "stereo_form.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace gw {
namespace cli {

/// The Opus packet duration of the tools' streams.
inline constexpr float  kCliFrameMs = 20.f;
inline constexpr double kCliFrameS  = 0.020;

enum class StereoChoice { Auto, Mono, Opus, Ms };

/** --stereo, --content, --mid-bps, and --side-bps. */
struct StereoOptions {
    StereoChoice choice = StereoChoice::Auto;
    bool choice_given = false;
    bool voice = false;
    uint32_t mid_bps = 0;     ///< 0 = from the strong layer's rate
    uint32_t side_bps = 0;    ///< 0 = from the weak layer's rate
    double   service_share = 0.0;   ///< of the strong layer, for the service descriptor
};

inline bool isStereoOption(const std::string& a) {
    return a == "--stereo" || a == "--content" || a == "--mid-bps" || a == "--side-bps";
}

inline bool parseStereoOption(const std::string& a, const std::string& v, StereoOptions& so,
                              std::string& err) {
    if (a == "--stereo") {
        so.choice_given = true;
        if (v == "auto") so.choice = StereoChoice::Auto;
        else if (v == "mono") so.choice = StereoChoice::Mono;
        else if (v == "opus") so.choice = StereoChoice::Opus;
        else if (v == "ms") so.choice = StereoChoice::Ms;
        else {
            err = "'" + v + "' is not a valid value for --stereo (auto, mono, opus, or ms).";
            return false;
        }
        return true;
    }
    if (a == "--content") {
        if (v != "music" && v != "voice") {
            err = "'" + v + "' is not a valid value for --content (music or voice).";
            return false;
        }
        so.voice = v == "voice";
        return true;
    }
    long long x = 0;
    if (!takeWhole(a, v, kOpusFloorBps, 510000, x, err)) return false;
    (a == "--mid-bps" ? so.mid_bps : so.side_bps) = static_cast<uint32_t>(x);
    return true;
}

inline const char* stereoOptionUsage() {
    return
        "  --stereo auto|mono|opus|ms: how a two-channel program is sent (default auto:\n"
        "      by the content and the rate): the mean of the two, one Opus stereo\n"
        "      packet, or a Mid and a Side packet\n"
        "  --content music|voice: what the program is (default music). Voice has loss\n"
        "      protection in the packets and goes as Mid and Side in stereo\n"
        "  --mid-bps N, --side-bps N: with --layers, the Opus rates of the strong and\n"
        "      the weak layer's packets (default: from each layer's rate, at most 24000)\n";
}

/** What goes on the air. */
struct SendPlan {
    StereoForm form = StereoForm::Mono;
    bool layered = false;
    uint32_t bps = 0;        ///< of the single packet, or of the Mid
    uint32_t side_bps = 0;   ///< of the Side of a pair
};

/** The rate of a layer's packet when none is given. */
inline uint32_t layerDefaultBps(double net_bps) {
    return std::max(kOpusFloorBps, fitOpusBps(net_bps));
}

/** Decide the form and the rates of a program of `channels` channels in `mode`.
 *  `opus_bps` is the stream's rate in a one-layer mode (-b or fitted). False
 *  with `err` set, one sentence, when the program cannot go on this carrier. */
inline bool planSend(const StereoOptions& so, const CarrierLinkConfig& cfg, uint8_t mode,
                     const std::string& mode_name, unsigned channels, uint32_t audio_rate,
                     uint32_t opus_bps, SendPlan& p, std::string& err) {
    const LinkMode* lm = linkMode(mode);
    p = SendPlan{};
    p.layered = lm && lm->hierarchy != 0;
    if (p.layered) {
        const CarrierLayeredVoice fit = carrierLayeredVoice(cfg, mode);
        if (fit.fit != CarrierVoiceFit::Fits) {
            err = fit.why;
            return false;
        }
    } else if (so.mid_bps != 0 || so.side_bps != 0) {
        err = "--mid-bps and --side-bps go with --layers.";
        return false;
    }
    if (channels < 2 && (so.choice == StereoChoice::Opus || so.choice == StereoChoice::Ms)) {
        err = "--stereo opus and --stereo ms need a two-channel input.";
        return false;
    }
    if (so.side_bps != 0 && (so.choice == StereoChoice::Opus || so.choice == StereoChoice::Mono)) {
        err = "--side-bps goes with Mid and Side, not with --stereo opus or --stereo mono.";
        return false;
    }
    const double net[2] = {layerNetBitrate(cfg, mode, 0) * (1.0 - so.service_share), layerNetBitrate(cfg, mode, 1)};
    if (p.layered) {
        p.bps      = so.mid_bps != 0 ? so.mid_bps : layerDefaultBps(net[0]);
        p.side_bps = so.side_bps != 0 ? so.side_bps : layerDefaultBps(net[1]);
    } else {
        p.bps = opus_bps;
    }
    if (channels >= 2) {
        switch (so.choice) {
            case StereoChoice::Auto:
                p.form = chooseStereoForm(so.voice, kCliFrameMs, p.layered ? p.side_bps : p.bps,
                                          StereoForm::Mono, p.layered);
                break;
            case StereoChoice::Mono: p.form = StereoForm::Mono; break;
            case StereoChoice::Opus: p.form = StereoForm::OpusStereo; break;
            case StereoChoice::Ms:   p.form = StereoForm::MidSide; break;
        }
    }
    if (p.form == StereoForm::MidSide && !p.layered) {
        const uint32_t floor_bps = pairFloorBps(kCliFrameMs);
        if (p.bps < floor_bps) {
            err = "--stereo ms needs at least " + std::to_string(floor_bps) +
                  " bps in a one-layer mode.";
            return false;
        }
        const PairRates r = pairRatesInOneLayer(p.bps, audio_rate, kCliFrameMs);
        p.bps = r.mid;
        p.side_bps = r.side;
    }

    // Each layer against what its packets cost with their headers. A stream the
    // link cannot carry in real time would still encode to a file but not play
    // back at its own speed.
    const auto bytes = [](uint32_t bps) {
        return static_cast<size_t>(static_cast<double>(bps) * kCliFrameS / 8.0 + 0.5);
    };
    const auto link_bps = [](size_t n) { return static_cast<double>(n) * 8.0 / kCliFrameS; };
    const bool pair = p.form == StereoForm::MidSide;
    size_t need0 = bytes(p.bps) + kPacketOverheadBytes;
    if (pair && !p.layered) need0 += bytes(p.side_bps) + kPacketOverheadBytes;
    const size_t need1 = pair && p.layered ? bytes(p.side_bps) + kPacketOverheadBytes : 0;
    char text[400];
    const unsigned fft = cfg.ofdm.fft_size, sr = cfg.ofdm.sample_rate;
    if (net[0] < link_bps(need0)) {
        if (p.layered)
            std::snprintf(text, sizeof(text),
                "the strong layer of %s carries %.0f bit/s at -F %u, -s %u, and the Mid at %u bps "
                "needs %.0f: lower --mid-bps or pick a faster layered mode.",
                mode_name.c_str(), net[0], fft, sr, p.bps, link_bps(need0));
        else if (pair)
            std::snprintf(text, sizeof(text),
                "Mid and Side at %u and %u bps need %.0f bit/s on the link but %s carries %.0f "
                "bit/s at -F %u, -s %u: lower -b, or pick a weaker-protection -f (higher rate).",
                p.bps, p.side_bps, link_bps(need0), mode_name.c_str(), net[0], fft, sr);
        else
            std::snprintf(text, sizeof(text),
                "Opus at %u bps needs %.0f bit/s on the link (%zu bytes per %.0f ms packet plus "
                "%zu bytes of header and CRC) but %s carries %.0f bit/s at -F %u, -s %u.\n"
                "       Lower -b, or pick a weaker-protection -f (higher rate).",
                p.bps, link_bps(need0), bytes(p.bps), static_cast<double>(kCliFrameMs),
                kPacketOverheadBytes, mode_name.c_str(), net[0], fft, sr);
        err = text;
        return false;
    }
    if (need1 != 0 && net[1] < link_bps(need1)) {
        std::snprintf(text, sizeof(text),
            "the weak layer of %s carries %.0f bit/s at -F %u, -s %u, and the Side at %u bps needs "
            "%.0f: lower --side-bps or pick a faster layered mode.",
            mode_name.c_str(), net[1], fft, sr, p.side_bps, link_bps(need1));
        err = text;
        return false;
    }
    return true;
}

/** "mono", "Opus stereo", or "Mid and Side". */
/** The form as the service descriptor names it. */
inline ServiceForm serviceFormOf(StereoForm f) {
    return f == StereoForm::MidSide      ? ServiceForm::MidSide
           : f == StereoForm::OpusStereo ? ServiceForm::Stereo
                                         : ServiceForm::Mono;
}

inline const char* stereoFormName(StereoForm f) {
    return f == StereoForm::MidSide ? "Mid and Side"
         : f == StereoForm::OpusStereo ? "Opus stereo" : "mono";
}

/** One program, frame by frame, into stream 0 of a CarrierTx. */
class AudioSender {
public:
    /** `stream` gives the sample rate, the content settings, and in `channels`
     *  the program's channels (1 or 2). */
    AudioSender(const OpusConfig& stream, const SendPlan& plan) : plan_(plan) {
        OpusConfig oc = stream;
        channels_ = oc.channels;
        frame_samples_ = static_cast<size_t>(oc.frameSamples());
        oc.channels = 1;
        oc.bitrate = plan.bps;
        // Mid and Side, and the mono packets of voice or of a layered mode, come
        // from the pair encoder. Music in one layer has one two-channel encoder.
        if (channels_ == 1) {
            one_ = std::make_unique<OpusAudioEncoder>(oc);
        } else if (plan.form == StereoForm::MidSide ||
                   (plan.form == StereoForm::Mono &&
                    (plan.layered || oc.content == OpusContentType::Voice))) {
            pair_ = std::make_unique<StereoEncoder>(
                oc, plan.bps, std::max(kOpusFloorBps, plan.side_bps));
        } else {
            oc.channels = 2;
            one_ = std::make_unique<OpusAudioEncoder>(oc);
            one_->forceChannels(plan.form == StereoForm::OpusStereo ? 2 : 1);
        }
    }

    /** Samples per channel in a frame. */
    size_t frameSamples() const { return frame_samples_; }

    struct Packet {
        std::vector<uint8_t> data;
        int layer = 0;
    };

    enum class Result { Sent, OpusFailed, Refused };

    /** Queue one frame of frameSamples() interleaved samples per channel. */
    Result send(CarrierTx& tx, const float* pcm) {
        sent_.clear();
        if (plan_.form == StereoForm::MidSide) {
            StereoFrame f;
            if (!pair_->encode(pcm, f)) return Result::OpusFailed;
            const CarrierPairPush got = tx.pushPair(0, f.mid.data(), f.mid.size(), f.side.data(),
                                                    f.side.size(), f.pair, kCliFrameS);
            last_bytes_ = f.mid.size() + f.side.size();
            if (got == CarrierPairPush::Refused) return Result::Refused;
            if (got == CarrierPairPush::Both)
                sent_.push_back({std::move(f.side), plan_.layered ? 1 : 0});
            sent_.push_back({std::move(f.mid), 0});
        } else {
            std::vector<uint8_t> packet;
            if (pair_) {
                if (!pair_->encodeMono(pcm, packet)) return Result::OpusFailed;
            } else {
                if (channels_ == 2 && plan_.form == StereoForm::Mono) {
                    mean_.resize(2 * frame_samples_);
                    for (size_t i = 0; i < frame_samples_; ++i)
                        mean_[2 * i] = mean_[2 * i + 1] = 0.5f * (pcm[2 * i] + pcm[2 * i + 1]);
                    pcm = mean_.data();
                }
                if (!one_->encode(pcm, packet)) return Result::OpusFailed;
            }
            last_bytes_ = packet.size();
            if (!tx.push(0, packet.data(), packet.size())) return Result::Refused;
            sent_.push_back({std::move(packet), 0});
        }
        ++frames_;
        return Result::Sent;
    }

    /** The packets the last send() queued, in the order they were queued. */
    const std::vector<Packet>& sent() const { return sent_; }
    /** Bytes of the last frame's packets. */
    size_t lastBytes() const { return last_bytes_; }
    /** Duration of the audio queued so far. */
    double audioSeconds() const { return static_cast<double>(frames_) * kCliFrameS; }

private:
    SendPlan plan_;
    unsigned channels_ = 1;
    size_t frame_samples_ = 0;
    std::unique_ptr<OpusAudioEncoder> one_;
    std::unique_ptr<StereoEncoder> pair_;
    std::vector<Packet> sent_;
    std::vector<float> mean_;
    size_t last_bytes_ = 0;
    uint64_t frames_ = 0;
};

/** --side received|blend. */
inline bool parseSideOption(const std::string& v, bool& received_only, std::string& err) {
    if (v != "received" && v != "blend") {
        err = "'" + v + "' is not a valid value for --side (received or blend).";
        return false;
    }
    received_only = v == "received";
    return true;
}

/** One stream out of a CarrierRx, as interleaved left and right at 48 kHz. */
class AudioReceiver {
public:
    /** `declared_layered`: the preamble's declared modes hold a layered one, so
     *  every stream is held back for its Sides from the first packet on.
     *  Otherwise the hold starts with the first packet of a layered mode. */
    AudioReceiver(const CarrierLinkConfig& cfg, bool declared_layered, bool received_side_only)
        : cfg_(cfg), dec_(decoderConfig()) {
        dec_.setReceivedSideOnly(received_side_only);
        if (declared_layered) startHold();
    }

    /** The packets of stream `stream` that `rx` gave out since the last call, all
     *  of one process() call, in its order. Appends what plays with them to `lr`
     *  and empties `packets`. */
    void take(CarrierRx& rx, uint32_t stream, std::vector<LinkPacket>& packets, std::vector<float>& lr) {
        // What the receiver learned since about packets it gave out before.
        PairAmendment later;
        while (rx.popAmended(later)) {
            if (later.stream != stream) continue;
            wide_ = wide_ || later.packet.role != PacketRole::Ordinary;
            const auto p = std::find_if(packets.begin(), packets.end(), [&](const LinkPacket& q) {
                return q.tag == later.packet.tag;
            });
            if (p == packets.end()) {
                dec_.amend(later.packet);
                continue;
            }
            p->role       = later.packet.role;
            p->pair_known = later.packet.pair_known;
            p->pair       = later.packet.pair;
        }
        for (const LinkPacket& p : packets) {
            wide_ = wide_ || p.layer != 0 || p.role != PacketRole::Ordinary ||
                    StereoDecoder::isStereoPacket(p.data.data(), p.data.size());
            if (p.layered && !holding_) startHold();
        }
        // A frame's packets come strong layer first, and its Sides have to be in
        // the queue before its Mids push others out.
        for (auto from = packets.begin(); from != packets.end();) {
            const auto weak = std::find_if(from, packets.end(),
                                           [](const LinkPacket& p) { return p.layer != 0; });
            const auto to = std::find_if(weak, packets.end(),
                                         [](const LinkPacket& p) { return p.layer == 0; });
            for (auto p = weak; p != to; ++p) dec_.receive(*p, lr);
            for (auto p = from; p != weak; ++p) dec_.receive(*p, lr);
            from = to;
        }
        packets.clear();
    }

    /** At the end of a stream: play what is held for its Side. */
    void finish(std::vector<float>& lr) {
        while (dec_.drainOne(lr) > 0) {}
    }

    /** Left and right of the program can differ: it brought a two-channel
     *  packet or a pair. */
    bool wide() const { return wide_; }
    const StereoDecoder& decoder() const { return dec_; }

private:
    static OpusConfig decoderConfig() {
        OpusConfig oc;
        oc.sample_rate = 48000;
        oc.channels    = 1;
        oc.bitrate     = 32000;
        oc.frame_ms    = kCliFrameMs;
        return oc;
    }

    void startHold() {
        holding_ = true;
        dec_.setHold([cfg = cfg_](double opus_frame_s) {
            return pairHoldPackets(cfg, opus_frame_s);
        });
    }

    CarrierLinkConfig cfg_;
    StereoDecoder dec_;
    bool holding_ = false;
    bool wide_ = false;
};

} // namespace cli
} // namespace gw
