// Mid and Side pairs from one coordinator to another, over the packets and containers of the link in
// a uniform mode: what is sent, what is heard, and what a listener is told, with and without losses.
#include "../include/link_modes.hpp"
#include "../include/multi_stream.hpp"
#include "speech_like.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace gw;
using namespace gw_test;

namespace {

int g_failed = 0;
void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++g_failed;
}

StreamConfig voice(uint8_t channels, uint32_t bps, uint32_t frame_ms = 20) {
    StreamConfig sc;
    sc.enabled = true;
    sc.channels = channels;
    sc.bitrate_bps = bps;
    sc.frame_ms = frame_ms;
    sc.app = OpusApplication::VoIP;
    return sc;
}

// The packets a coordinator makes of what waits in it, a Side ahead of its Mid.
std::vector<LinkPacket> send(MultiStreamCoordinator& tx) {
    std::vector<LinkPacket> out;
    const auto one = [&out](uint8_t id, const std::vector<uint8_t>& d, PacketRole role) {
        LinkPacket p;
        p.stream = id;
        p.data = d;
        p.flags = static_cast<uint8_t>(role);
        out.push_back(p);
    };
    tx.encodeIntoPackets([](size_t, size_t) { return true; },
                         [&](uint8_t id, const uint8_t* d, size_t n) {
                             one(id, std::vector<uint8_t>(d, d + n), PacketRole::Ordinary);
                             return true;
                         },
                         [&](uint8_t id, const StereoFrame& f, double) {
                             one(id, f.side, PacketRole::Side);
                             one(id, f.mid, PacketRole::Mid);
                             return true;
                         });
    return out;
}

// The receiving end of the link: packets in containers, some of which are lost.
struct Channel {
    explicit Channel(MultiStreamCoordinator& r) : rx(r) {}
    MultiStreamCoordinator& rx;
    LinkPacketizer out;
    LinkDepacketizer in;
    std::array<UniformPairer, kLinkMaxStreams> pairer{};
    std::array<LinkPacket, kLinkMaxStreams> side{};
    std::array<std::vector<float>, kLinkMaxStreams> heard;
    std::function<void(const LinkPacket& side, const LinkPacket& mid)> on_pair;
    uint8_t seq = 0;
    size_t lost = 0, containers = 0, mids = 0, pairs = 0;
    double rate = 0.0;      // bytes a second
    double missing = 0.0;   // bytes of lost containers since the last packet

    void hear() {
        std::vector<float> lr(2 * 4096);
        for (size_t id = 0; id < kLinkMaxStreams; ++id)
            while (const size_t n = rx.pullRXFrames(id, lr.data(), 4096))
                heard[id].insert(heard[id].end(), lr.begin(), lr.begin() + static_cast<ptrdiff_t>(2 * n));
    }
    void deliver(LinkPacket p) {
        if (p.gap_before) {
            for (UniformPairer& u : pairer) u.lost();
            if (rate > 0.0) rx.onFrameLostDuration(missing / rate, 0xFFFFFFFFu, rate);
            missing = 0.0;
        }
        const PairResult got = pairer[p.stream].push(p.flags, 0);
        p.role = got.now.role;
        p.pair_known = got.now.pair_known;
        p.pair = got.now.pair;
        if (p.role == PacketRole::Side) { side[p.stream] = std::move(p); return; }
        mids += p.role == PacketRole::Mid;
        if (got.n_amended > 0) {
            LinkPacket& s = side[p.stream];
            s.pair_known = true;
            s.pair = p.pair;
            ++pairs;
            if (on_pair) on_pair(s, p);
            rx.onPacket(s);
        }
        rx.onPacket(p);
        hear();
    }
    // Containers of 60 bytes. A lost one costs its share of the audio at `bytes_per_second`.
    void carry(const std::vector<LinkPacket>& packets, double bytes_per_second,
               const std::function<bool()>& lose) {
        rate = bytes_per_second;
        for (const LinkPacket& p : packets) (void)out.push(p.stream, p.data.data(), p.data.size(), p.flags);
        while (out.queuedBytes() >= 60) {
            std::vector<uint8_t> box(60);
            uint16_t pointer = 0;
            (void)out.fillContainer(box.data(), box.size(), pointer);
            const uint8_t n = seq;
            seq = static_cast<uint8_t>((seq + 1) & 31);
            ++containers;
            if (lose()) {
                ++lost;
                in.onLost();
                missing += 60.0;
                continue;
            }
            in.onContainer(box.data(), box.size(), pointer, n);
            LinkPacket p;
            while (in.pop(p)) deliver(p);
        }
    }
};

double packetRate(const StreamConfig& sc) {   // bytes a second on the link, headers included
    return sc.bitrate_bps / 8.0 + 4.0 * 1000.0 / sc.frame_ms;
}

// The Mids are those of a mono stream fed (L + R) / 2, and what a listener without the Sides'
// weight hears in the middle is that stream.
void mids() {
    std::printf("\n=== the Mid is a mono stream ===\n");
    MultiStreamCoordinator two, one;
    two.configureStream(0, voice(2, 48000));
    const uint32_t mid_bps = two.sendState(0).pair.mid;
    one.configureStream(0, voice(1, mid_bps));
    check(streamSentText(two.sendState(0)) == "Mid 23.2 + Side 23.2 kb/s",
          "48 kb/s after one header: " + streamSentText(two.sendState(0)));
    const std::vector<float> lr = talkersByTurns(4.0, 0.7);
    std::vector<float> m(960);
    bool same = true, order = true;
    for (size_t at = 0; at + 960 <= lr.size() / 2; at += 960) {
        two.pushTX(0, &lr[2 * at], 2 * 960);
        for (size_t i = 0; i < 960; ++i) m[i] = 0.5f * (lr[2 * (at + i)] + lr[2 * (at + i) + 1]);
        one.pushTX(0, m.data(), 960);
        const auto a = send(two), b = send(one);
        order = order && a.size() == 2 && a[0].flags == 2 && a[1].flags == 1 && b.size() == 1;
        same = same && order && a[1].data == b[0].data;
    }
    check(order, "each frame is a Side and then its Mid");
    check(same, "byte for byte the packets of a mono stream fed (L + R) / 2");
}

// The same sound in one Opus stereo packet a frame with in-band loss protection, at `bps`.
std::vector<float> opusStereo(const std::vector<float>& lr, uint32_t bps) {
    OpusConfig oc;
    oc.sample_rate = 48000;
    oc.channels = 2;
    oc.bitrate = bps;
    oc.frame_ms = 20.f;
    oc.content = OpusContentType::Voice;
    oc.application = OpusApplication::VoIP;
    oc.vbr = false;
    OpusAudioEncoder enc(oc);
    OpusAudioDecoder dec(oc);
    std::vector<uint8_t> packet;
    std::vector<float> all, pcm;
    for (size_t at = 0; at + 960 <= lr.size() / 2; at += 960) {
        if (!enc.encode(&lr[2 * at], packet) || dec.decode(packet.data(), packet.size(), pcm) == 0) return {};
        all.insert(all.end(), pcm.begin(), pcm.end());
    }
    return all;
}

std::vector<float> pairs(const std::vector<float>& lr, uint32_t bps, StreamAudio& read) {
    MultiStreamCoordinator tx, rx;
    const StreamConfig sc = voice(2, bps);
    tx.configureStream(0, sc);
    Channel air(rx);
    for (size_t at = 0; at + 960 <= lr.size() / 2; at += 960) {
        tx.pushTX(0, &lr[2 * at], 2 * 960);
        air.carry(send(tx), packetRate(sc), [] { return false; });
    }
    read = rx.rxImage(0).kind;
    return air.heard[0];
}

// Left and right through both codecs at the rates of a voice stream.
void separations() {
    std::printf("\n=== left and right, speech-like ===\n");
    const std::vector<float> turns = talkersByTurns(9.0, 1.5), both = talkersTogether(9.0);
    for (const uint32_t kbps : {16u, 24u, 32u, 48u, 64u, 128u}) {
        StreamAudio read = StreamAudio::None;
        const std::vector<float> a = pairs(turns, kbps * 1000, read), a1 = opusStereo(turns, kbps * 1000);
        const std::vector<float> b = pairs(both, kbps * 1000, read), b1 = opusStereo(both, kbps * 1000);
        const Separation s = separation(a, 48000, a.size() / 2), s1 = separation(a1, 48000, a1.size() / 2);
        const Separation t = separationTogether(both, b, 48000), t1 = separationTogether(both, b1, 48000);
        char m[240];
        std::snprintf(m, sizeof(m), "%3u kb/s, by turns: the silent side is %.1f and %.1f dB down (Opus stereo: %.1f and %.1f dB)",
                      kbps, s.left_db, s.right_db, s1.left_db, s1.right_db);
        // Two voice encoders differ by the codec's own error alone, which is about 25 dB down at any
        // rate; under 24 kb/s each has less than 12 kb/s, and the error grows.
        const double least = kbps < 24 ? 15.0 : 20.0;
        check(s.left_db > least && s.right_db > least && s.left_blocks > 20 && s.right_blocks > 20, m);
        std::snprintf(m, sizeof(m), "%3u kb/s, both at once: the wrong talker is %.1f and %.1f dB down (Opus stereo: %.1f and %.1f dB)",
                      kbps, t.left_db, t.right_db, t1.left_db, t1.right_db);
        check(t.left_db > (kbps < 24 ? 10.0 : 20.0) && t.right_db > (kbps < 24 ? 10.0 : 20.0) &&
                  t.left_blocks > 20, m);
        // What the pair is for: two voices at once stay apart where one Opus stereo packet of the
        // same rate joins them. From 128 kb/s on Opus stereo keeps them apart too.
        if (kbps <= 64)
            check(t.left_db > t1.left_db + 10.0 && t.right_db > t1.right_db + 10.0,
                  "at least 10 dB more than Opus stereo with loss protection");
        check(read == StreamAudio::Stereo, "and the listener reads Stereo");
    }
}

// A mono stream: the samples of one plain Opus decoder that recovers losses in the order the
// receiver has always used, bit for bit.
void monoExact(double loss) {
    MultiStreamCoordinator tx, rx;
    const StreamConfig sc = voice(1, 24000);
    tx.configureStream(0, sc);
    OpusConfig oc;
    oc.sample_rate = 48000;
    oc.bitrate = 24000;
    oc.frame_ms = 20.f;
    OpusAudioDecoder ref(oc);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const std::vector<float> x = speechLike(20.0, 130.0, 3);
    std::vector<float> want, got, pcm, lr(2 * 48000);
    const auto keep = [&](size_t n) { if (n) want.insert(want.end(), pcm.begin(), pcm.end()); };
    int run = 0;
    bool equal = true;
    for (size_t at = 0; at + 960 <= x.size(); at += 960) {
        tx.pushTX(0, &x[at], 960);
        for (const LinkPacket& p : send(tx)) {
            if (u(rng) < loss) { ++run; rx.onFrameLostDuration(0.02); continue; }
            if (run > 0 && at > 0 && !want.empty()) {
                int left = run;
                if (ref.dredAvailable()) {
                    const size_t f = ref.decodeFromDRED(p.data.data(), p.data.size(), run, pcm);
                    if (f > 0) { keep(pcm.size()); left = 0; }
                }
                for (int k = 0; k + 1 < left; ++k) keep(ref.decodePLC(pcm));
                if (left > 0) keep(ref.decodeFromFEC(p.data.data(), p.data.size(), pcm));
            }
            run = 0;
            keep(ref.decode(p.data.data(), p.data.size(), pcm));
            rx.onPacket(p);
            const size_t n = rx.pullRXFrames(0, lr.data(), 48000);
            for (size_t i = 0; i < n; ++i) {
                got.push_back(lr[2 * i]);
                equal = equal && lr[2 * i] == lr[2 * i + 1];
            }
        }
    }
    check(want.size() > 900000 && want == got && equal,
          "a mono stream with " + std::to_string(static_cast<int>(100 * loss)) +
              " % loss: the samples of a plain decoder, bit for bit, L = R");
    check(rx.rxImage(0).kind == StreamAudio::Mono, "and the listener reads Mono");
}

// Sides away for a minute, then back.
void sidesAway() {
    std::printf("\n=== the Sides stop for 60 s and come back ===\n");
    MultiStreamCoordinator tx, rx, mono;
    tx.configureStream(0, voice(2, 48000));
    const std::vector<float> lr = talkersByTurns(9.0, 1.5);
    std::vector<float> heard, plain, block(2 * 4800);
    std::string before, away, after;
    double worst = 0.0, step_in = 0.0, step_out = 0.0;
    uint32_t n = 0;
    const size_t frames = 70 * 50;
    for (size_t k = 0; k < frames; ++k) {
        const size_t at = (k * 960) % (lr.size() / 2 - 960);
        tx.pushTX(0, &lr[2 * at], 2 * 960);
        const auto packets = send(tx);
        const bool with = k < 250 || k >= 250 + 60 * 50;
        for (LinkPacket p : packets) {
            p.role = static_cast<PacketRole>(p.flags);
            p.pair_known = true;
            p.pair = n;
            if (p.role == PacketRole::Side) { if (with) rx.onPacket(p); continue; }
            rx.onPacket(p);
            p.role = PacketRole::Ordinary;
            mono.onPacket(p);
            ++n;
        }
        const size_t a = rx.pullRXFrames(0, block.data(), 4800);
        heard.insert(heard.end(), block.begin(), block.begin() + static_cast<ptrdiff_t>(2 * a));
        const size_t b = mono.pullRXFrames(0, block.data(), 4800);
        plain.insert(plain.end(), block.begin(), block.begin() + static_cast<ptrdiff_t>(2 * b));
        const std::string text = streamHeardText(rx.rxImage(0));
        if (k == 249) before = text;
        if (k == 250 + 55 * 50) away = text;
        if (k == frames - 1) after = text;
    }
    for (size_t i = 0; i < std::min(heard.size(), plain.size()); i += 2)
        worst = std::max(worst, std::fabs(0.5 * (static_cast<double>(heard[i]) + heard[i + 1]) - plain[i]));
    // The Side's step from sample to sample at the two changes, against its steps elsewhere.
    double steps = 0.0;
    for (size_t i = 2 * 48000; i + 2 < heard.size(); i += 2) {
        const double d = std::fabs(0.5 * ((static_cast<double>(heard[i + 2]) - heard[i + 3]) -
                                          (static_cast<double>(heard[i]) - heard[i + 1])));
        const size_t f = i / 2;
        if (f >= 250 * 960 - 2 && f < 254 * 960) step_out = std::max(step_out, d);
        else if (f >= 3250 * 960 - 2 && f < 3254 * 960) step_in = std::max(step_in, d);
        else steps = std::max(steps, d);
    }
    check(heard.size() == plain.size() && plain.size() == 2 * frames * 960,
          "as many samples as the Mid alone: no gap, no extra frame");
    char m[160];
    std::snprintf(m, sizeof(m), "(L+R)/2 is the Mid throughout: %.2g at most", worst);
    check(worst < 1e-6, m);
    std::snprintf(m, sizeof(m), "largest step of the Side %.3f and %.3f at the changes, %.3f elsewhere",
                  step_out, step_in, steps);
    check(step_out <= steps && step_in <= steps, m);
    check(before == "Stereo" && away == "Mono (width synthesized)" && after == "Stereo",
          "the readout: " + before + ", " + away + ", " + after);
}

// Random container loss: every Side that plays belongs to its Mid, and time does not slip.
void losses(double loss) {
    MultiStreamCoordinator tx, rx;
    const StreamConfig sc = voice(2, 32000);
    tx.configureStream(0, sc);
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::map<std::vector<uint8_t>, uint32_t> number;   // of each Side and Mid sent
    Channel air(rx);
    size_t wrong = 0, sent = 0;
    air.on_pair = [&](const LinkPacket& s, const LinkPacket& m) {
        if (s.data.size() > 8 && number[s.data] != number[m.data]) ++wrong;
    };
    const std::vector<float> lr = talkersByTurns(9.0, 1.5);
    for (size_t k = 0; k < 60 * 50; ++k) {
        const size_t at = (k * 960) % (lr.size() / 2 - 960);
        tx.pushTX(0, &lr[2 * at], 2 * 960);
        const auto packets = send(tx);
        for (const LinkPacket& p : packets) number[p.data] = static_cast<uint32_t>(k);
        sent += 960;
        air.carry(packets, packetRate(sc), [&] { return u(rng) < loss; });
    }
    const std::vector<float>& h = air.heard[0];
    // The longest run of silence, against the program's own pauses of 50 ms.
    size_t run = 0, longest = 0;
    for (size_t i = 0; i < h.size(); i += 2) {
        run = std::fabs(h[i]) + std::fabs(h[i + 1]) < 1e-4f ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    char m[200];
    std::snprintf(m, sizeof(m), "%2.0f %% container loss: %zu of %zu Mids came with their Side, %zu wrong",
                  100 * loss, air.pairs, air.mids, wrong);
    check(wrong == 0 && air.lost > 50 && air.pairs > air.mids / 4, m);
    const double slip = (static_cast<double>(h.size() / 2) - static_cast<double>(sent)) / 48000.0;
    std::snprintf(m, sizeof(m), "%.2f s of sound for %.2f s sent, longest silence %.0f ms",
                  static_cast<double>(h.size() / 2) / 48000.0, static_cast<double>(sent) / 48000.0,
                  static_cast<double>(longest) / 48.0);
    std::printf("  slip %.2f s\n", slip);
    check(longest < 48000 / 5, m);
    std::printf("  readout: %s\n", streamHeardText(rx.rxImage(0)).c_str());
}

// A pair, a mono stream, and an Opus stereo stream on one link.
void threeStreams() {
    std::printf("\n=== three streams ===\n");
    MultiStreamCoordinator tx, rx;
    tx.configureStream(0, voice(2, 32000));
    tx.configureStream(1, voice(1, 24000));
    StreamConfig music;
    music.enabled = true;
    music.channels = 2;
    music.bitrate_bps = 64000;
    tx.configureStream(2, music);
    const std::vector<float> lr = talkersByTurns(9.0, 1.5);
    Channel air(rx);
    size_t n = 0;
    std::vector<float> one(960), two(2 * 960);
    for (size_t at = 0; at + 960 <= lr.size() / 2; at += 960) {
        for (size_t i = 0; i < 960; ++i, ++n) {
            const double t = 6.283185307179586 * static_cast<double>(n) / 48000.0;
            one[i] = static_cast<float>(0.3 * std::sin(600.0 * t));
            two[2 * i] = static_cast<float>(0.3 * std::sin(3000.0 * t));
            two[2 * i + 1] = static_cast<float>(0.3 * std::sin(4700.0 * t));
        }
        tx.pushTX(0, &lr[2 * at], 2 * 960);
        tx.pushTX(1, one.data(), one.size());
        tx.pushTX(2, two.data(), two.size());
        air.carry(send(tx), 20000.0, [] { return false; });
    }
    const auto tone = [&](size_t id, size_t ch, double hz) {
        const std::vector<float>& x = air.heard[id];
        const size_t from = x.size() / 2 - 96000;
        double s = 0.0, c = 0.0;
        for (size_t i = 0; i < 96000; ++i) {
            const double w = 6.283185307179586 * hz * static_cast<double>(i) / 48000.0;
            s += x[2 * (from + i) + ch] * std::sin(w);
            c += x[2 * (from + i) + ch] * std::cos(w);
        }
        return 20.0 * std::log10(2.0 * std::sqrt(s * s + c * c) / 96000.0 + 1e-9);
    };
    const Separation s = separation(air.heard[0], 48000, air.heard[0].size() / 2);
    check(rx.rxImage(0).kind == StreamAudio::Stereo && s.left_db > 10.0 && s.right_db > 10.0,
          "stream 1 is the pair, left and right apart");
    check(rx.rxImage(1).kind == StreamAudio::Mono && tone(1, 0, 600.0) > -12.0 &&
              tone(1, 0, 3000.0) < -60.0 && tone(1, 1, 4700.0) < -60.0,
          "stream 2 is the mono program alone");
    check(rx.rxImage(2).kind == StreamAudio::Stereo && tone(2, 0, 3000.0) > -12.0 &&
              tone(2, 1, 4700.0) > -12.0 && tone(2, 0, 4700.0) < -35.0 && tone(2, 1, 3000.0) < -35.0 &&
              tone(2, 0, 600.0) < -60.0,
          "stream 3 is the music in Opus stereo alone");
}

// Every change of form on one stream: mono, pair, Opus stereo, and back.
void changes() {
    std::printf("\n=== changes of form ===\n");
    MultiStreamCoordinator tx, rx;
    Channel air(rx);
    const std::vector<float>& heard = air.heard[0];
    size_t n = 0, sent = 0;
    std::string read;
    // Two seconds of 200 Hz and its harmonics, louder on the left. Its level over
    // 5 ms, one period, is the same wherever they begin. A pure tone will not do:
    // at a constant 12 kb/s Opus lets one swing between nothing and 1.6 times
    // its level.
    std::vector<double> wave(240);
    double level = 0.0;
    for (size_t i = 0; i < wave.size(); ++i) {
        for (int h = 1; h <= 15; ++h)
            wave[i] += 0.6 / h * std::sin(6.283185307179586 * h * static_cast<double>(i) / 240.0 + h * h);
        level += 0.0625 * wave[i] * wave[i] / 240.0;
    }
    level = std::sqrt(level);
    const auto part = [&]() {
        std::vector<float> x(2 * 960);
        for (int k = 0; k < 100; ++k) {
            for (size_t i = 0; i < 960; ++i, ++n) {
                x[2 * i]     = static_cast<float>(0.3 * wave[n % 240]);
                x[2 * i + 1] = static_cast<float>(0.2 * wave[n % 240]);
            }
            tx.pushTX(0, x.data(), x.size());
            for (LinkPacket& p : send(tx)) air.deliver(std::move(p));
            sent += 960;
        }
        read += (read.empty() ? "" : ", ") + streamHeardText(rx.rxImage(0));
    };
    StreamConfig music = voice(2, 64000);
    music.app = OpusApplication::Audio;
    tx.configureStream(0, voice(2, 12000));   part();
    tx.allocateBudget(48000);                 part();   // the rate rises: the encoder stays
    tx.configureStream(0, music);             part();   // another content: another encoder
    tx.configureStream(0, voice(2, 48000));   part();
    tx.allocateBudget(12000);                 part();
    check(heard.size() == 2 * sent, "no frame added or lost");
    // The middle every 5 ms, from 20 ms before each change to 60 ms after it.
    double least[5] = {1.0, 1.0, 1.0, 1.0, 1.0};
    for (size_t c = 1; c < 5; ++c)
        for (size_t from = c * 96000 - 960; from < c * 96000 + 2880; from += 240) {
            double p = 0.0;
            for (size_t i = from; i < from + 240; ++i)
                p += std::pow(0.5 * (static_cast<double>(heard[2 * i]) + heard[2 * i + 1]), 2.0);
            least[c] = std::min(least[c], std::sqrt(p / 240.0) / level);
        }
    char m[160];
    std::snprintf(m, sizeof(m), "no gap at a change: the middle stays above %.2f, %.2f, %.2f, and %.2f of its level",
                  least[1], least[2], least[3], least[4]);
    check(std::min({least[1], least[2], least[3], least[4]}) > 0.4, m);
    check(read == "Mono, Stereo, Stereo, Stereo, Mono", "the readout: " + read);
}

} // namespace

int main() {
    mids();
    separations();
    std::printf("\n=== mono ===\n");
    monoExact(0.0);
    monoExact(0.06);
    sidesAway();
    std::printf("\n=== container loss ===\n");
    losses(0.05);
    losses(0.20);
    threeStreams();
    changes();
    std::printf("\n%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
