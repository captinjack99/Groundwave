// A listener on default settings and a station that says what it sends: which streams are played,
// what stands on the screen, what the listener has turned off, and that no setting moves.
#include "engine_test_common.hpp"
#include "../include/config_json.hpp"
#include "../include/service_descriptor.hpp"
#include "../include/iq_converter.hpp"
#include "../include/opus_codec.hpp"

#include <map>
#include <random>

namespace gw {
struct EngineLinkPeer {
    static const TxFeedPlan& feed(AudioEngine& e) { return e.feedPlanOf(e.carriers_[0]); }
    static CarrierLinkConfig cfg(AudioEngine& e) { return e.carriers_[0].link_cfg; }
};
} // namespace gw

namespace {

using Setup = std::function<void(AppState&)>;
constexpr double kDevice = 48000.0;

/// What the station puts on the air, as its passband tap has it.
std::vector<float> sendAir(QCoreApplication& app, const char* name, const Setup& setup, double seconds,
                           const std::vector<Step>& steps = {}) {
    const std::string path = outDir() + "/engine_service_" + name + ".f32";
    std::remove(path.c_str());
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                setup(st);
                                ec.loopback_real_if = true;
                                ec.tx_passband_tap_path = path;
                            }, seconds, steps);
    for (const std::string& n : r.notices) std::printf("    station: %s\n", n.c_str());
    std::vector<float> x;
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        x.resize(static_cast<size_t>(std::max(fileSize(path), 0LL)) / sizeof(float));
        x.resize(std::fread(x.data(), sizeof(float), x.size(), f));
        std::fclose(f);
    }
    std::remove(path.c_str());
    check(static_cast<double>(x.size()) > 0.8 * seconds * kDevice, "the station sends");
    return x;
}

struct Heard {
    AppState::ServiceHeard service;
    std::array<double, MAX_STREAMS> loudest{};       ///< dB, over the run
    std::array<size_t, MAX_STREAMS> most_waiting{};  ///< samples for the monitor
    std::array<StreamImage, MAX_STREAMS> image{};
    double service_at = -1.0;
    uint64_t made_up = 0, dropped = 0;
    std::string before, after;                       ///< the settings, as a file holds them
};

/// A listener on `x`: default settings but for `channel`, which sets the channel alone.
Heard hear(QCoreApplication& app, const char* name, const Setup& channel, std::vector<float> x) {
    const std::string path = outDir() + "/engine_service_" + name + "_air.f32";
    std::mt19937_64 rng(5);
    std::normal_distribution<float> n(0.f, 1e-4f);
    for (float& v : x) v += n(rng);
    std::FILE* f = std::fopen(path.c_str(), "wb");
    const bool wrote = f && std::fwrite(x.data(), sizeof(float), x.size(), f) == x.size();
    if (f) std::fclose(f);
    check(wrote, "the samples were written");
    Heard h;
    h.loudest.fill(-60.0);
    const double seconds = static_cast<double>(x.size()) / kDevice - 0.05;
    std::vector<Step> steps;
    constexpr double kTick = 0.05;
    for (int i = 1; i * kTick < seconds; ++i) {
        const double t = i * kTick;
        steps.push_back({t, [&h, t](AudioEngine& e, AppState& st) {
                             std::vector<float> lr(static_cast<size_t>(2.0 * kTick * kDevice));
                             e.readMonitorFrames(lr.data(), lr.size() / 2);
                             for (size_t k = 0; k < MAX_STREAMS; ++k)
                                 h.most_waiting[k] = std::max(h.most_waiting[k], e.monitorWaiting(k));
                             std::lock_guard<std::mutex> lk(st.mtx);
                             if (h.before.empty()) h.before = serializeConfig(st);
                             if (st.service_heard[0].heard) {
                                 h.service = st.service_heard[0];
                                 if (h.service_at < 0.0) h.service_at = t;
                             }
                             for (size_t k = 0; k < MAX_STREAMS; ++k) {
                                 h.loudest[k] = std::max(h.loudest[k], static_cast<double>(st.stream_rms_db[k]));
                                 if (st.stream_audio[k].kind != StreamAudio::None) h.image[k] = st.stream_audio[k];
                             }
                             h.after = serializeConfig(st);
                         }});
    }
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                channel(st);
                                ec.loopback_real_if = true;
                                ec.rx_passband_source_path = path;
                            }, seconds, steps, [&](AudioEngine& e) {
                                h.made_up = e.monitorMadeUp();
                                h.dropped = e.monitorDropped();
                            }, false);
    for (const std::string& m : r.notices) std::printf("    listener: %s\n", m.c_str());
    std::remove(path.c_str());
    return h;
}

template <int Slot> void preset(AppState& st) { st.applyPreset(Slot); }

void setStream(AppState& st, size_t id, uint8_t channels, OpusApplication app, uint32_t ms, float hz, const char* name) {
    StreamConfig& s = st.stream_configs[id];
    s.enabled = true;
    s.channels = channels;
    s.app = app;
    s.frame_ms = ms;
    s.tone_freq_hz = hz;
    s.tone_amplitude = 0.3f;
    std::snprintf(s.name, sizeof s.name, "%s", name);
}

const ServiceStream* said(const Heard& h, uint8_t id) { return h.service.station.stream(id); }

// Streams 2 (stereo music) and 4 (voice, 40 ms); the listener's table has stream 0 alone.
void otherStreams(QCoreApplication& app) {
    std::printf("[a listener on default settings, a station with other streams]\n");
    const Setup station = [](AppState& st) {
        st.applyPreset(3);
        st.stream_configs[0].enabled = false;
        setStream(st, 2, 2, OpusApplication::Audio, 20, 440.f, "Main");
        setStream(st, 4, 1, OpusApplication::VoIP, 40, 700.f, "News & Weather");
        std::snprintf(st.station_name, sizeof st.station_name, "Hilltop <b>Radio</b>");
    };
    // A new name while it is on the air.
    const std::vector<float> air = sendAir(app, "other", station, 8.0, {{5.0, [](AudioEngine&, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        std::snprintf(st.stream_configs[4].name, sizeof st.stream_configs[4].name, "Sport");
    }}});
    const Heard h = hear(app, "other", preset<3>, air);
    std::printf("    \"%s\" after %.2f s; streams 0/2/4 at %.0f/%.0f/%.0f dB, %llu made up, %llu dropped\n",
                h.service.station.station.c_str(), h.service_at, h.loudest[0], h.loudest[2], h.loudest[4],
                static_cast<unsigned long long>(h.made_up), static_cast<unsigned long long>(h.dropped));
    check(h.service.station.station == "Hilltop <b>Radio</b>", "the station's name, as it was typed");
    check(h.service.station.streams.size() == 2 && said(h, 2) && said(h, 4), "two streams are announced");
    if (said(h, 2) && said(h, 4)) {
        check(said(h, 2)->form == ServiceForm::Stereo && !said(h, 2)->voice && said(h, 2)->frame_ms == 20.f &&
                  said(h, 2)->name == "Main", "stream 2: music in stereo, " + serviceStreamText(*said(h, 2)));
        check(said(h, 4)->form == ServiceForm::Mono && said(h, 4)->voice && said(h, 4)->frame_ms == 40.f,
              "stream 4: voice in mono, " + serviceStreamText(*said(h, 4)));
        check(said(h, 4)->name == "Sport", "the name changed while it was on the air");
    }
    check(h.loudest[2] > -30.0 && h.loudest[4] > -30.0, "both are heard");
    check(h.most_waiting[2] > 0 && h.most_waiting[4] > 0, "and played");
    check(twoChannels(h.image[2].kind) && h.image[4].kind == StreamAudio::Mono, "stream 2 in two channels, stream 4 in one");
    check(!h.before.empty() && h.before == h.after, "no setting of the listener has moved");

    const Heard off = hear(app, "off", [](AppState& st) { st.applyPreset(3); st.rx_streams_off = 1u << 2; }, air);
    check(off.service.station.streams.size() == 2, "the station still says so");
    check(off.loudest[2] > -30.0 && off.loudest[4] > -30.0, "a stream that is off is received");
    check(off.most_waiting[2] <= 240 && off.most_waiting[4] > 0, "and not played, the other one is (" +
              std::to_string(off.most_waiting[2]) + ", " + std::to_string(off.most_waiting[4]) + " samples waited)");
    check(off.before == off.after, "it stays off");

    // The station goes off the air and starts again.
    std::vector<float> twice = air;
    twice.insert(twice.end(), static_cast<size_t>(3.0 * kDevice), 0.f);
    twice.insert(twice.end(), air.begin(), air.end());
    const Heard again = hear(app, "again", [](AppState& st) { st.applyPreset(3); st.rx_streams_off = 1u << 2; },
                             std::move(twice));
    check(again.most_waiting[2] <= 240 && again.most_waiting[4] > 0, "it stays off after the station restarts (" +
              std::to_string(again.most_waiting[2]) + " samples waited)");
    check(again.before == again.after, "and no setting has moved");
}

// A Mid on the strong layer and a Side on the weak one.
void layered(QCoreApplication& app) {
    std::printf("[a pair in a two-layer mode]\n");
    const std::vector<float> air = sendAir(app, "pair", [](AppState& st) {
        st.applyPreset(8);
        setStream(st, 0, 2, OpusApplication::Audio, 20, 440.f, "");
        std::snprintf(st.station_name, sizeof st.station_name, "Two Layers");
    }, 8.0);
    const Heard h = hear(app, "pair", preset<8>, air);
    check(h.service.station.station == "Two Layers" && said(h, 0) && said(h, 0)->form == ServiceForm::MidSide,
          "announced as a Mid and a Side");
    check(h.image[0].kind == StreamAudio::Stereo && h.loudest[0] > -30.0, "and heard in stereo");
}

// No stream enabled on either side: the engine's own codec.
void ownCodec(QCoreApplication& app) {
    std::printf("[no stream enabled on either side]\n");
    const Setup none = [](AppState& st) { st.applyPreset(1); st.stream_configs[0].enabled = false; };
    const std::vector<float> air = sendAir(app, "own", none, 6.0);
    const Heard h = hear(app, "own", none, air);
    check(h.service.heard && h.service.station.station.empty() && h.service.station.streams.size() == 1 && said(h, 0) &&
              said(h, 0)->form == ServiceForm::Mono, "stream 0 in mono, no names");
    check(h.before == h.after, "no setting has moved");
}

// The slowest links: every message holds the audio up. It may be bridged, never cut.
void slow(QCoreApplication& app) {
    for (const size_t slot : {size_t{0}, size_t{6}}) {
        std::printf("[a slow link, preset %zu]\n", slot);
        Heard h[2];
        for (int with = 0; with < 2; ++with) {
            const std::vector<float> air = sendAir(app, "slow", [&](AppState& st) {
                st.applyPreset(static_cast<int>(slot));
                setStream(st, 0, 1, OpusApplication::VoIP, 60, 300.f, "");
                if (with) std::snprintf(st.station_name, sizeof st.station_name, "A Station With A Long Name 88.7");
            }, 70.0);
            h[with] = hear(app, "slow", [&](AppState& st) { st.applyPreset(static_cast<int>(slot)); }, air);
            std::printf("    %s: said after %.2f s, %.2f s of sound made up, %llu samples dropped\n",
                        with ? "31-byte name" : "no name", h[with].service_at,
                        static_cast<double>(h[with].made_up) / kDevice, static_cast<unsigned long long>(h[with].dropped));
        }
        check(h[1].service.station.station == "A Station With A Long Name 88.7", "the name is read");
        check(h[1].loudest[0] > -30.0, "the program is heard");
        check(h[1].dropped == 0, "nothing of it is dropped");
        check(h[1].made_up <= h[0].made_up + static_cast<uint64_t>(0.5 * kDevice),
              "the messages cost at most half a second of bridged sound in 70 s");
    }
}

/** A station of streams 0 and 2 the engine would not make: with no descriptor,
 *  or with one that also announces a stream 1 that never comes. */
std::vector<float> handMade(bool describe, double seconds) {
    OFDMParams ofdm;
    ofdm.fft_size = 256;
    ofdm.modulation = Modulation::QPSK;
    ofdm.sample_rate = 48000;
    ofdm.target_bw_hz = autoSignalBandwidthHz(48000.0, 12000.f);
    const CarrierLinkConfig cfg = cli::makeCliStreamConfig(ofdm, cli::cliLinkMode(Modulation::QPSK, FECRate::Rate_1_2), true);
    CarrierTx tx(cfg);
    if (describe) {
        ServiceDescriptor d;
        for (const uint8_t id : {uint8_t{0}, uint8_t{1}, uint8_t{2}}) {
            ServiceStream s;
            s.id = id;
            d.streams.push_back(s);
        }
        check(tx.setDescriptor(d), "the descriptor is taken");
    }
    OpusConfig oc;
    oc.bitrate = 12000;
    oc.dtx = false;
    OpusAudioEncoder zero(oc), two(oc);
    IQUpconverter up(48000, 12000.f);
    std::vector<float> air, a(960), b(960);
    std::vector<uint8_t> packet;
    const size_t want = static_cast<size_t>(seconds * kDevice);
    for (size_t t = 0; air.size() < want; t += 960) {
        for (size_t i = 0; i < 960; ++i) {
            a[i] = 0.3f * std::sin(6.2831853f * 440.f * static_cast<float>(t + i) / 48000.f);
            b[i] = 0.3f * std::sin(6.2831853f * 700.f * static_cast<float>(t + i) / 48000.f);
        }
        check(zero.encode(a.data(), packet) && tx.push(0, packet.data(), packet.size()), "stream 0 is queued");
        check(two.encode(b.data(), packet) && tx.push(2, packet.data(), packet.size()), "stream 2 is queued");
        while (tx.queuedBytes() >= tx.framePayloadBytes()) {
            ComplexBuf bb;
            tx.emitFrame(bb);
            std::vector<float> x;
            up.upconvert(bb, x);
            air.insert(air.end(), x.begin(), x.end());
        }
    }
    return air;
}

void foreign(QCoreApplication& app) {
    std::printf("[no descriptor, and a stream announced that never comes]\n");
    const Setup channel = [](AppState& st) {
        st.modem.sample_rate = 48000;
        st.modem.center_freq = 12000.f;
        st.modem.signal_bw = 0.f;
        st.ofdm.fft_size = 256;
        st.ofdm.sample_rate = 48000;
        st.ofdm.target_bw_hz = 0.f;
        st.ofdm.modulation = Modulation::QPSK;
        st.frame.fec_rate = FECRate::Rate_1_2;
    };
    Heard h[2];
    for (int described = 0; described < 2; ++described) {
        h[described] = hear(app, "foreign", channel, handMade(described != 0, 8.0));
        const Heard& x = h[described];
        std::printf("    %s: streams 0/2 at %.0f/%.0f dB, %llu made up, %llu dropped\n",
                    described ? "announced" : "silent", x.loudest[0], x.loudest[2],
                    static_cast<unsigned long long>(x.made_up), static_cast<unsigned long long>(x.dropped));
        check(x.loudest[0] > -30.0 && x.loudest[2] > -30.0, "both streams are heard");
        check(x.most_waiting[0] > 0 && x.most_waiting[2] > 0, "and played");
        check(x.most_waiting[1] == 0, "nothing waits for stream 1");
        check(x.dropped == 0, "nothing is dropped");
        check(!x.before.empty() && x.before == x.after, "no setting has moved");
    }
    check(!h[0].service.heard, "the station without a descriptor says nothing");
    check(h[1].service.heard && said(h[1], 1), "the other one announces stream 1");
    check(h[1].made_up <= h[0].made_up + static_cast<uint64_t>(0.2 * kDevice),
          "the stream that never comes costs no sound");
}

// The bound of the audio queue after another choice of preambles on the air.
void feedAfterPreambles(QCoreApplication& app) {
    std::printf("[the feed plan after another choice of preambles]\n");
    for (const int slot : {1, 5}) {
        bool taken = false, same = true;
        (void)runEngine(app, [slot](AppState& st, AudioEngineConfig&) { st.applyPreset(slot); }, 5.0,
                        {{3.0, [](AudioEngine& e, AppState& st) {
                              {
                                  std::lock_guard<std::mutex> lk(st.mtx);
                                  st.frame.preambles = AirPreambles::Cadence;
                              }
                              e.onConfigChanged();
                          }},
                         {4.8, [&](AudioEngine& e, AppState&) {
                              const CarrierLinkConfig cfg = EngineLinkPeer::cfg(e);
                              taken = cfg.air.preambles == AirPreambles::Cadence;
                              const TxFeedPlan& has = EngineLinkPeer::feed(e);
                              const TxFeedPlan right = makeTxFeedPlan(cfg, cfg.tx_mode, 0.02);
                              same = std::abs(has.bytes_per_second - right.bytes_per_second) < 1e-6 &&
                                     has.allowed == right.allowed;
                          }}});
        check(taken && same, "preset " + std::to_string(slot) + ": the plan is that of the preambles sent");
    }
}

// A two-channel WAV file of 1,000 frames that states `rate` Hz, on a mono stream.
void fileRate(QCoreApplication& app) {
    std::printf("[the rate a WAV file states]\n");
    for (const uint32_t rate : {1000000u, 1000001u, 4294967295u}) {
        const std::string path = outDir() + "/engine_service_rate.wav";
        std::vector<uint8_t> b;
        const auto put = [&b](uint32_t v, int n) {
            for (int i = 0; i < n; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
        };
        const auto tag = [&b](const char* t) { b.insert(b.end(), t, t + 4); };
        tag("RIFF"); put(36 + 4000, 4); tag("WAVE"); tag("fmt "); put(16, 4); put(1, 2); put(2, 2);
        put(rate, 4); put(rate * 4u, 4); put(4, 2); put(16, 2); tag("data"); put(4000, 4);
        for (int i = 0; i < 1000; ++i) {
            put(static_cast<uint32_t>(i * 16), 2);
            put(static_cast<uint32_t>(i * 16), 2);
        }
        std::FILE* f = std::fopen(path.c_str(), "wb");
        const bool wrote = f && std::fwrite(b.data(), 1, b.size(), f) == b.size();
        if (f) std::fclose(f);
        check(wrote, "the file was written");
        const auto t0 = std::chrono::steady_clock::now();
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                                    st.stream_configs[0].source = StreamAudioSource::File;
                                    std::snprintf(st.stream_configs[0].file_path,
                                                  sizeof st.stream_configs[0].file_path, "%s", path.c_str());
                                }, 0.2, {});
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::remove(path.c_str());
        std::printf("    %u Hz: %.1f s\n", rate, s);
        const bool refused = countNotices(r, "is not a WAV this build can read") == 1;
        check(refused == (rate > 1000000u), std::to_string(rate) + " Hz is " + (refused ? "refused" : "taken"));
        check(s < 10.0, "and the engine is not held up");
    }
}

// What the engine says of the station heard goes when the receiver that heard it does.
void gone(QCoreApplication& app) {
    std::printf("[the station heard, after its receiver has gone]\n");
    const auto look = [](AppState& st, size_t carrier) {
        std::lock_guard<std::mutex> lk(st.mtx);
        return st.service_heard[carrier];
    };
    const Setup named = [](AppState& st) { std::snprintf(st.station_name, sizeof st.station_name, "Hilltop"); };

    AppState::ServiceHeard running, stopped, refused;
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig&) { named(st); }, 9.0,
                    {{5.5, [&](AudioEngine& e, AppState& st) {
                          running = look(st, 0);
                          {
                              std::lock_guard<std::mutex> lk(st.mtx);
                              setModcod(st, Modulation::QPSK, FECRate::Rate_2_5);   // no such mode: refused
                          }
                          e.onConfigChanged();
                      }},
                     {8.5, [&](AudioEngine&, AppState& st) { refused = look(st, 0); }}});
    check(running.heard && running.station.station == "Hilltop", "heard while it runs");
    check(!refused.heard && refused.station.station.empty(), "nothing is heard on a refused link");
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig&) { named(st); }, 5.5, {}, nullptr, true,
                    [&](AppState& st) { stopped = look(st, 0); });
    check(!stopped.heard && stopped.station.station.empty(), "nothing is heard after the engine has stopped");

    AppState::ServiceHeard on, off;
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                        twoCarrierSetup(st);
                        named(st);
                    }, 14.0,
                    {{7.0, [&](AudioEngine& e, AppState& st) {
                          on = look(st, 1);
                          {
                              std::lock_guard<std::mutex> lk(st.mtx);
                              st.carrier2.enabled = false;
                              st.stream_configs[1].enabled = false;
                          }
                          e.onConfigChanged();
                      }},
                     {13.5, [&](AudioEngine&, AppState& st) { off = look(st, 1); }}});
    check(on.heard, "carrier 2 is heard while it runs");
    check(!off.heard && off.station.streams.empty(), "nothing is heard on a carrier that is off");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    const std::string part = argc > 1 ? argv[1] : "";
    const auto runs = [&](const char* name) { return part.empty() || part == name; };
    if (runs("streams")) otherStreams(app);
    if (runs("pair")) { layered(app); ownCodec(app); }
    if (runs("slow")) slow(app);
    if (runs("foreign")) foreign(app);
    if (runs("changes")) { gone(app); feedAfterPreambles(app); fileRate(app); }
    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed ? 1 : 0;
}
