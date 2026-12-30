// The stream receiver tuning in by itself: it finds a preamble, reads the
// pilot word and the frame counter from the pilots behind it while it holds the
// samples, confirms the lock, and decodes from the first frame after the
// preamble on. Nothing tells it the word or the counter.
//
//   carrier_rx_acquire_test tune P [RUNS]   random tune-in instants on plan P
//   carrier_rx_acquire_test clock P [RUNS]  the same with the clock 200 ppm off
//   carrier_rx_acquire_test ppm P RUNS PPM  the same with the clock PPM off
//   carrier_rx_acquire_test chunks          the input cut in different ways
//   carrier_rx_acquire_test failed          attempts that fail, and what follows
//   carrier_rx_acquire_test frontend        the front end retunes during the attempt
//   carrier_rx_acquire_test fading P [RUNS] two equal paths that fade
//   carrier_rx_acquire_test afc             with the resampler's loop closed
//   carrier_rx_acquire_test link            CarrierTx into CarrierRx
//   carrier_rx_acquire_test cost            prints times
//
// Plans: 0 FFT 64, 1 SSB, 2 FFT 128, 3 FFT 256, 4 FFT 1024.

#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kTwoPi = 6.283185307179586476925;

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

std::vector<airtest::Plan> plans() {
    std::vector<airtest::Plan> p = airtest::measuredPlans();
    p.push_back({"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)});
    return p;
}

/// The way through a preamble is what is tried here, so the search by the
/// pilots, which may come first, is off (carrier_rx_air_lock_test has it).
CarrierLinkConfig preamblesAlone(CarrierLinkConfig cfg) {
    cfg.search_without_preamble = false;
    return cfg;
}

CarrierLinkConfig configOf(const OFDMParams& ofdm, uint8_t mode) {
    CarrierModes modes;
    modes.declared = {mode};
    return preamblesAlone(makeCarrierLinkConfig(ofdm, modes));
}

/// A stretch of a transmission without noise, and what each frame carried.
struct Stream {
    CarrierLinkConfig cfg;
    uint8_t mode = 48;
    ComplexBuf x;
    std::vector<ComplexBuf> cells;        ///< by frame
    std::vector<airtest::FrameInfo> frames;
    std::vector<double> start;            ///< received position of each frame's first symbol
    double sigma2 = 0.0;                  ///< noise for the stated level, a sample

    size_t preLen() const { return carrierPreambleSamples(cfg); }
    size_t frameLen() const { return static_cast<size_t>(cfg.air.frame.symbols) * cfg.ofdm.symbolLength(); }
    size_t cp() const { return cfg.ofdm.cpLength(); }
    uint32_t every() const { return cfg.air.preamble_every_frames; }
    double spacing() const { return static_cast<double>(cfg.ofdm.sample_rate) / cfg.ofdm.fft_size; }
};

Stream makeStream(const OFDMParams& ofdm, uint8_t mode, size_t n_frames, double ppm, double over_loss_db,
                  uint64_t first_frame = 0) {
    Stream s;
    s.cfg = configOf(ofdm, mode);
    s.mode = mode;
    airtest::SignalConfig sc;
    sc.ofdm = ofdm;
    sc.mode = mode;
    sc.preamble_long_syms = s.cfg.air.preamble_long_syms;
    sc.first_frame = first_frame;
    sc.clock_ppm = ppm;
    sc.fill_bytes = 20000;
    airtest::Signal sig(sc);
    for (size_t i = 0; i < n_frames; ++i) {
        sig.appendFrames(1, s.x);
        s.cells.push_back(sig.lastCells());
    }
    s.frames = sig.frames();
    for (const airtest::FrameInfo& f : s.frames) s.start.push_back(sig.rxPosition(static_cast<double>(f.tx_start)));
    sc.esn0_db = static_cast<double>(linkModeLossPointDb(mode)) + over_loss_db;
    s.sigma2 = airtest::Signal(sc).noiseVariance();
    return s;
}

/// x turned by `cfo_hz`, with noise.
ComplexBuf receivedFrom(const ComplexBuf& x, size_t from, size_t n, double cfo_hz, double fs, double sigma2, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
    ComplexBuf y(n);
    for (size_t i = 0; i < n; ++i) {
        const double turns = cfo_hz / fs * static_cast<double>(i);
        const std::complex<double> w = std::polar(1.0, kTwoPi * (turns - std::floor(turns)));
        const ComplexSample v = from + i < x.size() ? x[from + i] : ComplexSample(0.f, 0.f);
        const float re = g(rng), im = g(rng);
        y[i] = v * ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag())) + ComplexSample(re, im);
    }
    return y;
}

/// Packets a receiver delivers that starts with frame `first` and takes `n`.
std::vector<uint32_t> packetsFrom(const Stream& s, size_t first, size_t n) {
    AirStreamConfig rc;
    rc.plan = s.cfg.air.plan;
    rc.mode = s.mode;
    rc.P_pre = s.every();
    AirStreamDecoder ref(rc);
    LinkDepacketizer dep;
    const std::vector<float> nv(static_cast<size_t>(s.cfg.air.frame.cells_per_frame), 1e-4f);
    std::vector<uint32_t> ids;
    LinkPacket p;
    const uint64_t Z0 = s.frames[first].A / kAirSuperframeFrames;
    for (size_t i = first; i < first + n && i < s.frames.size(); ++i) {
        const uint64_t A = s.frames[i].A;
        ref.feedFrame(A / kAirSuperframeFrames - Z0, static_cast<uint32_t>(A % kAirSuperframeFrames),
                      s.cells[i].data(), nv.data(), dep);
        while (dep.pop(p)) ids.push_back(airtest::testPacketId(p));
    }
    return ids;
}

/// Most samples after its preamble an attempt of 20 frames may need.
size_t holdBound(const Stream& s) {
    return kAirAcquireEndFrames * s.frameLen() + (1 + (kAirAcquireEndFrames - 1) / s.every()) * s.preLen();
}

struct Result {
    std::vector<uint32_t> ids;
    std::vector<CarrierRxFrame> frames;
    CarrierRxStats st;
    CarrierAcquireInfo info;             ///< of the last attempt
    CarrierRxState state = CarrierRxState::Searching;
    bool capacity_kept = true;
    bool gain_held = true;
};

/// `max_frames` 0: no limit. Otherwise each part of the input is given with
/// that limit and nothing more is asked until the input has ended.
Result receive(CarrierRx& rx, const ComplexBuf& y, size_t chunk, size_t max_frames = 0) {
    Result r;
    const size_t capacity = rx.bufferCapacity();
    LinkPacket p;
    auto take = [&] {
        while (rx.pop(p)) r.ids.push_back(airtest::testPacketId(p));
        const std::vector<CarrierRxFrame> f = rx.takeFrames();
        r.frames.insert(r.frames.end(), f.begin(), f.end());
        if (rx.bufferCapacity() != capacity) r.capacity_kept = false;
        if (rx.gainShouldHold() != (rx.state() != CarrierRxState::Searching)) r.gain_held = false;
    };
    for (size_t at = 0; at < y.size(); at += chunk) {
        rx.process(y.data() + at, std::min(chunk, y.size() - at), max_frames);
        take();
    }
    if (max_frames != 0)
        for (int i = 0; i < 2000; ++i) { rx.process(nullptr, 0, max_frames); take(); }
    r.st = rx.stats();
    r.info = rx.acquisition();
    r.state = rx.state();
    return r;
}

/// The frame of the stream that follows the preamble the lock was made on, or
/// npos when there is none within half a cyclic prefix and a few samples.
size_t frameOf(const Stream& s, size_t from, const CarrierAcquireInfo& info, double reach) {
    for (size_t i = 0; i < s.start.size(); ++i)
        if (s.frames[i].preamble &&
            std::fabs(s.start[i] - static_cast<double>(s.cp()) / 2.0 -
                      static_cast<double>(from + info.at_preamble)) <= reach)
            return i;
    return static_cast<size_t>(-1);
}

// The carrier offset is turned out of the input with a phase that runs on from
// call to call. Its double rounds differently when the calls are cut
// differently, and a sample that a later retune finds in the buffer is turned
// twice and not once. So now and then a sample differs in its last bit, and the
// measured numbers with it.
constexpr double kRounding = 1e-4;
// The gain read from the data cells goes by a table, and a last bit may fall on
// its next step: 0.0005 dB of the error vector in one frame of 39.
constexpr double kRoundingEvm = 1e-2;

/// The same records, `from_hold` apart when `hold_too` is false: every count
/// equal, and the measured numbers within `tolerance` of each other (0: equal),
/// the error vector within kRoundingEvm.
bool sameFrames(const std::vector<CarrierRxFrame>& a, const std::vector<CarrierRxFrame>& b, bool hold_too,
                double tolerance = 0.0) {
    if (a.size() != b.size()) return false;
    auto differ_by = [](float u, float v, double most) {
        if (std::isnan(u) || std::isnan(v)) return std::isnan(u) != std::isnan(v);
        return std::fabs(static_cast<double>(u) - v) > most * std::max(1.0, std::fabs(static_cast<double>(u)));
    };
    auto differ = [&](float u, float v) { return differ_by(u, v, tolerance); };
    for (size_t i = 0; i < a.size(); ++i) {
        const CarrierRxFrame &p = a[i], &q = b[i];
        if (p.superframe != q.superframe || p.counter != q.counter || p.mode != q.mode || p.samples != q.samples ||
            p.had_preamble != q.had_preamble || p.word_ok != q.word_ok || p.symbols_held != q.symbols_held ||
            (hold_too && p.from_hold != q.from_hold) || p.stream.completed != q.stream.completed ||
            p.stream.decoded != q.stream.decoded || p.stream.failed != q.stream.failed ||
            p.stream.lost != q.stream.lost || p.stream.first_codeword != q.stream.first_codeword ||
            differ(p.power, q.power) || differ(p.snr_db, q.snr_db) ||
            differ_by(p.evm_db, q.evm_db, tolerance > 0.0 ? kRoundingEvm : 0.0) ||
            differ(p.word_power, q.word_power))
            return false;
    }
    return true;
}

/// The packets of a receiver that is told the word and the counter at the same
/// preamble, and whether its frames are those of `r`.
std::vector<uint32_t> givenPackets(const Stream& s, const ComplexBuf& y, const Result& r, bool& same_frames) {
    CarrierRx rx(s.cfg);
    rx.setAcquisitionForTest(airWordEncode(s.mode, 0), r.info.counter);
    const Result g = receive(rx, y, 4096);
    same_frames = sameFrames(g.frames, r.frames, false, kRounding);
    return g.ids;
}

/// What every tune-in must show. `y` starts at sample `from` of the stream.
/// Returns true when everything held. With the clock less than 100 ppm off
/// every packet must arrive; further off, those of a receiver that was told the
/// word and the counter.
double g_slip = 0.0, g_again = 0.0;

bool judge(const Stream& s, size_t from, const ComplexBuf& y, const Result& r, const std::string& tag, double reach,
           double ppm = 0.0) {
    const bool whole = std::fabs(ppm) < 100.0;
    const int before = g_failed;
    check(r.state == CarrierRxState::Locked && r.st.acquisitions == 1 && r.st.locks_lost == 0, tag + ": one confirmed lock");
    check(r.capacity_kept, tag + ": the sample buffer keeps its size");
    check(r.gain_held, tag + ": the gain holds exactly while not searching");
    check(r.st.hold_samples_max <= holdBound(s), tag + ": no more held than 20 frames and their preambles");
    if (r.st.acquisitions != 1 || r.frames.empty()) return false;
    const size_t F = frameOf(s, from, r.info, reach);
    check(F != static_cast<size_t>(-1), tag + ": the lock stands on a preamble");
    if (F == static_cast<size_t>(-1)) return false;
    const uint32_t f = static_cast<uint32_t>(s.frames[F].A % kAirSuperframeFrames);
    // The first reading is the whole slip, the second what the model left.
    const double slip = ppm * 1e-6 * static_cast<double>(s.frameLen());
    check(r.info.word_known && r.info.mode == s.mode && r.info.version == 0, tag + ": the right word");
    check(r.info.counter_known && r.info.counter == f && r.frames[0].counter == f, tag + ": the right counter");
    check(std::fabs(r.info.slip_samples + slip) < 0.15 && std::fabs(r.info.slip_again_samples) < 0.3,
          tag + ": the clock's slip, and next to nothing of it left once the model has it");
    check(r.info.last_fail == CarrierAcquireFail::None && r.info.frames_read >= (r.info.by_payload ? 3u : 5u), tag + ": the attempt's record");
    check(r.info.at_preamble < r.info.at_word && r.info.at_word < r.info.at_counter &&
              r.info.at_counter < r.info.at_confirmed && r.info.at_confirmed - r.info.at_preamble <= r.st.hold_samples_max,
          tag + ": the times of the decisions");
    g_slip = std::max(g_slip, std::fabs(r.info.slip_samples + slip));
    g_again = std::max(g_again, std::fabs(r.info.slip_again_samples));
    bool numbered = true, held = true;
    for (size_t i = 0; i < r.frames.size(); ++i) {
        numbered = numbered && r.frames[i].counter == (f + i) % kAirSuperframeFrames;
        held = held && r.frames[i].from_hold == (i < r.info.frames_read);
    }
    check(numbered, tag + ": frames in order from the first one after the preamble");
    check(held && r.st.frames_from_hold == r.info.frames_read, tag + ": the frames held are the first ones decoded");

    // Packets: those of the whole codewords from the frame after the preamble
    // on. A receiver that started with the first live frame has others.
    bool same_frames = false;
    const std::vector<uint32_t> given = givenPackets(s, y, r, same_frames);
    check(same_frames && given == r.ids, tag + ": the frames and packets of a receiver that was told word and counter");
    const std::vector<uint32_t> want = packetsFrom(s, F, r.frames.size());
    const std::vector<uint32_t> live = packetsFrom(s, F + r.info.frames_read, r.frames.size() - r.info.frames_read);
    size_t same = 0;
    while (same < want.size() && same < r.ids.size() && want[same] == r.ids[same]) ++same;
    check(!whole || (!want.empty() && same == want.size() && r.ids.size() == want.size()),
          tag + ": every packet from the first whole codeword after the preamble (" + std::to_string(same) + " of " +
              std::to_string(want.size()) + ", received " + std::to_string(r.ids.size()) + ")");
    check(!live.empty() && !want.empty() && live[0] != want[0], tag + ": control: a start with the live samples loses the first packets");
    return g_failed == before;
}

/// Random tune-in instants on plan `pi`.
void tuneIns(size_t pi, size_t runs, double ppm) {
    const airtest::Plan plan = plans()[pi];
    // An attempt starts within P_pre frames and takes 5 or a few more; the
    // packets of a robust mode follow after the interleaver's delay.
    constexpr size_t kSpan = 40, kInstants = 24;
    const Stream s = makeStream(plan.p, 48, kInstants + kSpan, ppm, 3.0, 50);
    const size_t pitch = s.x.size() / s.frames.size();
    std::mt19937_64 rng(1000 * pi + (ppm > 0.0 ? 1 : ppm < 0.0 ? 2 : 0));
    size_t right = 0;
    double frames = 0.0;
    uint64_t hold = 0, attempts = 0, read_max = 0, replaced = 0, tried = 0, decoded = 0;
    for (size_t t = 0; t < runs; ++t) {
        const size_t from = static_cast<size_t>(rng() % (kInstants * pitch));
        const double cfo = (static_cast<double>(rng() % 801) / 1000.0 - 0.4) * s.spacing();
        const ComplexBuf y = receivedFrom(s.x, from, kSpan * pitch, cfo, s.cfg.ofdm.sample_rate, s.sigma2, rng());
        // By the second reads alone, and with the decode of the held frames.
        CarrierRx by_reads(s.cfg);
        by_reads.setPayloadConfirmForTest(false);
        const Result a = receive(by_reads, y, 4096);
        CarrierRx rx(s.cfg);
        const Result r = receive(rx, y, 4096);
        const std::string tag = std::string(plan.name) + ", instant " + std::to_string(from) + ", " +
                                std::to_string(cfo) + " Hz";
        const double off = static_cast<double>(s.cp()) / 4.0 + 1.0;
        const bool right_by_reads = judge(s, from, y, a, tag + ", by the second reads", off, ppm);
        if (judge(s, from, y, r, tag, off, ppm) && right_by_reads) ++right;
        check(!a.info.by_payload && r.info.at_confirmed <= a.info.at_confirmed, tag + ": the decode confirms no later");
        tried += r.st.codewords;
        decoded += r.st.codewords_ok;
        frames += static_cast<double>(r.info.at_confirmed - r.info.at_preamble) / static_cast<double>(pitch);
        hold = std::max(hold, r.st.hold_samples_max);
        attempts += r.st.acq_attempts;
        read_max = std::max<uint64_t>(read_max, r.info.frames_read);
        replaced += r.info.counter_replaced;
    }
    std::printf("  %s, %+.0f ppm: %zu of %zu right, %llu attempts, confirmed after %.2f frames on average (at most %llu "
                "whole ones), counter replaced %llu, most held %llu of %zu samples, codewords %llu of %llu\n",
                plan.name, ppm, right, runs, static_cast<unsigned long long>(attempts), frames / static_cast<double>(runs),
                static_cast<unsigned long long>(read_max), static_cast<unsigned long long>(replaced),
                static_cast<unsigned long long>(hold), holdBound(s), static_cast<unsigned long long>(decoded),
                static_cast<unsigned long long>(tried));
    std::printf("  slip read off by at most %.3f samples a frame, left over at the second reading at most %.3f\n", g_slip, g_again);
}

// ---------------------------------------------------------------------------
// The input cut in different ways
// ---------------------------------------------------------------------------

bool sameInfo(const CarrierAcquireInfo& a, const CarrierAcquireInfo& b) {
    return a.mode == b.mode && a.counter == b.counter && a.frames_read == b.frames_read &&
           std::fabs(a.slip_samples - b.slip_samples) <= kRounding &&
           std::fabs(a.slip_again_samples - b.slip_again_samples) <= kRounding &&
           a.last_fail == b.last_fail && a.at_preamble == b.at_preamble && a.at_word == b.at_word &&
           a.at_counter == b.at_counter && a.at_confirmed == b.at_confirmed;
}

void chunks() {
    for (const size_t pi : {size_t{0}, size_t{1}}) {
        const airtest::Plan plan = plans()[pi];
        const Stream s = makeStream(plan.p, 48, 22, 40.0, 3.0, 61);
        const size_t from = s.preLen() + s.frameLen() / 3;
        const ComplexBuf y = receivedFrom(s.x, from, s.x.size() - from, 0.3 * s.spacing(), s.cfg.ofdm.sample_rate, s.sigma2, 5);
        CarrierRx first(s.cfg);
        const Result a = receive(first, y, 480);
        judge(s, from, y, a, std::string(plan.name) + ", parts of 480", static_cast<double>(s.cp()) / 4.0 + 1.0, 40.0);
        struct Way { size_t chunk, max_frames; };
        for (const Way& w : {Way{1, 0}, Way{7, 0}, Way{48000, 0}, Way{480, 1}, Way{7, 1}, Way{48000, 1}}) {
            CarrierRx rx(s.cfg);
            const Result b = receive(rx, y, w.chunk, w.max_frames);
            const std::string tag = std::string(plan.name) + ", parts of " + std::to_string(w.chunk) +
                                    (w.max_frames ? ", one frame a call" : "");
            check(b.ids == a.ids && !b.ids.empty(), tag + ": the same packets");
            check(sameFrames(a.frames, b.frames, true, kRounding), tag + ": the same frame records");
            double off = 0.0;
            for (size_t i = 0; i < a.frames.size() && i < b.frames.size(); ++i)
                off = std::max({off, std::fabs(static_cast<double>(a.frames[i].snr_db) - b.frames[i].snr_db),
                                std::fabs(static_cast<double>(a.frames[i].power) - b.frames[i].power),
                                std::fabs(static_cast<double>(a.frames[i].word_power) - b.frames[i].word_power)});
            std::printf("  %s: records differ by at most %.1e\n", tag.c_str(), off);
            check(sameInfo(a.info, b.info), tag + ": every decision at the same sample");
            check(b.st.hold_samples_max == a.st.hold_samples_max && b.capacity_kept, tag + ": the same hold, in the same buffer");
        }
        // reset() leaves nothing of the first run.
        first.reset();
        const Result c = receive(first, y, 480);
        check(c.ids == a.ids && sameFrames(a.frames, c.frames, true, 0.0) && sameInfo(a.info, c.info),
              std::string(plan.name) + ": the same again after reset()");
        std::printf("  %s: %zu packets, %zu frames, confirmed at sample %llu\n", plan.name, a.ids.size(), a.frames.size(),
                    static_cast<unsigned long long>(a.info.at_confirmed));
    }
}

// ---------------------------------------------------------------------------
// Attempts that fail
// ---------------------------------------------------------------------------

uint64_t failedCount(const CarrierRxStats& st) {
    uint64_t n = 0;
    for (const uint64_t v : st.acq_failed) n += v;
    return n;
}

void failed() {
    const std::vector<airtest::Plan> all = plans();
    for (size_t pi = 0; pi < all.size(); ++pi) {
        // A preamble with nothing behind it, and a transmission on another
        // carrier offset that begins inside the stretch the attempt holds.
        const Stream s = makeStream(all[pi].p, 48, 26, 0.0, 3.0, 0);
        const double fs = s.cfg.ofdm.sample_rate, off = 0.3 * s.spacing();
        const size_t gap = s.every() == 1 ? s.frameLen() / 3 : s.frameLen() * 5 / 2;
        ComplexBuf x(700, ComplexSample(0.f, 0.f));
        const double turn = 2.0 * off / fs;   // over the rest, which receivedFrom() turns by -off
        for (size_t i = 0; i < s.preLen(); ++i) {
            const std::complex<double> w = std::polar(1.0, kTwoPi * std::fmod(turn * static_cast<double>(i), 1.0));
            x.push_back(s.x[i] * ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag())));
        }
        x.resize(x.size() + gap, ComplexSample(0.f, 0.f));
        const size_t begins = x.size();
        x.insert(x.end(), s.x.begin(), s.x.end());
        const ComplexBuf y = receivedFrom(x, 0, x.size(), -off, fs, s.sigma2, 77 + pi);
        const std::string tag = std::string(all[pi].name) + ", a preamble with nothing behind it";
        for (const size_t max_frames : {size_t{0}, size_t{1}}) {
            CarrierRx rx(s.cfg);
            const Result r = receive(rx, y, 480, max_frames);
            check(r.st.acq_attempts == 2 && failedCount(r.st) == 1 &&
                      r.st.acq_failed[static_cast<size_t>(CarrierAcquireFail::PreambleAbsent)] == 1,
                  tag + ": the first attempt ends at the first preamble that is not there");
            check(r.st.acquisitions == 1 && r.st.locks_lost == 0 && r.st.frames_skipped == 0 &&
                      r.state == CarrierRxState::Locked, tag + ": the second one locks, and no lock counts as lost");
            check(std::fabs(static_cast<double>(r.info.at_preamble) - static_cast<double>(begins + s.preLen()) +
                            static_cast<double>(s.cp()) / 2.0) <= static_cast<double>(s.cp()) / 4.0 + 1.0,
                  tag + ": it locks on the first preamble of the transmission");
            check(std::fabs(static_cast<double>(rx.cfoHz()) + off) < 0.05 * s.spacing(),
                  tag + ": the first attempt's carrier offset is gone (" + std::to_string(rx.cfoHz()) + " Hz)");
            const std::vector<uint32_t> want = packetsFrom(s, 0, r.frames.size());
            check(!want.empty() && r.ids == want, tag + ": no packet of the transmission is lost");
            check(r.capacity_kept, tag + ": the sample buffer keeps its size");
        }
        std::printf("  %s: done\n", tag.c_str());
    }

    // The pilots of another interleaver seed behind preambles that fit.
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const Stream s = makeStream(all[pi].p, 48, pi == 1 ? 30 : 60, 0.0, 3.0, 0);
        const ComplexBuf y = receivedFrom(s.x, 0, s.x.size(), 0.0, s.cfg.ofdm.sample_rate, s.sigma2, 9);
        CarrierModes modes;
        modes.declared = {48};
        modes.interleaver_seed = kAirDefaultInterleaverSeed + 1;
        CarrierRx rx(preamblesAlone(makeCarrierLinkConfig(all[pi].p, modes)));
        const Result r = receive(rx, y, 480);
        const std::string tag = std::string(all[pi].name) + ", another seed";
        std::printf("  %s: %llu attempts, ended by", tag.c_str(), static_cast<unsigned long long>(r.st.acq_attempts));
        for (size_t i = 0; i < 11; ++i)
            if (r.st.acq_failed[i]) std::printf(" [%zu] %llu", i, static_cast<unsigned long long>(r.st.acq_failed[i]));
        std::printf("\n");
        check(r.st.acq_attempts >= 3, tag + ": its preambles are tried");
        check(r.st.acquisitions == 0 && r.frames.empty() && r.ids.empty() && r.st.locks_lost == 0, tag + ": no lock");
        check(failedCount(r.st) + (r.state == CarrierRxState::Acquiring ? 1 : 0) == r.st.acq_attempts,
              tag + ": every attempt is accounted for");
        check(r.st.acq_failed[0] == 0, tag + ": every failure has a reason");
        check(r.capacity_kept, tag + ": the sample buffer keeps its size");
    }
}

// ---------------------------------------------------------------------------
// A front end that retunes during the attempt
// ---------------------------------------------------------------------------

void frontEnd() {
    for (const size_t pi : {size_t{0}, size_t{1}}) {
        const airtest::Plan plan = plans()[pi];
        const Stream s = makeStream(plan.p, 48, 24, 0.0, 3.0, 0);
        const double fs = s.cfg.ofdm.sample_rate, off = 0.4 * s.spacing();
        // In the third frame the front end takes the offset out.
        const size_t step = static_cast<size_t>(s.start[2]) + s.frameLen() / 2;
        ComplexBuf x(s.x);
        for (size_t i = 0; i < x.size(); ++i) {
            const std::complex<double> w = std::polar(1.0, kTwoPi * std::fmod(off / fs * static_cast<double>(std::min(i, step)), 1.0));
            x[i] *= ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag()));
        }
        const ComplexBuf y = receivedFrom(x, 0, x.size(), 0.0, fs, s.sigma2, 31);
        for (const bool late : {false, true}) {   // told before the sample comes, or a few symbols after it
            CarrierRx rx(s.cfg);
            const size_t told_at = late ? step + 5 * s.cfg.ofdm.symbolLength() : step / 2;
            const ComplexBuf head(y.begin(), y.begin() + static_cast<std::ptrdiff_t>(told_at));
            const ComplexBuf tail(y.begin() + static_cast<std::ptrdiff_t>(told_at), y.end());
            const Result a = receive(rx, head, 480);
            const std::string tag = std::string(plan.name) + ", front end retuned, told " + (late ? "after it" : "before it");
            check(a.state == CarrierRxState::Acquiring && a.st.acq_attempts == 1, tag + ": during the attempt");
            rx.frontEndRetuned(off, step);
            const Result r = receive(rx, tail, 480);
            const std::vector<uint32_t> want = packetsFrom(s, 0, r.frames.size());
            std::printf("  %s: %llu attempts, packets %zu of %zu, offset left %.2f Hz\n", tag.c_str(),
                        static_cast<unsigned long long>(r.st.acq_attempts), r.ids.size(), want.size(), rx.coarseOffsetHz());
            check(r.st.acquisitions == 1 && r.st.acq_attempts == 1 && r.st.locks_lost == 0, tag + ": one attempt, one lock");
            check(!want.empty() && r.ids == want, tag + ": every packet from the first preamble on");
            check(std::fabs(rx.coarseOffsetHz()) < 0.05 * s.spacing(), tag + ": the receiver gives the offset up");
            check(std::fabs(static_cast<double>(rx.cfoHz()) - off) < 0.05 * s.spacing(), tag + ": the total stays the signal's");
            rx.reset();
            check(rx.cfoHz() == CarrierRx(s.cfg).cfoHz(), tag + ": reset() forgets what the front end took");
        }
    }
    // A step in the preamble's last symbol: most of the offset was measured
    // before it, so the lock has to take the step off again.
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{2}, size_t{3}}) {
        const airtest::Plan plan = plans()[pi];
        const Stream s = makeStream(plan.p, 48, 24, 6.0, 3.0, 0);
        const double fs = s.cfg.ofdm.sample_rate, off = 0.4 * s.spacing();
        const size_t step = static_cast<size_t>(s.start[0]) - s.cfg.ofdm.symbolLength() / 2;
        ComplexBuf x(s.x);
        for (size_t i = 0; i < x.size(); ++i) {
            const std::complex<double> w = std::polar(1.0, kTwoPi * std::fmod(off / fs * static_cast<double>(std::min(i, step)), 1.0));
            x[i] *= ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag()));
        }
        const ComplexBuf y = receivedFrom(x, 0, x.size(), 0.0, fs, s.sigma2, 32);
        CarrierRx rx(s.cfg);
        rx.frontEndRetuned(off, step);
        const Result r = receive(rx, y, 480);
        const std::vector<uint32_t> want = packetsFrom(s, 0, r.frames.size());
        const std::string tag = std::string(plan.name) + ", front end retuned in the preamble's last symbol";
        std::printf("  %s: packets %zu of %zu, offset left %.2f Hz\n", tag.c_str(), r.ids.size(), want.size(), rx.coarseOffsetHz());
        check(r.st.acquisitions == 1 && r.st.locks_lost == 0, tag + ": one lock");
        check(!want.empty() && r.ids == want, tag + ": every packet from the first preamble on");
    }
}

// ---------------------------------------------------------------------------
// Fading
// ---------------------------------------------------------------------------

/// One path's gain: a Gaussian Doppler spectrum of spread fd Hz (2 sigma).
struct Fader {
    std::vector<double> f, ph;
    double a = 0.0;
    Fader(std::mt19937_64& r, double fd, double power) {
        std::normal_distribution<double> n;
        constexpr int M = 24;
        for (int i = 0; i < M; ++i) {
            f.push_back(n(r) * fd * 0.5);
            ph.push_back(kTwoPi * static_cast<double>(r() >> 32) / 4294967296.0);
        }
        a = std::sqrt(power / M);
    }
    std::complex<double> at(double t) const {
        std::complex<double> s(0.0, 0.0);
        for (size_t i = 0; i < f.size(); ++i) s += std::polar(a, kTwoPi * f[i] * t + ph[i]);
        return s;
    }
};

void fading(size_t pi, size_t runs) {
    const airtest::Plan plan = plans()[pi];
    const double fd = pi == 1 ? 0.5 : 1.0;                     // Hz
    const size_t echo = pi == 1 ? 16 : 20u * plan.p.fft_size / 256u;   // samples between the paths
    constexpr size_t kSpan = 24;
    const Stream s = makeStream(plan.p, 48, kSpan + 2, 0.0, 3.0, 40);
    const double fs = s.cfg.ofdm.sample_rate;
    size_t confirmed = 0, right = 0, with_replaced = 0, replaced_right = 0;
    uint64_t by[11] = {}, attempts = 0;
    double left_over = 0.0, most_again = 0.0, frames = 0.0;
    const double limit = kAirSlipAgainLimitShare * airSlipGrid(*s.cfg.air.pilots).dmax;
    for (size_t t = 0; t < runs; ++t) {
        std::mt19937_64 rng(4000 + t);
        const Fader a(rng, fd, 0.5), b(rng, fd, 0.5);
        ComplexBuf x(s.x.size());
        constexpr size_t kStep = 32;   // a gain is read this often and drawn as a line between
        for (size_t i = 0; i < x.size(); i += kStep) {
            const std::complex<double> a0 = a.at(static_cast<double>(i) / fs), a1 = a.at(static_cast<double>(i + kStep) / fs);
            const std::complex<double> b0 = b.at(static_cast<double>(i) / fs), b1 = b.at(static_cast<double>(i + kStep) / fs);
            for (size_t k = 0; k < kStep && i + k < x.size(); ++k) {
                const double u = static_cast<double>(k) / kStep;
                std::complex<double> v = (a0 + (a1 - a0) * u) * std::complex<double>(s.x[i + k]);
                if (i + k >= echo) v += (b0 + (b1 - b0) * u) * std::complex<double>(s.x[i + k - echo]);
                x[i + k] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
        }
        const ComplexBuf y = receivedFrom(x, 0, x.size(), 0.0, fs, s.sigma2, 8000 + t);
        CarrierRx rx(s.cfg);
        LinkPacket p;
        // The first lock is judged; what a fade does to it later is not this test's.
        CarrierAcquireInfo info;
        for (size_t at = 0; at < y.size() && rx.stats().acquisitions == 0; at += 480) {
            // The call that locks decodes the frames held. In a deep fade the
            // lock can end in it, and a new attempt take the place of this one.
            const uint64_t before = rx.stats().acq_attempts;
            const uint64_t preamble = info.at_preamble;
            rx.process(y.data() + at, std::min<size_t>(480, y.size() - at));
            info = rx.acquisition();
            if (rx.stats().acquisitions > 0 && rx.stats().acq_attempts != before) {
                info = CarrierAcquireInfo();
                info.at_preamble = preamble;
            }
        }
        const CarrierRxStats st = rx.stats();
        attempts += st.acq_attempts;
        for (size_t i = 0; i < 11; ++i) by[i] += st.acq_failed[i];
        if (st.acquisitions == 0) continue;
        ++confirmed;
        const std::vector<CarrierRxFrame> f = rx.takeFrames();
        const size_t F = frameOf(s, 0, info, static_cast<double>(echo + s.cp() / 2));
        const bool ok = F != static_cast<size_t>(-1) && !f.empty() && f[0].mode == 48 &&
                        f[0].counter == s.frames[F].A % kAirSuperframeFrames;
        check(ok, std::string(plan.name) + ", run " + std::to_string(t) + ": the lock has the right word and counter");
        right += ok ? 1 : 0;
        if (ok) most_again = std::max(most_again, std::fabs(info.slip_again_samples));
        frames += f.empty() ? 0.0 : static_cast<double>(rx.stats().samples_in) / static_cast<double>(s.frameLen());
        if (info.counter_replaced > 0) {
            ++with_replaced;
            replaced_right += ok ? 1 : 0;
            left_over = std::max(left_over, std::fabs(info.slip_again_samples));
        }
    }
    std::printf("  %s, two paths, %.1f Hz: %zu runs, %llu attempts, %zu confirmed, %zu right; %zu after the counter was "
                "replaced, %zu of them right, slip left over at most %.2f samples a frame; failed by reason", plan.name, fd,
                runs, static_cast<unsigned long long>(attempts), confirmed, right, with_replaced, replaced_right, left_over);
    for (size_t i = 0; i < 11; ++i) std::printf(" %llu", static_cast<unsigned long long>(by[i]));
    std::printf("; %.2f frames from the start; second slip of a right lock at most %.2f, limit %.2f\n",
                confirmed ? frames / static_cast<double>(confirmed) : 0.0, most_again, limit);
    // An echo as strong as the direct path moves the mean delay by more than
    // half a cyclic prefix; that must not refuse a lock.
    check(by[static_cast<size_t>(CarrierAcquireFail::Timing)] * 50 <= runs,
          std::string(plan.name) + ": the check of the second slip refuses at most 1 lock of 50");
    check(most_again <= 0.8 * limit, std::string(plan.name) + ": the second slip of a right lock is well inside the limit");
    check(left_over < 0.5, std::string(plan.name) + ": the slip of the counter that replaced one is right as well");
    check(replaced_right == with_replaced, std::string(plan.name) + ": every counter that replaced one is right");
    // One attempt in five replaces its counter on SSB, one in fifty on FFT 64.
    if (pi == 1)
        check(with_replaced > 0, std::string(plan.name) + ": a counter was replaced during an attempt that locked");
    check(confirmed * 100 >= runs * 96, std::string(plan.name) + ": at least 96 of 100 lock");
}

// ---------------------------------------------------------------------------
// The resampler's loop, the real transmitter, and times
// ---------------------------------------------------------------------------

void afc() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const airtest::Plan plan = plans()[pi];
        for (const double ppm : {100.0, -100.0}) {
            Stream s = makeStream(plan.p, 48, 60, ppm, 6.0, 0);
            s.cfg.afc = true;
            const ComplexBuf y = receivedFrom(s.x, 0, s.x.size(), 0.0, s.cfg.ofdm.sample_rate, s.sigma2, 21);
            CarrierRx rx(s.cfg);
            const Result r = receive(rx, y, 480);
            const std::string tag = std::string(plan.name) + ", resampler on, " + std::to_string(static_cast<int>(ppm)) + " ppm";
            const std::vector<uint32_t> want = packetsFrom(s, 0, r.frames.size());
            std::printf("  %s: codewords %llu of %llu, packets %zu of %zu, clock read %.1f ppm\n", tag.c_str(),
                        static_cast<unsigned long long>(r.st.codewords_ok), static_cast<unsigned long long>(r.st.codewords),
                        r.ids.size(), want.size(), static_cast<double>(rx.clockPpm()));
            check(r.st.acquisitions == 1 && r.st.locks_lost == 0, tag + ": one lock");
            check(!want.empty() && r.ids == want, tag + ": every packet from the first preamble on");
            check(r.capacity_kept, tag + ": the sample buffer keeps its size");
        }
    }
}

void link() {
    std::vector<airtest::Plan> all = plans();
    {
        OFDMParams p = airtest::ofdmOf(256, 8000, CyclicPrefix::CP_1_8, 0);
        CarrierRun a; a.first_freq = -38; a.count = 77;
        p.explicit_runs = {a};
        all.push_back({"SSB, one run of 77", p});
    }
    for (const airtest::Plan& plan : all) {
        for (const uint8_t mode : {uint8_t{48}, uint8_t{12}}) {
            const std::string tag = std::string(plan.name) + " mode " + std::to_string(mode);
            CarrierModes modes;
            modes.declared = {48, 12};
            const CarrierLinkConfig cfg = preamblesAlone(makeCarrierLinkConfig(plan.p, modes));
            CarrierTx tx(cfg);
            check(tx.setMode(mode) && tx.restart({3, 56}), tag + ": the transmitter starts");
            ComplexBuf x(1500, ComplexSample(0.f, 0.f));
            size_t sent = 0, frames = 0, last = 0;
            while (frames < 400 && (last == 0 || frames < last + 3)) {
                if (frames < 14)
                    while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 400) {
                        const LinkPacket p = airtest::testPacket(static_cast<uint32_t>(sent));
                        if (!tx.push(static_cast<uint8_t>(sent % 7), p.data.data(), p.data.size())) break;
                        ++sent;
                    }
                tx.emitFrame(x);
                ++frames;
                if (last == 0 && frames >= 14 && tx.queuedBytes() == 0 && tx.framesUntilSent() == 0) last = frames;
            }
            double power = 0.0;
            for (size_t i = 1500; i < x.size(); ++i) power += std::norm(std::complex<double>(x[i]));
            power /= static_cast<double>(x.size() - 1500);
            const SubcarrierAllocation al = computeAllocation(plan.p);
            const double active = static_cast<double>(al.data_indices.size() + al.pilot_indices.size());
            const double esn0 = std::pow(10.0, (static_cast<double>(linkModeLossPointDb(mode)) + 3.0) / 10.0);
            const double spacing = static_cast<double>(plan.p.sample_rate) / plan.p.fft_size;
            const ComplexBuf y = receivedFrom(x, 0, x.size(), 0.2 * spacing, plan.p.sample_rate,
                                              power * plan.p.fft_size / (active * esn0), 100u + mode);
            CarrierRx rx(cfg);
            const Result r = receive(rx, y, 4096);
            size_t in_place = 0;
            while (in_place < r.ids.size() && r.ids[in_place] == in_place) ++in_place;
            std::printf("  %s: %zu frames sent, packets %zu, received %zu (%zu in place)\n", tag.c_str(), frames, sent,
                        r.ids.size(), in_place);
            check(last != 0 && sent > 0 && r.ids.size() == sent && in_place == sent, tag + ": every packet once, in order");
            check(r.st.acquisitions == 1 && r.st.acq_attempts == 1 && !r.frames.empty() && r.frames[0].counter == 56 &&
                      r.info.mode == mode, tag + ": locked at the first preamble, with the word and counter sent");
        }
    }
}

void cost() {
    using clock = std::chrono::steady_clock;
    auto ms = [](clock::time_point a, clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    const std::vector<airtest::Plan> all = plans();
    for (size_t pi = 0; pi < all.size(); ++pi) {
        for (const uint8_t mode : {uint8_t{48}, uint8_t{12}}) {
            const Stream s = makeStream(all[pi].p, mode, 26, 0.0, 3.0, 0);
            const ComplexBuf y = receivedFrom(s.x, 0, s.x.size(), 0.0, s.cfg.ofdm.sample_rate, s.sigma2, 3);
            const clock::time_point t0 = clock::now();
            CarrierRx rx(s.cfg);
            const clock::time_point t1 = clock::now();
            AirStreamConfig rc;
            rc.plan = s.cfg.air.plan;
            rc.mode = mode;
            rc.P_pre = s.every();
            const AirStreamDecoder d(rc);
            const clock::time_point t2 = clock::now();
            double attempt = 0.0, locked = 0.0, worst = 0.0;
            size_t frames = 0;
            for (size_t at = 0; at < y.size(); at += 480) {
                const bool was_locked = rx.state() == CarrierRxState::Locked;
                const clock::time_point a = clock::now();
                const size_t n = rx.process(y.data() + at, std::min<size_t>(480, y.size() - at), 1);
                const double took = ms(a, clock::now());
                if (!was_locked) attempt += took;
                else if (n) { locked += took; worst = std::max(worst, took); ++frames; }
            }
            const double per = frames ? locked / static_cast<double>(frames) : 0.0;
            const double lasts = 1000.0 * static_cast<double>(s.frameLen()) / s.cfg.ofdm.sample_rate;
            std::printf("  %s mode %d: a frame lasts %.0f ms and decodes in %.2f ms (at most %.2f), 20 in %.0f ms; "
                        "attempt %.1f ms in all; decoder built in %.2f ms, receiver in %.1f ms; buffer %zu samples\n",
                        all[pi].name, mode, lasts, per, worst, 20.0 * per, attempt, ms(t1, t2), ms(t0, t1), rx.bufferCapacity());
            check(frames >= 10, std::string(all[pi].name) + ": frames were timed");
            // Unoptimized code is several times slower, and that is no fault.
#ifdef NDEBUG
            const double allowed = lasts;
#else
            const double allowed = 6.0 * lasts;
#endif
            check(per < allowed, std::string(all[pi].name) + ": a frame decodes faster than it lasts");
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t p = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    const size_t runs = argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 0;
    if (p > 4) { std::printf("no such plan\n"); return 2; }
    if (what == "tune") tuneIns(p, runs ? runs : 20, 0.0);
    else if (what == "ppm") tuneIns(p, runs ? runs : 5, argc > 4 ? std::atof(argv[4]) : 0.0);
    else if (what == "clock") { tuneIns(p, runs ? runs : 5, 200.0); tuneIns(p, runs ? runs : 5, -200.0); }
    else if (what == "chunks") chunks();
    else if (what == "failed") failed();
    else if (what == "frontend") frontEnd();
    else if (what == "fading") fading(p, runs ? runs : 30);
    else if (what == "afc") afc();
    else if (what == "link") link();
    else if (what == "cost") cost();
    else { std::printf("no section '%s'\n", what.c_str()); return 2; }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
