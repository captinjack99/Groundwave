// The locked receiver of the stream air interface. The receiver is given the
// pilot word and the counter of the first frame after a preamble; it finds the
// preamble by its own search, and must deliver every packet of every whole
// codeword that follows, in order.
//
//   carrier_rx_air_test [fft64_48|fft64_12|ssb_48|default_48|default_12|controls|losses]
//
// Without an argument every section runs.

#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

/// Frames whose codewords must all arrive, and frames sent after them.
constexpr size_t kFrames = 70;
constexpr size_t kTailFrames = 2;

struct Variant {
    const char* name;
    bool   middle;        ///< tune in at a preamble in the middle of the stream
    double ppm;
    double cfo_sc;        ///< carrier offset, subcarriers
};

const Variant kVariants[] = {
    {"frame 0, plain", false, 0.0, 0.0},
    {"frame 0, +100 ppm", false, 100.0, 0.0},
    {"frame 0, +0.3 subcarrier", false, 0.0, 0.3},
    {"middle preamble, plain", true, 0.0, 0.0},
    {"middle preamble, +100 ppm", true, 100.0, 0.0},
    {"middle preamble, +0.3 subcarrier", true, 0.0, 0.3},
};

struct Run {
    std::vector<uint32_t> expected;   ///< packet ids of the whole codewords of kFrames frames
    std::vector<uint32_t> got;        ///< packet ids the receiver delivered
    std::vector<CarrierRxFrame> frames;
    CarrierRxStats stats;
    CarrierRxState state = CarrierRxState::Searching;
    CarrierLockLoss loss = CarrierLockLoss::None;
    uint32_t first_counter = 0;
    uint32_t preamble_every = 0;
    uint64_t slips = 0;   ///< repairs of samples lost or repeated
};

/// Damage done to the received samples before the receiver gets them.
struct Damage {
    size_t payload_for_preamble = 0;  ///< frame (not 0) whose preamble is overwritten with the samples before it
    size_t silent_from = 0;           ///< frame (not 0) from which on nothing is received
    std::vector<size_t> silent_preambles;   ///< frames (not 0) whose preamble alone is not received
};

void popAll(LinkDepacketizer& d, std::vector<uint32_t>& ids) {
    LinkPacket p;
    while (d.pop(p)) ids.push_back(airtest::testPacketId(p));
}

/// The run ends when the lock is lost: what the receiver then finds by itself
/// is not this test's. `seam_counter_step` and `seam_word_step` are added to what the receiver is
/// given (the controls).
Run run(const OFDMParams& ofdm, uint8_t mode, const Variant& v,
        uint32_t seam_counter_step, uint8_t seam_word_step, const Damage& damage = Damage()) {
    CarrierModes modes;
    modes.declared = {mode};
    const CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, modes);

    airtest::SignalConfig sc;
    sc.ofdm = ofdm;
    sc.mode = mode;
    sc.preamble_long_syms = cfg.air.preamble_long_syms;
    sc.esn0_db = static_cast<double>(linkModeLossPointDb(mode)) + 3.0;
    sc.clock_ppm = v.ppm;
    sc.delay_samples = 1500.0;
    sc.cfo_hz = v.cfo_sc * static_cast<double>(ofdm.sample_rate) / static_cast<double>(ofdm.fft_size);
    sc.seed = 11u + mode;
    sc.fill_bytes = 20000;
    airtest::Signal sig(sc);

    const uint32_t P = sig.P_pre();
    const size_t first = v.middle ? static_cast<size_t>(P) * (24u / P) : 0;

    AirStreamConfig rc;
    rc.plan = cfg.air.plan;
    rc.mode = mode;
    rc.P_pre = P;
    AirStreamDecoder ref(rc);
    LinkDepacketizer ref_dep;
    const std::vector<float> ref_nv(static_cast<size_t>(cfg.air.frame.cells_per_frame), 1e-4f);

    Run r;
    ComplexBuf samples;
    for (size_t i = 0; i < first + kFrames + kTailFrames; ++i) {
        sig.appendFrames(1, samples);
        if (i >= first && i < first + kFrames) {
            const uint64_t A = sig.frames()[i].A;
            ref.feedFrame(A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames),
                          sig.lastCells().data(), ref_nv.data(), ref_dep);
            popAll(ref_dep, r.expected);
        }
    }
    r.first_counter = static_cast<uint32_t>(first % kAirSuperframeFrames);

    r.preamble_every = P;

    const size_t pre_len = carrierPreambleSamples(cfg);
    if (damage.payload_for_preamble > 0) {
        const size_t at = static_cast<size_t>(
            sig.rxPosition(static_cast<double>(sig.frames()[damage.payload_for_preamble].tx_start))) - pre_len;
        const ComplexBuf before(samples.begin() + static_cast<std::ptrdiff_t>(at - pre_len),
                                samples.begin() + static_cast<std::ptrdiff_t>(at));
        std::copy(before.begin(), before.end(), samples.begin() + static_cast<std::ptrdiff_t>(at));
    }
    for (const size_t f : damage.silent_preambles) {
        const size_t at = static_cast<size_t>(sig.rxPosition(static_cast<double>(sig.frames()[f].tx_start)));
        std::fill(samples.begin() + static_cast<std::ptrdiff_t>(at - pre_len),
                  samples.begin() + static_cast<std::ptrdiff_t>(at), ComplexSample(0.f, 0.f));
    }
    if (damage.silent_from > 0) {
        const size_t at = static_cast<size_t>(
            sig.rxPosition(static_cast<double>(sig.frames()[damage.silent_from].tx_start)));
        std::fill(samples.begin() + static_cast<std::ptrdiff_t>(at), samples.end(), ComplexSample(0.f, 0.f));
    }

    // A receiver that tunes in later hears the stream from a little before the
    // preamble of that frame.
    size_t from = 0;
    if (first > 0) {
        const double start = sig.rxPosition(static_cast<double>(sig.frames()[first].tx_start));
        const size_t back = carrierPreambleSamples(cfg) + 3 * ofdm.symbolLength();
        from = static_cast<size_t>(start) - back;
    }

    CarrierRx rx(cfg);
    rx.setAcquisitionForTest(static_cast<uint8_t>(airWordEncode(mode, 0) + seam_word_step),
                             (r.first_counter + seam_counter_step) % kAirSuperframeFrames);
    LinkPacket p;
    for (size_t at = from; at < samples.size(); at += 4096) {
        rx.process(samples.data() + at, std::min<size_t>(4096, samples.size() - at));
        while (rx.pop(p)) r.got.push_back(airtest::testPacketId(p));
        std::vector<CarrierRxFrame> f = rx.takeFrames();
        r.frames.insert(r.frames.end(), f.begin(), f.end());
        if (rx.stats().locks_lost > 0) break;
    }
    r.stats = rx.stats();
    r.slips = rx.slipStatsForTest().slips;
    r.state = rx.state();
    r.loss = rx.lastLockLoss();
    check(rx.gainShouldHold() == (r.state != CarrierRxState::Searching), "the gain holds exactly while not searching");
    return r;
}

void section(const char* name, const OFDMParams& ofdm, uint8_t mode) {
    for (const Variant& v : kVariants) {
        const std::string tag = std::string(name) + " mode " + std::to_string(mode) + ", " + v.name;
        const Run r = run(ofdm, mode, v, 0, 0);

        const size_t n = r.expected.size();
        size_t same = 0;
        while (same < n && same < r.got.size() && r.got[same] == r.expected[same]) ++same;
        bool in_order = true;
        for (size_t i = 1; i < r.got.size(); ++i)
            if (r.got[i] != r.got[i - 1] + 1) in_order = false;

        uint32_t failed = 0, completed = 0, words = 0;
        double snr = 0.0;
        bool counted = r.frames.size() >= kFrames;
        for (size_t i = 0; i < r.frames.size() && i < kFrames; ++i) {
            const CarrierRxFrame& f = r.frames[i];
            const uint64_t A = r.first_counter + i;
            if (f.superframe != A / kAirSuperframeFrames || f.counter != A % kAirSuperframeFrames) counted = false;
            failed += f.stream.failed + f.stream.lost;
            completed += f.stream.completed;
            words += f.word_ok ? 1 : 0;
            snr += static_cast<double>(f.snr_db) / static_cast<double>(kFrames);
        }
        const double sent_snr = static_cast<double>(linkModeLossPointDb(mode)) + 3.0;
        std::printf("  %s: SNR read %.2f dB, sent %.2f dB\n", tag.c_str(), snr, sent_snr);
        check(std::fabs(snr - sent_snr) <= 1.5, tag + ": the SNR reading is the level sent");
        std::printf("  %s: packets expected %zu, received %zu (%zu in place); codewords %u, not decoded %u; "
                    "word read in %u of %zu frames\n",
                    tag.c_str(), n, r.got.size(), same, completed, failed, words, kFrames);

        check(n > 0, tag + ": the signal carries packets");
        check(same == n, tag + ": every packet of every whole codeword, in order");
        check(in_order, tag + ": no packet missing or repeated");
        check(counted, tag + ": frames are numbered from the given counter, across the wrap");
        check(failed == 0, tag + ": no codeword fails");
        check(words * 10 >= kFrames * 9, tag + ": the frame's own pilots read as the declared word");
        check(r.stats.acquisitions == 1 && r.stats.locks_lost == 0 && r.state == CarrierRxState::Locked,
              tag + ": one lock that holds through the frames");
        bool preambles = true;
        for (const CarrierRxFrame& f : r.frames)
            if (f.had_preamble != (f.counter % r.preamble_every == 0)) preambles = false;
        check(preambles, tag + ": a preamble before every frame whose counter is a multiple of the cadence");
        check(r.stats.preambles_missed == 0, tag + ": every periodic preamble found");
    }
}

/// The two ways a lock ends so far, and a preamble that cannot be read.
void losses(const std::vector<airtest::Plan>& plans) {
    const Variant plain = kVariants[0];
    for (const size_t pi : {size_t{0}, size_t{1}}) {
        const std::string name = plans[pi].name;

        Damage d;
        d.payload_for_preamble = 24;   // a multiple of both cadences (4 and 1)
        const Run a = run(plans[pi].p, 48, plain, 0, 0, d);
        std::printf("  %s, one preamble overwritten: packets expected %zu, received %zu, missed %llu, lost %llu\n",
                    name.c_str(), a.expected.size(), a.got.size(),
                    static_cast<unsigned long long>(a.stats.preambles_missed),
                    static_cast<unsigned long long>(a.stats.locks_lost));
        check(a.stats.preambles_missed == 1 && a.stats.locks_lost == 0, name + ": the lock is kept");
        check(a.got.size() >= a.expected.size() &&
                  std::equal(a.expected.begin(), a.expected.end(), a.got.begin()),
              name + ": no packet lost with the preamble");

        // Short dropouts that fall on three preambles in a row, 4 frames or 1 apart.
        Damage s;
        s.silent_preambles = {16, 16 + a.preamble_every, 16 + 2 * a.preamble_every};
        const Run c = run(plans[pi].p, 48, plain, 0, 0, s);
        std::printf("  %s, three preambles in a row silent: packets expected %zu, received %zu, missed %llu, lost %llu\n",
                    name.c_str(), c.expected.size(), c.got.size(),
                    static_cast<unsigned long long>(c.stats.preambles_missed),
                    static_cast<unsigned long long>(c.stats.locks_lost));
        check(c.stats.preambles_missed == 3 && c.stats.locks_lost == 0,
              name + ": the lock is kept while the frames between decode");
        check(c.got.size() >= c.expected.size() && std::equal(c.expected.begin(), c.expected.end(), c.got.begin()),
              name + ": and no packet is lost");

        Damage q;
        q.silent_from = 30;
        const Run b = run(plans[pi].p, 48, plain, 0, 0, q);
        std::printf("  %s, silence from frame 30: frames %zu, loss reason %d\n", name.c_str(), b.frames.size(),
                    static_cast<int>(b.loss));
        check(b.loss == CarrierLockLoss::SignalGone && b.state == CarrierRxState::Searching &&
                  b.frames.size() <= 30 + 3,
              name + ": the lock ends as signal gone within 3 frames");
    }

    // Silence right after a preamble, on the plans whose next one is 7 frames
    // away: only the rule of silent frames can end the lock in time. The first
    // silent frame can still complete a codeword that began before it.
    size_t tried = 0;
    for (const airtest::Plan& p : plans) {
        CarrierModes modes;
        modes.declared = {48};
        const size_t every = makeCarrierLinkConfig(p.p, modes).air.preamble_every_frames;
        if (every < 8) continue;
        ++tried;
        Damage q;
        q.silent_from = 32 / every * every + 1;
        const Run b = run(p.p, 48, plain, 0, 0, q);
        std::printf("  %s, silence right after a preamble, from frame %zu: frames %zu, loss reason %d\n", p.name,
                    q.silent_from, b.frames.size(), static_cast<int>(b.loss));
        check(b.loss == CarrierLockLoss::SignalGone && b.state == CarrierRxState::Searching &&
                  b.frames.size() <= q.silent_from + 4,
              std::string(p.name) + ": silence between two preambles ends the lock within 4 frames");
    }
    check(tried > 0, "a plan with 8 frames or more between preambles");
}

void controls(const std::vector<airtest::Plan>& plans) {
    const Variant plain = kVariants[0];
    const Variant middle = kVariants[3];
    struct Control { const char* name; uint32_t counter_step; uint8_t word_step; };
    const Control all[] = {
        {"the counter one too high", 1, 0},
        {"word of another version", 0, 2},
    };
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        for (const Control& c : all) {
            for (const Variant& v : {plain, middle}) {
                const std::string tag = std::string(plans[pi].name) + " mode 48, " + v.name + ", " + c.name;
                const Run r = run(plans[pi].p, 48, v, c.counter_step, c.word_step);
                // The frames of the lock given; the receiver may tune in again
                // by itself after it, and such a lock starts with held frames.
                size_t n = 0, decoded = 0;
                while (n < r.frames.size() && !r.frames[n].from_hold) decoded += r.frames[n++].stream.decoded;
                std::printf("  %s: frames %zu, codewords %zu, then locks %llu, moves %llu, repairs %llu, packets %zu, last loss %d\n",
                            tag.c_str(), n, decoded, static_cast<unsigned long long>(r.stats.acquisitions - 1),
                            static_cast<unsigned long long>(r.stats.lock_moves), static_cast<unsigned long long>(r.slips),
                            r.got.size(), static_cast<int>(r.loss));
                check(n > 0 && decoded == 0, tag + ": the lock decodes nothing");
                // The pilots looked for are not the ones sent: a place where they
                // happen to fit is no sign of samples lost.
                check(r.slips == 0, tag + ": and no samples are put in or taken out");
                // A wrong word shows in the pilots of every frame, and the lock
                // moves.
                if (c.word_step != 0)
                    check(r.stats.lock_moves + r.stats.locks_lost > 0, tag + ": the lock ends");
            }
        }
    }

    // The seam refuses what it cannot serve.
    CarrierModes modes;
    modes.declared = {48};
    CarrierRx rx(makeCarrierLinkConfig(plans[0].p, modes));
    bool threw = false;
    try { rx.setAcquisitionForTest(airWordEncode(48, 0), 64); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "a counter of 64 is refused");
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<airtest::Plan> plans = airtest::measuredPlans();
    const std::string which = argc > 1 ? argv[1] : "";
    struct Section { const char* key; size_t plan; uint8_t mode; };
    const Section sections[] = {
        {"fft64_48", 0, 48}, {"fft64_12", 0, 12}, {"ssb_48", 1, 48},
        {"default_48", 3, 48}, {"default_12", 3, 12},
    };
    bool ran = false;
    for (const Section& s : sections) {
        if (!which.empty() && which != s.key) continue;
        ran = true;
        section(plans[s.plan].name, plans[s.plan].p, s.mode);
    }
    if (which.empty() || which == "controls") { ran = true; controls(plans); }
    if (which.empty() || which == "losses") { ran = true; losses(plans); }
    if (!ran) { std::printf("no section %s\n", which.c_str()); return 2; }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
