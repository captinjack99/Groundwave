// A receiver locked from pilots alone (CarrierRx::setPlaceForTest), against one
// locked on the preamble before the same frame, on the same samples.
//
//   carrier_rx_pilot_lock_test plan P       0 to 10 (pilot_start_common.hpp)
//   carrier_rx_pilot_lock_test edges        clock, places that are wrong or past, noise alone
//   carrier_rx_pilot_lock_test measure PLAN MODE CHANNEL OVER_DB RUNS [SEED] [ROWS] [NOPRE]
//       MODE -1: the plan's own. CHANNEL 0 still, 1 two paths, 2 and 3 the same
//       fading at 1 and 5 Hz. OVER_DB over the mode's loss point. Prints the
//       codewords lost of those due in the first 1, 2, 4, and 8 frames and in
//       frames 9 to 16. NOPRE 1: the lock from pilots is on a stream without
//       any preamble.
//
// The place given is off by up to a quarter of the prefix and 0.05 subcarrier,
// anew in every run, as a tune-in may leave it.

#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <cstdlib>

using namespace cltest;
using namespace pilotstart;

namespace {

int failures = 0;

template <typename... Args>
void expect(bool ok, const char* format, Args... args) {
    if (ok) return;
    ++failures;
    std::printf("  FAIL: ");
    if constexpr (sizeof...(args) == 0) std::printf("%s", format);
    else std::printf(format, args...);
    std::printf("\n");
}

constexpr size_t kFrames = 16;                       // decoded after the lock
constexpr size_t kUpTo[5] = {1, 2, 4, 8, kFrames};   // the last: frames 9 to 16

int ownMode(size_t plan) {
    static const std::pair<Modulation, FECRate> own[7] = {
        {Modulation::BPSK, FECRate::Rate_1_4},   {Modulation::QPSK, FECRate::Rate_1_2},   {Modulation::QAM16, FECRate::Rate_3_4},
        {Modulation::QAM64, FECRate::Rate_4_5},  {Modulation::QAM256, FECRate::Rate_8_9}, {Modulation::QAM1024, FECRate::Rate_9_10},
        {Modulation::BPSK, FECRate::Rate_1_4}};
    return plan < 4 ? linkModeFor(Modulation::QAM16, FECRate::Rate_3_4) : linkModeFor(own[plan - 4].first, own[plan - 4].second);
}

CarrierLinkConfig configOf(const airtest::SignalConfig& sc) {
    CarrierModes m;
    m.declared = {sc.mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(sc.ofdm, m);
    cfg.tx_mode = sc.mode;
    return cfg;
}

/// One superframe and a half of a stream, noiseless.
struct Stream {
    airtest::SignalConfig sc;
    std::unique_ptr<airtest::Signal> sig;
    ComplexBuf x;
    double noise0 = 0.0;
    Stream(size_t plan, uint8_t mode, bool preambles, double ppm = 0.0) {
        sc.ofdm = ofdmOf(plan); sc.mode = mode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.clock_ppm = ppm;
        sc.preamble_long_syms = configOf(sc).air.preamble_long_syms;
        sig = std::make_unique<airtest::Signal>(sc);
        sig->appendFrames(96, x);
        noise0 = noiseAt0dB(sc);
    }
};

struct Tally {
    size_t due[5] = {}, pre[5] = {}, pil[5] = {};
    size_t runs = 0, missed = 0, none = 0;   // missed: no lock on the preamble there; none: no lock from pilots
    double first = 0.0, first_pre = 0.0;     // frame whose end brought the first codeword, summed
};

/// Codewords decoded and due at each frame after the one with counter `f`.
struct Got { std::array<size_t, kFrames> ok{}, due{}; bool lock = false; };
Got read(CarrierRx& rx, const ComplexBuf& y, uint32_t f, size_t skipped) {
    Got g;
    for (size_t at = 0; at < y.size(); at += 4096) rx.process(y.data() + at, std::min<size_t>(4096, y.size() - at));
    size_t i = 0;
    for (const CarrierRxFrame& r : rx.takeFrames()) {
        if (i == 0) { if ((f + 64 - r.counter) % 64 != 0) return g; g.lock = true; }
        if (i + skipped >= kFrames) break;
        g.ok[i] = r.stream.decoded; g.due[i] = r.stream.completed;
        ++i;
    }
    return g;
}

void one(const Stream& st, const Stream* bare, CarrierRx& a, CarrierRx& b, Channel ch, double esn0_db, uint32_t seed, size_t rows, Tally& t) {
    std::mt19937_64 rng(seed);
    const size_t Ls = st.sig->symbolSamples(), cp = st.sc.ofdm.cpLength(), S = st.sig->symbols(), N = st.sc.ofdm.fft_size;
    const uint32_t P = st.sig->P_pre();
    const size_t starts = (64 - 1) / P + 1;
    const size_t f = P * std::uniform_int_distribution<size_t>(0, starts - 1)(rng);
    const double fs = st.sc.ofdm.sample_rate, sc = fs / static_cast<double>(N);
    const double offset = std::uniform_real_distribution<double>(-1.0, 1.0)(rng) * sc;
    const double out_f = std::uniform_real_distribution<double>(-0.05, 0.05)(rng) * sc, out_t = std::uniform_real_distribution<double>(-0.25, 0.25)(rng) * static_cast<double>(cp);
    const double noise = st.noise0 * std::pow(10.0, -0.1 * esn0_db);
    const size_t lead = 2 * Ls + st.sig->preambleSymbols() * Ls, span = (kFrames + 1) * S * Ls + (kFrames / P + 3) * st.sig->preambleSymbols() * Ls;
    const uint64_t chan = rng();
    // The prefix' correlation stands between two paths of like power.
    const double mid = ch == Channel::Still || ch == Channel::Notch || ch == Channel::Edge ? 0.0 : 0.375 * static_cast<double>(cp);
    const auto cut = [&](const Stream& s, size_t& frame_at) {
        const size_t at = s.sig->frames()[f].tx_start, from = at > lead ? at - lead : 0;
        frame_at = lead;
        ComplexBuf part(lead - (at - from));   // nothing is sent before the first frame
        part.insert(part.end(), s.x.begin() + static_cast<std::ptrdiff_t>(from), s.x.begin() + static_cast<std::ptrdiff_t>(std::min(s.x.size(), at + span)));
        std::mt19937_64 same(chan);
        return heard(part, s.sc.ofdm, ch, offset, noise, same);
    };
    size_t at_a = 0, at_b = 0;
    const ComplexBuf ya = cut(st, at_a);
    const ComplexBuf yb = bare ? cut(*bare, at_b) : ya;
    if (!bare) at_b = at_a;
    const uint8_t word = st.sig->word();
    a.reset(); b.reset();
    a.setAcquisitionForTest(word, static_cast<uint32_t>(f));
    b.setPlaceForTest(static_cast<uint64_t>(std::llround(static_cast<double>(at_b) + mid + out_t)), offset + out_f, word, static_cast<uint32_t>(f), rows);
    const Got ga = read(a, ya, static_cast<uint32_t>(f), 0), gb = read(b, yb, static_cast<uint32_t>(f), 0);
    ++t.runs;
    if (!gb.lock) ++t.none;
    if (!ga.lock) { ++t.missed; return; }   // compared at the same frame only
    size_t fa = kFrames, fb = kFrames;
    for (size_t i = 0; i < kFrames; ++i) {
        const size_t due = std::max(ga.due[i], gb.due[i]);
        if (ga.ok[i] > 0 && fa == kFrames) fa = i;
        if (gb.ok[i] > 0 && fb == kFrames) fb = i;
        for (size_t k = 0; k < 5; ++k) {
            if (k < 4 ? i >= kUpTo[k] : i < 8) continue;
            t.due[k] += due; t.pre[k] += ga.ok[i]; t.pil[k] += gb.ok[i];
        }
    }
    t.first_pre += static_cast<double>(fa + 1); t.first += static_cast<double>(fb + 1);
}

Tally cell(size_t plan, int mode, Channel ch, double over_db, size_t runs, uint32_t seed, size_t rows, bool bare) {
    const uint8_t md = static_cast<uint8_t>(mode < 0 ? ownMode(plan) : mode);
    const Stream st(plan, md, true);
    std::unique_ptr<Stream> other;
    if (bare) other = std::make_unique<Stream>(plan, md, false);
    const CarrierLinkConfig cfg = configOf(st.sc);
    CarrierRx a(cfg), b(cfg);
    CarrierRx::TrackingForTest tr;
    tr.no_preambles = bare;
    b.setTrackingForTest(tr);
    Tally t;
    for (size_t r = 0; r < runs; ++r) one(st, other.get(), a, b, ch, static_cast<double>(linkModeLossPointDb(md)) + over_db, seed + static_cast<uint32_t>(r), rows, t);
    return t;
}

void print(size_t plan, int mode, Channel ch, double over, const Tally& t) {
    std::printf("CELL %zu %d %d %.2f runs %zu missed %zu none %zu |", plan, mode < 0 ? ownMode(plan) : mode, static_cast<int>(ch), over, t.runs, t.missed, t.none);
    for (size_t k = 0; k < 5; ++k) std::printf(" %zu %zu/%zu", t.due[k] - t.pre[k], t.due[k] - t.pil[k], t.due[k]);
    const double n = static_cast<double>(std::max<size_t>(t.runs - t.missed, 1));
    std::printf(" | first %.2f %.2f\n", t.first_pre / n, t.first / n);
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const auto arg = [&](int i, double or_else) { return argc > i ? std::atof(argv[i]) : or_else; };
    if (what == "measure" && argc >= 7) {
        const size_t plan = static_cast<size_t>(arg(2, 0));
        const int mode = static_cast<int>(arg(3, 48)), ch = static_cast<int>(arg(4, 0));
        if (plan >= kPlans || ch < 0 || ch > 5) return 2;
        print(plan, mode, static_cast<Channel>(ch), arg(5, 1), cell(plan, mode, static_cast<Channel>(ch), arg(5, 1), static_cast<size_t>(arg(6, 10)),
              static_cast<uint32_t>(arg(7, 1)), static_cast<size_t>(arg(8, 0)), arg(9, 0) > 0.0));
        return 0;
    }
    if (what == "plan" && argc == 3) {
        const size_t plan = static_cast<size_t>(arg(2, 0));
        if (plan >= kPlans) return 2;
        for (const int mode : {48, -1})
            for (const bool bare : {false, true}) {
                const Tally t = cell(plan, mode, Channel::Still, 2.0, plan >= 8 ? 2 : 4, 1, 0, bare);
                print(plan, mode, Channel::Still, 2.0, t);
                expect(t.none == 0 && t.missed == 0, "no lock: pilots %zu, preamble %zu", t.none, t.missed);
                expect(t.due[3] > 0 && t.pil[3] + 1 >= t.pre[3] && t.pil[4] + 1 >= t.pre[4], "first 8 frames %zu of %zu, preamble %zu", t.pil[3], t.due[3], t.pre[3]);
            }
        return failures ? 1 : 0;
    }
    if (what == "hardware" && argc == 3) {
        // A receiver that takes out 0 Hz, and one with a sloping filter: the
        // preamble shows on every carrier what they do, pilots at a few.
        const size_t plan = static_cast<size_t>(arg(2, 0));
        if (plan >= kPlans) return 2;
        for (const int mode : {48, -1})
            for (const Channel ch : {Channel::Notch, Channel::Edge}) {
                const Tally t = cell(plan, mode, ch, 3.0, 12, 1, 0, false);
                print(plan, mode, ch, 3.0, t);
                expect(t.none == 0 && t.missed == 0, "no lock: pilots %zu, preamble %zu", t.none, t.missed);
                expect(t.due[3] > 0 && t.pil[3] + t.due[3] / 50 + 1 >= t.pre[3] && t.pil[4] + t.due[4] / 50 + 1 >= t.pre[4],
                       "first 8 frames %zu of %zu, preamble %zu", t.pil[3], t.due[3], t.pre[3]);
            }
        return failures ? 1 : 0;
    }
    if (what == "edges") {
        const Stream st(0, 48, true), fast(0, 48, true, 100.0);
        CarrierRx rx(configOf(st.sc));
        const uint8_t word = st.sig->word();
        const size_t at = st.sig->frames()[0].tx_start;
        std::mt19937_64 rng(5);
        const ComplexBuf y = heard(st.x, st.sc.ofdm, Channel::Still, 0.0, st.noise0, rng);
        // A clock 100 ppm off is read from the pilots of the start.
        const ComplexBuf z = heard(fast.x, st.sc.ofdm, Channel::Still, 0.0, st.noise0, rng);
        rx.setPlaceForTest(at, 0.0, word, 0);
        const size_t upto = at + 40 * st.sig->symbols() * st.sig->symbolSamples();
        rx.process(z.data(), upto);
        expect(rx.state() == CarrierRxState::Locked && std::fabs(rx.clockPpm() - 100.f) < 15.f, "clock read %.1f ppm", static_cast<double>(rx.clockPpm()));
        // Noise alone: no lock, and the search goes on to a preamble later.
        rx.reset();
        ComplexBuf n(20 * st.sig->symbols() * st.sig->symbolSamples());
        addNoise(n, st.noise0, 9);
        rx.setPlaceForTest(200, 0.0, word, 0);
        rx.process(n.data(), n.size());
        expect(rx.state() == CarrierRxState::Searching && rx.takeFrames().empty(), "locked on noise");
        rx.process(y.data(), y.size());
        expect(rx.state() == CarrierRxState::Locked, "no lock after a failed start");
        // The same in pieces of another length.
        std::vector<std::vector<uint32_t>> seen;
        for (const size_t part : {size_t(97), size_t(4096), y.size()}) {
            rx.reset();
            rx.setPlaceForTest(at, 3.0, word, 0);
            for (size_t i = 0; i < y.size(); i += part) rx.process(y.data() + i, std::min(part, y.size() - i));
            seen.emplace_back();
            for (const CarrierRxFrame& r : rx.takeFrames()) seen.back().push_back(r.counter * 1000u + r.stream.decoded);
        }
        expect(!seen[0].empty() && seen[0] == seen[1] && seen[1] == seen[2], "results depend on how the input is cut");
        // Samples lost in a stream without preambles are put right by the pilots.
        for (const size_t plan : {size_t{0}, size_t{1}, size_t{3}}) {
            const Stream bare(plan, 48, false);
            const auto& fr = bare.sig->frames();
            ComplexBuf w = heard(bare.x, bare.sc.ofdm, Channel::Still, 0.0, bare.noise0 * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(48)) + 6.0)), rng);
            const size_t hole = fr[40].tx_start + 700;
            w.erase(w.begin() + static_cast<std::ptrdiff_t>(hole), w.begin() + static_cast<std::ptrdiff_t>(hole + 333));
            CarrierRx b(configOf(bare.sc));
            CarrierRx::TrackingForTest tr;
            tr.no_preambles = true;
            b.setTrackingForTest(tr);
            b.setPlaceForTest(fr[2].tx_start, 0.0, bare.sig->word(), 2);
            b.process(w.data(), w.size());
            const CarrierRxStats st2 = b.stats();
            std::printf("  plan %zu without preambles, 333 samples lost: locks %u, lost %u, codewords %llu of %llu\n", plan, static_cast<unsigned>(st2.acquisitions),
                        static_cast<unsigned>(st2.locks_lost), static_cast<unsigned long long>(st2.codewords_ok), static_cast<unsigned long long>(st2.codewords));
            expect(b.state() == CarrierRxState::Locked && st2.locks_lost == 0 && st2.acquisitions == 1 && st2.preambles_missed == 0, "the lock is not kept over lost samples");
            expect(st2.codewords > 100 && st2.codewords_ok + 2 >= st2.codewords, "codewords lost beside lost samples");
        }
        bool threw = false;
        try { rx.setPlaceForTest(0, 0.0, word, 64); } catch (const std::invalid_argument&) { threw = true; }
        expect(threw, "a counter past 63 is refused");
        return failures ? 1 : 0;
    }
    return 2;
}
