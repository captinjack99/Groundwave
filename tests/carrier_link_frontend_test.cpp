/**
 * @file carrier_link_frontend_test.cpp
 * @brief One program of the carrier link tests; the numbered list of what is
 *        checked is in carrier_link_test_common.hpp.
 */
#include "carrier_link_test_common.hpp"

namespace cltest {
namespace {

// 14y: the far end's long symbol count. The transmitter of one plan, the
// receiver of another whose preamble has another number of long symbols (K).
// The receiver adds the evidence of distinct preambles and reports the far
// end's K (CarrierRxStats::far_long_syms); a matching far end, noise alone,
// and payload alone must report nothing.
CarrierLinkConfig farConfig(const OFDMParams& o, size_t K) {
    CarrierModes m;
    m.declared = {kLinkModeLowRateFrom};
    m.preamble_long_syms = static_cast<uint8_t>(K);
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = kLinkModeLowRateFrom;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("far config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

struct FarPlan { const char* name; OFDMParams o; };
FarPlan farPlan(int i) {
    switch (i) {
    case 0: return {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)};
    case 1: return {"SSB FFT 256 at 8 kHz", ssbOfdm()};
    case 2: return {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)};
    default: return {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)};
    }
}
size_t farOwnK(const OFDMParams& o) {
    return makeCfg(o, kLinkModeLowRateFrom, kLinkModeLowRateFrom).air.preamble_long_syms;
}

// `count` preambles of one station, each followed by one frame and silence, so
// that no receiver locks: every preamble is at least 48 symbols after the last.
struct FarStream { ComplexBuf x; std::vector<size_t> starts; };
FarStream farStream(const CarrierLinkConfig& cfg, size_t count, uint32_t seed) {
    FarStream f;
    std::mt19937 rng(0xFA600000u + seed);
    const size_t L = cfg.ofdm.symbolLength();
    f.x.assign(3 * L + rng() % (3 * L), ComplexSample(0.f, 0.f));
    for (size_t i = 0; i < count; ++i) {
        const size_t at = f.x.size();
        f.starts.push_back(at);
        CarrierTx tx(cfg);
        Packets pk(0xFA700000u + seed * 64 + static_cast<uint32_t>(i));
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(f.x);
        f.x.resize(at + std::max(f.x.size() - at, 48 * L) + rng() % (8 * L), ComplexSample(0.f, 0.f));
    }
    f.x.resize(f.x.size() + 40 * L, ComplexSample(0.f, 0.f));
    return f;
}

// The stream as a far clock `ppm` fast would have sent it (cubic interpolation).
void farClock(FarStream& f, double ppm) {
    const double step = 1.0 + ppm * 1e-6;
    const long n = static_cast<long>(f.x.size());
    auto at = [&](long k) { return std::complex<double>(k >= 0 && k < n ? f.x[static_cast<size_t>(k)] : ComplexSample()); };
    ComplexBuf y;
    for (double t = 0.0; t < static_cast<double>(n); t += step) {
        const long k = static_cast<long>(t);
        const double u = t - static_cast<double>(k);
        const auto p0 = at(k - 1), p1 = at(k), p2 = at(k + 1), p3 = at(k + 2);
        const auto v = p1 + 0.5 * u * (p2 - p0 + u * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + u * (3.0 * (p1 - p2) + p3 - p0)));
        y.emplace_back(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
    f.x = std::move(y);
    for (size_t& s : f.starts) s = static_cast<size_t>(static_cast<double>(s) / step);
}

void farImpair(FarStream& f, const CarrierLinkConfig& cfg, double esn0_db, uint32_t seed) {
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    std::mt19937 rng(0xFA800000u + seed);
    const double sc = std::uniform_real_distribution<double>(-2.0, 2.0)(rng);
    rotateCarrier(f.x, sc * fs / static_cast<double>(cfg.ofdm.fft_size), fs);
    addNoise(f.x, sigma2For(cfg, esn0_db), 0xFA900000u + seed);
}

struct FarRun {
    size_t preambles = 0;   // preambles begun when the first report came, 0: none
    int first = 0;          // the count it named
    size_t wrong = 0;       // reports of a count other than `truth`
    uint64_t events = 0;
};
// Feed the stream and watch for reports. `truth` 0: every report is wrong and
// the whole stream is read; else reading stops at the first report.
FarRun runFar(CarrierRx& rx, const FarStream& f, int truth) {
    FarRun r;
    const uint64_t before = rx.stats().far_long_events;
    uint64_t seen = before;
    size_t begun = 0;
    for (size_t i = 0; i < f.x.size(); i += 512) {
        const size_t n = std::min<size_t>(512, f.x.size() - i);
        rx.process(f.x.data() + i, n);
        while (begun < f.starts.size() && f.starts[begun] < i + n) ++begun;
        const CarrierRxStats& s = rx.stats();
        if (s.far_long_events <= seen) continue;
        seen = s.far_long_events;
        if (s.far_long_syms != truth) ++r.wrong;
        if (r.preambles == 0) { r.preambles = begun; r.first = s.far_long_syms; }
        if (truth != 0) break;
    }
    r.events = seen - before;
    return r;
}

// Preambles a count needs at least: the evidence against the count one higher
// gains at most 2 a preamble (the margin is 20), and 16 has no higher one, its
// nearest rival gaining at most 6 a preamble behind it.
size_t farNeeded(size_t far_k) { return far_k == 16 ? 4 : 10; }

// One plan at one level: far K+1, K-1, K+2, and 16 against this end's K, and a
// matching pair.
void testFarCells(int plan, double esn0, uint32_t seeds) {
    const FarPlan p = farPlan(plan);
    const size_t K0 = farOwnK(p.o);
    const CarrierLinkConfig rx_cfg = farConfig(p.o, K0);
    std::printf("=== 14y: far-end count, %s, K %zu, %.2f dB, %u seeds a cell ===\n", p.name, K0, esn0, seeds);
    for (const size_t far_k : {K0 + 1, K0 - 1, K0 + 2, size_t{16}}) {
        if (far_k < 2 || far_k > 16 || far_k == K0) continue;
        const CarrierLinkConfig tx_cfg = farConfig(p.o, far_k);
        size_t reports = 0, wrong = 0, sum = 0, most = 0, least = 1000;
        for (uint32_t seed = 1; seed <= seeds; ++seed) {
            FarStream f = farStream(tx_cfg, 40, seed + 100 * static_cast<uint32_t>(far_k));
            farImpair(f, tx_cfg, esn0, seed + 100 * static_cast<uint32_t>(far_k));
            CarrierRx rx(rx_cfg);
            const FarRun r = runFar(rx, f, static_cast<int>(far_k));
            wrong += r.wrong;
            if (r.preambles == 0) continue;
            ++reports;
            sum += r.preambles;
            most = std::max(most, r.preambles);
            least = std::min(least, r.preambles);
        }
        const double mean = reports ? static_cast<double>(sum) / static_cast<double>(reports) : 0.0;
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "%s, far K %zu, this end %zu, %.2f dB: %zu of %u reported, %zu wrong, preambles fewest %zu mean %.1f most %zu",
                      p.name, far_k, K0, esn0, reports, seeds, wrong, reports ? least : 0, mean, most);
        std::printf("  %s\n", msg);
        // Fewer than farNeeded() means a preamble counted twice.
        check(reports == seeds && wrong == 0 && least >= farNeeded(far_k), msg);
        // The count one below this end's own needs 14 on FFT 128 in every draw. Over 40 draws of the
        // others the mean lies up to 0.5 above the least, and a single one 5.
        if (esn0 > 0.0) check(mean <= static_cast<double>(farNeeded(far_k)) + 4.0 && most <= farNeeded(far_k) + 6, msg);
    }
    size_t wrong = 0;
    for (uint32_t seed = 1; seed <= seeds; ++seed) {
        FarStream f = farStream(rx_cfg, 24, seed);
        farImpair(f, rx_cfg, esn0, seed);
        CarrierRx rx(rx_cfg);
        wrong += runFar(rx, f, 0).events;
    }
    char msg[300];
    std::snprintf(msg, sizeof msg, "%s, matching far end (K %zu), %.2f dB: %zu reports over %u x 24 preambles (need none)",
                  p.name, K0, esn0, wrong, seeds);
    std::printf("  %s\n", msg);
    check(wrong == 0, msg);
}

// A far clock 70 ppm off on FFT 256, where the drift over the longest run is
// the largest of the small plans.
void testFarClock() {
    const FarPlan p = farPlan(3);
    const size_t K0 = farOwnK(p.o);
    const CarrierLinkConfig rx_cfg = farConfig(p.o, K0);
    std::printf("=== 14y: far-end count, far clock 70 ppm off ===\n");
    for (const double esn0 : {10.0, kLoss1.lowrate_bpsk_14})
        for (const size_t far_k : {K0 + 1, size_t{16}})
            for (const double ppm : {70.0, -70.0}) {
                const CarrierLinkConfig tx_cfg = farConfig(p.o, far_k);
                const uint32_t seed = 7 + static_cast<uint32_t>(far_k) + (ppm > 0 ? 1u : 0u);
                FarStream f = farStream(tx_cfg, 40, seed);
                farClock(f, ppm);
                farImpair(f, tx_cfg, esn0, seed);
                CarrierRx rx(rx_cfg);
                const FarRun r = runFar(rx, f, static_cast<int>(far_k));
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, far K %zu, %+.0f ppm, %.2f dB: reported %d after %zu preambles, %zu wrong",
                              p.name, far_k, ppm, esn0, r.first, r.preambles, r.wrong);
                std::printf("  %s\n", msg);
                check(r.first == static_cast<int>(far_k) && r.wrong == 0 && r.preambles >= farNeeded(far_k), msg);
            }
}

// What the receiver keeps and forgets, on FFT 64 at 30 dB, where each preamble
// of K + 2 counts in full and the tenth decides.
void testFarState() {
    const FarPlan p = farPlan(0);
    const size_t K0 = farOwnK(p.o);
    const CarrierLinkConfig tx_cfg = farConfig(p.o, K0 + 2), rx_cfg = farConfig(p.o, K0);
    std::printf("=== 14y: far-end count, what is kept and forgotten ===\n");
    FarStream nine = farStream(tx_cfg, 9, 3), tenth = farStream(tx_cfg, 1, 4);
    addNoise(nine.x, sigma2For(tx_cfg, 30.0), 0xFAB00001u);
    addNoise(tenth.x, sigma2For(tx_cfg, 30.0), 0xFAB00002u);
    for (int how = 0; how < 3; ++how) {
        CarrierRx rx(rx_cfg);
        const uint64_t before = runFar(rx, nine, 0).events;
        if (how == 1) rx.reset();
        if (how == 2) rx.frontEndRetuned(10.0, rx.stats().samples_in);
        const uint64_t after = runFar(rx, tenth, static_cast<int>(K0 + 2)).events;
        const char* what = how == 0 ? "nine preambles, then one" : how == 1 ? "nine, reset(), then one" : "nine, a front-end retune, then one";
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s: %llu reports on nine, %llu on the tenth (need 0 and %d)", what,
                      static_cast<unsigned long long>(before), static_cast<unsigned long long>(after), how == 0 ? 1 : 0);
        std::printf("  %s\n", msg);
        check(before == 0 && after == (how == 0 ? 1u : 0u), msg);
    }
    // The station takes this end's plan: the lock withdraws the report.
    {
        const CarrierLinkConfig far16 = farConfig(p.o, 16);
        FarStream f = farStream(far16, 6, 5);
        addNoise(f.x, sigma2For(far16, 30.0), 0xFAB00003u);
        CarrierRx rx(rx_cfg);
        runFar(rx, f, 0);
        const int told = rx.stats().far_long_syms;
        // It is a further preamble of the lock that withdraws it.
        CarrierLinkConfig full = rx_cfg;
        full.air.preambles = AirPreambles::Cadence;
        CarrierTx tx(full);
        Packets pk(0xFAB10000u);
        ComplexBuf x;
        for (int k = 0; k < 16; ++k) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(x);
        }
        addNoise(x, sigma2For(rx_cfg, 30.0), 0xFAB00004u);
        for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        const CarrierRxStats& s = rx.stats();
        char msg[300];
        std::snprintf(msg, sizeof msg, "far K 16 reported as %d, then a lock on this plan: %llu acquisitions, the report now %d (need 0)",
                      told, static_cast<unsigned long long>(s.acquisitions), s.far_long_syms);
        std::printf("  %s\n", msg);
        check(told == 16 && s.acquisitions >= 1 && s.far_long_syms == 0, msg);
    }
    // A matching station's own stream: locked once, nothing reported.
    for (const double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
        uint64_t events = 0;
        size_t locked = 0;
        const size_t seeds = 8;
        for (uint32_t seed = 1; seed <= seeds; ++seed) {
            CarrierTx tx(rx_cfg);
            Packets pk(0xFAB20000u + seed);
            ComplexBuf x(37 + seed * 11, ComplexSample(0.f, 0.f));
            for (int k = 0; k < 16; ++k) {
                pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                tx.emitFrame(x);
            }
            addNoise(x, sigma2For(rx_cfg, esn0), 0xFAB30000u + seed);
            CarrierRx rx(rx_cfg);
            for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
            events += rx.stats().far_long_events;
            if (rx.stats().acquisitions >= 1) ++locked;
        }
        char msg[300];
        std::snprintf(msg, sizeof msg, "a matching station's stream at %.2f dB: %llu reports, %zu of %zu locked",
                      esn0, static_cast<unsigned long long>(events), locked, seeds);
        std::printf("  %s\n", msg);
        check(events == 0 && locked * 10 >= seeds * 9, msg);
    }
}

// A station on the air all the time, with another number of long symbols. The
// receiver locks on it now and then, since the word and the counter come from
// the pilots: such a lock must not pass for a matching far end. The report has
// to come, name the right count, and stand to the end of the stream.
// Ten looks decide, and a lock on such a station gives one look for the few
// preambles it covers. The cells below took 10 to 26 preambles.
constexpr size_t kFarLiveWithin = 30;
struct FarLivePlan { const char* name; int fft, rate, cp; size_t own_k, far_k; };
void testFarLive(const FarLivePlan& p, double esn0, uint32_t seeds) {
    const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
    CarrierLinkConfig tx_cfg = farConfig(o, p.far_k);
    const CarrierLinkConfig rx_cfg = farConfig(o, p.own_k);
    tx_cfg.air.preambles = AirPreambles::Cadence;   // the report comes from preambles alone
    const size_t interval = carrierPreambleSamples(tx_cfg) + tx_cfg.air.preamble_every_frames * carrierFrameSamples(tx_cfg);
    const size_t frames = 40 * tx_cfg.air.preamble_every_frames;
    for (uint32_t seed = 1; seed <= seeds; ++seed) {
        CarrierTx tx(tx_cfg);
        Packets pk(0xFAE00000u + seed);
        FarStream f;
        f.x.assign(37 + seed * 101, ComplexSample(0.f, 0.f));
        for (size_t k = 0; k < frames; ++k) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(f.x);
        }
        farImpair(f, tx_cfg, esn0, 0x500u + seed);
        CarrierRx rx(rx_cfg);
        size_t first = 0, shown = 0, wrong = 0, steps = 0;
        for (size_t i = 0; i < f.x.size(); i += 512) {
            const size_t n = std::min<size_t>(512, f.x.size() - i);
            rx.process(f.x.data() + i, n);
            const int k = rx.stats().far_long_syms;
            if (k != 0 && k != static_cast<int>(p.far_k)) ++wrong;
            if (k == static_cast<int>(p.far_k) && first == 0) first = (i + n) / interval + 1;
            if (first == 0) continue;
            ++steps;
            if (k == static_cast<int>(p.far_k)) ++shown;
        }
        const CarrierRxStats& s = rx.stats();
        char msg[320];
        if (p.own_k == p.far_k) {
            std::snprintf(msg, sizeof msg, "%s, live, matching K %zu, %.2f dB, seed %u: %llu reports, %llu locks (need no report and one lock)",
                          p.name, p.own_k, esn0, seed, static_cast<unsigned long long>(s.far_long_events),
                          static_cast<unsigned long long>(s.acquisitions));
            std::printf("  %s\n", msg);
            check(s.far_long_events == 0 && wrong == 0 && s.acquisitions == 1, msg);
            continue;
        }
        std::snprintf(msg, sizeof msg,
                      "%s, live, far K %zu, this end %zu, %.2f dB, seed %u: reported at preamble %zu of 40, shown in %zu of %zu steps after, "
                      "%zu steps wrong, %llu locks (need a report by preamble %zu that stands)",
                      p.name, p.far_k, p.own_k, esn0, seed, first, shown, steps, wrong,
                      static_cast<unsigned long long>(s.acquisitions), kFarLiveWithin);
        std::printf("  %s\n", msg);
        check(first != 0 && first <= kFarLiveWithin && shown == steps && wrong == 0, msg);
    }
}
void testFarLiveCells(int part) {
    std::printf("=== 14y: far-end count, a station on the air all the time ===\n");
    const double low = kLoss1.lowrate_bpsk_14;
    static const FarLivePlan quarter[] = {
        {"FFT 256, prefix 1/4", 256, 48000, 64, 2, 3}, {"FFT 256, prefix 1/4", 256, 48000, 64, 4, 3},
        {"FFT 256, prefix 1/4", 256, 48000, 64, 4, 5}, {"FFT 256, prefix 1/4", 256, 48000, 64, 2, 4},
        {"FFT 256, prefix 1/4", 256, 48000, 64, 3, 3},
    };
    static const FarLivePlan wide[] = {
        {"FFT 1024, prefix 1/4", 1024, 48000, 256, 2, 3}, {"FFT 1024, prefix 1/4", 1024, 48000, 256, 4, 3},
        {"FFT 1024 at 8 kHz, prefix 1/8", 1024, 8000, 128, 4, 2}, {"FFT 1024, prefix 1/4", 1024, 48000, 256, 2, 2},
    };
    static const FarLivePlan large[] = {
        {"FFT 4096, prefix 1/8", 4096, 48000, 512, 2, 4}, {"FFT 4096, prefix 1/8", 4096, 48000, 512, 2, 6},
        {"FFT 4096, prefix 1/8", 4096, 48000, 512, 2, 2},
    };
    if (part == 0) for (const FarLivePlan& p : quarter) for (const double e : {10.0, low}) testFarLive(p, e, 2);
    if (part == 1) for (const FarLivePlan& p : wide) for (const double e : {10.0, low}) testFarLive(p, e, 1);
    if (part == 2) for (const FarLivePlan& p : large) testFarLive(p, 10.0, 2);
}

// A quarter prefix repeats the short part closely enough that a look one symbol
// early passes: the true place has to be among those tried. Single frames, as
// farStream() sends them, in small calls and in one.
void testFarQuarterPrefix() {
    std::printf("=== 14y: far-end count, prefix 1/4 ===\n");
    const OFDMParams o = smallFftParams(256, 48000, 64);
    for (const auto& kk : {std::pair<size_t, size_t>{2, 2}, {3, 3}, {4, 4}, {2, 3}, {2, 4}, {3, 5}})
        for (const double esn0 : {10.0, kLoss1.lowrate_bpsk_14})
            for (uint32_t seed = 1; seed <= 2; ++seed) {
                const CarrierLinkConfig rx_cfg = farConfig(o, kk.first), tx_cfg = farConfig(o, kk.second);
                FarStream f = farStream(tx_cfg, 24, seed);
                farImpair(f, tx_cfg, esn0, seed);
                CarrierRx rx(rx_cfg), whole(rx_cfg);
                for (size_t i = 0; i < f.x.size(); i += 512) rx.process(f.x.data() + i, std::min<size_t>(512, f.x.size() - i));
                whole.process(f.x.data(), f.x.size());
                const int a = rx.stats().far_long_syms, b = whole.stats().far_long_syms;
                const int need = kk.first == kk.second ? 0 : static_cast<int>(kk.second);
                char msg[300];
                std::snprintf(msg, sizeof msg, "FFT 256, prefix 1/4, far K %zu, this end %zu, %.2f dB, seed %u: %d in calls of 512, %d in one call (need %d)",
                              kk.second, kk.first, esn0, seed, a, b, need);
                std::printf("  %s\n", msg);
                check(a == need && b == need && (need != 0 || rx.stats().far_long_events + whole.stats().far_long_events == 0), msg);
            }
}

// Noise alone and payload alone (30 dB, turned by up to 12 subcarriers), whole receiver.
void testFarQuiet() {
    std::printf("=== 14y: far-end count, noise and payload ===\n");
    for (int pi = 0; pi < 3; ++pi) {
        const FarPlan p = farPlan(pi);
        const CarrierLinkConfig base = farConfig(p.o, farOwnK(p.o));
        const double fs = static_cast<double>(base.ofdm.sample_rate);
        const double spacing = fs / static_cast<double>(base.ofdm.fft_size);
        const size_t advance = std::max<size_t>(carrierPreambleSamples(base) / 2, 1);
        struct Src { const char* name; bool payload; double esn0; };
        const Src srcs[] = { {"noise alone", false, 0.0}, {"payload alone at 30 dB", true, 30.0} };
        for (const Src& s : srcs) {
            uint64_t events = 0;
            size_t windows = 0;
            for (size_t t = 0; t < 2; ++t) {
                CarrierTx tx(base);
                Packets pk(0xFAC00000u + static_cast<uint32_t>(t));
                ComplexBuf x;
                for (int f = 0; f < 60; ++f) {   // the frames without their preambles
                    pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                    const bool pre = tx.nextFrameHasPreamble();
                    const size_t at = x.size();
                    tx.emitFrame(x);
                    if (pre) x.erase(x.begin() + static_cast<ptrdiff_t>(at),
                                     x.begin() + static_cast<ptrdiff_t>(at + carrierPreambleSamples(base)));
                }
                if (!s.payload) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
                else rotateCarrier(x, (static_cast<double>(t) - 0.5) * 20.0 * spacing, fs);
                addNoise(x, sigma2For(base, s.payload ? s.esn0 : 0.0), 0xFAD00000u + static_cast<uint32_t>(t));
                CarrierRx rx(base);
                for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
                events += rx.stats().far_long_events;
                windows += x.size() / advance;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s, %s: %llu reports over about %zu search windows (need none, at least 200 windows)",
                          p.name, s.name, static_cast<unsigned long long>(events), windows);
            std::printf("  %s\n", msg);
            check(events == 0 && windows >= 200, msg);
        }
    }
}

// `--far [seeds]`: all of it. `--farfloor [seeds] [plan]`: the cells of each
// plan at -4.37 and 10 dB, more seeds.
void testFarEnd(uint32_t seeds, int only_plan = -1) {
    for (int plan = 0; plan < 4; ++plan) {
        if (only_plan >= 0 && plan != only_plan) continue;
        for (const double esn0 : {kLoss1.lowrate_bpsk_14, 10.0}) testFarCells(plan, esn0, seeds);
    }
}

// The receiver's own correction follows drift without limit unless it is
// bounded. Past the limit (the acquisition range plus a spacing, or 16 spacings
// without one) the lock is dropped as DriftLimit and counted; the ramps of 14d,
// which reach about 277 Hz of correction at range 0 and 146 Hz with the range,
// stay under it. The ramp here is 4 Hz/s, the fastest this plan tunes in under.
void testDriftLimit() {
    std::printf("=== 14n: drift past the limit drops the lock ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    struct Case { const char* name; double range_hz; double limit_hz; };
    const Case cases[] = {
        {"range 0", 0.0, kCarrierDriftLimitSubcarriers * kSsbSpacingHz},
        {"range 312.5 Hz", kSsbRangeHz, kSsbRangeHz + kSsbSpacingHz},
    };
    uint32_t seed = 1700;
    for (const Case& c : cases) {
        const CarrierLinkConfig cfg = ssbConfig(c.range_hz);
        {
            CarrierRx rx(cfg);
            check(std::fabs(rx.driftLimitHz() - c.limit_hz) < 1e-9, std::string(c.name) + ": driftLimitHz() is " + std::to_string(c.limit_hz) + " Hz");
        }
        const WideTrial t = wideTrial(cfg, 5.0, 0.3, esn0, seed++, 130, 4.0);
        // The time the lock ended: the frames cut while locked, each frame_s.
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "%s, 4 Hz/s over 130 frames (limit %.1f Hz): %zu acquisitions, %zu lost, %zu at the drift limit, last loss %d, %zu frames locked (%.0f s), %zu corrupt",
                      c.name, c.limit_hz, t.acq, t.lost, t.drift_limit, t.loss, t.frames, static_cast<double>(t.frames) * t.frame_s, t.corrupt);
        std::printf("  %s\n", msg);
        std::printf("    preambles refused for a carrier past the limit: %zu; frames cut after the first failed one: %zu\n",
                    t.offset_refused, t.cut_after_fail);
        if (c.range_hz == 0.0) {
            // The limit is reached once.
            check(t.drift_limit == 1 && t.corrupt == 0, msg);
            // Past the limit nothing is locked on any more: the receiver
            // measures the carrier on the short block and refuses a preamble
            // whose offset is beyond driftLimitHz().
            check(t.acq == 1 && t.lost == 1, std::string(c.name) + ": one lock on the carrier and none after the limit (acquisitions " + std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ")");
            check(t.cut_after_fail == 0, std::string(c.name) + ": no frame is cut after the first failed one (" + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
            // The ramp from 5 Hz at 4 Hz/s reaches the limit after (limit - 5) / 4 s,
            // a frame with its share of the periodic preamble being this many
            // samples on air; the lock must have lasted until near then.
            const double per_frame = static_cast<double>(carrierFrameSamples(cfg)) +
                                     static_cast<double>(carrierPreambleSamples(cfg)) / static_cast<double>(cfg.air.preamble_every_frames);
            const double reach_frames = (c.limit_hz - 5.0) / 4.0 * 8000.0 / per_frame;
            // Frames decoded before the first failed one, and the frames cut
            // after it counted apart: the lock on the carrier lasts until the
            // correction nears the limit, and nothing decodes after that.
            const double good_frames = t.first_fail_s > 0.0 ? t.first_fail_s / t.frame_s - 1.0 : static_cast<double>(t.frames);
            std::printf("    frames decoded before the first failed one: %.0f (reach %.0f); after it %zu more were cut, %zu of them decoded in full; window moved back %zu times\n",
                        good_frames, reach_frames, t.cut_after_fail, t.good_after_fail, t.realigned);
            check(good_frames > 0.8 * reach_frames && good_frames < 1.2 * reach_frames,
                  std::string(c.name) + ": the lock lasted until the correction neared the limit");
            // Every frame that decodes in full, before the first failed one or
            // after it, is inside the same bounds: past the limit nothing decodes.
            const double good_all = good_frames + static_cast<double>(t.good_after_fail);
            check(good_all > 0.8 * reach_frames && good_all < 1.2 * reach_frames,
                  std::string(c.name) + ": the frames that decoded in full are those of the lock before the limit");
        } else {
            // With a range the receiver may lock again at the edge of it and be
            // dropped again at the next step: each drop is counted.
            check(t.drift_limit >= 1 && t.corrupt == 0, msg);
            check(t.acq == 1 && t.lost == 1 && t.cut_after_fail == 0,
                  std::string(c.name) + ": one lock, dropped once at the limit, no frame cut after the first failed one (acquisitions " +
                  std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ", cut after " + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
        }
    }
}

// A front end that reports a retune after every block, under a ramp the receiver
// has to follow by itself (range 0, no handover by an engine): a drift retune at
// a periodic preamble must take effect with front-end retunes buffered after it.
void testDriftWithFrontEnd() {
    std::printf("=== 14i: a ramp with a front end that reports retunes ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    for (double range : {0.0, kSsbRangeHz}) {
        const CarrierLinkConfig cfg = ssbConfig(range);
        const WideTrial plain = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 4.0, false);
        const WideTrial fe    = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 4.0, true);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "range %.0f Hz, 4 Hz/s, front end reports a retune after every block: %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu drift retunes (%zu without the reports), coarse offset %.1f Hz",
                      range, fe.cw_ok, fe.cw, fe.acq, fe.lost, fe.drift_retunes, plain.drift_retunes, fe.wide_hz);
        std::printf("  %s\n", msg);
        check(fe.ok_stream && fe.acq == 1 && fe.lost == 0 && fe.cw > 0 && fe.cw_ok == fe.cw, msg);
        // The retunes counted are the ones that took effect: the correction
        // follows the ramp (4 Hz/s over 37 s is 148 Hz) as it does without the reports.
        check(std::fabs(fe.wide_hz - plain.wide_hz) < 3.0 && fe.drift_retunes > 0,
              "the correction follows the ramp as it does without the reports (" + std::to_string(fe.wide_hz) +
              " against " + std::to_string(plain.wide_hz) + " Hz)");
    }
}

// A front end ahead of the receiver takes over the receiver's own offset
// correction: the test retunes the input itself, from a stated sample, by the
// receiver's coarse offset, and tells the receiver. `mode` is when the call is
// made relative to the first changed sample: 0 before it is pushed, 1 exactly
// at it, 2 after 600 more samples have been pushed.
void testFrontEndRetuned() {
    std::printf("=== 14h: the front end takes over the offset (frontEndRetuned) ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    const double off = 3.5 * kSsbSpacingHz;
    const double fs = 8000.0;
    for (int mode = 0; mode < 3; ++mode) {
        CarrierTx tx(cfg);
        Packets pk(0x71DE0A00u + static_cast<uint32_t>(mode));
        const Sig s = transmit(tx, pk, 40);
        ComplexBuf x = fracDelay(s.x, 0.35);
        rotateCarrier(x, off, fs);
        addNoise(x, sigma2For(cfg, esn0), 0x5EED0A00u + static_cast<uint32_t>(mode));
        CarrierRx rx(cfg);
        const size_t chunk = 800;
        const size_t lock_chunks = 160;           // 16 s: locked long before
        size_t pos = 0;
        for (size_t c = 0; c < lock_chunks; ++c, pos += chunk) rx.process(x.data() + pos, chunk);
        const bool locked = rx.state() == CarrierRxState::Locked;
        const double coarse_before = rx.coarseOffsetHz();
        const double total_before = rx.cfoHz();
        // The first changed sample: 1200 samples ahead of what has been pushed, or the pushed position, or 600 samples back.
        const uint64_t at = pos + (mode == 0 ? 1200 : 0);
        const double delta = coarse_before;
        // The test's own front end: the stream from `at` on is shifted by -delta, phase continuous at `at`.
        for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
            const double a = std::fmod(-2.0 * kPi * delta * static_cast<double>(n - at) / fs, 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        if (mode != 2) rx.frontEndRetuned(delta, at);
        const size_t more = (mode == 2) ? 600 : 0;
        if (more) {
            rx.process(x.data() + pos, more);
            pos += more;
            rx.frontEndRetuned(delta, at);       // 600 samples in the past
        }
        for (; pos < x.size(); pos += chunk) rx.process(x.data() + pos, std::min(chunk, x.size() - pos));
        const RxOut o = finish(rx, pk.sent);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "call %s: locked %d, coarse %.2f Hz before, %.2f after; cfoHz %.2f before, %.2f after (signal at %.2f); %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu corrupt",
                      mode == 0 ? "before the first changed sample" : mode == 1 ? "at the first changed sample" : "600 samples after it",
                      (int)locked, coarse_before, rx.coarseOffsetHz(), total_before, static_cast<double>(o.cfo_hz), off,
                      (size_t)o.st.codewords_ok, (size_t)o.st.codewords, (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, o.d.corrupt);
        std::printf("  %s\n", msg);
        check(locked && std::fabs(coarse_before - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": locked with the coarse offset at the signal's");
        check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0, msg);
        check(std::fabs(rx.coarseOffsetHz()) < 3.0, "front end retune, mode " + std::to_string(mode) + ": coarse offset reads 0 after the handover");
        check(std::fabs(static_cast<double>(o.cfo_hz) - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": cfoHz still reports the signal's total offset");
    }
    // Refusals.
    {
        CarrierRx rx(ssbConfig(kSsbRangeHz));
        bool threw = false;
        try { rx.frontEndRetuned(std::nan(""), 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a NaN shift");
        CarrierLinkConfig c = ssbConfig(0.0);
        c.afc = true;
        CarrierRx ra(c);
        threw = false;
        try { ra.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses afc");
        // Input long gone: noise through a searching receiver until its buffer has been trimmed.
        std::mt19937 rng(0x77AA);
        std::normal_distribution<float> nd(0.f, 0.1f);
        ComplexBuf chunk(800);
        for (size_t done = 0; done < 8000u * 30; done += chunk.size()) {
            for (auto& v : chunk) v = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        threw = false;
        try { rx.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a first sample older than the input the receiver still holds");
    }
}

// A front-end report older than the input the receiver still holds is
// refused; one inside the documented window (every unconsumed sample and the
// at least 64 samples or twice the cyclic prefix before them) is accepted.
void testRetuneWindow() {
    std::printf("=== 14k: how far back frontEndRetuned reaches ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0C00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    rotateCarrier(x, 5.0, 8000.0);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0C00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 25 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked && rx.stats().frames >= 15, "locked after 25 of 40 frames");
    const size_t keep = std::max<size_t>(64, 2 * cfg.ofdm.cpLength());
    // The boundary at many feed points, with a zero shift (an accepted report
    // changes nothing): the read position moves from call to call and the
    // buffer is compacted from time to time, and the receiver holds `keep`
    // samples before its read position whatever the last compaction or timing
    // correction did. samples_in - buffered() is the read position.
    {
        static const size_t chunk[] = {1, 5, 63, 64, 65, 129, 1000, 7777, 9000, 33, 2048, 17};
        size_t bad = 0, points = 0, at = feed;
        for (int round = 0; round < 6 && at < x.size(); ++round) {
            for (const size_t c0 : chunk) {
                const size_t c = std::min(c0, x.size() - at);
                if (c == 0) break;
                rx.process(x.data() + at, c);
                at += c;
                const uint64_t pos = rx.stats().samples_in - rx.buffered();
                bool refused = false, accepted = true;
                try { rx.frontEndRetuned(0.0, pos - keep - 1); } catch (const std::invalid_argument&) { refused = true; }
                try { rx.frontEndRetuned(0.0, pos - keep); } catch (const std::invalid_argument&) { accepted = false; }
                ++points;
                if (!refused || !accepted) ++bad;
            }
        }
        check(points >= 50 && bad == 0, "the oldest sample is accepted and one older refused at every feed point");
    }
    // No afc, no pending drop: the receiver holds samples_in - buffered() - keep and up.
    const uint64_t oldest = rx.stats().samples_in - rx.buffered() - keep;
    const float cfo0 = rx.cfoHz();
    bool threw = false;
    try { rx.frontEndRetuned(1e-3, oldest - 1); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "one sample older than the window: refused");
    check(rx.cfoHz() == cfo0, "the refused call changed nothing");
    threw = false;
    try { rx.frontEndRetuned(1e-3, oldest); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the oldest sample of the window: accepted");
    threw = false;
    try { rx.frontEndRetuned(-1e-3, rx.stats().samples_in - rx.buffered()); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the first unconsumed sample: accepted");
    threw = false;
    try { rx.frontEndRetuned(0.0, rx.stats().samples_in); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the newest sample: accepted");
    const RxOut o = finish(rx, pk.sent);
    check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0,
          "the stream still decodes in full after the accepted reports");
}

// A front-end retune while locked at range 0 (no ramp yet) rotates the
// input only from the reported sample on. Dropping the lock undoes the ramp:
// the history before that sample, never rotated, must be left alone, and the
// receiver must lock again on the rest of the stream. The history itself
// cannot be read from outside, and the receiver's search starts at the read
// position, so with the first ramp piece started at the retune sample instead
// of the buffer's first sample this test passes as well: it guards the path
// (retune, drop, search, lock), not the phase of those few history samples.
void testUndoLeavesHistory() {
    std::printf("=== 14l: dropping the lock after a front-end retune ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0D00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    const double fs = 8000.0;
    rotateCarrier(x, 5.0, fs);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0D00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 20 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked, "locked");
    // The front end takes the 5 Hz off from the next sample on.
    const uint64_t at = rx.stats().samples_in;
    for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
        const double a = std::fmod(-2.0 * kPi * 5.0 * static_cast<double>(n - at) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
    const double coarse_before = rx.coarseOffsetHz();   // a drift retune may already hold part of the 5 Hz
    rx.frontEndRetuned(5.0, at);
    check(std::fabs(rx.coarseOffsetHz() - (coarse_before - 5.0)) < 1e-9, "the receiver's correction dropped by the reported shift");
    rx.dropLock();
    check(rx.state() == CarrierRxState::Searching && rx.coarseOffsetHz() == 0.0 && rx.lastLockLoss() == CarrierLockLoss::Requested,
          "dropLock undoes the ramp: searching, correction 0");
    for (size_t i = feed; i < x.size(); i += 800) rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    size_t tail_ok = 0, tail_n = 0;
    for (size_t i = o.frames.size() > 12 ? o.frames.size() - 12 : 0; i < o.frames.size(); ++i) {
        ++tail_n;
        if (badCodewords(o.frames[i]) == 0) ++tail_ok;
    }
    char msg[200];
    std::snprintf(msg, sizeof msg, "locked again on the rest: %zu acquisitions, %zu lost, last %zu frames %zu ok, %zu corrupt",
                  (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, tail_n, tail_ok, o.d.corrupt);
    std::printf("  %s\n", msg);
    check(o.st.acquisitions == 2 && o.st.locks_lost == 1 && o.state == CarrierRxState::Locked && tail_n > 0 &&
          tail_ok == tail_n && o.d.corrupt == 0, msg);
}

// The handover as the engine makes it, through a real RxChannelizer: the
// receiver locks on a carrier far off center seen through the wide filter, the
// converter's oscillator then takes the offset over (retune), the receiver is
// told when the oscillator stepped (frontEndRetuned), and the filter narrows
// once the oscillator step has left the converter (setWide(false)).
// The signal is a 77-carrier plan at 31.25 Hz spacing carried at 48 kHz (sample
// hold on route 0, a windowed-sinc interpolator on the real routes, then the
// offset). Routes: 0 complex baseband with white noise added at
// the device rate, 1 a real stream at a 13.2 kHz IF shifted exactly (no noise),
// 2 the same through the loopback channel (analytic shift, wideband noise).
//
// The step is at an instant between two samples, and the carrier's phase after
// it depends on that instant: one whole sample is 105 degrees at 4668.8 Hz and
// a 16 kHz rate. So the instant is reported as
// k / (device samples per OFDM sample) + the converter's delay, with its
// fraction.
// The handover is made once this many frames are out. The channelizer's gain is
// frozen as soon as the receiver leaves Searching: the frames it holds during
// the tune-in are demodulated later, and a gain that moves within them costs a
// 1024-QAM codeword. The first frame still sees the gain settle, so failed
// frames are counted from the second one on.
constexpr size_t kHandoverFrame = 8;
constexpr size_t kFirstCounted  = 1;

struct HandoverRun {
    size_t frames = 0, bad_frames = 0, cw = 0, cw_ok = 0, acq = 0, lost = 0;
    bool   handed = false;
    double coarse_after = 1e9;
};

HandoverRun handoverRun(size_t fft, uint32_t rate, double range_hz, double off_hz, double esn0_db, uint32_t seed,
                        size_t nframes, Modulation mod, FECRate fec, int route, size_t chunk) {
    constexpr double kIfHz = 13200.0;
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m = static_cast<uint8_t>(findMode(mod, fec, 1));
    OFDMParams op = ssbOfdm();
    op.fft_size = static_cast<decltype(op.fft_size)>(fft);
    op.sample_rate = rate;
    CarrierLinkConfig cfg = makeCfg(op, q, m);
    cfg.cfo_acquisition_range_hz = range_hz;
    {
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("handover config refused: %s\n", why.c_str()); std::exit(2); }
    }
    ChannelFilterRequest rq;
    rq.device_rate_hz = 48000;
    rq.ofdm_rate_hz = rate;
    rq.center_hz = route ? kIfHz : 0.0;
    rq.complex_input = route == 0;
    rq.pass_edge_hz = channelPassEdgeHz(cfg.ofdm);
    rq.acquisition_range_hz = range_hz;
    rq.cp_samples = cfg.ofdm.cpLength();
    RxChannelizerConfig rc;
    rc.filters = planChannelFilters(rq);
    if (!rc.filters.ok) { std::printf("handover plan refused: %s\n", rc.filters.refusal.c_str()); std::exit(2); }
    rc.center_hz = route ? kIfHz : 0.0;
    rc.complex_input = route == 0;
    rc.symbol_samples = cfg.ofdm.symbolLength();
    rc.start_wide = true;
    RxChannelizer chan(rc);

    CarrierTx tx(cfg);
    Packets pk(0x71DE0B00u + seed);
    const Sig s = transmit(tx, pk, nframes);
    const ComplexBuf x = fracDelay(s.x, 0.35);
    const size_t up = 48000u / rate;
    ComplexBuf dev(x.size() * up);
    std::vector<float> real_dev;
    if (route == 0) {
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * off_hz * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            dev[n] = x[n / up] * ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    } else {
        const double shift = route == 1 ? off_hz : 0.0;
        real_dev.resize(dev.size());
        // A sample hold leaves images of the signal 16 kHz (or 8 kHz) either
        // side, 7.7 dB down; mixed to the IF at 8.5 kHz one of them lands inside
        // the receiver's wide filter. A windowed-sinc interpolator removes them.
        {
            constexpr int kHalf = 24;   // input samples each side of the center tap
            const int taps = 2 * kHalf * static_cast<int>(up) + 1;
            std::vector<double> h(static_cast<size_t>(taps));
            for (int j = 0; j < taps; ++j) {
                const double t = static_cast<double>(j - kHalf * static_cast<int>(up)) / static_cast<double>(up);
                const double sinc = t == 0.0 ? 1.0 : std::sin(kPi * t) / (kPi * t);
                const double w = 0.5 + 0.5 * std::cos(kPi * t / static_cast<double>(kHalf));
                h[static_cast<size_t>(j)] = sinc * w;
            }
            for (size_t n = 0; n < dev.size(); ++n) {
                ComplexSample acc(0.0f, 0.0f);
                // n = k * up + p; tap index = kHalf * up + p - m * up for input k + m
                const size_t k = n / up, p = n % up;
                for (int mm = -kHalf; mm <= kHalf; ++mm) {
                    const long kk = static_cast<long>(k) + mm;
                    if (kk < 0 || kk >= static_cast<long>(x.size())) continue;
                    const long j = static_cast<long>(kHalf) * static_cast<long>(up) + static_cast<long>(p) - static_cast<long>(mm) * static_cast<long>(up);
                    if (j < 0 || j >= taps) continue;
                    acc += x[static_cast<size_t>(kk)] * static_cast<float>(h[static_cast<size_t>(j)]);
                }
                dev[n] = acc;
            }
        }
        const double amp = 0.5 / std::sqrt(std::max(meanPower(x), 1e-12));
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * (kIfHz + shift) * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            const ComplexSample u = dev[n];
            real_dev[n] = static_cast<float>(amp * (u.real() * std::cos(a) - u.imag() * std::sin(a)));
        }
        if (route == 2) {
            LoopbackChannelConfig lc;
            lc.sample_rate_hz = 48000.0;
            lc.freq_shift_hz = off_hz;
            lc.snr_db = esn0_db;
            LoopbackChannel ch(lc);
            std::vector<float> shifted;
            ch.process(real_dev.data(), real_dev.size(), shifted);
            real_dev = shifted;
        }
    }
    CarrierRx rx(cfg);
    std::mt19937 rng(0x5EED0B00u + seed);
    // Noise at the device rate: the same density in the signal's band as sigma2For gives at the OFDM rate.
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2For(cfg, esn0_db) * static_cast<double>(up) / 2.0));
    HandoverRun r;
    bool narrow_due = false;
    uint64_t settled_at = 0;
    ComplexBuf out, noisy;
    const size_t total_dev = route == 0 ? dev.size() : real_dev.size();
    for (size_t i = 0; i < total_dev; i += chunk) {
        const size_t cnt = std::min(chunk, total_dev - i);
        if (route == 0) {
            noisy.assign(dev.begin() + static_cast<ptrdiff_t>(i), dev.begin() + static_cast<ptrdiff_t>(i + cnt));
            for (auto& v : noisy) v += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
            chan.process(noisy.data(), noisy.size(), out);
        } else {
            chan.process(real_dev.data() + i, cnt, out);
        }
        rx.process(out.data(), out.size());
        if (rx.state() != CarrierRxState::Searching) chan.lockAgc(true);
        if (!r.handed && rx.stats().frames >= kHandoverFrame && rx.state() == CarrierRxState::Locked && rx.stats().samples_in == chan.outputSamples()) {
            const double delta = rx.coarseOffsetHz();
            const uint64_t k_sw = chan.inputSamples();   // the oscillator moves from this device sample on
            const uint64_t at = chan.retune((route ? kIfHz : 0.0) + delta);
            const double t0 = static_cast<double>(k_sw) * static_cast<double>(rate) / 48000.0 + chan.totalDelaySamples();
            const double first = std::ceil(t0);
            rx.frontEndRetuned(delta, static_cast<uint64_t>(first), first - t0);
            settled_at = at;
            narrow_due = true;
            r.handed = true;        } else if (narrow_due && chan.outputSamples() >= settled_at) {
            narrow_due = false;
            chan.setWide(false);
        }
    }
    const RxOut o = finish(rx, pk.sent);
    r.frames = o.st.frames; r.cw = o.st.codewords; r.cw_ok = o.st.codewords_ok;
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost;
    r.coarse_after = rx.coarseOffsetHz();
    for (size_t fi = kFirstCounted; fi < o.frames.size(); ++fi)
        if (badCodewords(o.frames[fi]) > 0) ++r.bad_frames;
    return r;
}

// The handover with the step reported at its instant: no failed codeword from
// the second frame on (the step lands in frame kHandoverFrame), one
// acquisition, no lock lost, the oscillator's offset out of the receiver's
// correction. At 64-QAM 2/3 at the 1 % point plus 10 dB on both plans, and at
// 1024-QAM 8/9 at 45 dB (the engine's measurement: that frame was lost), each
// with the receiver's frame boundary at several places against the step (the
// input in chunks of 160 to 1600 OFDM samples), both signs, three routes.
// At 1024-QAM the frame with the step may fail: the channel filter's own
// transient is above the noise there. It does not where a preamble stands
// before every frame, because the step then falls into that.
// part: -1 all, 0 the 8 kHz plan, 1 the 16 kHz plan on route 0, 2 its routes 1 and 2.
void testHandover(int part = -1) {
    std::printf("=== 14j: the handover through a real converter ===\n");
    struct Plan { const char* name; size_t fft; uint32_t rate; double range; };
    const Plan plans[] = {
        {"FFT 256 at 8 kHz, range 312.5 Hz", 256, 8000, kSsbRangeHz},
        {"FFT 512 at 16 kHz, range 5187.5 Hz", 512, 16000, 5187.5},
    };
    struct Case { const char* name; Modulation mod; FECRate fec; double esn0; };
    const Case cases[] = {
        {"64-QAM 2/3 at the 1 % point + 10 dB", Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23 + 10.0},
        {"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
    };
    size_t runs = 0, bad_runs = 0;
    for (const Plan& pl : plans) {
        for (const Case& cs : cases) {
            for (int route : {0, 1, 2}) {
                if (part >= 0 && part != (&pl == plans ? 0 : route == 0 ? 1 : 2)) continue;
                if (route == 2 && cs.mod != Modulation::QAM1024) continue;   // the analytic shift's noise is wideband
                for (size_t chunk : {480u, 1000u, 2048u, 4800u}) {
                    for (double sign : {1.0, -1.0}) {
                        const double off = sign * 0.9 * pl.range;
                        const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, off, cs.esn0, 11 + static_cast<uint32_t>(chunk),
                                                          24, cs.mod, cs.fec, route, chunk);
                        ++runs;
                        const size_t may_fail = cs.mod == Modulation::QAM1024 ? 1 : 0;
                        const bool ok = r.handed && r.acq == 1 && r.lost == 0 && r.frames >= kHandoverFrame + 10 && r.bad_frames <= may_fail &&
                                        std::fabs(r.coarse_after) < 3.0;
                        if (!ok) {
                            ++bad_runs;
                            std::printf("    [FAIL] %s, %s, route %d, chunk %zu, offset %+.1f Hz: handed %d, %zu bad of %zu frames, %zu acq, %zu lost, coarse after %.2f Hz\n",
                                        pl.name, cs.name, route, chunk, off, r.handed ? 1 : 0, r.bad_frames, r.frames, r.acq, r.lost, r.coarse_after);
                        }
                    }
                }
            }
        }
    }
    std::printf("  %zu runs (2 plans, 2 modes, routes, 4 input chunk sizes, both signs), %zu failed\n", runs, bad_runs);
    // One check for all parts: the first makes it, a later part only when it has a failed run.
    if (part <= 0 || bad_runs != 0) check(bad_runs == 0, "handover at 0.9 x range with the step reported at its instant: no failed frame, one at most at 1024-QAM, in any of " +
                         std::to_string(runs) + " runs");
}

// ---------------------------------------------------------------------------
// 14o: samples that are not numbers, or are absurdly large. Three bad samples
// in a valid burst (one finite and large, two past the float range once
// squared) used to leave the receiver locked and silent for good: the fine
// timing loop turned a NaN window reading into a queued correction of two
// billion samples, which swallowed every sample that followed. Each of the four
// layers is shown on its own: the input screen, the fine-timing loop, the
// estimator check, and the stall watchdog.
// ---------------------------------------------------------------------------

// The default plan, or (small) FFT 64 at 12 kHz with a 8-sample prefix, which
// has a quarter of the samples a frame and is what the property test runs on.
static CarrierLinkConfig guardCfg(bool small = false) {
    const std::vector<ModeCase> m = modeCases();   // [0] QPSK 1/2, [2] BPSK 1/2 x4
    return makeCfg(small ? smallFftParams(64, 12000, 8) : defaultOfdm(), m[2].mode, m[0].mode);
}

struct GuardBurst { ComplexBuf x; std::vector<LinkPacket> sent; };

static GuardBurst guardBurst(const CarrierLinkConfig& cfg, uint32_t seed, size_t frames) {
    CarrierTx tx(cfg);
    Packets pk(seed);
    GuardBurst b;
    b.x = transmit(tx, pk, frames).x;
    addNoise(b.x, sigma2For(cfg, 30.0), seed + 1u);
    b.sent = std::move(pk.sent);
    return b;
}

// Silence between bursts: 100000 samples is 2.1 s at 48 kHz, about 20 frames of
// the default plan, more than it takes to end a lock on a signal that has gone.
constexpr size_t kGuardGap = 100000;

constexpr size_t kGuardGapShort = 12500;   // the property test's gap (FFT 64 at 12 kHz): about 2.9 frames

static void guardFeedSilence(CarrierRx& rx, size_t n) {
    const ComplexBuf z(n);
    feedChunks(rx, z, 4096);
}

// A clean burst after a gap: how many of its packets come back (the stale
// packets of whatever came before are dropped first), and how many are wrong.
static size_t guardRecover(CarrierRx& rx, const CarrierLinkConfig& cfg, const GuardBurst& b, size_t gap, size_t& corrupt) {
    LinkPacket stale;
    while (rx.pop(stale)) {}
    guardFeedSilence(rx, gap);
    feedChunks(rx, b.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    const Delivered d = collect(rx, b.sent);
    corrupt += d.corrupt;
    return d.ids.size();
}

static bool guardReadoutsFinite(CarrierRx& rx) {
    bool ok = std::isfinite(rx.snrDb()) && std::isfinite(rx.cfoHz()) && std::isfinite(rx.wideCfoHz()) &&
              std::isfinite(rx.coarseOffsetHz()) && std::isfinite(rx.driftRateHzPerS()) &&
              std::isfinite(rx.clockPpm()) && std::isfinite(rx.stats().refused_hz_last);
    for (const CarrierRxFrame& f : rx.takeFrames())
        ok = ok && std::isfinite(f.power) && std::isfinite(f.snr_db);
    return ok;
}

// The three samples of the failure, written two thirds into a clean burst: one
// finite and large, then two past the float range once squared.
static size_t guardBadAt(const GuardBurst& b) { return b.x.size() * 2 / 3; }

static void guardPoison(GuardBurst& b) {
    const size_t at = guardBadAt(b);
    b.x[at]       = ComplexSample(-1543.05f, 22.01f);
    b.x[at + 768] = ComplexSample(1.131e38f, 3.148e38f);
    b.x[at + 771] = ComplexSample(-2.403e37f, -1.378e37f);
}

struct GuardCase { const char* name; bool input, state, timing, tracker = true; };

static void testGuards() {
    std::printf("=== 14o: samples that are not numbers or are absurdly large ===\n");
    const CarrierLinkConfig cfg = guardCfg();
    const GuardBurst clean = guardBurst(cfg, 4242, 40);
    const GuardBurst clean2 = guardBurst(cfg, 777, 40);
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base1 = guardRecover(rx0, cfg, clean, 0, corrupt0);
    const size_t base2 = guardRecover(rx0, cfg, clean2, kGuardGap, corrupt0);
    std::printf("  clean bursts: %zu and %zu packets back of %zu and %zu sent\n", base1, base2, clean.sent.size(), clean2.sent.size());
    // The packets still queued or interleaved when the burst ends never come out.
    check(base1 + 16 >= clean.sent.size() && base2 + 16 >= clean2.sent.size() && corrupt0 == 0,
          "a clean receiver returns the packets of both clean bursts (all but those still in the interleaver at the end)");

    GuardBurst poisoned = clean;
    guardPoison(poisoned);

    // Without the pilots' tracker a receiver keeps its lock from the preambles,
    // so that case has the stream with one at every place.
    CarrierLinkConfig full = cfg;
    full.air.preambles = AirPreambles::Cadence;
    const GuardBurst full_clean = guardBurst(full, 4242, 40);
    const GuardBurst full_clean2 = guardBurst(full, 777, 40);
    GuardBurst full_poisoned = full_clean;
    guardPoison(full_poisoned);
    CarrierRx rx1(full);
    const size_t full_base1 = guardRecover(rx1, full, full_clean, 0, corrupt0);
    const size_t full_base2 = guardRecover(rx1, full, full_clean2, kGuardGap, corrupt0);
    check(full_base1 + 16 >= full_clean.sent.size() && full_base2 + 16 >= full_clean2.sent.size() && corrupt0 == 0,
          "a clean receiver returns the packets of both bursts at the full cadence");

    // Each case switches off the layers that are not its own. After the
    // poisoned burst, two clean bursts must come back in full.
    const GuardCase cases[] = {
        {"all layers on",                            true,  true,  true },
        {"input screen alone (state check, loop guard off)", true,  false, false},
        {"fine-timing loop guard alone",             false, false, true },
        {"estimator check alone",                    false, true,  false},
        {"stall watchdog alone (the other three off)", false, false, false},
        // The pilots' tracker sets the timing anew every frame and does not
        // stall on these samples. The watchdog is shown on the receiver without it.
        {"stall watchdog alone, without the pilots' tracker", false, false, false, false},
    };
    for (const GuardCase& gc : cases) {
        OFDMDemodulator::setTimingGuardForTest(gc.timing);
        const GuardBurst& bad = gc.tracker ? poisoned : full_poisoned;
        CarrierRx rx(cfg);
        rx.setGuardsForTest(gc.input, gc.state);
        if (!gc.tracker) rx.setTrackingForTest(CarrierRx::TrackingForTest{false});
        // Chunks of 1024: the first sample count at which the stall watchdog
        // fired is read between them.
        uint64_t stall_at = 0;
        for (size_t i = 0; i < bad.x.size(); i += 1024) {
            rx.process(bad.x.data() + i, std::min<size_t>(1024, bad.x.size() - i));
            if (stall_at == 0 && rx.stats().stall_drops > 0) stall_at = rx.stats().samples_in;
        }
        const bool finite_dmg = guardReadoutsFinite(rx);
        size_t corrupt = 0;
        const size_t a = guardRecover(rx, cfg, gc.tracker ? clean : full_clean, kGuardGap, corrupt);
        const size_t b = guardRecover(rx, cfg, gc.tracker ? clean2 : full_clean2, kGuardGap, corrupt);
        const CarrierRxStats& s = rx.stats();
        const size_t want1 = gc.tracker ? base1 : full_base1, want2 = gc.tracker ? base2 : full_base2;
        char msg[320];
        std::snprintf(msg, sizeof msg,
                      "%s: after the poisoned burst two clean bursts return %zu and %zu of %zu and %zu (rejected %llu, state resets %llu, stall drops %llu%s)",
                      gc.name, a, b, want1, want2, static_cast<unsigned long long>(s.samples_rejected),
                      static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops),
                      stall_at ? ", stall seen in the poisoned burst" : "");
        std::printf("  %s\n", msg);
        check(a == want1 && b == want2 && corrupt == 0, msg);
        check(finite_dmg && guardReadoutsFinite(rx), std::string(gc.name) + ": every readout and frame report is finite");
        if (gc.input) check(s.samples_rejected == 2, std::string(gc.name) + ": the two samples past the bound are counted");
        else          check(s.samples_rejected == 0, std::string(gc.name) + ": nothing is rejected with the input screen off");
        if (!gc.tracker) {
            // The watchdog alone: it must have fired, and within a few frames
            // of the bad samples (the frame that holds them is cut up to one
            // frame later, then kCarrierRxStallFrames frames are consumed).
            const uint64_t unit_len = carrierFrameSamples(cfg) + carrierPreambleSamples(cfg);
            const uint64_t last_bad = guardBadAt(bad) + 771;
            check(s.stall_drops >= 1 && stall_at != 0, std::string(gc.name) + ": the watchdog fired");
            check(stall_at != 0 && stall_at <= last_bad + (kCarrierRxStallFrames + 3) * unit_len + 1024u,
                  std::string(gc.name) + ": the watchdog fired within " + std::to_string(kCarrierRxStallFrames + 3) +
                  " frame lengths of the bad samples");
        } else {
            check(s.stall_drops == 0, std::string(gc.name) + ": the watchdog did not need to fire");
        }
    }
    OFDMDemodulator::setTimingGuardForTest(true);

    // Zero in place of the bad samples, or a lost stretch: which recovers more
    // of the poisoned burst itself. Lost: the samples are left out and the
    // receiver told, as a capture overrun would.
    {
        GuardBurst zeroed = poisoned;
        const size_t bad_at = guardBadAt(clean);
        zeroed.x[bad_at + 768] = zeroed.x[bad_at + 771] = ComplexSample(0.f, 0.f);
        CarrierRx rz(cfg);
        feedChunks(rz, zeroed.x, 4096);
        guardFeedSilence(rz, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_zero = collect(rz, clean.sent).ids.size();
        CarrierRx rl(cfg);
        rl.setGuardsForTest(false, true);
        size_t from = 0;
        for (const size_t bad : {bad_at + 768, bad_at + 771}) {
            feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.begin() + static_cast<ptrdiff_t>(bad)), 4096);
            rl.notifySamplesLost();
            from = bad + 1;
        }
        feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.end()), 4096);
        guardFeedSilence(rl, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_lost = collect(rl, clean.sent).ids.size();
        std::printf("  poisoned burst itself, packets back of %zu: zero in place %zu, lost stretch %zu\n", base1, kept_zero, kept_lost);
        check(kept_zero >= kept_lost, "zero in place of a bad sample returns at least as many packets as treating it as lost samples");
    }
}

// Short bursts damaged at random places with NaN, infinity, 1e30, the largest
// float, and huge finite values, 200 times on one receiver. After every one, a
// clean burst comes back in full and every readout is a number.
static void testGuardsGarbage(size_t iters) {
    std::printf("=== 14o2: garbage property, %zu iterations ===\n", iters);
    const CarrierLinkConfig cfg = guardCfg(true);
    const GuardBurst sb = guardBurst(cfg, 91, 8);   // a lock takes 5 frames or more
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base = guardRecover(rx0, cfg, sb, 0, corrupt0);
    check(base > 0 && corrupt0 == 0, "the short clean burst returns packets on a fresh receiver");
    CarrierRx rx(cfg), ref(cfg);
    std::mt19937 rng(0x6A2BA6Eu);
    size_t bad_recover = 0, bad_finite = 0, corrupt = 0;
    // The processor time of an iteration is held against that of the same
    // samples without damage, on a receiver of their own, one iteration in ten:
    // a slow or busy machine slows both alike.
    constexpr size_t kRefEvery = 10;
    double secs = 0.0, ref_secs = 0.0;
    size_t refs = 0;
    for (size_t it = 0; it < iters; ++it) {
        if (it % kRefEvery == 0) {
            const double c0 = threadCpuSeconds();
            feedChunks(ref, sb.x, 4096);
            guardFeedSilence(ref, 2 * kGuardGapShort);
            (void)guardRecover(ref, cfg, sb, kGuardGapShort, corrupt0);
            ref_secs += threadCpuSeconds() - c0;
            ++refs;
        }
        const double cpu0 = threadCpuSeconds();
        ComplexBuf x = sb.x;
        const size_t nstretch = 1 + rng() % 3;
        for (size_t k = 0; k < nstretch; ++k) {
            const size_t pos = rng() % x.size();
            const size_t len = (rng() % 2) ? 1 + rng() % 3 : 1 + rng() % 600;
            const unsigned kind = rng() % 6;
            for (size_t i = pos; i < pos + len && i < x.size(); ++i) {
                float re, im;
                switch (kind) {
                case 0:  re = im = std::numeric_limits<float>::quiet_NaN(); break;
                case 1:  re = im = std::numeric_limits<float>::infinity(); break;
                case 2:  re = im = 1e30f; break;
                case 3:  re = im = std::numeric_limits<float>::max(); break;
                case 4:  re = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34));
                         im = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34)); break;
                default: re = std::numeric_limits<float>::quiet_NaN(); im = 0.f; break;
                }
                x[i] = ComplexSample(re, im);
            }
        }
        feedChunks(rx, x, 4096);
        if (!guardReadoutsFinite(rx)) ++bad_finite;
        // Let the receiver settle first. After a stretch of values at 1e5 to 1e11
        // (finite, so kept, and 100 to 220 dB over the burst) it can hold the end
        // of the damaged burst and give its packets during the gap (2 of 200
        // iterations did after a gap half this long), which is not what is
        // measured here. They carry the same ids as the clean burst, so they are
        // drained before the clean burst is sent.
        guardFeedSilence(rx, 2 * kGuardGapShort);
        const size_t got = guardRecover(rx, cfg, sb, kGuardGapShort, corrupt);
        if (got != base) ++bad_recover;
        if (!guardReadoutsFinite(rx)) ++bad_finite;
        secs += threadCpuSeconds() - cpu0;   // processor time: another job on the machine does not count
    }
    const CarrierRxStats& s = rx.stats();
    char msg[300];
    std::snprintf(msg, sizeof msg,
                  "%zu iterations in %.1f s of processor time: %zu clean bursts not in full (of %zu packets), %zu readouts not finite, %zu corrupt packets; rejected %llu, state resets %llu, stall drops %llu",
                  iters, secs, bad_recover, base, bad_finite, corrupt, static_cast<unsigned long long>(s.samples_rejected),
                  static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops));
    std::printf("  %s\n", msg);
    check(bad_recover == 0 && corrupt == 0, "every clean burst after damage comes back in full: " + std::string(msg));
    check(bad_finite == 0, "every readout is finite after every iteration");
    // A receiver that hangs on damage, or does much more work for it than for a
    // clean signal, is what this catches; one that never returns is ended by
    // the test's time limit.
    constexpr double kMostTimes = 2.0;    // 1.07 measured, 200 iterations
    const double times = (secs / static_cast<double>(iters)) / (ref_secs / static_cast<double>(refs));
    std::snprintf(msg, sizeof msg, "a damaged iteration takes %.2f times the processor time of a clean one (at most %.1f)",
                  times, kMostTimes);
    std::printf("  %s\n", msg);
    check(times < kMostTimes, msg);
}

// ---------------------------------------------------------------------------
// 14o3: the receiver does not depend on the scale of its input, up to the
// limit. kCarrierRxMaxSample is only honest if a burst delivers the same
// packets at every scale below it, with nothing rejected, no estimator reset,
// no stall drop, and every readout a number. The scales are the ones real
// sources use: the burst's own level, a gain of 1000, a peak at 16-bit full
// scale (32767), 24-bit (8388607), 32-bit (2.1e9), and 1e11 (a factor of 10
// below the limit). The noise is scaled with the signal.
// ---------------------------------------------------------------------------

static float guardPeak(const ComplexBuf& x) {
    float m = 0.f;
    for (const ComplexSample& v : x) m = std::max(m, std::max(std::fabs(v.real()), std::fabs(v.imag())));
    return m;
}

struct GuardScaleRun { std::vector<uint32_t> ids; size_t corrupt = 0; bool finite = true; CarrierRxStats st; };

static GuardScaleRun guardScaleRun(const CarrierLinkConfig& cfg, const GuardBurst& b, double scale) {
    GuardBurst s = b;
    for (ComplexSample& v : s.x) v = ComplexSample(static_cast<float>(v.real() * scale), static_cast<float>(v.imag() * scale));
    CarrierRx rx(cfg);
    feedChunks(rx, s.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    GuardScaleRun r;
    r.finite = guardReadoutsFinite(rx);
    const Delivered d = collect(rx, b.sent);
    r.ids = d.ids;
    r.corrupt = d.corrupt;
    r.st = rx.stats();
    return r;
}

static void testGuardsScale() {
    std::printf("=== 14o3: input scale up to the limit ===\n");
    for (const bool small : {false, true}) {
        const char* plan = small ? "FFT 64 at 12 kHz" : "default plan";
        const CarrierLinkConfig cfg = guardCfg(small);
        const GuardBurst b = guardBurst(cfg, small ? 91u : 4242u, small ? 8 : 12);
        const float peak = guardPeak(b.x);
        check(peak > 0.f && peak < 100.f, std::string(plan) + ": the burst's own peak is a normal level");
        const GuardScaleRun base = guardScaleRun(cfg, b, 1.0);
        check(base.ids.size() > 0 && base.corrupt == 0 && base.st.samples_rejected == 0,
              std::string(plan) + ": scale 1 delivers packets and rejects nothing");
        struct Sc { const char* name; double peak_target; };   // 0: a plain gain of 1000
        const Sc scs[] = {
            {"gain 1000", 0.0}, {"peak 32767", 32767.0}, {"peak 8388607", 8388607.0},
            {"peak 2.1e9", 2.1e9}, {"peak 1e11", 1.0e11},
        };
        std::printf("  %s, peak %.3f, scale 1: %zu packets\n", plan, static_cast<double>(peak), base.ids.size());
        for (const Sc& sc : scs) {
            const double scale = sc.peak_target > 0.0 ? sc.peak_target / static_cast<double>(peak) : 1000.0;
            const GuardScaleRun r = guardScaleRun(cfg, b, scale);
            char msg[360];
            std::snprintf(msg, sizeof msg,
                          "%s, %s (x%.4g): %zu packets of scale 1's %zu, corrupt %zu, rejected %llu, state resets %llu, stall drops %llu, locks lost %llu, readouts %s",
                          plan, sc.name, scale, r.ids.size(), base.ids.size(), r.corrupt,
                          static_cast<unsigned long long>(r.st.samples_rejected), static_cast<unsigned long long>(r.st.state_resets),
                          static_cast<unsigned long long>(r.st.stall_drops), static_cast<unsigned long long>(r.st.locks_lost),
                          r.finite ? "finite" : "NOT finite");
            std::printf("  %s\n", msg);
            check(r.ids == base.ids && r.corrupt == 0, std::string(msg));
            check(r.st.samples_rejected == 0 && r.st.state_resets == 0 && r.st.stall_drops == 0,
                  std::string(plan) + ", " + sc.name + ": nothing rejected, no state reset, no stall drop");
            check(r.finite, std::string(plan) + ", " + sc.name + ": every readout and frame report is finite");
        }
        // A sample past the limit inside a clean burst is rejected and counted, and the burst recovers.
        GuardBurst hit = b;
        hit.x[hit.x.size() / 2] = ComplexSample(1.0e13f, 0.f);
        CarrierRx rx(cfg);
        feedChunks(rx, hit.x, 4096);
        guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept = collect(rx, b.sent).ids.size();
        size_t corrupt = 0;
        const size_t again = guardRecover(rx, cfg, b, small ? kGuardGapShort : kGuardGap, corrupt);
        std::printf("  %s, one sample at 1e13: rejected %llu, the damaged burst returns %zu of %zu, the next clean one %zu\n",
                    plan, static_cast<unsigned long long>(rx.stats().samples_rejected), kept, base.ids.size(), again);
        check(rx.stats().samples_rejected == 1, std::string(plan) + ": a sample at 1e13 is rejected and counted once");
        check(again == base.ids.size() && corrupt == 0 && guardReadoutsFinite(rx),
              std::string(plan) + ": the burst after a sample at 1e13 comes back in full");
    }
}

// ---------------------------------------------------------------------------
// Sections of the default run, in its order. Every section takes its own
// seeds, so any of them may run alone or beside the others. A new row must
// also be named in a registered entry (--covers fails otherwise).
// ---------------------------------------------------------------------------

using Modes = std::vector<ModeCase>;

const Section kSections[] = {
    {"frontend_retuned", true, [](const Modes&) { testFrontEndRetuned(); }},
    {"drift_frontend", true, [](const Modes&) { testDriftWithFrontEnd(); }},
    {"retune_window", true, [](const Modes&) { testRetuneWindow(); }},
    {"undo_history", true, [](const Modes&) { testUndoLeavesHistory(); }},
    {"drift_limit", true, [](const Modes&) { testDriftLimit(); }},
    {"handover_8k", true, [](const Modes&) { testHandover(0); }},
    {"handover_16k", true, [](const Modes&) { testHandover(1); }},
    {"handover_16k_shift", true, [](const Modes&) { testHandover(2); }},
    {"far_end_fft64_floor", true, [](const Modes&) { testFarCells(0, kLoss1.lowrate_bpsk_14, 4); }},
    {"far_end_fft64", true, [](const Modes&) { testFarCells(0, 10.0, 4); }},
    {"far_end_ssb_floor", true, [](const Modes&) { testFarCells(1, kLoss1.lowrate_bpsk_14, 4); }},
    {"far_end_ssb", true, [](const Modes&) { testFarCells(1, 10.0, 4); }},
    {"far_end_fft128_floor", true, [](const Modes&) { testFarCells(2, kLoss1.lowrate_bpsk_14, 4); }},
    {"far_end_fft128", true, [](const Modes&) { testFarCells(2, 10.0, 4); }},
    {"far_end_fft256_floor", true, [](const Modes&) { testFarCells(3, kLoss1.lowrate_bpsk_14, 4); }},
    {"far_end_fft256", true, [](const Modes&) { testFarCells(3, 10.0, 4); }},
    {"far_end_clock", true, [](const Modes&) { testFarClock(); }},
    {"far_end_state", true, [](const Modes&) { testFarState(); }},
    {"far_end_quiet", true, [](const Modes&) { testFarQuiet(); }},
    {"far_end_live_quarter", true, [](const Modes&) { testFarLiveCells(0); }},
    {"far_end_live_1024", true, [](const Modes&) { testFarLiveCells(1); }},
    {"far_end_live_4096", true, [](const Modes&) { testFarLiveCells(2); }},
    {"far_end_quarter", true, [](const Modes&) { testFarQuarterPrefix(); }},
    {"guards", false, [](const Modes&) { testGuards(); }},
    {"guards_garbage", false, [](const Modes&) { testGuardsGarbage(200); }},
    {"guards_scale", false, [](const Modes&) { testGuardsScale(); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc >= 2 && std::string(argv[1]) == "--far") { testFarEnd(argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 4u); testFarClock(); testFarState(); testFarQuiet(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--retune") { testRetuneWindow(); testUndoLeavesHistory(); testDriftLimit(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--farfloor") { testFarEnd(argc > 2 ? static_cast<uint32_t>(std::atoi(argv[2])) : 50u, argc > 3 ? std::atoi(argv[3]) : -1); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--handover") { testHandover(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--guards") { testGuards(); testGuardsGarbage(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); testGuardsScale(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        return runProgram(argc, argv, "carrier_link_frontend_test", "|--far|--retune|--farfloor|--handover|--guards",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
