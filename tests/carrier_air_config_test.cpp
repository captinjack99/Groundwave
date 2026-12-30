// The configuration of a carrier on the stream air interface: every number per
// plan, the net rates, the factory's refusals, and a refusal for every derived
// field that does not match its rule.
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (ok) return;
    ++g_failures;
    std::printf("  FAIL: %s\n", what.c_str());
}

void checkEq(unsigned long long got, unsigned long long want, const std::string& what) {
    check(got == want, what + ": got " + std::to_string(got) + ", want " + std::to_string(want));
}

OFDMParams mk(uint16_t fft, uint32_t fs, int cp_samples = 0, int pilot_spacing = 0) {
    OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = fs;
    if (cp_samples) p.cp_samples = static_cast<decltype(p.cp_samples)>(cp_samples);
    if (pilot_spacing) p.pilot_spacing = static_cast<decltype(p.pilot_spacing)>(pilot_spacing);
    return p;
}

CarrierRun run(int first, int count) {
    CarrierRun r;
    r.first_freq = static_cast<decltype(r.first_freq)>(first);
    r.count = static_cast<decltype(r.count)>(count);
    return r;
}

OFDMParams fft64() { return mk(64, 12000, 8); }
OFDMParams ssbOneRun() {
    OFDMParams p = mk(256, 8000);
    p.explicit_runs = {run(-38, 77)};
    return p;
}
OFDMParams ssbMeasured() {   // two runs of 38
    OFDMParams p = mk(256, 8000);
    p.explicit_runs = {run(-38, 38), run(1, 38)};
    return p;
}
OFDMParams fft128() { return mk(128, 24000); }
OFDMParams fft256() { return mk(256, 48000); }
OFDMParams fft1024() { return mk(1024, 48000); }

CarrierModes modesOf(std::vector<uint8_t> m, uint8_t K = 0) {
    CarrierModes c;
    c.declared = std::move(m);
    c.preamble_long_syms = K;
    return c;
}

// The rates of the tables are those of a preamble at every place for one.
CarrierModes cadenceModesOf(std::vector<uint8_t> m) {
    CarrierModes c = modesOf(std::move(m));
    c.preambles = AirPreambles::Cadence;
    return c;
}

// With the preambles sent by default a superframe carries the same payload in
// fewer samples.
void checkDefaultRate(const OFDMParams& ofdm, uint8_t mode, const std::string& what) {
    const CarrierLinkConfig full = makeCarrierLinkConfig(ofdm, cadenceModesOf({mode}));
    const CarrierLinkConfig sent = makeCarrierLinkConfig(ofdm, modesOf({mode}));
    const auto superframe = [](const CarrierLinkConfig& c) {
        return static_cast<double>(kAirSuperframeFrames * carrierFrameSamples(c) +
                                   carrierPreamblesIn(c, 0, kAirSuperframeFrames) * carrierPreambleSamples(c));
    };
    const double want = carrierNetBitrate(full, mode) * superframe(full) / superframe(sent);
    check(std::fabs(carrierNetBitrate(sent, mode) - want) <= 1e-9 * want, what + ": rate with the default preambles");
}

template <class E>
bool throwsA(const std::function<void()>& f, std::string* what = nullptr) {
    try {
        f();
    } catch (const E& e) {
        if (what) *what = e.what();
        return true;
    } catch (const std::exception&) {
        return false;
    }
    return false;
}

// -------------------------------------------------------------------------
struct PlanRow {
    const char* name;
    OFDMParams ofdm;
    uint32_t D, S, P_pre, K;     // K at mode 48
    uint32_t Ls, pad;
    double rate48, rate12;       // b/s, each with its own mode declared
};

std::vector<PlanRow> rows() {
    return {
        {"FFT 64 at 12 kHz",     fft64(),       45, 59, 4, 5,   72,  56, 1639, 12277},
        {"SSB, one run of 77",   ssbOneRun(),   65, 41, 1, 4,  288, 224,  347,  2692},
        {"FFT 128 at 24 kHz",    fft128(),      97, 28, 8, 3,  144, 112, 3565, 26461},
        {"FFT 256 at 48 kHz",    fft256(),     197, 17, 8, 2,  288, 224, 7163, 53001},
        {"FFT 1024 at 48 kHz",   fft1024(),    801,  5, 8, 2, 1152, 896, 6722, 49616},
    };
}

void testPlans() {
    std::printf("[plans and net rates]\n");
    for (const PlanRow& r : rows()) {
        const std::string n = r.name;
        const CarrierLinkConfig c = makeCarrierLinkConfig(r.ofdm, modesOf({48}));
        checkEq(c.air.plan.data_cells, r.D, n + ": D");
        checkEq(c.air.frame.symbols, r.S, n + ": S");
        checkEq(c.air.preamble_every_frames, r.P_pre, n + ": P_pre");
        checkEq(c.air.preamble_long_syms, r.K, n + ": K");
        checkEq(c.tx_mode, 48, n + ": tx_mode");
        checkEq(carrierFrameSamples(c), static_cast<uint64_t>(r.S) * r.Ls, n + ": frame samples");
        checkEq(carrierPreambleShortSamples(c), 3ull * r.Ls, n + ": offset of the first long symbol");
        checkEq(carrierPreambleSamples(c), (3ull + r.K) * r.Ls, n + ": preamble samples");
        checkEq(3ull * r.Ls - 5ull * r.ofdm.fft_size / 2, r.pad, n + ": pad");
        const std::string why = validateCarrierLinkConfig(c);
        check(why.empty(), n + ": valid: " + why);
        check(c.air.pilots != nullptr, n + ": pilot plan");
        if (c.air.pilots) checkEq(c.air.pilots->symbols, r.S, n + ": pilot plan S");
        const CarrierLinkConfig copy = c;
        check(copy.air.pilots.get() == c.air.pilots.get(), n + ": copies share the pilot plan");

        const CarrierLinkConfig dense = makeCarrierLinkConfig(r.ofdm, modesOf({12}));
        checkEq(dense.air.frame.symbols, r.S, n + ": S does not depend on the mode");
        const double got48 = carrierNetBitrate(makeCarrierLinkConfig(r.ofdm, cadenceModesOf({48})), 48);
        const double got12 = carrierNetBitrate(makeCarrierLinkConfig(r.ofdm, cadenceModesOf({12})), 12);
        checkDefaultRate(r.ofdm, 48, n + ": mode 48");
        checkDefaultRate(r.ofdm, 12, n + ": mode 12");
        std::printf("  %-22s mode 48 %9.3f  mode 12 %10.3f b/s\n", r.name, got48, got12);
        check(std::fabs(got48 - r.rate48) <= 0.5001, n + ": mode 48 rate");
        check(std::fabs(got12 - r.rate12) <= 0.5001, n + ": mode 12 rate");
    }
    // The single-sideband plan as measured: two runs of 38, one data cell fewer.
    {
        const CarrierLinkConfig c = makeCarrierLinkConfig(ssbMeasured(), modesOf({48}));
        const double got48 = carrierNetBitrate(makeCarrierLinkConfig(ssbMeasured(), cadenceModesOf({48})), 48);
        const double got12 = carrierNetBitrate(makeCarrierLinkConfig(ssbMeasured(), cadenceModesOf({12})), 12);
        checkDefaultRate(ssbMeasured(), 48, "SSB measured: mode 48");
        checkDefaultRate(ssbMeasured(), 12, "SSB measured: mode 12");
        std::printf("  %-22s mode 48 %9.3f  mode 12 %10.3f b/s\n", "SSB, two runs of 38", got48, got12);
        checkEq(c.air.plan.data_cells, 64, "SSB measured: D");
        checkEq(c.air.frame.symbols, 41, "SSB measured: S");
        checkEq(c.air.preamble_every_frames, 1, "SSB measured: P_pre");
        checkEq(c.air.preamble_long_syms, 4, "SSB measured: K");
        check(c.air.pilots && c.air.pilots->from_table, "SSB measured: seeds from the table");
        check(std::fabs(got48 - 342.9) <= 0.05, "SSB measured: mode 48 rate");
        check(validateCarrierLinkConfig(c).empty(), "SSB measured: valid");
    }
}

// -------------------------------------------------------------------------
void testModesAndSeed() {
    std::printf("[declared modes, K, and the seed]\n");
    const CarrierLinkConfig a = makeCarrierLinkConfig(fft64(), modesOf({12, 48}));
    const CarrierLinkConfig b = makeCarrierLinkConfig(fft64(), modesOf({48, 12, 48}));
    checkEq(a.tx_mode, 48, "tx_mode is the lowest loss point");
    checkEq(b.tx_mode, 48, "tx_mode does not depend on order");
    checkEq(a.air.preamble_long_syms, 5, "K is the largest over the declared modes");
    // Two ends that list the same modes differently must build the same air
    // interface: K, the preamble interval, the mode at the start, and the
    // pilot plan. Every order of three modes, and lists with repeats.
    size_t lists = 0;
    for (const OFDMParams& o : {fft64(), ssbOneRun(), fft256()}) {
        std::vector<uint8_t> m = {5, 12, 48};
        const CarrierLinkConfig first = makeCarrierLinkConfig(o, modesOf(m));
        do {
            for (const bool repeats : {false, true}) {
                std::vector<uint8_t> list = m;
                if (repeats) {
                    list.insert(list.begin(), m.back());
                    list.push_back(m[1]);
                }
                const CarrierLinkConfig c = makeCarrierLinkConfig(o, modesOf(list));
                const std::string n = "FFT " + std::to_string(o.fft_size) + ", modes in another order: ";
                checkEq(c.air.preamble_long_syms, first.air.preamble_long_syms, n + "K");
                checkEq(c.air.preamble_every_frames, first.air.preamble_every_frames, n + "P_pre");
                checkEq(c.tx_mode, first.tx_mode, n + "tx_mode");
                check(c.air.pilots->identity.h == first.air.pilots->identity.h &&
                          c.air.pilots->identity.c == first.air.pilots->identity.c, n + "pilot plan");
                ++lists;
            }
        } while (std::next_permutation(m.begin(), m.end()));
    }
    checkEq(lists, 36, "lists of modes compared");
    checkEq(makeCarrierLinkConfig(fft64(), modesOf({12})).air.preamble_long_syms,
            linkPreambleLongSymsFor(12, fft64()), "K of mode 12 alone");
    const CarrierLinkConfig forced = makeCarrierLinkConfig(fft64(), modesOf({48}, 9));
    checkEq(forced.air.preamble_long_syms, 9, "forced K");
    checkEq(carrierPreambleSamples(forced), 12ull * 72, "forced K: preamble samples");
    check(validateCarrierLinkConfig(forced).empty(), "forced K: valid");

    CarrierModes seeded = modesOf({48});
    seeded.interleaver_seed = 0x12345678u;
    const CarrierLinkConfig s = makeCarrierLinkConfig(fft64(), seeded);
    check(validateCarrierLinkConfig(s).empty(), "another seed: valid");
    check(s.air.pilots->identity.h != a.air.pilots->identity.h, "another seed: another pilot plan");
    CarrierLinkConfig swapped = a;
    swapped.air.pilots = s.air.pilots;
    check(!validateCarrierLinkConfig(swapped).empty(), "a pilot plan of another seed is refused");
    swapped.air.pilots = makeCarrierLinkConfig(fft128(), modesOf({48})).air.pilots;
    check(!validateCarrierLinkConfig(swapped).empty(), "a pilot plan of another carrier is refused");
}

// -------------------------------------------------------------------------
void testTooLongToTuneIn() {
    std::printf("[a plan no receiver could tune in to]\n");
    // Two runs beside the center, at 192 kHz with FFT 32768.
    const auto plan = [](int half) {
        OFDMParams p = mk(32768, 192000, 4096);
        CarrierRun low, high;
        low.first_freq = -half;
        high.first_freq = 1;
        low.count = high.count = static_cast<size_t>(half);
        p.explicit_runs = {low, high};
        return p;
    };
    std::string why;
    try {
        makeCarrierLinkConfig(plan(38), modesOf({48}));
    } catch (const std::invalid_argument& e) { why = e.what(); }
    std::printf("  76 carriers: %s\n", why.c_str());
    check(why.find("could not tune in") != std::string::npos, "five frames beyond what an attempt holds are refused");
    const CarrierLinkConfig c = makeCarrierLinkConfig(plan(64), modesOf({48}));
    check(validateCarrierLinkConfig(c).empty(), "the same with 128 carriers is valid");
}

// -------------------------------------------------------------------------
void testAlteredFields() {
    std::printf("[every derived field altered by one]\n");
    const CarrierLinkConfig good = makeCarrierLinkConfig(fft64(), modesOf({48}));
    check(validateCarrierLinkConfig(good).empty(), "the unaltered configuration is valid");

    using Alter = std::function<void(CarrierLinkConfig&)>;
    auto pilots = [](CarrierLinkConfig& c, const std::function<void(AirPilotPlan&)>& f) {
        auto q = std::make_shared<AirPilotPlan>(*c.air.pilots);
        f(*q);
        c.air.pilots = std::move(q);
    };
    const std::vector<std::pair<const char*, Alter>> cases = {
        {"plan.fft_size", [](CarrierLinkConfig& c) { ++c.air.plan.fft_size; }},
        {"plan.cp_samples", [](CarrierLinkConfig& c) { ++c.air.plan.cp_samples; }},
        {"plan.sample_rate", [](CarrierLinkConfig& c) { ++c.air.plan.sample_rate; }},
        {"plan.data_cells", [](CarrierLinkConfig& c) { ++c.air.plan.data_cells; }},
        {"frame.ok", [](CarrierLinkConfig& c) { c.air.frame.ok = false; }},
        {"frame.symbols", [](CarrierLinkConfig& c) { ++c.air.frame.symbols; }},
        {"frame.cells_per_frame", [](CarrierLinkConfig& c) { ++c.air.frame.cells_per_frame; }},
        {"frame.frame_samples", [](CarrierLinkConfig& c) { ++c.air.frame.frame_samples; }},
        {"frame.superframe_cells", [](CarrierLinkConfig& c) { ++c.air.frame.superframe_cells; }},
        {"frame.superframe_samples", [](CarrierLinkConfig& c) { ++c.air.frame.superframe_samples; }},
        {"air.preamble_every_frames", [](CarrierLinkConfig& c) { ++c.air.preamble_every_frames; }},
        {"air.interleaver_seed", [](CarrierLinkConfig& c) { ++c.air.interleaver_seed; }},
        {"no pilot plan", [](CarrierLinkConfig& c) { c.air.pilots.reset(); }},
        {"pilots.symbols", [&](CarrierLinkConfig& c) { pilots(c, [](AirPilotPlan& q) { ++q.symbols; }); }},
        {"pilots.groups", [&](CarrierLinkConfig& c) { pilots(c, [](AirPilotPlan& q) { ++q.groups; }); }},
        {"pilots.pilots", [&](CarrierLinkConfig& c) { pilots(c, [](AirPilotPlan& q) { ++q.pilots; }); }},
        {"pilots.data_cells", [&](CarrierLinkConfig& c) { pilots(c, [](AirPilotPlan& q) { ++q.data_cells; }); }},
        {"pilots sign table", [&](CarrierLinkConfig& c) { pilots(c, [](AirPilotPlan& q) { q.p.push_back(1); }); }},
    };
    // The other four tables: one entry more, or one less, is refused.
    const std::vector<std::pair<const char*, std::function<void(AirPilotPlan&, int)>>> tables = {
        {"p", [](AirPilotPlan& q, int d) { q.p.resize(q.p.size() + static_cast<size_t>(d)); }},
        {"family.r", [](AirPilotPlan& q, int d) { q.family.r.resize(q.family.r.size() + static_cast<size_t>(d)); }},
        {"signature", [](AirPilotPlan& q, int d) { q.signature.resize(q.signature.size() + static_cast<size_t>(d)); }},
        {"group", [](AirPilotPlan& q, int d) { q.group.resize(q.group.size() + static_cast<size_t>(d)); }},
        {"stream_bin", [](AirPilotPlan& q, int d) { q.stream_bin.resize(q.stream_bin.size() + static_cast<size_t>(d)); }},
    };
    for (const auto& table : tables)
        for (const int d : {1, -1}) {
            CarrierLinkConfig c = good;
            pilots(c, [&](AirPilotPlan& q) { table.second(q, d); });
            check(!validateCarrierLinkConfig(c).empty(),
                  std::string("pilot table ") + table.first + (d > 0 ? " one too long" : " one too short") + " is refused");
        }
    std::set<std::string> sentences;
    for (const auto& [name, alter] : cases) {
        CarrierLinkConfig c = good;
        alter(c);
        const std::string why = validateCarrierLinkConfig(c);
        check(!why.empty(), std::string(name) + " is refused");
        check(sentences.insert(why).second, std::string(name) + " has its own sentence: " + why);
        std::string thrown;
        check(throwsA<std::invalid_argument>([&] { CarrierTx tx(c); }, &thrown) && thrown == why,
              std::string(name) + ": the transmitter refuses it with that sentence");
    }
    for (const char* which : {"h", "c"}) {
        CarrierLinkConfig c = good;
        pilots(c, [&](AirPilotPlan& q) { ++(which[0] == 'h' ? q.identity.h : q.identity.c); });
        check(!validateCarrierLinkConfig(c).empty(), std::string("pilot identity hash ") + which + " is refused");
    }
    {
        CarrierLinkConfig c = good;
        c.tx_mode = 200;
        check(!validateCarrierLinkConfig(c).empty(), "an undefined tx_mode is refused");
    }
}

// -------------------------------------------------------------------------
void testRefusedModes() {
    std::printf("[modes that cannot be sent]\n");
    // 160 ms symbols and about 260 data carriers: the shortest codewords need a
    // convolutional interleaver of 3 branches, which does not divide 64 frames.
    OFDMParams slow = mk(512, 4000, 128);
    slow.explicit_runs = {run(-150, 301)};
    std::vector<std::pair<const char*, OFDMParams>> plans;
    for (const PlanRow& r : rows()) plans.push_back({r.name, r.ofdm});
    plans.push_back({"FFT 512 at 4 kHz", slow});

    std::vector<uint8_t> rated_but_refused;
    for (const auto& [name, ofdm] : plans) {
        const CarrierLinkConfig c = makeCarrierLinkConfig(ofdm, modesOf({48}));
        std::string list;
        for (int m = 0; m < 64; ++m) {
            const uint8_t mode = static_cast<uint8_t>(m);
            if (!linkMode(mode)) continue;
            const std::string why = carrierModeProblem(c, mode);
            if (why.empty()) {
                check(carrierNetBitrate(c, mode) > 0.0, "a mode that can be sent has a rate");
                continue;
            }
            list += " " + std::to_string(m);
            check(carrierNetBitrate(c, mode) == 0.0, "a refused mode has no rate");
            const AirModeInfo info = airModeInfo(mode);
            if (info.defined && !airInterleaver(c.air.plan, info, AirFraming::Broadcast).ok &&
                airNetRate(c.air.plan, mode, AirPreambles::Cadence, false, c.air.preamble_long_syms).ok)
                rated_but_refused.push_back(mode);
        }
        std::printf("  %-22s refused:%s\n", name, list.empty() ? " none" : list.c_str());
    }
    check(!rated_but_refused.empty(), "a refused interleaver that airNetRate still rates exists");
    if (rated_but_refused.empty()) return;

    const uint8_t mode = rated_but_refused.front();
    const CarrierLinkConfig c = makeCarrierLinkConfig(slow, modesOf({48, mode}));
    checkEq(c.tx_mode, 48, "another declared mode that cannot be sent is not an error");
    const std::string why = carrierModeProblem(c, mode);
    check(!why.empty(), "that mode is reported");
    std::printf("  %s\n", why.c_str());
    check(validateCarrierLinkConfig(c).empty(), "the configuration itself is valid");
    CarrierLinkConfig bad = c;
    bad.tx_mode = mode;
    check(validateCarrierLinkConfig(bad) == why, "a refused tx_mode gives the mode's sentence");
    std::string thrown;
    check(throwsA<std::invalid_argument>([&] { makeCarrierLinkConfig(slow, modesOf({mode})); }, &thrown) &&
              thrown == why,
          "the factory refuses a tx_mode that cannot be sent");
    const CarrierLinkConfig f = makeCarrierLinkConfig(fft64(), modesOf({48}));
    check(!carrierModeProblem(f, 200).empty() && carrierNetBitrate(f, 200) == 0.0, "an undefined mode");
}

// -------------------------------------------------------------------------
// K comes from the declared modes. A mode that needs a longer preamble is
// refused, unless K was given.
void testPreambleNeed() {
    std::printf("[a mode that needs a longer preamble]\n");
    for (const auto& [name, ofdm] : {std::pair<const char*, OFDMParams>{"FFT 64", fft64()}, {"SSB", ssbMeasured()}}) {
        const uint8_t need48 = linkPreambleLongSymsFor(48, ofdm), need12 = linkPreambleLongSymsFor(12, ofdm);
        check(need48 > need12, std::string(name) + ": mode 48 needs the longer preamble");
        const CarrierLinkConfig only12 = makeCarrierLinkConfig(ofdm, modesOf({12}));
        checkEq(only12.air.preamble_long_syms, need12, "K for mode 12 alone");
        const std::string why = carrierModeProblem(only12, 48);
        std::printf("  %s: %s\n", name, why.c_str());
        check(why.find(std::to_string(need48) + " long symbols") != std::string::npos, "mode 48 is refused, with its need");
        check(carrierNetBitrate(only12, 48) == 0.0, "a refused mode has no rate");
        CarrierLinkConfig bad = only12;
        bad.tx_mode = 48;
        check(validateCarrierLinkConfig(bad) == why, "it is refused as tx_mode, with that sentence");
        const CarrierLinkConfig both = makeCarrierLinkConfig(ofdm, modesOf({12, 48}));
        check(carrierModeProblem(both, 48).empty() && carrierModeProblem(both, 12).empty(), "declared together both can be sent");
        const CarrierLinkConfig given = makeCarrierLinkConfig(ofdm, modesOf({12}, need12));
        check(carrierModeProblem(given, 48).empty(), "a given K is not compared");
    }
}

// -------------------------------------------------------------------------
void testFactoryRefusals() {
    std::printf("[factory refusals]\n");
    std::set<std::string> sentences;
    auto refuse = [&](const char* name, const OFDMParams& o, const CarrierModes& m) {
        std::string why;
        check(throwsA<std::invalid_argument>([&] { makeCarrierLinkConfig(o, m); }, &why),
              std::string(name) + " is refused");
        std::printf("  %s: %s\n", name, why.c_str());
        check(!why.empty() && sentences.insert(why).second, std::string(name) + " has its own sentence");
    };
    refuse("no mode", fft64(), modesOf({}));
    refuse("undefined mode", fft64(), modesOf({200}));
    refuse("K = 1", fft64(), modesOf({48}, 1));
    refuse("K = 17", fft64(), modesOf({48}, 17));
    {
        OFDMParams narrow = mk(256, 8000);
        narrow.explicit_runs = {run(-4, 9)};
        refuse("9 carriers", narrow, modesOf({48}));
    }
    {
        OFDMParams few = mk(64, 12000, 8, 32);
        refuse("fewer than 8 pilots", few, modesOf({48}));
    }
    refuse("a symbol under 1.25 ms", mk(256, 300000), modesOf({48}));
    refuse("a cyclic prefix over half the FFT size", mk(64, 12000, 40), modesOf({48}));
    refuse("an FFT size that is not a power of two", mk(96, 12000, 12), modesOf({48}));
}

// -------------------------------------------------------------------------
void testTransmitterStubs() {
    std::printf("[transmitter]\n");
    const CarrierLinkConfig c = makeCarrierLinkConfig(fft64(), modesOf({48}));
    CarrierTx tx(c);
    const uint8_t data[4] = {1, 2, 3, 4};
    check(tx.push(0, data, sizeof data), "push");
    check(tx.queuedBytes() > 0, "queued");
    checkEq(tx.mode(), 48, "mode");
    ComplexBuf out;
    check(tx.pendingMode() == -1 && tx.pendingSuperframe() == 0, "nothing pending");
    check(tx.setMode(12) && tx.mode() == 12 && tx.pendingMode() == -1, "setMode before the first frame applies");
    check(!tx.setMode(255) && tx.mode() == 12, "an undefined mode is refused");
    check(!tx.restart({1, 1}, -1), "restart off the preamble grid is refused");
    check(tx.restart({3, 0}, -1) && tx.superframe() == 3 && tx.frameCounter() == 0 && tx.mode() == 12 &&
              tx.stats().restarts == 1,
          "restart");
    tx.markDiscontinuity();
    check(tx.superframe() == 3 && tx.frameCounter() == 0 && tx.nextFrameHasPreamble(),
          "a hole on a preamble slot leaves the position");
    check(out.empty() && tx.stats().frames == 0, "nothing was sent");
    tx.reset();
    checkEq(tx.queuedBytes(), 0, "reset empties the queue");
}

}  // namespace

int main() {
    try {
        testPlans();
        testModesAndSeed();
        testTooLongToTuneIn();
        testAlteredFields();
        testRefusedModes();
        testPreambleNeed();
        testFactoryRefusals();
        testTransmitterStubs();
    } catch (const std::exception& e) {
        std::printf("  FAIL: unexpected exception: %s\n", e.what());
        ++g_failures;
    }
    std::printf(g_failures == 0 ? "carrier_air_config_test: all checks passed\n"
                                : "carrier_air_config_test: %d checks FAILED\n",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
