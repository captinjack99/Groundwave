/**
 * @file air_frame_test.cpp
 * @brief Frame arithmetic of the stream air interface (air_frame.hpp): frame
 *        length by rule and its refusals, the period grid and its shortening
 *        thresholds, the interleaver class and parameters, tune-in and
 *        transmitter-start positions, burst length, the preamble interval,
 *        and the net rates, on the five reference plans, with the values of
 *        the design's golden vectors.
 */
#include "air_frame.hpp"

#include "link_frame.hpp"
#include "ofdm.hpp"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what); }
}

void checkEq(uint64_t got, uint64_t want, const std::string& what) {
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: %s: got %" PRIu64 ", want %" PRIu64 "\n", what.c_str(), got, want);
    }
}

void checkNear(double got, double want, double tol, const std::string& what) {
    if (!(std::fabs(got - want) <= tol)) {
        ++g_failures;
        std::printf("  FAIL: %s: got %.4f, want %.4f (tolerance %.3f)\n", what.c_str(), got, want, tol);
    }
}

struct RefPlan {
    const char* name;
    OFDMParams  ofdm;
    AirPlan     plan;
    // expected frame, superframe, and preamble interval
    uint64_t S, SD, Nsf;
    uint32_t P_pre;
    uint64_t pad;    // pad samples of the padded preamble, 0 where the plan is not listed
};

std::vector<RefPlan> makePlans() {
    OFDMParams fft64;  fft64.fft_size = 64;  fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb;    ssb.fft_size = 256;   ssb.sample_rate = 8000;
    CarrierRun run;    run.first_freq = -38; run.count = 77;
    ssb.explicit_runs = {run};
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams def;    // FFT 256 at 48 kHz
    OFDMParams fft1k;  fft1k.fft_size = 1024; fft1k.sample_rate = 48000;
    std::vector<RefPlan> v;
    auto add = [&](const char* n, const OFDMParams& o, uint64_t S, uint64_t SD, uint64_t Nsf,
                   uint32_t P_pre, uint64_t pad) {
        RefPlan r{n, o, airPlanFromOfdm(o), S, SD, Nsf, P_pre, pad};
        v.push_back(r);
    };
    add("FFT 64 at 12 kHz",   fft64,  59, 2655, 169920, 4, 56);
    add("SSB FFT 256 at 8 kHz", ssb,  41, 2665, 170560, 1, 224);
    add("FFT 128 at 24 kHz",  fft128, 28, 2716, 173824, 8, 112);
    add("FFT 256 at 48 kHz",  def,    17, 3349, 214336, 8, 224);
    add("FFT 1024 at 48 kHz", fft1k,   5, 4005, 256320, 8, 0);
    return v;
}

const uint8_t kM48 = 48;
const uint8_t kM12 = 12;

std::string tag(const RefPlan& p, int mode, const char* what) {
    return std::string(p.name) + " mode " + std::to_string(mode) + ": " + what;
}

// Checks that a section adds for itself; main runs them.
std::vector<void (*)(const std::vector<RefPlan>&)>& liveChecks() {
    static std::vector<void (*)(const std::vector<RefPlan>&)> v;
    return v;
}

// -------------------------------------------------------------------------
void testFrameRule(const std::vector<RefPlan>& plans) {
    std::printf("[frame rule: vector 1]\n");
    const uint64_t D[5] = {45, 65, 97, 197, 801};
    const uint64_t frame_ms[5] = {354, 1476, 168, 102, 120};
    for (size_t i = 0; i < plans.size(); ++i) {
        const RefPlan& p = plans[i];
        checkEq(p.plan.data_cells, D[i], std::string(p.name) + ": data cells from the real allocation");
        const AirFrame f = airFrame(p.plan);
        check(f.ok, (std::string(p.name) + ": frame accepted").c_str());
        checkEq(f.symbols, p.S, std::string(p.name) + ": S");
        checkEq(f.cells_per_frame, p.SD, std::string(p.name) + ": S x D");
        checkEq(f.superframe_cells, p.Nsf, std::string(p.name) + ": N_sf");
        checkEq(f.frame_samples * 1000 / p.plan.sample_rate, frame_ms[i], std::string(p.name) + ": frame ms");
        check(f.frame_samples * 1000 % p.plan.sample_rate == 0, "frame is a whole number of ms");
    }
    // The rule is exact at a quotient that lies on an integer: 0.1 s is 15 symbols of 6.667 ms
    // and 30 symbols of 3.333 ms.
    {
        AirPlan a{64, 8, 10800, 2624};     // Ls = 72 samples, 0.1 s = 1080 samples = 15 symbols
        const AirFrame f = airFrame(a);
        checkEq(f.symbols, 15, "exact quotient 15 symbols (not 16)");
        AirPlan b{64, 8, 21600, 2624};     // 2160 samples = 30 symbols
        checkEq(airFrame(b).symbols, 30, "exact quotient 30 symbols");
    }

    std::printf("[frame rule: one refused plan for each bound]\n");
    {
        // Bound 1: S = 1 (a symbol of 144 ms and 2700 data cells).
        const AirFrame f = airFrame(AirPlan{1024, 128, 8000, 2700});
        checkEq(f.symbols, 1, "bound 1 plan has S = 1");
        check(!f.ok && !f.reason.empty() && f.reason.find("at least 2 symbols") != std::string::npos,
              "S < 2 refused with a sentence");
        // Bound 2: a frame longer than 12 s (59 symbols of 576 ms).
        const AirFrame g = airFrame(AirPlan{1024, 128, 2000, 45});
        check(g.symbols >= 2 && g.frame_samples > 12ull * 2000, "bound 2 plan has a frame over 12 s");
        check(!g.ok && g.reason.find("12 s") != std::string::npos && g.reason.find("45 data carriers") != std::string::npos,
              "a frame over 12 s refused, naming its data carriers");
        // Bound 3: more than 65535 codewords of 180 cells a superframe (64 S D > 65535 x 180).
        const AirFrame h = airFrame(AirPlan{4096, 512, 192000, 100000});
        check(h.symbols >= 2 && h.frame_samples <= 12ull * 192000 && h.cells_per_frame > 184317,
              "bound 3 plan only breaks the codeword count");
        check(!h.ok && h.reason.find("65535") != std::string::npos, "too many codewords refused");
        // The edge: at most 184,317 cells a frame. This plan has 5 symbols a frame, so 36,863 data
        // carriers (184,315 cells) fit and 36,864 (184,320 cells) do not.
        const AirFrame e0 = airFrame(AirPlan{4096, 512, 192000, 36863});
        const AirFrame e1 = airFrame(AirPlan{4096, 512, 192000, 36864});
        check(e0.symbols == 5 && e0.ok && e0.cells_per_frame == 184315, "just under the codeword bound accepted");
        check(e1.symbols == 5 && !e1.ok && e1.cells_per_frame == 184320, "just over the codeword bound refused");
        // A plan with no carriers is refused, not divided by.
        check(!airFrame(AirPlan{256, 32, 48000, 0}).ok, "no data cells refused");
    }

    std::printf("[cell index]\n");
    for (const RefPlan& p : plans) {
        const AirFrame f = airFrame(p.plan);
        const uint64_t S = f.symbols, D2 = p.plan.data_cells;
        checkEq(airCellIndex(S, D2, 1, 0, 0), f.cells_per_frame, std::string(p.name) + ": frame 1 starts at S D");
        const uint64_t qs[4] = {0, f.cells_per_frame - 1, f.cells_per_frame, f.superframe_cells - 1};
        for (uint64_t q : qs) {
            const AirCell c = airCellOfIndex(S, D2, q);
            checkEq(airCellIndex(S, D2, c.frame, c.symbol, c.carrier), q, std::string(p.name) + ": index round trip");
        }
        const AirCell last = airCellOfIndex(S, D2, f.superframe_cells - 1);
        check(last.frame == 63 && last.symbol == S - 1 && last.carrier == D2 - 1, "last cell is (63, S-1, D-1)");
    }
}

// Cells and payload bytes of a codeword of every defined mode.
struct RecordedMode { int mode; uint32_t C, B_full; };
const RecordedMode kRecordedModes[] = {
    {0, 8640, 113}, {1, 4320, 113}, {2, 4320, 113}, {3, 2160, 113},
    {4, 2160, 113}, {5, 2250, 146}, {6, 2160, 158}, {7, 2160, 180},
    {8, 1080, 113}, {9, 1125, 146}, {10, 1080, 158}, {11, 1080, 180},
    {12, 540, 113}, {13, 563, 146}, {14, 540, 158}, {15, 540, 180},
    {16, 563, 203}, {17, 540, 203}, {18, 360, 113}, {19, 375, 146},
    {20, 360, 158}, {21, 360, 180}, {22, 375, 203}, {23, 360, 203},
    {24, 405, 232}, {25, 450, 265}, {26, 270, 158}, {27, 270, 180},
    {28, 282, 203}, {29, 270, 203}, {30, 304, 232}, {31, 338, 265},
    {32, 216, 158}, {33, 216, 180}, {34, 225, 203}, {35, 216, 203},
    {36, 243, 232}, {37, 270, 265}, {38, 180, 158}, {39, 180, 180},
    {40, 188, 203}, {41, 180, 203}, {42, 203, 232}, {43, 225, 265},
    {48, 2112, 60}, {49, 1056, 60}, {50, 2160, 84}, {51, 1080, 84},
};

// -------------------------------------------------------------------------
void testModeInfo() {
    std::printf("[per-mode quantities]\n");
    const AirModeInfo m48 = airModeInfo(48);
    check(m48.defined, "mode 48 defined");
    checkEq(m48.n_tx, 2112, "m48 n_tx"); checkEq(m48.k, 528, "m48 k"); checkEq(m48.p0, 0, "m48 p0");
    checkEq(m48.bps, 1, "m48 bps"); checkEq(m48.r, 1, "m48 r"); checkEq(m48.C, 2112, "m48 C");
    checkEq(m48.B_full, 60, "m48 B_full"); checkEq(m48.c_m, 4, "m48 c_m");
    const AirModeInfo m12 = airModeInfo(12);
    checkEq(m12.n_tx, 2160, "m12 n_tx"); checkEq(m12.k, 1080, "m12 k"); checkEq(m12.p0, 0, "m12 p0");
    checkEq(m12.bps, 4, "m12 bps"); checkEq(m12.C, 540, "m12 C");
    checkEq(m12.B_full, 113, "m12 B_full"); checkEq(m12.c_m, 1, "m12 c_m");
    check(m12.rs_outer && !m48.rs_outer, "outer code on mode 12, not on mode 48");
    const AirModeInfo m0 = airModeInfo(0);
    checkEq(m0.C, 8640, "m0 C (BPSK 1/2 x 4)"); checkEq(m0.r, 4, "m0 r");
    check(airModeInfo(50).p0 > 0 && airModeInfo(51).p0 > 0, "LowRate 1/3 modes puncture leading information");
    check(!airModeInfo(44).defined && !airModeInfo(52).defined && !airModeInfo(63).defined,
          "undefined modes are refused");

    // Over the whole table: C and B_full are the recorded ones, and the
    // shortest codeword is the constant the superframe bound uses.
    uint64_t Cmin = ~0ull;
    int Cmin_mode = -1;
    int defined = 0;
    size_t row = 0;
    for (int m = 0; m < 64; ++m) {
        const AirModeInfo i = airModeInfo(static_cast<uint8_t>(m));
        if (!i.defined) continue;
        ++defined;
        if (i.C < Cmin) { Cmin = i.C; Cmin_mode = m; }
        const bool listed = row < sizeof kRecordedModes / sizeof kRecordedModes[0] && kRecordedModes[row].mode == m;
        check(listed, "every defined mode has a recorded row, in order");
        if (listed) {
            checkEq(i.C, kRecordedModes[row].C, "mode " + std::to_string(m) + ": C against the recorded value");
            checkEq(i.B_full, kRecordedModes[row].B_full,
                    "mode " + std::to_string(m) + ": B_full against the recorded value");
            ++row;
        }
    }
    checkEq(row, sizeof kRecordedModes / sizeof kRecordedModes[0], "every recorded row is a defined mode");
    checkEq(static_cast<uint64_t>(defined), kLinkModeDefinedCount, "every defined mode has info");
    checkEq(Cmin, kAirMinCodewordCells, "the shortest codeword of the table is the constant of the superframe bound");
    checkEq(static_cast<uint64_t>(Cmin_mode), 38, "the shortest codeword is mode 38 (4096-QAM 2/3)");
    checkEq(airModeInfo(43).C, 225, "4096-QAM 9/10 has 225 cells");
}

// -------------------------------------------------------------------------
struct Grid {
    uint64_t F, L; AirTail tail; uint64_t Delta, C_sh, rep, B_sh;
};

void checkPeriod(const AirPeriod& p, const Grid& g, const std::string& what, bool full_tuple) {
    check(p.ok, (what + ": accepted").c_str());
    checkEq(p.F, g.F, what + ": F");
    checkEq(p.L, g.L, what + ": L");
    check(p.tail == g.tail, (what + ": tail kind").c_str());
    if (full_tuple) {
        checkEq(p.Delta, g.Delta, what + ": Delta");
        checkEq(p.C_sh, g.C_sh, what + ": C_sh");
        checkEq(p.repetition_cells, g.rep, what + ": repetition cells");
        checkEq(p.B_sh, g.B_sh, what + ": B_sh");
    }
}

void testGrid(const std::vector<RefPlan>& plans) {
    std::printf("[period geometry: vector 3]\n");
    const AirModeInfo m48 = airModeInfo(48), m12 = airModeInfo(12);
    const Grid g48[5] = {{80, 960, AirTail::Repeat, 0, 0, 960, 0},
                         {80, 1600, AirTail::Repeat, 0, 0, 1600, 0},
                         {82, 640, AirTail::Repeat, 0, 0, 640, 0},
                         {101, 1024, AirTail::Repeat, 0, 0, 1024, 0},
                         {121, 768, AirTail::Repeat, 0, 0, 768, 0}};
    const Grid g12[5] = {{314, 360, AirTail::Shortened, 720, 360, 0, 23},
                         {315, 460, AirTail::Shortened, 320, 460, 0, 73},
                         {321, 484, AirTail::Shortened, 224, 484, 0, 85},
                         {396, 496, AirTail::Shortened, 176, 496, 0, 91},
                         {474, 360, AirTail::Shortened, 720, 360, 0, 23}};
    for (size_t i = 0; i < plans.size(); ++i) {
        const AirFrame f = airFrame(plans[i].plan);
        checkPeriod(airPeriod(m48, f.superframe_cells), g48[i], tag(plans[i], 48, "superframe"), true);
        checkPeriod(airPeriod(m12, f.superframe_cells), g12[i], tag(plans[i], 12, "superframe"), true);
    }
    // The switch: one period of P_pre frames.
    {
        const uint32_t pp[5] = {4, 1, 8, 8, 8};
        for (size_t i = 0; i < plans.size(); ++i) {
            const AirPreamble pre = airPreamble(plans[i].plan, 2);
            checkEq(pre.P_pre, pp[i], std::string(plans[i].name) + ": P_pre");
            const AirFrame f = airFrame(plans[i].plan);
            const AirRestart r = airRestart(f, 13 % 64, true, pre.P_pre);
            checkEq(r.frames, pp[i], std::string(plans[i].name) + ": restart period frames");
            check(r.f_r % pp[i] == 0, "f_r is a multiple of P_pre");
            for (uint8_t m : {kM48, kM12}) {
                const AirPeriod p = airPeriod(airModeInfo(m), r.N);
                check(p.ok && p.F >= 1, (tag(plans[i], m, "a restart period holds a full codeword")).c_str());
                checkEq(p.F * airModeInfo(m).C + p.L, r.N, tag(plans[i], m, "F C + L = N"));
            }
        }
        checkPeriod(airPeriod(m48, 8 * 3349), Grid{12, 1448, AirTail::Repeat, 0, 0, 1448, 0},
                    "FFT 256 mode 48, 8-frame period", true);
        checkPeriod(airPeriod(m12, 1 * 2665), Grid{4, 505, AirTail::Shortened, 144, 504, 1, 95},
                    "SSB mode 12, 1-frame period", true);
        checkPeriod(airPeriod(m48, 4 * 2655), Grid{5, 60, AirTail::Repeat, 0, 0, 60, 0},
                    "FFT 64 mode 48, 4-frame period", true);
    }
    // The 16-bit codeword number: 65,535 codewords fit, 65,536 do not.
    check(airPeriod(m48, 65535ull * 2112).ok, "65535 codewords of a period are accepted");
    check(!airPeriod(m48, 65536ull * 2112).ok, "65536 codewords of a period are refused");
    // A superframe without the switch is one restart point.
    {
        const AirFrame f = airFrame(plans[3].plan);
        const AirRestart r = airRestart(f, 37, false, 8);
        check(r.ok && r.f_r == 0 && r.frames == 64 && r.N == f.superframe_cells && r.Q_r == 0, "default restart is the superframe");
        check(!airRestart(f, 64, false, 8).ok, "frame counter 64 refused");
        check(!airRestart(f, 3, true, 3).ok && !airRestart(f, 3, true, 0).ok && !airRestart(f, 3, true, 128).ok,
              "a preamble interval that is not a power of two dividing 64 is refused");
    }

    std::printf("[threshold edges: vector 4]\n");
    {
        // Mode 48.
        AirPeriod a = airTailForLeftover(m48, 1719, true);
        check(a.tail == AirTail::Repeat && a.repetition_cells == 1719, "m48 L = 1719 repeats");
        a = airTailForLeftover(m48, 1720, true);
        check(a.tail == AirTail::Shortened, "m48 L = 1720 shortens");
        checkEq(a.Delta, 392, "m48 L = 1720 Delta"); checkEq(a.B_sh, 11, "m48 L = 1720 B_sh");
        a = airTailForLeftover(m12, 337, true);
        check(a.tail == AirTail::Repeat, "m12 L = 337 repeats");
        a = airTailForLeftover(m12, 338, true);
        check(a.tail == AirTail::Shortened, "m12 L = 338 shortens");
        checkEq(a.Delta, 808, "m12 L = 338 Delta"); checkEq(a.B_sh, 12, "m12 L = 338 B_sh");
        // No full codeword and too short to shorten: filler.
        a = airTailForLeftover(m48, 1000, false);
        check(a.tail == AirTail::Filler && a.filler_cells == 1000, "no full codeword and short: filler");
    }
    // Every defined mode, at its own two edge values. The edge is derived from the mode's own n_tx and k:
    // the most bits that may be removed is the larger multiple of 8 within a quarter of the
    // information and within k - p0; the word must fit in L cells.
    {
        const double table_rate[] = {0.25, 0.5, 0.6, 2.0 / 3.0, 0.75, 0.8, 5.0 / 6.0, 8.0 / 9.0, 0.9};
        const double table_x[]    = {0.8125, 0.625, 0.55, 0.5, 0.4375, 0.4, 0.375, 1.0 / 3.0, 0.325};
        int table_hits[9] = {0};
        int modes = 0;
        for (int m = 0; m < 64; ++m) {
            const AirModeInfo i = airModeInfo(static_cast<uint8_t>(m));
            if (!i.defined) continue;
            ++modes;
            const uint64_t d_quarter = 8 * ((3 * i.k) / 32);
            const uint64_t d_parity  = 8 * ((i.k - i.p0) / 8);
            const uint64_t dmax = std::min(d_quarter, d_parity);
            // smallest L (a whole number of copies' cells) with n_tx - floor(L / r) bps <= dmax
            const uint64_t need = i.n_tx > dmax ? (i.n_tx - dmax + i.bps - 1) / i.bps : 0;
            const uint64_t edge = need * i.r;
            const std::string who = "mode " + std::to_string(m);
            // scan
            uint64_t first = 0;
            for (uint64_t L = 1; L < i.C; ++L) {
                if (airTailForLeftover(i, L, true).tail == AirTail::Shortened) { first = L; break; }
            }
            // the edge is where the shortened word first fits, unless the outer code or the
            // payload refuses a word that short
            const bool derived_ok = (first == edge) || (first > edge);
            check(derived_ok, (who + ": no shortening below the derived edge").c_str());
            if (first != edge)
                std::printf("  note: %s: shortening starts at L = %" PRIu64 ", the quarter/parity edge is %" PRIu64 "\n",
                            who.c_str(), first, edge);
            check(first > 0, (who + ": shortens before a whole codeword").c_str());
            if (first > 0) {
                check(airTailForLeftover(i, first - 1, true).tail == AirTail::Repeat, (who + ": repeats one cell below its edge").c_str());
                const AirPeriod s = airTailForLeftover(i, first, true);
                check(s.B_sh >= 1 && s.Delta <= i.k - i.p0 && 4 * s.Delta <= 3 * i.k, (who + ": shortened word valid at its edge").c_str());
                // above the edge it keeps shortening, and never repeats while there is room to shorten
                for (uint64_t L = first; L < i.C; L += (i.C / 50 + 1))
                    check(airTailForLeftover(i, L, true).tail == AirTail::Shortened, (who + ": shortens above its edge").c_str());
                // against the leftover-share table for r = 1, p0 = 0
                if (i.r == 1 && i.p0 == 0) {
                    const double R = static_cast<double>(i.k) / static_cast<double>(i.n_tx);
                    for (int t = 0; t < 9; ++t)
                        if (std::fabs(R - table_rate[t]) < 0.002) {
                            ++table_hits[t];
                            checkNear(static_cast<double>(first) / static_cast<double>(i.C), table_x[t], 0.02,
                                      who + ": edge share against the threshold table");
                        }
                }
            }
        }
        checkEq(static_cast<uint64_t>(modes), kLinkModeDefinedCount, "edges checked on every defined mode");
        for (int t = 0; t < 9; ++t) check(table_hits[t] > 0, "every tabulated rate met by a mode");
    }
}

// -------------------------------------------------------------------------
void testInterleaver(const std::vector<RefPlan>& plans) {
    std::printf("[class and parameters: vector 7]\n");
    struct Row { int plan; uint8_t mode; uint64_t T_il; bool robust; uint64_t K_b; uint64_t S_m, B_c, P, D_il; double delay_sym; };
    const Row rows[10] = {
        {0, 48, 765,  true,  0, 59, 2, 1992, 1992, 138.1},
        {0, 12, 765,  true,  0, 17, 2, 574,  574,  36.8},
        {1, 48, 195,  true,  0, 41, 2, 2000, 2000, 95.8},
        {1, 12, 195,  true,  0, 11, 2, 538,  538,  24.9},
        {2, 48, 1649, true,  0, 28, 2, 2038, 2038, 64.6},
        {2, 12, 1649, false, 3, 0, 0, 0, 0, 33.4},
        {3, 48, 3349, true,  0, 17, 2, 2512, 2512, 34.2},
        {3, 12, 3349, false, 6, 0, 0, 0, 0, 32.9},
        {4, 48, 4005, true,  0, 5, 2, 3004, 3004, 9.02},
        {4, 12, 4005, false, 7, 0, 0, 0, 0, 9.44}};
    for (const Row& r : rows) {
        const RefPlan& p = plans[r.plan];
        const AirModeInfo m = airModeInfo(r.mode);
        const std::string w = tag(p, r.mode, "");
        const AirInterleaver il = airInterleaver(p.plan, m, AirFraming::Broadcast);
        check(il.ok, (w + "interleaver accepted").c_str());
        checkEq(il.T_il, r.T_il, w + "T_il");
        check(il.robust == r.robust, (w + "class").c_str());
        if (r.robust) {
            check(il.kind == AirInterleaverKind::Convolutional, (w + "convolutional").c_str());
            checkEq(il.conv.S_m, r.S_m, w + "S_m"); checkEq(il.conv.B_c, r.B_c, w + "B_c");
            checkEq(il.conv.P, r.P, w + "P"); checkEq(il.conv.D_il, r.D_il, w + "D_il");
            check(il.conv.divides_superframe, (w + "B_c divides 64").c_str());
        } else {
            check(il.kind == AirInterleaverKind::Block, (w + "block").c_str());
            checkEq(il.K_b, r.K_b, w + "K_b");
        }
        checkNear(airCellsToSymbols(p.plan, il.delay_cells), r.delay_sym, 0.06, w + "delay in symbols (4.3)");
        // a burst is per-codeword on every mode
        const AirInterleaver bi = airInterleaver(p.plan, m, AirFraming::Burst);
        check(bi.ok && bi.kind == AirInterleaverKind::Block && bi.K_b == 1 && !bi.robust && bi.delay_cells == 2 * m.C,
              (w + "burst: blocks of one codeword").c_str());
    }
    // Mode 48 on the plan's S is S_m; mode 12 has its own, as today's rule gives.
    for (const RefPlan& p : plans)
        checkEq(airConvParams(p.plan, airModeInfo(48)).S_m, p.S, std::string(p.name) + ": S_m of mode 48 is S");
    // Delay in seconds, hand check: default plan mode 48 is 205 ms.
    {
        const AirInterleaver il = airInterleaver(plans[3].plan, airModeInfo(48), AirFraming::Broadcast);
        checkNear(airCellsToSeconds(plans[3].plan, il.delay_cells) * 1000.0, 205.0, 0.7, "default plan mode 48 delay ms");
    }
    // Block lengths: the default plan at mode 12, K_b = 6.
    {
        const AirModeInfo m12 = airModeInfo(12);
        const AirFrame f = airFrame(plans[3].plan);
        const std::vector<uint64_t> bl = airBlockLengths(f.superframe_cells, 6, m12.C);
        checkEq(bl.size(), 67, "FFT 256 mode 12 superframe: 66 blocks and a tail block");
        checkEq(bl.front(), 3240, "first block length"); checkEq(bl[65], 3240, "block 65");
        checkEq(bl.back(), 496, "the last block is the 496-cell tail alone");
        uint64_t sum = 0; for (uint64_t x : bl) sum += x;
        checkEq(sum, f.superframe_cells, "blocks cover the period");
        checkEq(airBlockSeed(0x47574C4Bu, 3240), mix32(0x47574C4Bu, 3240, 0xCE11u), "block seed");
        // FFT 128 mode 12: K_b = 3, 1620-cell blocks.
        const AirFrame f2 = airFrame(plans[2].plan);
        checkEq(airBlockLength(f2.superframe_cells, 3, 540, 0), 1620, "FFT 128 block length");
        // two-way: one codeword a block, a tail block of its own
        const AirPeriod pd = airPeriod(m12, 42 * 197);
        const std::vector<uint64_t> bb = airBlockLengths(pd.N, 1, m12.C);
        checkEq(bb.size(), pd.F + 1, "per-codeword blocks plus the tail block");
        checkEq(bb.back(), pd.L, "tail block holds the leftover");
    }
    // Convolutional mapping: default plan mode 48.
    {
        checkEq(airConvChannelPosition(1, 2, 2512), 2513, "codeword 0 cell 1 at channel 2513");
        const AirCell c = airCellOfIndex(17, 197, 2513);
        check(c.frame == 0 && c.symbol == 12 && c.carrier == 149, "channel 2513 is frame 0, symbol 12, cell 149");
        for (uint64_t n = 0; n < 16; ++n)
            checkEq(airConvChannelPosition(n, 2, 2512), n + (n % 2) * 2512, "inputs 0..15");
        for (uint64_t n = 0; n < 40; ++n)
            check(airConvInputOfChannel(airConvChannelPosition(n, 2, 2512), 2, 2512) == static_cast<int64_t>(n), "channel to input round trip");
        // start-up: Q_s = 26550 on FFT 64 mode 48 (P = 1992): odd channel positions below Q_s + P carry filler
        check(airConvChannelIsStartupFiller(28541, 26550, 2, 1992), "odd channel 28541 is filler");
        check(!airConvChannelIsStartupFiller(28543, 26550, 2, 1992), "odd channel 28543 is not");
        check(!airConvChannelIsStartupFiller(28540, 26550, 2, 1992), "even channel 28540 is not");
        check(airConvChannelIsStartupFiller(1, 26550, 2, 1992), "channel 1 precedes the stream");
        // flush before a change to another mode: N = 169920 - 1992
        const AirPeriod pd = airPeriod(airModeInfo(48), 169920 - 1992);
        checkEq(pd.F, 79, "flush period F"); checkEq(pd.L, 1080, "flush period L");
        check(pd.tail == AirTail::Repeat, "flush period repeats"); checkEq(pd.payload_bytes, 4740, "flush period bytes");
    }
}

// -------------------------------------------------------------------------
void expectPos(const AirCell& c, uint64_t frame, uint32_t sym, uint32_t cell, const std::string& w) {
    check(c.frame == frame && c.symbol == sym && c.carrier == cell,
          (w + ": got (" + std::to_string(c.frame) + ", " + std::to_string(c.symbol) + ", " +
           std::to_string(c.carrier) + "), want (" + std::to_string(frame) + ", " +
           std::to_string(sym) + ", " + std::to_string(cell) + ")").c_str());
}

void testTuneIn(const std::vector<RefPlan>& plans) {
    std::printf("[tune-in: vector 13]\n");
    {
        const AirBoundary b = airTuneIn(plans[3].plan, 48, false, 8, 1);
        check(b.ok, "default plan mode 48 f = 1");
        checkEq(b.u0, 3349, "u0"); checkEq(b.index, 2, "codeword 2"); checkEq(b.u_start, 4224, "u*");
        expectPos(b.start, 1, 4, 87, "starts");
        checkEq(b.u_complete, 8847, "complete cell");
        expectPos(b.complete, 2, 10, 179, "complete");
    }
    {
        const AirBoundary b = airTuneIn(plans[0].plan, 12, false, 4, 5);
        check(b.ok, "FFT 64 mode 12 f = 5");
        checkEq(b.u0, 13275, "u0"); checkEq(b.index, 25, "codeword 25"); checkEq(b.u_start, 13500, "u*");
        expectPos(b.start, 5, 5, 0, "starts");
        checkEq(b.u_complete, 14613, "complete cell");
        expectPos(b.complete, 5, 29, 33, "complete");
    }
    {
        const AirBoundary b = airTuneIn(plans[3].plan, 12, false, 8, 1);
        check(b.ok && b.kind == AirInterleaverKind::Block, "default plan mode 12 f = 1 is a block");
        checkEq(b.u0, 3349, "u0"); checkEq(b.index, 2, "block 2"); checkEq(b.u_start, 6480, "u*");
        expectPos(b.start, 1, 15, 176, "starts");
        checkEq(b.u_complete, 9719, "complete cell");
        expectPos(b.complete, 2, 15, 66, "complete");
    }
    {
        const AirBoundary b = airTuneIn(plans[3].plan, 48, true, 8, 13);
        check(b.ok, "switch, default plan mode 48 f = 13");
        checkEq(b.restart.f_r, 8, "f_r"); checkEq(b.u0, 16745, "u0"); checkEq(b.index, 8, "codeword 8");
        checkEq(b.u_start, 16896, "u*");
        expectPos(b.start, 13, 0, 151, "starts");
        checkEq(b.u_complete, 21519, "complete cell");
        expectPos(b.complete, 14, 7, 46, "complete");
    }
    // A frame after the last codeword start of the period names the next period's first codeword:
    // with the switch (8-frame periods of 26,792 cells, 12 codewords), frame 15 starts at cell 23,443,
    // past the last codeword start at 23,232.
    {
        const AirBoundary b = airTuneIn(plans[3].plan, 48, true, 8, 15);
        check(b.ok && b.next_period && b.index == 0, "frame 15 is past the last codeword start of its period");
        checkEq(b.u0, 23443, "u0"); checkEq(b.u_start, 26792, "next period starts at N");
        expectPos(b.start, 16, 0, 0, "next period's first cell");
        checkEq(b.filler_cells, 26792 - 23443, "cells to wait");
    }
    // The last full codeword before a repeated tail completes at the period's last cell:
    // frame 63 (u0 = 210,987) tunes to codeword 100, whose tail arrives at cell 214,335.
    {
        const AirBoundary b = airTuneIn(plans[3].plan, 48, false, 8, 63);
        check(b.ok && b.index == 100 && !b.next_period, "frame 63 tunes to the last full codeword");
        checkEq(b.u_start, 211200, "codeword 100 starts at 211,200");
        checkEq(b.u_complete, 214335 + 2512, "complete at the period's last cell plus the interleaver delay");
    }
    std::printf("[transmitter start: vector 14]\n");
    {
        const AirBoundary b = airTxStart(plans[0].plan, 48, false, 4, 10);
        check(b.ok, "FFT 64 mode 48 starts at f = 10");
        checkEq(b.u0, 26550, "u0"); checkEq(b.index, 13, "next codeword"); checkEq(b.u_start, 27456, "at 27456");
        expectPos(b.start, 10, 20, 6, "position");
        checkEq(b.filler_cells, 906, "filler cells before it");
    }
    // A start exactly on a codeword boundary needs no filler.
    {
        const AirBoundary b = airTxStart(plans[0].plan, 48, false, 4, 0);
        check(b.ok && b.filler_cells == 0 && b.index == 0 && b.u_start == 0, "a start at f = 0 has no filler");
    }
    // Default plan mode 8: 198 full codewords in blocks of 3, so block 66 holds the repeated tail
    // alone. A transmitter that starts at frame 63 (cell 210,987, past the start of block 65) sends
    // filler to the end of the period; a receiver there still names block 66.
    {
        const AirBoundary b = airTxStart(plans[3].plan, 8, false, 8, 63);
        check(b.ok && b.kind == AirInterleaverKind::Block, "default plan mode 8 is a block");
        check(b.next_period, "a first block of repetition cells only is not sent");
        checkEq(b.index, 0, "block 0 of the next period"); checkEq(b.u0, 210987, "u0");
        checkEq(b.u_start, 214336, "at the end of the period");
        expectPos(b.start, 64, 0, 0, "position");
        checkEq(b.filler_cells, 214336 - 210987, "filler to the end of the period");
        const AirBoundary r = airTuneIn(plans[3].plan, 8, false, 8, 63);
        check(r.ok && !r.next_period && r.index == 66, "a receiver at frame 63 names block 66");
    }
    // Mode 12 on the same plan has a shortened tail word in block 66: that block is sent.
    {
        const AirBoundary b = airTxStart(plans[3].plan, 12, false, 8, 63);
        check(b.ok && !b.next_period && b.index == 66, "a last block with a shortened word is sent");
        checkEq(b.u_start, 213840, "block 66 starts at 213,840");
    }
    check(!airTuneIn(plans[0].plan, 44, false, 4, 0).ok, "tune-in with an undefined mode is refused");
    check(!airTuneIn(AirPlan{1024, 128, 8000, 2700}, 48, false, 4, 0).ok, "tune-in on a refused plan is refused");
}

// -------------------------------------------------------------------------
void testBurst(const std::vector<RefPlan>& plans) {
    std::printf("[burst length: vector 16]\n");
    const AirPlan& dp = plans[3].plan;
    const AirBurst b = airBurstFor(dp, 48, 204, AirBurstFloor::PilotWord);
    check(b.ok, "a 204-byte message fits a burst");
    checkEq(b.n_sym, 42, "N_sym"); checkEq(b.N, 8274, "N");
    checkEq(b.period.F, 3, "F"); checkEq(b.period.L, 1938, "L"); checkEq(b.period.Delta, 176, "Delta");
    checkEq(b.period.B_sh, 38, "B_sh"); checkEq(b.period.C_sh, 1936, "C_sh");
    checkEq(b.period.repetition_cells, 2, "repetition cells");
    check(b.period.tail == AirTail::Shortened, "shortened tail");
    checkEq(b.capacity_bytes, 218, "capacity"); checkEq(b.frames, 3, "frames of the burst");
    checkEq(b.last_frame_symbols, 42 - 2 * 17, "last frame symbols");
    const AirBurst c = airBurst(dp, 48, 41, AirBurstFloor::PilotWord);
    check(c.ok, "41 symbols is a legal length");
    checkEq(c.period.L, 1741, "N_sym = 41: L"); checkEq(c.period.Delta, 376, "N_sym = 41: Delta");
    checkEq(c.period.B_sh, 13, "N_sym = 41: B_sh"); checkEq(c.capacity_bytes, 193, "N_sym = 41 capacity");
    check(c.capacity_bytes < 204, "N_sym = 41 is refused for 204 bytes (capacity 193 < 204)");
    // the shortest bursts
    const uint64_t nmin[4] = {47, 41, 22, 11};
    const AirBurstFloor fl[4] = {AirBurstFloor::PilotWord, AirBurstFloor::OneFrame, AirBurstFloor::PilotWord, AirBurstFloor::PilotWord};
    for (int i = 0; i < 4; ++i)
        checkEq(airBurstMinSymbols(plans[i].plan, airFrame(plans[i].plan), fl[i]), nmin[i], std::string(plans[i].name) + ": N_min");
    check(!airBurst(dp, 48, 10, AirBurstFloor::PilotWord).ok, "a burst under N_min is refused");
    check(!airBurst(dp, 48, 64 * 17 + 1, AirBurstFloor::PilotWord).ok, "a burst over 64 frames is refused");
    check(airBurst(dp, 48, 64 * 17, AirBurstFloor::PilotWord).ok, "a burst of 64 frames is allowed");
    // a message too long for the longest burst
    {
        const AirBurst big = airBurstFor(dp, 48, 1000000, AirBurstFloor::PilotWord);
        check(!big.ok && big.reason.find("more bursts") != std::string::npos, "an over-long message is refused");
        check(!airBurstFor(dp, 48, 0, AirBurstFloor::PilotWord).ok, "an empty message is refused");
    }
    // Monotone: a longer message never gets a shorter burst.
    {
        uint64_t prev = 0;
        for (uint64_t m = 1; m < 3000; m += 37) {
            const AirBurst x = airBurstFor(dp, 48, m, AirBurstFloor::PilotWord);
            if (!x.ok) { check(false, "burst for a message under 3000 bytes"); break; }
            check(x.n_sym >= prev && x.capacity_bytes >= m, "burst length grows with the message");
            prev = x.n_sym;
        }
    }
}

// -------------------------------------------------------------------------
void testPreamble(const std::vector<RefPlan>& plans) {
    std::printf("[preamble interval and padded length]\n");
    const uint32_t P1[5] = {3, 1, 6, 10, 8};
    const uint64_t K48[5] = {5, 4, 3, 2, 2};
    const uint64_t padded_syms[4] = {8, 7, 6, 5};
    for (size_t i = 0; i < plans.size(); ++i) {
        const RefPlan& p = plans[i];
        const uint8_t K = linkPreambleLongSymsFor(48, p.ofdm);
        checkEq(K, K48[i], std::string(p.name) + ": K at the mode 48 floor (today's rule)");
        const AirPreamble pre = airPreamble(p.plan, K);
        check(pre.ok, "preamble accepted");
        checkEq(pre.P_1, P1[i], std::string(p.name) + ": P_1");
        checkEq(pre.P_pre, p.P_pre, std::string(p.name) + ": P_pre");
        checkEq(pre.short_block_samples, 5 * p.plan.fft_size / 2, std::string(p.name) + ": 2.5 N");
        if (p.pad) checkEq(pre.pad_samples, p.pad, std::string(p.name) + ": pad samples");
        checkEq(pre.padded_samples, (3 + K48[i]) * p.plan.symbolSamples(), std::string(p.name) + ": padded length");
        if (i < 4) checkEq(pre.padded_samples / p.plan.symbolSamples(), padded_syms[i], std::string(p.name) + ": padded symbols");
        checkEq(pre.pad_samples + pre.short_block_samples, 3 * p.plan.symbolSamples(), "pad + 2.5 N = M_sh Ls");
    }
    // The power-of-two rule on integers: P_1 against the exact exponent, for a run of values,
    // including the ones nearest a half step in log2 (11 and 12, 5 and 6, 2 and 3, 22 and 23).
    {
        // The frame lasts at least 0.1 s, so P_1 never exceeds 10. The exponents below follow the
        // definition 2^(n - 1/2) <= P_1 < 2^(n + 1/2).
        const uint32_t exact[10] = {1, 2, 4, 4, 4, 8, 8, 8, 8, 8};
        for (uint32_t p1 = 1; p1 <= 10; ++p1) {
            // fs = p1 x S x Ls with S = 59, Ls = 72, D = 45: fs / (S Ls) is the integer p1.
            AirPlan plan{64, 8, p1 * 59 * 72, 45};
            const AirFrame f = airFrame(plan);
            check(f.ok && f.symbols == 59, "constructed plan has S = 59");
            const AirPreamble pre = airPreamble(plan, 2);
            checkEq(pre.P_1, p1, "constructed P_1");
            checkEq(pre.P_pre, exact[p1 - 1], "P_pre for P_1 = " + std::to_string(p1));
        }
    }
    // A half-step in the input: fs / (S Ls) = 2.5 rounds up to 3 (as std::round does), P_pre = 4.
    {
        AirPlan plan{64, 8, static_cast<uint32_t>(5 * 59 * 72 / 2), 45};   // 5 x 59 x 36 = 10620
        const AirFrame f = airFrame(plan);
        check(f.ok && f.symbols == 59, "half-step plan has S = 59");
        const AirPreamble pre = airPreamble(plan, 2);
        checkEq(pre.P_1, 3, "2.5 rounds up to 3"); checkEq(pre.P_pre, 4, "P_pre 4");
    }
    check(!airPreamble(AirPlan{66, 8, 12000, 45}, 2).ok, "an FFT size that is not a multiple of 4 is refused");
}

// -------------------------------------------------------------------------
void testCapacity(const std::vector<RefPlan>& plans) {
    std::printf("[capacity: vector 17]\n");
    const uint64_t bytes[10] = {4800, 35505, 4800, 35668, 4920, 36358, 6060, 44839, 7260, 53585};
    // stage a default, stage a with the switch, end state (b/s), as in the design's table. The end-state
    // cell of FFT 256 mode 48 reads 7427 there and 7426.5 in its worked arithmetic (48,480 bits over
    // 6.528 s is 7426.47); the worked value is used.
    const double rate[10][3] = {{1639, 1639, 1695},   {12277, 12006, 12537},
                                {347, 278, 406.5},    {2692, 2643, 3021},
                                {3565, 3478, 3661},   {26461, 26317, 27052},
                                {7163, 6809, 7426.5}, {53001, 52359, 54950},
                                {6722, 6667, 7563},   {49616, 49385, 55818}};
    for (int i = 0; i < 10; ++i) {
        const RefPlan& p = plans[i / 2];
        const uint8_t mode = (i % 2) ? kM12 : kM48;
        const uint8_t K = linkPreambleLongSymsFor(mode, p.ofdm);
        const std::string w = tag(p, mode, "");
        const AirRate a = airNetRate(p.plan, mode, AirStage::StageA, false, K);
        const AirRate s = airNetRate(p.plan, mode, AirStage::StageA, true, K);
        const AirRate e = airNetRate(p.plan, mode, AirStage::EndState, false, K);
        check(a.ok && s.ok && e.ok, (w + "rates accepted").c_str());
        checkEq(a.payload_bytes, bytes[i], w + "stage a payload bytes a superframe");
        checkEq(e.payload_bytes, bytes[i], w + "end state payload bytes a superframe");
        std::printf("  %-20s mode %2d: stage a %.3f, with the switch %.3f, end state %.3f b/s\n", p.name,
                    static_cast<int>(mode), a.bitsPerSecond(), s.bitsPerSecond(), e.bitsPerSecond());
        checkNear(a.bitsPerSecond(), rate[i][0], 0.5001, w + "stage a default b/s");
        checkNear(s.bitsPerSecond(), rate[i][1], 0.5001, w + "stage a with the switch b/s");
        checkNear(e.bitsPerSecond(), rate[i][2], 0.5001, w + "end state b/s");
    }
    // The shown arithmetic.
    {
        const AirRate a = airNetRate(plans[0].plan, 48, AirStage::StageA, false, 5);
        checkEq(a.n_pre, 16, "FFT 64: preambles a superframe");
        checkEq(a.preamble_samples, 8 * 72, "FFT 64: padded preamble samples");
        checkEq(a.air_samples, 64 * 59 * 72 + 16 * 8 * 72, "FFT 64: air samples");   // 23.424 s at 12 kHz = 281,088
        checkEq(a.air_samples, 281088, "FFT 64: 23.424 s");
        const AirRate sw = airNetRate(plans[1].plan, 12, AirStage::StageA, true, 2);
        checkEq(sw.payload_bytes, 35008, "SSB mode 12 with the switch: 64 periods of 547 bytes");
        checkEq(airNetRate(plans[1].plan, 48, AirStage::StageA, true, 4).payload_bytes, 3840, "SSB mode 48 with the switch");
        check(!airNetRate(plans[0].plan, 48, AirStage::EndState, true, 2).ok, "end state with preamble restarts is refused");
    }
}

// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// Comparisons with the header-frame geometry and profile. Everything that
// needs them is between these two lines and registers itself: the section is
// removed whole with them. GW_AIR_FRAME_PRINT=1 also prints the recorded
// per-mode rows from the geometry.
// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
namespace frame_codec_comparison {

void testAgainstHeaderFrames(const std::vector<RefPlan>& plans) {
    std::printf("[live: frame length and codeword sizes against the header frames]\n");
    // The header frame's own length for mode 48 is the same S on every plan.
    for (const RefPlan& p : plans) {
        const LinkFrameProfile prof = linkFrameProfileFor(p.ofdm, {48}, 0.100);
        checkEq(prof.symbols, p.S, std::string(p.name) + ": the header frame of mode 48 is S");
    }
    const bool print = std::getenv("GW_AIR_FRAME_PRINT") != nullptr;
    size_t row = 0;
    for (int m = 0; m < 64; ++m) {
        if (!linkMode(static_cast<uint8_t>(m))) continue;
        LinkFrameConfig cfg;
        cfg.data_cells_per_symbol = 97;
        cfg.symbols_per_frame = 400;
        cfg.pls_copies = linkPlsCopiesFor(static_cast<uint8_t>(m));
        const LinkFrameGeometry g = linkFrameGeometry(cfg, static_cast<uint8_t>(m));
        check(g.ok, "linkFrameGeometry builds every defined mode on a long frame");
        if (print)
            std::printf("    {%d, %zu, %zu},\n", m, g.cells_per_codeword, g.payload_bytes_per_codeword);
        const bool same = row < sizeof kRecordedModes / sizeof kRecordedModes[0] && kRecordedModes[row].mode == m &&
                          kRecordedModes[row].C == g.cells_per_codeword &&
                          kRecordedModes[row].B_full == g.payload_bytes_per_codeword;
        check(print || same, "the recorded row of each mode is the header frame's");
        ++row;
    }
}

const bool kRegistered = (liveChecks().push_back(&testAgainstHeaderFrames), true);

} // namespace frame_codec_comparison
// <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

} // namespace

int main() {
    const std::vector<RefPlan> plans = makePlans();
    testModeInfo();
    for (auto f : liveChecks()) f(plans);
    testFrameRule(plans);
    testGrid(plans);
    testInterleaver(plans);
    testTuneIn(plans);
    testBurst(plans);
    testPreamble(plans);
    testCapacity(plans);
    check(kAirPreambleRestarts == false, "the preamble restart is off by default");
    if (g_failures == 0) std::printf("air_frame_test: all checks passed\n");
    else std::printf("air_frame_test: %d check(s) failed\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
