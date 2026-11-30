/**
 * @file link_pls_test.cpp
 * @brief PLS v2: word error rate against Es/N0 for 1, 2, 3, 4, 6 and 8 copies, on a
 *        flat channel and on a channel with 16 adjacent cells faded to
 *        |H| = 0.05, plus the false-accept rate on pure noise.
 *
 * Es/N0 is per BPSK cell (unit power), complex noise variance 10^(-EsN0/10).
 * On the faded channel the equalized cells of the faded stretch carry noise
 * variance sigma^2 / 0.05^2 and the receiver is told so, as it would be after
 * dividing by the channel estimate.
 *
 * Usage: link_pls_test [--full] [--out <file>]
 *   default  reduced sweep (up to 2,000 trials a point, stops a point early
 *            once 100 word errors are counted); the two gated points always
 *            run 20,000 trials
 *   --full   20,000 trials a point (same early stop at 400 errors), 0.5 dB
 *            steps; also finds the Es/N0 where each copy count reaches 1e-3
 *            word error and checks linkPlsCopiesFor() against the copy
 *            rule (PLS 1e-3 at least 2 dB below the mode's 1 %
 *            codeword-loss point) on both channels
 *   --out    where the table is written (default g2_pls_fer.txt in the
 *            current directory)
 */
#include "link_frame.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

struct Rng {
    std::mt19937 gen;
    std::normal_distribution<float> nd{0.f, 1.f};
    explicit Rng(uint32_t s) : gen(s) {}
    float gauss() { return nd(gen); }
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
};

struct Point { size_t trials = 0; size_t errors = 0; };

// Every defined mode index, so the sweep covers the whole table.
const std::vector<uint8_t> kStdModes = [] {
    std::vector<uint8_t> v;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i)
        if (linkMode(static_cast<uint8_t>(i))) v.push_back(static_cast<uint8_t>(i));
    return v;
}();

// One point: `trials` PLS words through the channel; stops once `stop_errors`
// errors are counted (0 = never).
Point runPoint(Rng& rng, uint8_t copies, double es_n0_db, bool faded,
               size_t trials, size_t stop_errors, uint8_t plan) {
    const size_t n = kLinkPlsCellsPerCopy * copies;
    const float nv = static_cast<float>(std::pow(10.0, -es_n0_db / 10.0));
    const float sd = std::sqrt(nv / 2.f);
    std::vector<ComplexSample> tx(n), rx(n);
    std::vector<float> var(n);
    Point p;
    for (size_t t = 0; t < trials; ++t) {
        LinkPls m;
        m.mode = static_cast<uint8_t>(kStdModes[rng.u32() % kStdModes.size()]);
        m.counter = static_cast<uint8_t>(rng.u32() & 63u);
        m.plan_check = plan;
        linkPlsEncode(m, copies, tx.data());
        size_t f0 = n, f1 = n;
        if (faded) {
            f0 = rng.u32() % (n - 16 + 1);
            f1 = f0 + 16;
        }
        for (size_t i = 0; i < n; ++i) {
            const bool in_fade = i >= f0 && i < f1;
            const float v = in_fade ? nv / (0.05f * 0.05f) : nv;
            const float s = in_fade ? sd / 0.05f : sd;
            var[i] = v;
            rx[i] = tx[i] + ComplexSample(s * rng.gauss(), s * rng.gauss());
        }
        LinkPls got;
        const bool ok = linkPlsDecode(rx.data(), var.data(), copies, plan, got);
        ++p.trials;
        if (!ok || got.mode != m.mode || got.counter != m.counter) ++p.errors;
        if (stop_errors && p.errors >= stop_errors && p.trials >= 100) break;
    }
    return p;
}

std::string fmt(const Point& p) {
    char b[32];
    if (p.errors == 0) std::snprintf(b, sizeof b, "<%.0e", 1.0 / static_cast<double>(p.trials));
    else               std::snprintf(b, sizeof b, "%.2e", static_cast<double>(p.errors) / static_cast<double>(p.trials));
    return b;
}

// 1 % and 50 % codeword-loss Es/N0 of the modes that can need more than one PLS
// copy, measured with `link_frame_test --losspoints` (400 codewords a point,
// 0.25 dB steps, log-linear interpolation, 8 PLS copies; log
// logs_p2/link/loss_a.txt and loss_b.txt of the 2026-11-29 phase 2 work).
// Every other defined mode has a 1 % point above 6.9 dB (mode 12, 16-QAM 1/2,
// measured 6.93 dB) and needs one copy; the loss point rises with the mode
// index within a modulation, so this is not extrapolated across modulations.
struct LossPoint { uint8_t mode; double one_pct_db; };
const LossPoint kLossPoints[] = {
    {0, -7.47}, {1, -4.47}, {2, -4.38}, {3, -1.31}, {4, -1.46}, {5, -0.25},
    {6, 0.45},  {7, 1.53},  {8, 1.56},  {9, 2.70},  {10, 3.41}, {11, 4.47},
    {12, 6.93}, {48, -4.79}, {49, -1.83}, {50, -3.63}, {51, -0.64},
};

struct Curve { std::vector<std::pair<double, double>> pts; };   // (Es/N0 dB, word error rate)

// Es/N0 where the curve first falls to `level` (log-linear between grid points;
// a point with no error is taken as half an error in its trial count). NaN when
// the curve never reaches it.
double crossLevel(const Curve& c, double level) {
    for (size_t i = 1; i < c.pts.size(); ++i) {
        const double a = c.pts[i - 1].second, b = c.pts[i].second;
        if (a > level && b <= level) {
            const double la = std::log10(a), lb = std::log10(std::max(b, 1e-6));
            return c.pts[i - 1].first + (std::log10(level) - la) / (lb - la) *
                                            (c.pts[i].first - c.pts[i - 1].first);
        }
    }
    return std::nan("");
}

} // anonymous

int main(int argc, char** argv) {
    bool full = false;
    std::string out_path = "g2_pls_fer.txt";
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--full")) full = true;
        else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
        else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
    }
    const auto t0 = std::chrono::steady_clock::now();
    int failures = 0;
    auto gate = [&failures](bool ok) -> const char* {
        if (!ok) ++failures;
        return ok ? "OK" : "FAIL";
    };

    LinkFrameConfig cfg;
    cfg.data_cells_per_symbol = 100;
    cfg.symbols_per_frame = 10;
    const uint8_t plan = linkPlanCheck(cfg);

    const uint8_t copies_list[6] = {1, 2, 3, 4, 6, 8};
    const double snr_from = full ? -12.0 : -10.0, snr_step = full ? 0.5 : 1.0;
    Curve curves[2][6];
    const size_t trials = full ? 20000 : 2000;
    const size_t stop_errors = full ? 400 : 100;

    std::string table;
    char line[256];
    for (int ch = 0; ch < 2; ++ch) {
        const bool faded = ch == 1;
        std::snprintf(line, sizeof line,
                      "PLS word error rate, %s channel, %zu trials a point (early stop at %zu errors)\n"
                      "  Es/N0 dB |  1 copy    2 copies  3 copies  4 copies  6 copies  8 copies\n",
                      faded ? "16 adjacent cells faded to |H| = 0.05" : "flat (unit)",
                      trials, stop_errors);
        table += line;
        Rng rng(0x1000u + static_cast<uint32_t>(ch));
        for (int step = 0; snr_from + step * snr_step <= 2.0 + 1e-9; ++step) {
            const double snr = snr_from + step * snr_step;
            std::snprintf(line, sizeof line, "  %+6.1f   |", snr);
            table += line;
            for (size_t ci = 0; ci < 6; ++ci) {
                const Point p = runPoint(rng, copies_list[ci], snr, faded, trials, stop_errors, plan);
                curves[ch][ci].pts.emplace_back(
                    snr, p.errors ? static_cast<double>(p.errors) / static_cast<double>(p.trials)
                                  : 0.5 / static_cast<double>(p.trials));
                std::snprintf(line, sizeof line, " %-9s", fmt(p).c_str());
                table += line;
            }
            table += "\n";
        }
        table += "\n";
    }
    std::fputs(table.c_str(), stdout);

    // ---- Es/N0 at 1e-3 word error per copy count; PLS copies against the rule ----
    if (full) {
        std::snprintf(line, sizeof line,
                      "Es/N0 (dB) where the PLS word error reaches 1e-3 (log-linear between 0.5 dB points)\n"
                      "  channel |  1 copy    2 copies  3 copies  4 copies  6 copies  8 copies\n");
        table += line;
        double cross[2][6];
        for (int ch = 0; ch < 2; ++ch) {
            std::snprintf(line, sizeof line, "  %-7s |", ch ? "faded" : "flat");
            table += line;
            for (size_t ci = 0; ci < 6; ++ci) {
                cross[ch][ci] = crossLevel(curves[ch][ci], 1e-3);
                std::snprintf(line, sizeof line, " %-9.2f", cross[ch][ci]);
                table += line;
            }
            table += "\n";
        }
        table += "\nPLS copies against the rule: 1e-3 at least 2 dB below the mode's 1 % codeword-loss point,\n"
                 "on the flat and on the faded channel. Needed = fewest copies that meet it.\n"
                 "  mode | 1 % loss dB | rule dB | needed | linkPlsCopiesFor\n";
        for (const LossPoint& lp : kLossPoints) {
            const double rule = lp.one_pct_db - 2.0;
            int needed = 0;
            for (size_t ci = 0; ci < 6 && !needed; ++ci)
                if (cross[0][ci] <= rule && cross[1][ci] <= rule) needed = copies_list[ci];
            const unsigned have = linkPlsCopiesFor(lp.mode);
            const bool ok = needed != 0 && have >= static_cast<unsigned>(needed);
            std::snprintf(line, sizeof line, "  %4u | %11.2f | %7.2f | %6d | %u%s\n",
                          static_cast<unsigned>(lp.mode), lp.one_pct_db, rule, needed, have,
                          ok ? (have == static_cast<unsigned>(needed) ? "" : "  (more than needed)")
                             : "  FAIL");
            table += line;
            std::fputs(line, stdout);
            if (!ok) ++failures;
        }
        // Every defined mode with no measured loss point needs one copy; undefined modes give 0.
        bool rest_ok = true;
        for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
            bool measured = false;
            for (const LossPoint& lp : kLossPoints) measured = measured || lp.mode == i;
            const unsigned have = linkPlsCopiesFor(static_cast<uint8_t>(i));
            if (!linkMode(static_cast<uint8_t>(i))) rest_ok = rest_ok && have == 0;
            else if (!measured) rest_ok = rest_ok && have == 1;
        }
        std::printf("  unmeasured defined modes need 1 copy, undefined modes 0  %s\n", gate(rest_ok));
        table += rest_ok ? "unmeasured defined modes: 1 copy, undefined modes: 0\n" : "unmeasured modes: MISMATCH\n";
    }

    // ---- false accepts on pure noise, one copy ----
    // Two rates from the same noise vectors: the PLS checks alone (CRC-8, mode,
    // plan check), and the same stream through the counter rule of a locked
    // receiver (LinkCounterTracker). The gate limits the second to 1e-5.
    {
        Rng rng(0x2000u);
        const size_t N = full ? 20000000 : 2000000;
        std::vector<float> llr(kLinkPlsCellsPerCopy);
        size_t accepted = 0, tracked = 0;
        LinkCounterTracker trk;
        trk.onPls(17);                      // locked on a counter, as in a running link
        for (size_t t = 0; t < N; ++t) {
            for (auto& v : llr) v = rng.gauss();
            LinkPls out;
            if (linkPlsDecodeLlr(llr.data(), 1, plan, out)) {
                ++accepted;
                if (trk.onPls(out.counter)) ++tracked;
            } else {
                trk.onNoPls();
            }
        }
        // CRC-8 passes with probability 2^-8, the mode is defined with
        // probability kLinkModeDefinedCount/64, the plan check matches with
        // 2^-4; the counter rule keeps 1 in 64 of those.
        const double expect = static_cast<double>(N) / 256.0 *
                              (static_cast<double>(kLinkModeDefinedCount) / 64.0) / 16.0;
        const double sigma = std::sqrt(expect);
        std::snprintf(line, sizeof line,
                      "False accepts, 1 copy, %zu random soft vectors: checks alone %zu "
                      "(rate %.2e; CRC x mode x plan-check predicts %.1f +- %.1f), "
                      "with the counter rule %zu (rate %.2e, limit 1e-5)\n",
                      N, accepted, static_cast<double>(accepted) / static_cast<double>(N),
                      expect, sigma, tracked, static_cast<double>(tracked) / static_cast<double>(N));
        std::fputs(line, stdout);
        table += line;
        const bool in_range = std::fabs(static_cast<double>(accepted) - expect) <= 5.0 * sigma;
        std::printf("  false-accept count within 5 sigma of the prediction  %s\n", gate(in_range));
        const double rate = static_cast<double>(tracked) / static_cast<double>(N);
        std::printf("  gate G2: false-accept rate with the counter rule under 1e-5  %s\n",
                    gate(rate < 1e-5));
    }

    // ---- counter rule: recovery cases ----
    {
        auto expectTrue = [&](bool v, const char* what) {
            if (!v) { std::printf("  counter rule: %s  FAIL\n", what); ++failures; }
        };
        LinkCounterTracker t;
        expectTrue(!t.locked(), "starts unlocked");
        expectTrue(t.onPls(10), "first PLS locks");
        expectTrue(t.expected() == 11, "expects counter + 1");
        expectTrue(t.onPls(11) && t.onPls(12), "sequence accepted");
        expectTrue(!t.onPls(40), "a PLS that is not the expected one is rejected");
        expectTrue(t.expected() == 14, "a rejected PLS does not move the tracked counter (advances by the frame)");
        expectTrue(t.onPls(14), "the real next frame is accepted after a false PLS");
        // Transmitter restart: the first frame with the new counter is lost, the second recovers.
        expectTrue(!t.onPls(0) && t.onPls(1) && t.onPls(2), "restart recovers on the second frame");
        // Restart where the second frame's PLS is missing: the third confirms.
        expectTrue(!t.onPls(30), "second restart, first frame rejected");
        t.onNoPls();
        expectTrue(t.onPls(32), "confirmation survives a frame without a PLS");
        // Two different unexpected counters never confirm each other.
        LinkCounterTracker u;
        u.onPls(5);
        expectTrue(!u.onPls(20) && !u.onPls(50) && !u.onPls(35), "unrelated counters are all rejected");
        expectTrue(u.onPls(36), "and the sequence 35, 36 confirms");
        // Frames reported skipped move the expected counter.
        LinkCounterTracker v;
        v.onPls(5);
        v.skip(3);
        expectTrue(v.expected() == 9, "skip(3) after counter 5 expects 9");
        expectTrue(v.onPls(9), "counter after the skip is accepted");
        LinkCounterTracker w;
        w.onPls(5);
        expectTrue(!w.onPls(9), "the same counter without the skip is rejected");
        // Wrap.
        LinkCounterTracker x;
        x.onPls(63);
        expectTrue(x.expected() == 0 && x.onPls(0), "counter wraps 63 to 0");
        // A pending value expires.
        LinkCounterTracker y;
        y.onPls(5);
        expectTrue(!y.onPls(30), "pending set");
        for (unsigned i = 0; i < LinkCounterTracker::kPendingFrames + 1; ++i) y.onNoPls();
        expectTrue(!y.pending(), "pending expires after kPendingFrames frames");
        LinkCounterTracker z;
        z.onPls(5);
        z.reset();
        expectTrue(!z.locked() && z.onPls(33) && z.expected() == 34, "reset forgets the counter");
        std::printf("  counter rule recovery cases done\n");
    }

    // ---- gates: always 20,000 trials ----
    {
        Rng rng(0x3000u);
        const Point g1 = runPoint(rng, 1, 0.0, false, 20000, 0, plan);
        const Point g4 = runPoint(rng, 4, -6.0, false, 20000, 0, plan);
        const double w1 = static_cast<double>(g1.errors) / static_cast<double>(g1.trials);
        const double w4 = static_cast<double>(g4.errors) / static_cast<double>(g4.trials);
        std::printf("gate: 1 copy at 0 dB: %zu / %zu word errors (%.2e), limit 1e-3  %s\n",
                    g1.errors, g1.trials, w1, gate(w1 < 1e-3));
        std::printf("gate: 4 copies at -6 dB: %zu / %zu word errors (%.2e), limit 1e-3  %s\n",
                    g4.errors, g4.trials, w4, gate(w4 < 1e-3));
    }

    // ---- linkPlsCopiesFor: the values the full run checks against the rule ----
    {
        const struct { uint8_t mode; uint8_t copies; } want[] = {
            {0, 6}, {1, 3}, {2, 3}, {3, 2}, {4, 2}, {5, 2}, {6, 2}, {7, 1}, {12, 1},
            {48, 4}, {49, 2}, {50, 3}, {51, 2}, {43, 1}, {44, 0}, {47, 0}, {52, 0}, {63, 0},
        };
        bool ok = true;
        for (const auto& w : want) ok = ok && linkPlsCopiesFor(w.mode) == w.copies;
        for (unsigned i = 0; i < 256; ++i) {
            const uint8_t c = linkPlsCopiesFor(static_cast<uint8_t>(i));
            ok = ok && (linkMode(static_cast<uint8_t>(i)) ? c >= 1 : c == 0);
        }
        std::printf("linkPlsCopiesFor table and undefined modes  %s\n", gate(ok));
    }

    FILE* f = std::fopen(out_path.c_str(), "w");
    if (!f) {
        std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
        ++failures;
    } else {
        std::fputs(table.c_str(), f);
        std::fclose(f);
        std::printf("table written to %s\n", out_path.c_str());
    }

    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("link_pls_test: %s (%.1f s)\n", failures ? "FAILED" : "PASSED", secs);
    return failures ? 1 : 0;
}
