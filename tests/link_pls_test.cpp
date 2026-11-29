/**
 * @file link_pls_test.cpp
 * @brief PLS v2: word error rate against Es/N0 for 1, 2, 4 and 8 copies, on a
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
 *   --full   20,000 trials a point (same early stop at 400 errors)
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

    const uint8_t copies_list[4] = {1, 2, 4, 8};
    const size_t trials = full ? 20000 : 2000;
    const size_t stop_errors = full ? 400 : 100;

    std::string table;
    char line[256];
    for (int ch = 0; ch < 2; ++ch) {
        const bool faded = ch == 1;
        std::snprintf(line, sizeof line,
                      "PLS word error rate, %s channel, %zu trials a point (early stop at %zu errors)\n"
                      "  Es/N0 dB |  1 copy    2 copies  4 copies  8 copies\n",
                      faded ? "16 adjacent cells faded to |H| = 0.05" : "flat (unit)",
                      trials, stop_errors);
        table += line;
        Rng rng(0x1000u + static_cast<uint32_t>(ch));
        for (int snr = -10; snr <= 2; ++snr) {
            std::snprintf(line, sizeof line, "  %+5d    |", snr);
            table += line;
            for (uint8_t c : copies_list) {
                const Point p = runPoint(rng, c, snr, faded, trials, stop_errors, plan);
                std::snprintf(line, sizeof line, " %-9s", fmt(p).c_str());
                table += line;
            }
            table += "\n";
        }
        table += "\n";
    }
    std::fputs(table.c_str(), stdout);

    // ---- false accepts on pure noise, one copy ----
    // Two rates from the same noise vectors: the PLS checks alone (CRC-8, mode,
    // plan check), and the same stream through the counter rule of a locked
    // receiver (LinkCounterTracker). G2 (DESIGN.md 8) limits the second to 1e-5.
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
