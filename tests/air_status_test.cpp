/**
 * @file air_status_test.cpp
 * @brief The "too weak" rule (air_status.hpp): the time to show and to clear the
 *        message on the reference frame lengths, frames that count for nothing,
 *        the restart of the sums, a series worked out by hand, and the number
 *        of changes an hour at a steady codeword loss.
 */
#include "air_status.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

const AirPayloadResult S = AirPayloadResult::Success;
const AirPayloadResult F = AirPayloadResult::Failure;
const AirPayloadResult N = AirPayloadResult::Skipped;

// Frame durations of the reference plans: FFT 64 at 12 kHz, SSB, FFT 128,
// FFT 256, and FFT 1024.
const double kFrames[5] = {0.354, 1.476, 0.168, 0.102, 0.120};

/** Frames of `r` until the line changes; 0 if it does not within 10000. */
int framesToChange(AirStatusRule& rule, AirPayloadResult r) {
    for (int n = 1; n <= 10000; ++n)
        if (rule.feed(r)) return n;
    return 0;
}

void showWeak(AirStatusRule& rule) {
    rule.reset();
    framesToChange(rule, F);
}

void testTimes() {
    std::printf("[time to show and to clear]\n");
    // ceil(5 / (w ln(0.95 / 0.65))) and ceil(5 / (w ln(0.60 / 0.25))).
    const int up[5]   = {38, 14, 79, 130, 110};
    const int down[5] = {17, 6, 34, 56, 48};
    for (int i = 0; i < 5; ++i) {
        const double T = kFrames[i];
        const std::string at = "frame " + std::to_string(T) + " s: ";
        AirStatusRule rule(T);
        const int n = framesToChange(rule, F);
        check(n == up[i] && rule.tooWeak(), at + "failures only, shown after " + std::to_string(n) + " frames");
        if (T < 1.0) check(std::fabs(n * T - 13.2) <= T, at + "shown after 13.2 s within one frame");
        const int m = framesToChange(rule, S);
        check(m == down[i] && !rule.tooWeak(), at + "successes only, cleared after " + std::to_string(m) + " frames");
        std::printf("  frame %.3f s: shown after %d frames (%.2f s), cleared after %d (%.2f s)\n",
                    T, n, n * T, m, m * T);
    }
    // A frame longer than 1 s counts as one of 1 s.
    AirStatusRule a(1.476), b(12.0);
    check(framesToChange(a, F) == 14 && framesToChange(b, F) == 14, "14 frames at any length from 1 s");
}

AirStreamFrameReport report(uint32_t decoded, uint32_t failed, uint32_t lost) {
    AirStreamFrameReport r;
    r.accepted = true;
    r.decoded = decoded;
    r.failed = failed;
    r.lost = lost;
    r.completed = decoded + failed + lost;
    return r;
}

void testResults() {
    std::printf("[frame results, skipped frames, and gap losses]\n");
    check(airPayloadResult(report(1, 0, 0)) == S, "one decoded is a success");
    check(airPayloadResult(report(1, 5, 5)) == S, "one decoded among failed and lost is a success");
    check(airPayloadResult(report(0, 1, 0)) == F, "one failed is a failure");
    check(airPayloadResult(report(0, 2, 3)) == F, "failed beside lost is a failure");
    check(airPayloadResult(report(0, 0, 0)) == N, "no codeword is skipped");
    check(airPayloadResult(report(0, 0, 9)) == N, "lost codewords only are skipped");
    check(airPayloadResult(AirStreamFrameReport{}) == N, "a refused frame is skipped");

    for (int weak = 0; weak < 2; ++weak) {
        AirStatusRule rule(0.354);
        if (weak) showWeak(rule);
        for (int i = 0; i < 10; ++i) rule.feed(weak ? S : F);
        const double before = rule.sum();
        bool changed = false;
        for (int i = 0; i < 1000; ++i) changed |= rule.feed(airPayloadResult(report(0, 0, 4)));
        check(before > 0 && !changed && rule.sum() == before && rule.tooWeak() == (weak != 0),
              "1000 skipped frames change nothing");
    }
}

void testRestart() {
    std::printf("[sums start again]\n");
    AirStatusRule rule(1.476);
    for (int i = 0; i < 13; ++i) rule.feed(F);
    rule.reset();                              // a new lock
    check(rule.sum() == 0.0 && !rule.tooWeak(), "lock: sum 0, mode shown");
    check(framesToChange(rule, F) == 14, "lock: the full 14 failures again");
    check(rule.sum() == 0.0, "change to too weak: sum 0");
    for (int i = 0; i < 5; ++i) rule.feed(S);
    rule.reset();
    check(rule.sum() == 0.0 && !rule.tooWeak(), "lock while too weak: sum 0, mode shown");
    showWeak(rule);
    check(framesToChange(rule, S) == 6, "too weak: the full 6 successes");
    check(rule.sum() == 0.0, "change to the mode: sum 0");
    check(framesToChange(rule, F) == 14, "after clearing: the full 14 failures");
}

// The series, at full weight (frame 1.476 s). The steps:
//   mode shown:  a = ln(0.95 / 0.65) =  0.379490,  b = ln(0.05 / 0.35) = -1.945910
//   too weak:    c = ln(0.60 / 0.25) =  0.875469,  d = ln(0.40 / 0.75) = -0.628609
//
// frames  results  sum after                        line
//  1-10   F x 10   10 a                 = 3.794896  mode
//    11   S        3.794896 + b         = 1.848986  mode
// 12-19   F x 8    1.848986 + 8 a       = 4.884903  mode (under 5)
//    20   N        unchanged            = 4.884903  mode
//    21   F        4.884903 + a         = 5.264393  too weak, sums 0
//    22   F        max(0, d)            = 0         too weak
// 23-25   S x 3    3 c                  = 2.626406  too weak
// 26-27   F x 2    2.626406 + 2 d       = 1.369189  too weak
// 28-31   S x 4    1.369189 + 4 c       = 4.871063  too weak (under 5)
//    32   F        4.871063 + d         = 4.242455  too weak
//    33   S        4.242455 + c         = 5.117924  mode, sums 0
// 34-35   S x 2    max(0, b)            = 0         mode
// 36-48   F x 13   13 a                 = 4.933365  mode (under 5)
//    49   F        4.933365 + a         = 5.312855  too weak, sums 0
void testHandSeries() {
    std::printf("[series worked out by hand]\n");
    const std::string series =
        "FFFFFFFFFF" "S" "FFFFFFFF" "N" "F" "F" "SSS" "FF" "SSSS" "F" "S" "SS" "FFFFFFFFFFFFF" "F";
    struct Point { int frame; double sum; bool weak; };
    const Point points[] = {
        {10, 3.794896, false}, {11, 1.848986, false}, {19, 4.884903, false}, {20, 4.884903, false},
        {21, 0.0, true},       {22, 0.0, true},       {25, 2.626406, true},  {27, 1.369189, true},
        {31, 4.871063, true},  {32, 4.242455, true},  {33, 0.0, false},      {35, 0.0, false},
        {48, 4.933365, false}, {49, 0.0, true}};
    AirStatusRule rule(1.476);
    size_t p = 0;
    std::vector<int> changes;
    for (size_t i = 0; i < series.size(); ++i) {
        const int frame = static_cast<int>(i) + 1;
        if (rule.feed(series[i] == 'S' ? S : series[i] == 'F' ? F : N)) changes.push_back(frame);
        if (p < sizeof points / sizeof points[0] && points[p].frame == frame) {
            check(std::fabs(rule.sum() - points[p].sum) < 5e-6 && rule.tooWeak() == points[p].weak,
                  "frame " + std::to_string(frame) + ": sum " + std::to_string(rule.sum()));
            ++p;
        }
    }
    check(series.size() == 49 && p == sizeof points / sizeof points[0], "all points visited");
    check(changes == std::vector<int>({21, 33, 49}), "changes at frames 21, 33, and 49");
}

// Changes of the line in one hour of frames of `T` seconds. A frame decodes
// with probability `share`; the outcome is drawn again with probability
// 1 / `run` at each frame and otherwise repeats the last one (run = 1:
// independent frames).
int changesInAnHour(double T, double share, double run, uint32_t seed) {
    std::mt19937 rng(seed);
    const auto uniform = [&rng] { return rng() / 4294967296.0; };
    AirStatusRule rule(T);
    const int frames = static_cast<int>(3600.0 / T);
    bool ok = uniform() < share;
    int changes = 0;
    for (int i = 0; i < frames; ++i) {
        if (uniform() * run < 1.0) ok = uniform() < share;
        changes += rule.feed(ok ? S : F) ? 1 : 0;
    }
    return changes;
}

struct Spread { double mean; int min, max; };

Spread spread(double T, double share, double run, int hours) {
    Spread s{0.0, 1 << 30, 0};
    for (int h = 0; h < hours; ++h) {
        const int c = changesInAnHour(T, share, run, 1000u + static_cast<uint32_t>(h));
        s.mean += c;
        s.min = std::min(s.min, c);
        s.max = std::max(s.max, c);
    }
    s.mean /= hours;
    return s;
}

// The limit: at most 7.4 changes an hour at any level, the worst case being
// SSB where 37 % of frames decode.
void testChangesAnHour() {
    std::printf("[changes an hour at a steady loss, independent frames]\n");
    for (int i = 0; i < 5; ++i) {
        const Spread s = spread(kFrames[i], 0.37, 1.0, 200);
        std::printf("  frame %.3f s, 37 %% decode, 200 hours: mean %.2f, %d to %d\n",
                    kFrames[i], s.mean, s.min, s.max);
        check(s.mean <= 7.4, "frame " + std::to_string(kFrames[i]) + " s: at most 7.4 changes an hour");
    }
    double worst = 0.0, worst_share = 0.0;
    for (int pct = 5; pct <= 60; ++pct) {
        const Spread s = spread(1.476, pct / 100.0, 1.0, 20);
        if (s.mean > worst) { worst = s.mean; worst_share = pct; }
    }
    std::printf("  SSB, 5 to 60 %% decode: most changes %.2f an hour (mean of 20 hours) at %.0f %%\n",
                worst, worst_share);
    const Spread w = spread(1.476, worst_share / 100.0, 1.0, 200);
    std::printf("  SSB at %.0f %%, 200 hours: mean %.2f, %d to %d\n", worst_share, w.mean, w.min, w.max);
    check(worst <= 7.4 && w.mean <= 7.4, "SSB: at most 7.4 changes an hour at any share");
    // Frames that fail in runs, as under fading: printed, not a limit of the rule.
    for (double run : {2.0, 4.0, 8.0}) {
        const Spread s = spread(1.476, 0.37, run, 200);
        std::printf("  SSB, 37 %% decode, outcomes held %.0f frames: mean %.2f, %d to %d\n",
                    run, s.mean, s.min, s.max);
    }
}

// Locks lost and regained: the line a listener reads, not the rule's sums.
void testHold() {
    std::printf("[too weak outlives a lost lock]\n");
    AirStatusRule rule(1.476);
    rule.lock();
    rule.lockLost();
    check(!rule.tooWeak(), "a good lock lost says so at once");

    showWeak(rule);
    rule.lockLost();
    check(rule.tooWeak(), "too weak, lock lost: the line stays");
    rule.unlocked(14.9);
    check(rule.tooWeak(), "still there after 14.9 s");
    rule.unlocked(0.2);
    check(!rule.tooWeak(), "gone after 15 s");

    // A fading signal: lost, regained without a decoded frame, lost again.
    showWeak(rule);
    int changes = 0;
    for (int i = 0; i < 20; ++i) {
        rule.lockLost();
        rule.unlocked(10.0);
        rule.lock();
        changes += rule.feed(N);
        changes += rule.feed(F);
        changes += !rule.tooWeak();
    }
    check(changes == 0 && rule.tooWeak(), "20 lost and regained locks: the line never moved");
    rule.lockLost();
    rule.unlocked(10.0);
    rule.lock();
    rule.lockLost();
    rule.unlocked(10.0);
    check(rule.tooWeak(), "each loss holds for its own 15 s");

    rule.lock();
    check(rule.feed(S) && !rule.tooWeak(), "a lock that comes back receiving shows the mode");
    rule.lockLost();
    check(!rule.tooWeak(), "and its loss says so at once");

    showWeak(rule);
    rule.lockLost();
    check(rule.feed(S) && !rule.tooWeak(), "a decoded frame ends the hold");
    showWeak(rule);
    check(!rule.feed(S) && rule.tooWeak(), "with the lock kept, one success does not");
}

void testRefusals() {
    std::printf("[refused frame durations]\n");
    for (double T : {0.0, -1.0, std::nan("")}) {
        bool threw = false;
        try { AirStatusRule rule(T); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "duration " + std::to_string(T) + " refused");
    }
}

} // namespace

int main() {
    testTimes();
    testResults();
    testRestart();
    testHandSeries();
    testChangesAnHour();
    testRefusals();
    testHold();
    std::printf(g_failures ? "FAILED: %d\n" : "OK\n", g_failures);
    return g_failures ? 1 : 0;
}
