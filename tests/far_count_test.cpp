/**
 * @file far_count_test.cpp
 * @brief FarCount on made-up looks: the figures of the evidence, the decision,
 *        a repeated preamble, two transmitters, every way evidence is dropped,
 *        and this end's own count.
 */
#include "far_count.hpp"

#include <cmath>
#include <cstdio>

using namespace gw;
using R = FarCount::Result;

namespace {

int g_checks = 0, g_failures = 0;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("FAIL: %s\n", what); }
}

constexpr uint64_t kSpan = 1000, kGone = 100000, kPeriod = 5000;

/// A clean preamble of `k` bodies of level `level`, noise (1) after them.
FarCountLook look(int k, uint64_t start, double offset = 0.0, double level = 20.0) {
    FarCountLook l;
    l.start = start;
    l.offset_sc = offset;
    for (int j = 0; j < kFarCountPositions; ++j) l.body[static_cast<size_t>(j)] = j < k ? level : 1.0;
    return l;
}

void testFigures() {
    // ln N(20; 20, 20) - ln Exp(20; 1) = 20 - 0.5 ln(40 pi) = 17.58, clamped to 6.
    check(FarCount::bodyLlr(20.0, 20.0) == 6.0, "a body is clamped at +6");
    // A not-body: -0.5 x 361 / 20 - 0.5 ln(40 pi) + 1 = -10.44, clamped to -2.
    check(FarCount::bodyLlr(1.0, 20.0) == -2.0, "a not-body is clamped at -2");
    // Between the clamps: mu 4, s 3: -0.125 - 0.5 ln(8 pi) + 3 = 1.2629.
    check(std::fabs(FarCount::bodyLlr(3.0, 4.0) - (3.0 - 0.125 - 0.5 * std::log(8.0 * 3.14159265358979323846))) < 1e-12,
          "between the clamps the value is the log-likelihood ratio");
    FarCount f(5, kSpan, kGone);
    check(f.add(look(7, 10000)) == R::Added && f.slotLooks(0) == 1, "one preamble is added");
    // V(k) = 6 k up to the true 7, then 2 less a symbol.
    check(f.slotEvidence(0, 2) == 12.0 && f.slotEvidence(0, 7) == 42.0 && f.slotEvidence(0, 8) == 40.0 &&
              f.slotEvidence(0, 16) == 24.0,
          "evidence of one clean preamble of 7: 12, 42, 40, 24 at 2, 7, 8, 16");
    check(f.report() == 0, "one preamble reports nothing");
}

/// Preambles of `far` needed for a report at clean levels: the neighbor above
/// is 2 a preamble behind (margin 20: 10 preambles), the one below 6.
void testDecision() {
    for (const int far : {2, 4, 6, 7, 16}) {
        FarCount f(5, kSpan, kGone);
        int n = 0;
        R r = R::Added;
        while (r == R::Added && n < 40) r = f.add(look(far, 10000 + kPeriod * static_cast<uint64_t>(n++)));
        const int need = far == 16 ? 4 : 10;
        if (!(r == R::Reported && n == need && f.report() == far))
            std::printf("  far %d: result %d after %d preambles, report %d\n", far, static_cast<int>(r), n, f.report());
        check(r == R::Reported && n == need && f.report() == far, "clean preambles: the count and the number needed");
    }
}

void testSamePreamble() {
    FarCount f(5, kSpan, kGone);
    int same = 0;
    f.add(look(16, 10000));
    for (int i = 0; i < 40; ++i)
        same += f.add(look(16, 10000 + static_cast<uint64_t>(i % 3) * kSpan / 2)) == R::SamePreamble;
    check(same == 40 && f.slotLooks(0) == 1 && f.report() == 0, "one preamble seen 41 times counts once");
    check(f.add(look(16, 10000 + kSpan + 1)) == R::Added && f.slotLooks(0) == 2, "past the span it is another preamble");
    // The read position goes back over the last three, and on from there.
    FarCount g(5, kSpan, kGone);
    int again = 0;
    for (uint64_t i = 1; i <= 6; ++i) g.add(look(4, i * kPeriod));
    for (uint64_t i = 4; i <= 6; ++i) again += g.add(look(4, i * kPeriod)) == R::SamePreamble;
    check(again == 3 && g.slotLooks(0) == 6, "preambles read again after a step back are not counted again");
    int n = 6;
    R r = R::Added;
    while (r == R::Added && n < 40) r = g.add(look(4, kPeriod * static_cast<uint64_t>(++n)));
    check(r == R::Reported && n == 10 && g.report() == 4, "the count is decided by as many preambles as without the step");
}

void feed(FarCount& f, int k, uint64_t& at, double offset, int count) {
    for (int i = 0; i < count; ++i) f.add(look(k, at += kPeriod, offset));
}

void testTwoSlots() {
    FarCount f(5, kSpan, kGone);
    uint64_t at = 0;
    for (int i = 0; i < 12; ++i) { feed(f, 7, at, 0.0, 1); feed(f, 3, at, 3.37, 1); }
    check(f.slotReport(0) == 7 && f.slotReport(1) == 3, "two transmitters report their own counts");
    check(f.report() == 3, "the report shown is the latest");
    f.matched(3.3);
    check(f.report() == 7 && f.slotReport(1) == 0, "a lock at one offset withdraws that transmitter only");
    f.matched(0.3);
    check(f.report() == 7, "a lock 0.3 subcarrier away withdraws nothing");
    // One run seen again half a subcarrier off, and two symbols late, is that run.
    FarCount e(5, kSpan, kGone);
    at = 0;
    for (int i = 0; i < 12; ++i) { feed(e, 7, at, 0.3, 1); e.add(look(5, at + 200, 0.8)); }
    check(e.report() == 7 && e.slotLooks(1) == 0 && e.slotReport(1) == 0, "one run does not feed the other slot");
    // Within 0.25 subcarrier is the same transmitter; a third replaces the oldest.
    FarCount g(5, kSpan, kGone);
    at = 0;
    feed(g, 7, at, 0.0, 1);
    feed(g, 7, at, 0.2, 1);
    check(g.slotLooks(0) == 2 && g.slotLooks(1) == 0, "offsets 0.2 apart are one transmitter");
    feed(g, 3, at, 5.0, 1);
    feed(g, 4, at, -5.0, 1);
    check(g.slotOffset(0) == -5.0 && g.slotLooks(0) == 1 && g.slotOffset(1) == 5.0,
          "a third transmitter takes the slot heard longest ago");
}

void testResets() {
    uint64_t at = 0;
    FarCount f(5, kSpan, kGone);
    feed(f, 16, at, 0.0, 4);
    check(f.report() == 16, "reported");
    f.reset();
    check(f.report() == 0 && f.slotLooks(0) == 0, "reset() forgets the report");
    feed(f, 16, at, 0.0, 3);
    f.reset();
    feed(f, 16, at, 0.0, 1);
    check(f.report() == 0 && f.slotLooks(0) == 1, "no evidence crosses reset()");
    feed(f, 16, at, 0.0, 3);
    f.matched(0.0);
    check(f.report() == 0, "a lock with this end's plan withdraws the report");

    // Gone: gone_after, or six of the transmitter's own intervals when longer.
    FarCount g(5, kSpan, kGone);
    at = 0;
    feed(g, 16, at, 0.0, 4);
    g.expire(at + kGone);
    check(g.report() == 16, "heard within the time: the report stands");
    g.expire(at + kGone + 1);
    check(g.report() == 0 && g.slotLooks(0) == 0, "not heard for longer: forgotten");
    FarCount h(5, kSpan, kGone);
    for (uint64_t i = 1; i <= 4; ++i) h.add(look(16, i * 50000));
    h.expire(200000 + 6 * 50000);
    check(h.report() == 16, "a long interval: six of them are waited for");
    h.expire(200000 + 6 * 50000 + 1);
    check(h.report() == 0, "after six intervals it is forgotten");

    // A single look that disagrees withdraws nothing; a fresh accumulation
    // that reaches the margin replaces the count, this end's own with none.
    FarCount m(5, kSpan, kGone);
    at = 0;
    feed(m, 16, at, 0.0, 4);
    feed(m, 5, at, 0.0, 1);
    check(m.report() == 16, "one look that disagrees: the report stands");
    feed(m, 5, at, 0.0, 12);
    check(m.report() == 0, "the far end now matches: the report is withdrawn");
    feed(m, 9, at, 0.0, 24);
    check(m.report() == 9, "a changed count replaces it");
}

void testOwnCount() {
    for (const int k : {2, 5, 16}) {
        FarCount f(static_cast<size_t>(k), kSpan, kGone);
        int reports = 0, matches = 0;
        for (uint64_t i = 1; i <= 60; ++i) {
            const R r = f.add(look(k, i * kPeriod));
            reports += r == R::Reported;
            matches += r == R::Matches;
        }
        check(reports == 0 && matches > 0 && f.report() == 0, "this end's own count is decided and reported as nothing");
    }
}

} // namespace

int main() {
    testFigures();
    testDecision();
    testSamePreamble();
    testTwoSlots();
    testResets();
    testOwnCount();
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
