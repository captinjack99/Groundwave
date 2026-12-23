// The transmitter's frame clock: slot edges to the sample, monotonicity, and
// times in 2026 at the highest sample rates without overflow.
#include "air_clock.hpp"

#include <cstdint>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>

using namespace gw;

namespace {

int g_failures = 0;
bool g_quiet = false;   // set while the control runs the checks on a wrong clock

void check(bool ok, const std::string& what) {
    if (ok) return;
    ++g_failures;
    if (!g_quiet) std::printf("  FAIL: %s\n", what.c_str());
}

constexpr uint64_t kNs = 1000000000ull;
constexpr uint64_t kSec2026 = 1798000000ull;   // late 2026

struct Case {
    const char* name;
    AirPlan plan;
    AirFrame frame;
    uint32_t K, P_pre;
    uint64_t slot_samples;   // written out, not computed by the code under test
};

AirPlan plan(uint32_t fft, uint32_t cp, uint32_t fs, uint32_t D) {
    AirPlan p;
    p.fft_size = fft; p.cp_samples = cp; p.sample_rate = fs; p.data_cells = D;
    return p;
}

Case make(const char* name, const AirPlan& p, uint32_t K, uint32_t P_pre, uint64_t slot_samples) {
    return {name, p, airFrame(p), K, P_pre, slot_samples};
}

using Clock = std::function<AirTxPosition(const Case&, uint64_t)>;

uint64_t slotOf(const Case& c, const AirTxPosition& at) {
    return at.superframe * (64 / c.P_pre) + at.frame / c.P_pre;
}

// The first nanosecond at which the time in samples reaches `samples`.
uint64_t firstNsOfSample(uint64_t samples, uint64_t fs) {
    const uint64_t sec = samples / fs, rest = samples % fs;
    return sec * kNs + (rest * kNs + fs - 1) / fs;
}

// Slot edges around the first slot of late 2026: the sample before an edge and
// the edge itself belong to that slot, the sample after it to the next one.
void edges(const Case& c, const Clock& clock) {
    const uint64_t fs = c.plan.sample_rate;
    const uint64_t first = (kSec2026 * fs) / c.slot_samples + 1;
    for (uint64_t n = first; n < first + 200; ++n) {
        const uint64_t edge = n * c.slot_samples;
        const std::string w = std::string(c.name) + " slot " + std::to_string(n);
        check(slotOf(c, clock(c, firstNsOfSample(edge - 1, fs))) == n, w + ": the sample before the edge");
        check(slotOf(c, clock(c, firstNsOfSample(edge, fs))) == n, w + ": on the edge");
        check(slotOf(c, clock(c, firstNsOfSample(edge + 1, fs) )) == n + 1, w + ": the sample after the edge");
        // the last nanosecond that still reads as the edge's sample
        check(slotOf(c, clock(c, firstNsOfSample(edge + 1, fs) - 1)) == n, w + ": the last instant of the edge sample");
        if (g_failures > 20) return;
    }
}

void positions(const Case& c, const Clock& clock) {
    const uint64_t fs = c.plan.sample_rate;
    const uint32_t m = 64 / c.P_pre;
    uint64_t last = 0;
    uint64_t t = kSec2026 * kNs + 123456789ull;
    const uint64_t step = c.slot_samples * kNs / fs / 7 + 1;   // about seven reads a slot
    for (int i = 0; i < 20000; ++i, t += step) {
        const AirTxPosition at = clock(c, t);
        const uint64_t abs = at.superframe * 64 + at.frame;
        check(at.frame < 64 && at.frame % c.P_pre == 0, std::string(c.name) + ": the frame is a preamble slot");
        check(abs >= last, std::string(c.name) + ": the position never goes back");
        check(i == 0 || abs - last <= c.P_pre, std::string(c.name) + ": the position skips no slot");
        last = abs;
        if (g_failures > 20) return;
    }
    // a superframe is m slots
    const uint64_t n = (kSec2026 * fs / c.slot_samples / m + 2) * m;
    const AirTxPosition a = clock(c, firstNsOfSample(n * c.slot_samples, fs));
    const AirTxPosition b = clock(c, firstNsOfSample((n - 1) * c.slot_samples, fs));
    check(a.frame == 0 && a.superframe == n / m, std::string(c.name) + ": the first slot of a superframe");
    check(b.frame == 64 - c.P_pre && b.superframe + 1 == a.superframe, std::string(c.name) + ": the slot before it");
}

template <class F>
bool throwsInvalid(F f) {
    try { f(); } catch (const std::invalid_argument&) { return true; }
    return false;
}

}  // namespace

int main() {
    // Slot = P_pre x S x Ls + (3 + K) Ls samples.
    const Case cases[] = {
        make("FFT 64 at 12 kHz", plan(64, 8, 12000, 45), 5, 4, 17568),
        make("SSB", plan(256, 32, 8000, 65), 4, 1, 13824),
        make("FFT 128 at 24 kHz", plan(128, 16, 24000, 97), 3, 8, 33120),
        make("FFT 256 at 48 kHz", plan(256, 32, 48000, 197), 2, 8, 40608),
        make("FFT 1024 at 48 kHz", plan(1024, 128, 48000, 801), 2, 8, 51840),
        make("FFT 4096 at 192 kHz", plan(4096, 128, 192000, 1000), 2, 4, 5ull * 4224 + 4ull * 5 * 4224),
    };
    const Clock product = [](const Case& c, uint64_t ns) {
        return airPositionAt(c.plan, c.frame, c.K, c.P_pre, ns);
    };

    std::printf("[slot edges and monotonicity]\n");
    for (const Case& c : cases) {
        check(c.frame.ok, std::string(c.name) + ": frame accepted");
        if (!c.frame.ok) continue;
        edges(c, product);
        positions(c, product);
    }

    std::printf("[the largest sample rate a plan can hold]\n");
    {
        // A frame written by hand: no validator limits it, so this covers every
        // sample rate the plan's 32-bit field can carry.
        AirFrame f;
        f.ok = true;
        f.symbols = 81;
        f.frame_samples = 81ull * 5'000'000;
        const AirPlan p = plan(4'000'000, 1'000'000, 0xFFFFFFFFu, 2000);
        const uint32_t K = 16, P_pre = 8;
        const uint64_t slot = P_pre * f.frame_samples + 19ull * 5'000'000;
        const uint64_t ns = kSec2026 * kNs + 999'999'999ull;
        // T = sec x fs + floor(ns_part x fs / 1e9), by hand
        const uint64_t T = kSec2026 * 4294967295ull + 999999999ull * 4294967295ull / kNs;
        const AirTxPosition at = airPositionAt(p, f, K, P_pre, ns);
        const uint64_t want = (T + slot - 1) / slot;
        check(at.superframe * 8 + at.frame / 8 == want, "2026 at 4,294,967,295 Hz");
        check(throwsInvalid([&] { airPositionAt(p, f, K, P_pre, ~0ull); }),
              "a time whose sample count does not fit is refused");
    }

    std::printf("[refusals]\n");
    {
        const Case& c = cases[3];
        check(throwsInvalid([&] { airPositionAt(c.plan, c.frame, 2, 0, 0); }), "P_pre 0");
        check(throwsInvalid([&] { airPositionAt(c.plan, c.frame, 2, 6, 0); }), "P_pre 6");
        check(throwsInvalid([&] { airPositionAt(c.plan, c.frame, 2, 128, 0); }), "P_pre 128");
        check(throwsInvalid([&] { airPositionAt(c.plan, AirFrame{}, 2, 8, 0); }), "no frame");
        const AirTxPosition zero = airPositionAt(c.plan, c.frame, 2, 8, 0);
        check(zero.superframe == 0 && zero.frame == 0, "the epoch is superframe 0, frame 0");
        const uint64_t now = airClockNowNs();
        check(now > 1'700'000'000ull * kNs, "the clock reads a time after 2023");
    }

    std::printf("[control: rounding down in place of up]\n");
    {
        const Clock down = [](const Case& c, uint64_t ns) {
            const uint64_t fs = c.plan.sample_rate;
            const uint64_t T = ns / kNs * fs + ns % kNs * fs / kNs;
            const uint64_t slot = T / c.slot_samples;   // wrong on purpose
            const uint32_t m = 64 / c.P_pre;
            return AirTxPosition{slot / m, static_cast<uint32_t>(slot % m) * c.P_pre};
        };
        for (const Case& c : cases) {
            const int before = g_failures;
            g_quiet = true;
            edges(c, down);
            g_quiet = false;
            const bool caught = g_failures > before;
            g_failures = before;
            check(caught, std::string(c.name) + ": the edge checks catch a clock that rounds down");
        }
    }

    std::printf(g_failures == 0 ? "air_clock_test: all checks passed\n" : "air_clock_test: %d checks FAILED\n",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
