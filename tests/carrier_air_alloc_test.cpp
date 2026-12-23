/**
 * @file carrier_air_alloc_test.cpp
 * @brief CarrierTx on the stream air interface allocates nothing of its own on
 *        a frame: every operator new is counted, and no emitFrame() may make
 *        more calls than the stream encoder alone makes on the same frame.
 *        Five superframes a run, with and without preambles, mode changes
 *        inside, and the output buffer reserved.
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>
#if defined(_MSC_VER)
#include <malloc.h>   // _aligned_malloc, _aligned_free
#endif

namespace {
std::atomic<bool>     g_count_allocs{false};
std::atomic<uint64_t> g_allocs{0};

void countAlloc() {
    if (g_count_allocs.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
}
void* rawAlloc(std::size_t n) noexcept {
    countAlloc();
    return std::malloc(n ? n : 1);
}
void* rawAlignedAlloc(std::size_t n, std::size_t align) noexcept {
    countAlloc();
    if (align < sizeof(void*)) align = sizeof(void*);
#if defined(_MSC_VER)
    return _aligned_malloc(n ? n : 1, align);
#else
    // aligned_alloc wants a size that is a multiple of the alignment
    return std::aligned_alloc(align, ((n ? n : 1) + align - 1) / align * align);
#endif
}
void rawFree(void* p) noexcept { std::free(p); }
void rawAlignedFree(void* p) noexcept {
#if defined(_MSC_VER)
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void* orThrow(void* p) {
    if (!p) throw std::bad_alloc();
    return p;
}
} // namespace

// Not inlined: GCC otherwise sees free() on a pointer from operator new and
// reports a mismatched pair, although all forms are replaced here.
#if defined(__GNUC__)
#define GW_NOINLINE __attribute__((noinline))
#else
#define GW_NOINLINE
#endif
GW_NOINLINE void* operator new(std::size_t n) { return orThrow(rawAlloc(n)); }
GW_NOINLINE void* operator new[](std::size_t n) { return orThrow(rawAlloc(n)); }
GW_NOINLINE void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
GW_NOINLINE void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
GW_NOINLINE void* operator new(std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
GW_NOINLINE void* operator new[](std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
GW_NOINLINE void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
GW_NOINLINE void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
GW_NOINLINE void operator delete(void* p) noexcept { rawFree(p); }
GW_NOINLINE void operator delete[](void* p) noexcept { rawFree(p); }
GW_NOINLINE void operator delete(void* p, std::size_t) noexcept { rawFree(p); }
GW_NOINLINE void operator delete[](void* p, std::size_t) noexcept { rawFree(p); }
GW_NOINLINE void operator delete(void* p, const std::nothrow_t&) noexcept { rawFree(p); }
GW_NOINLINE void operator delete[](void* p, const std::nothrow_t&) noexcept { rawFree(p); }
GW_NOINLINE void operator delete(void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
GW_NOINLINE void operator delete[](void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
GW_NOINLINE void operator delete(void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
GW_NOINLINE void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
GW_NOINLINE void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { rawAlignedFree(p); }
GW_NOINLINE void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { rawAlignedFree(p); }

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

template <class F> uint64_t counted(F&& f) {
    g_allocs = 0;
    g_count_allocs = true;
    f();
    g_count_allocs = false;
    return g_allocs;
}

// The gate on one frame.
bool withinGate(uint64_t transmitter, uint64_t encoder) { return transmitter <= encoder; }

void run(const std::string& tag, const OFDMParams& ofdm, uint8_t A, uint8_t B) {
    CarrierModes m;
    m.declared = {A, B};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, m);
    cfg.tx_mode = A;
    CarrierTx tx(cfg);
    AirStreamConfig sc;
    sc.plan = cfg.air.plan;
    sc.mode = A;
    sc.P_pre = cfg.air.preamble_every_frames;
    AirStreamEncoder ref(sc);
    if (!ref.ok() || !ref.start(0, 0)) { check(false, tag + ": reference encoder"); return; }
    LinkPacketizer ref_pk;

    ComplexBuf out;
    out.reserve(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg));
    ComplexBuf cells(static_cast<size_t>(ref.frame().cells_per_frame));

    uint32_t next_id = 0;
    size_t over = 0, control_passed = 0, preambles = 0, plain = 0, changes = 0;
    uint64_t tx_total = 0, ref_total = 0;
    uint8_t mode = A;
    // There and back: the second request is made while the first is pending, so
    // the transmitter schedules it itself, on the frame after the change.
    bool asked = false, back_due = false;
    for (size_t i = 0; i < 5 * 64; ++i) {
        const uint32_t f = static_cast<uint32_t>(i % 64);
        const uint64_t Z = i / 64;
        while (tx.queuedBytes() < tx.framePayloadBytes() + 400) {
            LinkPacket p = airtest::testPacket(next_id++);
            tx.push(p.stream % 7, p.data.data(), p.data.size());
            ref_pk.push(p.stream % 7, p.data.data(), p.data.size());
        }
        if (i == 1) {
            uint64_t at = 0;
            check(tx.setMode(B) && tx.setMode(A) && ref.scheduleModeChange(B, at) && at == tx.pendingSuperframe(),
                  tag + ": the change is scheduled");
            asked = true;
        }
        const bool pre = tx.nextFrameHasPreamble();
        if (tx.mode() != mode) { mode = tx.mode(); ++changes; back_due = asked && mode == B; }

        out.clear();
        const uint64_t n_tx = counted([&] { tx.emitFrame(out); });
        const uint64_t n_ref = counted([&] {
            ref.emitFrame(Z, f, ref_pk, cells.data());
            if (back_due) {
                uint64_t at = 0;
                ref.scheduleModeChange(A, at);
            }
        });
        back_due = false;
        // Control: the same frame with one buffer of the transmitter's own.
        const uint64_t n_control = n_tx + counted([&] { ComplexBuf local(cells.size()); });
        if (!withinGate(n_tx, n_ref)) {
            ++over;
            if (over <= 4) std::printf("  %s frame %zu: %llu allocations, the encoder alone %llu\n", tag.c_str(), i,
                                       static_cast<unsigned long long>(n_tx), static_cast<unsigned long long>(n_ref));
        }
        if (n_tx == n_ref && withinGate(n_control, n_ref)) ++control_passed;
        tx_total += n_tx;
        ref_total += n_ref;
        ++(pre ? preambles : plain);
    }
    check(changes == 2 && tx.mode() == A && tx.pendingMode() == -1, tag + ": the mode went there and back");
    check(preambles > 0 && (cfg.air.preamble_every_frames == 1 || plain > 0), tag + ": frames of both kinds");
    check(over == 0, tag + ": no frame allocates more than the encoder alone");
    check(control_passed == 0, tag + ": control, a local buffer in the transmitter fails the gate");
    check(tx.queuedBytes() == ref_pk.queuedBytes(), tag + ": the same bytes were pulled");
    std::printf("  %s %u/%u: %zu preamble frames, %zu others, allocations %llu, encoder alone %llu\n", tag.c_str(),
                unsigned(A), unsigned(B), preambles, plain, static_cast<unsigned long long>(tx_total),
                static_cast<unsigned long long>(ref_total));
}

}  // namespace

int main() {
    const std::vector<airtest::Plan> plans = airtest::measuredPlans();
    OFDMParams tapered;
    tapered.cp_window_taper_pct = 25.f;
    run("FFT 64", plans[0].p, 12, 32);
    run("FFT 64", plans[0].p, 48, 12);
    run("SSB", plans[1].p, 48, 12);
    run("default", OFDMParams{}, 48, 12);
    run("default tapered", tapered, 48, 12);
    if (g_failures) { std::printf("carrier_air_alloc_test: %d FAILURES\n", g_failures); return 1; }
    std::printf("carrier_air_alloc_test: all checks passed\n");
    return 0;
}
