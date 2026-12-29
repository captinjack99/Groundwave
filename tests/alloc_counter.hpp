/**
 * @file alloc_counter.hpp
 * @brief Allocation counter for tests: replaces the whole family of global
 *        operator new and delete. Include it in one source file of a program.
 *
 * Use: g_allocs = 0; g_count_allocs = true; ... g_count_allocs = false; and
 * read g_allocs.
 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <new>
#if defined(_MSC_VER)
#include <malloc.h>
#endif

// Not inlined: GCC otherwise sees free() on a pointer from operator new and
// reports a mismatched pair, although both halves are replaced here.
#if defined(__GNUC__)
#define GW_NOINLINE __attribute__((noinline))
#else
#define GW_NOINLINE
#endif

// Counts calls to the global allocation functions while armed. The whole
// family is replaced (plain, array, nothrow, and over-aligned, with every
// matching delete), so each block is counted and each block is released by the
// function that matches the one that made it. Replacing only the throwing plain forms left the nothrow new
// of std::stable_sort's temporary buffer to the system allocator while the
// replaced delete freed it with free(), a mismatch the address sanitizer
// reports, and left those allocations out of the count.
static std::atomic<bool> g_count_allocs{false};
static std::atomic<long> g_allocs{0};
// The Debug library of MSVC allocates a block of its own for every container
// made or moved: a test of code that makes one has nothing to count there.
#if defined(_ITERATOR_DEBUG_LEVEL) && _ITERATOR_DEBUG_LEVEL > 0
[[maybe_unused]] constexpr bool kContainersAllocate = true;
#else
[[maybe_unused]] constexpr bool kContainersAllocate = false;
#endif
namespace {
void countAlloc() {
    if (g_count_allocs.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
}
GW_NOINLINE void* rawAlloc(std::size_t n) noexcept {
    countAlloc();
    return std::malloc(n ? n : 1);
}
GW_NOINLINE void* rawAlignedAlloc(std::size_t n, std::size_t align) noexcept {
    countAlloc();
    if (align < sizeof(void*)) align = sizeof(void*);
#if defined(_MSC_VER)
    return _aligned_malloc(n ? n : 1, align);
#else
    // aligned_alloc wants a size that is a multiple of the alignment
    return std::aligned_alloc(align, ((n ? n : 1) + align - 1) / align * align);
#endif
}
GW_NOINLINE void rawFree(void* p) noexcept { std::free(p); }
GW_NOINLINE void rawAlignedFree(void* p) noexcept {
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
void* operator new(std::size_t n) { return orThrow(rawAlloc(n)); }
void* operator new[](std::size_t n) { return orThrow(rawAlloc(n)); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
void* operator new(std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
void* operator new[](std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
void operator delete(void* p) noexcept { rawFree(p); }
void operator delete[](void* p) noexcept { rawFree(p); }
void operator delete(void* p, std::size_t) noexcept { rawFree(p); }
void operator delete[](void* p, std::size_t) noexcept { rawFree(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { rawFree(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { rawFree(p); }
void operator delete(void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete[](void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
