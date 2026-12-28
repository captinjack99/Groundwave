/**
 * @file air_frame.cpp
 * @brief Frame arithmetic of the stream air interface (see air_frame.hpp).
 */
#include "air_frame.hpp"

#include "ldpc.hpp"
#include "ofdm.hpp"
#include "reed_solomon.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <mutex>

namespace gw {

namespace {

uint64_t ceilDiv(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

std::string ms(uint64_t samples, uint32_t rate) {
    char b[32];
    std::snprintf(b, sizeof b, "%.1f ms", 1000.0 * static_cast<double>(samples) / rate);
    return b;
}

// Leading information positions a code never transmits. codeDims does not
// carry them, so the matrix is asked once per code.
uint64_t punctured(const LinkMode& m) {
    static std::mutex mtx;
    static std::map<uint32_t, uint64_t> cache;
    const uint32_t key = (static_cast<uint32_t>(m.rate) << 16) |
                         (static_cast<uint32_t>(m.block) << 8) |
                         static_cast<uint32_t>(m.construction);
    std::lock_guard<std::mutex> lk(mtx);
    const auto it = cache.find(key);
    if (it != cache.end()) return it->second;
    const auto H = buildLDPCMatrix(m.rate, m.block, m.construction);
    const uint64_t p0 = H->punctured;
    cache.emplace(key, p0);
    return p0;
}

AirCell cellAt(uint64_t S, uint64_t D, uint64_t u, uint64_t f_r) {
    AirCell c = airCellOfIndex(S, D, u);
    c.frame += f_r;
    return c;
}

} // namespace

// =========================================================================
// Plan, frame, cell index
// =========================================================================

AirPlan airPlanFromOfdm(const OFDMParams& ofdm) {
    return airPlanFromOfdm(ofdm, computeAllocation(ofdm).dataCount());
}

AirPlan airPlanFromOfdm(const OFDMParams& ofdm, size_t data_cells) {
    AirPlan p;
    p.fft_size    = ofdm.fft_size;
    p.cp_samples  = static_cast<uint32_t>(ofdm.cpLength());
    p.sample_rate = ofdm.sample_rate;
    p.data_cells  = static_cast<uint32_t>(data_cells);
    return p;
}

AirFrame airFrame(const AirPlan& plan) {
    AirFrame r;
    const uint64_t Ls = plan.symbolSamples();
    const uint64_t D  = plan.data_cells;
    const uint64_t fs = plan.sample_rate;
    if (Ls == 0 || D == 0 || fs == 0) {
        r.reason = "The plan has no symbol length, no data carriers, or no sample rate, so it has no frame.";
        return r;
    }
    const uint64_t by_time  = ceilDiv(static_cast<uint64_t>(kAirFrameMinMs) * fs, 1000 * Ls);
    const uint64_t by_cells = ceilDiv(kAirFrameRefCells, D);
    r.symbols            = std::max(by_time, by_cells);
    r.cells_per_frame    = r.symbols * D;
    r.frame_samples      = r.symbols * Ls;
    r.superframe_cells   = kAirSuperframeFrames * r.cells_per_frame;
    r.superframe_samples = kAirSuperframeFrames * r.frame_samples;

    if (r.symbols < 2) {
        r.reason = "The frame rule gives a frame of one symbol (symbols of " + ms(Ls, plan.sample_rate) +
                   " with " + std::to_string(D) + " data carriers), and a frame needs at least 2 symbols. "
                   "Use a shorter symbol (a smaller FFT or a higher sample rate) or fewer data carriers.";
        return r;
    }
    if (r.frame_samples > static_cast<uint64_t>(kAirFrameMaxSeconds) * fs) {
        r.reason = "The frame rule gives " + std::to_string(r.symbols) + " symbols of " +
                   ms(Ls, plan.sample_rate) + ", a frame of " + ms(r.frame_samples, plan.sample_rate) +
                   ", longer than the " + std::to_string(kAirFrameMaxSeconds) +
                   " s limit, with " + std::to_string(D) + " data carriers a symbol. "
                   "Widen the carrier or shorten the symbol.";
        return r;
    }
    // 64 S D / C_min <= 65535, kept as a product so nothing rounds.
    if (kAirSuperframeFrames * r.cells_per_frame >
        static_cast<uint64_t>(kAirMaxCodewordsPerSuperframe) * kAirMinCodewordCells) {
        r.reason = "A frame of " + std::to_string(r.cells_per_frame) + " cells (" + std::to_string(D) +
                   " data carriers, " + std::to_string(r.symbols) + " symbols) makes a superframe that could hold "
                   "more than " + std::to_string(kAirMaxCodewordsPerSuperframe) +
                   " codewords, more than the scrambler's 16-bit codeword number counts. "
                   "Use fewer data carriers or a longer symbol.";
        return r;
    }
    r.ok = true;
    return r;
}

uint64_t airCellIndex(uint64_t S, uint64_t D, uint64_t f, uint64_t s, uint64_t d) {
    return (f * S + s) * D + d;
}

AirCell airCellOfIndex(uint64_t S, uint64_t D, uint64_t q) {
    AirCell c;
    const uint64_t sd = S * D;
    c.frame   = q / sd;
    const uint64_t in_frame = q % sd;
    c.symbol  = static_cast<uint32_t>(in_frame / D);
    c.carrier = static_cast<uint32_t>(in_frame % D);
    return c;
}

// =========================================================================
// Per-mode quantities
// =========================================================================

AirModeInfo airModeInfo(uint8_t mode) {
    AirModeInfo i;
    i.mode = mode;
    const LinkMode* m = linkMode(mode);
    // A layered mode has no codeword of its own: each layer is coded as its base mode.
    if (!m || m->repeat == 0 || m->hierarchy) return i;
    const CodeDims d = codeDims(*m);
    const RSOuterPlan rs = planRSOuter(d.k / 8, m->rs_outer);
    if (m->rs_outer && !rs.active()) return i;
    if (rs.data_bytes <= kAirContainerOverheadBytes) return i;
    i.n_tx = d.n;
    i.k = d.k;
    i.p0 = punctured(*m);
    i.bps = bitsPerSymbol(m->mod);
    i.r = m->repeat;
    i.U = ceilDiv(i.n_tx, i.bps);
    i.C = i.U * i.r;
    i.B_full = rs.data_bytes - kAirContainerOverheadBytes;
    i.c_m = linkModeRefHeaderCopies(mode);
    i.rs_outer = m->rs_outer;
    i.defined = true;
    return i;
}

// =========================================================================
// Restart points and the grid
// =========================================================================

AirRestart airRestart(const AirFrame& frame, uint32_t f, bool preamble_restarts, uint32_t P_pre) {
    AirRestart r;
    if (!frame.ok) { r.reason = frame.reason; return r; }
    if (f >= kAirSuperframeFrames) {
        r.reason = "The frame counter is " + std::to_string(f) + "; it runs from 0 to " +
                   std::to_string(kAirSuperframeFrames - 1) + ".";
        return r;
    }
    if (!preamble_restarts) {
        r.f_r = 0;
        r.frames = kAirSuperframeFrames;
    } else {
        if (P_pre == 0 || (P_pre & (P_pre - 1)) != 0 || kAirSuperframeFrames % P_pre != 0) {
            r.reason = "The preamble interval of " + std::to_string(P_pre) +
                       " frames is not a power of two that divides " +
                       std::to_string(kAirSuperframeFrames) + ".";
            return r;
        }
        r.f_r = P_pre * (f / P_pre);
        r.frames = P_pre;
    }
    r.N   = static_cast<uint64_t>(r.frames) * frame.cells_per_frame;
    r.Q_r = static_cast<uint64_t>(r.f_r) * frame.cells_per_frame;
    r.ok  = true;
    return r;
}

AirPeriod airTailForLeftover(const AirModeInfo& mode, uint64_t L, bool has_full_codeword) {
    AirPeriod p;
    if (!mode.defined) { p.reason = "The mode is not defined."; return p; }
    if (L == 0 || L >= mode.C) { p.reason = "The leftover must be between 1 cell and one cell less than a codeword."; return p; }
    p.L = L;

    // Bits removed so that the shortened word fills L cells at most.
    const uint64_t sent_bits = (L / mode.r) * mode.bps;   // bits of one copy that fit
    const uint64_t over = mode.n_tx > sent_bits ? mode.n_tx - sent_bits : 0;
    const uint64_t Delta = 8 * ceilDiv(over, 8);

    bool shorten = Delta + mode.p0 <= mode.k       // the word keeps all its parity
                   && 4 * Delta <= 3 * mode.k;     // and at least a quarter of the information
    uint64_t B_sh = 0;
    if (shorten) {
        const uint64_t block = mode.k / 8 - Delta / 8;
        if (mode.rs_outer && !planRSOuter(block, true).active()) shorten = false;
        if (shorten) {
            const RSOuterPlan rs = planRSOuter(block, mode.rs_outer);
            if (rs.data_bytes <= kAirContainerOverheadBytes) shorten = false;
            else B_sh = rs.data_bytes - kAirContainerOverheadBytes;
        }
    }
    p.ok = true;
    if (shorten) {
        p.tail = AirTail::Shortened;
        p.Delta = Delta;
        p.n_sh = mode.n_tx - Delta;
        p.C_sh = ceilDiv(p.n_sh, mode.bps) * mode.r;
        p.repetition_cells = L - p.C_sh;
        p.B_sh = B_sh;
    } else if (has_full_codeword) {
        p.tail = AirTail::Repeat;
        p.repetition_cells = L;
    } else {
        p.tail = AirTail::Filler;
        p.filler_cells = L;
    }
    return p;
}

AirPeriod airPeriod(const AirModeInfo& mode, uint64_t N) {
    AirPeriod p;
    p.N = N;
    if (!mode.defined) { p.reason = "The mode is not defined or cannot carry a payload."; return p; }
    if (N == 0) { p.reason = "A period has no cells."; return p; }
    p.F = N / mode.C;
    p.L = N - p.F * mode.C;
    if (p.L != 0) {
        const AirPeriod t = airTailForLeftover(mode, p.L, p.F >= 1);
        p.tail = t.tail;
        p.Delta = t.Delta;
        p.n_sh = t.n_sh;
        p.C_sh = t.C_sh;
        p.repetition_cells = t.repetition_cells;
        p.filler_cells = t.filler_cells;
        p.B_sh = t.B_sh;
    }
    // The scrambler numbers the period's codewords with 16 bits.
    if (p.F + (p.tail == AirTail::Shortened ? 1 : 0) > kAirMaxCodewordsPerSuperframe) {
        p.reason = "A period of " + std::to_string(N) + " cells holds more than " +
                   std::to_string(kAirMaxCodewordsPerSuperframe) + " codewords of mode " +
                   std::to_string(mode.mode) + ", more than the scrambler's 16-bit codeword number counts.";
        return p;
    }
    p.payload_bytes = p.F * mode.B_full + p.B_sh;
    p.ok = true;
    return p;
}

// =========================================================================
// Interleaving
// =========================================================================

uint64_t airIlWindowCells(const AirPlan& plan) {
    const uint64_t Ls = plan.symbolSamples();
    return ceilDiv(static_cast<uint64_t>(kAirIlWindowMs) * plan.sample_rate, 1000 * Ls) * plan.data_cells;
}

AirConv airConvParams(const AirPlan& plan, const AirModeInfo& mode) {
    AirConv c;
    const uint64_t Ls = plan.symbolSamples();
    const uint64_t D  = plan.data_cells;
    if (!mode.defined || Ls == 0 || D == 0 || plan.sample_rate == 0) return c;
    const uint64_t by_time  = ceilDiv(static_cast<uint64_t>(kAirFrameMinMs) * plan.sample_rate, 1000 * Ls);
    const uint64_t by_cells = ceilDiv(static_cast<uint64_t>(kAirRefHeaderCellsPerCopy) * mode.c_m + mode.C, D);
    c.S_m = std::max(by_time, by_cells);
    // T = 3 S_m D / 4 is kept as the numerator over kAirConvDepthDen.
    const uint64_t Tnum = static_cast<uint64_t>(kAirConvDepthNum) * c.S_m * D;
    const uint64_t Tden = kAirConvDepthDen;
    c.B_c = 1 + std::max<uint64_t>(1, Tnum / (Tden * mode.C));
    c.P0  = ceilDiv(Tnum, Tden * (c.B_c - 1));
    c.M   = ceilDiv(c.P0, c.B_c);
    c.P   = c.M * c.B_c;
    c.D_il = (c.B_c - 1) * c.P;
    c.divides_superframe = (kAirSuperframeFrames % c.B_c) == 0;
    return c;
}

AirInterleaver airInterleaver(const AirPlan& plan, const AirModeInfo& mode, AirFraming framing) {
    AirInterleaver r;
    if (!mode.defined) { r.reason = "The mode is not defined or cannot carry a payload."; return r; }
    if (plan.symbolSamples() == 0 || plan.data_cells == 0 || plan.sample_rate == 0) {
        r.reason = "The plan has no symbol length, no data carriers, or no sample rate.";
        return r;
    }
    r.T_il = airIlWindowCells(plan);
    if (framing == AirFraming::Burst) {
        r.kind = AirInterleaverKind::Block;
        r.K_b = 1;
        r.delay_cells = 2 * mode.C;
        r.ok = true;
        return r;
    }
    r.robust = 2 * mode.C > r.T_il;
    if (r.robust) {
        r.kind = AirInterleaverKind::Convolutional;
        r.conv = airConvParams(plan, mode);
        r.delay_cells = 2 * mode.C + r.conv.D_il;
        if (!r.conv.divides_superframe) {
            r.reason = "The convolutional interleaver of mode " + std::to_string(mode.mode) + " needs " +
                       std::to_string(r.conv.B_c) + " branches, which does not divide the " +
                       std::to_string(kAirSuperframeFrames) + " frames of a superframe. "
                       "Choose another mode or plan.";
            return r;
        }
    } else {
        r.kind = AirInterleaverKind::Block;
        r.K_b = r.T_il / mode.C;
        r.delay_cells = 2 * r.K_b * mode.C;
    }
    r.ok = true;
    return r;
}

double airCellsToSymbols(const AirPlan& plan, uint64_t cells) {
    return static_cast<double>(cells) / static_cast<double>(plan.data_cells);
}

double airCellsToSeconds(const AirPlan& plan, uint64_t cells) {
    return static_cast<double>(cells) * static_cast<double>(plan.symbolSamples()) /
           (static_cast<double>(plan.data_cells) * static_cast<double>(plan.sample_rate));
}

uint64_t airBlockCount(uint64_t N, uint64_t K_b, uint64_t C) {
    return ceilDiv(N, K_b * C);
}

uint64_t airBlockLength(uint64_t N, uint64_t K_b, uint64_t C, uint64_t b) {
    const uint64_t start = b * K_b * C;
    if (start >= N) return 0;
    return std::min((b + 1) * K_b * C, N) - start;
}

std::vector<uint64_t> airBlockLengths(uint64_t N, uint64_t K_b, uint64_t C) {
    std::vector<uint64_t> v;
    const uint64_t n = airBlockCount(N, K_b, C);
    v.reserve(n);
    for (uint64_t b = 0; b < n; ++b) v.push_back(airBlockLength(N, K_b, C, b));
    return v;
}

uint32_t airBlockSeed(uint32_t interleaver_seed, uint64_t L_b) {
    return mix32(interleaver_seed, static_cast<uint32_t>(L_b), kAirCellPermTag);
}

uint64_t airConvChannelPosition(uint64_t Q, uint64_t B_c, uint64_t P) {
    return Q + (Q % B_c) * P;
}

int64_t airConvInputOfChannel(uint64_t X, uint64_t B_c, uint64_t P) {
    // P is a multiple of B_c, so the branch of the input is the branch of X.
    const uint64_t j = X % B_c;
    return static_cast<int64_t>(X) - static_cast<int64_t>(j * P);
}

bool airConvChannelIsStartupFiller(uint64_t X, uint64_t Q_s, uint64_t B_c, uint64_t P) {
    const int64_t n = airConvInputOfChannel(X, B_c, P);
    return n < static_cast<int64_t>(Q_s);
}

// =========================================================================
// Tune-in and a transmitter that starts inside a superframe
// =========================================================================

namespace {

AirBoundary boundary(const AirPlan& plan, uint8_t mode, bool preamble_restarts,
                     uint32_t P_pre, uint32_t f, bool transmitter) {
    AirBoundary b;
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) { b.reason = frame.reason; return b; }
    const AirModeInfo info = airModeInfo(mode);
    if (!info.defined) { b.reason = "The mode is not defined or cannot carry a payload."; return b; }
    b.restart = airRestart(frame, f, preamble_restarts, P_pre);
    if (!b.restart.ok) { b.reason = b.restart.reason; return b; }
    const AirInterleaver il = airInterleaver(plan, info, AirFraming::Broadcast);
    if (!il.ok) { b.reason = il.reason; return b; }
    const AirPeriod g = airPeriod(info, b.restart.N);
    if (!g.ok) { b.reason = g.reason; return b; }

    const uint64_t S = frame.symbols, D = plan.data_cells;
    const uint64_t N = g.N;
    b.kind = il.kind;
    b.u0 = static_cast<uint64_t>(f - b.restart.f_r) * frame.cells_per_frame;

    uint64_t base = 0;
    // Codewords start at w C for each full codeword and at F C for a shortened tail word.
    const uint64_t starts = g.F + (g.tail == AirTail::Shortened ? 1 : 0);
    if (il.kind == AirInterleaverKind::Convolutional) {
        uint64_t w = ceilDiv(b.u0, info.C);
        if (w >= starts) { w = 0; base = N; b.next_period = true; }
        b.index = w;
        b.u_start = base + w * info.C;
        // The last full codeword before a repeated tail, and a shortened word, are
        // decoded only when the tail has arrived, at the period's last cell.
        const bool to_end = (w == g.F) || (w + 1 == g.F && g.tail == AirTail::Repeat);
        const uint64_t last = to_end ? N - 1 : w * info.C + info.C - 1;
        b.u_complete = base + last + il.conv.D_il;
    } else {
        const uint64_t len = il.K_b * info.C;
        const uint64_t nb = airBlockCount(N, il.K_b, info.C);
        uint64_t k = ceilDiv(b.u0, len);
        // A block past the last codeword start holds repetition cells only. A transmitter that
        // starts there never sent the codeword they repeat, so it waits for the next period.
        if (k >= nb || (transmitter && k * il.K_b >= starts)) { k = 0; base = N; b.next_period = true; }
        b.index = k;
        b.u_start = base + k * len;
        b.u_complete = b.u_start + airBlockLength(N, il.K_b, info.C, k) - 1;
    }
    b.start    = cellAt(S, D, b.u_start, b.restart.f_r);
    b.complete = cellAt(S, D, b.u_complete, b.restart.f_r);
    b.filler_cells = b.u_start - b.u0;
    b.ok = true;
    return b;
}

} // namespace

AirBoundary airTuneIn(const AirPlan& plan, uint8_t mode, bool preamble_restarts,
                      uint32_t P_pre, uint32_t f) {
    return boundary(plan, mode, preamble_restarts, P_pre, f, false);
}

AirBoundary airTxStart(const AirPlan& plan, uint8_t mode, bool preamble_restarts,
                       uint32_t P_pre, uint32_t f) {
    return boundary(plan, mode, preamble_restarts, P_pre, f, true);
}

// =========================================================================
// Bursts
// =========================================================================

uint64_t airBurstMinSymbols(const AirPlan& plan, const AirFrame& frame, AirBurstFloor floor) {
    if (floor == AirBurstFloor::OneFrame) return frame.symbols;
    return ceilDiv(kAirBurstFloorCells, plan.data_cells);
}

AirBurst airBurst(const AirPlan& plan, uint8_t mode, uint64_t n_sym, AirBurstFloor floor) {
    AirBurst r;
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) { r.reason = frame.reason; return r; }
    const AirModeInfo info = airModeInfo(mode);
    if (!info.defined) { r.reason = "The mode is not defined or cannot carry a payload."; return r; }
    r.n_sym = n_sym;
    r.n_min = airBurstMinSymbols(plan, frame, floor);
    const uint64_t n_max = static_cast<uint64_t>(kAirSuperframeFrames) * frame.symbols;
    if (n_sym < r.n_min) {
        r.reason = "A burst of " + std::to_string(n_sym) + " symbols is shorter than the shortest burst of " +
                   std::to_string(r.n_min) + " symbols, which the receiver can still read the mode from.";
        return r;
    }
    if (n_sym > n_max) {
        r.reason = "A burst of " + std::to_string(n_sym) + " symbols is longer than " +
                   std::to_string(n_max) + " symbols (" + std::to_string(kAirSuperframeFrames) +
                   " frames). Send the message in more bursts.";
        return r;
    }
    r.N = n_sym * plan.data_cells;
    r.frames = ceilDiv(n_sym, frame.symbols);
    r.last_frame_symbols = n_sym - (r.frames - 1) * frame.symbols;
    r.period = airPeriod(info, r.N);
    if (!r.period.ok) { r.reason = r.period.reason; return r; }
    r.capacity_bytes = r.period.payload_bytes;
    r.ok = true;
    return r;
}

AirBurst airBurstFor(const AirPlan& plan, uint8_t mode, uint64_t message_bytes, AirBurstFloor floor) {
    AirBurst r;
    if (message_bytes == 0) { r.reason = "There is nothing to send."; return r; }
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) { r.reason = frame.reason; return r; }
    const uint64_t n_min = airBurstMinSymbols(plan, frame, floor);
    const uint64_t n_max = static_cast<uint64_t>(kAirSuperframeFrames) * frame.symbols;
    uint64_t best = 0;
    for (uint64_t n = n_min; n <= n_max; ++n) {
        AirBurst b = airBurst(plan, mode, n, floor);
        if (!b.ok) return b;
        if (b.capacity_bytes >= message_bytes) return b;
        best = std::max(best, b.capacity_bytes);
    }
    r.n_min = n_min;
    r.reason = "No burst of " + std::to_string(n_min) + " to " + std::to_string(n_max) +
               " symbols holds " + std::to_string(message_bytes) + " bytes (the longest holds " +
               std::to_string(best) + "). Send the message in more bursts.";
    return r;
}

// =========================================================================
// Preamble
// =========================================================================

AirPreamble airPreamble(const AirPlan& plan, uint32_t K) {
    AirPreamble r;
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) { r.reason = frame.reason; return r; }
    if (plan.fft_size % 4 != 0) {
        r.reason = "The FFT size must be a multiple of 4 for the short training block.";
        return r;
    }
    const uint64_t Ls = plan.symbolSamples();
    const uint64_t den = frame.symbols * Ls;
    // round(fs / (S Ls)), halves up, on integers.
    r.P_1 = std::max<uint64_t>(1, (2 * static_cast<uint64_t>(plan.sample_rate) + den) / (2 * den));
    // Smallest n >= 0 with P_1^2 < 2^(2 n + 1).
    uint32_t n = 0;
    const uint64_t sq = r.P_1 * r.P_1;
    while (n < 30 && sq >= (static_cast<uint64_t>(1) << (2 * n + 1))) ++n;
    r.P_pre = 1u << n;
    if (kAirSuperframeFrames % r.P_pre != 0) {
        r.reason = "The preamble interval of " + std::to_string(r.P_pre) +
                   " frames does not divide the " + std::to_string(kAirSuperframeFrames) +
                   " frames of a superframe.";
        return r;
    }
    r.short_block_samples = 5ull * plan.fft_size / 2;
    r.pad_samples = static_cast<uint64_t>(kAirPreambleShortSymbols) * Ls - r.short_block_samples;
    r.padded_samples = (static_cast<uint64_t>(kAirPreambleShortSymbols) + K) * Ls;
    r.ok = true;
    return r;
}

// =========================================================================
// Capacity
// =========================================================================

double AirRate::bitsPerSecond() const {
    if (air_samples == 0) return 0.0;
    return 8.0 * static_cast<double>(payload_bytes) * static_cast<double>(sample_rate) /
           static_cast<double>(air_samples);
}

AirRate airNetRate(const AirPlan& plan, uint8_t mode, AirPreambles preambles,
                   bool preamble_restarts, uint32_t K) {
    AirRate r;
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) { r.reason = frame.reason; return r; }
    const AirModeInfo info = airModeInfo(mode);
    if (!info.defined) { r.reason = "The mode is not defined or cannot carry a payload."; return r; }
    r.sample_rate = plan.sample_rate;
    if (preambles != AirPreambles::Cadence && preamble_restarts) {
        r.reason = "The grid can restart at preambles only where they are sent at the full cadence.";
        return r;
    }
    if (preambles == AirPreambles::None) {
        const AirPeriod p = airPeriod(info, frame.superframe_cells);
        r.payload_bytes = p.payload_bytes;
        r.air_samples = frame.superframe_samples;
        r.ok = true;
        return r;
    }
    const AirPreamble pre = airPreamble(plan, K);
    if (!pre.ok) { r.reason = pre.reason; return r; }
    r.n_pre = kAirSuperframeFrames / airPreambleEvery(preambles, pre.P_pre);
    r.preamble_samples = pre.padded_samples;
    uint64_t periods = 1;
    uint64_t N = frame.superframe_cells;
    if (preamble_restarts) {
        periods = r.n_pre;
        N = static_cast<uint64_t>(pre.P_pre) * frame.cells_per_frame;
    }
    const AirPeriod p = airPeriod(info, N);
    r.payload_bytes = periods * p.payload_bytes;
    r.air_samples = frame.superframe_samples + static_cast<uint64_t>(r.n_pre) * pre.padded_samples;
    r.ok = true;
    return r;
}

} // namespace gw
