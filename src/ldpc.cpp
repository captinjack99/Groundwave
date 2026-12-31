/**
 * @file ldpc.cpp
 * @brief LDPC codec implementation
 *
 * Matrix construction:
 *   QC-LDPC with base matrix B (m_b × n_b). Each entry B[i][j] is either
 *   -1 (zero block) or a circulant shift value 0..q-1. The expanded H has
 *   dimensions (m_b*q) × (n_b*q).
 *
 * Encoding (IRA structure):
 *   The parity portion of H has staircase structure:
 *     H_parity = [I; I+shift(1); I+shift(2); ...]  (lower bidiagonal)
 *   This gives O(n) encoding: p[0] = Σ(info contributions to check 0),
 *   p[i] = p[i-1] XOR Σ(info contributions to check i).
 *
 * Decoding (Normalized Min-Sum BP):
 *   Check node: sign-product × min-magnitude × normalization_factor
 *   Variable node: channel LLR + sum of incoming check messages
 *   Early termination when all parity checks pass.
 */

#include "ldpc.hpp"
#include "four.hpp"
#include <cmath>
#include <cstring>
#include <algorithm>
#include <numeric>
#include <limits>
#include <map>
#include <unordered_map>
#include <utility>
#include <climits>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Bit manipulation helpers
// =========================================================================

namespace {

inline bool getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1;
}

inline void setBit(uint8_t* d, size_t i, bool v) {
    if (v) d[i >> 3] |=  (uint8_t(1) << (7 - (i & 7)));
    else   d[i >> 3] &= ~(uint8_t(1) << (7 - (i & 7)));
}

// Deterministic PRNG for matrix construction
struct PRNG {
    uint32_t state;
    explicit PRNG(uint32_t seed) : state(seed) {}
    uint32_t next() {
        state = state * 1103515245u + 12345u;
        return state;
    }
    uint32_t nextRange(uint32_t max) {
        return next() % max;
    }
};

} // anonymous

// =========================================================================
// Base Matrix Definitions
//
// Format: base_matrix[check_row][var_col] = circulant_shift or -1
// Columns 0..k_base-1 are information, k_base..n_base-1 are parity.
// Parity columns have staircase structure (enforced in expansion).
//
// These base matrices are designed for girth >= 6 with variable node
// degree 3-4 (information) and degree 2 (parity, from staircase).
// =========================================================================

namespace {

struct BaseMatrixDef {
    size_t m_base;  // check rows
    size_t k_base;  // info columns
    size_t n_base;  // total columns (k_base + m_base for IRA)

    // info_connections[check][col] = shift value, or -1 if absent
    // Only info columns; parity columns are always staircase.
    std::vector<std::vector<int>> info_shifts;
};

// Generate a base matrix with good properties using PEG-like deterministic construction
BaseMatrixDef generateBaseMatrix(size_t m_base, size_t k_base, uint32_t seed,
                                 size_t q) {
    BaseMatrixDef B;
    B.m_base = m_base;
    B.k_base = k_base;
    B.n_base = k_base + m_base;
    // Circulant shifts are drawn from [0, q) so the full lifting space is
    // used. Previously they were drawn from a hardcoded [0, 90), so for the
    // Normal block (q=360) only 1/4 of the shift range was exercised,
    // reducing girth/cycle diversity for the n=8640 code.
    const uint32_t shift_mod = static_cast<uint32_t>(q > 0 ? q : 90);

    // Target column weight for info columns: ~3-4 connections per column
    size_t target_col_weight = std::min(size_t(4), m_base);

    B.info_shifts.resize(m_base, std::vector<int>(k_base, -1));

    PRNG rng(seed);

    // For each info column, connect it to target_col_weight check nodes
    for (size_t col = 0; col < k_base; ++col) {
        // Track which rows this column is connected to
        std::vector<bool> connected(m_base, false);
        size_t count = 0;

        // First connection: distribute evenly
        size_t first_row = col % m_base;
        B.info_shifts[first_row][col] = static_cast<int>(rng.nextRange(shift_mod));
        connected[first_row] = true;
        count++;

        // Additional connections: pick rows with lowest current degree
        while (count < target_col_weight) {
            // Find row with minimum degree (not already connected)
            size_t best_row = 0;
            int best_degree = static_cast<int>(k_base) + 1;
            size_t start = rng.nextRange(static_cast<uint32_t>(m_base));

            for (size_t ri = 0; ri < m_base; ++ri) {
                size_t r = (start + ri) % m_base;
                if (connected[r]) continue;

                int deg = 0;
                for (size_t c = 0; c < k_base; ++c) {
                    if (B.info_shifts[r][c] >= 0) deg++;
                }
                if (deg < best_degree) {
                    best_degree = deg;
                    best_row = r;
                }
            }

            if (!connected[best_row]) {
                // Bug fix: original code wrote `info_shifts[best_row][best_row]`
                // first (out-of-bounds for the column index when best_row >=
                // k_base — heap corruption on rate 1/4 / 1/3 / 2/5 etc.)
                // Only the second write (the legit `[best_row][col]`) is
                // needed; drop the buggy first one.
                B.info_shifts[best_row][col] =
                    static_cast<int>(rng.nextRange(shift_mod));
                connected[best_row] = true;
                count++;
            } else {
                break; // all rows connected
            }
        }
    }

    return B;
}

} // anonymous

// =========================================================================
// Protograph (girth-conditioned QC-LDPC) construction
//
// The information part is built in two stages:
//   1. buildInfoConnectivity — decide WHICH base cells are non-zero,
//      balancing check-row degrees (same philosophy as the legacy
//      generator). No shift values yet.
//   2. assignGirthShifts    — choose each non-zero cell's circulant shift
//      greedily so the LIFTED Tanner graph is free of 4-cycles
//      (girth >= 6). The IRA staircase parity (fixed shifts) is included
//      in the cycle bookkeeping so info<->parity 4-cycles are avoided too.
//
// A lifted 4-cycle exists between base columns a,b iff two rows r1,r2 both
// connect a and b with equal shift differences:
//   shift(r1,a) - shift(r1,b)  ==  shift(r2,a) - shift(r2,b)  (mod q).
// We therefore track, per column pair, the multiset of per-row shift
// differences and reject any shift that would repeat a difference.
// =========================================================================

namespace {

inline int modq(long long x, long long q) {
    long long r = x % q;
    return static_cast<int>(r < 0 ? r + q : r);
}

// present[br][bc] = true where info cell (br,bc) is non-zero.
std::vector<std::vector<bool>> buildInfoConnectivity(
        size_t m_base, size_t k_base, size_t col_weight, uint32_t seed) {
    std::vector<std::vector<bool>> present(m_base, std::vector<bool>(k_base, false));
    std::vector<int> row_deg(m_base, 0);
    PRNG rng(seed);

    const size_t target = std::min(col_weight, m_base);
    for (size_t col = 0; col < k_base; ++col) {
        size_t cnt = 0;
        // First connection: spread evenly across rows by column index.
        size_t first_row = col % m_base;
        present[first_row][col] = true;
        row_deg[first_row]++;
        cnt++;
        // Remaining connections: lowest-degree not-yet-connected row,
        // with a randomized start so ties break differently per column.
        while (cnt < target) {
            size_t start = rng.nextRange(static_cast<uint32_t>(m_base));
            size_t best = m_base;
            int best_deg = INT_MAX;
            for (size_t ri = 0; ri < m_base; ++ri) {
                size_t r = (start + ri) % m_base;
                if (present[r][col]) continue;
                if (row_deg[r] < best_deg) { best_deg = row_deg[r]; best = r; }
            }
            if (best == m_base) break;
            present[best][col] = true;
            row_deg[best]++;
            cnt++;
        }
    }
    return present;
}

// Returns info_shifts[br][bc] (shift value, or -1 if cell absent), with
// shifts chosen for girth >= 6 against the info cells AND the fixed IRA
// staircase parity cells.
std::vector<std::vector<int>> assignGirthShifts(
        const std::vector<std::vector<bool>>& present,
        size_t m_base, size_t k_base, size_t q, uint32_t seed) {
    // pair_diffs[(a,b)] (a<b, full-base column indices) = list of per-shared-
    // row shift differences (shift(r,a)-shift(r,b)) mod q seen so far.
    std::map<std::pair<uint32_t, uint32_t>, std::vector<int>> pair_diffs;
    // row_entries[r] = (full-base column, shift) cells already placed in row r.
    std::vector<std::vector<std::pair<uint32_t, int>>> row_entries(m_base);

    auto orientedDiff = [&](uint32_t cA, int sA, uint32_t cB, int sB)
            -> std::pair<std::pair<uint32_t, uint32_t>, int> {
        if (cA < cB) return {{cA, cB}, modq((long long)sA - sB, (long long)q)};
        else         return {{cB, cA}, modq((long long)sB - sA, (long long)q)};
    };
    // Number of 4-cycles a placement at (row,col,s) would create.
    auto conflicts = [&](uint32_t row, uint32_t col, int s) -> int {
        int c = 0;
        for (const auto& e : row_entries[row]) {
            auto od = orientedDiff(col, s, e.first, e.second);
            auto it = pair_diffs.find(od.first);
            if (it != pair_diffs.end() &&
                std::find(it->second.begin(), it->second.end(), od.second)
                    != it->second.end())
                ++c;
        }
        return c;
    };
    auto place = [&](uint32_t row, uint32_t col, int s) {
        for (const auto& e : row_entries[row]) {
            auto od = orientedDiff(col, s, e.first, e.second);
            pair_diffs[od.first].push_back(od.second);
        }
        row_entries[row].push_back({col, s});
    };

    // 1. Place the fixed IRA staircase parity cells first (col = k_base+p):
    //    diagonal (row p) shift 0, sub-diagonal (row p, prev parity col) shift 1.
    for (size_t p = 0; p < m_base; ++p) {
        place(static_cast<uint32_t>(p),
              static_cast<uint32_t>(k_base + p), 0);
        if (p > 0)
            place(static_cast<uint32_t>(p),
                  static_cast<uint32_t>(k_base + (p - 1)), 1);
    }

    // 2. Greedily assign info shifts.
    std::vector<std::vector<int>> info_shifts(
        m_base, std::vector<int>(k_base, -1));
    PRNG rng(seed);
    std::vector<int> cand(q);
    std::iota(cand.begin(), cand.end(), 0);

    for (size_t bc = 0; bc < k_base; ++bc) {
        for (size_t br = 0; br < m_base; ++br) {
            if (!present[br][bc]) continue;
            // Deterministic Fisher-Yates shuffle of candidate shifts so the
            // search order is well-mixed but reproducible.
            for (size_t i = q; i > 1; --i) {
                size_t j = rng.nextRange(static_cast<uint32_t>(i));
                std::swap(cand[i - 1], cand[j]);
            }
            int best_shift = cand[0];
            int best_conf = INT_MAX;
            for (int s : cand) {
                int c = conflicts(static_cast<uint32_t>(br),
                                  static_cast<uint32_t>(bc), s);
                if (c < best_conf) { best_conf = c; best_shift = s; }
                if (c == 0) break;  // girth-6 preserved; take it
            }
            info_shifts[br][bc] = best_shift;
            place(static_cast<uint32_t>(br),
                  static_cast<uint32_t>(bc), best_shift);
        }
    }
    return info_shifts;
}

// Expand a base info-shift matrix + the fixed IRA staircase into the full
// sparse lifted H. Shared by the Legacy and Protograph builders.
std::shared_ptr<LDPCMatrix> expandBase(
        size_t m_base, size_t k_base, size_t q,
        const std::vector<std::vector<int>>& info_shifts) {
    const size_t n_base = k_base + m_base;

    auto H = std::make_shared<LDPCMatrix>();
    H->q = q;
    H->n = n_base * q;
    H->k = k_base * q;
    H->m = m_base * q;
    H->rows.resize(H->m);
    H->cols.resize(H->n);

    // Information columns: circulant blocks from the base shifts.
    for (size_t br = 0; br < m_base; ++br) {
        for (size_t bc = 0; bc < k_base; ++bc) {
            if (info_shifts[br][bc] < 0) continue;
            int shift = info_shifts[br][bc] % static_cast<int>(q);
            for (size_t i = 0; i < q; ++i) {
                uint32_t row = static_cast<uint32_t>(br * q + i);
                uint32_t col = static_cast<uint32_t>(
                    bc * q + ((i + static_cast<size_t>(shift)) % q));
                H->rows[row].push_back(col);
                H->cols[col].push_back(row);
            }
        }
    }

    // Parity columns: staircase (IRA) — diagonal identity + shift-1 sub-diagonal.
    //
    // Parity column block j is referenced by check block j (diagonal) and
    // by check block j+1 (sub-diagonal). The sub-diagonal is emitted only
    // for br > 0, so the accumulator is never closed and the LAST parity
    // circulant — the final q codeword positions — has no j+1 row: its q
    // columns have variable-node degree 1
    // (a bit-level DVB-S2 staircase leaves exactly one such column, not q).
    // Those q bits are the weakest in the codeword and carry most of the
    // residual errors after min-sum BP, which is why a block can fail its
    // syndrome check while its information bits are bit-exact. Closing the
    // accumulator would change H for every rate and block size and break
    // interoperability with already-encoded material, so H is left alone
    // for now; the delivery side is handled instead — acceptance is
    // decided by Reed-Solomon plus the frame CRC32, never by
    // LDPCDecodeResult::converged (see ldpc.hpp).
    size_t parity_col_start = k_base * q;
    for (size_t br = 0; br < m_base; ++br) {
        for (size_t i = 0; i < q; ++i) {
            uint32_t row = static_cast<uint32_t>(br * q + i);
            uint32_t col = static_cast<uint32_t>(parity_col_start + br * q + i);
            H->rows[row].push_back(col);
            H->cols[col].push_back(row);
        }
        if (br > 0) {
            for (size_t i = 0; i < q; ++i) {
                uint32_t row = static_cast<uint32_t>(br * q + i);
                uint32_t col = static_cast<uint32_t>(
                    parity_col_start + (br - 1) * q + ((i + 1) % q));
                H->rows[row].push_back(col);
                H->cols[col].push_back(row);
            }
        }
    }
    return H;
}

// Legacy base dimensions + deterministic seed for a rate.
struct LegacyParams { size_t m_base; size_t k_base; uint32_t seed; };
LegacyParams legacyParams(FECRate rate) {
    switch (rate) {
        case FECRate::Rate_1_4:  return {18, 6,  0x1A2B3C4Du};
        case FECRate::Rate_1_3:  return {16, 8,  0x2B3C4D5Eu};
        case FECRate::Rate_2_5:  return {15, 10, 0x3C4D5E6Fu};
        case FECRate::Rate_1_2:  return {12, 12, 0x4D5E6F70u};
        case FECRate::Rate_3_5:  return {10, 15, 0x5E6F7081u};
        case FECRate::Rate_2_3:  return {8,  16, 0x6F708192u};
        case FECRate::Rate_3_4:  return {6,  18, 0x708192A3u};
        case FECRate::Rate_4_5:  return {5,  20, 0x8192A3B4u};
        case FECRate::Rate_5_6:  return {4,  20, 0x92A3B4C5u};
        case FECRate::Rate_8_9:  return {3,  24, 0xA3B4C5D6u};
        case FECRate::Rate_9_10: return {3,  27, 0xB4C5D6E7u};
        default:                 return {12, 12, 0x4D5E6F70u};
    }
}

// Protograph base-lifting factor g: the high rates whose legacy base is too
// short (m_base <= 5) get a TALLER base (m_base*g rows) with a smaller
// circulant (q/g) so the lifted (n,k,m) are unchanged but there is room to
// kill 4-cycles. g must divide q (90 and 360 both divide by 2 and 3).
size_t protographScale(FECRate rate) {
    switch (rate) {
        case FECRate::Rate_9_10: return 3;  // m_base 3 -> 9,  q 90->30 / 360->120
        case FECRate::Rate_8_9:  return 3;  // m_base 3 -> 9
        case FECRate::Rate_4_5:  return 2;  // m_base 5 -> 10, q 90->45 / 360->180
        case FECRate::Rate_5_6:  return 2;  // m_base 4 -> 8
        default:                 return 1;  // base already tall enough
    }
}

} // anonymous

// =========================================================================
// Build Full LDPC Matrix from Base Matrix
// =========================================================================

std::shared_ptr<LDPCMatrix> buildLDPCMatrix(FECRate rate, LDPCBlockSize blk,
                                            LDPCConstruction construction) {
    size_t q_full;
    switch (blk) {
        case LDPCBlockSize::Short:  q_full = 90;  break;
        case LDPCBlockSize::Normal: q_full = 360; break;
        default: q_full = 90;
    }

    if (construction == LDPCConstruction::LowRate) {
        if (!hasLowRateLDPC(rate, blk))
            throw std::invalid_argument(
                "LDPCConstruction::LowRate is defined only for rates 1/4, 1/3 "
                "and 2/5 at the Short block");
        return liftLDPCProtograph(lowRateLDPCProtograph(rate));
    }

    LegacyParams lp = legacyParams(rate);

    if (construction == LDPCConstruction::Legacy) {
        BaseMatrixDef B = generateBaseMatrix(lp.m_base, lp.k_base, lp.seed, q_full);
        return expandBase(lp.m_base, lp.k_base, q_full, B.info_shifts);
    }

    // Protograph: lift the base by g (q shrinks so n,k,m are invariant).
    size_t g = protographScale(rate);
    if (g == 0 || (q_full % g) != 0) g = 1;  // safety: keep q integer
    size_t m_base = lp.m_base * g;
    size_t k_base = lp.k_base * g;
    size_t q      = q_full / g;
    // Info variable-node degree. The taller high-rate bases (m_base >= 8)
    // support degree 4, which strengthens variable nodes and breaks the
    // small min-sum trapping sets that degree-3 high-rate codes fall into
    // (a degree-3 9/10 protograph stalls at a 5-check near-codeword under
    // the dense QAM256 LLR profile). Low rates (g=1) keep their legacy degree.
    size_t col_weight = std::min<size_t>(4, m_base);

    auto present = buildInfoConnectivity(m_base, k_base, col_weight, lp.seed);
    auto info_shifts = assignGirthShifts(present, m_base, k_base, q,
                                         lp.seed ^ 0x9E3779B9u);
    return expandBase(m_base, k_base, q, info_shifts);
}

// =========================================================================
// Protograph lifting (LowRate and any explicit base matrix)
//
// Lifting convention, as in expandBase(): a '1' cell (br, bc) with shift s
// connects check br*q + i to variable bc*q + ((i + s) mod q). The parity
// diagonal is the identity (s = 0); the bottom-right '2' cell is the
// identity plus the bit-level accumulator (check t also holds variable t-1
// of the same block, t >= 1), which gives every bit of the last parity
// block degree 2 except its bit q-1.
//
// Shift search. Cells are placed one at a time into the lifted graph built
// so far, columns in order of increasing base degree (as PEG places its
// lowest-degree variables first). For a cell (br, bc) and a candidate s the
// new circulant closes a cycle of length d+1 through check br*q+i for every
// variable at graph distance d from it, so:
//   - a 4-cycle exists iff some variable bc*q + ((i+s) mod q) is at distance
//     3 from check br*q+i; this is checked for every i, so the result has no
//     4-cycles by construction (verified again after the lift);
//   - the number of 6-cycles it creates is the number of shortest paths of
//     length 5, counted from a sample of rows i (all rows are equivalent
//     except near the accumulator, so a sample is representative).
// The shift with no 4-cycle and the fewest 6-cycles wins; ties go to the
// first in a Fisher-Yates order drawn from the seeded PRNG.
// =========================================================================

namespace {

struct LiftGraph {
    size_t n = 0, m = 0;
    std::vector<std::vector<uint32_t>> vadj, cadj;
    void add(uint32_t c, uint32_t v) { cadj[c].push_back(v); vadj[v].push_back(c); }
};

// Breadth-first search from check `c0` to `max_depth` edges. Variables sit
// at odd distances. dist/paths are indexed by variable; touched lists the
// variables reached so they can be reset cheaply.
struct LiftBFS {
    std::vector<int> vdist, cdist;
    std::vector<uint64_t> vpaths, cpaths;
    std::vector<uint32_t> vtouched, ctouched;
    void resize(size_t n, size_t m) {
        vdist.assign(n, -1); cdist.assign(m, -1);
        vpaths.assign(n, 0); cpaths.assign(m, 0);
    }
    void reset() {
        for (uint32_t v : vtouched) { vdist[v] = -1; vpaths[v] = 0; }
        for (uint32_t c : ctouched) { cdist[c] = -1; cpaths[c] = 0; }
        vtouched.clear(); ctouched.clear();
    }
    void run(const LiftGraph& g, uint32_t c0, int max_depth) {
        reset();
        std::vector<uint32_t> frontier{c0}, next;
        cdist[c0] = 0; cpaths[c0] = 1; ctouched.push_back(c0);
        bool at_checks = true;
        for (int d = 1; d <= max_depth && !frontier.empty(); ++d) {
            next.clear();
            for (uint32_t x : frontier) {
                if (at_checks) {
                    for (uint32_t v : g.cadj[x]) {
                        if (vdist[v] < 0) { vdist[v] = d; vtouched.push_back(v); next.push_back(v); }
                        if (vdist[v] == d) vpaths[v] += cpaths[x];
                    }
                } else {
                    for (uint32_t c : g.vadj[x]) {
                        if (cdist[c] < 0) { cdist[c] = d; ctouched.push_back(c); next.push_back(c); }
                        if (cdist[c] == d) cpaths[c] += vpaths[x];
                    }
                }
            }
            frontier.swap(next);
            at_checks = !at_checks;
        }
    }
};

} // anonymous

std::shared_ptr<LDPCMatrix> liftLDPCProtograph(const LDPCProtograph& P) {
    const size_t mb = P.rows.size();
    if (mb == 0 || P.q < 2)
        throw std::invalid_argument("liftLDPCProtograph: empty base or q < 2");
    const size_t nb = P.rows[0].size();
    if (nb <= mb)
        throw std::invalid_argument("liftLDPCProtograph: base has no information columns");
    const size_t kb = nb - mb;
    if (P.punctured > kb)
        throw std::invalid_argument("liftLDPCProtograph: punctured columns must be information columns");
    for (size_t r = 0; r < mb; ++r) {
        if (P.rows[r].size() != nb)
            throw std::invalid_argument("liftLDPCProtograph: ragged base rows");
        for (size_t c = 0; c < nb; ++c) {
            const char ch = P.rows[r][c];
            const bool last = (r == mb - 1 && c == nb - 1);
            if (ch != '.' && ch != '1' && !(ch == '2' && last))
                throw std::invalid_argument("liftLDPCProtograph: cell must be '.', '1', "
                                            "or '2' at the bottom-right");
            if (c >= kb) {
                const size_t p = c - kb;
                if (r < p && ch != '.')
                    throw std::invalid_argument("liftLDPCProtograph: parity part is not "
                                                "lower triangular");
                if (r == p && ch == '.')
                    throw std::invalid_argument("liftLDPCProtograph: parity diagonal missing");
            }
        }
    }

    const size_t q = P.q;
    LiftGraph g;
    g.n = nb * q; g.m = mb * q;
    g.vadj.resize(g.n); g.cadj.resize(g.m);

    // shift[r][c]: -1 empty, -2 accumulator cell, >= 0 circulant shift
    std::vector<std::vector<int>> shift(mb, std::vector<int>(nb, -1));
    auto addCirculant = [&](size_t br, size_t bc, int s) {
        for (size_t i = 0; i < q; ++i)
            g.add(static_cast<uint32_t>(br * q + i),
                  static_cast<uint32_t>(bc * q + (i + static_cast<size_t>(s)) % q));
    };

    // 1. Fixed cells: the parity diagonal.
    for (size_t p = 0; p < mb; ++p) {
        const size_t c = kb + p;
        if (P.rows[p][c] == '2') {
            shift[p][c] = -2;
            for (size_t t = 0; t < q; ++t) {
                g.add(static_cast<uint32_t>(p * q + t), static_cast<uint32_t>(c * q + t));
                if (t >= 1)
                    g.add(static_cast<uint32_t>(p * q + t), static_cast<uint32_t>(c * q + t - 1));
            }
        } else {
            shift[p][c] = 0;
            addCirculant(p, c, 0);
        }
    }

    // 2. Free cells, columns by increasing base degree.
    std::vector<size_t> col_deg(nb, 0);
    for (size_t r = 0; r < mb; ++r)
        for (size_t c = 0; c < nb; ++c)
            col_deg[c] += (P.rows[r][c] == '2') ? 2 : (P.rows[r][c] == '1' ? 1 : 0);
    std::vector<size_t> order(nb);
    std::iota(order.begin(), order.end(), size_t(0));
    std::stable_sort(order.begin(), order.end(),
                     [&](size_t a, size_t b) { return col_deg[a] < col_deg[b]; });

    PRNG rng(P.seed);
    std::vector<int> cand(q);
    std::iota(cand.begin(), cand.end(), 0);
    LiftBFS bfs;
    bfs.resize(g.n, g.m);
    std::vector<uint64_t> c4(q), c6(q);
    const size_t samples[4] = {0, q / 3, (2 * q) / 3, q - 1};

    for (size_t bc : order) {
        for (size_t br = 0; br < mb; ++br) {
            if (P.rows[br][bc] != '1' || shift[br][bc] != -1) continue;
            std::fill(c4.begin(), c4.end(), 0);
            std::fill(c6.begin(), c6.end(), 0);
            // 4-cycles: every row of the block.
            for (size_t i = 0; i < q; ++i) {
                bfs.run(g, static_cast<uint32_t>(br * q + i), 3);
                for (uint32_t v : bfs.vtouched) {
                    if (v / q != bc || bfs.vdist[v] != 3) continue;
                    const size_t x = v % q;
                    c4[(x + q - i) % q] += bfs.vpaths[v];
                }
            }
            // 6-cycles: sampled rows.
            for (size_t i : samples) {
                bfs.run(g, static_cast<uint32_t>(br * q + i), 5);
                for (uint32_t v : bfs.vtouched) {
                    if (v / q != bc || bfs.vdist[v] != 5) continue;
                    const size_t x = v % q;
                    c6[(x + q - i) % q] += bfs.vpaths[v];
                }
            }
            for (size_t i = q; i > 1; --i) {
                const size_t j = rng.nextRange(static_cast<uint32_t>(i));
                std::swap(cand[i - 1], cand[j]);
            }
            int best = -1;
            for (int s : cand) {
                const size_t u = static_cast<size_t>(s);
                if (best < 0 || c4[u] < c4[static_cast<size_t>(best)] ||
                    (c4[u] == c4[static_cast<size_t>(best)] &&
                     c6[u] < c6[static_cast<size_t>(best)]))
                    best = s;
            }
            if (c4[static_cast<size_t>(best)] != 0)
                throw std::invalid_argument("liftLDPCProtograph: no shift avoids a 4-cycle");
            shift[br][bc] = best;
            addCirculant(br, bc, best);
        }
    }

    // 3. Emit H in row order, cells left to right (the order the layered
    //    decoder visits a row's variables).
    auto H = std::make_shared<LDPCMatrix>();
    H->q = q;
    H->n = nb * q;
    H->k = kb * q;
    H->m = mb * q;
    H->punctured = P.punctured * q;
    H->rows.resize(H->m);
    H->cols.resize(H->n);
    for (size_t br = 0; br < mb; ++br) {
        for (size_t i = 0; i < q; ++i) {
            const uint32_t row = static_cast<uint32_t>(br * q + i);
            for (size_t bc = 0; bc < nb; ++bc) {
                const int s = shift[br][bc];
                if (s == -1) continue;
                if (s == -2) {
                    if (i >= 1) {
                        const uint32_t prev = static_cast<uint32_t>(bc * q + i - 1);
                        H->rows[row].push_back(prev);
                        H->cols[prev].push_back(row);
                    }
                    const uint32_t col = static_cast<uint32_t>(bc * q + i);
                    H->rows[row].push_back(col);
                    H->cols[col].push_back(row);
                } else {
                    const uint32_t col = static_cast<uint32_t>(
                        bc * q + (i + static_cast<size_t>(s)) % q);
                    H->rows[row].push_back(col);
                    H->cols[col].push_back(row);
                }
            }
        }
    }
    if (countLDPCShortCycles(*H) != 0)
        throw std::invalid_argument("liftLDPCProtograph: lifted graph has 4-cycles");
    return H;
}

// =========================================================================
// LowRate base matrices
// =========================================================================

bool hasLowRateLDPC(FECRate rate, LDPCBlockSize blk) {
    return blk == LDPCBlockSize::Short &&
           (rate == FECRate::Rate_1_4 || rate == FECRate::Rate_1_3 ||
            rate == FECRate::Rate_2_5);
}

LDPCProtograph lowRateLDPCProtograph(FECRate rate) {
    LDPCProtograph P;
    switch (rate) {
    // Base matrices found by a simulation-driven local search (single-cell
    // moves kept when they lower the frame errors of this decoder at 25
    // iterations on BPSK/AWGN), starting from hand-built bases with every
    // information column of degree 4 to 6 (1/4) or one high-degree
    // punctured column (1/3, 2/5). Measurements are in the decoder's
    // ldpcRecommendedNormalization() comment and the lowrate test.
    case FECRate::Rate_1_4:   // n 2112, k 528, nothing punctured
        P.q = 88; P.seed = 20u; P.punctured = 0;
        P.rows = {
            "..11..1.................",
            "..1..111................",
            "..11...11...............",
            "..1.1...11..............",
            "1...1....11.............",
            ".1...1....11............",
            ".1...1.....11...........",
            ".1..1.......11..........",
            ".1.1.........11.........",
            ".1.1..........11........",
            "..11...........11.......",
            "1...1...........11......",
            "1....1...........11.....",
            "1....1............11....",
            "1...1..............11...",
            "..1..1..............11..",
            "..11.................11.",
            ".1..1.................12",
        };
        break;
    case FECRate::Rate_1_3:   // n 2240, k 720, 80 punctured, 2160 sent
        P.q = 80; P.seed = 20u; P.punctured = 1;
        P.rows = {
            "1.1.....11..................",
            "1...1...111.................",
            "1.......1.11................",
            "1....1.11..11...............",
            "1......11...11..............",
            "1....11......11.............",
            "1.1...........11............",
            "1......11......11...........",
            ".1....1.1.......11..........",
            "1.....11.........11.........",
            "1..1............1.11........",
            "1...1..............11.......",
            "1..1....1...........11......",
            ".1...1...............11.....",
            ".1.....1..............11....",
            "1..1...................11...",
            "1...1...................11..",
            "1.1......................11.",
            "1......1..................12",
        };
        break;
    case FECRate::Rate_2_5:   // n 2288, k 880, 88 punctured, 2200 sent
        P.q = 88; P.seed = 20u; P.punctured = 1;
        P.rows = {
            "1........11...............",
            "1.....1.1111..............",
            "1.1....1...11.............",
            "1..11...1...11............",
            "1.1......1...11...........",
            "1...1...1.....11..........",
            "1..1..1........11.........",
            "11.....1........11........",
            "11.....1.........11.......",
            "11......1.........11......",
            "1..11....1.........11.....",
            "1...11...1..........11....",
            "1.1.1....1...........11...",
            "1....11..1............11..",
            "1.......11.............11.",
            "1....1..1........1......12",
        };
        break;
    default:
        throw std::invalid_argument(
            "lowRateLDPCProtograph: LowRate defines rates 1/4, 1/3 and 2/5 only");
    }
    return P;
}

// =========================================================================
// Recommended min-sum normalization
// =========================================================================
//
// Measured with the layered min-sum decoder of this file at 25 iterations,
// BPSK/AWGN, Eb/N0 = Es/N0 - 10 log10(k / transmitted bits): the Eb/N0 at
// frame error rate 1e-2 (log-linear interpolation, 0.25 dB grid) for each
// factor in 0.70..0.95 step 0.05. Every rate was screened with 1,000 frames
// a point; rates 1/4, 1/3, 2/5, 1/2 and 2/3 (and the LowRate codes) were
// re-measured with at least 100 frame errors or 20,000 frames a point for
// the best factors. A factor other than 0.75 is returned only where it
// measured more than 0.03 dB better than 0.75.
//   Protograph Short (Eb/N0 at FER 1e-2, 0.75 -> best):
//     1/4  2.94 -> 1.50 at 0.95   1/3  2.57 -> 1.44 at 0.90
//     2/5  1.87 -> 1.45 at 0.90   1/2  1.91 -> 1.71 at 0.85
//     3/5  1.92 -> 1.91 at 0.80   2/3  2.27, 0.80 equal (full)
//     3/4  2.74, 0.75 best        4/5  3.13 -> 3.12 at 0.80
//     5/6  3.41, 0.75 best        8/9  4.05, 0.75 best
//     9/10 4.17, 0.70 equal
//   LowRate (seed-20 liftings): 1/4 1.21 at 0.85, 1/3 1.13 at 0.90,
//     2/5 1.21 at 0.85.

float ldpcRecommendedNormalization(FECRate rate, LDPCBlockSize blk,
                                   LDPCConstruction construction) {
    if (blk != LDPCBlockSize::Short) return 0.75f;
    if (construction == LDPCConstruction::LowRate) {
        switch (rate) {
        case FECRate::Rate_1_4: return 0.85f;
        case FECRate::Rate_1_3: return 0.90f;
        case FECRate::Rate_2_5: return 0.85f;
        default: return 0.75f;
        }
    }
    if (construction != LDPCConstruction::Protograph) return 0.75f;
    switch (rate) {
    case FECRate::Rate_1_4: return 0.95f;
    case FECRate::Rate_1_3: return 0.90f;
    case FECRate::Rate_2_5: return 0.90f;
    case FECRate::Rate_1_2: return 0.85f;
    default: return 0.75f;
    }
}

// =========================================================================
// 4-cycle (girth-4) counter — diagnostic / test helper
// =========================================================================

size_t countLDPCShortCycles(const LDPCMatrix& H) {
    // For each check, every unordered pair of its variables co-occurs once;
    // a variable pair sharing `s` checks contributes C(s,2) four-cycles.
    std::unordered_map<uint64_t, uint32_t> co;
    for (size_t c = 0; c < H.m; ++c) {
        const auto& vars = H.rows[c];
        for (size_t a = 0; a < vars.size(); ++a) {
            for (size_t b = a + 1; b < vars.size(); ++b) {
                uint32_t v1 = vars[a], v2 = vars[b];
                if (v1 > v2) std::swap(v1, v2);
                uint64_t key = (static_cast<uint64_t>(v1) << 32) | v2;
                ++co[key];
            }
        }
    }
    size_t cycles = 0;
    for (const auto& kv : co) {
        uint64_t s = kv.second;
        cycles += static_cast<size_t>(s * (s - 1) / 2);
    }
    return cycles;
}

// =========================================================================
// LDPC Encoder — IRA staircase encoding
// =========================================================================

LDPCEncoder::LDPCEncoder(FECRate rate, LDPCBlockSize blk,
                         LDPCConstruction construction) {
    H_ = buildLDPCMatrix(rate, blk, construction);
}

LDPCEncoder::LDPCEncoder(std::shared_ptr<LDPCMatrix> H) : H_(std::move(H)) {
    if (!H_ || H_->n != H_->k + H_->m || H_->rows.size() != H_->m ||
        H_->cols.size() != H_->n || H_->punctured > H_->k)
        throw std::invalid_argument("LDPCEncoder: inconsistent matrix");
    // Forward substitution needs check c to hold parity position k + c and
    // no later parity position.
    for (size_t c = 0; c < H_->m; ++c) {
        bool diag = false;
        for (uint32_t v : H_->rows[c]) {
            if (v < H_->k) continue;
            const size_t p = v - H_->k;
            if (p > c)
                throw std::invalid_argument("LDPCEncoder: parity part is not lower triangular");
            if (p == c) diag = true;
        }
        if (!diag)
            throw std::invalid_argument("LDPCEncoder: a check row lacks its parity bit");
    }
}

bool LDPCEncoder::encode(const uint8_t* info, uint8_t* cw_out) const {
    const size_t k = H_->k;
    const size_t n = H_->n;
    const size_t m = H_->m;
    const size_t p = H_->punctured;

    // With punctured positions the full codeword is built in a scratch
    // buffer and its transmitted part [p, n) is copied out below.
    std::vector<uint8_t> full;
    uint8_t* cw = cw_out;
    if (p != 0) {
        full.assign((n + 7) / 8, 0);
        cw = full.data();
    }

    // Copy the systematic bits into the codeword.
    //
    // Only the first k bits are systematic. When k is not a multiple of 8
    // (Short rates 1/4, 2/5, 3/5, 3/4 and 9/10) the last info byte holds
    // k%8 systematic bits followed by codeword positions k.. , which are
    // PARITY. Copy the whole bytes verbatim and mask the partial byte down
    // to its systematic bits, so whatever the caller left above bit k is
    // neither read into the codeword nor transmitted as parity, and the
    // codeword depends only on the k real bits.
    const size_t k_full_bytes = k / 8;          // = payloadBytes()
    const size_t k_rem_bits   = k % 8;          // systematic bits in the tail
    const size_t k_bytes      = (k + 7) / 8;
    std::memcpy(cw, info, k_full_bytes);
    if (k_rem_bits != 0) {
        const uint8_t mask = static_cast<uint8_t>(0xFFu << (8 - k_rem_bits));
        // setZeroTail(true): the tail bits are encoded as zero whatever the
        // caller left there, so a decoder may treat them as known.
        cw[k_full_bytes] = zero_tail_ ? uint8_t(0)
                                      : static_cast<uint8_t>(info[k_full_bytes] & mask);
    }

    // Clear parity portion
    size_t n_bytes = (n + 7) / 8;
    std::memset(cw + k_bytes, 0, n_bytes - k_bytes);

    // Compute parity bits using the IRA staircase: each check row owns
    // exactly one parity column (the block diagonal) and, from the second
    // block row on, also carries the previous block's parity column, so
    // the parity bits fall out by forward substitution in check order.
    // The partial syndrome is accumulated straight from `cw`, which
    // already holds the systematic bits and every earlier parity bit.
    for (size_t check = 0; check < m; ++check) {
        // Compute partial syndrome from all KNOWN bits (info + earlier parity)
        uint8_t s = 0;
        uint32_t unknown_parity_col = UINT32_MAX;

        for (uint32_t col : H_->rows[check]) {
            if (col < static_cast<uint32_t>(k)) {
                // Info bit — already in codeword
                s ^= getBit(cw, col) ? 1 : 0;
            } else {
                // Parity bit
                size_t parity_idx = col - static_cast<uint32_t>(k);
                if (parity_idx <= check) {
                    // Already computed parity bit, or the current one
                    if (parity_idx == check) {
                        unknown_parity_col = col;
                    } else {
                        s ^= getBit(cw, col) ? 1 : 0;
                    }
                }
            }
        }

        // Set the unknown parity bit to satisfy this check equation
        if (unknown_parity_col != UINT32_MAX) {
            setBit(cw, unknown_parity_col, s != 0);
        }
    }

    if (p != 0) {
        const size_t nt = n - p;
        std::memset(cw_out, 0, (nt + 7) / 8);
        for (size_t i = 0; i < nt; ++i)
            if (getBit(cw, p + i)) setBit(cw_out, i, true);
    }
    return true;
}

// =========================================================================
// LDPC Decoder — Normalized Min-Sum BP
// =========================================================================

LDPCDecoder::LDPCDecoder(FECRate rate, LDPCBlockSize blk, size_t max_iter,
                         LDPCConstruction construction)
    : max_iter_(max_iter), norm_factor_(0.75f)
{
    H_ = buildLDPCMatrix(rate, blk, construction);
    // Each code starts with the factor measured best for it
    // (ldpcRecommendedNormalization(): 0.75 except the Short Protograph
    // rates 1/4, 1/3, 2/5, 1/2 and the LowRate codes). setNormalization()
    // overrides it.
    norm_factor_ = ldpcRecommendedNormalization(rate, blk, construction);
    init();
}

LDPCDecoder::LDPCDecoder(std::shared_ptr<LDPCMatrix> H, size_t max_iter)
    : H_(std::move(H)), max_iter_(max_iter), norm_factor_(0.75f)
{
    if (!H_ || H_->n != H_->k + H_->m || H_->rows.size() != H_->m ||
        H_->cols.size() != H_->n || H_->punctured > H_->k)
        throw std::invalid_argument("LDPCDecoder: inconsistent matrix");
    // Index ranges and rows/cols agreement: a malformed H would otherwise
    // read and write out of bounds in the decoder loops.
    size_t row_edges = 0, col_edges = 0;
    for (size_t c = 0; c < H_->m; ++c) {
        for (uint32_t v : H_->rows[c]) {
            if (v >= H_->n)
                throw std::invalid_argument("LDPCDecoder: variable index out of range");
            const auto& cc = H_->cols[v];
            if (std::find(cc.begin(), cc.end(), static_cast<uint32_t>(c)) == cc.end())
                throw std::invalid_argument("LDPCDecoder: rows and cols disagree");
        }
        row_edges += H_->rows[c].size();
    }
    for (size_t v = 0; v < H_->n; ++v) {
        for (uint32_t c : H_->cols[v])
            if (c >= H_->m)
                throw std::invalid_argument("LDPCDecoder: check index out of range");
        col_edges += H_->cols[v].size();
    }
    if (row_edges != col_edges)
        throw std::invalid_argument("LDPCDecoder: rows and cols disagree");
    init();
}

void LDPCDecoder::init() {
    const size_t n = H_->n;
    const size_t m = H_->m;

    // The codes are built of shifted q x q blocks, so checks that follow each
    // other seldom share a variable, and their variables follow each other
    // too. Four of them side by side give what one after the other gives.
    posterior_.resize(n);
    groups_.clear(); edge_var_.clear(); edge_run_.clear();
    size_t max_deg = 0;
    std::vector<uint32_t> used(n, 0);   // the last group that has this variable, from 1
    for (size_t c = 0; c < m;) {
        const size_t deg = H_->rows[c].size();
        const uint32_t mark = static_cast<uint32_t>(c + 1);
        bool four = c + 4 <= m;
        for (size_t i = 0; four && i < 4; ++i) {
            four = H_->rows[c + i].size() == deg;
            for (size_t j = 0; four && j < deg; ++j) {
                uint32_t& u = used[H_->rows[c + i][j]];
                four = u != mark;
                u = mark;
            }
        }
        const size_t lanes = four ? 4 : 1;
        // Every group starts at a multiple of 4 edges.
        edge_var_.resize((edge_var_.size() + 3) / 4 * 4, 0);
        edge_run_.resize(edge_var_.size() / 4, 0);
        groups_.push_back({static_cast<uint32_t>(lanes), static_cast<uint32_t>(deg), edge_var_.size()});
        for (size_t j = 0; j < deg; ++j) {
            bool run = four;
            for (size_t i = 0; i < lanes; ++i) {
                const uint32_t v = H_->rows[c + i][j];
                edge_var_.push_back(v);
                run = run && v == H_->rows[c][j] + i;
            }
            if (four) edge_run_.push_back(run ? 1 : 0);
        }
        max_deg = std::max(max_deg, deg);
        c += lanes;
    }
    edge_msg_.assign(edge_var_.size(), 0.f);
    v2c_.assign(4 * max_deg, 0.f);

    hard_bits_.resize((n + 7) / 8, 0);
}

void LDPCDecoder::hardDecision(const std::vector<float>& llr,
                                std::vector<uint8_t>& hard) const {
    const size_t n = H_->n;
    hard.assign((n + 7) / 8, 0);
    for (size_t i = 0; i < n; ++i) {
        if (llr[i] < 0.f) {
            setBit(hard.data(), i, true);
        }
    }
}

namespace {

/** The values of four variables. */
inline Four gather(const float* x, const uint32_t* var, bool run) {
    return run ? Four::at(x + var[0]) : Four::set(x[var[0]], x[var[1]], x[var[2]], x[var[3]]);
}

} // namespace

bool LDPCDecoder::checkParity() const {
    const float* const post = posterior_.data();
    for (const RowGroup& g : groups_) {
        const uint32_t* const var = edge_var_.data() + g.first;
        if (g.lanes == 4) {
            const uint8_t* const run = edge_run_.data() + g.first / 4;
            Four odd = Four::of(0.f);
            for (size_t j = 0; j < g.degree; ++j) odd = Four::flip(odd, Four::below(gather(post, var + 4 * j, run[j] != 0)));
            if (odd.anySign()) return false;
        } else {
            unsigned parity = 0;
            for (size_t j = 0; j < g.degree; ++j) parity ^= static_cast<unsigned>(post[var[j]] < 0.f);
            if (parity) return false;
        }
    }
    return true;
}

size_t LDPCDecoder::countUnsatisfied(const std::vector<uint8_t>& hard) const {
    size_t unsat = 0;
    for (size_t c = 0; c < H_->m; ++c) {
        uint8_t parity = 0;
        for (uint32_t v : H_->rows[c]) {
            parity ^= getBit(hard.data(), v) ? 1 : 0;
        }
        if (parity) ++unsat;
    }
    return unsat;
}

namespace {

/** Four checks at once, as decodeCore() does one: the same values. */
void minSumFour(const uint32_t* var, const uint8_t* run, size_t deg, float norm, float* post, float* msg, float* v2c) {
    Four min1 = Four::of(std::numeric_limits<float>::max()), min2 = min1, odd = Four::of(0.f);
    for (size_t j = 0; j < deg; ++j) {
        const Four x = gather(post, var + 4 * j, run[j] != 0) - Four::at(msg + 4 * j);
        x.to(v2c + 4 * j);
        odd = Four::flip(odd, Four::minus(x));
        const Four mag = Four::magnitude(x);
        const Four other = Four::larger(min1, mag);
        min1 = Four::smaller(mag, min1);
        min2 = Four::smaller(other, min2);
    }
    const Four most = Four::of(50.f);
    const Four out1 = Four::smaller(Four::of(norm) * min1, most), out2 = Four::smaller(Four::of(norm) * min2, most);
    for (size_t j = 0; j < deg; ++j) {
        const Four x = Four::at(v2c + 4 * j), old = Four::at(msg + 4 * j);
        // Two equal smallest values make min2 = min1, so it does not matter
        // which of them is the smallest.
        const Four mag  = Four::pick(Four::magnitude(x), min1, out2, out1);
        const Four next = Four::flip(mag, Four::flip(odd, Four::minus(x)));
        next.to(msg + 4 * j);
        const uint32_t* const v = var + 4 * j;
        if (run[j] != 0) {
            (Four::at(post + v[0]) + (next - old)).to(post + v[0]);
        } else {
            float d[4];
            (next - old).to(d);
            for (size_t i = 0; i < 4; ++i) post[v[i]] += d[i];
        }
    }
}

} // namespace

LDPCDecodeResult LDPCDecoder::decodeCore(const float* llr_in) {
    LDPCDecodeResult result;
    const size_t n = H_->n;
    const size_t p = H_->punctured;

    // Layered (row-by-row) min-sum belief propagation. Each iteration
    // visits each check once; within a check, c2v messages are computed
    // from the current posteriors (= channel LLR + accumulated c2v),
    // then the posteriors are updated atomically before moving to the
    // next check. This "use newest information immediately" schedule
    // typically converges in ~half the iterations of the flooding
    // schedule, with identical fixed-point output.
    //
    // Storage: edge_msg_ holds the LAST c2v message of every edge, group by
    // group. v2c is derived implicitly as (posterior[v] - last_c2v), so only
    // the values of the checks at hand are kept.
    // Punctured positions [0, p) carry no channel observation.
    for (size_t v = 0; v < p; ++v) posterior_[v] = 0.f;
    for (size_t v = p; v < n; ++v) posterior_[v] = llr_in[v - p];
    // Known-zero tail: the k % 8 information bits past payloadBytes().
    if (known_zero_tail_) {
        const size_t k = H_->k;
        for (size_t v = k - (k % 8); v < k; ++v) posterior_[v] = kKnownBitLLR;
    }
    std::fill(edge_msg_.begin(), edge_msg_.end(), 0.f);

    float* const post = posterior_.data();
    float* const v2c  = v2c_.data();
    const float  norm = norm_factor_;
    for (size_t iter = 0; iter < max_iter_; ++iter) {
        for (const RowGroup& g : groups_) {
            const size_t    deg = g.degree;
            const uint32_t* var = edge_var_.data() + g.first;
            float*          msg = edge_msg_.data() + g.first;
            if (g.lanes == 4) {
                minSumFour(var, edge_run_.data() + g.first / 4, deg, norm, post, msg, v2c);
                continue;
            }

            // First pass: v2c[i] = posterior[var[i]] - old c2v, the sign
            // product, and the two smallest magnitudes.
            float    min1 = std::numeric_limits<float>::max();
            float    min2 = std::numeric_limits<float>::max();
            size_t   min1_idx = 0;
            unsigned negative = 0;   // parity of the number of negative values
            for (size_t i = 0; i < deg; ++i) {
                const float x = post[var[i]] - msg[i];
                v2c[i] = x;
                negative ^= static_cast<unsigned>(!(x >= 0.f));
                const float mag   = std::abs(x);
                const bool  least = mag < min1;
                const float other = least ? min1 : mag;
                min1     = least ? mag : min1;
                min1_idx = least ? i : min1_idx;
                min2     = other < min2 ? other : min2;
            }

            // Second pass: the new c2v, and the difference to the old one
            // goes onto the posterior at once.
            const float out1 = std::min(norm * min1, 50.f);
            const float out2 = std::min(norm * min2, 50.f);
            for (size_t i = 0; i < deg; ++i) {
                const float mag  = i == min1_idx ? out2 : out1;
                const bool  neg  = (negative ^ static_cast<unsigned>(!(v2c[i] >= 0.f))) != 0;
                const float next = neg ? -mag : mag;
                post[var[i]] += next - msg[i];
                msg[i] = next;
            }
        }

        // ---- Early termination check ----
        // Checked after every iteration: easy cases need two or three, and
        // the check stops at the first wrong row, so it costs next to
        // nothing while the codeword is still wrong.
        result.iterations = iter + 1;
        if (checkParity()) {
            result.converged = true;
            break;
        }
    }

    // Final hard decision (full length, punctured positions included)
    hardDecision(posterior_, hard_bits_);

    // Residual syndrome weight. Zero on the converged path (no extra work
    // there); on the non-converged path one O(m·deg) pass gives callers a
    // "how close was it" figure for displays and retry decisions. It is
    // NOT an acceptance test — see LDPCDecodeResult.
    result.unsatisfied_checks = result.converged ? 0
                                                 : countUnsatisfied(hard_bits_);

    // Average confidence
    float sum_mag = 0.f;
    for (size_t i = 0; i < n; ++i) sum_mag += std::abs(posterior_[i]);
    result.avg_magnitude = sum_mag / static_cast<float>(n);

    return result;
}

LDPCDecodeResult LDPCDecoder::decodeFull(const float* llr_in, uint8_t* hard_out) {
    auto result = decodeCore(llr_in);
    const size_t n = H_->n;
    const size_t p = H_->punctured;
    if (p == 0) {
        std::memcpy(hard_out, hard_bits_.data(), (n + 7) / 8);
    } else {
        // Transmitted positions only, from bit 0 (the encode() layout).
        const size_t nt = n - p;
        std::memset(hard_out, 0, (nt + 7) / 8);
        for (size_t i = 0; i < nt; ++i)
            if (getBit(hard_bits_.data(), p + i)) setBit(hard_out, i, true);
    }
    return result;
}

LDPCDecodeResult LDPCDecoder::decode(const float* llr_in, uint8_t* info_out) {
    auto result = decodeCore(llr_in);

    // Extract systematic info bits (first k bits of the full codeword)
    size_t k_bytes = (H_->k + 7) / 8;
    std::memcpy(info_out, hard_bits_.data(), k_bytes);

    return result;
}

LDPCDecodeResult LDPCDecoder::decodePayload(const float* llr_in,
                                            uint8_t* payload_out) {
    auto result = decodeCore(llr_in);

    // Hand back the payload whether or not the syndrome came out clean:
    // the residual errors of a non-converged block sit overwhelmingly in
    // the degree-1 parity tail, outside these bytes, and only the outer
    // Reed-Solomon code and the frame CRC32 can judge them.
    std::memcpy(payload_out, hard_bits_.data(), H_->k / 8);

    return result;
}

LDPCDecodeResult LDPCDecoder::decodePosterior(const float* llr_in,
                                                std::vector<float>& post_out) {
    // Run the standard decode loop, then snapshot the per-bit posterior LLRs.
    // The decoder already maintains `posterior_` as the running sum
    // channel_llr + sum(c2v), which is exactly what BICM-ID needs. Only
    // the transmitted positions are returned.
    auto result = decodeCore(llr_in);
    post_out.assign(posterior_.begin() + static_cast<std::ptrdiff_t>(H_->punctured),
                    posterior_.begin() + static_cast<std::ptrdiff_t>(H_->n));
    return result;
}

} // namespace gw
