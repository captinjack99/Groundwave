#pragma once
// A speech-like signal for codec tests: a voiced pulse train through three formants, in syllables
// with short pauses, and a noise burst at the start of every other one. 48 kHz, peak 0.5.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace gw_test {

inline std::vector<float> speechLike(double seconds, double pitch_hz, uint32_t seed) {
    constexpr double fs = 48000.0, pi = 3.14159265358979323846;
    static const double vowels[5][3] = {
        {730, 1090, 2440}, {270, 2290, 3010}, {300, 870, 2240}, {530, 1840, 2480}, {570, 840, 2410}};
    std::vector<float> out(static_cast<size_t>(seconds * fs));
    double y[3][2] = {}, phase = 0.0;
    uint32_t r = seed * 2654435761u + 1u;
    const auto noise = [&r]() {
        r = r * 1664525u + 1013904223u;
        return static_cast<double>(r >> 8) / 8388608.0 - 1.0;
    };
    for (size_t i = 0; i < out.size(); ++i) {
        const double t = static_cast<double>(i) / fs;
        const double syllable = t * 4.0;                         // four a second
        const size_t k = static_cast<size_t>(syllable) + seed;
        const double at = syllable - std::floor(syllable);
        const double loud = at < 0.8 ? std::pow(std::sin(pi * at / 0.8), 0.6) : 0.0;
        phase += pitch_hz * (1.0 + 0.12 * std::sin(2 * pi * 0.7 * t)) / fs;
        double x = 0.0;
        if (phase >= 1.0) { phase -= 1.0; x = 1.0; }
        const double* f = vowels[k % 5];
        double v = 0.0;
        for (int j = 0; j < 3; ++j) {
            const double a = std::exp(-pi * (60.0 + 40.0 * j) / fs);
            const double z = x + 2 * a * std::cos(2 * pi * f[j] / fs) * y[j][0] - a * a * y[j][1];
            y[j][1] = y[j][0];
            y[j][0] = z;
            v += z * (j == 0 ? 1.0 : 0.6);
        }
        if (k % 2 == 0 && at < 0.15) v = 6.0 * noise();
        out[i] = static_cast<float>(v * loud);
    }
    float peak = 1e-9f;
    for (float v : out) peak = std::max(peak, std::fabs(v));
    for (float& v : out) v *= 0.5f / peak;
    return out;
}

/** Two talkers by turns, L, R: the left one for `turn` seconds, then the right one, then the left
 *  one again. */
inline std::vector<float> talkersByTurns(double seconds, double turn) {
    const std::vector<float> a = speechLike(seconds, 115.0, 1), b = speechLike(seconds, 205.0, 2);
    std::vector<float> lr(2 * a.size(), 0.f);
    for (size_t i = 0; i < a.size(); ++i) {
        const bool right = static_cast<size_t>(static_cast<double>(i) / (48000.0 * turn)) % 2 == 1;
        lr[2 * i + (right ? 1 : 0)] = right ? b[i] : a[i];
    }
    return lr;
}

struct Separation {
    double left_db = 0.0, right_db = 0.0;   ///< how far the silent side is below the talker
    double left_level_db = 0.0, right_level_db = 0.0;   ///< of the talker's own side (separation() only)
    size_t left_blocks = 0, right_blocks = 0;
};

/** Of talkersByTurns() after a codec, frames `from` up to `to`. Blocks of 100 ms; one next to a
 *  change of the talker is left out. */
inline Separation separation(const std::vector<float>& lr, size_t from, size_t to) {
    constexpr size_t kBlock = 4800;
    std::vector<double> l, r;
    for (size_t at = from; at + kBlock <= to; at += kBlock) {
        double a = 0.0, b = 0.0;
        for (size_t i = at; i < at + kBlock; ++i) {
            a += static_cast<double>(lr[2 * i]) * lr[2 * i];
            b += static_cast<double>(lr[2 * i + 1]) * lr[2 * i + 1];
        }
        l.push_back(a / kBlock);
        r.push_back(b / kBlock);
    }
    double on[2] = {}, off[2] = {};
    Separation s;
    for (size_t k = 1; k + 1 < l.size(); ++k) {
        const bool right = r[k] > l[k];
        if ((r[k - 1] > l[k - 1]) != right || (r[k + 1] > l[k + 1]) != right) continue;
        if (std::max(l[k], r[k]) < 1e-4) continue;               // a pause
        on[right]  += right ? r[k] : l[k];
        off[right] += right ? l[k] : r[k];
        ++(right ? s.right_blocks : s.left_blocks);
    }
    s.left_db  = 10.0 * std::log10((on[0] + 1e-12) / (off[0] + 1e-12));
    s.right_db = 10.0 * std::log10((on[1] + 1e-12) / (off[1] + 1e-12));
    s.left_level_db  = 10.0 * std::log10(on[0] / static_cast<double>(std::max<size_t>(1, s.left_blocks)) + 1e-12);
    s.right_level_db = 10.0 * std::log10(on[1] / static_cast<double>(std::max<size_t>(1, s.right_blocks)) + 1e-12);
    return s;
}

/** Two talkers at once, L, R: another voice on each side. */
inline std::vector<float> talkersTogether(double seconds) {
    const std::vector<float> a = speechLike(seconds, 115.0, 1), b = speechLike(seconds, 205.0, 2);
    std::vector<float> lr(2 * a.size());
    for (size_t i = 0; i < a.size(); ++i) {
        lr[2 * i]     = a[i];
        lr[2 * i + 1] = b[i];
    }
    return lr;
}

/** Of talkersTogether() after a codec: in blocks of 200 ms each side of `out` is fitted by the two
 *  talkers of `in`, and the energies of the wrong one and the right one are compared. What is
 *  neither (the codec's own noise) does not count. Frames `from` up to the end; `out` may be up to
 *  40 ms late. */
inline Separation separationTogether(const std::vector<float>& in, const std::vector<float>& out,
                                     size_t from) {
    const size_t total = std::min(in.size(), out.size()) / 2;
    Separation s;
    if (total < from + 48000 + 1920) return s;
    // The delay, by the middle signal over one second.
    size_t late = 0;
    double best = 0.0;
    for (size_t d = 0; d < 1920; ++d) {
        double sum = 0.0;
        for (size_t i = from; i < from + 48000; i += 3)
            sum += (static_cast<double>(in[2 * i]) + in[2 * i + 1]) *
                   (static_cast<double>(out[2 * (i + d)]) + out[2 * (i + d) + 1]);
        if (sum > best) { best = sum; late = d; }
    }
    constexpr size_t kBlock = 9600;
    double right_one[2] = {}, wrong_one[2] = {};
    for (size_t at = from; at + kBlock + late <= total; at += kBlock) {
        double aa = 1e-12, bb = 1e-12, ab = 0.0, xa[2] = {}, xb[2] = {};
        for (size_t i = at; i < at + kBlock; ++i) {
            const double a = in[2 * i], b = in[2 * i + 1];
            aa += a * a;
            bb += b * b;
            ab += a * b;
            for (size_t c = 0; c < 2; ++c) {
                const double x = out[2 * (i + late) + c];
                xa[c] += x * a;
                xb[c] += x * b;
            }
        }
        const double det = aa * bb - ab * ab;
        if (det < 1e-3 * aa * bb) continue;
        for (size_t c = 0; c < 2; ++c) {
            const double ga = (xa[c] * bb - xb[c] * ab) / det, gb = (xb[c] * aa - xa[c] * ab) / det;
            right_one[c] += c == 0 ? ga * ga * aa : gb * gb * bb;
            wrong_one[c] += c == 0 ? gb * gb * bb : ga * ga * aa;
        }
        ++s.left_blocks;
        ++s.right_blocks;
    }
    s.left_db  = 10.0 * std::log10((right_one[0] + 1e-12) / (wrong_one[0] + 1e-12));
    s.right_db = 10.0 * std::log10((right_one[1] + 1e-12) / (wrong_one[1] + 1e-12));
    return s;
}

} // namespace gw_test
