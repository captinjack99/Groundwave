// The demodulator started from pilots alone (OFDMDemodulator::endPilotStart),
// against one started from the preamble before the same frame.
//
//   pilot_start_test PLAN          0 to 10 (pilot_start_common.hpp)
//   pilot_start_test PLAN RUNS [ROWS]   prints more runs of every case, with ROWS symbols, and checks nothing
//
// The place, the word, and the counter are given; timing and offset are off by
// what a tune-in may leave. The figure is the error of the channel estimate the
// first frame begins with, over the data carriers, against the transmitted cells
// of a noiseless copy. The preamble's is what processPreamble() leaves, each
// carrier by itself; the frame's own estimate smooths it later. What the pilots
// can give at best is their noise over all of them and 64 symbols, once a path.

#include "pilot_start_common.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

using namespace gw;
using namespace pilotstart;

namespace {

int failures = 0;

struct Case { Channel ch; double snr_db; double offset_sc; double late; };   // late: of the prefix

struct Sum { double pre = 0.0, pil = 0.0, delay = 0.0, offset = 0.0; size_t runs = 0, lost = 0, weight = 0, pilots = 0, bad = 0, image = 0;
             std::vector<double> each; };   // bad: worse than the preamble's; image: on a wrong image of the pilot grid

double db(double v) { return 10.0 * std::log10(std::max(v, 1e-30)); }

/** Error of an estimate against the channel one symbol shows, but for a phase common to all. */
double errorOf(const OFDMParams& ofdm, OFDMDemodulator& d, const ComplexBuf& clean, size_t at, const ComplexBuf& cells) {
    const size_t N = ofdm.fft_size, cp = ofdm.cpLength();
    FFTEngine fft(N);
    ComplexBuf in(clean.begin() + static_cast<std::ptrdiff_t>(at + cp), clean.begin() + static_cast<std::ptrdiff_t>(at + cp + N)), y(N);
    fft.forward(in, y);
    std::complex<double> c(0.0, 0.0);
    double hh = 0.0, ee = 0.0;
    const auto& bins = d.allocation().data_indices;
    for (size_t i = 0; i < bins.size(); ++i) {
        const std::complex<double> h = std::complex<double>(y[bins[i]]) / std::complex<double>(cells[i]), e(d.channelEstimate()[bins[i]]);
        c += std::conj(h) * e; hh += std::norm(h); ee += std::norm(e);
    }
    return (ee + hh - 2.0 * std::abs(c)) / hh;
}

void turnBack(ComplexBuf& x, double hz, double fs) {
    for (size_t i = 0; i < x.size(); ++i) x[i] *= ComplexSample(std::polar(1.0, -6.283185307179586 * std::fmod(hz * static_cast<double>(i) / fs, 1.0)));
}

Sum runCase(size_t plan, const Case& c, size_t runs, size_t rows) {
    airtest::SignalConfig sc;
    sc.ofdm = ofdmOf(plan);
    sc.mode = 48;
    sc.fill_bytes = 4096;
    const double noise = noiseAt0dB(sc) * std::pow(10.0, -0.1 * c.snr_db), fs = sc.ofdm.sample_rate;
    airtest::Signal sig(sc);
    ComplexBuf x;
    sig.appendFrames(1, x);
    const ComplexBuf cells = sig.lastCells();
    const size_t S = sig.symbols(), Ls = sig.symbolSamples(), cp = sc.ofdm.cpLength(), K = sig.K();
    if (rows == 0) rows = OFDMDemodulator::pilotStartSymbols(sc.ofdm);
    const size_t F = (rows + S - 1) / S;
    sig.appendFrames(F, x);
    const size_t frame = sig.frames()[0].tx_start, pre = sig.preambleSymbols() * Ls;
    AirPilotSigns signs(sig.plan(), sig.word(), 0);
    const auto made = [&] {
        auto d = std::make_unique<OFDMDemodulator>(sc.ofdm);
        d->enableMMSE();
        d->setPilotSignSource(signs.source());
        return d;
    };
    const auto a = made(), b = made();
    Sum out;
    out.pilots = a->allocation().pilotCount();
    for (size_t r = 0; r < runs; ++r) {
        std::mt19937_64 one(1000 * plan + r), same(1000 * plan + r);
        const ComplexBuf y = heard(x, sc.ofdm, c.ch, 0.0, noise, one), clean = heard(x, sc.ofdm, c.ch, 0.0, 0.0, same);
        const size_t at = frame - cp / 2;
        a->reset();
        a->processPreamble(ComplexBuf(y.begin() + static_cast<std::ptrdiff_t>(at - K * Ls), y.begin() + static_cast<std::ptrdiff_t>(at)), PreambleUse::Acquire, K, true);
        const double e_pre = errorOf(sc.ofdm, *a, clean, at, cells);
        out.pre += e_pre;

        // As a receiver does it: read, turn back, move the window, read again.
        ComplexBuf z = y;
        const double hz = c.offset_sc * fs / static_cast<double>(sc.ofdm.fft_size);
        turnBack(z, hz, fs);
        long from = static_cast<long>(at) + std::lround(c.late * static_cast<double>(cp));
        double left = -hz;
        OFDMDemodulator::PilotRefresh got;
        for (int pass = 0; pass < 3; ++pass) {
            b->beginPilotStart();
            size_t p = static_cast<size_t>(from), n = 0;
            for (size_t f = 0; f < F; ++f) {
                if (f > 0 && sig.frames()[f].preamble) { p += pre; b->passTime(static_cast<double>(pre / Ls)); }
                signs.setFrame(static_cast<uint32_t>(f));
                b->beginFrame();
                for (size_t s = 0; s < S && n < rows; ++s, ++n, p += Ls)
                    b->pilotStartSymbol(ComplexBuf(z.begin() + static_cast<std::ptrdiff_t>(p), z.begin() + static_cast<std::ptrdiff_t>(p + Ls)));
            }
            got = b->endPilotStart();
            if (!got.ok) break;
            left -= got.offset_hz;
            const long move = std::lround(b->windowOffsetSamples());
            if (pass == 2 || (move == 0 && std::fabs(got.offset_hz) < 0.002 * fs / static_cast<double>(sc.ofdm.fft_size))) break;
            turnBack(z, got.offset_hz, fs);
            from += move;
        }
        ++out.runs;
        if (!got.ok) { ++out.lost; continue; }
        out.each.push_back(errorOf(sc.ofdm, *b, clean, static_cast<size_t>(from), cells));
        if (out.each.back() > e_pre) ++out.bad;
        out.offset = std::max(out.offset, std::fabs(left + got.offset_hz) / fs * static_cast<double>(sc.ofdm.fft_size));
        const double off = std::fabs(static_cast<double>(b->windowOffsetSamples()));
        if (off < 1.0) out.delay = std::max(out.delay, off); else ++out.image;
        out.weight += b->startWeight();
    }
    out.pre /= static_cast<double>(out.runs);
    if (!out.each.empty()) {   // the median: one wrong start is counted, not averaged in
        std::nth_element(out.each.begin(), out.each.begin() + static_cast<std::ptrdiff_t>(out.each.size() / 2), out.each.end());
        out.pil = out.each[out.each.size() / 2];
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const size_t plan = static_cast<size_t>(std::atoi(argv[1])), runs = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 8,
                 rows = argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 0;
    if (plan >= kPlans) return 2;
    std::printf("%s\n  channel SNR offset late | error dB: preamble, pilots' median (best) | weight, worst offset left (sc), window off, not found, worse than the preamble\n", kNames[plan]);
    for (const Channel ch : {Channel::Still, Channel::Two})
        for (const double snr : {-4.4, 25.0})
            for (const auto& [off, late] : {std::pair<double, double>{0.0, 0.0}, {0.05, 0.25}, {-0.05, -0.25}}) {
                const Sum s = runCase(plan, {ch, snr, off, late}, runs, rows);
                const double kept = static_cast<double>(std::max<size_t>(s.runs - s.lost, 1));
                const double best = (ch == Channel::Still ? 1.0 : 2.0) * std::pow(10.0, -0.1 * snr) / (64.0 * static_cast<double>(s.pilots));
                std::printf("  %d %5.1f %5.2f %5.2f | %6.1f %6.1f (%5.1f) | %4.1f %7.4f %5.2f %zu %zu\n", static_cast<int>(ch), snr, off, late,
                            db(s.pre), db(s.pil), db(best), static_cast<double>(s.weight) / kept, s.offset, s.delay, s.lost, s.bad);
                if (argc > 2) continue;
                const bool good = s.lost == 0 && s.bad <= 1 && s.image <= (ch == Channel::Two ? 1u : 0u) &&
                                  s.pil <= (ch == Channel::Two ? 3.2 : 2.5) * best + 1e-5 && s.offset < 0.01;
                if (!good) { std::printf("  FAIL\n"); ++failures; }
            }
    std::fflush(stdout);
    return failures ? 1 : 0;
}
