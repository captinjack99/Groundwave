// air_pilot_reader_test: the test signal of the stream air interface, then the
// pilot reader and the pilot timing on it. Arguments name the sections to run
// (signal, values, boundary, timing, clock, d3, from); with none every section runs.
#include "air_pilot_reader.hpp"
#include "air_test_signal.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_checks = 0, g_fail = 0;
void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_fail; std::printf("  FAIL: %s\n", what.c_str()); }
}

// -------------------------------------------------------------------------
// The test signal
// -------------------------------------------------------------------------

// A plain demodulator with the right signs and known timing: every packet
// pushed must come out of the stream decoder.
void testSignalPackets(const airtest::Plan& pl, uint64_t first_frame) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.first_frame = first_frame;
    airtest::Signal sig(c);
    const AirFrame fr = airFrame(sig.airPlan());
    const size_t Ls = sig.symbolSamples(), S = sig.symbols(), D = sig.airPlan().data_cells;

    AirStreamConfig sc;
    sc.plan = sig.airPlan();
    sc.mode = c.mode;
    sc.P_pre = sig.P_pre();
    AirStreamDecoder dec(sc);
    check(dec.ok(), std::string(pl.name) + ": decoder built");

    // About half a superframe of payload: two bytes a data cell at most.
    const AirModeInfo mi = airModeInfo(c.mode);
    const size_t half_sf = static_cast<size_t>(airPeriod(mi, airRestart(fr, 0, false, sig.P_pre()).N).payload_bytes / 2);
    uint32_t sent = 0;
    for (size_t bytes = 0; bytes < half_sf; ++sent) {
        const LinkPacket p = airtest::testPacket(sent);
        bytes += p.data.size();
        sig.packetizer().push(p.stream, p.data.data(), p.data.size());
    }

    OFDMDemodulator demod(c.ofdm);
    AirPilotSigns signs(sig.plan(), sig.word(), 0);
    demod.setPilotSignSource(signs.source());
    const ComplexBuf longs(sig.preamble().end() - static_cast<std::ptrdiff_t>(sig.K() * Ls), sig.preamble().end());
    check(demod.processPreamble(longs, PreambleUse::Acquire, sig.K()),
          std::string(pl.name) + ": preamble taken");

    LinkDepacketizer rx;
    ComplexBuf in, one(Ls), eq, cells;
    std::vector<float> var(S * D, 1e-3f);
    uint32_t got = 0;
    bool in_order = true, preambles_right = true;
    size_t fed = 0;
    while (got < sent && fed < 3 * kAirSuperframeFrames) {
        sig.appendFrames(8, in);
        for (; fed < sig.frames().size(); ++fed) {
            const airtest::FrameInfo& fi = sig.frames()[fed];
            const uint32_t f = static_cast<uint32_t>(fi.A % kAirSuperframeFrames);
            preambles_right = preambles_right && fi.preamble == (f % sig.P_pre() == 0);
            if (fi.tx_start + S * Ls > in.size()) break;
            signs.setFrame(f);
            demod.beginFrame();
            cells.clear();
            for (size_t s = 0; s < S; ++s) {
                const size_t off = static_cast<size_t>(fi.tx_start) + s * Ls;
                one.assign(in.begin() + static_cast<std::ptrdiff_t>(off), in.begin() + static_cast<std::ptrdiff_t>(off + Ls));
                demod.demodulate(one, eq);
                cells.insert(cells.end(), eq.begin(), eq.end());
            }
            if (cells.size() != S * D) { check(false, std::string(pl.name) + ": cells a frame"); return; }
            dec.feedFrame(fi.A / kAirSuperframeFrames, f, cells.data(), var.data(), rx);
            LinkPacket p;
            while (rx.pop(p)) {
                const LinkPacket ref = airtest::testPacket(got);
                in_order = in_order && p.data == ref.data && p.stream == ref.stream;
                ++got;
            }
        }
    }
    std::printf("  %s from frame %llu: %u of %u packets, %llu codewords decoded, %llu failed, P_pre %u, K %u, S %zu\n",
                pl.name, static_cast<unsigned long long>(first_frame), got, sent,
                static_cast<unsigned long long>(dec.stats().decoded), static_cast<unsigned long long>(dec.stats().failed),
                sig.P_pre(), static_cast<unsigned>(sig.K()), S);
    check(got == sent && in_order, std::string(pl.name) + ": every packet returned, in order and unchanged");
    check(dec.stats().failed == 0, std::string(pl.name) + ": no codeword failed");
    check(preambles_right, std::string(pl.name) + ": a preamble exactly before the frames with f mod P_pre = 0");
}

// N0 / Es measured at the data cells of the demodulator's windows: the noisy
// stream against the noiseless one of the same configuration.
void testSignalNoise(const airtest::Plan& pl, double esn0_db) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    airtest::Signal clean(c);
    c.esn0_db = esn0_db;
    airtest::Signal noisy(c);
    ComplexBuf a, b;
    clean.appendFrames(16, a);
    noisy.appendFrames(16, b);
    check(a.size() == b.size(), std::string(pl.name) + ": both streams the same length");
    const size_t N = c.ofdm.fft_size, cp = c.ofdm.cpLength(), Ls = clean.symbolSamples();
    const SubcarrierAllocation al = computeAllocation(c.ofdm);
    FFTEngine fft(N);
    ComplexBuf in(N), ya(N), yb(N);
    double es = 0.0, n0 = 0.0;
    for (const airtest::FrameInfo& fi : clean.frames())
        for (size_t s = 0; s < clean.symbols(); ++s) {
            const size_t off = static_cast<size_t>(fi.tx_start) + s * Ls + cp;
            std::copy_n(a.begin() + static_cast<std::ptrdiff_t>(off), N, in.begin());
            fft.forward(in, ya);
            std::copy_n(b.begin() + static_cast<std::ptrdiff_t>(off), N, in.begin());
            fft.forward(in, yb);
            for (size_t bin : al.data_indices) { es += std::norm(ya[bin]); n0 += std::norm(yb[bin] - ya[bin]); }
        }
    const double got = 10.0 * std::log10(es / n0);
    std::printf("  %s: Es/N0 %.3f dB measured for %.2f dB asked\n", pl.name, got, esn0_db);
    check(std::fabs(got - esn0_db) < 0.1, std::string(pl.name) + ": noise level within 0.1 dB");
}

// Chunked generation and a clock offset: the same samples however many frames a
// call makes, and the stretched length.
void testSignalChunks(const airtest::Plan& pl) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.clock_ppm = 200.0;
    c.delay_samples = 11.25;
    c.cfo_hz = 3.0;
    c.esn0_db = 10.0;
    airtest::Signal a(c), b(c);
    ComplexBuf x, y;
    a.appendFrames(12, x);
    for (int i = 0; i < 12; ++i) b.appendFrames(1, y);
    bool same = x.size() == y.size();
    for (size_t i = 0; same && i < x.size(); ++i) same = std::abs(x[i] - y[i]) < 1e-4f;
    check(same, std::string(pl.name) + ": the same samples from one call and from twelve");
    const airtest::FrameInfo& last = a.frames().back();
    const double end = a.rxPosition(static_cast<double>(last.tx_start + a.symbols() * a.symbolSamples()));
    check(std::fabs(end - static_cast<double>(x.size())) < airtest::kSincHalf + 2,
          std::string(pl.name) + ": the stretched length");
}

void runSignal() {
    std::printf("=== test signal ===\n");
    const std::vector<airtest::Plan> plans = airtest::measuredPlans();
    const uint32_t want_P[4] = {4, 1, 8, 8};
    const unsigned want_K[4] = {5, 4, 3, 2};
    for (size_t i = 0; i < plans.size(); ++i) {
        airtest::SignalConfig c;
        c.ofdm = plans[i].p;
        airtest::Signal sig(c);
        check(sig.P_pre() == want_P[i] && sig.K() == want_K[i], std::string(plans[i].name) + ": P_pre and K of the mode 48 floor");
        testSignalPackets(plans[i], 0);
        testSignalPackets(plans[i], 63);
        testSignalNoise(plans[i], -7.37);
        testSignalNoise(plans[i], -4.37);
        testSignalChunks(plans[i]);
    }
}

// -------------------------------------------------------------------------
// The reader
// -------------------------------------------------------------------------

// A receiver's F0 for the frame whose first symbol the signal sends at
// tx_start: half a cyclic prefix before where it arrives.
long f0Of(const airtest::Signal& sig, const OFDMParams& p, uint64_t tx_start) {
    return std::lround(sig.rxPosition(static_cast<double>(tx_start))) - static_cast<long>(p.cpLength() / 2);
}

AirPilotReader readerOf(const airtest::Signal& sig, const OFDMParams& p) {
    return AirPilotReader(p, sig.plan(), sig.P_pre(), sig.preambleSymbols());
}

PilotValues readNext(AirPilotReader& rd, const ComplexBuf& x, long f0) {
    const long at = f0 + static_cast<long>(rd.nextStart());
    if (at < 0 || static_cast<size_t>(at) + rd.symbolStart(0, 1) - rd.symbolStart(0, 0) > x.size()) {
        std::printf("  the signal is too short for the read at %ld\n", at);
        std::exit(3);
    }
    return rd.read(x.data() + at);
}

void readFrames(AirPilotReader& rd, const ComplexBuf& x, long f0, size_t frames) {
    while (rd.framesRead() < frames) readNext(rd, x, f0);
}

double maxAbs(const PilotValues& a) {
    double m = 0.0;
    for (const auto& v : a) m = std::max(m, std::abs(v));
    return m;
}

// With no window move the values are the demodulator's own.
void testValues(const airtest::Plan& pl) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.esn0_db = 0.0;
    airtest::Signal sig(c);
    const size_t frames = sig.P_pre() + 2u, Ls = sig.symbolSamples(), S = sig.symbols();
    ComplexBuf x;
    sig.appendFrames(frames, x);
    AirPilotReader rd = readerOf(sig, pl.p);
    OFDMDemodulator demod(pl.p);
    const long f0 = static_cast<long>(sig.frames().front().tx_start);
    bool placed = true;
    double worst = 0.0;
    ComplexBuf one, eq;
    for (size_t i = 0; i < frames; ++i) {
        placed = placed && f0 + rd.symbolStart(i, 0) == static_cast<long>(sig.frames()[i].tx_start);
        for (uint32_t s = 0; s < S; ++s) {
            const long at = f0 + static_cast<long>(rd.symbolStart(i, s));
            one.assign(x.begin() + at, x.begin() + at + static_cast<long>(Ls));
            demod.demodulate(one, eq);
            const PilotValues want = airPilotValues(demod.lastPilotValues());
            const PilotValues got = readNext(rd, x, f0);
            const PilotValues& raw = rd.raw(i, s);
            for (size_t k = 0; k < want.size(); ++k)
                worst = std::max({worst, std::abs(got[k] - want[k]) / maxAbs(want), std::abs(raw[k] - want[k]) / maxAbs(want)});
        }
    }
    std::printf("  %s: %zu symbols, largest difference from the demodulator's pilots %.2e\n", pl.name, rd.symbolsRead(), worst);
    check(placed, std::string(pl.name) + ": frame starts, the preambles between them included");
    check(worst < 1e-4, std::string(pl.name) + ": the values equal lastPilotValues() to 1e-4");

    // A carrier offset turned out by the reader leaves one constant phase.
    c.esn0_db = std::numeric_limits<double>::infinity();   // noise is not turned with the carrier
    airtest::Signal still(c);
    c.cfo_hz = 37.0;
    airtest::Signal shifted(c);
    ComplexBuf x0, y;
    still.appendFrames(frames, x0);
    shifted.appendFrames(frames, y);
    AirPilotReader a = readerOf(sig, pl.p), b = readerOf(sig, pl.p);
    b.reset(c.cfo_hz);
    readFrames(a, x0, f0, frames);
    readFrames(b, y, f0, frames);
    const std::complex<double> turn = b.raw(0, 0)[0] / a.raw(0, 0)[0];
    double off = 0.0;
    for (size_t i = 0; i < frames; ++i)
        for (uint32_t s = 0; s < S; ++s)
            for (size_t k = 0; k < sig.plan()->pilots; ++k)
                off = std::max(off, std::abs(b.raw(i, s)[k] - turn * a.raw(i, s)[k]) / maxAbs(a.raw(i, s)));
    check(off < 1e-3, std::string(pl.name) + ": a 37 Hz offset turned out by the read offset");

    // The same with the window moved after the first frame: the turn counts the
    // samples from F0 at which each read was in fact made.
    x0.resize(x0.size() + 8);   // the last reads run 4 samples past the signal
    y.resize(y.size() + 8);
    a.reset();
    b.reset(c.cfo_hz);
    for (size_t i = 0; i < frames; ++i) {
        a.setCorrection(i ? 4.0 : 0.0);
        b.setCorrection(i ? 4.0 : 0.0);
        for (uint32_t s = 0; s < S; ++s) { readNext(a, x0, f0); readNext(b, y, f0); }
    }
    const std::complex<double> moved_turn = b.raw(0, 0)[0] / a.raw(0, 0)[0];
    double moved_off = 0.0;
    for (size_t i = 0; i < frames; ++i)
        for (uint32_t s = 0; s < S; ++s)
            for (size_t k = 0; k < sig.plan()->pilots; ++k)
                moved_off = std::max(moved_off, std::abs(b.raw(i, s)[k] - moved_turn * a.raw(i, s)[k]) / maxAbs(a.raw(i, s)));
    check(moved_off < 1e-3, std::string(pl.name) + ": the offset's turn follows a window move");
}

// Span of the boundary after frame b over S: more than 1 where a preamble stands.
double boundaryFactor(const AirPilotReader& rd, const AirPilotPlan& plan, size_t b) {
    return static_cast<double>(rd.symbolNumber(b + 1, 0) - rd.symbolNumber(b, 0)) / static_cast<double>(plan.symbols);
}

// Counter decision on one boundary of symbol values held frame by frame.
AirCounterDecision oneBoundary(const AirPilotPlan& plan, const std::vector<std::vector<PilotValues>>& q, size_t b) {
    const AirSlipGrid g = airSlipGrid(plan);
    return decideCounter(plan, {airBoundaryProduct(q[b], q[b + 1], 0, plan.symbols)}, g.dmax, g.step);
}

// Boundaries across a window move of 3 samples, and across a preamble.
void testBoundary(const airtest::Plan& pl) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.first_frame = 56;   // a preamble slot on every plan; the counter wraps after 8 frames
    airtest::Signal sig(c);
    const size_t frames = sig.P_pre() + 10u;
    ComplexBuf x;
    sig.appendFrames(frames + 1, x);
    AirPilotReader rd = readerOf(sig, pl.p);
    const long f0 = f0Of(sig, pl.p, sig.frames().front().tx_start);
    for (size_t i = 0; i < frames; ++i) {
        rd.setCorrection((i & 1) ? 3.0 : 0.0);   // every boundary crosses a move of 3 samples
        readFrames(rd, x, f0, i + 1);
    }
    const AirPilotPlan& plan = *sig.plan();
    const std::complex<double> by3 = std::polar(1.0, -2.0 * 3.14159265358979323846 * plan.stream_bin[0] * 3.0 /
                                                         static_cast<double>(plan.fft_size));
    check(rd.raw(0, 0)[0] == rd.referenced(0, 0)[0] &&
              std::abs(rd.referenced(1, 0)[0] - by3 * rd.raw(1, 0)[0]) < 1e-9 * std::abs(rd.raw(1, 0)[0]),
          std::string(pl.name) + ": frame 1 was read with a window 3 samples late");
    const AirSlipGrid g = airSlipGrid(plan);
    const std::vector<std::vector<PilotValues>> ref = rd.referencedFrames();
    std::vector<std::vector<PilotValues>> raw(frames);
    for (size_t i = 0; i < frames; ++i)
        for (uint32_t s = 0; s < plan.symbols; ++s) raw[i].push_back(rd.raw(i, s));
    size_t good = 0, control = 0, with_pre = 0;
    double worst = 0.0;
    for (size_t b = 0; b + 1 < frames; ++b) {
        const int want = static_cast<int>((c.first_frame + b) % 64);
        const AirCounterDecision d = oneBoundary(plan, ref, b), r = oneBoundary(plan, raw, b);
        worst = std::max(worst, std::fabs(d.slip));
        if (d.best == want && std::fabs(d.slip) < 0.5 * g.step) ++good;
        if (r.best == want && std::fabs(r.slip) < 0.5 * g.step) ++control;
        if ((b + 1) % sig.P_pre() == 0) ++with_pre;
    }
    std::printf("  %s: %zu of %zu boundaries right (%zu with a preamble), worst slip %.4f of a half step %.4f; without the reference factor %zu\n",
                pl.name, good, frames - 1, with_pre, worst, 0.5 * g.step, control);
    check(with_pre >= 1 && good == frames - 1, std::string(pl.name) + ": counter and slip across moves and preambles");
    check(control == 0, std::string(pl.name) + ": control, the raw values fail on every boundary");
}

// -------------------------------------------------------------------------
// Pilot timing
// -------------------------------------------------------------------------

// `len` samples from F0 of the stream `x` delayed by tau samples, with noise.
ComplexBuf delayed(const ComplexBuf& x, long f0, size_t len, double tau, double sigma2, std::mt19937_64& rng) {
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
    ComplexBuf y(len);
    for (size_t n = 0; n < len; ++n) {
        y[n] = airtest::sincAt(x.data(), static_cast<long>(x.size()), static_cast<double>(f0) + static_cast<double>(n) - tau);
        if (sigma2 > 0.0) {
            const float re = g(rng), im = g(rng);
            y[n] += ComplexSample(re, im);
        }
    }
    return y;
}

void testTiming(const airtest::Plan& pl) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    airtest::Signal sig(c);
    c.esn0_db = -7.37;
    const double sigma2 = airtest::Signal(c).noiseVariance();
    ComplexBuf x;
    sig.appendFrames(2u * sig.P_pre() + 6u, x);
    const AirPilotPlan& plan = *sig.plan();
    const double L = static_cast<double>(pl.p.cpLength());
    const size_t frames = 5, runs = 50;
    std::mt19937_64 rng(0x71AE + pl.p.fft_size);
    double worst = 0.0, worst_control = 0.0;
    size_t good = 0, control = 0, lines = 0;
    PilotValues pvs(plan.pilots);
    const SubcarrierAllocation al = computeAllocation(pl.p);
    for (size_t run = 0; run < runs; ++run) {
        const double tau = -0.5 * L + L * static_cast<double>(run) / static_cast<double>(runs - 1);
        const size_t first = (run % 2) * sig.P_pre();   // a frame that follows a preamble
        const long f0 = f0Of(sig, pl.p, sig.frames()[first].tx_start);
        AirPilotReader rd = readerOf(sig, pl.p);
        const size_t len = static_cast<size_t>(rd.symbolStart(frames, 0)) + 2 * sig.symbolSamples();
        const ComplexBuf y = delayed(x, f0, len, tau, sigma2, rng);
        readFrames(rd, y, 0, frames);
        const uint32_t counter = static_cast<uint32_t>(sig.frames()[first].A % 64);
        const AirPilotTiming t = rd.timing(sig.word(), counter);
        const double err = std::fabs(-t.bd - tau);
        worst = std::max(worst, err);
        if (t.ok && err <= 0.5) ++good;
        if (t.from_line) ++lines;

        // Control: the same without the sign of pilot_values.
        std::vector<PilotValues> v;
        std::vector<uint64_t> j;
        AirPilotSigns signs(sig.plan(), sig.word(), 0);
        for (size_t i = 0; i < frames; ++i) {
            signs.setFrame(counter + static_cast<uint32_t>(i));
            for (uint32_t s = 0; s < plan.symbols; ++s) {
                PilotValues q = rd.referenced(i, s);
                for (size_t k = 0; k < plan.pilots; ++k) q[k] *= static_cast<double>(signs.sign(s, k));
                v.push_back(std::move(q));
                j.push_back(rd.symbolNumber(i, s));
            }
        }
        const double cerr = std::fabs(-airPilotTiming(plan, v, j).bd - tau);
        worst_control = std::max(worst_control, cerr);
        if (cerr <= 0.5) ++control;
    }
    std::printf("  %s at -7.37 dB: %zu of %zu within 0.5 sample (worst %.3f), %zu from the line; without the pilot value's sign %zu (worst %.1f)\n",
                pl.name, good, runs, worst, lines, control, worst_control);
    check(good == runs, std::string(pl.name) + ": bd within 0.5 sample from -L/2 to +L/2 at -7.37 dB");
    check(control < runs / 2, std::string(pl.name) + ": control, the values without the pilot's own sign fail");

    // The line: a delay that moves over the frames is reported at the last
    // symbol, not in the middle.
    airtest::SignalConfig d;
    d.ofdm = pl.p;
    d.fill_bytes = 4000;
    d.clock_ppm = 80.0;
    airtest::Signal drift(d);
    ComplexBuf z;
    drift.appendFrames(7, z);
    AirPilotReader rd = readerOf(drift, pl.p);
    const long f0 = f0Of(drift, pl.p, drift.frames()[0].tx_start);
    readFrames(rd, z, f0, 5);
    const AirPilotTiming t = rd.timing(drift.word(), 0);
    const uint64_t last_j = rd.symbolNumber(4, static_cast<uint32_t>(plan.symbols - 1));
    const double tx_last = static_cast<double>(drift.frames()[0].tx_start + last_j * drift.symbolSamples());
    const double want = drift.rxPosition(tx_last) - static_cast<double>(f0) - static_cast<double>(pl.p.cpLength() / 2)
                        - static_cast<double>(last_j * drift.symbolSamples());
    std::printf("  %s at 80 ppm: delay at the last symbol %.3f, bd says %.3f (%s, %zu frames)\n",
                pl.name, want, -t.bd, t.from_line ? "line" : "no line", t.frames_fitted);
    check(t.from_line && std::fabs(-t.bd - want) < 0.3, std::string(pl.name) + ": the line gives the delay at the last symbol");
}

// Two places fit, `far` samples apart, the wrong one better: the pilots alone
// take the wrong one, and with the right one expected they take that. A place
// that is much better is taken however far off it is; that takes a plan whose
// pilots do not repeat within a prefix.
void testTimingNear() {
    std::vector<airtest::Plan> plans = airtest::measuredPlans();
    plans.push_back({"FFT 1024", airtest::ofdmOf(1024, 192000, gw::CyclicPrefix::CP_1_16, 0)});
    for (const airtest::Plan& pl : plans) {
        airtest::SignalConfig c;
        c.ofdm = pl.p;
        const airtest::Signal sig(c);
        const AirPilotPlan& plan = *sig.plan();
        const double L = static_cast<double>(plan.cp_samples), right = -0.05 * L, wrong = 0.95 * L;
        for (const double share : {0.9, 0.3}) {
            if (share < 0.5 && pl.p.fft_size < 1024) continue;
            std::vector<PilotValues> v;
            std::vector<uint64_t> j;
            for (uint64_t i = 0; i < 3 * plan.symbols; ++i) {
                PilotValues q(plan.pilots);
                for (size_t k = 0; k < plan.pilots; ++k) {
                    const double w = 2.0 * std::acos(-1.0) * plan.stream_bin[k] / static_cast<double>(plan.fft_size);
                    q[k] = share * std::polar(1.0, w * (right - 0.5 * L)) + std::polar(1.0, w * (wrong - 0.5 * L));
                }
                v.push_back(std::move(q));
                j.push_back(i);
            }
            const double alone = airPilotTiming(plan, v, j).bd, near = airPilotTiming(plan, v, j, 0.0, 0.75 * L).bd;
            std::printf("  %s, right place at %.1f of the wrong one's strength: %.2f alone, %.2f with the place expected (right %.2f, wrong %.2f)\n",
                        pl.name, share, alone, near, right, wrong);
            check(std::fabs(alone) > 0.75 * L, std::string(pl.name) + ": the pilots alone take the better place");
            check(share > 0.5 ? std::fabs(near) <= 0.75 * L : std::fabs(near) > 0.75 * L,
                  std::string(pl.name) + ": the expected place unless another is much better");
        }
    }
}

// The line through the frames runs over symbol durations, the preambles between
// them included. A timing model that drifts while the signal does not gives a
// delay that is a straight line in those, and in nothing else: nine frames of
// FFT 1024, where the preamble before the last one is as long as a frame.
void testTimingAcrossPreamble() {
    const airtest::Plan big{"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)};
    airtest::SignalConfig c;
    c.ofdm = big.p;
    c.fill_bytes = 4000;
    airtest::Signal sig(c);
    ComplexBuf x;
    sig.appendFrames(10, x);
    AirPilotReader rd = readerOf(sig, big.p);
    const size_t frames = 9;
    const uint32_t S = static_cast<uint32_t>(sig.symbols());
    const uint64_t last_j = rd.symbolNumber(frames - 1, S - 1);
    const double rate = 4.5 / static_cast<double>(last_j);
    rd.setRate(rate);
    readFrames(rd, x, f0Of(sig, big.p, sig.frames()[0].tx_start), frames);
    const AirPilotTiming t = rd.timing(sig.word(), 0);
    const double want = rate * static_cast<double>(last_j);
    std::printf("  %s across a preamble (P_pre %u, %u symbols of %u a preamble): bd %.3f for %.3f (%s, %zu frames)\n",
                big.name, sig.P_pre(), sig.preambleSymbols(), S, t.bd, want, t.from_line ? "line" : "no line",
                t.frames_fitted);
    check(sig.P_pre() == frames - 1, "the preamble falls before the last frame read");
    check(t.from_line && std::fabs(t.bd - want) < 0.12,
          "the line counts the preamble's symbols between the frames");
}

// -------------------------------------------------------------------------
// A clock offset of 200 ppm
// -------------------------------------------------------------------------

void testClock(const airtest::Plan& pl, double ppm) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.clock_ppm = ppm;
    c.delay_samples = 100.0;
    airtest::Signal sig(c);
    ComplexBuf x;
    sig.appendFrames(sig.P_pre() + 8u, x);
    AirPilotReader rd = readerOf(sig, pl.p);
    const long f0 = f0Of(sig, pl.p, sig.frames().front().tx_start);
    const AirPilotPlan& plan = *sig.plan();
    const AirSlipGrid g = airSlipGrid(plan);
    bool with_factors = true;
    auto decide = [&](size_t first, size_t K) {
        const std::vector<std::vector<PilotValues>> q = rd.referencedFrames();
        std::vector<PilotValues> e;
        std::vector<double> factor;
        for (size_t b = first; b < first + K; ++b) {
            e.push_back(airBoundaryProduct(q[b], q[b + 1], 0, plan.symbols));
            factor.push_back(boundaryFactor(rd, plan, b));
        }
        return decideCounter(plan, e, g.dmax, g.step, -1, nullptr, with_factors ? &factor : nullptr);
    };
    readFrames(rd, x, f0, 3);
    const AirCounterDecision first = decide(0, 2);
    with_factors = false;
    const AirCounterDecision unfactored = decide(0, 2);
    with_factors = true;
    rd.setSlip(first.slip);
    const AirCounterDecision again = decide(0, 2);
    const double true_rate = ppm * 1e-6 * static_cast<double>(sig.symbolSamples());
    const double rate = rd.rate();
    readFrames(rd, x, f0, sig.P_pre() + 6u);
    double worst = std::fabs(again.slip);
    bool counters = first.best == 0 && again.best == 0;
    for (size_t b = 2; b + 3 < rd.framesRead(); ++b) {   // pairs of boundaries, the preambles' among them
        const AirCounterDecision d = decide(b, 2);
        worst = std::max(worst, std::fabs(d.slip));
        counters = counters && d.best == static_cast<int>(b);
    }
    std::printf("  %s %+4.0f ppm: first slip %+.3f, rate %+.5f (true %+.5f), worst residual %.3f of a step %.3f, window moved %lld\n",
                pl.name, ppm, first.slip, rate, true_rate, worst, g.step,
                static_cast<long long>(rd.symbolStart(rd.framesRead() - 1, 0) -
                                       static_cast<int64_t>(rd.symbolNumber(rd.framesRead() - 1, 0) * sig.symbolSamples())));
    check(counters, std::string(pl.name) + ": the counter at every boundary under a clock offset");
    check(worst < g.step, std::string(pl.name) + ": residual slip under one grid step after the first decision");
    // Control: where a preamble stands in both boundaries, a decision without
    // the factors reads the slip of the longer span, and the rate is too large.
    if (sig.P_pre() == 1) {
        const double naive = -unfactored.slip / static_cast<double>(plan.symbols);
        const double left = std::fabs(naive - true_rate) * static_cast<double>(rd.symbolNumber(1, 0) - rd.symbolNumber(0, 0));
        std::printf("  %s %+4.0f ppm: without the factors the rate would leave %.3f samples a boundary\n", pl.name, ppm, left);
        check(left > g.step, std::string(pl.name) + ": control, no factors leaves more than one grid step");
    }
}

// The first decision (boundaries 0 and 1) at a noise level, over many noise
// draws: how far the slip it leaves is from zero, in grid steps. A figure, not
// a gate: the scatter is that of two boundaries of noisy pilots.
void measureClock(const airtest::Plan& pl, double ppm, double esn0_db, size_t runs) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.clock_ppm = ppm;
    c.delay_samples = 100.0;
    airtest::Signal sig(c);
    c.esn0_db = esn0_db;
    const double sigma2 = airtest::Signal(c).noiseVariance();
    ComplexBuf x;
    sig.appendFrames(5, x);
    const AirPilotPlan& plan = *sig.plan();
    const AirSlipGrid g = airSlipGrid(plan);
    const long f0 = f0Of(sig, pl.p, sig.frames().front().tx_start);
    const double true_rate = ppm * 1e-6 * static_cast<double>(sig.symbolSamples());
    std::mt19937_64 rng(0xC10C + pl.p.fft_size);
    size_t wrong = 0, over = 0;
    double sum2 = 0.0, worst = 0.0;
    for (size_t run = 0; run < runs; ++run) {
        AirPilotReader rd = readerOf(sig, pl.p);
        const size_t len = static_cast<size_t>(rd.symbolStart(3, 0)) + 2 * sig.symbolSamples();
        const ComplexBuf y = delayed(x, f0, len, 0.0, sigma2, rng);
        readFrames(rd, y, 0, 3);
        const std::vector<std::vector<PilotValues>> q = rd.referencedFrames();
        const std::vector<double> factor = {boundaryFactor(rd, plan, 0), boundaryFactor(rd, plan, 1)};
        const AirCounterDecision d = decideCounter(plan, {airBoundaryProduct(q[0], q[1], 0, plan.symbols),
                                                          airBoundaryProduct(q[1], q[2], 0, plan.symbols)}, g.dmax, g.step,
                                                   -1, nullptr, &factor);
        if (d.best != 0) { ++wrong; continue; }
        rd.setSlip(d.slip);
        const double left = std::fabs(rd.rate() - true_rate) * 0.5 * static_cast<double>(rd.symbolNumber(2, 0)) / g.step;
        sum2 += left * left;
        worst = std::max(worst, left);
        if (left >= 1.0) ++over;
    }
    std::printf("  %s %+4.0f ppm at %.2f dB, %zu draws: residual slip rms %.3f, worst %.3f grid steps, %zu of one step or more, %zu wrong counters\n",
                pl.name, ppm, esn0_db, runs, std::sqrt(sum2 / static_cast<double>(runs - wrong)), worst, over, wrong);
}

// -------------------------------------------------------------------------
// What a boundary that holds a preamble costs the counter decision
// -------------------------------------------------------------------------

// Each decision is compared with the same boundaries turned to the slip of a
// plain frame, on the grid and on a fine one. With the factors the loss stays
// under 5 %; without them it does not where a preamble doubles a boundary.
void testPreambleSlip(const airtest::Plan& pl, double ppm) {
    airtest::SignalConfig c;
    c.ofdm = pl.p;
    c.fill_bytes = 4000;
    c.clock_ppm = ppm;
    c.delay_samples = 100.0;
    airtest::Signal sig(c);
    const size_t P = sig.P_pre(), frames = std::max<size_t>(P, 4) + 1;
    ComplexBuf x;
    sig.appendFrames(frames + 1, x);
    AirPilotReader rd = readerOf(sig, pl.p);
    const long f0 = f0Of(sig, pl.p, sig.frames().front().tx_start);
    // The window follows the signal, the reference stays at no drift.
    for (size_t i = 0; i < frames; ++i) {
        rd.setCorrection(std::round(ppm * 1e-6 * static_cast<double>((rd.symbolNumber(i, 0) + sig.symbols() / 2) * sig.symbolSamples())));
        readFrames(rd, x, f0, i + 1);
    }
    const AirPilotPlan& plan = *sig.plan();
    const AirSlipGrid g = airSlipGrid(plan);
    const std::vector<std::vector<PilotValues>> q = rd.referencedFrames();
    const double plain = -ppm * 1e-6 * static_cast<double>(sig.symbols() * sig.symbolSamples());
    auto turned = [&](PilotValues e, double slip) {
        for (size_t k = 0; k < plan.pilots; ++k)
            e[k] *= std::polar(1.0, -2.0 * 3.14159265358979323846 * plan.stream_bin[k] * slip / static_cast<double>(plan.fft_size));
        return e;
    };
    for (size_t K : {size_t(2), size_t(4)}) {
        // The K boundaries that end with the one before the second preamble.
        const size_t pre = std::max<size_t>(P, K) - 1, b0 = pre + 1 - K;
        std::vector<PilotValues> e, ideal;
        std::vector<double> factor;
        for (size_t b = b0; b <= pre; ++b) {
            e.push_back(airBoundaryProduct(q[b], q[b + 1], 0, plan.symbols));
            factor.push_back(boundaryFactor(rd, plan, b));
            ideal.push_back(turned(e.back(), plain * (factor.back() - 1.0)));
        }
        auto run = [&](const std::vector<PilotValues>& v, double step, const std::vector<double>* f) {
            return decideCounter(plan, v, g.dmax, step, -1, nullptr, f);
        };
        const AirCounterDecision a = run(e, g.step, &factor), i = run(ideal, g.step, nullptr);
        const AirCounterDecision af = run(e, g.step / 32, &factor), jf = run(ideal, g.step / 32, nullptr);
        const AirCounterDecision n = run(e, g.step, nullptr), nf = run(e, g.step / 32, nullptr);
        const double loss = 1.0 - a.x / i.x, fine = 1.0 - af.x / jf.x;
        const double without = 1.0 - n.x / i.x, without_fine = 1.0 - nf.x / jf.x;
        std::printf("  D3 %-8s %+4.0f ppm K=%zu boundaries %zu..%zu: factor of the last %.3f, slip %+.3f (true %+.3f); loss %.2f %% on the grid, %.2f %% fine grid; without factors %.2f %% and %.2f %%; x %.4f\n",
                    pl.name, ppm, K, b0, pre, factor.back(), af.slip, plain, 100.0 * loss, 100.0 * fine,
                    100.0 * without, 100.0 * without_fine, a.x);
        const std::string tag = std::string(pl.name) + ", K " + std::to_string(K);
        check(a.best == static_cast<int>(b0) && af.best == static_cast<int>(b0), tag + ": counter with a preamble boundary at 200 ppm");
        check(loss < 0.05 && fine < 0.05, tag + ": under 5 % lost with the factors");
        check(jf.x > 0.98, tag + ": with each boundary at its own slip the statistic is whole");
        if (pl.p.fft_size == 1024)
            check(without > 0.05 && without_fine > 0.05, tag + ": control, without factors over 5 % is lost");
    }
}

void runValues() {
    std::printf("=== values against the demodulator ===\n");
    for (const airtest::Plan& p : airtest::measuredPlans()) testValues(p);
}
void runBoundary() {
    std::printf("=== boundaries across a window move and a preamble ===\n");
    for (const airtest::Plan& p : airtest::measuredPlans()) testBoundary(p);
}
void runTiming() {
    std::printf("=== pilot timing ===\n");
    for (const airtest::Plan& p : airtest::measuredPlans()) testTiming(p);
    testTimingAcrossPreamble();
    testTimingNear();
}
void runClock() {
    std::printf("=== 200 ppm ===\n");
    for (const airtest::Plan& p : airtest::measuredPlans())
        for (double ppm : {200.0, -200.0}) {
            testClock(p, ppm);
            measureClock(p, ppm, -7.37, 200);
            measureClock(p, ppm, -4.37, 200);
        }
}
void runPreambleSlip() {
    std::printf("=== boundaries with and without a preamble ===\n");
    for (const airtest::Plan& p : airtest::measuredPlans())
        for (double ppm : {200.0, -200.0}) testPreambleSlip(p, ppm);
    // Not one of the four: the plan on which a preamble doubles a boundary.
    const airtest::Plan big{"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)};
    for (double ppm : {200.0, -200.0}) testPreambleSlip(big, ppm);
}

// -------------------------------------------------------------------------
// From which symbol on a signal is there
// -------------------------------------------------------------------------

void runSignalFrom() {
    std::printf("\n--- from ---\n");
    std::mt19937_64 rng(5);
    for (const airtest::Plan& pl : airtest::measuredPlans()) {
        auto plan = std::make_shared<AirPilotPlan>();
        std::string why;
        if (!makeAirPilotPlan(pl.p, *plan, why)) { check(false, why); continue; }
        const size_t S = plan->symbols, np = plan->pilots, runs = 200;
        const SubcarrierAllocation alloc = computeAllocation(pl.p);
        const uint8_t word = static_cast<uint8_t>(airWordEncode(48, 0));
        // The noise before the signal is as loud as the signal with its noise,
        // as behind a gain control, or 10 dB under it. A first symbol in
        // mid-frame, three frames in all.
        struct Case { double snr_db; size_t onset; double before_db; };
        for (const Case& c : {Case{-3.0, 0, 0.0}, Case{20.0, 0, 0.0}, Case{20.0, 3, 0.0}, Case{20.0, S, 0.0}, Case{20.0, S + S / 3, -10.0},
                              Case{3.0, S, 0.0}, Case{3.0, S + S / 3, 0.0}, Case{-3.0, S, 0.0}}) {
            size_t far = 0, skipped = 0;
            double sum = 0.0;
            for (size_t run = 0; run < runs; ++run) {
                const uint32_t s0 = static_cast<uint32_t>(rng() % S), counter = static_cast<uint32_t>(rng() % 64);
                AirPilotReader reader(pl.p, plan, 0, 0);
                reader.reset(0.0, s0);
                AirPilotSigns signs(plan, word, counter);
                const double noise = std::pow(10.0, -0.1 * c.snr_db), before = (1.0 + noise) * std::pow(10.0, 0.1 * c.before_db);
                std::normal_distribution<double> g(0.0, std::sqrt(0.5));
                std::uniform_real_distribution<double> u(-1.0, 1.0);
                const double turn = 0.05 * u(rng), delay = 0.4 * static_cast<double>(plan->cp_samples) * u(rng), start = 3.0 * u(rng);
                for (size_t i = 0; i < 3 * S; ++i) {
                    const uint32_t s = static_cast<uint32_t>((i + s0) % S);
                    signs.setFrame(counter + static_cast<uint32_t>((i + s0) / S));
                    PilotValues v(np);
                    for (size_t k = 0; k < np; ++k) {
                        const std::complex<double> n(g(rng), g(rng));
                        if (i < c.onset) { v[k] = std::sqrt(before) * n; continue; }
                        const double way = alloc.pilot_values[k].real() < 0.f ? -1.0 : 1.0;
                        v[k] = way * signs.sign(s, k) * std::polar(1.0, start + turn * static_cast<double>(i) -
                                   6.283185307179586 * plan->stream_bin[k] * delay / static_cast<double>(plan->fft_size)) + std::sqrt(noise) * n;
                    }
                    reader.accept(v);
                }
                const size_t from = reader.signalFrom(word, counter);
                const double miss = static_cast<double>(from) - static_cast<double>(c.onset);
                skipped += from > c.onset + std::max<size_t>(4, S / 8);
                far += std::fabs(miss) > static_cast<double>(std::max<size_t>(4, S / 8));
                sum += std::fabs(miss);
            }
            std::printf("  %s, %zu pilots, %3.0f dB, from symbol %3zu of %zu: off by %.2f on average, by more than an eighth of a frame %zu, too late %zu of %zu\n",
                        pl.name, np, c.snr_db, c.onset, 3 * S, sum / static_cast<double>(runs), far, skipped, runs);
            check(c.onset > 3 || skipped == 0, "a signal that was there is skipped");
            check(c.snr_db < 0.0 || (far <= runs / 50 && skipped <= runs / 50), "the first symbol of the signal is not found");
            check(c.snr_db < 10.0 || sum <= 1.5 * static_cast<double>(runs) || c.onset == 3, "it is found inexactly");
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    auto want = [&](const char* n) {
        if (argc < 2) return true;
        for (int i = 1; i < argc; ++i)
            if (std::strcmp(argv[i], n) == 0) return true;
        return false;
    };
    if (want("signal")) runSignal();
    if (want("values")) runValues();
    if (want("boundary")) runBoundary();
    if (want("timing")) runTiming();
    if (want("clock")) runClock();
    if (want("d3")) runPreambleSlip();
    if (want("from")) runSignalFrom();
    std::printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
