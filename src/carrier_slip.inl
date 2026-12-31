    // Samples lost or repeated under a lock, put right without a preamble.
    // Part of CarrierRx::Impl (carrier_rx.cpp).
    //
    // Before a frame is equalized its pilots are held against the delays the
    // demodulator follows. A tail of the frame that fits another delay better,
    // or none, says that samples went missing or came twice: how many, and
    // where, is read from the pilots, and the buffer is put right there. What
    // is missing goes in as a gap that is erased, what came twice is taken out,
    // and everything after it stands where the count of symbols has it.

    struct SlipGap { int64_t from, to; double unsure, harm; };   ///< absolute samples; `unsure` samples about it may have the wrong timing, which costs `harm` of their power
    std::vector<SlipGap> slip_gaps;
    CarrierRx::SlipStatsForTest slip_st;
    size_t   slip_hold = std::numeric_limits<size_t>::max();   ///< symbols of the frame from here on teach nothing
    int      slip_tries = 0;         ///< searches of this frame that found nothing, each over twice the symbols
    uint64_t slip_need = 0;          ///< the check waits until the buffer reaches this absolute index
    bool     slip_end = false;       ///< no more samples come: the check is not to wait
    uint64_t slip_dead_from = 0;     ///< first sample of a run of frames whose pilots say nothing; 0: none
    uint64_t slip_sure_to = 0;       ///< end of the last symbol that taught the tracker
    std::map<uint32_t, std::vector<float>> slip_signs;
    std::unique_ptr<FFTEngine> slip_fft;

    struct SlipRef { int64_t at; uint32_t f, s; };
    /// Symbol `j` counted from the first of the frame at `frame0`.
    SlipRef slipRef(int64_t frame0, long j) const {
        const long Sl = static_cast<long>(S);
        const long k = j >= 0 ? j / Sl : -((-j + Sl - 1) / Sl);
        const long P = static_cast<long>(preambleEvery());   // 0: the stream carries none
        const auto turns = [&](long f) { return P == 0 ? 0L : f >= 0 ? f / P : -((-f + P - 1) / P); };
        const long pres = turns(static_cast<long>(air_f) + k) - turns(static_cast<long>(air_f));
        const long F = static_cast<long>(kAirSuperframeFrames);
        return {frame0 + k * static_cast<long>(frame_len) + pres * static_cast<long>(pre_len) + (j - k * Sl) * static_cast<long>(sym),
                static_cast<uint32_t>((((static_cast<long>(air_f) + k) % F) + F) % F), static_cast<uint32_t>(j - k * Sl)};
    }
    const std::vector<float>& slipSigns(const SlipRef& r) {
        std::vector<float>& v = slip_signs[r.f * 65536u + r.s];
        if (v.empty()) { air_signs->setFrame(r.f); air_signs->fill(r.s, v); air_signs->setFrame(air_f); }
        return v;
    }

    struct SlipFit { double p = 0.0, e = 0.0; };   ///< power along the paths, all of it; noise of a pilot = 1
    /// What a frame's symbols are held against, and room to do it in.
    struct SlipEyes {
        OFDMDemodulator::PilotHold hold;
        size_t np = 0, L = 0;
        double w0 = 0.0;
        std::vector<std::complex<double>> q;    ///< orthonormal, a row a path
        std::vector<std::complex<double>> h;
        ComplexBuf body;
    };
    /// What the paths held may leave of a pilot's power and still fit it. A
    /// thousandth of a sample in the delay leaves a part in 100,000 and more. With
    /// hardly any noise (one engine heard by another through a buffer) that is
    /// twenty times the noise, and against it every place would be worse than none.
    static constexpr double kSlipLeft = 3e-5;
    /// What the tracker holds of the pilots, no noise in it lower than that: the
    /// weights by noise finer than that would leave a few pilots to speak for all.
    bool slipHold(SlipEyes& y, const std::vector<double>& known) const {
        y.hold = demod->pilotHold(known);
        if (!y.hold.ok) return false;
        const double least = kSlipLeft * y.hold.signal, noise = std::max(y.hold.noise, least);
        for (double& a : y.hold.amp)
            if (a > 0.0) a = std::sqrt(noise / std::max(y.hold.noise / (a * a), least));
        y.hold.noise = noise;
        return true;
    }
    /// What the paths held explain of symbol `j` when `n` samples are missing at `p`.
    SlipFit slipFit(SlipEyes& y, int64_t frame0, long j, long n, int64_t p, size_t* gone = nullptr) {
        const SlipRef r = slipRef(frame0, j);
        const int64_t b0 = static_cast<int64_t>(buf_abs0), end = b0 + static_cast<int64_t>(buf.size());
        const size_t W = demod->edgeLength();
        y.body.assign(W + N, ComplexSample(0.f, 0.f));
        size_t miss = 0;
        for (size_t t = W + N; t-- > 0;) {
            // A sample of the edge that is not there is taken as its copy at the end of the body.
            const auto none = [&] { if (t < W) y.body[t] = y.body[t + N]; else ++miss; };
            int64_t i = r.at + static_cast<int64_t>(cp + t) - static_cast<int64_t>(W);
            if (i >= p) { i -= n; if (i < p) { none(); continue; } }
            if (i < b0 || i >= end) { none(); continue; }
            y.body[t] = buf[static_cast<size_t>(i - b0)];
        }
        if (gone) *gone = miss;
        y.h.resize(y.np);
        demod->pilotsAt(y.body, slipSigns(r), y.h.data());
        for (size_t k = 0; k < y.hold.amp.size(); ++k) y.h[k] *= y.hold.amp[k];
        const double d = slipDelay(y, j);
        SlipFit out;
        for (size_t k = 0; k < y.np; ++k) { out.e += std::norm(y.h[k]) / y.hold.noise; y.h[k] *= std::polar(1.0, y.w0 * y.hold.f[k] * d); }
        for (size_t l = 0; l < y.L; ++l) {
            std::complex<double> a(0.0, 0.0);
            for (size_t k = 0; k < y.np; ++k) a += std::conj(y.q[l * y.np + k]) * y.h[k];
            out.p += std::norm(a) / y.hold.noise;
        }
        return out;
    }
    /// Joins to the orthonormal rows `q` the directions of the paths held when
    /// all come `n` samples early, as far as `q` does not hold them.
    static void slipJoin(const SlipEyes& y, std::vector<std::complex<double>>& q, long n) {
        for (const double d : y.hold.paths) {
            std::vector<std::complex<double>> v(y.np);
            for (size_t k = 0; k < y.np; ++k) v[k] = std::polar(y.hold.amp.empty() ? 1.0 : y.hold.amp[k], -y.w0 * y.hold.f[k] * (d - static_cast<double>(n)));
            for (size_t l = 0; l < q.size() / y.np; ++l) {
                std::complex<double> a(0.0, 0.0);
                for (size_t k = 0; k < y.np; ++k) a += std::conj(q[l * y.np + k]) * v[k];
                for (size_t k = 0; k < y.np; ++k) v[k] -= a * q[l * y.np + k];
            }
            double e = 0.0; for (const auto& c : v) e += std::norm(c);
            if (e < 1e-4 * static_cast<double>(y.np)) continue;
            for (auto& c : v) c /= std::sqrt(e);
            q.insert(q.end(), v.begin(), v.end());
        }
    }
    /// Whether the step of `n` samples found at symbol `s0` is one path fading
    /// and another coming up. Samples lost or repeated move all paths at once,
    /// so that a symbol has its power where they were or where they are. In a
    /// fade there are symbols about the step that have it in both places.
    bool slipIsFade(SlipEyes& y, int64_t frame0, long s0, long n) {
        std::vector<std::complex<double>> q[2];   // the paths in place, then what the others add; and the other way round
        size_t own[2] = {};
        for (int i = 0; i < 2; ++i) {
            slipJoin(y, q[i], i ? n : 0);
            own[i] = q[i].size() / y.np;
            slipJoin(y, q[i], i ? 0 : n);
        }
        double E = 0.0, P = 0.0, both = 0.0, mx = 0.0;
        for (long j = std::max(s0 - 2 - kSlipFadeSymbols, frame_count > 0 ? -static_cast<long>(S) : 0L); j < std::min(static_cast<long>(S), s0 + 2 + kSlipFadeSymbols); ++j) {
            // The step lies in the symbols next to s0, which hold some of each.
            if (std::labs(j - s0) < 2) continue;
            double share = 0.0; size_t gone = 0;
            if (slipTouches(slipRef(frame0, j).at, share)) continue;
            const SlipFit f = slipFit(y, frame0, j, 0, std::numeric_limits<int64_t>::max() / 2, &gone);
            if (gone) continue;
            double more[2] = {}, dims[2] = {};
            for (int i = 0; i < 2; ++i)
                for (size_t l = 0; l < q[i].size() / y.np; ++l) {
                    std::complex<double> a(0.0, 0.0);
                    for (size_t k = 0; k < y.np; ++k) a += std::conj(q[i][l * y.np + k]) * y.h[k];
                    const double w = std::norm(a) / y.hold.noise;
                    if (i == 0) P += w - 1.0;
                    if (l >= own[i]) { more[i] += w; dims[i] += 1.0; }
                }
            E += f.e - static_cast<double>(y.np);
            both += std::min(more[0], more[1]); mx += std::max(dims[0], dims[1]);
        }
        both -= mx;
        return both > 3.0 * std::sqrt(mx) + 5.0 && both > 0.03 * P && P > 0.75 * E;
    }
    /// How many samples early the pilots of symbols `from` to `last` stand
    /// against those before `s0`, `reach` at most, told by the pilots alone.
    /// The paths held cannot always tell: several close together, as the shape
    /// of a receive filter calls them up, suit it as well a few samples off, and
    /// with their gains free nothing says that the channel is still the same.
    /// False when the two do not match at any place: the channel has changed
    /// between them, or the noise is too strong.
    bool slipTurn(SlipEyes& y, int64_t frame0, long s0, long from, long last, long reach, long& early) {
        std::vector<std::vector<std::complex<double>>> before, after;
        const auto take = [&](long j, std::vector<std::vector<std::complex<double>>>& to) {
            double share = 0.0; size_t gone = 0;
            const int64_t at = slipRef(frame0, j).at;
            if (slipTouches(at, share) || (j < 0 && at + static_cast<int64_t>(sym) > static_cast<int64_t>(slip_sure_to))) return;
            slipFit(y, frame0, j, 0, std::numeric_limits<int64_t>::max() / 2, &gone);
            if (gone == 0) to.push_back(y.h);
        };
        // The step may lie in the symbol next to s0.
        const long first = -static_cast<long>(S * std::min<size_t>(frame_count, 2));
        for (long j = s0 - 2; j >= first && before.size() < kSlipTurnSymbols; --j) take(j, before);
        for (long j = from; j <= last && after.size() < kSlipTurnSymbols; ++j) take(j, after);
        if (before.empty() || after.empty()) return false;
        const auto power = [](const std::vector<std::complex<double>>& v) { double e = 0.0; for (const auto& c : v) e += std::norm(c); return e; };
        const double pairs = static_cast<double>(before.size() * after.size());
        std::vector<double> alike(static_cast<size_t>(2 * reach + 1), 0.0);
        std::vector<std::complex<double>> v(y.np), t(y.np);
        for (size_t k = 0; k < y.np; ++k) t[k] = std::polar(1.0, -y.w0 * y.hold.f[k]);
        double one = 0.0;   // what a step of one sample leaves
        for (const auto& a : before) {
            const double ea = power(a);
            if (!(ea > 0.0)) return false;
            std::complex<double> c(0.0, 0.0);
            for (size_t k = 0; k < y.np; ++k) c += std::norm(a[k]) * t[k];
            one += (1.0 - std::norm(c) / (ea * ea)) / static_cast<double>(before.size());
            for (const auto& b : after) {
                const double eb = power(b);
                if (!(eb > 0.0)) return false;
                for (size_t k = 0; k < y.np; ++k) v[k] = std::conj(a[k]) * b[k] * std::polar(1.0, y.w0 * y.hold.f[k] * static_cast<double>(reach));
                for (double& q : alike) {
                    c = 0.0;
                    for (size_t k = 0; k < y.np; ++k) { c += v[k]; v[k] *= t[k]; }
                    q += std::norm(c) / (ea * eb) / pairs;
                }
            }
        }
        const auto best = std::max_element(alike.begin(), alike.end());
        early = static_cast<long>(best - alike.begin()) - reach;
        return 1.0 - *best < 0.25 * one;   // half a sample off leaves as much
    }
    /// The noise of the pilots as it is in symbols `from` on of a frame, whose
    /// pilots are `H`, wherever its symbols stand: what all have gained in power
    /// is noise that has risen, and one that has gained more lies under
    /// something new. Each counts by the noise it has now. One over ten times
    /// the median is noise as a whole, whatever is held of it: a tone that came
    /// on in the last symbols of a frame has been taken for a part of the
    /// signal. Where more than one in four are, the others are weak, in a notch
    /// or behind a filter. False when no pilot has more than is held of it.
    bool slipWeigh(SlipEyes& y, const std::vector<std::complex<double>>& H, const std::vector<char>& use, size_t from) const {
        std::vector<double> x(y.np, 0.0), held(y.np), gain, sorted;
        double m = 0.0;
        for (size_t s = from; s < S; ++s) {
            if (!use[s]) continue;
            m += 1.0;
            for (size_t k = 0; k < y.np; ++k) x[k] += std::norm(H[s * y.np + k]);
        }
        if (m == 0.0) return false;
        if (y.hold.amp.empty()) y.hold.amp.assign(y.np, 1.0);
        for (size_t k = 0; k < y.np; ++k) {
            const double w = y.hold.amp[k] * y.hold.amp[k];
            if (w > 0.0) { x[k] /= m * w; sorted.push_back(x[k]); }
        }
        if (sorted.empty()) return false;
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<ptrdiff_t>(sorted.size() / 2), sorted.end());
        double loud = 10.0 * sorted[sorted.size() / 2];
        const auto above = static_cast<size_t>(std::count_if(sorted.begin(), sorted.end(), [&](double v) { return v > loud; }));
        if (4 * above > std::max<size_t>(sorted.size(), 4)) loud = std::numeric_limits<double>::infinity();
        for (size_t k = 0; k < y.np; ++k) {
            const double w = y.hold.amp[k] * y.hold.amp[k];
            if (!(w > 0.0)) continue;
            // In a fade a pilot may come up to what the others have.
            held[k] = std::max(y.hold.power[k], y.hold.signal + y.hold.noise / w);
            gain.push_back(x[k] / held[k]);
        }
        if (gain.empty()) return false;
        std::nth_element(gain.begin(), gain.begin() + static_cast<ptrdiff_t>(gain.size() / 2), gain.end());
        const double all = std::max(gain[gain.size() / 2], 1.0), chance = 3.0 / std::sqrt(m);
        bool any = all > 1.0 + chance / std::sqrt(static_cast<double>(gain.size()));
        const double rise = any ? all - 1.0 : 0.0;
        for (size_t k = 0; k < y.np; ++k) {
            const double w = y.hold.amp[k] * y.hold.amp[k];
            if (!(w > 0.0)) continue;
            if (x[k] > loud) {
                any |= x[k] > (1.0 + chance) * y.hold.noise / w;
                y.hold.amp[k] = std::sqrt(y.hold.noise / std::max(y.hold.noise / w, x[k]));
                continue;
            }
            const bool under = x[k] > (1.0 + chance) * all * held[k];
            y.hold.amp[k] = std::sqrt(y.hold.noise / (y.hold.noise / w + (under ? x[k] - held[k] : rise * held[k])));
            any |= under;
        }
        return any;
    }
    /// The delay symbol `j` of the frame is expected at. The drift goes on
    /// through the preambles between frames, and so does what the resampler
    /// puts on the signal, before and after the frame it is known for.
    double slipDelay(const SlipEyes& y, long j) const {
        const double at = static_cast<double>(slipRef(0, j).at) / static_cast<double>(sym);
        double d = y.hold.delay + y.hold.drift * (at + 1.0);
        if (!y.hold.known.empty()) {
            const long last = static_cast<long>(y.hold.known.size()) - 1, in = std::clamp<long>(j, 0, last);
            d += y.hold.known[static_cast<size_t>(in)];
            if (in != j && last > 0) d += (y.hold.known.back() - y.hold.known.front()) / static_cast<double>(last) * (at - static_cast<double>(in));
        }
        return d;
    }
    static double slipGain(double x) { return x > 1.0 ? x - 1.0 - std::log(x) : 0.0; }

    struct SlipScore { double part = 0.0;  /* of the pilots' power above the noise, what the place accounts for */ double all = -1e300, clear = 0.0; };
    /// Prefix and end of a symbol are the same signal under two noises: the
    /// likelihood that symbols `js` begin `n` samples early, over that of noise.
    /// Read at the path that shows it best: the one the delay is counted from
    /// may be in a fade while another is up.
    double slipPrefix(const SlipEyes& y, int64_t frame0, const std::vector<long>& js, long n) const {
        double best = -1e300;
        for (const double d : y.hold.paths) best = std::max(best, slipPrefixAt(y, frame0, js, static_cast<double>(n) - d));
        return best;
    }
    double slipPrefixAt(const SlipEyes& y, int64_t frame0, const std::vector<long>& js, double early) const {
        std::complex<double> c(0.0, 0.0);
        double pw = 0.0; size_t cn = 0;
        const int64_t b0 = static_cast<int64_t>(buf_abs0), end = b0 + static_cast<int64_t>(buf.size());
        for (const long j : js) {
            const int64_t a = slipRef(frame0, j).at + static_cast<int64_t>(std::lround(slipDelay(y, j) - early));
            for (size_t t = 0; t < cp; ++t) {
                const int64_t u = a + static_cast<int64_t>(t), v = u + static_cast<int64_t>(N);
                if (u < b0 || v >= end) continue;
                const std::complex<double> g(buf[static_cast<size_t>(u - b0)]), h(buf[static_cast<size_t>(v - b0)]);
                c += std::conj(g) * h; pw += 0.5 * (std::norm(g) + std::norm(h)); ++cn;
            }
        }
        if (cn == 0 || !(pw > 0.0)) return 0.0;
        const double snr = y.hold.signal / y.hold.noise * static_cast<double>(2 * y.np + Nd) / static_cast<double>(2 * N);
        const double s2 = pw / static_cast<double>(cn);
        // The pilots' noise is without what their weights keep out, an interferer
        // above all; the samples here hold it. So the signal is at most its share
        // of the power they have.
        const double share = y.hold.signal * (y.hold.pilot_power * static_cast<double>(y.np) + Nd) / (static_cast<double>(N) * static_cast<double>(N)) / s2;
        const double rho = std::min({0.9, snr / (1.0 + snr), share});
        const double turn = 2.0 * kPi * static_cast<double>(demod->fractionalCFOHz()) * static_cast<double>(N) / sampleRate();
        const double re = std::real(c * std::polar(1.0, -turn));
        return (2.0 * rho * re - 2.0 * rho * rho * pw) / s2 / (1.0 - rho * rho) - static_cast<double>(cn) * std::log(1.0 - rho * rho);
    }
    /// How well the `m` symbols from `from` on stand `n` samples early: the
    /// likelihood of pilots and prefix, and how far it is above that of pilots
    /// that say nothing.
    SlipScore slipScore(SlipEyes& y, int64_t frame0, int64_t from, long n, size_t m) {
        long j = 0;
        while (slipRef(frame0, j).at - n >= from) --j;
        while (slipRef(frame0, j).at - n < from) ++j;
        const double L = static_cast<double>(y.L), np = static_cast<double>(y.np), md = static_cast<double>(m);
        double P = 0.0, E = 0.0;
        std::vector<long> js;
        for (size_t i = 0; i < m; ++i) {
            const long jj = j + static_cast<long>(i);
            const SlipFit f = slipFit(y, frame0, jj, n, std::numeric_limits<int64_t>::min() / 2);
            P += f.p; E += f.e; js.push_back(jj);
        }
        SlipScore out;
        const double r = (E - P) / md, p1 = std::max(P / md / L, 1.0), c1 = std::max(E / md / np, 1.0);
        const double ok = -md * (r + L * std::log(p1) + L), broken = -md * (np * std::log(c1) + np);
        out.clear = ok - broken;
        out.part = (P - md * L) / std::max(E - md * np, 1e-9);
        out.all = ok + slipPrefix(y, frame0, js, n);
        return out;
    }

    /// The step by the known pilots of every symbol within `reach` samples: the
    /// samples from `from` on, `len` of them, against each. True when one stands out.
    bool slipWide(SlipEyes& y, int64_t frame0, int64_t from, size_t len, long reach, long& found) {
        // By overlapping blocks of a few symbols: the same sums as one
        // transform over all of `len`, for much less work.
        size_t F = 1; while (F < 4 * sym) F *= 2;
        const size_t last = len - sym, step = F - sym + 1, blocks_n = last / step + 1;
        if (!slip_fft || slip_fft->size() != F) slip_fft = std::make_unique<FFTEngine>(F);
        const int64_t b0 = static_cast<int64_t>(buf_abs0);
        ComplexBuf in(F), tmpl, W, out;
        std::vector<ComplexBuf> X(blocks_n);
        for (size_t b = 0; b < blocks_n; ++b) {
            for (size_t i = 0; i < F; ++i)
                in[i] = b * step + i < len ? buf[static_cast<size_t>(from - b0) + b * step + i] : ComplexSample(0.f, 0.f);
            slip_fft->forward(in, X[b]);
        }
        const size_t R = static_cast<size_t>(reach);
        std::vector<double> Q(2 * R + 1, 0.0); std::vector<unsigned> cnt(2 * R + 1, 0);
        long j = 0;
        while (slipRef(frame0, j).at > from - reach) --j;
        // The strongest path, at the delay it has in the window.
        const double d0 = y.hold.strongest;
        for (;; ++j) {
            const SlipRef r = slipRef(frame0, j);
            if (r.at - reach > from + static_cast<int64_t>(last)) break;
            if (r.at + reach < from) continue;
            demod->pilotWave(slipSigns(r), y.hold.amp, slipDelay(y, std::clamp<long>(j, -1, static_cast<long>(S) - 1)) + d0, W);
            std::fill(in.begin(), in.end(), ComplexSample(0.f, 0.f));
            std::copy(W.begin(), W.end(), in.begin() + static_cast<ptrdiff_t>(cp));
            slip_fft->forward(in, tmpl);
            for (size_t b = 0; b < blocks_n; ++b) {
                const int64_t most_n = r.at - (from + static_cast<int64_t>(b * step));   // at its first place
                if (most_n < -reach || most_n - static_cast<int64_t>(step - 1) > reach) continue;
                for (size_t i = 0; i < F; ++i) in[i] = X[b][i] * std::conj(tmpl[i]);
                slip_fft->inverse(in, out);
                for (size_t q = 0, p = b * step; q < step && p <= last; ++q, ++p) {
                    const int64_t n = r.at - (from + static_cast<int64_t>(p));
                    if (n < -reach || n > reach) continue;
                    Q[static_cast<size_t>(n + reach)] += std::norm(std::complex<double>(out[q]));
                    ++cnt[static_cast<size_t>(n + reach)];
                }
            }
        }
        double mean = 0.0, k = 0.0; unsigned most = 0;
        for (size_t i = 0; i < Q.size(); ++i) { mean += Q[i]; k += cnt[i]; most = std::max(most, cnt[i]); }
        if (!(mean > 0.0)) return false;
        mean /= k;
        double clear = 0.0;
        for (size_t i = 0; i < Q.size(); ++i) {
            if (2 * cnt[i] < most || cnt[i] == 0) continue;
            const double t = static_cast<double>(cnt[i]) * slipGain(Q[i] / mean / static_cast<double>(cnt[i]));
            if (t > clear) { clear = t; found = static_cast<long>(i) - reach; }
        }
        return clear > std::log(2.0 * static_cast<double>(reach)) + 15.0;
    }

    /// Where the step is, given its size: before it the symbols stand where they
    /// did, after it `n` samples earlier.
    int64_t slipPlace(SlipEyes& y, int64_t frame0, long s0, long n, double& unsure) {
        const int64_t f0 = slipRef(frame0, s0).at, sl = static_cast<int64_t>(sym);
        int64_t lo = f0 - 2 * sl, hi = f0 + 2 * sl;
        if (s0 <= 1) lo = std::min(lo, frame0 - std::max<int64_t>(n, 0));
        lo = std::max(lo, static_cast<int64_t>(buf_abs0));
        hi = std::max(hi, lo);
        std::vector<long> js;
        for (long j = 0;; ++j) {
            const int64_t a = slipRef(frame0, j).at, b = a + sl;
            if (a >= std::max(hi, hi + n)) break;
            if ((b > lo && a < hi) || (b > lo + n && a < hi + n)) js.push_back(j);
        }
        std::vector<std::pair<int64_t, double>> seen;
        const auto at = [&](int64_t p) {
            for (const auto& q : seen) if (q.first == p) return q.second;
            double v = 0.0;
            // What the paths leave counts against a place as what they explain
            // counts for it: a gap is better than another signal's samples.
            for (const long j : js) { const SlipFit f = slipFit(y, frame0, j, n, p); v += 2.0 * f.p - f.e; }
            seen.push_back({p, v});
            return v;
        };
        int64_t st = std::max<int64_t>(1, sl / 16), best = lo;
        const int64_t coarse = st;
        double top = -1e300;
        for (int64_t p = lo; p <= hi; p += st) { const double v = at(p); if (v > top) { top = v; best = p; } }
        while (st > std::max<int64_t>(1, static_cast<int64_t>(N) / 512)) {
            st = (st + 1) / 2;
            for (const int64_t p : {best - st, best + st}) if (p >= lo && p <= hi) { const double v = at(p); if (v > top) { top = v; best = p; } }
        }
        double w = 0.0, off = 0.0;
        for (const auto& q : seen) if ((q.first - lo) % coarse == 0) { const double e = std::exp(q.second - top); w += e; off += e * std::fabs(static_cast<double>(q.first - best)); }
        unsure = std::max(static_cast<double>(st), std::min(w > 1e-9 ? off / std::max(w, 1.0) : 0.0, static_cast<double>(sym)));
        return best;
    }

    /// `n` samples are missing at `p` (absolute): a gap goes in there; n < 0:
    /// that many came twice and are taken out.
    void slipMend(int64_t p, long n, double unsure, double harm) {
        const ptrdiff_t at = static_cast<ptrdiff_t>(p - static_cast<int64_t>(buf_abs0));
        if (n > 0) buf.insert(buf.begin() + at, static_cast<size_t>(n), ComplexSample(0.f, 0.f));
        else buf.erase(buf.begin() + at, buf.begin() + at - n);
        const int64_t after = p + std::max<int64_t>(n, 0);
        const auto moved = [&](uint64_t& a) { if (static_cast<int64_t>(a) >= p) a = static_cast<uint64_t>(std::max<int64_t>(p, static_cast<int64_t>(a) + n)); };
        if (wide_on) {
            // The carrier ran on while the samples were missing.
            const double turn = std::fmod(wide_step * static_cast<double>(n), 2.0 * kPi);
            for (WideSeg& g : wsegs) if (static_cast<int64_t>(g.from) >= p) { moved(g.from); g.theta0 = std::fmod(g.theta0 + turn, 2.0 * kPi); }
            const size_t i = static_cast<size_t>(after - static_cast<int64_t>(buf_abs0));
            if (i < buf.size()) rotateBlock(buf.data() + i, buf.size() - i, turn, 0.0);
            wide_theta = std::fmod(wide_theta + turn, 2.0 * kPi);
        }
        for (uint64_t& m : disc_marks) moved(m);
        for (FrontEvent& e : fe_held) moved(e.from);
        for (ResampledBlock& b : blocks) moved(b.out);
        for (SlipGap& g : slip_gaps) if (g.from >= p) { g.from += n; g.to += n; }
        slip_gaps.push_back({p, after, unsure, harm});
        ++slip_st.slips; slip_st.last = n; slip_st.last_at = static_cast<uint64_t>(p);
    }

    /// Samples of the FFT window of the symbol at `at` that are missing, and the
    /// share of it whose timing is unsure. `ahead` samples before the window are
    /// taken as well (OFDMDemodulator::edgeLength()). False when no gap touches it.
    bool slipTouches(int64_t at, double& share, size_t ahead = 0) const {
        const int64_t a = at + static_cast<int64_t>(cp) - static_cast<int64_t>(ahead), b = at + static_cast<int64_t>(cp + N);
        bool any = false; share = 0.0;
        for (const SlipGap& g : slip_gaps) {
            const int64_t u = static_cast<int64_t>(std::ceil(g.unsure));
            const int64_t gone = std::max<int64_t>(0, std::min(b, g.to) - std::max(a, g.from));
            const int64_t wide = std::max<int64_t>(0, std::min(b, g.to + u) - std::max(a, g.from - u));
            if (wide > 0) { any = true; share += (static_cast<double>(gone) + g.harm * static_cast<double>(std::max<int64_t>(0, wide - gone))) / static_cast<double>(N); }
        }
        return any;
    }

    /// The frame at buf[rd] is about to be equalized: samples lost or repeated
    /// in it are put right. False when more samples are needed to tell.
    bool slipCheck(const std::vector<double>& known) {
        // With the resampler on, the samples waited for are made here: the
        // caller fills one frame, and no more.
        if (slip_need > buf_abs0 + buf.size() && !fill(static_cast<size_t>(slip_need - buf_abs0) - rd) && !slip_end) return false;
        slip_need = 0;
        slip_hold = S;
        const int64_t frame0 = static_cast<int64_t>(buf_abs0 + rd);
        slip_gaps.erase(std::remove_if(slip_gaps.begin(), slip_gaps.end(), [&](const SlipGap& g) {
            return g.to + static_cast<int64_t>(g.unsure) + static_cast<int64_t>(sym) < frame0; }), slip_gaps.end());
        if (slip_signs.size() > 4096) slip_signs.clear();
        SlipEyes y;
        if (!slipHold(y, known)) { slip_dead_from = 0; return true; }
        y.np = y.hold.f.size(); y.w0 = 2.0 * kPi / static_cast<double>(N);
        slipJoin(y, y.q, 0);
        y.L = y.q.size() / y.np;
        double L = static_cast<double>(y.L);
        const double np = static_cast<double>(y.np);
        bool weighed = false; long loud_from = 0;   // the first symbol of the tail it was weighed for
        const long R1 = std::min(static_cast<long>(y.hold.alias / 2.0) - 1, static_cast<long>(cp));
        const size_t G = static_cast<size_t>(2 * R1 + 1);
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<std::complex<double>> H(S * y.np);   // the pilots turned to the delay followed
            std::vector<double> P(S * G, 0.0), E(S, 0.0), near(S * 17, 0.0);   // near: the delay a quarter sample a step, -2 to 2
            std::vector<char> use(S, 1);
            for (size_t s = 0; s < S; ++s) {
                double share = 0.0;
                if (slipTouches(frame0 + static_cast<int64_t>(s * sym), share)) { use[s] = 0; continue; }
                const SlipFit f = slipFit(y, frame0, static_cast<long>(s), 0, std::numeric_limits<int64_t>::max() / 2);
                E[s] = f.e;
                // y.h holds the pilots turned to the delay followed.
                std::copy(y.h.begin(), y.h.end(), H.begin() + static_cast<std::ptrdiff_t>(s * y.np));
                std::vector<std::complex<double>> t(y.np);
                for (size_t k = 0; k < y.np; ++k) t[k] = std::polar(1.0, -y.w0 * y.hold.f[k]);
                for (size_t l = 0; l < y.L; ++l) {
                    std::vector<std::complex<double>> v(y.np);
                    for (size_t k = 0; k < y.np; ++k) v[k] = std::conj(y.q[l * y.np + k]) * y.h[k] * std::polar(1.0, y.w0 * y.hold.f[k] * static_cast<double>(R1));
                    for (size_t g = 0; g < G; ++g) {
                        std::complex<double> a(0.0, 0.0);
                        for (size_t k = 0; k < y.np; ++k) { a += v[k]; v[k] *= t[k]; }
                        P[s * G + g] += std::norm(a) / y.hold.noise;
                    }
                    for (int i = 0; i < 17; ++i) {
                        std::complex<double> a(0.0, 0.0);
                        for (size_t k = 0; k < y.np; ++k) a += std::conj(y.q[l * y.np + k]) * y.h[k] * std::polar(1.0, y.w0 * y.hold.f[k] * 0.25 * (i - 8));
                        near[s * 17 + static_cast<size_t>(i)] += std::norm(a) / y.hold.noise;
                    }
                }
            }
            // What a line of delay other than the one followed explains, as far
            // as the tracker may be off it.
            double line = 0.0;
            {
                const double sa = 1.0 / (2.0 * (y.hold.delay_var + 0.0025)), sb2 = 1.0 / (2.0 * (y.hold.drift_var + std::pow(5e-6 * static_cast<double>(sym), 2.0)));
                const double end = static_cast<double>(S - 1);
                for (int a = 0; a < 17; ++a)
                    for (int e = 0; e < 17; ++e) {
                        const double da = 0.25 * (a - 8), de = 0.25 * (e - 8), dr = (de - da) / end;
                        double v = -da * da * sa - dr * dr * sb2;
                        if (v < -200.0 * static_cast<double>(S)) continue;
                        for (size_t s = 0; s < S; ++s) {
                            if (!use[s]) continue;
                            const double x = a + (e - a) * static_cast<double>(s) / end; const size_t i = std::min<size_t>(15, static_cast<size_t>(x));
                            v += near[s * 17 + i] + (x - static_cast<double>(i)) * (near[s * 17 + i + 1] - near[s * 17 + i]) - near[s * 17 + 8];
                        }
                        line = std::max(line, v);
                    }
            }
            // A tail that fits `n` samples early better than in place.
            double T1 = 0.0, harm = 1.0, step = 0.0; long n1 = 0, s1 = 0;
            const size_t z = static_cast<size_t>(R1);
            for (size_t g = 0; g < G; ++g) {
                if (g == z) continue;
                double sum = 0.0, top = 0.0, pn = 0.0, p0 = 0.0, e = 0.0, bpn = 0.0, bp0 = 0.0, be = 0.0, m = 0.0, bm = 0.0; long at = -1;
                for (size_t s = S; s-- > 0;) {
                    if (!use[s]) continue;
                    sum += P[s * G + g] - P[s * G + z]; pn += P[s * G + g]; p0 += P[s * G + z]; e += E[s]; m += 1.0;
                    if (sum > top) { top = sum; at = static_cast<long>(s); bpn = pn; bp0 = p0; be = e; bm = m; }
                }
                if (at < 0) continue;
                step = std::max(step, top);
                const double v = std::max(1.0, (be - bpn) / (bm * (np - L)));
                const double T = std::min(bm * L * (slipGain(bpn / bm / L / v) - slipGain(bp0 / bm / L / v)), (top - line) / v);
                if (T > T1) { T1 = T; n1 = static_cast<long>(g) - R1; s1 = at; harm = std::clamp(1.0 - bp0 / bpn, 0.0, 1.0); }
            }
            // A tail whose pilots say nothing at the delays followed. Noise that
            // has risen is not that, however far it stands over the noise held:
            // the paths must have lost a tenth of the pilots' power at least.
            double Tb = 0.0; long sb = 0;
            { double p = 0.0, e = 0.0, m = 0.0;
              for (size_t s = S; s-- > 0;) {
                if (!use[s]) continue;
                p += P[s * G + z]; e += E[s]; m += 1.0;
                const double c = std::max(e / m / np, 1.0);
                const double T = m * ((e - p) / m + L * (std::log(std::max(p / m / L, 1.0)) + 1.0) - np * std::log(c) - np);
                if (T > Tb && e - p > 0.1 * e) { Tb = T; sb = static_cast<long>(s); }
              } }
            bool small = T1 > slip_limit; const bool big = Tb > 25.0;
            const long A = std::lround(y.hold.alias);
            double Tp = 0.0; bool by_prefix = false;
            if (!small && !big) {
                // The pilots look the same one period of their grid away; the prefix does not.
                std::vector<long> js; for (size_t s = 0; s < S; ++s) if (use[s]) js.push_back(static_cast<long>(s));
                // In silence every place is far worse than noise, and one of them
                // the least bad: a place must look like the signal by itself.
                const double in = std::max(0.0, slipPrefix(y, frame0, js, 0));
                for (const long a : {-2 * A, -A, A, 2 * A}) { const double q = slipPrefix(y, frame0, js, a) - in; if (q > Tp) { Tp = q; n1 = a; } }
                slip_st.top_prefix = std::max(slip_st.top_prefix, Tp);
                if (Tp > slip_limit) { small = by_prefix = true; s1 = 0; harm = 1.0; }
            }
            if ((small && !by_prefix) || big) {
                // Not a step but a clock that runs off: the delay starts where it
                // is held and grows by the same with every symbol. After a jump of
                // the clock, or a drift read wrong in a fade.
                const double last = static_cast<double>(S - 1), wide = static_cast<double>(N) / (y.hold.f.back() - y.hold.f.front() + 1.0);
                const double most = 400e-6 * static_cast<double>(sym), sa = 1.0 / (2.0 * (y.hold.delay_var + 0.0025));
                double all = 0.0, p0 = 0.0;
                for (size_t s = 0; s < S; ++s) if (use[s]) { all += E[s]; p0 += P[s * G + z]; }
                const auto run = [&](double a, double b) {
                    double p = -a * a * sa;
                    for (size_t s = 0; s < S; ++s) {
                        if (!use[s]) continue;
                        const double d = a + b * static_cast<double>(s);
                        for (size_t k = 0; k < y.np; ++k) y.h[k] = H[s * y.np + k] * std::polar(1.0, y.w0 * y.hold.f[k] * d);
                        for (size_t l = 0; l < y.L; ++l) {
                            std::complex<double> c(0.0, 0.0);
                            for (size_t k = 0; k < y.np; ++k) c += std::conj(y.q[l * y.np + k]) * y.h[k];
                            p += std::norm(c) / y.hold.noise;
                        }
                    }
                    return p;
                };
                double sta = 0.25 * wide, stb = 0.25 * wide / std::max(1.0, last), a = 0.0, b = 0.0, best = run(0.0, 0.0);
                const long nb = static_cast<long>(std::ceil(most / stb));
                for (long i = -2; i <= 2; ++i) for (long k = -nb; k <= nb; ++k) {
                    const double q = run(sta * static_cast<double>(i), stb * static_cast<double>(k));
                    if (q > best) { best = q; a = sta * static_cast<double>(i); b = stb * static_cast<double>(k); }
                }
                for (int it = 0; it < 8; ++it) {
                    const double a0 = a, b0 = b;
                    for (int i = -1; i <= 1; ++i) for (int k = -1; k <= 1; ++k) {
                        const double q = run(a0 + 0.5 * sta * i, b0 + 0.5 * stb * k);
                        if (q > best) { best = q; a = a0 + 0.5 * sta * i; b = b0 + 0.5 * stb * k; }
                    }
                    if (a == a0 && b == b0) { sta *= 0.5; stb *= 0.5; }
                }
                const bool clock = S > 2 && best - p0 > step + slip_limit && all - best < 0.5 * (all - p0);
                if (clock) {
                    demod->clockJump(a - b, b);
                    slip_tries = 0; slip_dead_from = 0; ++slip_st.clocks;
                    return true;
                }
            }
            if (pass == 0) { slip_st.top_small = std::max(slip_st.top_small, T1); slip_st.top_broken = std::max(slip_st.top_broken, Tb); }
            if (!small && !big) {
                slip_dead_from = 0;
                // Too few symbols to tell: nothing is learned from them, and the
                // next frame is held against what was known before.
                const long at = T1 > Tb ? s1 : sb;
                long turned = 0;
                if (std::max(T1, Tb) > slip_doubt && static_cast<size_t>(at) + std::max<size_t>(4, S / 4) >= S &&
                    !(T1 > Tb && slipTurn(y, frame0, at, at, static_cast<long>(S) - 1, R1, turned) && turned == 0)) slip_hold = static_cast<size_t>(at);
                // Nor from as few that only a higher noise explains: a burst
                // looks the same as an interferer that has just come up, and
                // the next frame tells them apart.
                if (loud_from > 0 && static_cast<size_t>(loud_from) + std::max<size_t>(4, S / 4) >= S) slip_hold = std::min(slip_hold, static_cast<size_t>(loud_from));
                return true;
            }
            const long s0 = small && (!big || T1 > Tb) ? s1 : sb;
            // Asked of the symbols that are here first: a frame that stands in
            // place does not wait.
            long turned = 0;
            bool told = false;
            const auto stands = [&](long last) {
                if (small && !by_prefix && !told) told = slipTurn(y, frame0, s0, s0 + 1, last, R1, turned);
                return told && turned == 0 && !big;
            };
            if (stands(static_cast<long>(S) - 1)) {
                slip_tries = 0; slip_dead_from = 0;
                return true;
            }
            const int64_t from = slipRef(frame0, s0).at + static_cast<int64_t>(sym);   // the step may lie inside symbol s0
            const double snr = y.hold.signal / y.hold.noise;
            size_t m = std::clamp<size_t>(static_cast<size_t>(std::ceil(std::max(100.0 / (np * snr), 64.0 / static_cast<double>(cp)))), 2, 24);
            m = std::min<size_t>(m << slip_tries, 96);
            const auto until = [&](size_t symbols) { return static_cast<uint64_t>(from) + (symbols + 3) * sym + (symbols / S + 1) * pre_len; };
            // No more than the buffer holds with a frame to spare.
            const uint64_t room = buf_abs0 + rd + cap - (pre_len + frame_len);
            while (m > 2 && until(m) > room) --m;
            if (buf_abs0 + buf.size() < until(m)) {
                slip_need = until(m);
                slip_st.longest_wait = std::max(slip_st.longest_wait, slip_need - static_cast<uint64_t>(frame0));
                if (!fill(static_cast<size_t>(slip_need - buf_abs0) - rd)) {
                    if (!slip_end) return false;
                    // Nothing more comes: by what is there, or not at all.
                    slip_tries = 3;
                    while (m > 0 && until(m) > buf_abs0 + buf.size()) --m;
                    if (m < 2) {
                        slip_need = 0; slip_tries = 0;
                        slip_hold = std::min(slip_hold, static_cast<size_t>(std::max(s0, 0L)));
                        return true;
                    }
                }
                slip_need = 0;
            }
            if (stands(s0 + static_cast<long>(m))) {
                slip_tries = 0; slip_dead_from = 0;
                return true;
            }
            SlipScore top; long n = 0;
            std::vector<std::pair<long, double>> judged;
            const auto judge = [&](long c) {
                if (told && (c - turned) % A != 0) return;
                for (const auto& q : judged) if (q.first == c) return;
                const SlipScore q = slipScore(y, frame0, from, c, m); judged.push_back({c, q.all});
                if (q.all > top.all) { top = q; n = c; }
            };
            // The best must be clear of all that is not next to it, or more symbols are asked.
            const auto sure = [&] {
                for (long d = 1; d <= 2; ++d) { const long c = n; judge(c - d); judge(c + d); }
                double second = -1e300; for (const auto& q : judged) if (std::labs(q.first - n) > 2) second = std::max(second, q.second);
                // Another transmission's pilots agree with the ones looked for in
                // part, by the signs the two have in common, and a place that
                // fits in part is not where the samples went.
                return top.clear > 15.0 && top.part > 0.75 && (top.all - second > 12.0 || slip_tries >= 3);
            };
            // The two halves of the pilot grid stand uneven about the middle: an
            // image an odd number of periods away lies a sample beside the period.
            if (small) for (long a = -2; a <= 2; ++a) for (long d = -2; d <= 2; ++d) judge(n1 + a * A + d);
            if (small) judge(0);
            bool found = small && sure();
            const bool close = small && !found && top.clear > 15.0;   // an image as good: the search below cannot tell either
            // Under a new interferer nothing fits anywhere, or the part of the
            // frame before a step does: before either is believed, the frame is
            // looked at once more with the noise that is in it.
            const auto weigh = [&] {
                if (weighed) return false;
                weighed = true; loud_from = sb;
                if (!slipWeigh(y, H, use, static_cast<size_t>(sb))) return false;
                y.q.clear(); slipJoin(y, y.q, 0);
                y.L = y.q.size() / y.np; L = static_cast<double>(y.L);
                return true;
            };
            const long reach = static_cast<long>(std::max(4096.0, 0.25 * sampleRate())) + (place_open ? static_cast<long>(pre_len) : 0);
            long far = 0;
            bool few = false;   // a far place found, by fewer symbols than it takes
            if (!found && !(close && slip_tries < 3)) {
                ++slip_st.wide;
                if (slipWide(y, frame0, from, (m + 2) * sym, reach, far)) {
                    // The pilots stand where they should: it is the noise that
                    // has risen, and the tracker is to learn it.
                    if (big && !small && std::labs(far) <= 1) {
                        if (weigh()) { --pass; continue; }
                        slip_tries = 0; slip_dead_from = 0;
                        return true;
                    }
                    top = SlipScore(); judged.clear();
                    for (long a = -2; a <= 2; ++a) for (long d = -2; d <= 2; ++d) judge(far + a * A + d);
                    found = sure();
                    // Among this many places a few symbols of another
                    // transmission fit one of them by chance.
                    few = found && m < kSlipFarSymbols && (slip_tries < 3 || slip_end);
                    if (few) found = false;
                }
            }
            if (!found && !few && big && weigh()) { --pass; continue; }
            if (!found && slip_tries < 3 && (few || ((big || close) && slip_dead_from == 0))) { ++slip_tries; --pass; continue; }
            slip_tries = 0;
            // The prefix alone spoke, for periods of the grid: another step is
            // not what it saw, and the pilots by themselves had seen none.
            if (by_prefix && std::labs(n - A * std::lround(static_cast<double>(n) / static_cast<double>(A))) > 2) found = false;
            // Under a wrong count the pilots looked for are not the ones sent,
            // and where they fit best is chance: that is a look's to put right.
            if (!slip_count_sure) found = false;
            if (!found || n == 0) {
                if (big) {
                    if (sb == 0 && slip_dead_from == 0) slip_dead_from = static_cast<uint64_t>(frame0);
                    // Pilots that fit nowhere are no measure of the noise. Taken
                    // for one, they make every place look as good as another: the
                    // next frames are "mended" to where chance has it, or pass for
                    // whole after the signal has gone.
                    slip_hold = std::min(slip_hold, static_cast<size_t>(sb));
                }
                if (!big) slip_dead_from = 0;
                return true;
            }
            slip_dead_from = 0;
            // Paths that stand a prefix or less apart are the tracker's to
            // follow. Further apart no window holds both, and the buffer is
            // moved to the one that is up.
            if (std::labs(n) < static_cast<long>(cp) && slipIsFade(y, frame0, s0, n)) return true;
            // A preamble where this frame should begin, and whole frames "lost"
            // after it: the transmitter skipped them and sent its preamble early.
            // That is the preamble search's to take up, not a gap to mend.
            if (!tracking.skip_preambles && n >= static_cast<long>(frame_len) &&
                checkExpectedPreamble(rd, static_cast<double>(demod->fractionalCFOHz())).present) {
                ++slip_st.early_preambles;
                return true;
            }
            double unsure = 0.0;
            const int64_t p = slipPlace(y, frame0, s0, n, unsure);
            if (n < 0) {
                // What is left once they are out must still hold the frame: the
                // read position never stands past the last sample.
                const uint64_t all = static_cast<uint64_t>(std::max(p, frame0 + static_cast<int64_t>(frame_len)) - n);
                if (buf_abs0 + buf.size() < all) { slip_need = all; if (!fill(static_cast<size_t>(all - buf_abs0) - rd)) return slip_end; slip_need = 0; }
            }
            slipMend(p, n, unsure, small && !big ? harm : 1.0);
            if (s0 <= 1) demod->dropPilotRows(2);
            const uint64_t need = static_cast<uint64_t>(frame0) + frame_len;
            if (buf_abs0 + buf.size() < need) { slip_need = need; if (!fill(static_cast<size_t>(need - buf_abs0) - rd)) return false; slip_need = 0; }
            // A gap to the end of the frame leaves no symbol of it to look at.
            // What stands ahead of the gap may be a preamble that came early (a
            // transmitter that skipped frames), and no step is to be read from it.
            // Symbols found broken that the gap leaves in place are neither the
            // signal held nor silence, and teach nothing.
            if (n > 0 && p + n >= frame0 + static_cast<int64_t>(frame_len)) {
                if (big) slip_hold = std::min(slip_hold, static_cast<size_t>(sb));
                return true;
            }
        }
        return true;
    }
    static constexpr double slip_limit = 30.0, slip_doubt = 8.0;
    static constexpr size_t kSlipFarSymbols = 16;
    static constexpr long kSlipFadeSymbols = 16;
    static constexpr size_t kSlipTurnSymbols = 4;
