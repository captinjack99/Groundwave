    // Whether a preamble stands before a frame. Part of CarrierRx::Impl
    // (carrier_rx.cpp).
    //
    // A station sends the preambles it likes: one before every frame with
    // f mod P_pre = 0, a beacon before frame 0, or none, and it may change that
    // while it is on the air. Nothing tells a listener. What is certain is where
    // one may stand, so at each such frame the lock takes both readings: the
    // frame begins here, or a preamble's length on. The pilots of a frame are
    // known in every symbol, so the reading that is right collects their power
    // along the paths held and the other collects noise. The difference decides,
    // symbol by symbol, until it is clear; the preamble itself is asked only
    // where the pilots leave it open, since a fade can take it and leave the
    // frame, or the other way round.

    static constexpr double kPlaceClear = 15.0;      ///< log-likelihood one reading must be ahead by
    static constexpr double kPlaceChanceSigmas = 4.0;  ///< and the power it must collect, over the spread of noise
    static constexpr size_t kPlaceMoreSymbols = 24;  ///< symbols of the frames behind it that are asked when its own do not tell
    uint64_t place_at = 0;            ///< the place judged last, absolute
    int      place_says = -1;
    bool     place_clear = false;

    /// A new lock, or samples that count from 0 again: no place is judged yet.
    void forgetPlace() { place_at = 0; place_says = -1; place_clear = place_open = false; }

    /// Does a preamble stand at buf[rd], before the frame with counter air_f?
    /// 1: yes, 0: no, -1: more samples are needed. `by_pilots`: the frame's own
    /// pilots have said so. One frame is held.
    int preamblePlace(bool& by_pilots) {
        const uint64_t here = buf_abs0 + rd;
        if (place_at == here && place_says >= 0) { by_pilots = place_clear; return place_says; }
        followTold();   // the word changes at frame 0
        const auto say = [&](int what, bool clear) {
            place_at = here; place_says = what; place_clear = by_pilots = clear;
            if (clear) {
                place_showed = true;
                ++(what ? slip_st.places_preamble : slip_st.places_none);
                place_open = false;
            }
            // What the station sends is learned only from a place in a frame
            // the signal shows itself in: noise also reads one way or the other,
            // and a lock that expects preambles from noise ends late.
            if (clear || what) (air_f == 0 ? heard_zero : heard_mid) = what != 0;
            return what;
        };
        const size_t whole = frame_len + pre_len;
        // The frames behind it are waited for only while the signal is there:
        // gone, they cannot tell, and waiting would put off the end of the lock.
        const bool there = here - std::min(here, alive_at) <= frame_len + pre_len;
        const size_t more = cfg.air.preamble_every_frames > 1 && there ? kPlaceMoreSymbols * sym : 0;
        double D = 0.0;
        for (const size_t n : {frame_len, whole, whole + more}) {
            if (!fill(n) && !slip_end) return -1;
            if (tracking.pilots && !tracking.skip_preambles) {
                if (!placeByPilots(std::min(n, buf.size() - rd), D)) D = 0.0;
                if (D > kPlaceClear) return say(0, true);
                if (D < -kPlaceClear) return say(1, true);
            }
            if (n < whole) continue;
            if (buf.size() - rd < pre_len + sym) break;
            const double offset_hz = static_cast<double>(demod->fractionalCFOHz());
            const ExpectedPreamble ep = checkExpectedPreamble(rd, offset_hz);
            if (ep.present) return say(1, false);
            // Nothing to wait for, and nothing to be read, where the signal is gone.
            if (ep.silent) break;
            if (D == 0.0 && buf.size() - rd >= whole) {   // no paths are held yet, or wrong ones
                const double none = pilotLikeness(rd, offset_hz, S), one = pilotLikeness(rd + pre_len, offset_hz, S);
                // Unsigned, they fit a transmission that has started again as
                // well: against what has been heard of this station they do not
                // say "none" once the count of this lock is borne out.
                const bool heard = preambleDue(air_f) && (sent_mid || zero_heard);
                if (std::fabs(none - one) > 2.0 * kPlaceClear && (one > none || !slip_count_sure || !heard))
                    return say(one > none ? 1 : 0, false);
            }
        }
        // Neither shows: what the station was last found to send, until pilots
        // are seen again. slipCheck() then finds a frame cut in the wrong place.
        place_open = true;
        ++slip_st.places_open;
        place_at = here; place_says = preambleDue(air_f) ? 1 : 0; place_clear = by_pilots = false;
        return place_says;
    }

    /// How much likelier the pilots in the `n` samples at buf[rd] make a frame
    /// that begins there than one that begins a preamble later. False: the
    /// demodulator holds no paths to weigh them by, or none that suit.
    bool placeByPilots(size_t n, double& D) {
        const long pre = static_cast<long>(pre_len / sym);
        const long m0 = static_cast<long>(n / sym), m1 = std::max(0L, m0 - pre);
        SlipEyes y[2];
        for (int i = 0; i < 2; ++i) {
            std::vector<double> known;
            if (sfo_active) {
                const double k0 = np_known; const uint64_t a0 = np_known_at;
                for (size_t s = 0; s < S; ++s) known.push_back(knownDelay(buf_abs0 + rd + static_cast<size_t>(i) * pre_len + s * sym + sym / 2));
                np_known = k0; np_known_at = a0;
            }
            y[i].hold = demod->pilotHold(known);
            if (!y[i].hold.ok) return false;
            y[i].hold.delay += y[i].hold.drift * static_cast<double>(i * pre);
            y[i].np = y[i].hold.f.size(); y[i].w0 = 2.0 * kPi / static_cast<double>(N);
            slipJoin(y[i], y[i].q, 0);
            y[i].L = y[i].q.size() / y[i].np;
        }
        const int64_t far = std::numeric_limits<int64_t>::max() / 2, at = static_cast<int64_t>(buf_abs0 + rd);
        // A tone that has come on right on a pilot is louder than all that is
        // weighed here. The noise of each pilot is taken as it is now, from the
        // symbols that are the frame's in both readings.
        {
            std::vector<std::complex<double>> H(S * y[0].np);
            std::vector<char> use(S, 0);
            for (long j = pre; j < std::min(m0, static_cast<long>(S)); ++j) {
                slipFit(y[0], at, j, 0, far);
                std::copy(y[0].h.begin(), y[0].h.end(), H.begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(j) * y[0].np));
                use[static_cast<size_t>(j)] = 1;
            }
            if (slipWeigh(y[0], H, use, static_cast<size_t>(pre))) {
                y[1].hold.amp = y[0].hold.amp;
                for (SlipEyes& e : y) { e.q.clear(); slipJoin(e, e.q, 0); e.L = e.q.size() / e.np; }
            }
        }
        const double np = static_cast<double>(y[0].np), L = static_cast<double>(y[0].L);
        double none = 0.0, one = 0.0, left0 = 0.0, left1 = 0.0;
        double fits0 = 0.0, fits1 = 0.0;   // power each reading collects beyond the share that falls to it by chance
        for (long j = 0; j < m0; ++j) {
            const SlipFit a = slipFit(y[0], at, j, 0, far);
            left0 += (a.e - a.p) / (np - L);
            // In a preamble the pilots looked for are not there, and what is
            // sent agrees with them by chance: its share of the power, not more.
            if (j < pre) { none += a.p - L - 2.0 * a.e * L / np; left1 += 1.0; continue; }
            if (j - pre >= m1) continue;
            const SlipFit b = slipFit(y[1], at + static_cast<int64_t>(pre_len), j - pre, 0, far);
            left1 += (b.e - b.p) / (np - L);
            none += a.p; one += b.p;
            fits0 += a.p - a.e * L / np; fits1 += b.p - b.e * L / np;
        }
        // The reading that is right collects the pilots' power and the other its
        // share by chance. Where neither stands out, the paths held do not suit
        // what is received, and which of the two suits them less badly says
        // nothing: a tone or a burst has been taken for the channel.
        if (m1 > 0 && !(std::max(fits0, fits1) > 3.0 * std::max(0.0, std::min(fits0, fits1)))) return false;
        // Noise that has risen since it was read makes every difference larger.
        const double risen = std::max(1.0, std::min(left0, m1 > 0 ? left1 : left0) / static_cast<double>(std::max(m0, 1L)));
        double d = (none - one) / risen;
        // Where neither holds more than chance gives, there is nothing to read:
        // noise alone, or a signal cut at a place that is not its own, can put
        // one reading far enough ahead of the other to pass for clear.
        if (!(std::max(fits0, fits1) > kPlaceChanceSigmas * risen * std::sqrt(2.0 * L * static_cast<double>(std::max(m0, 1L))))) return false;
        // Only the frame behind it speaks for a preamble; that nothing fits here
        // may as well be a fade.
        if (d < 0.0 && m1 == 0) d = 0.0;
        D = d == 0.0 ? 1e-9 : d;
        return true;
    }

    /// How well `m` symbols from buf[pos] on agree with the plan's signs as the
    /// first of a frame, whatever its word, counter, and channel: the products
    /// of neighboring symbols summed over each group of the word, each over its
    /// spread when the signs are not the plan's.
    double pilotLikeness(size_t pos, double offset_hz, size_t m) {
        const AirPilotPlan& plan = *cfg.air.pilots;
        m = std::min({m, S, buf.size() > pos ? (buf.size() - pos) / sym : 0});
        if (!like_fft) like_fft = std::make_unique<FFTEngine>(N);
        const double step = 2.0 * kPi * offset_hz / sampleRate();
        ComplexBuf body(N), bins;
        std::vector<std::complex<double>> now(plan.pilots), was(plan.pilots), sum(plan.groups);
        std::vector<double> spread(plan.groups);
        double all = 0.0;
        for (size_t s = 0; s < m; ++s) {
            const size_t at = pos + s * sym + cp / 2;
            std::copy_n(buf.begin() + static_cast<ptrdiff_t>(at), N, body.begin());
            if (offset_hz != 0.0) rotateBlock(body.data(), N, 0.0, step);
            like_fft->forward(body, bins);
            for (size_t k = 0; k < plan.pilots; ++k)
                now[k] = std::complex<double>(bins[static_cast<size_t>((plan.stream_bin[k] + static_cast<int>(N)) % static_cast<int>(N))]);
            if (s > 0) {
                std::fill(sum.begin(), sum.end(), std::complex<double>());
                std::fill(spread.begin(), spread.end(), 0.0);
                for (size_t k = 0; k < plan.pilots; ++k) {
                    const int g = plan.group[k];
                    if (g < 0) continue;
                    const std::complex<double> z = now[k] * std::conj(was[k]) * static_cast<double>(plan.patternSign(s, k) * plan.patternSign(s - 1, k));
                    sum[static_cast<size_t>(g)] += z;
                    spread[static_cast<size_t>(g)] += std::norm(z);
                }
                for (size_t g = 0; g < plan.groups; ++g)
                    if (spread[g] > 0.0) all += std::norm(sum[g]) / spread[g];
            }
            std::swap(now, was);
        }
        return all;
    }
    std::unique_ptr<FFTEngine> like_fft;
