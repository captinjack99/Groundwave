// The pilots' tracker: a locked receiver takes noise, delay profile, carrier
// offset, and the start of the pooled estimate from the pilots of every frame.
// Part of ofdm.cpp.

void OFDMDemodulator::refineCellNoise(ComplexBuf& cells, const std::vector<float>& h2, const ComplexBuf& points, std::vector<float>& nv) {
    const size_t Nd = alloc_.dataCount(), N = p_.fft_size;
    if (Nd == 0 || cells.size() < Nd || h2.size() != cells.size() || nv.size() != cells.size()) return;
    if (cn_bin_.empty()) {
        std::vector<std::pair<int, size_t>> at;   // frequency, place: data below Nd, pilots after
        const auto sf = [&](size_t b) { return b < N / 2 ? static_cast<int>(b) : static_cast<int>(b) - static_cast<int>(N); };
        for (size_t i = 0; i < Nd; ++i) at.push_back({sf(alloc_.data_indices[i]), i});
        for (size_t k = 0; k < pf_pos_.size(); ++k) at.push_back({static_cast<int>(pf_freq_[k]), Nd + k});
        std::sort(at.begin(), at.end());
        std::vector<int> f, d;
        cn_pilot_.assign(pf_pos_.size(), 0);
        for (const auto& [q, i] : at) {
            if (i >= Nd) cn_pilot_[i - Nd] = f.size();
            f.push_back(q); d.push_back(i < Nd ? static_cast<int>(i) : -1);
            cn_bin_.push_back(static_cast<size_t>((q + static_cast<int>(N)) % static_cast<int>(N)));
        }
        cn_.setCarriers(std::move(f), std::move(d));
    }
    cn_.setPoints(points);
    // A burst of noise lies over a few symbols: their cells count for less, here
    // and in the decoder.
    const size_t S = cells.size() / Nd;
    std::vector<double> loud;
    cn_.loudSymbols(cells.data(), h2.data(), S, Nd, static_cast<double>(noise_var_), loud);
    std::vector<float> power = h2;
    if (std::any_of(loud.begin(), loud.end(), [](double w) { return w > 0.0; }))
        for (size_t j = 0; j < S * Nd; ++j) {
            const double v = cn_.have() ? static_cast<double>(noise_bin_[alloc_.data_indices[j % Nd]]) : static_cast<double>(noise_var_);
            if (v > 0.0) power[j] = static_cast<float>(static_cast<double>(h2[j]) * v / (v + loud[j / Nd]));
        }
    cn_.feedCells(cells.data(), power.data(), S, Nd, static_cast<double>(noise_var_));
    cn_.settle();
    // What a cell sees holds the error of the channel estimate too. The figures
    // the estimators judge themselves by stay the pilots' (refreshFromPilots):
    // an estimate gone wrong must not raise the noise it is measured against.
    for (size_t c = 0; c < cn_bin_.size(); ++c) noise_bin_[cn_bin_[c]] = static_cast<float>(std::exp(cn_.lnVar(c)));
    // What the channel estimate misses between the pilots, the cells tell, and
    // the decoder has them without it. The noise above keeps it: an estimate gone
    // wrong is known by the cells that do not fit it, and must go on being so.
    std::vector<std::complex<double>> gain;
    cn_.gains(cells.data(), power.data(), S, Nd, static_cast<double>(noise_var_), gain);
    for (size_t i = 0; i < Nd; ++i) {
        const std::complex<double> g = gain[i];
        double heard = 0.0, among = 0.0;
        for (size_t j = i; j < S * Nd; j += Nd) if (h2[j] > 0.f) { heard += static_cast<double>(h2[j]); among += 1.0; }
        const double v = static_cast<double>(noise_bin_[alloc_.data_indices[i]]);
        const double own = std::max(v - std::norm(g - 1.0) * heard / std::max(among, 1.0), 0.5 * v);
        for (size_t s = 0, j = i; s < S; ++s, j += Nd) {
            if (!(h2[j] > 0.f)) continue;
            nv[j] = static_cast<float>((own + loud[s]) / (static_cast<double>(h2[j]) * std::norm(g)));
            cells[j] = ComplexSample(std::complex<double>(cells[j]) / g);
        }
    }
    // The pilots by their noise, the mean weight one. A tone that stands right on
    // a pilot leaves nothing on the cells beside it, and they give it away as
    // little as they would a clean one: a pilot that scatters far more than they
    // do is as noisy as it scatters.
    const size_t np = cn_pilot_.size();
    double s = 0.0, usual = 0.0;
    if (pr_own_.size() == np && np > 0) {
        std::vector<double> sorted = pr_own_;
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(np / 2), sorted.end());
        usual = sorted[np / 2];
    }
    cn_w_.resize(np);
    for (size_t k = 0; k < np; ++k) {
        double v = std::exp(cn_.lnVar(cn_pilot_[k]));
        if (usual > 0.0 && pr_own_[k] > kPilotScatter * std::max(v, usual)) {
            v = pr_own_[k];
            noise_bin_[alloc_.pilot_indices[pf_pos_[k]]] = static_cast<float>(v);
        }
        cn_w_[k] = 1.0 / v; s += cn_w_[k];
    }
    cn_wp_.assign(alloc_.pilotCount(), 0.f);
    for (size_t k = 0; k < np; ++k) { cn_w_[k] *= static_cast<double>(np) / s; cn_wp_[pf_pos_[k]] = static_cast<float>(cn_w_[k]); }
    // A pilot whose channel no path explains, beside a notch at 0 Hz or under a
    // tone, says as little about the paths as a noisy one: fitted along, it
    // calls up paths where nothing is.
    if (!prof_.strays.empty() && pr_signal_ > 0.0) {
        double sum = 0.0;
        for (size_t k = 0; k < np; ++k) {
            double v = static_cast<double>(np) / (s * cn_w_[k]);
            for (const StrayCarrier& q : prof_.strays) if (q.freq == static_cast<int>(pf_freq_[k])) v += q.power * pr_signal_;
            cn_w_[k] = 1.0 / v; sum += cn_w_[k];
        }
        for (double& q : cn_w_) q *= static_cast<double>(np) / sum;
    }
}

OFDMDemodulator::PilotHold OFDMDemodulator::pilotHold(const std::vector<double>& known) const {
    PilotHold o;
    const size_t np = pf_pos_.size();
    if (!pr_on_ || !pr_drift_have_ || !(pr_noise_w_ > 0.0) || np < 4 || pr_pow_.size() != np) return o;
    double x2 = 0.0; for (size_t k = 0; k < np; ++k) x2 += std::norm(std::complex<double>(alloc_.pilot_values[pf_pos_[k]])) / static_cast<double>(np);
    o.noise = std::max(pr_noise_ / x2, 1e-12); o.signal = pr_signal_; o.pilot_power = x2;
    // A tracker fed on noise alone knows no delay to judge a frame by.
    if (!(o.signal > 0.1 * o.noise)) return o;
    o.delay = static_cast<double>(window_delay_); o.drift = pr_drift_; o.power = pr_pow_;
    o.delay_var = pr_dvar_; o.drift_var = pr_rvar_;
    for (size_t k = 0; k < np; ++k) o.f.push_back(static_cast<double>(pf_freq_[k]));
    o.alias = static_cast<double>(p_.fft_size) / static_cast<double>(std::max<size_t>(p_.pilot_spacing, 1));
    double top = -1.0;
    for (const DelayPath& q : prof_.paths) { o.paths.push_back(q.delay); if (q.power > top) { top = q.power; o.strongest = q.delay; } }
    if (o.paths.empty()) o.paths.push_back(0.0);
    for (const double k : known) o.known.push_back(k - pr_known_now_);
    if (cn_on_ && cn_w_.size() == np) for (const double w : cn_w_) o.amp.push_back(std::sqrt(w));
    // A pilot the paths say nothing about has nothing to say about the timing.
    if (!prof_.strays.empty() && 2 * prof_.strays.size() < np) {
        if (o.amp.empty()) o.amp.assign(np, 1.0);
        for (const StrayCarrier& q : prof_.strays)
            for (size_t k = 0; k < np; ++k) if (static_cast<int>(pf_freq_[k]) == q.freq && q.power * o.signal > o.noise) o.amp[k] = 0.0;
    }
    o.ok = true;
    return o;
}

void OFDMDemodulator::pilotsAt(const ComplexBuf& body, const std::vector<float>& signs, std::complex<double>* h) {
    const size_t N = p_.fft_size, W = edgeLength();
    ComplexBuf in(body), out;
    if (cfo_rad_per_sample_ != 0.f)
        for (size_t n = 0; n < W + N; ++n) {
            const double ph = std::fmod(-static_cast<double>(cfo_rad_per_sample_) * static_cast<double>(n), 2.0 * M_PI);
            in[n] *= ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }
    for (size_t n = 0; n < W; ++n) in[N + n] += edge_w_[n] * (in[n] - in[N + n]);
    in.erase(in.begin(), in.begin() + static_cast<ptrdiff_t>(W));
    out.resize(N);
    fft_->forward(in, out);
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        h[k] = std::complex<double>(out[alloc_.pilot_indices[i]]) / (std::complex<double>(alloc_.pilot_values[i]) * static_cast<double>(signs[i]));
    }
}

void OFDMDemodulator::pilotWave(const std::vector<float>& signs, const std::vector<double>& amp, double delay, ComplexBuf& out) {
    const size_t N = p_.fft_size;
    ComplexBuf in(N, ComplexSample(0.f, 0.f));
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        in[alloc_.pilot_indices[i]] = alloc_.pilot_values[i] * signs[i] * (amp.empty() ? 1.f : static_cast<float>(amp[k] * amp[k])) *
            ComplexSample(std::polar(1.0, -2.0 * M_PI / static_cast<double>(N) * static_cast<double>(pf_freq_[k]) * delay));
    }
    out.resize(N);
    fft_->inverse(in, out);
    if (cfo_rad_per_sample_ != 0.f)
        for (size_t n = 0; n < N; ++n)
            out[n] *= ComplexSample(std::polar(1.0, std::fmod(static_cast<double>(cfo_rad_per_sample_) * static_cast<double>(n), 2.0 * M_PI)));
}

void OFDMDemodulator::dropPilotRows(size_t n) {
    n = std::min(n, pr_rows_);
    const size_t np = pf_pos_.size();
    pr_rows_ -= n; pr_kept_ = std::min(pr_kept_, pr_rows_);
    pr_h_.resize(pr_rows_ * np); pr_time_.resize(pr_rows_); pr_sh_.resize(pr_rows_); pr_kn_.resize(pr_rows_);
    pr_pw_.resize(pr_rows_ * alloc_.dataCount());
}

double OFDMDemodulator::fadeTurnHz(size_t pairs) const {
    // Not clear of its own error, it is noise and not a turning channel.
    if (!(pr_fade_ > 2.0 * pr_fade_err_) || pr_fade_err_ < 0.0 || pairs == 0) return 0.0;
    // Two symbols of a channel spread by a Doppler of f T turns a symbol have
    // (pi f T)^2 of their power apart, and it holds together for 1 / (2 f T).
    const double n = static_cast<double>(pairs), fT = std::sqrt(pr_fade_) / M_PI;
    const double together = std::min(n, std::max(1.0, 0.5 / fT));
    return std::sqrt(pr_fade_ * together / n) * static_cast<double>(p_.sample_rate) / (2.0 * M_PI * static_cast<double>(p_.symbolLength()));
}

void OFDMDemodulator::dropFirstPilotRows(size_t n) {
    const auto drop = static_cast<std::ptrdiff_t>(n);
    pr_h_.erase(pr_h_.begin(), pr_h_.begin() + drop * static_cast<std::ptrdiff_t>(pf_pos_.size()));
    pr_time_.erase(pr_time_.begin(), pr_time_.begin() + drop);
    pr_sh_.erase(pr_sh_.begin(), pr_sh_.begin() + drop);
    pr_kn_.erase(pr_kn_.begin(), pr_kn_.begin() + drop);
    pr_pw_.erase(pr_pw_.begin(), pr_pw_.begin() + drop * static_cast<std::ptrdiff_t>(alloc_.dataCount()));
    pr_rows_ -= n;
}

OFDMDemodulator::PilotRefresh OFDMDemodulator::refreshFromPilots(bool decodes) {
    using cd = std::complex<double>;
    PilotRefresh out;
    // What the pooled estimate of the next frame starts from: this frame's, or
    // the per-symbol estimate where the frame was not pooled.
    if (pool_h_.size() == p_.fft_size && frame_pooled_) pre_h_ = pool_h_;
    else pre_h_ = ch_est_;
    pre_k_ = 1; pre_shift_ = 0; pre_age_ = 0; pool_blocked_ = false;

    const size_t np = pf_pos_.size();
    if (!pr_drift_have_ && pr_kept_ > 0 && pr_rows_ >= pr_kept_ + 4) {
        // Symbols kept from frames that showed no signal: this frame is read by
        // itself first. Beside a signal the others are noise of another
        // strength, and paths would be found to follow it.
        const auto h0 = pr_h_; const auto t0 = pr_time_; const auto s0 = pr_sh_; const auto k0 = pr_kn_; const auto p0 = pr_pw_;
        const size_t rows = pr_rows_, kept = pr_kept_; const int unseen = pr_unseen_;
        dropFirstPilotRows(kept); pr_kept_ = 0;
        const PilotRefresh alone = refreshFromPilots();
        if (alone.ok) return alone;
        pr_h_ = h0; pr_time_ = t0; pr_sh_ = s0; pr_kn_ = k0; pr_pw_ = p0;
        pr_rows_ = rows; pr_kept_ = kept; pr_unseen_ = unseen;
    }
    const size_t W = pr_rows_;
    const size_t want = 20;
    if (np < 4 || W < 4 || W <= pr_kept_) return out;   // or every symbol of the frame was held: nothing new
    const double N = static_cast<double>(p_.fft_size), w0 = 2.0 * M_PI / N, cp = static_cast<double>(p_.cpLength());
    std::vector<double> f(np);
    for (size_t k = 0; k < np; ++k) f[k] = static_cast<double>(pf_freq_[k]);
    const double span = f.back() - f.front() + 1.0;
    // Pilots of unequal noise: each is brought to the same noise by its
    // amplitude `aw`, in the observations and in what they are compared with.
    const bool weighed = cn_on_ && cn_w_.size() == np;
    std::vector<double> aw(np, 1.0);
    if (weighed) for (size_t k = 0; k < np; ++k) aw[k] = std::sqrt(cn_w_[k]);
    // t[k] = aw[k] exp(j w0 f[k] x), from pilot to pilot: the steps between them
    // are few different ones.
    std::vector<double> gaps; std::vector<size_t> gap_of(np, 0);
    for (size_t k = 1; k < np; ++k) {
        const double q = f[k] - f[k - 1];
        size_t i = 0; while (i < gaps.size() && gaps[i] != q) ++i;
        if (i == gaps.size()) gaps.push_back(q);
        gap_of[k] = i;
    }
    std::vector<cd> hop(gaps.size());
    const auto ramp = [&](double x, cd* t, bool scaled) {
        for (size_t i = 0; i < gaps.size(); ++i) hop[i] = std::polar(1.0, w0 * gaps[i] * x);
        double re = std::cos(w0 * f[0] * x), im = std::sin(w0 * f[0] * x);
        for (size_t k = 0; k < np; ++k) {
            if (k) { const double hr = hop[gap_of[k]].real(), hi = hop[gap_of[k]].imag(), q = re * hr - im * hi; im = re * hi + im * hr; re = q; }
            const double a = scaled ? aw[k] : 1.0;
            t[k] = cd(a * re, a * im);
        }
    };
    const auto times = [](const cd& a, const cd& b) { return cd(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()); };
    const auto spread = [&] {   // of the pilots' frequencies, by weight
        double fm = 0.0, fv = 0.0;
        for (size_t k = 0; k < np; ++k) fm += aw[k] * aw[k] * f[k] / static_cast<double>(np);
        for (size_t k = 0; k < np; ++k) fv += aw[k] * aw[k] * (f[k] - fm) * (f[k] - fm);
        return fv;
    };
    // Rows in the timing of now; `r0` undrifted, then turned by the drift.
    const double tm = pr_time_[W - 1];
    std::vector<cd> h(W * np);
    double e = 0.0;
    std::vector<cd> t(np);
    for (size_t s = 0; s < W; ++s) {
        ramp(static_cast<double>(pr_shift_ - pr_sh_[s]) + pr_kn_[s] - pr_kn_[W - 1], t.data(), true);
        for (size_t k = 0; k < np; ++k) {
            h[s * np + k] = times(pr_h_[s * np + k], t[k]);
            e += std::norm(h[s * np + k]);
        }
    }
    // Silence, or samples past what a float holds, say nothing: fitted they
    // would leave the readings as 0/0 and everything measured against them.
    if (!(e > 0.0) || !std::isfinite(e)) { dropPilotRows(W); return out; }
    // The symbols after the last one read were held, and the delay went on
    // through them. What follows is of the time tm; the end brings it back.
    const double ahead = pr_t_ - tm, step_ahead = pr_known_now_ - pr_kn_[W - 1];
    const float went = pr_drift_have_ ? static_cast<float>(pr_drift_ * ahead + step_ahead) : 0.f;
    window_delay_ -= went;
    const auto energy = [&](const std::vector<cd>& r, double d, double drift) {
        double m = 0.0;
        if (drift == 0.0) ramp(d, t.data(), true);
        for (size_t s = 0; s < W; ++s) {
            if (drift != 0.0) ramp(d + drift * (pr_time_[s] - tm), t.data(), true);
            double re = 0.0, im = 0.0;
            const cd* const q = &r[s * np];
            for (size_t k = 0; k < np; ++k) { re += q[k].real() * t[k].real() - q[k].imag() * t[k].imag(); im += q[k].real() * t[k].imag() + q[k].imag() * t[k].real(); }
            m += re * re + im * im;
        }
        return m / static_cast<double>(np);
    };
    // The rows of `h`, each turned back by what a drift moved it from the last
    // one: energy() at that drift is energy() of these at none.
    const auto undrifted = [&](double drift) {
        std::vector<cd> o(h);
        if (drift != 0.0)
            for (size_t s = 0; s < W; ++s) {
                ramp(drift * (pr_time_[s] - tm), t.data(), false);
                for (size_t k = 0; k < np; ++k) o[s * np + k] = times(o[s * np + k], t[k]);
            }
        return o;
    };
    // Delays a receiver may see: the window stands inside the prefix.
    // A path's image lies one period of the usual pilot spacing away. The mean
    // spacing will not do: with few pilots the closer ones, beside 0 Hz and at
    // the band's ends, put its period where no image is.
    std::vector<size_t> times_seen(gaps.size(), 0);
    for (size_t k = 1; k < np; ++k) ++times_seen[gap_of[k]];
    double spacing = N; size_t seen_most = 0;
    for (size_t i = 0; i < gaps.size(); ++i) {
        if (gaps[i] > static_cast<double>(p_.pilot_spacing) + 0.5) continue;   // from one run to the next
        if (times_seen[i] > seen_most || (times_seen[i] == seen_most && gaps[i] > spacing)) { seen_most = times_seen[i]; spacing = gaps[i]; }
    }
    const double alias = seen_most ? N / spacing : N;
    const double half = std::min(0.75 * cp, 0.48 * alias), mid = 0.5 * cp;
    const double ds = 0.25 * N / span;
    // The same energy, each row by itself or all together, at every delay
    // grid x j from `from` to `till`. Pilots that stand a whole number of pilot
    // spacings apart share a transform; the few that stand elsewhere, at the
    // edges of a run, are added one by one. One sum a delay for all of them
    // would grow with the square of the carriers.
    const size_t gp = std::max<size_t>(p_.pilot_spacing, 1);
    size_t P = 64;
    while (static_cast<double>(P * gp) < 4.0 * span) P *= 2;
    const double M = static_cast<double>(P * gp), grid = N / M;   // at most ds
    std::vector<std::vector<size_t>> classes(gp);
    for (size_t k = 0; k < np; ++k) classes[static_cast<size_t>(pf_freq_[k] - pf_freq_[0]) % gp].push_back(k);
    const auto over = [&](const std::vector<cd>& rows, double from, double till, bool summed, std::vector<float>& E, long& j0) {
        j0 = static_cast<long>(std::floor(from / grid));
        const size_t J = static_cast<size_t>(std::max(static_cast<long>(std::ceil(till / grid)) - j0, 0L)) + 1;
        if (!pr_fft_ || pr_fft_->size() != P) pr_fft_ = std::make_unique<FFTEngine>(P);
        // How a carrier `c` off the first pilot turns over these delays.
        struct Turn { std::vector<float> re, im; };
        const auto turnOf = [&](double c) {
            Turn u; u.re.resize(J); u.im.resize(J);
            const cd one = std::polar(1.0, 2.0 * M_PI * c / M);
            cd z;
            for (size_t j = 0; j < J; ++j) {
                z = j % 64 ? times(z, one) : std::polar(1.0, 2.0 * M_PI * std::fmod(c * static_cast<double>(j0 + static_cast<long>(j)), M) / M);
                u.re[j] = static_cast<float>(z.real()); u.im[j] = static_cast<float>(z.imag());
            }
            return u;
        };
        struct Part { std::vector<size_t> pilots; bool turned; Turn turn; bool transform; };
        std::vector<Part> parts;
        for (size_t c = 0; c < gp; ++c) {
            if (classes[c].size() > 8) { parts.push_back({classes[c], c > 0, c > 0 ? turnOf(static_cast<double>(c)) : Turn(), true}); continue; }
            for (const size_t k : classes[c]) parts.push_back({{k}, true, turnOf(static_cast<double>(pf_freq_[k] - pf_freq_[0])), false});
        }
        const long Pl = static_cast<long>(P);
        const size_t first = static_cast<size_t>(((j0 % Pl) + Pl) % Pl);
        const float share = 1.f / static_cast<float>(np);
        E.assign(summed ? J : W * J, 0.f);
        std::vector<float> re(J), im(J), a(J), b(J);
        ComplexBuf in(P), out_p(P);
        const auto add = [J](const float* xr, const float* xi, const Turn& u, float* yr, float* yi) {
            const float* const ur = u.re.data(); const float* const ui = u.im.data();
            for (size_t j = 0; j < J; ++j) yr[j] += xr[j] * ur[j] - xi[j] * ui[j];
            for (size_t j = 0; j < J; ++j) yi[j] += xr[j] * ui[j] + xi[j] * ur[j];
        };
        for (size_t s = 0; s < W; ++s) {
            std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f);
            for (const Part& part : parts) {
                if (!part.transform) {
                    const size_t k = part.pilots[0];
                    const float qr = static_cast<float>(rows[s * np + k].real() * aw[k]), qi = static_cast<float>(rows[s * np + k].imag() * aw[k]);
                    const float* const ur = part.turn.re.data(); const float* const ui = part.turn.im.data();
                    for (size_t j = 0; j < J; ++j) re[j] += qr * ur[j] - qi * ui[j];
                    for (size_t j = 0; j < J; ++j) im[j] += qr * ui[j] + qi * ur[j];
                    continue;
                }
                std::fill(in.begin(), in.end(), ComplexSample(0.f, 0.f));
                for (const size_t k : part.pilots) {   // conjugated: the forward transform turns the other way
                    const cd& q = rows[s * np + k];
                    in[static_cast<size_t>(pf_freq_[k] - pf_freq_[0]) / gp] = ComplexSample(static_cast<float>(q.real() * aw[k]), static_cast<float>(-q.imag() * aw[k]));
                }
                pr_fft_->forward(in, out_p);
                for (size_t j = 0, p = first; j < J; p = 0) {   // it repeats itself every P delays
                    const size_t n = std::min(J - j, P - p);
                    for (size_t i = 0; i < n; ++i) { a[j + i] = out_p[p + i].real(); b[j + i] = -out_p[p + i].imag(); }
                    j += n;
                }
                if (part.turned) add(a.data(), b.data(), part.turn, re.data(), im.data());
                else for (size_t j = 0; j < J; ++j) { re[j] += a[j]; im[j] += b[j]; }
            }
            float* const to = &E[summed ? 0 : s * J];
            for (size_t j = 0; j < J; ++j) to[j] += share * (re[j] * re[j] + im[j] * im[j]);
        }
        return J;
    };
    // The drift of the delay, by the strongest path.
    const double len = tm - pr_time_[0];
    const double dstep = 0.5 * N / span / std::max(len, 1.0);
    const double dmax = 300e-6 * static_cast<double>(p_.symbolLength());
    const long nd = pr_drift_have_ ? 1 : static_cast<long>(std::ceil(dmax / dstep));
    double best = -1.0, d0 = mid, dr = 0.0;
    {
        // A drift moves each row along its delays, so one transform a row serves
        // every drift.
        const double held = pr_drift_have_ ? pr_drift_ : 0.0;
        const double reach = (std::fabs(held) + static_cast<double>(nd) * dstep) * len + grid;
        std::vector<float> E; long j0 = 0;
        const size_t J = over(h, mid - half - reach, mid + half + reach, false, E, j0);
        const long a = static_cast<long>(std::ceil((mid - half) / grid)), b = static_cast<long>(std::floor((mid + half) / grid));
        std::vector<double> at(static_cast<size_t>(std::max(b - a, 0L)) + 1);
        for (long g = -nd; g <= nd; ++g) {
            const double dd = held + static_cast<double>(g) * dstep;
            std::fill(at.begin(), at.end(), 0.0);
            for (size_t s = 0; s < W; ++s) {
                const long to = a - j0 + std::lround(dd * (pr_time_[s] - tm) / grid);
                const float* const q = &E[s * J + static_cast<size_t>(std::clamp(to, 0L, static_cast<long>(J - at.size())))];
                for (size_t i = 0; i < at.size(); ++i) at[i] += q[i];
            }
            const size_t i = static_cast<size_t>(std::max_element(at.begin(), at.end()) - at.begin());
            if (at[i] > best) { best = at[i]; d0 = static_cast<double>(a + static_cast<long>(i)) * grid; dr = dd; }
        }
    }
    const auto climb = [&](auto&& fun, double x, double st, int n) {
        double fx = fun(x);
        for (int i = 0; i < n; ++i) {
            const double a = fun(x - st), b = fun(x + st);
            const double den = a - 2.0 * fx + b;
            double mv = den < 0.0 ? 0.5 * st * (a - b) / den : (b > a ? st : -st);
            mv = std::clamp(mv, -st, st);
            const double fn = fun(x + mv);
            if (fn >= fx) { x += mv; fx = fn; }
            if (std::fabs(mv) < 0.5 * st) st *= 0.25;
        }
        return x;
    };
    // The two are told apart about the middle of the rows. At the last row a
    // wrong drift is made up for by a wrong delay, and searched one after the
    // other they stop on the way: 0.02 samples a symbol off without any noise.
    const double arm = 0.5 * len;
    double dm = d0 - dr * arm;
    for (int i = 0; i < 2; ++i) {
        const std::vector<cd> still = undrifted(dr);
        dm = climb([&](double d) { return energy(still, d + dr * arm, 0.0); }, dm, ds, 4);
        dr = climb([&](double v) { return energy(h, dm + v * arm, v); }, dr, 0.5 * dstep, 4);
    }
    d0 = dm + dr * arm;
    // In a fade the pilots say little: the delay and drift held count by their
    // own uncertainty, a step is taken only when it is clear of the noise, and
    // a frame whose best delay is no better than noise teaches nothing.
    bool seen = true;
    if (pr_drift_have_ && pr_noise_w_ > 0.0) {
        double x2 = 0.0; for (size_t k = 0; k < np; ++k) x2 += std::norm(cd(alloc_.pilot_values[pf_pos_[k]])) / static_cast<double>(np);
        const double v = pr_noise_ / x2, w = static_cast<double>(W);
        const double held = static_cast<double>(window_delay_);
        const std::vector<cd> still = undrifted(pr_drift_);
        const double dl = climb([&](double d) { return energy(still, d, 0.0); }, held, ds, 4);
        const double el = energy(still, dl, 0.0), eb = energy(h, d0, dr);
        seen = eb > v * (w + 5.0 * std::sqrt(w) + 6.0);
        pr_unseen_ = seen ? 0 : pr_unseen_ + 1;
        if (!seen) { d0 = held; dr = pr_drift_; pr_dvar_ += 4e-4; }
        else {
            const bool step = std::fabs(d0 - dl) > 0.5 && std::fabs(dl - held) < 2.0 && eb - el > v * (5.0 * std::sqrt(w) + 10.0);
            if (!step && std::fabs(d0 - held) > 0.5) d0 = dl;
            const double fv = spread();
            const double sig = std::max(eb - v * w, 0.1 * v) / static_cast<double>(np);   // sum of the gains' power
            const double sd = v / (2.0 * w0 * w0 * sig * fv);
            pr_dvar_ += 4e-4;
            const double k = step ? 1.0 : pr_dvar_ / (pr_dvar_ + 4.0 * sd);   // the end of a fitted line
            d0 = held + k * (d0 - held); pr_dvar_ = step ? sd : (1.0 - k) * pr_dvar_;
            dr = pr_drift_;
        }
    } else {
        // Nothing is known yet, and the first frames of a lock may hold no
        // signal: the best of all these places in noise alone is a delay and a
        // drift too, and what follows would be read by them. The best must stand
        // out of what it leaves; until then the symbols are kept, so that a weak
        // signal adds up.
        const double eb = energy(h, d0, dr), w = static_cast<double>(W);
        const double v = std::max(e - eb, 0.0) / (w * static_cast<double>(np - 1));
        const double tried = std::log(static_cast<double>(2 * nd + 1) * (half / ds + 1.0)) + 9.0;   // wrong once in e^9
        if (!(eb > v * (w + std::sqrt(2.0 * w * tried) + tried))) {
            ++pr_unseen_;
            if (W > 64) dropFirstPilotRows(W - 64);
            pr_kept_ = pr_rows_;
            window_delay_ += went;
            return out;
        }
        pr_unseen_ = 0;
        pr_dvar_ = 0.01; pr_rvar_ = std::pow(100e-6 * static_cast<double>(p_.symbolLength()), 2.0);
    }
    pr_drift_ = std::clamp(dr, -dmax, dmax);
    pr_drift_have_ = true;
    h = undrifted(pr_drift_);

    // Paths, the strongest left first, their gains free from symbol to symbol.
    std::vector<double> del;
    std::vector<cd> r = h, g;
    double left = e;
    std::vector<double> take(np, 1.0);   // 0: a pilot that stands apart, left out of the fit
    const auto solve = [&](const std::vector<double>& D, std::vector<cd>& res, std::vector<cd>& gain) {
        const size_t L = D.size();
        res = h; gain.assign(W * L, cd(0.0, 0.0));
        for (size_t k = 0; k < np; ++k) if (take[k] == 0.0) for (size_t s = 0; s < W; ++s) res[s * np + k] = 0.0;
        if (L == 0) return;
        std::vector<cd> A(L * np), M(L * 2 * L);
        for (size_t l = 0; l < L; ++l) { ramp(D[l], &A[l * np], true); for (size_t k = 0; k < np; ++k) A[l * np + k] *= take[k]; }
        for (size_t i = 0; i < L; ++i) {
            for (size_t j = 0; j < L; ++j) for (size_t k = 0; k < np; ++k) M[i * 2 * L + j] += A[i * np + k] * std::conj(A[j * np + k]);
            M[i * 2 * L + i] += 1e-6 * static_cast<double>(np); M[i * 2 * L + L + i] = 1.0;
        }
        for (size_t i = 0; i < L; ++i) {
            const cd d = M[i * 2 * L + i];
            for (size_t j = 0; j < 2 * L; ++j) M[i * 2 * L + j] /= d;
            for (size_t m = 0; m < L; ++m) { if (m == i) continue; const cd q = M[m * 2 * L + i]; for (size_t j = 0; j < 2 * L; ++j) M[m * 2 * L + j] -= q * M[i * 2 * L + j]; }
        }
        std::vector<cd> y(L);
        for (size_t s = 0; s < W; ++s) {
            for (size_t l = 0; l < L; ++l) { y[l] = 0.0; for (size_t k = 0; k < np; ++k) y[l] += times(h[s * np + k], A[l * np + k]); }
            for (size_t l = 0; l < L; ++l) for (size_t m = 0; m < L; ++m) gain[s * L + l] += M[l * 2 * L + L + m] * y[m];
            for (size_t k = 0; k < np; ++k) for (size_t l = 0; l < L; ++l) res[s * np + k] -= times(gain[s * L + l], std::conj(A[l * np + k]));
        }
    };
    const auto power = [&](const std::vector<cd>& v) { double p = 0.0; for (const cd& c : v) p += std::norm(c); return p; };
    // Paths closer than this do as one path and its slope over the band. Any
    // number can be packed into it, with gains that cancel: they follow noise,
    // and symbol by symbol they make up for a drift that is not there.
    const double sep = 0.5 * N / span;
    const auto crowded = [&](const std::vector<double>& D, double d, size_t but) {
        for (size_t l = 0; l < D.size(); ++l) if (l != but && std::fabs(D[l] - d) < sep) return true;
        return false;
    };
    const auto packed = [&](const std::vector<double>& D) {
        for (size_t l = 0; l < D.size(); ++l) if (crowded(D, D[l], l)) return true;
        return false;
    };
    // All delays together, the gains free: steps of Gauss and Newton on what is
    // left, the gains' own part taken out of the slopes. A path at a time comes
    // near and stays there: with others beside it the delay that matches best is
    // not the one that leaves the least, and 0.05 of a sample is a misfit of
    // -17 dB at the band's edges.
    const auto settle = [&](std::vector<double>& D, std::vector<cd>& res, std::vector<cd>& gain, double p) {
        const size_t L = D.size();
        std::vector<cd> Q(L * np), U(L * np);
        for (int it = 0; it < 8; ++it) {
            for (size_t l = 0; l < L; ++l) {
                ramp(D[l], t.data(), true);
                for (size_t k = 0; k < np; ++k) { Q[l * np + k] = take[k] * std::conj(t[k]); U[l * np + k] = take[k] * w0 * f[k] * std::conj(t[k]); }
            }
            const auto less = [&](cd* v, const cd* q) {   // v without its part along q
                cd c(0.0, 0.0);
                for (size_t k = 0; k < np; ++k) c += std::conj(q[k]) * v[k];
                for (size_t k = 0; k < np; ++k) v[k] -= c * q[k];
            };
            for (size_t l = 0; l < L; ++l) {
                for (int twice = 0; twice < 2; ++twice) for (size_t m = 0; m < l; ++m) less(&Q[l * np], &Q[m * np]);
                double q2 = 0.0; for (size_t k = 0; k < np; ++k) q2 += std::norm(Q[l * np + k]);
                for (size_t k = 0; k < np; ++k) Q[l * np + k] /= std::sqrt(std::max(q2, 1e-12));
            }
            for (size_t l = 0; l < L; ++l) for (size_t m = 0; m < L; ++m) less(&U[l * np], &Q[m * np]);
            std::vector<double> M(L * (L + 1), 0.0);
            for (size_t l = 0; l < L; ++l) {
                for (size_t m = 0; m < L; ++m) {
                    cd u(0.0, 0.0), c(0.0, 0.0);
                    for (size_t k = 0; k < np; ++k) u += std::conj(U[l * np + k]) * U[m * np + k];
                    for (size_t s = 0; s < W; ++s) c += std::conj(gain[s * L + l]) * gain[s * L + m];
                    M[l * (L + 1) + m] = std::real(u * c);
                }
                for (size_t s = 0; s < W; ++s) {
                    cd u(0.0, 0.0);
                    for (size_t k = 0; k < np; ++k) u += std::conj(U[l * np + k]) * res[s * np + k];
                    M[l * (L + 1) + L] -= std::imag(std::conj(gain[s * L + l]) * u);
                }
                M[l * (L + 1) + l] = M[l * (L + 1) + l] * 1.001 + 1e-12 * e;
            }
            for (size_t i = 0; i < L; ++i) {   // positive definite: no pivoting
                const double c = M[i * (L + 1) + i];
                for (size_t j = i; j <= L; ++j) M[i * (L + 1) + j] /= c;
                for (size_t m = 0; m < L; ++m) {
                    if (m == i) continue;
                    const double q = M[m * (L + 1) + i];
                    for (size_t j = i; j <= L; ++j) M[m * (L + 1) + j] -= q * M[i * (L + 1) + j];
                }
            }
            double far = 0.0;
            for (size_t l = 0; l < L; ++l) far = std::max(far, std::fabs(M[l * (L + 1) + L]));
            if (!(far > 1e-4)) break;
            double part = std::min(1.0, ds / far);
            bool better = false;
            for (int half_it = 0; half_it < 3 && !better; ++half_it, part *= 0.25) {
                std::vector<double> Dn = D;
                for (size_t l = 0; l < L; ++l) Dn[l] += part * M[l * (L + 1) + L];
                if (packed(Dn)) continue;
                std::vector<cd> rn, gn2;
                solve(Dn, rn, gn2);
                const double pn = power(rn);
                if (pn < p) { better = pn < 0.999 * p; p = pn; D = Dn; res.swap(rn); gain.swap(gn2); if (!better) return p; }
            }
            if (!better) break;
        }
        return p;
    };
    const double w = static_cast<double>(W), n = static_cast<double>(np);
    const size_t most = std::min<size_t>(6, np / 2);
    // Noise alone: a sum of W exponentials of the residual's mean.
    const double chance = w + 5.0 * std::sqrt(w) + 6.0;
    struct Fit {
        std::vector<double> del; std::vector<cd> r, g; double left = 0.0;
        std::vector<double> take; size_t apart = 0;   // the pilots fitted, and how many are not
        size_t terms() const { return del.size() + apart; }
    };
    constexpr size_t kNone = std::numeric_limits<size_t>::max();
    // A start knows no path. Where the pilot grid's period is shorter than the
    // span the paths may lie in, only the pilots off the grid, at the ends of the
    // runs, tell a path from its image, and paths found one after the other stop
    // at images that suit each other. So every pair of delays is tried, or with
    // many pilots and a long prefix, where that takes seconds and more, every pair
    // of the delays that match best by themselves: that many pilots keep paths
    // apart but for the images, and those match as well.
    const auto bestPair = [&] {
        const double far = std::max(half, cp);
        const size_t every = static_cast<size_t>(std::ceil(2.0 * far / ds)) + 1;
        std::vector<double> at;
        if (static_cast<double>(every) * static_cast<double>(every) * n <= kPairWork) {
            for (size_t j = 0; j < every; ++j) at.push_back(mid - far + 2.0 * far * static_cast<double>(j) / static_cast<double>(every - 1));
        } else {
            std::vector<float> E; long j0 = 0;
            std::vector<size_t> by(over(h, mid - far, mid + far, true, E, j0));
            std::iota(by.begin(), by.end(), size_t{0});
            std::sort(by.begin(), by.end(), [&](size_t a, size_t b) { return E[a] > E[b]; });
            for (size_t i = 0; i < by.size() && at.size() < kPairPlaces; ++i) {
                const double d = static_cast<double>(j0 + static_cast<long>(by[i])) * grid;
                if (!crowded(at, d, kNone)) at.push_back(d);
            }
            std::sort(at.begin(), at.end());
        }
        const size_t J = at.size();
        std::vector<cd> T(J * np), RT(J * np);   // every delay, and the pilots' covariance on it
        for (size_t j = 0; j < J; ++j) ramp(at[j], &T[j * np], true);
        if (np <= W) {
            std::vector<cd> R(np * np);
            for (size_t s = 0; s < W; ++s)
                for (size_t k = 0; k < np; ++k) for (size_t m = 0; m < np; ++m) R[k * np + m] += h[s * np + k] * std::conj(h[s * np + m]);
            for (size_t j = 0; j < J; ++j)
                for (size_t m = 0; m < np; ++m) for (size_t k = 0; k < np; ++k) RT[j * np + m] += T[j * np + k] * R[k * np + m];
        } else {   // the same by way of the symbols, fewer than the pilots
            for (size_t j = 0; j < J; ++j)
                for (size_t s = 0; s < W; ++s) {
                    cd y(0.0, 0.0);
                    for (size_t k = 0; k < np; ++k) y += times(T[j * np + k], h[s * np + k]);
                    for (size_t m = 0; m < np; ++m) RT[j * np + m] += times(y, std::conj(h[s * np + m]));
                }
        }
        const auto dot = [&](const cd* x, const cd* y) { cd c(0.0, 0.0); for (size_t k = 0; k < np; ++k) c += x[k] * std::conj(y[k]); return c; };
        std::vector<double> own(J), tr(np * J), ti(np * J);   // each delay's power, and T with the delays side by side
        for (size_t j = 0; j < J; ++j) {
            own[j] = std::real(dot(&RT[j * np], &T[j * np]));
            for (size_t k = 0; k < np; ++k) { tr[k * J + j] = T[j * np + k].real(); ti[k * J + j] = T[j * np + k].imag(); }
        }
        // T and RT of one delay against T of all the later ones.
        std::vector<double> sums(4 * J);
        double *const cr = sums.data(), *const ci = cr + J, *const pr = ci + J, *const pi = pr + J;
        double most_e = -1.0;
        std::vector<double> pair;
        for (size_t i = 0; i < J; ++i) {
            const double nn = std::real(dot(&T[i * np], &T[i * np])), pii = own[i];
            size_t from = i + 1;
            while (from < J && at[from] - at[i] < sep) ++from;
            std::fill(sums.begin(), sums.end(), 0.0);
            for (size_t k = 0; k < np; ++k) {
                const double xr = T[i * np + k].real(), xi = T[i * np + k].imag(), yr = RT[i * np + k].real(), yi = RT[i * np + k].imag();
                const double *a = &tr[k * J], *b = &ti[k * J];
                for (size_t j = from; j < J; ++j) { cr[j] += xr * a[j] + xi * b[j]; ci[j] += xi * a[j] - xr * b[j]; }
                for (size_t j = from; j < J; ++j) { pr[j] += yr * a[j] + yi * b[j]; pi[j] += yi * a[j] - yr * b[j]; }
            }
            for (size_t j = from; j < J; ++j) {
                const cd c(cr[j], ci[j]), pij(pr[j], pi[j]);
                const double en = (nn * (pii + own[j]) - 2.0 * std::real(pij * std::conj(c))) / std::max(nn * nn - std::norm(c), 1e-6 * nn * nn);
                if (en > most_e) { most_e = en; pair = {at[i], at[j]}; }
            }
        }
        return pair;
    };
    // Paths joined to `known` ones, the strongest left first, while there is
    // more than noise, and those taken out again that the others make up for.
    const auto grow = [&](std::vector<double> known, bool more_paths) {
        Fit q;
        for (const double d : known) if (!crowded(q.del, d, kNone)) q.del.push_back(d);
        take.assign(np, 1.0);
        solve(q.del, q.r, q.g);
        q.left = power(q.r);
        if (!q.del.empty()) q.left = settle(q.del, q.r, q.g, q.left);
        while (q.terms() < most) {
            const size_t L = q.del.size();
            const double v = q.left / (w * (n - static_cast<double>(q.terms())));
            double b = -1.0, at = d0;
            if (L > 0) {
                // The other paths may lie anywhere a window that stands inside the
                // prefix sees them, further than the pilot grid tells apart: there
                // the grid's uneven ends decide, and a path known already counts
                // before its image one period of the grid away.
                const double far = std::max(half, cp);
                std::vector<float> E; long j0 = 0;
                const size_t J = over(q.r, mid - far, mid + far, true, E, j0);
                for (size_t j = 0; j < J; ++j) {
                    if (!(E[j] > b)) continue;
                    const double d = static_cast<double>(j0 + static_cast<long>(j)) * grid;
                    if (d < mid - far || d > mid + far || crowded(q.del, d, kNone)) continue;
                    b = E[j]; at = d;
                }
                for (const DelayPath& o : prof_.paths) {
                    const double d = o.delay + static_cast<double>(window_delay_), apart = std::fabs(std::fabs(d - at) - alias);
                    if (apart > 0.05 * alias || crowded(q.del, d, kNone)) continue;
                    const double m = energy(q.r, d, 0.0);
                    if (m > b - 3.0 * v * std::sqrt(w)) { b = m; at = d; break; }
                }
                // A path is seen by every pilot. The edge of a filter or a notch
                // stands at one or two, the same from symbol to symbol: no paths
                // make that up but a handful packed closer than the band tells
                // apart, whose places are chance and take the delay with them.
                double alone = -1.0; size_t which = 0;
                for (size_t k = 0; k < np; ++k) {
                    if (take[k] == 0.0) continue;
                    cd rm(0.0, 0.0); double mm = 0.0;
                    for (size_t s = 0; s < W; ++s) {
                        const cd m = h[s * np + k] - q.r[s * np + k];
                        rm += times(q.r[s * np + k], std::conj(m)); mm += std::norm(m);
                    }
                    const double a = mm > 0.0 ? std::norm(rm) / mm : 0.0;
                    if (a > alone) { alone = a; which = k; }
                }
                if (alone > b && alone >= v * chance && alone >= 3e-5 * e) {
                    take[which] = 0.0;
                    Fit m;
                    m.del = q.del; m.apart = q.apart + 1;
                    solve(m.del, m.r, m.g);
                    m.left = settle(m.del, m.r, m.g, power(m.r));
                    if (m.left < q.left) { q = std::move(m); continue; }
                    take[which] = 1.0;
                }
                if (b < v * chance || b < 3e-5 * e || !more_paths) break;
            }
            Fit m;
            m.del = q.del; m.del.push_back(at); m.apart = q.apart;
            for (int pass = 0; pass < 3; ++pass)
                for (size_t l = 0; l < m.del.size(); ++l) {
                    std::vector<double> O = m.del; O.erase(O.begin() + static_cast<std::ptrdiff_t>(l));
                    std::vector<cd> ro, go;
                    solve(O, ro, go);
                    m.del[l] = climb([&](double d) { return crowded(O, d, kNone) ? -1.0 : energy(ro, d, 0.0); }, m.del[l], 0.5 * ds, 4);
                }
            solve(m.del, m.r, m.g);
            m.left = power(m.r);
            if (L > 0) m.left = settle(m.del, m.r, m.g, m.left);
            if (L > 0 && !(m.left < q.left)) break;
            q = std::move(m);
        }
        while (q.del.size() > 1) {
            const double v = q.left / (w * (n - static_cast<double>(q.terms())));
            Fit least;
            for (size_t l = 0; l < q.del.size(); ++l) {
                Fit m;
                m.apart = q.apart;
                m.del = q.del; m.del.erase(m.del.begin() + static_cast<std::ptrdiff_t>(l));
                solve(m.del, m.r, m.g);
                m.left = settle(m.del, m.r, m.g, power(m.r));
                if (least.del.empty() || m.left < least.left) least = std::move(m);
            }
            if (least.left - q.left > v * chance) break;
            q = std::move(least);
        }
        q.take = take;
        return q;
    };
    double var = 0.0;
    size_t apart = 0;
    if (!seen) {
        del.push_back(d0);
        solve(del, r, g);
        left = power(r);
    } else {
        const std::vector<double> all = dataPower();
        const Covered by_tone = coveredCarriers(all);
        const std::vector<char>& covered = by_tone.out;
        // An interferer raises the noise of the pilots near it too. The carriers
        // it leaves are held against the noise of the pilots among them, without
        // what it leaves there: against the mean of all they would seem too
        // quiet, which paths that are none make up for. This is the one over the
        // other, as the set `q` has them.
        const auto quiet = [&](const Fit& q) {
            double clear = 0.0, among = 0.0;
            for (size_t k = 0; k < np; ++k) {
                bool near = q.take[k] == 0.0;
                for (size_t i = 0; i < all.size() && !near; ++i) {
                    const size_t bin = alloc_.data_indices[i];
                    near = covered[i] && std::fabs((bin < p_.fft_size / 2 ? static_cast<double>(bin) : static_cast<double>(bin) - N) - f[k]) <= 1.0;
                }
                if (near) continue;
                for (size_t s = 0; s < W; ++s) clear += std::norm(q.r[s * np + k]) / (aw[k] * aw[k]);
                if (!by_tone.pilot.empty()) clear -= w * by_tone.pilot[k] / std::norm(cd(alloc_.pilot_values[pf_pos_[k]]));
                among += 1.0;
            }
            const double mean = q.left / (w * n);
            return among >= 3.0 && among + static_cast<double>(q.apart) < n && mean > 0.0 ? std::clamp(clear / (w * among * mean), 0.01, 1.0) : 1.0;
        };
        Fit best_fit = grow({}, true);
        if (pr_start_) {
            // Paths can be made up that suit the pilots and nothing between them:
            // images of the true ones on a coarse grid, or two that stand for a
            // notch. The data carriers know better: their power, whatever is sent
            // on them, follows the channel. Each way to read the pilots is held
            // against it.
            const auto noise = [&](const Fit& q) { return std::max(q.left / (w * (n - static_cast<double>(q.terms()))), 1e-9 * e / (w * n)); };
            const double floor = noise(best_fit);
            double usual = 0.0, unit = 0.0;   // a pilot's own amplitude brings its noise to a data cell's units
            for (size_t k = 0; k < np; ++k) unit += std::norm(cd(alloc_.pilot_values[pf_pos_[k]])) / n;
            std::vector<double> heard, leak;
            std::vector<size_t> bins;
            for (size_t i = 0; i < all.size(); ++i) if (!covered[i]) { heard.push_back(all[i]); leak.push_back(by_tone.leak[i]); bins.push_back(alloc_.data_indices[i]); }
            if (2 * heard.size() < all.size()) heard.clear();   // too few to go by
            if (!heard.empty()) {
                std::vector<double> s = heard;
                std::nth_element(s.begin(), s.begin() + static_cast<std::ptrdiff_t>(s.size() / 2), s.end());
                usual = s[s.size() / 2];
            }
            const auto misfit = [&](const Fit& q) {
                const size_t L = q.del.size();
                const double v = noise(q), own = v * unit * quiet(q);
                double c = q.left / floor + chance * static_cast<double>(q.terms());
                std::vector<cd> G(L * L), a(L);
                for (size_t s = 0; s < W; ++s) for (size_t i = 0; i < L; ++i) for (size_t j = 0; j < L; ++j) G[i * L + j] += times(q.g[s * L + i], std::conj(q.g[s * L + j])) / w;
                for (size_t i = 0; i < heard.size(); ++i) {
                    const size_t bin = bins[i];
                    const double f = bin < N / 2 ? static_cast<double>(bin) : static_cast<double>(bin) - static_cast<double>(N);
                    for (size_t l = 0; l < L; ++l) a[l] = std::polar(1.0, -w0 * f * q.del[l]);
                    double h2 = 0.0;
                    for (size_t l = 0; l < L; ++l) for (size_t m = 0; m < L; ++m) h2 += std::real(times(times(G[l * L + m], a[l]), std::conj(a[m])));
                    const double m = std::max(h2 - v * static_cast<double>(L) / n, 0.0) + own + leak[i];
                    c += w * (std::log(m) + std::min(heard[i], 4.0 * usual) / m);   // no more than that of an interferer
                }
                return c;
            };
            double least = misfit(best_fit);
            const auto consider = [&](Fit q) {
                const double c = misfit(q);
                if (c < least) { least = c; best_fit = std::move(q); }
            };
            consider(grow({}, false));
            if (alias < 2.0 * std::max(half, cp)) {
                const std::vector<double> pair = bestPair();
                consider(grow(pair, true));
                consider(grow(pair, false));
            }
        }
        Fit kept;   // the paths known, where others have suited the pilots better
        if (!prof_.paths.empty()) {
            // The paths known, where they are held. One delay alone can match
            // best at a place where no path is: two paths against each other
            // turn the sign over the band, and so does half a period of a grid
            // whose two sides do not line up. Both ways are fitted to the end,
            // and what is left over decides, each path at its price.
            std::vector<DelayPath> by = prof_.paths;
            std::sort(by.begin(), by.end(), [](const DelayPath& x, const DelayPath& y) { return x.power > y.power; });
            std::vector<double> known;
            for (const DelayPath& o : by) if (known.size() < most) known.push_back(o.delay + static_cast<double>(window_delay_));
            Fit held = grow(std::move(known), true);
            const auto each = [&](const Fit& q) { return q.left / (w * (n - static_cast<double>(q.terms()))); };
            const double v = std::min(each(best_fit), each(held));
            if (held.left + v * chance * static_cast<double>(held.terms()) <=
                best_fit.left + v * chance * static_cast<double>(best_fit.terms())) best_fit = std::move(held);
            else kept = std::move(held);
        }
        if (alias < 2.0 * std::max(half, cp) && !best_fit.del.empty() && 2.0 * std::max(half, cp) / ds * n * n <= kOpenPathsWork) {
            // The pilots stand on the same carriers in every symbol: over more
            // paths than they tell apart they are suited by wrong ones as well,
            // and would keep them for good. The data carriers say when that is
            // so. Then the paths known are taken as they are, more of them than
            // the pilots alone could carry, or others are searched for, from a few
            // places in every frame until a set suits both. Wrong sets can come
            // close to that too, and one that is taken may move the window to where
            // the right one is no longer looked for: the search goes on until two
            // tries have ended at the same best set, from the paths held first. An interferer raises
            // the power as no path does: the carriers it covers are left out, and
            // no others are searched for while the lock decodes on those it knows.
            // Until a set suits both or codewords decode, the window stays where it is.
            OpenPaths s;
            const size_t every = std::max<size_t>(1, std::min((all.size() + kOpenPathCarriers - 1) / kOpenPathCarriers, static_cast<size_t>(N / (3.0 * cp))));
            for (size_t i = 0; i < all.size(); i += every) {
                if (covered[i]) continue;
                const size_t bin = alloc_.data_indices[i];
                s.data_f.push_back(bin < p_.fft_size / 2 ? static_cast<double>(bin) : static_cast<double>(bin) - N);
                s.power.push_back(all[i]);
                s.leak.push_back(by_tone.leak[i]);
            }
            s.turn = w0; s.pilot_f = f; s.rows = w; s.chance = chance; s.apart = sep; s.step = ds;
            s.lo = mid - std::max(half, cp); s.hi = mid + std::max(half, cp);
            s.floor = std::max(best_fit.left / (w * (n - static_cast<double>(best_fit.terms()))), 1e-9 * e / (w * n));
            for (size_t k = 0; k < np; ++k) s.unit += (std::norm(cd(alloc_.pilot_values[pf_pos_[k]])) - 1.0) / n;
            s.unit *= quiet(best_fit);
            const auto by = [&](const std::vector<double>& which) {
                s.amp.resize(np);
                for (size_t k = 0; k < np; ++k) s.amp[k] = which[k] * aw[k];
                s.cov.assign(np * np, cd(0.0, 0.0));
                for (size_t q = 0; q < W; ++q)
                    for (size_t k = 0; k < np; ++k) for (size_t m = 0; m < np; ++m) s.cov[k * np + m] += which[k] * which[m] / w * times(h[q * np + k], std::conj(h[q * np + m]));
                s.begin();
            };
            if (2 * s.power.size() * every < all.size()) s.power.clear();   // too few to go by
            const double limit = kOpenPathsOff + 1.0 / w;
            OpenPaths::Set now;
            if (!s.power.empty()) {
                by(best_fit.take);
                now = s.weigh(best_fit.del);
            }
            if (s.power.empty() || now.off <= limit) pr_tries_ = 0;
            else {
                OpenPaths::Set to = now;
                int like = 0;   // sets that came out as good as the best
                const auto consider = [&](OpenPaths::Set q) {
                    s.again(to); s.again(q);
                    if (std::fabs(q.cost - to.cost) < 3.0) ++like;
                    else if (q.cost < to.cost) like = 1;
                    if (q.cost < to.cost) to = std::move(q);
                };
                const auto heldSet = [&] {
                    std::vector<double> known;
                    for (const DelayPath& o : prof_.paths) if (known.size() < s.most() && !crowded(known, o.delay + static_cast<double>(window_delay_), kNone)) known.push_back(o.delay + static_cast<double>(window_delay_));
                    // Those of the pass before are of the time before the first symbol.
                    if (pr_start_) for (const double q : pr_near_) {
                        const double d = q + pr_drift_ * tm + pr_kn_[W - 1];
                        if (known.size() < s.most() && !crowded(known, d, kNone)) known.push_back(d);
                    }
                    OpenPaths::Set q = s.weigh(known);
                    s.settle(q, 2, 0.5 * ds);
                    return q;
                };
                OpenPaths::Set held = heldSet();
                std::vector<double> which = best_fit.take;
                size_t left_out = best_fit.apart;
                if (left_out > 0) {
                    // A pilot may stand apart from a wrong set alone, and with
                    // each that is left out one path less can be told: the paths
                    // held are weighed by all the pilots too.
                    by(std::vector<double>(np, 1.0));
                    OpenPaths::Set whole = heldSet();
                    if (!whole.d.empty() && whole.cost <= held.cost + chance * static_cast<double>(left_out)) {
                        held = std::move(whole);
                        which.assign(np, 1.0);
                        left_out = 0;
                    } else by(which);
                }
                consider(held);
                std::vector<OpenPaths::Set> side;
                for (int i = 0; i < (pr_start_ ? kOpenPathsStartTries : decodes ? 0 : kOpenPathsTries) && (to.off > limit || like < kOpenPathsLike); ++i, ++pr_tries_) {
                    if (i == 0) { if (!held.d.empty()) consider(s.seek(held)); }
                    else if (i <= kOpenPathsBeam && (pr_start_ || pr_tries_ < 2 * kOpenPathsTries)) {   // a lock's rows hardly change: what failed twice fails again
                        if (i == 1) side = s.beam();
                        if (static_cast<size_t>(i) <= side.size()) consider(s.seek(side[static_cast<size_t>(i) - 1]));
                    }
                    else if (pr_start_ && i == kOpenPathsBeam + 1) consider(s.seek(OpenPaths::Set()));
                    else if (pr_start_ && i == kOpenPathsBeam + 2) consider(s.seek(now));
                    else consider(s.seek(s.weigh({s.place(static_cast<size_t>(std::fmod(static_cast<double>(pr_tries_) * 0.618034, 1.0) * static_cast<double>(s.places())))})));
                }
                const bool better = to.off < 0.5 * now.off;
                out.open = (better ? to.off : now.off) > limit && !decodes;
                if (better) {
                    if (!out.open) pr_tries_ = 0;
                    take = best_fit.take = which;
                    best_fit.apart = left_out;
                    best_fit.del = to.d;
                    solve(best_fit.del, best_fit.r, best_fit.g);
                    best_fit.left = power(best_fit.r);
                }
            }
            // A weak path taken for its image one period of the grid away suits the
            // pilots as well, and between them it is too little for the limit
            // above: a filter's pair of echoes 25 dB below the channel leaves an
            // error of -19 dB, more than a dense constellation bears. So every path
            // but the strongest is held against its images, the others fitted anew
            // beside each. What the pilots have left over does not judge here: a
            // filter's delays are no few paths, and the wrong set may well come
            // nearer to it. The data carriers do, where a set suits them in the end:
            // under a burst or another station none does. The strongest stays: the
            // power does not tell its move by a period from that of all the others
            // the other way. The paths known before are held against the new ones
            // the same way.
            if (!s.power.empty() && now.off > limit) by(best_fit.take);   // the search may have left other pilots in
            if (!s.power.empty() && best_fit.del.size() > 1 && best_fit.del.size() <= s.most()) {
                Fit at = best_fit;
                take = at.take;
                double off = s.weigh(at.del).off;
                bool moved = false;
                const double by_chance = kImageGain / (w * static_cast<double>(s.power.size()));
                if (!kept.del.empty()) {
                    const bool others = kept.take != take;   // each set with the pilots it was fitted to
                    if (others) by(kept.take);
                    const double o = s.weigh(kept.del).off;
                    if (o < off - by_chance) {
                        at = std::move(kept);
                        take = at.take;
                        off = o; moved = true;
                    } else if (others) by(take);
                }
                for (size_t pass = 0; std::isfinite(off) && pass < best_fit.del.size(); ++pass) {
                    const size_t L = at.del.size();
                    std::vector<double> loud(L, 0.0);
                    for (size_t q = 0; q < W * L; ++q) loud[q % L] += std::norm(at.g[q]);
                    const size_t loudest = static_cast<size_t>(std::max_element(loud.begin(), loud.end()) - loud.begin());
                    Fit to;
                    double least = off - by_chance;
                    for (size_t l = 0; l < L; ++l) {
                        if (l == loudest) continue;
                        for (const double by_one : {-alias, alias})
                            for (double d = at.del[l] + by_one; d >= s.lo && d <= s.hi; d += by_one) {
                                if (crowded(at.del, d, l)) continue;
                                Fit q;
                                q.take = at.take; q.apart = at.apart;
                                q.del = at.del; q.del[l] = d;
                                if (!(s.weigh(q.del).off < off)) continue;   // no better as it is: not worth a fit
                                solve(q.del, q.r, q.g);
                                q.left = settle(q.del, q.r, q.g, power(q.r));
                                const double o = s.weigh(q.del).off;
                                if (o < least) { least = o; to = std::move(q); }
                            }
                    }
                    if (to.del.empty()) break;
                    at = std::move(to);
                    off = least;
                    moved = true;
                }
                if (moved && off <= limit) {
                    best_fit = std::move(at);
                    out.open = false;
                    pr_tries_ = 0;
                }
            }
        }
        del = std::move(best_fit.del); r = std::move(best_fit.r); g = std::move(best_fit.g); left = best_fit.left;
        take = std::move(best_fit.take); apart = best_fit.apart;
    }
    const size_t L = del.size();
    const double fitted = n - static_cast<double>(apart);   // pilots
    var = left / (w * (fitted - static_cast<double>(L)));
    if (L > 0 && seen) {
        // The drift again, with all the paths: the one that leaves the least.
        double tc = 0.0; for (size_t s = 0; s < W; ++s) tc += pr_time_[s] / w;
        const std::vector<cd> h0 = h;
        const auto turned = [&](double v) {
            for (size_t s = 0; s < W; ++s) { ramp(v * (pr_time_[s] - tc), t.data(), false); for (size_t k = 0; k < np; ++k) h[s * np + k] = times(h0[s * np + k], t[k]); }
        };
        std::vector<cd> r2, g2;
        const double more = climb([&](double v) { turned(v); solve(del, r2, g2); return -power(r2); }, 0.0, 0.25 * dstep, 5);
        const double fv = spread();
        // How sharply the fit tells one drift from another: the gains are free
        // from symbol to symbol, and several paths can make up for a wrong one.
        const auto cost = [&](double v) { turned(v); solve(del, r2, g2); return power(r2); };
        const double arm2 = 0.25 * dstep, sharp = (cost(more + arm2) - 2.0 * cost(more) + cost(more - arm2)) / (arm2 * arm2);
        const double sr = std::max(12.0 * var / (2.0 * w0 * w0 * std::max(e / n - var * w, 0.1 * var) * fv) / std::max(len * len, 1.0),
                                   sharp > 0.0 ? var / sharp : 1e6 * pr_rvar_);
        pr_rvar_ += 1e-12 * static_cast<double>(p_.symbolLength() * p_.symbolLength());
        const double k = pr_rvar_ / (pr_rvar_ + sr);
        const double move = std::clamp(pr_drift_ + k * more, -dmax, dmax) - pr_drift_;
        pr_rvar_ *= 1.0 - k;
        turned(move); solve(del, r, g);
        pr_drift_ += move;
        for (double& d : del) d += move * (tm - tc);
        left = power(r); var = left / (w * (fitted - static_cast<double>(L)));
    }
    if (apart > 0) {   // what the paths leave at the pilots they were not fitted to
        for (size_t k = 0; k < np; ++k) if (take[k] == 0.0) for (size_t s = 0; s < W; ++s) r[s * np + k] = h[s * np + k];
        for (size_t l = 0; l < L; ++l) {
            ramp(del[l], t.data(), true);
            for (size_t k = 0; k < np; ++k) if (take[k] == 0.0) for (size_t s = 0; s < W; ++s) r[s * np + k] -= times(g[s * L + l], std::conj(t[k]));
        }
    }
    // Gains are free, delays common: what the paths leave is noise. A pilot's
    // own amplitude brings it to a data cell's units.
    double x2 = 0.0; for (size_t k = 0; k < np; ++k) x2 += std::norm(cd(alloc_.pilot_values[pf_pos_[k]])) / n;
    // A filter's shape at a band edge is no sum of paths, and what the paths
    // leave of it is the same at a pilot symbol after symbol. Noise is not:
    // the figure read is what is left once that fixed part is taken out.
    double moving = var;
    if (L > 0 && seen) {
        double sum = 0.0;
        for (size_t k = 0; k < np; ++k) {
            cd rm(0.0, 0.0); double mm = 0.0, rr = 0.0;
            for (size_t s = 0; s < W; ++s) {
                const cd m = h[s * np + k] - r[s * np + k];
                rm += times(r[s * np + k], std::conj(m)); mm += std::norm(m); rr += std::norm(r[s * np + k]);
            }
            sum += mm > 0.0 ? std::max(rr - std::norm(rm) / mm, 0.0) : rr;
        }
        moving = std::min(var, sum / ((w - 1.0) * (n - static_cast<double>(L))));
    }
    out.noise = var * x2;
    // Part of it may stand still: a notch beside 0 Hz, the edge of a filter, a
    // path not found. Such a misfit is the same from symbol to symbol, and a
    // Wiener filter told it is noise would smooth over a channel it can read.
    // As in measureDelayProfile() it goes to the pilots it stands on and to the
    // floor of the profile, and only what changes counts as noise.
    std::vector<double> still(np, 0.0);
    double fine = out.noise;
    {
        size_t two = 0;
        for (size_t s = 0; s + 1 < W; ++s) {
            if (pr_time_[s + 1] - pr_time_[s] > 1.5) continue;
            ++two;
            for (size_t k = 0; k < np; ++k) still[k] += std::real(std::conj(r[s * np + k]) * r[(s + 1) * np + k]);
        }
        double sum = 0.0;
        for (double& m : still) {
            m = two ? m / static_cast<double>(two) : 0.0;
            if (!(two >= 8 && m > 4.0 * (left / (w * n)) / std::sqrt(2.0 * static_cast<double>(two)))) m = 0.0;
            sum += take[static_cast<size_t>(&m - still.data())] * m;
        }
        if (sum > 0.0) fine = std::max(left / w - sum, 0.02 * left / w) / (fitted - static_cast<double>(L)) * x2;
    }
    out.signal = std::max(e / (w * n) - var, 1e-3 * var);
    out.drift = pr_drift_;
    out.paths = L;
    pr_signal_ = pr_signal_ > 0.0 ? pr_signal_ + 0.25 * (out.signal - pr_signal_) : out.signal;
    // Offset: the turn of the paths' gains from one symbol to the next.
    cd turn(0.0, 0.0); double p1 = 0.0, times_sum = 0.0; size_t pairs = 0;
    for (size_t s = std::min(W, pr_kept_); s + 1 < W; ++s) {   // before them another correction was in force
        if (pr_time_[s + 1] - pr_time_[s] > 1.5) continue;
        for (size_t k = 0; k < np; ++k) {
            const cd a = h[s * np + k] - r[s * np + k], b = h[(s + 1) * np + k] - r[(s + 1) * np + k];
            turn += std::conj(a) * b; p1 += 0.5 * (std::norm(a) + std::norm(b));
        }
        ++pairs; times_sum += 0.5 * (pr_time_[s] + pr_time_[s + 1]);
    }
    const double T = static_cast<double>(p_.symbolLength()) / static_cast<double>(p_.sample_rate);
    if (seen && pairs > 0 && p1 > 0.0) {
        out.offset_hz = std::arg(turn) / (2.0 * M_PI * T);
        out.offset_pairs = pairs;
        out.offset_age = pr_t_ - times_sum / static_cast<double>(pairs);
        // Neighboring pairs share a symbol, so the noise sum telescopes. What a
        // moving channel turns does not: it goes one way for as long as the
        // channel holds together, which the coherence of the pairs tells. It is
        // held against the power of both symbols of each pair: against that of
        // the first alone, the noise of the frame's first and last symbols would
        // pass for a turning channel, and an offset too small to be told from
        // that would stay in the lock for good.
        const double coh = std::abs(turn) / p1;
        const double sn2 = static_cast<double>(L) * var / std::max(p1 / static_cast<double>(pairs), 1e-30);
        const double lost = 1.0 - coh - sn2, err = sn2 * std::sqrt(1.5 / static_cast<double>(pairs));
        pr_fade_ = pr_fade_err_ < 0.0 ? lost : pr_fade_ + 0.25 * (lost - pr_fade_);
        pr_fade_err_ = pr_fade_err_ < 0.0 ? err : std::hypot(0.75 * pr_fade_err_, 0.25 * err);
        const double noise_turn = 1.5 * std::sqrt(sn2) / static_cast<double>(pairs) / (2.0 * M_PI * T);
        out.offset_sigma = std::hypot(noise_turn, fadeTurnHz(pairs));
    }
    // Noise over about 600 degrees of freedom.
    const double dof = w * (fitted - static_cast<double>(L));
    const double a = std::min(1.0, dof / std::min(600.0, pr_noise_w_ + dof));
    pr_noise_ = pr_noise_w_ > 0.0 ? (1.0 - a) * pr_noise_ + a * out.noise : out.noise;
    pr_fine_  = pr_noise_w_ > 0.0 ? (1.0 - a) * pr_fine_ + a * fine : fine;
    pr_read_ = pr_noise_w_ > 0.0 && pr_read_ > 0.0 ? (1.0 - a) * pr_read_ + a * moving * x2 : moving * x2;
    pr_noise_w_ += dof;
    noise_var_ = static_cast<float>(std::max(pr_fine_, 1e-9 * out.signal));
    noise_bin_mean_ = noise_var_;
    if (!cn_on_ || !cn_.have()) for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j) noise_bin_[run.first_bin + j] = noise_var_;
    snr_db_ = static_cast<float>(10.0 * std::log10(out.signal / std::max(pr_read_, 1e-9 * out.signal)));
    // Samples beyond the range of a float leave no noise to speak of.
    if (const double share = static_cast<double>(noise_var_) / out.signal; std::isfinite(share)) prof_noise_ = share;
    prof_var_ = static_cast<double>(noise_var_);
    if (L > 0 && !seen) window_delay_ = static_cast<float>(d0);
    else if (L > 0) {
        std::vector<double> pw(L, 0.0); double all = 0.0; size_t ref = 0;
        for (size_t l = 0; l < L; ++l) {
            for (size_t s = 0; s < W; ++s) pw[l] += std::norm(g[s * L + l]) / w;
            pw[l] = std::max(pw[l] - var / n, 0.05 * pw[l]); all += pw[l];
        }
        double top = 0.0; for (double v : pw) top = std::max(top, v);
        double near = 1e9;
        for (size_t l = 0; l < L; ++l)
            if (pw[l] > 0.1 * top && std::fabs(del[l] - static_cast<double>(window_delay_)) < near) { near = std::fabs(del[l] - static_cast<double>(window_delay_)); ref = l; }
        const double moved = del[ref] - static_cast<double>(window_delay_);
        window_delay_ = static_cast<float>(del[ref]);
        prof_.paths.clear(); prof_.strays.clear();
        for (size_t l = 0; l < L; ++l) prof_.paths.push_back({del[l] - del[ref], pw[l] / all});
        prof_.path_half = kPathHalfWidth;
        std::vector<double> rest(np);
        for (size_t k = 0; k < np; ++k) { still[k] /= aw[k] * aw[k]; rest[k] = still[k] + var / (aw[k] * aw[k]); }
        std::nth_element(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(np / 2), rest.end());
        const double lone = kStrayFactor * rest[np / 2];
        double even = 0.0; size_t among = 0;
        for (size_t k = 0; k < np; ++k) {
            if (still[k] > lone) prof_.strays.push_back({static_cast<int>(pf_freq_[k]), still[k] / out.signal});
            else { even += still[k]; ++among; }
        }
        prof_.floor_power = std::max(kFloorShare, among ? even / static_cast<double>(among) / out.signal : 0.0);
        applyDelayProfile();
        if (mmse_) {
            mmse_->moveReference(moved);
            mmse_->setCommonDelay(window_delay_);
            // The edge of a filter bends the channel over every pilot from some
            // place to the band's end: those are as good as any, and counted as
            // noisy they would leave the carriers beside them to be made up from
            // the paths. A notch stands at one pilot and says nothing about the
            // carriers beside it.
            std::vector<uint8_t> edge(np, 0);
            for (size_t k = np; k-- > np / 2 && still[k] > lone;) edge[k] = 1;
            for (size_t k = 0; k < np / 2 && still[k] > lone; ++k) edge[k] = 1;
            DelayProfile told = prof_;
            told.strays.erase(std::remove_if(told.strays.begin(), told.strays.end(), [&](const StrayCarrier& q) {
                for (size_t k = 0; k < np; ++k) if (edge[k] && static_cast<int>(pf_freq_[k]) == q.freq) return true;
                return false; }), told.strays.end());
            mmse_->setDelayProfile(told, prof_noise_);
            if (cn_on_ && cn_w_.size() == np) {
                // The noise of a pilot is that of the cells beside it, and they
                // hold the error of the channel estimate: a pilot counted as
                // noisy for that would make the estimate worse, and the cells
                // noisier. So it is no more than what the pilot itself scatters,
                // with room for the chance in so few symbols.
                std::vector<double> own(np), level(np);
                for (size_t k = 0; k < np; ++k) {
                    double m = 0.0;
                    for (size_t s = 0; s < W; ++s) m += std::norm(r[s * np + k]);
                    own[k] = std::max(m / (static_cast<double>(W) * aw[k] * aw[k]) - still[k], 0.0);
                    level[k] = own[k] * static_cast<double>(cn_wp_[pf_pos_[k]]);
                }
                pr_own_.resize(np);
                for (size_t k = 0; k < np; ++k) pr_own_[k] = own[k] * std::norm(cd(alloc_.pilot_values[pf_pos_[k]]));
                std::nth_element(level.begin(), level.begin() + static_cast<std::ptrdiff_t>(np / 2), level.end());
                const double usual = std::max(level[np / 2], 1e-30);
                std::vector<float> rel(np);
                for (size_t k = 0; k < np; ++k) {
                    const bool notch = still[k] > lone && !edge[k];
                    double q = 1.0 / std::max(notch ? cn_w_[k] : static_cast<double>(cn_wp_[pf_pos_[k]]), 1e-6);
                    if (!notch) q *= std::clamp(1.5 * own[k] / usual * static_cast<double>(cn_wp_[pf_pos_[k]]), 0.1, 1.0);
                    rel[k] = static_cast<float>(std::pow(10.0, 0.1 * std::round(10.0 * std::log10(q))));
                }
                mmse_->setPilotNoise(std::move(rel));
            }
            mmse_->rebuildWeights();
        }
    }
    if (ahead > 0.0 || step_ahead != 0.0) {
        window_delay_ += static_cast<float>(pr_drift_ * ahead + step_ahead);
        if (L > 0 && seen && mmse_) mmse_->setCommonDelay(window_delay_);
    }
    pr_pow_.assign(np, 0.0);
    for (size_t s = 0; s < W; ++s) for (size_t k = 0; k < np; ++k) pr_pow_[k] += std::norm(pr_h_[s * np + k]) / w;
    // The next estimate wants its own frame and what makes up `want` symbols.
    const size_t fresh = W - std::min(W, pr_kept_), keep = want > fresh ? std::min(W, want - fresh) : 0;
    dropFirstPilotRows(W - keep);
    pr_kept_ = pr_rows_;
    if (seen) {   // a frame lost in a fade says nothing about the paths
        if (pr_open_ && !out.open && sro_) sro_->restartRate();   // the step to the right paths is none of the clock's
        pr_open_ = out.open;
    }
    out.ok = true;
    return out;
}

std::vector<double> OFDMDemodulator::dataPower() const {
    const size_t nd = alloc_.dataCount();
    std::vector<double> p(nd, 0.0);
    if (pr_rows_ == 0 || pr_pw_.size() != pr_rows_ * nd) return {};
    for (size_t s = 0; s < pr_rows_; ++s) for (size_t i = 0; i < nd; ++i) p[i] += static_cast<double>(pr_pw_[s * nd + i]);
    for (double& x : p) x /= static_cast<double>(pr_rows_);
    return p;
}

OFDMDemodulator::Covered OFDMDemodulator::coveredCarriers(const std::vector<double>& power) const {
    const size_t nd = alloc_.dataCount(), np = pf_pos_.size();
    Covered c;
    c.out.assign(nd, 0); c.leak.assign(nd, 0.0); c.pilot.assign(np, 0.0);
    if (!cn_on_) return c;
    if (cn_.have()) {
        std::vector<float> v(nd);
        for (size_t i = 0; i < nd; ++i) v[i] = noise_bin_[alloc_.data_indices[i]];
        std::vector<float> sorted = v;
        const auto middle = sorted.begin() + static_cast<std::ptrdiff_t>(nd / 2);
        std::nth_element(sorted.begin(), middle, sorted.end());
        for (size_t i = 0; i < nd; ++i) c.out[i] = v[i] > 4.f * *middle;
    }
    const double N = static_cast<double>(p_.fft_size), pi = 3.141592653589793;
    std::vector<double> place(nd);
    for (size_t i = 0; i < nd; ++i) place[i] = alloc_.data_indices[i] < p_.fft_size / 2 ? static_cast<double>(alloc_.data_indices[i]) : static_cast<double>(alloc_.data_indices[i]) - N;
    if (power.size() == nd && nd > 0) {
        std::vector<double> sorted = power;
        const auto middle = sorted.begin() + static_cast<std::ptrdiff_t>(nd / 2);
        std::nth_element(sorted.begin(), middle, sorted.end());
        const double usual = std::max(*middle, 1e-300);
        // A steady tone shows in the power, over ten times the median. It leaves
        // the same share on a carrier in every symbol, falling with the square
        // of the distance, so its place and size are told by the carriers next
        // to it. What it leaves on the others is noise that is known, and only
        // those it leaves twice the median on or more are covered. On a plan of
        // few carriers hardly one would be left otherwise.
        const auto share = [&](double x) { const double s = N / pi * std::sin(pi * x / N); return 1.0 / std::max(s * s, 1e-6); };
        std::vector<double> tones;
        const auto loudest = [&] {
            size_t at = 0;
            for (size_t i = 1; i < nd; ++i) if (power[i] * (usual + c.leak[at]) > power[at] * (usual + c.leak[i])) at = i;
            return at;
        };
        for (int t = 0; t < kTonesFitted; ++t) {
            const size_t at = loudest();
            if (!(power[at] > 10.0 * (usual + c.leak[at]))) break;
            if (std::any_of(tones.begin(), tones.end(), [&](double x) { return std::fabs(x - place[at]) < 2.0; })) break;
            double best = std::numeric_limits<double>::infinity(), where = 0.0, size = 0.0;
            for (double x = place[at] - 1.5; x <= place[at] + 1.5; x += 0.01) {
                double up = 0.0, down = 0.0, cost = 0.0;
                for (size_t i = 0; i < nd; ++i) {
                    if (std::fabs(place[i] - place[at]) > 8.0) continue;
                    const double g = share(place[i] - x) / std::max(power[i], 0.1 * usual);
                    up += (power[i] - usual - c.leak[i]) * g / std::max(power[i], 0.1 * usual); down += g * g;
                }
                const double a = up / down;
                if (!(a > 0.0)) continue;
                for (size_t i = 0; i < nd; ++i) {
                    if (std::fabs(place[i] - place[at]) > 8.0) continue;
                    const double m = usual + c.leak[i] + a * share(place[i] - x);
                    cost += std::log(m) + power[i] / m;
                }
                if (cost < best) { best = cost; where = x; size = a; }
            }
            if (!(size > 0.0)) break;
            tones.push_back(where);
            for (size_t i = 0; i < nd; ++i) c.leak[i] += size * share(place[i] - where);
            for (size_t k = 0; k < np; ++k) c.pilot[k] += size * share(static_cast<double>(pf_freq_[k]) - where);
        }
        // What is loud and no steady tone may leak as far as one half a carrier
        // off does: 1 / (2 d)^2 of the power on the carrier next to it arrives d
        // carriers away. Covered are those that may get a tenth of the median.
        const std::vector<double> known = c.leak;
        for (size_t i = 0; i < nd; ++i) {
            if (known[i] > 2.0 * usual) c.out[i] = 1;
            if (!(power[i] > 10.0 * (usual + known[i]))) continue;
            const double reach = 0.5 * std::sqrt(10.0 * power[i] / usual);
            for (size_t j = 0; j < nd; ++j) if (std::fabs(place[j] - place[i]) <= reach) c.out[j] = 1;
        }
        // At a start the pilots tell it too (weighStartPilots): what lies beside
        // one that counts for little is covered, unless a tone found explains it.
        if (cn_.have() || cn_w_.size() != np || np < 2) return c;
        const double most = *std::max_element(cn_w_.begin(), cn_w_.end());
        const auto hidden = [&](size_t k) { return cn_w_[k] < 0.5 * most && c.pilot[k] < usual; };
        for (size_t i = 0; i < nd; ++i) {
            size_t k = 0;   // the first pilot above it
            while (k < np && static_cast<double>(pf_freq_[k]) < place[i]) ++k;
            if ((k < np && hidden(k)) || (k > 0 && hidden(k - 1))) c.out[i] = 1;
        }
    }
    return c;
}

void OFDMDemodulator::beginPilotStart(std::vector<double> near) {
    reset();
    pr_near_ = std::move(near);
    pr_tries_ = 0;
    setPilotTracking(true);
    setCellNoise(true);
}

bool OFDMDemodulator::pilotStartSymbol(const ComplexBuf& samples) {
    if (samples.size() < p_.symbolLength()) return false;
    takePilotSigns();
    stripAndDerotate(samples);
    fft_->forward(fft_in_, fft_out_);
    last_pilot_values_.resize(alloc_.pilotCount());
    for (size_t i = 0; i < alloc_.pilotCount(); ++i) last_pilot_values_[i] = fft_out_[alloc_.pilot_indices[i]];
    keepPilotRow(true);
    return true;
}

// Beside a narrow interferer, before the cells have told the noise of any
// carrier: the pilots it stands on, or whose neighbors it leaks into, are far
// louder than the others and would be taken for the signal. Below ten times the
// median no pilot is touched: that far go the peaks of a channel of several paths.
void OFDMDemodulator::weighStartPilots() {
    const size_t np = pf_pos_.size();
    if (np < 4 || pr_h_.size() < np) return;
    std::vector<double> p(np, 0.0);
    for (size_t i = 0; i < pr_h_.size(); ++i) p[i % np] += std::norm(pr_h_[i]);
    std::vector<double> sorted = p;
    const auto middle = sorted.begin() + static_cast<std::ptrdiff_t>(np / 2);
    std::nth_element(sorted.begin(), middle, sorted.end());
    if (!(*middle > 0.0) || !std::isfinite(*middle) || *std::max_element(p.begin(), p.end()) < 10.0 * *middle) return;
    double sum = 0.0;
    cn_w_.resize(np);
    for (size_t k = 0; k < np; ++k) {
        cn_w_[k] = 1.0 / (1.0 + std::max(p[k] / *middle - 2.0, 0.0));
        sum += cn_w_[k];
    }
    cn_wp_.assign(alloc_.pilotCount(), 1.f);
    for (size_t k = 0; k < np; ++k) {
        cn_w_[k] *= static_cast<double>(np) / sum;
        cn_wp_[pf_pos_[k]] = static_cast<float>(cn_w_[k]);
    }
}

OFDMDemodulator::PilotRefresh OFDMDemodulator::endPilotStart() {
    using cd = std::complex<double>;
    const std::vector<cd> h = pr_h_;
    const std::vector<double> time = pr_time_, known = pr_kn_;
    weighStartPilots();
    pr_start_ = true;
    PilotRefresh out = refreshFromPilots();
    pr_start_ = false;
    if (!out.ok || prof_.paths.empty()) { out.ok = false; return out; }
    const size_t W = time.size(), np = pf_pos_.size(), N = p_.fft_size, L = prof_.paths.size();
    const double w0 = 2.0 * M_PI / static_cast<double>(N), n = static_cast<double>(np);
    double x2 = 0.0; for (size_t k = 0; k < np; ++k) x2 += std::norm(cd(alloc_.pilot_values[pf_pos_[k]])) / n;
    const double v = std::max(out.noise / x2, 1e-9 * out.signal);   // of one pilot over its reference
    // The refresh gives the delay at the last symbol; the frames begin before
    // the first.
    const double d0 = static_cast<double>(window_delay_) - pr_drift_ * time[W - 1] - known[W - 1];
    const double turn = 2.0 * M_PI * out.offset_hz * static_cast<double>(p_.symbolLength()) / static_cast<double>(p_.sample_rate);

    // Every symbol by the paths, all brought to the first one's delay and phase.
    std::vector<cd> A(L * np), M(L * 2 * L), row(W * np), fit(W * np), inv(L * L);
    for (size_t l = 0; l < L; ++l)
        for (size_t k = 0; k < np; ++k) A[l * np + k] = std::polar(1.0, w0 * static_cast<double>(pf_freq_[k]) * (d0 + prof_.paths[l].delay));
    for (size_t i = 0; i < L; ++i) {
        for (size_t j = 0; j < L; ++j) for (size_t k = 0; k < np; ++k) M[i * 2 * L + j] += A[i * np + k] * std::conj(A[j * np + k]);
        M[i * 2 * L + i] += 1e-6 * n; M[i * 2 * L + L + i] = 1.0;
    }
    for (size_t i = 0; i < L; ++i) {   // positive definite: no pivoting
        const cd d = M[i * 2 * L + i];
        for (size_t j = 0; j < 2 * L; ++j) M[i * 2 * L + j] /= d;
        for (size_t m = 0; m < L; ++m) { if (m == i) continue; const cd q = M[m * 2 * L + i]; for (size_t j = 0; j < 2 * L; ++j) M[m * 2 * L + j] -= q * M[i * 2 * L + j]; }
    }
    for (size_t i = 0; i < L; ++i) for (size_t j = 0; j < L; ++j) inv[i * L + j] = M[i * 2 * L + L + j];
    const auto gains = [&](const cd* q) {
        std::vector<cd> y(L), g(L);
        for (size_t l = 0; l < L; ++l) for (size_t k = 0; k < np; ++k) y[l] += q[k] * A[l * np + k];
        for (size_t l = 0; l < L; ++l) for (size_t m = 0; m < L; ++m) g[l] += inv[l * L + m] * y[m];
        return g;
    };
    double power = 0.0;
    for (size_t s = 0; s < W; ++s) {
        for (size_t k = 0; k < np; ++k)
            row[s * np + k] = h[s * np + k] * std::polar(1.0, w0 * static_cast<double>(pf_freq_[k]) * (pr_drift_ * time[s] + known[s]) - turn * time[s]);
        const std::vector<cd> g = gains(&row[s * np]);
        for (size_t l = 0; l < L; ++l) for (size_t k = 0; k < np; ++k) fit[s * np + k] += g[l] * std::conj(A[l * np + k]);
        for (size_t k = 0; k < np; ++k) power += std::norm(fit[s * np + k]);
    }
    const double each = static_cast<double>(L) * v / n;   // noise left on the estimate of one symbol, by the paths
    const double sig = std::max(power / (static_cast<double>(W) * n) - each, 0.1 * each);

    // The channel is the mean over as many of the first symbols as it holds
    // still for: more of them take noise out, and bring in what it has moved.
    // How far it moves in m symbols, over what noise makes of that reading:
    const auto moved = [&](size_t m) {
        if (m == 0 || m >= W) return 0.0;
        cd c(0.0, 0.0);
        for (size_t s = 0; s + m < W; ++s) for (size_t k = 0; k < np; ++k) c += std::conj(fit[s * np + k]) * fit[(s + m) * np + k];
        const double pairs = static_cast<double>(W - m), held = std::abs(c) / (pairs * n) / sig;
        const double chance = std::sqrt((each * each + 2.0 * each * sig) / static_cast<double>(L) / pairs) / sig;
        return std::max(0.0, 1.0 - held - 2.0 * chance);
    };
    size_t take = std::min<size_t>(W, 4);
    double least = std::numeric_limits<double>::infinity();
    for (size_t m = take; m <= W; m += std::max<size_t>(1, m / 4)) {
        const double e = each / static_cast<double>(m) + 2.0 * sig * moved(m / 2);
        if (e < least) { least = e; take = m; }
    }
    std::vector<cd> mean(np);
    for (size_t s = 0; s < take; ++s) for (size_t k = 0; k < np; ++k) mean[k] += row[s * np + k] / static_cast<double>(take);
    const std::vector<cd> g = gains(mean.data());
    std::fill(ch_est_.begin(), ch_est_.end(), ComplexSample(0.f, 0.f));
    const auto put = [&](size_t bin) {
        const double f = bin < N / 2 ? static_cast<double>(bin) : static_cast<double>(bin) - static_cast<double>(N);
        cd c(0.0, 0.0);
        for (size_t l = 0; l < L; ++l) c += g[l] * std::polar(1.0, -w0 * f * (d0 + prof_.paths[l].delay));
        ch_est_[bin] = ComplexSample(c);
    };
    for (size_t bin : alloc_.data_indices) put(bin);
    for (size_t bin : alloc_.pilot_indices) put(bin);
    // A pilot no path explains is its own best estimate.
    for (const StrayCarrier& q : prof_.strays)
        for (size_t k = 0; k < np; ++k) if (static_cast<int>(pf_freq_[k]) == q.freq) ch_est_[alloc_.pilot_indices[pf_pos_[k]]] = ComplexSample(mean[k]);
    for (size_t i = 0; i < N; ++i) ch_mag_[i] = std::abs(ch_est_[i]);

    // The symbols are read once more as their frames are demodulated: time,
    // window, and the certainty of what they said start over.
    window_delay_ = static_cast<float>(d0);
    pr_rows_ = pr_kept_ = 0; pr_t_ = 0.0;
    pr_h_.clear(); pr_time_.clear(); pr_sh_.clear(); pr_kn_.clear();
    pr_known_.clear(); pr_known_i_ = 0; pr_known_now_ = pr_known_step_ = 0.0;
    pr_rvar_ *= 2.0; pr_noise_w_ *= 0.5;
    sym_index_ = 0;
    rx_sample_pos_ = 0;
    if (pilot_ls_prev_.size() != alloc_.pilotCount()) pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));
    for (size_t i = 0; i < alloc_.pilotCount(); ++i) pilot_ls_prev_[i] = ch_est_[alloc_.pilot_indices[i]];
    anchorWindow();
    cubic_interp_ = pilot_interp_mode_ == PilotInterpolation::Auto ? chooseInterpolator(window_delay_) : pilot_interp_mode_ == PilotInterpolation::Cubic;
    if (sro_) sro_->setWindowOffset(windowOffsetSamples(), N);
    seedPersistent();
    if (mmse_) {
        mmse_->setCommonDelay(window_delay_);
        wiener_active_ = true;
        if (mmse_->hasCloseRuns() && mmse_->delayProfileActive()) {
            // Whether the two sides of 0 Hz are one channel, as after a preamble
            // (processPreamble()), told here by the pilots themselves: each form
            // rebuilds them, and those where the two differ are compared with
            // what was read. Their own noise is no reason to part the sides.
            ComplexBuf read = ch_est_, with, without;
            for (size_t k = 0; k < np; ++k) read[alloc_.pilot_indices[pf_pos_[k]]] = ComplexSample(mean[k]);
            mmse_->seed(read, noise_var_, snr_db_);
            mmse_->joinRuns(true);
            mmse_->interpolatePilots(with);
            mmse_->joinRuns(false);
            mmse_->interpolatePilots(without);
            double e1 = 0.0, e0 = 0.0, chance = 0.0;
            bool notch = false;
            for (size_t k = 0; k < np; ++k) {
                const size_t bin = alloc_.pilot_indices[pf_pos_[k]];
                if (with[bin] == without[bin]) continue;
                // One that no path explains, so near 0 Hz, stands in a notch.
                notch |= std::any_of(prof_.strays.begin(), prof_.strays.end(), [&](const StrayCarrier& q) { return q.freq == static_cast<int>(pf_freq_[k]); });
                e1 += static_cast<double>(std::norm(with[bin] - read[bin]));
                e0 += static_cast<double>(std::norm(without[bin] - read[bin]));
                chance += v / static_cast<double>(take);
            }
            mmse_->joinRuns(!notch && e1 <= kJoinMisfit * e0 + 2.0 * chance);
        }
        mmse_->seed(ch_est_, noise_var_, snr_db_);
    }
    // What poolFrame() begins with: noise as of this many whole symbols.
    pre_h_ = ch_est_;
    const double cells = n * each / std::max(least, 1e-30);
    pre_k_ = static_cast<size_t>(std::clamp(std::floor(cells / static_cast<double>(alloc_.dataCount() + alloc_.pilotCount())), 1.0, 8.0));
    pre_shift_ = 0; pre_age_ = 0; pool_blocked_ = false; pool_drift_ = 0.0;
    return out;
}
