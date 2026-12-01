/**
 * @file routing.cpp
 * @brief Routing layer: see include/routing.hpp for the contracts.
 *
 * Notes on how the contracts are met:
 *   - Every sample that has to be bit exact (capture to rxReal at 0 dB, the
 *     pass-through FIFO, softwareLoopback) is moved with memcpy, so signaling
 *     NaN payloads, -0.0 and subnormals are never touched by the FPU.
 *   - The receive gain is the float 10^(capture_gain_db/20), computed in
 *     double and rounded once; rxReal(c)[k] = capture[k] * gain, one float
 *     multiply. At exactly 0 dB the gain is 1 and the samples are copied.
 *   - A pass-through channel is filled by copying out of its FIFO; carriers
 *     are then added with float addition in call order.
 *   - I/Q receive per pair: capture gain, seeded second-order DC tracker in
 *     double precision, then IQBalance. A cutoff of 0 Hz or less leaves the
 *     tracker out.
 */
#include "routing.hpp"

#include "iq_balance.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace gw {

namespace {

std::string fmt(const char* f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

inline void copyFloat(float* dst, const float* src) {
    std::memcpy(dst, src, sizeof(float));
}

/// Channels an I/Q route occupies: {i, q}; a real route: {ch}.
struct Halves {
    uint16_t a;
    uint16_t b;
    bool     iq;
};
inline Halves halves(const ChannelRoute& r) {
    return {r.ch, r.ch_q, r.kind == RouteKind::IQ};
}
inline bool sameRoute(const ChannelRoute& x, const ChannelRoute& y) {
    if (x.kind != y.kind || x.ch != y.ch) return false;
    return x.kind == RouteKind::Real || x.ch_q == y.ch_q;
}

} // anonymous

// ---------------------------------------------------------------------------
// Route text
// ---------------------------------------------------------------------------

std::string formatRoute(const ChannelRoute& r) {
    if (r.kind == RouteKind::IQ)
        return fmt("iq(%u,%u)", static_cast<unsigned>(r.ch),
                   static_cast<unsigned>(r.ch_q));
    return fmt("real(%u)", static_cast<unsigned>(r.ch));
}

namespace {

/// Parse a canonical decimal channel number at s[pos...]: one or two digits,
/// no sign, no leading zero (except "0"), below kMaxChannels. Advances pos.
bool parseChannel(const std::string& s, size_t& pos, uint16_t& out) {
    size_t p = pos;
    unsigned v = 0;
    size_t digits = 0;
    while (p < s.size() && s[p] >= '0' && s[p] <= '9') {
        v = v * 10u + static_cast<unsigned>(s[p] - '0');
        ++digits;
        ++p;
        if (digits > 2) return false;
    }
    if (digits == 0) return false;
    if (digits > 1 && s[pos] == '0') return false;
    if (v >= routing::kMaxChannels) return false;
    out = static_cast<uint16_t>(v);
    pos = p;
    return true;
}

} // anonymous

bool parseRoute(const std::string& text, ChannelRoute& out, std::string& why) {
    ChannelRoute r;
    size_t pos = 0;
    bool ok = false;
    if (text.compare(0, 5, "real(") == 0) {
        pos = 5;
        r.kind = RouteKind::Real;
        ok = parseChannel(text, pos, r.ch) && pos < text.size() &&
             text[pos] == ')' && pos + 1 == text.size();
        r.ch_q = 0;
    } else if (text.compare(0, 3, "iq(") == 0) {
        pos = 3;
        r.kind = RouteKind::IQ;
        ok = parseChannel(text, pos, r.ch) && pos < text.size() &&
             text[pos] == ',';
        if (ok) {
            ++pos;
            ok = parseChannel(text, pos, r.ch_q) && pos < text.size() &&
                 text[pos] == ')' && pos + 1 == text.size();
        }
    }
    if (!ok) {
        why = fmt("\"%s\" is not a route; write real(<channel>) or "
                  "iq(<I channel>,<Q channel>) with 0-based channel numbers.",
                  text.c_str());
        return false;
    }
    out = r;
    why.clear();
    return true;
}

// ---------------------------------------------------------------------------
// validateRouting
// ---------------------------------------------------------------------------

std::string validateRouting(const RoutingConfig& cfg) {
    if (cfg.device_rate_hz == 0) return "The device rate must be above 0 Hz.";

    const unsigned N = cfg.capture_channels;
    const unsigned M = cfg.playback_channels;
    if (N < 1 || N > routing::kMaxChannels || M < 1 || M > routing::kMaxChannels) {
        return fmt("The device must have between 1 and 32 capture channels and "
                   "between 1 and 32 playback channels (asked for %u and %u).",
                   N, M);
    }

    const size_t nc = cfg.carriers.size();

    // Channels named outside the device.
    for (size_t i = 0; i < nc; ++i) {
        const CarrierRouting& c = cfg.carriers[i];
        if (!c.active) continue;
        for (int dir = 0; dir < 2; ++dir) {
            const ChannelRoute& r = dir == 0 ? c.tx : c.rx;
            const unsigned count = dir == 0 ? M : N;
            const Halves h = halves(r);
            const unsigned names[2] = {h.a, h.b};
            for (int k = 0; k < (h.iq ? 2 : 1); ++k) {
                if (names[k] >= count) {
                    return fmt("Carrier %zu's %s route %s names channel %u; the "
                               "device has %u %s channels (0 to %u).",
                               i + 1, dir == 0 ? "transmit" : "receive",
                               formatRoute(r).c_str(), names[k], count,
                               dir == 0 ? "playback" : "capture", count - 1);
                }
            }
        }
    }

    // One channel for both halves.
    for (size_t i = 0; i < nc; ++i) {
        const CarrierRouting& c = cfg.carriers[i];
        if (!c.active) continue;
        for (int dir = 0; dir < 2; ++dir) {
            const ChannelRoute& r = dir == 0 ? c.tx : c.rx;
            if (r.kind == RouteKind::IQ && r.ch == r.ch_q) {
                return fmt("Carrier %zu's %s route %s uses one channel for both "
                           "I and Q.", i + 1, dir == 0 ? "transmit" : "receive",
                           formatRoute(r).c_str());
            }
        }
    }

    // Transmit and receive of one carrier must be the same kind.
    for (size_t i = 0; i < nc; ++i) {
        const CarrierRouting& c = cfg.carriers[i];
        if (!c.active) continue;
        if (c.tx.kind != c.rx.kind) {
            return fmt("Carrier %zu's transmit route is %s and its receive route "
                       "is %s; both must be real or both I/Q.", i + 1,
                       formatRoute(c.tx).c_str(), formatRoute(c.rx).c_str());
        }
    }

    // A playback channel of an I/Q pair carries nothing else.
    for (size_t i = 0; i < nc; ++i) {
        const CarrierRouting& c = cfg.carriers[i];
        if (!c.active || c.tx.kind != RouteKind::IQ) continue;
        for (int half = 0; half < 2; ++half) {
            const uint16_t ch = half == 0 ? c.tx.ch : c.tx.ch_q;
            for (size_t j = 0; j < nc; ++j) {
                if (j == i) continue;
                const CarrierRouting& d = cfg.carriers[j];
                if (!d.active) continue;
                if (d.tx.kind == RouteKind::Real && d.tx.ch == ch) {
                    return fmt("Playback channel %u carries an I/Q half of "
                               "carrier %zu and also carrier %zu's real route; a "
                               "channel of an I/Q pair carries nothing else.",
                               static_cast<unsigned>(ch), i + 1, j + 1);
                }
                if (d.tx.kind == RouteKind::IQ) {
                    const uint16_t other = half == 0 ? d.tx.ch_q : d.tx.ch;
                    if (other == ch) {
                        return fmt("Playback channel %u carries an I/Q half of "
                                   "carrier %zu and also the other half of "
                                   "another pair; a channel of an I/Q pair "
                                   "carries nothing else.",
                                   static_cast<unsigned>(ch), i + 1);
                    }
                }
            }
            for (const PassThroughEntry& p : cfg.pass_through) {
                if (p.playback_ch == ch) {
                    return fmt("Playback channel %u carries an I/Q half of "
                               "carrier %zu and also a pass-through; a channel "
                               "of an I/Q pair carries nothing else.",
                               static_cast<unsigned>(ch), i + 1);
                }
            }
        }
    }

    // Two I/Q routes use the same pair or disjoint pairs (each direction).
    for (int dir = 0; dir < 2; ++dir) {
        for (size_t a = 0; a < nc; ++a) {
            const CarrierRouting& ca = cfg.carriers[a];
            if (!ca.active) continue;
            const ChannelRoute& ra = dir == 0 ? ca.tx : ca.rx;
            if (ra.kind != RouteKind::IQ) continue;
            for (size_t b = a + 1; b < nc; ++b) {
                const CarrierRouting& cb = cfg.carriers[b];
                if (!cb.active) continue;
                const ChannelRoute& rb = dir == 0 ? cb.tx : cb.rx;
                if (rb.kind != RouteKind::IQ || sameRoute(ra, rb)) continue;
                const uint16_t ha[2] = {ra.ch, ra.ch_q};
                const uint16_t hb[2] = {rb.ch, rb.ch_q};
                for (int x = 0; x < 2; ++x)
                    for (int y = 0; y < 2; ++y)
                        if (ha[x] == hb[y]) {
                            return fmt("Carriers %zu and %zu share channel %u but "
                                       "not the same I/Q pair.", a + 1, b + 1,
                                       static_cast<unsigned>(ha[x]));
                        }
            }
        }
    }

    // Pass-through entries.
    for (size_t i = 0; i < cfg.pass_through.size(); ++i) {
        const PassThroughEntry& p = cfg.pass_through[i];
        if (p.capture_ch >= N || p.playback_ch >= M) {
            return fmt("Pass-through %zu names capture channel %u or playback "
                       "channel %u, outside the device's channels.", i,
                       static_cast<unsigned>(p.capture_ch),
                       static_cast<unsigned>(p.playback_ch));
        }
    }
    for (size_t i = 0; i < cfg.pass_through.size(); ++i) {
        for (size_t j = i + 1; j < cfg.pass_through.size(); ++j) {
            if (cfg.pass_through[i].playback_ch == cfg.pass_through[j].playback_ch) {
                return fmt("Playback channel %u is the target of two pass-through "
                           "entries; one capture channel feeds one playback "
                           "channel.",
                           static_cast<unsigned>(cfg.pass_through[i].playback_ch));
            }
        }
    }
    for (size_t i = 0; i < cfg.pass_through.size(); ++i) {
        if (cfg.pass_through[i].delay_samples > routing::kMaxPassThroughDelay) {
            return fmt("Pass-through %zu asks for a delay of %u samples; at most "
                       "%u are allowed.", i,
                       static_cast<unsigned>(cfg.pass_through[i].delay_samples),
                       static_cast<unsigned>(routing::kMaxPassThroughDelay));
        }
    }
    if (!cfg.iq_dc_cutoff_by_carrier.empty() &&
        cfg.iq_dc_cutoff_by_carrier.size() != cfg.carriers.size()) {
        return fmt("The I/Q DC tracker cutoffs name %zu carriers; the routing has %zu "
                   "(give one entry per carrier or none).",
                   cfg.iq_dc_cutoff_by_carrier.size(), cfg.carriers.size());
    }
    for (size_t i = 0; i < cfg.iq_dc_cutoff_by_carrier.size(); ++i) {
        const double e = cfg.iq_dc_cutoff_by_carrier[i];
        if (!std::isfinite(e) || e < 0.0) {
            return fmt("Carrier %zu's I/Q DC tracker cutoff must be 0 or a positive number "
                       "of Hz (asked for %g).", i, e);
        }
    }
    return std::string();
}

// ---------------------------------------------------------------------------
// Router
// ---------------------------------------------------------------------------

namespace {

/// Sample FIFO (circular), samples moved with memcpy.
struct Fifo {
    std::vector<float> buf;
    size_t head = 0;      ///< index of the oldest sample
    size_t size = 0;      ///< samples held
    size_t cap  = 0;

    void init(size_t capacity) {
        cap = capacity;
        buf.assign(cap, 0.f);
        head = 0;
        size = 0;
    }
    void pushZeros(size_t n) {
        size_t tail = (head + size) % cap;
        for (size_t k = 0; k < n; ++k) {
            buf[tail] = 0.f;
            if (++tail == cap) tail = 0;
        }
        size += n;
    }
    void push(const float* x, size_t n) {
        size_t tail = (head + size) % cap;
        size_t first = std::min(n, cap - tail);
        std::memcpy(&buf[tail], x, first * sizeof(float));
        if (n > first) std::memcpy(&buf[0], x + first, (n - first) * sizeof(float));
        size += n;
    }
    void pop(float* y, size_t n) {
        size_t first = std::min(n, cap - head);
        std::memcpy(y, &buf[head], first * sizeof(float));
        if (n > first) std::memcpy(y + first, &buf[0], (n - first) * sizeof(float));
        head = (head + n) % cap;
        size -= n;
    }
};

// Seeded second-order DC tracker, double precision: two cascaded one-pole
// lowpass sections estimate the DC and the output is the input minus the
// second section's state. Both states start at the mean of the first block.
// The tracker is linear and acts alike on I and Q, so it commutes with the
// balance correction (a real 2 x 2 matrix) that follows it.
struct DcTracker {
    std::complex<double> s1{0.0, 0.0};
    std::complex<double> s2{0.0, 0.0};
    double a = 0.0;
    bool seeded = false;
    double cutoff_hz = 0.0;
};

struct IqPairRx {
    uint16_t i = 0;
    uint16_t q = 1;
    DcTracker dc;
    IQBalance balance;
    bool dc_on = false;
    bool balance_on = false;
    std::vector<ComplexSample> out;
    std::vector<size_t> users;   ///< carrier indices
};

} // anonymous

struct Router::Impl {
    RoutingConfig cfg;
    float gain = 1.f;

    // Capture (planar).
    std::vector<std::vector<float>> cap;
    size_t cap_frames = 0;
    std::vector<CaptureChannelStats> cap_stats;

    // Per-carrier receive views.
    std::vector<std::vector<float>> rx_real;   ///< per carrier (real routes)
    std::vector<int> rx_pair;                  ///< per carrier: index into pairs, -1
    std::vector<IqPairRx> pairs;
    std::vector<char> frozen;                  ///< per carrier freeze flag

    // Pass-through.
    std::vector<Fifo> fifo;
    std::vector<PassThroughStats> pt_stats;
    std::vector<int> pt_target;                ///< per playback channel: entry or -1

    // Playback (planar).
    std::vector<std::vector<float>> pb;
    std::vector<float> pt_scratch;             ///< popped pass-through block while skipping or inserting
    size_t pb_frames = 0;
    bool   in_block = false;
    std::vector<PlaybackChannelStats> pb_stats;
    bool   over_any = false;

    explicit Impl(const RoutingConfig& config) : cfg(config) {
        const size_t N = cfg.capture_channels;
        const size_t M = cfg.playback_channels;
        gain = static_cast<float>(std::pow(10.0, cfg.capture_gain_db / 20.0));
        if (cfg.capture_gain_db == 0.f) gain = 1.f;
        cap.assign(N, {});
        cap_stats.assign(N, CaptureChannelStats{});
        pb.assign(M, {});
        pb_stats.assign(M, PlaybackChannelStats{});
        pt_target.assign(M, -1);

        const size_t nc = cfg.carriers.size();
        rx_real.assign(nc, {});
        rx_pair.assign(nc, -1);
        frozen.assign(nc, 0);
        for (size_t c = 0; c < nc; ++c) {
            const CarrierRouting& cr = cfg.carriers[c];
            if (!cr.active || cr.rx.kind != RouteKind::IQ) continue;
            int found = -1;
            for (size_t p = 0; p < pairs.size(); ++p)
                if (pairs[p].i == cr.rx.ch && pairs[p].q == cr.rx.ch_q)
                    found = static_cast<int>(p);
            if (found < 0) {
                pairs.emplace_back();
                IqPairRx& pr = pairs.back();
                pr.i = cr.rx.ch;
                pr.q = cr.rx.ch_q;
                pr.balance_on = cfg.iq_balance;
                found = static_cast<int>(pairs.size()) - 1;
            }
            pairs[static_cast<size_t>(found)].users.push_back(c);
            rx_pair[c] = found;
        }

        // The tracker's cutoff per pair: the smallest positive entry of its
        // carriers, else the pair default; 0 leaves the tracker off.
        for (IqPairRx& pr : pairs) {
            double fc = 0.0;
            for (size_t c : pr.users) {
                if (c < cfg.iq_dc_cutoff_by_carrier.size()) {
                    const double e = cfg.iq_dc_cutoff_by_carrier[c];
                    if (e > 0.0 && (fc <= 0.0 || e < fc)) fc = e;
                }
            }
            if (!(fc > 0.0)) fc = cfg.iq_dc_cutoff_hz;
            if (fc > 0.0) {
                pr.dc.cutoff_hz = fc;
                pr.dc.a = 1.0 - std::exp(-2.0 * 3.14159265358979323846 * fc /
                                         static_cast<double>(cfg.device_rate_hz));
                pr.dc_on = true;
            }
        }

        fifo.resize(cfg.pass_through.size());
        pt_stats.assign(cfg.pass_through.size(), PassThroughStats{});
        for (size_t e = 0; e < cfg.pass_through.size(); ++e) {
            const PassThroughEntry& pe = cfg.pass_through[e];
            // delay + one second of capture, no more (the drop rule).
            fifo[e].init(static_cast<size_t>(pe.delay_samples) +
                         static_cast<size_t>(cfg.device_rate_hz));
            fifo[e].pushZeros(pe.delay_samples);
            pt_stats[e].fill = fifo[e].size;
            pt_target[pe.playback_ch] = static_cast<int>(e);
        }
    }

    void applyFreeze(size_t p) {
        bool any = false;
        for (size_t c : pairs[p].users) any = any || frozen[c] != 0;
        pairs[p].balance.freezeAdaptation(any);
    }

    const CarrierRouting& activeCarrier(size_t carrier, const char* what) const {
        if (carrier >= cfg.carriers.size() || !cfg.carriers[carrier].active)
            throw std::logic_error(fmt("Router::%s: carrier %zu is not an active "
                                       "carrier of this routing.", what, carrier));
        return cfg.carriers[carrier];
    }
};

Router::Router(const RoutingConfig& cfg) {
    const std::string why = validateRouting(cfg);
    if (!why.empty()) throw std::invalid_argument(why);
    impl_ = std::make_unique<Impl>(cfg);
}
Router::~Router() = default;
Router::Router(Router&&) noexcept = default;
Router& Router::operator=(Router&&) noexcept = default;

void Router::capture(const float* interleaved, size_t frames) {
    Impl& s = *impl_;
    const size_t N = s.cfg.capture_channels;
    if (frames > 0 && interleaved == nullptr)
        throw std::invalid_argument("Router::capture: null buffer for a non-empty block.");
    s.cap_frames = frames;

    for (size_t c = 0; c < N; ++c) {
        std::vector<float>& ch = s.cap[c];
        ch.resize(frames);
        float peak = 0.f;
        uint64_t clipped = 0;
        for (size_t k = 0; k < frames; ++k) {
            copyFloat(&ch[k], &interleaved[k * N + c]);
            const float a = std::fabs(ch[k]);
            if (a > peak) peak = a;
            if (a >= routing::kCaptureClipLevel) ++clipped;
        }
        CaptureChannelStats& st = s.cap_stats[c];
        st.peak = peak;
        st.clipped_samples += clipped;
        st.samples += frames;
    }

    // Pass-through taps the capture before the gain.
    for (size_t e = 0; e < s.fifo.size(); ++e) {
        Fifo& f = s.fifo[e];
        const std::vector<float>& ch = s.cap[s.cfg.pass_through[e].capture_ch];
        const size_t space = f.cap - f.size;
        const size_t n = std::min(frames, space);
        if (n > 0) f.push(ch.data(), n);
        if (n < frames) s.pt_stats[e].dropped_samples += frames - n;
        s.pt_stats[e].fill = f.size;
    }

    // Per-carrier real views.
    for (size_t c = 0; c < s.cfg.carriers.size(); ++c) {
        const CarrierRouting& cr = s.cfg.carriers[c];
        if (!cr.active || cr.rx.kind != RouteKind::Real) continue;
        std::vector<float>& out = s.rx_real[c];
        out.resize(frames);
        const std::vector<float>& in = s.cap[cr.rx.ch];
        if (s.gain == 1.f) {
            if (frames > 0) std::memcpy(out.data(), in.data(), frames * sizeof(float));
        } else {
            for (size_t k = 0; k < frames; ++k) out[k] = in[k] * s.gain;
        }
    }

    // I/Q pairs: gain, DC tracker, balance.
    for (size_t p = 0; p < s.pairs.size(); ++p) {
        IqPairRx& pr = s.pairs[p];
        s.applyFreeze(p);
        pr.out.resize(frames);
        const std::vector<float>& ci = s.cap[pr.i];
        const std::vector<float>& cq = s.cap[pr.q];
        auto sample = [&](size_t k) {
            ComplexSample z(ci[k], cq[k]);
            if (s.gain != 1.f) z = ComplexSample(z.real() * s.gain, z.imag() * s.gain);
            return z;
        };
        if (pr.dc_on && !pr.dc.seeded && frames > 0) {
            std::complex<double> m(0.0, 0.0);
            for (size_t k = 0; k < frames; ++k) {
                const ComplexSample z = sample(k);
                m += std::complex<double>(z.real(), z.imag());
            }
            pr.dc.s1 = pr.dc.s2 = m / static_cast<double>(frames);
            pr.dc.seeded = true;
        }
        for (size_t k = 0; k < frames; ++k) {
            ComplexSample z = sample(k);
            if (pr.dc_on) {
                const std::complex<double> x(z.real(), z.imag());
                pr.dc.s1 += pr.dc.a * (x - pr.dc.s1);
                pr.dc.s2 += pr.dc.a * (pr.dc.s1 - pr.dc.s2);
                const std::complex<double> y = x - pr.dc.s2;
                z = ComplexSample(static_cast<float>(y.real()), static_cast<float>(y.imag()));
            }
            if (pr.balance_on) z = pr.balance.process(z);
            pr.out[k] = z;
        }
    }
}

size_t Router::captureFrames() const { return impl_->cap_frames; }

const float* Router::rxReal(size_t carrier) const {
    const Impl& s = *impl_;
    if (carrier >= s.cfg.carriers.size()) return nullptr;
    const CarrierRouting& cr = s.cfg.carriers[carrier];
    if (!cr.active || cr.rx.kind != RouteKind::Real) return nullptr;
    return s.rx_real[carrier].data();
}

const ComplexSample* Router::rxIQ(size_t carrier) const {
    const Impl& s = *impl_;
    if (carrier >= s.cfg.carriers.size()) return nullptr;
    const int p = s.rx_pair[carrier];
    if (p < 0) return nullptr;
    return s.pairs[static_cast<size_t>(p)].out.data();
}

void Router::freezeIqBalance(size_t carrier, bool frozen) {
    Impl& s = *impl_;
    if (carrier >= s.cfg.carriers.size()) return;
    const int p = s.rx_pair[carrier];
    if (p < 0) return;
    s.frozen[carrier] = frozen ? 1 : 0;
    s.applyFreeze(static_cast<size_t>(p));
}

size_t Router::beginPlayback(size_t frames, size_t pass_skip, size_t pass_insert) {
    Impl& s = *impl_;
    const size_t M = s.cfg.playback_channels;
    // `frames` frames leave every pass-through FIFO. The block built from
    // them is `pass_insert` zero frames followed by the popped frames from
    // index `skip` on; with both counts 0 it is the popped frames as they
    // are, copied straight into the channel.
    const size_t skip = std::min(pass_skip, frames);
    const size_t len = frames - skip + pass_insert;
    s.pb_frames = len;
    s.in_block = true;
    for (size_t c = 0; c < M; ++c) {
        std::vector<float>& ch = s.pb[c];
        ch.assign(len, 0.f);
        const int e = s.pt_target[c];
        if (e < 0) continue;
        Fifo& f = s.fifo[static_cast<size_t>(e)];
        PassThroughStats& st = s.pt_stats[static_cast<size_t>(e)];
        const size_t have = std::min(frames, f.size);
        if (skip == 0 && pass_insert == 0) {
            if (have > 0) f.pop(ch.data(), have);
        } else {
            s.pt_scratch.assign(frames, 0.f);
            if (have > 0) f.pop(s.pt_scratch.data(), have);
            if (frames > skip)
                std::memcpy(ch.data() + pass_insert, s.pt_scratch.data() + skip,
                            (frames - skip) * sizeof(float));
        }
        if (have < frames) st.underrun_samples += frames - have;
        st.fill = f.size;
    }
    return len;
}

void Router::addReal(size_t carrier, const float* x, size_t n) {
    Impl& s = *impl_;
    const CarrierRouting& cr = s.activeCarrier(carrier, "addReal");
    if (cr.tx.kind != RouteKind::Real)
        throw std::logic_error(fmt("Router::addReal: carrier %zu's transmit route "
                                   "is %s, not a real route.", carrier,
                                   formatRoute(cr.tx).c_str()));
    if (n > s.pb_frames)
        throw std::logic_error(fmt("Router::addReal: %zu samples in a block of "
                                   "%zu frames.", n, s.pb_frames));
    float* d = s.pb[cr.tx.ch].data();
    for (size_t k = 0; k < n; ++k) d[k] += x[k];
}

void Router::addIQ(size_t carrier, const ComplexSample* x, size_t n) {
    Impl& s = *impl_;
    const CarrierRouting& cr = s.activeCarrier(carrier, "addIQ");
    if (cr.tx.kind != RouteKind::IQ)
        throw std::logic_error(fmt("Router::addIQ: carrier %zu's transmit route "
                                   "is %s, not an I/Q route.", carrier,
                                   formatRoute(cr.tx).c_str()));
    if (n > s.pb_frames)
        throw std::logic_error(fmt("Router::addIQ: %zu samples in a block of "
                                   "%zu frames.", n, s.pb_frames));
    float* di = s.pb[cr.tx.ch].data();
    float* dq = s.pb[cr.tx.ch_q].data();
    for (size_t k = 0; k < n; ++k) {
        di[k] += x[k].real();
        dq[k] += x[k].imag();
    }
}

void Router::addToChannel(uint16_t playback_ch, const float* x, size_t n) {
    Impl& s = *impl_;
    if (playback_ch >= s.cfg.playback_channels)
        throw std::out_of_range(fmt("Router::addToChannel: playback channel %u, "
                                    "the device has %u.",
                                    static_cast<unsigned>(playback_ch),
                                    static_cast<unsigned>(s.cfg.playback_channels)));
    if (n > s.pb_frames)
        throw std::logic_error(fmt("Router::addToChannel: %zu samples in a block "
                                   "of %zu frames.", n, s.pb_frames));
    float* d = s.pb[playback_ch].data();
    for (size_t k = 0; k < n; ++k) d[k] += x[k];
}

size_t Router::endPlayback(float* interleaved_out) {
    Impl& s = *impl_;
    if (!s.in_block)
        throw std::logic_error("Router::endPlayback called without beginPlayback.");
    s.in_block = false;
    const size_t M = s.cfg.playback_channels;
    const size_t F = s.pb_frames;
    if (F > 0 && interleaved_out == nullptr)
        throw std::invalid_argument("Router::endPlayback: null output buffer.");

    s.over_any = false;
    for (size_t c = 0; c < M; ++c) {
        const std::vector<float>& ch = s.pb[c];
        float peak = 0.f;
        uint64_t over = 0;
        for (size_t k = 0; k < F; ++k) {
            copyFloat(&interleaved_out[k * M + c], &ch[k]);
            const float a = std::fabs(ch[k]);
            if (a > peak) peak = a;
            if (a > 1.0f) ++over;
        }
        PlaybackChannelStats& st = s.pb_stats[c];
        st.peak = peak;
        st.peak_dbfs = peak > 0.f
            ? static_cast<float>(20.0 * std::log10(static_cast<double>(peak)))
            : -200.f;
        st.over_full_scale += over;
        st.over_now = over > 0;
        st.samples += F;
        if (over > 0) s.over_any = true;
    }
    return F;
}

const CaptureChannelStats& Router::captureStats(uint16_t ch) const {
    if (ch >= impl_->cap_stats.size())
        throw std::out_of_range("Router::captureStats: no such capture channel.");
    return impl_->cap_stats[ch];
}
const PlaybackChannelStats& Router::playbackStats(uint16_t ch) const {
    if (ch >= impl_->pb_stats.size())
        throw std::out_of_range("Router::playbackStats: no such playback channel.");
    return impl_->pb_stats[ch];
}
const PassThroughStats& Router::passThroughStats(size_t entry) const {
    if (entry >= impl_->pt_stats.size())
        throw std::out_of_range("Router::passThroughStats: no such entry.");
    return impl_->pt_stats[entry];
}
bool Router::overFullScale() const { return impl_->over_any; }

void Router::resetStats() {
    Impl& s = *impl_;
    for (CaptureChannelStats& c : s.cap_stats) c = CaptureChannelStats{};
    for (PlaybackChannelStats& p : s.pb_stats) p = PlaybackChannelStats{};
    for (size_t e = 0; e < s.pt_stats.size(); ++e) {
        s.pt_stats[e].underrun_samples = 0;
        s.pt_stats[e].dropped_samples = 0;
        s.pt_stats[e].fill = s.fifo[e].size;
    }
    s.over_any = false;
}

const RoutingConfig& Router::config() const { return impl_->cfg; }

double Router::iqDcCutoffHz(size_t carrier) const {
    const Impl& s = *impl_;
    if (carrier >= s.cfg.carriers.size()) return 0.0;
    const int p = s.rx_pair[carrier];
    if (p < 0) return 0.0;
    const IqPairRx& pr = s.pairs[static_cast<size_t>(p)];
    return pr.dc_on ? pr.dc.cutoff_hz : 0.0;
}

// ---------------------------------------------------------------------------
// softwareLoopback
// ---------------------------------------------------------------------------

void softwareLoopback(const float* playback_interleaved, uint16_t playback_channels,
                      float* capture_interleaved, uint16_t capture_channels,
                      size_t frames, const std::vector<int>& source) {
    const size_t M = playback_channels;
    const size_t N = capture_channels;
    std::vector<int> map(N, -1);
    if (source.empty()) {
        for (size_t c = 0; c < std::min(N, M); ++c) map[c] = static_cast<int>(c);
    } else {
        if (source.size() != N)
            throw std::invalid_argument(fmt("softwareLoopback: %zu source entries "
                                            "for %zu capture channels.",
                                            source.size(), N));
        for (size_t c = 0; c < N; ++c) {
            if (source[c] < -1 || source[c] >= static_cast<int>(M))
                throw std::invalid_argument(fmt("softwareLoopback: capture channel "
                                                "%zu takes playback channel %d; the "
                                                "device has %zu.", c, source[c], M));
            map[c] = source[c];
        }
    }
    for (size_t k = 0; k < frames; ++k) {
        for (size_t c = 0; c < N; ++c) {
            if (map[c] < 0) capture_interleaved[k * N + c] = 0.f;
            else copyFloat(&capture_interleaved[k * N + c],
                           &playback_interleaved[k * M + static_cast<size_t>(map[c])]);
        }
    }
}

double iqDcTrackerCutoffHz(double nearest_used_hz) {
    if (!(nearest_used_hz > 0.0)) return 0.0;
    return kIqDcCutoffPerNearestHz * nearest_used_hz;
}

// Obsolete (the one-pole blocker's rule); removed with its remaining callers.
double iqDcBlockerMaxCutoffHz(double nearest_used_hz) {
    if (!(nearest_used_hz > 0.0)) return 0.0;
    return nearest_used_hz * std::pow(10.0, kIqDcTailMaxDb / 20.0);
}

std::string iqDcBlockerProblem(double cutoff_hz, double nearest_used_hz) {
    if (!(cutoff_hz > 0.0)) return std::string();
    const double limit = iqDcBlockerMaxCutoffHz(nearest_used_hz);
    if (cutoff_hz <= limit * (1.0 + 1e-9)) return std::string();
    const double tail_ms = 1000.0 / (2.0 * 3.14159265358979323846 * cutoff_hz);
    if (!(nearest_used_hz > 0.0)) {
        return fmt("The I/Q DC blocker (cutoff %.3g Hz) removes the subcarrier at 0 Hz that this "
                   "carrier uses; turn the DC blocker off or move the carrier's lowest subcarrier "
                   "away from 0 Hz.", cutoff_hz);
    }
    return fmt("The I/Q DC blocker's cutoff of %.3g Hz leaves a tail of about %.0f ms that puts "
               "interference about %.0f dB down on this carrier's subcarrier nearest 0 Hz (%.4g Hz "
               "away); the highest orders (1024-QAM 8/9) need it %.0f dB down or better. Lower the "
               "cutoff to %.3g Hz or less, turn the DC blocker off, or move the carrier's band "
               "away from 0 Hz.", cutoff_hz, tail_ms,
               -20.0 * std::log10(cutoff_hz / nearest_used_hz), nearest_used_hz,
               -kIqDcTailMaxDb, limit);
}

} // namespace gw
