// The stream air interface (CarrierAir::on) for the sections of
// carrier_link_acquire_test and carrier_link_frontend_test. makeCfg and
// ssbConfig take the arguments of their cltest namesakes, which build the
// configuration of the frames with a header; a file or a section picks these
// with a using-declaration.
#pragma once

#include "carrier_link_test_common.hpp"

namespace airlink_b {

/** Declares the robust mode, the transmit mode, and the floor mode when given.
 *  The preamble interval is the plan's own (air.preamble_every_frames): the
 *  seconds argument has no counterpart. */
inline CarrierLinkConfig makeCfg(const OFDMParams& o, uint8_t robust_mode, uint8_t tx_mode,
                                 double /*preamble_s*/ = 1.0, int floor_mode = -1) {
    CarrierModes m;
    m.declared = {robust_mode};
    if (tx_mode != robust_mode) m.declared.push_back(tx_mode);
    if (floor_mode >= 0 && floor_mode != robust_mode && floor_mode != tx_mode)
        m.declared.push_back(static_cast<uint8_t>(floor_mode));
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = tx_mode;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

/** cltest::ssbOfdm() (one run of 77 carriers) at QPSK 1/2. */
inline CarrierLinkConfig ssbConfig(double range_hz) {
    const uint8_t q = static_cast<uint8_t>(cltest::findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig c = airlink_b::makeCfg(cltest::ssbOfdm(), q, q);
    c.cfo_acquisition_range_hz = range_hz;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("SSB config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

using cltest::WideTrial;

/** What the stream format reports of a frame is in CarrierRxFrame::stream. A
 *  codeword runs across frames, so a frame may complete none. */
inline bool frameBad(const CarrierRxFrame& f)  { return f.stream.failed + f.stream.lost > 0; }
inline bool frameGood(const CarrierRxFrame& f) { return f.stream.completed > 0 && f.stream.decoded == f.stream.completed; }

/** cltest::wideTrial with first_fail_s, cut_after_fail, and good_after_fail
 *  read from the stream format's frame reports. */
inline WideTrial wideTrial(const CarrierLinkConfig& cfg, double off_hz, double delay, double esn0_db,
                    uint32_t seed, size_t frames, double drift_hz_s = 0.0, bool fe_reports = false) {
    using namespace cltest;
    CarrierTx tx(cfg);
    Packets pk(0x71DE0000u + seed);
    const Sig s = transmit(tx, pk, frames);
    ComplexBuf x = fracDelay(s.x, delay);
    const double fs = cfg.ofdm.sample_rate;
    double end_off = off_hz;
    if (drift_hz_s == 0.0) {
        rotateCarrier(x, off_hz, fs);
    } else {
        for (size_t n = 0; n < x.size(); ++n) {
            const double t = static_cast<double>(n) / fs;
            const double a = std::fmod(2.0 * kPi * (off_hz * t + 0.5 * drift_hz_s * t * t), 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        end_off = off_hz + drift_hz_s * static_cast<double>(x.size()) / fs;
    }
    if (esn0_db < 99.0) addNoise(x, sigma2For(cfg, esn0_db), 0x5EED0000u + seed);
    CarrierRx rx(cfg);
    WideTrial r;
    const size_t chunk = 800;   // 0.1 s
    double fe_sign = 1.0;
    for (size_t i = 0; i < x.size(); i += chunk) {
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
        if (r.lock_s < 0.0 && rx.state() == CarrierRxState::Locked)
            r.lock_s = static_cast<double>(i + std::min(chunk, x.size() - i)) / fs;
        // A front end that reports a retune at the end of every block: a
        // net-zero pair of 1 mHz steps, so the signal is not changed, only the
        // receiver's record of where its correction changed.
        if (fe_reports && rx.state() == CarrierRxState::Locked) {
            rx.frontEndRetuned(1e-3 * fe_sign, rx.stats().samples_in);
            fe_sign = -fe_sign;
        }
    }
    r.wide_hz = rx.wideCfoHz();
    const RxOut o = finish(rx, pk.sent);
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost; r.frames = o.st.frames;
    r.cw = o.st.codewords; r.cw_ok = o.st.codewords_ok;
    r.delivered = o.d.ids.size(); r.corrupt = o.d.corrupt;
    r.locked_at_end = (o.state == CarrierRxState::Locked);
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    r.ok_stream = contiguous && o.d.corrupt == 0;
    r.cfo_err_hz = std::fabs(static_cast<double>(o.cfo_hz) - end_off);
    r.frame_s = static_cast<double>(carrierFrameSamples(cfg)) / fs;
    r.loss = static_cast<int>(o.loss);
    r.pls_failed = o.st.pls_failed;
    r.drift_retunes = o.st.drift_retunes;
    r.drift_limit = o.st.drift_limit;
    r.realigned = o.st.window_realigned;
    r.offset_refused = o.st.offset_refused;
    for (size_t i = 0; i < o.frames.size(); ++i)
        if (frameBad(o.frames[i])) {
            r.first_fail_s = (static_cast<double>(i) + 1.0) * r.frame_s;
            for (size_t j = i + 1; j < o.frames.size(); ++j) {
                ++r.cut_after_fail;
                if (frameGood(o.frames[j])) ++r.good_after_fail;
            }
            break;
        }
    return r;
}

} // namespace airlink_b
