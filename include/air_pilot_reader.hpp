// air_pilot_reader.hpp: received samples to pilot values referenced to one
// timing model, and the timing error read from those pilots.
//
// The reader serves a receiver that has found a preamble and does not yet know
// the pilot word or the frame counter. It takes one FFT a symbol and keeps the
// pilot bins; nothing is equalized.
//
// Positions are counted from F0, the point where the receiver's model puts the
// first sample of symbol 0 of the first frame after the preamble. Its FFT
// window starts one cyclic prefix later. A receiver places F0 half a cyclic
// prefix before the true symbol start, so the window starts half a prefix into
// the prefix; the pilot timing assumes that.
//
// Symbol s of frame i is symbol duration
//
//     j = i S + floor(i / P_pre) (preamble symbols) + s
//
// from F0: the preambles stand between frames and the sample clock runs through
// them. The timing model says that the true symbol j is s(j) = rate x j samples
// late. The symbol is read with its window moved by u(j) = round(s(j) + c_app)
// whole samples. The values are kept as they came out of the FFT, with u, and
// are turned on use by exp(-i 2 pi kb_k (u(j) - s(j)) / N), which gives the
// values of a read at F0 + j Ls + s(j). A later change of the model therefore
// needs nothing rewritten.
#pragma once

#include "air_pilots.hpp"
#include "fft_engine.hpp"
#include "ofdm.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace gw {

// ---------------------------------------------------------------------------
// Pilot timing
// ---------------------------------------------------------------------------

struct AirPilotTiming {
    bool   ok = false;           ///< false with no symbol to read
    /** Samples by which the received symbols are early against the timing
     *  model: they arrive -bd samples late, and the correction of the read
     *  window is c_app = -bd. */
    double bd = 0.0;
    bool   from_line = false;    ///< bd is the line through the frames, at the last symbol
    size_t frames_fitted = 0;    ///< frames that gave a point of the line
};

/**
 * Timing from pilots whose every sign has been removed.
 *
 * `v` holds the symbols in stream order, whole frames of S symbols from the
 * first frame on (the last one may be partial); `j` holds the symbol duration
 * of each, the line's abscissa. A trial d from -L to +L samples (L the cyclic
 * prefix) in steps of 0.25 sums the pilots of each symbol with phase
 * -2 pi kb_k (d - L/2) / N and adds the powers; the best d is bd. Then each
 * whole frame, or a last part of at least S/2 symbols, is searched within bd
 * +-3 samples in steps of 0.125, and a line weighted by each frame's symbol
 * count is fitted to those points. With at least 3 frames and the line at the
 * last symbol within 3 samples of bd, bd becomes that value.
 *
 * Throws std::invalid_argument when `v` and `j` differ in length or a symbol
 * does not hold one value a pilot.
 */
AirPilotTiming airPilotTiming(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                              const std::vector<uint64_t>& j);

// ---------------------------------------------------------------------------
// The reader
// ---------------------------------------------------------------------------

class AirPilotReader {
public:
    /** `preamble_symbols` is the symbol durations of one padded preamble,
     *  M_sh + K. Throws std::invalid_argument when the plan is null or not of
     *  these parameters, or P_pre is 0. */
    AirPilotReader(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
                   uint32_t P_pre, uint32_t preamble_symbols);

    /** A new F0: nothing stored, rate and correction 0, and the read offset
     *  `f_read_hz`. */
    void reset(double f_read_hz = 0.0);

    /** Carrier offset turned out of every symbol read from now on, in Hz. The
     *  turn counts samples from F0. A frame keeps the offset it was read with. */
    void   setReadOffset(double f_read_hz) { f_read_ = f_read_hz; }
    double readOffset() const { return f_read_; }

    /** c_app: moves the read window of every symbol read from now on. It does
     *  not change the values' reference. */
    void   setCorrection(double c_app) { c_app_ = c_app; }
    double correction() const { return c_app_; }

    /** s(j) = rate x j, samples a symbol duration, for every symbol, those
     *  already stored included. */
    void   setRate(double samples_per_symbol) { rate_ = samples_per_symbol; }
    double rate() const { return rate_; }
    /** The rate from a counter decision's slip, taken over the `boundaries`
     *  boundaries that follow frames first_boundary, first_boundary + 1, ...:
     *  rate = -slip / (mean symbol durations from one of those frames to the
     *  next). A boundary that holds a preamble spans more than S. Replaces the
     *  rate: it is the reading of values not yet corrected (rate 0). Throws
     *  std::invalid_argument for 0 boundaries. */
    void   setSlip(double slip, size_t first_boundary, size_t boundaries);

    /** Symbol duration j of symbol s of frame i. */
    uint64_t symbolNumber(uint64_t frame, uint32_t s) const;
    /** First sample of symbol s of frame i relative to F0, the window's move
     *  included (it may be negative). The preamble before frame i, if any,
     *  ends at symbolStart(i, 0) under the same model. */
    int64_t  symbolStart(uint64_t frame, uint32_t s) const;

    /** The symbol the next read() takes. */
    uint64_t nextFrame() const { return q_.size() / plan_->symbols; }
    uint32_t nextSymbol() const { return static_cast<uint32_t>(q_.size() % plan_->symbols); }
    int64_t  nextStart() const { return symbolStart(nextFrame(), nextSymbol()); }

    /** Read the next symbol in stream order from the Ls samples that begin at
     *  F0 + nextStart(), and return its values referenced to the model. */
    PilotValues read(const ComplexSample* samples);

    size_t symbolsRead() const { return q_.size(); }
    size_t framesRead() const { return q_.size() / plan_->symbols; }   ///< whole frames

    /** The FFT values of a stored symbol, and the same referenced to the model
     *  as it is now. Throw std::out_of_range for a symbol not read. */
    const PilotValues& raw(uint64_t frame, uint32_t s) const;
    PilotValues        referenced(uint64_t frame, uint32_t s) const;
    /** Every stored symbol referenced to the model as it is now, frame by
     *  frame; the last frame may be partial. */
    std::vector<std::vector<PilotValues>> referencedFrames() const;

    /** Pilot timing over every stored symbol, once the word and the counter of
     *  frame 0 are known. */
    AirPilotTiming timing(uint8_t word, uint32_t frame0_counter) const;

private:
    size_t      index(uint64_t frame, uint32_t s) const;
    double      model(uint64_t j) const { return rate_ * static_cast<double>(j); }
    PilotValues referencedAt(size_t i) const;
    uint64_t    numberAt(size_t i) const;

    std::shared_ptr<const AirPilotPlan> plan_;
    std::vector<size_t> pilot_bins_;
    std::vector<double> pilot_value_sign_;
    size_t   fft_size_, cp_, sym_len_;
    double   sample_rate_;
    uint32_t p_pre_, pre_symbols_;
    double   f_read_ = 0.0, c_app_ = 0.0, rate_ = 0.0;
    std::unique_ptr<FFTEngine> fft_;
    ComplexBuf in_, out_;
    std::vector<PilotValues> q_;   ///< raw, in stream order
    std::vector<int64_t>     u_;   ///< window move of each stored symbol
};

} // namespace gw
