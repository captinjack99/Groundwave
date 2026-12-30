// air_pilot_reader.hpp: received samples to pilot values referenced to one
// timing model, and the timing error read from those pilots.
//
// The reader serves a receiver that does not yet know the pilot word or the
// frame counter. It takes one FFT a symbol and keeps the pilot bins; nothing is
// equalized.
//
// Reading may start at any symbol. Frame 0 is the frame that holds the first
// symbol read, symbol s0 of it; with s0 > 0 that frame is a partial one. Where
// preambles stand is given by `frame_in_interval`, the number of frames from the
// last preamble to frame 0 (the frame counter of frame 0 modulo P_pre). Right
// after a preamble both are 0. A P_pre of 0 is a stream without preambles.
//
// Positions are counted from F0, the point where the receiver's model puts the
// first sample of the first symbol read. Its FFT window starts one cyclic
// prefix later. A receiver places F0 half a cyclic
// prefix before the true symbol start, so the window starts half a prefix into
// the prefix; the pilot timing assumes that.
//
// Symbol s of frame i is symbol duration
//
//     j = i S + s - s0 + floor((i + frame_in_interval) / P_pre) (preamble symbols)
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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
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
 * Pilots repeat over the band, so other places fit nearly as well as the right
 * one: with 8 carriers between pilots and an FFT of 128 those a whole prefix
 * away, and echoes can make them the best. With `reach` above 0 the best d
 * within `reach` of `near_bd` is taken unless the best of all has more than
 * 1 / 0.6 of its power.
 *
 * Throws std::invalid_argument when `v` and `j` differ in length or a symbol
 * does not hold one value a pilot.
 */
AirPilotTiming airPilotTiming(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                              const std::vector<uint64_t>& j, double near_bd = 0.0, double reach = 0.0);

/** What the pilots are turned by at every trial of the search from -L to +L.
 *  Made at the first use; readers of one plan share it (3 MB at FFT 4096). */
struct AirTimingTurns {
    std::vector<double> re, im;   ///< trial after trial, one value a pilot
    void make(const AirPilotPlan& plan);
};

/** airPilotTiming() of symbols that arrive one after another: each is summed
 *  once, however often the timing is read. The results are the same. */
class AirPilotTimer {
public:
    explicit AirPilotTimer(std::shared_ptr<AirTimingTurns> turns = nullptr) : turns_(std::move(turns)) {}
    /** Other symbols from here on. */
    void clear();
    /** As airPilotTiming(). `v` begins with the symbols of the calls since
     *  clear(), unchanged. */
    AirPilotTiming read(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                        const std::vector<uint64_t>& j, double near_bd = 0.0, double reach = 0.0);

private:
    void add(const AirPilotPlan& plan, const std::vector<PilotValues>& v);

    std::shared_ptr<AirTimingTurns> turns_;
    size_t symbols_ = 0;            ///< in power_
    std::vector<double> power_;     ///< of the pilot sums, for each trial
    double fine_about_ = 0.0;       ///< the place fine_ was searched about
    std::vector<double> fine_;      ///< the best place of each whole frame
    std::vector<double> re_, im_, sum_re_, sum_im_;   ///< scratch
};

// ---------------------------------------------------------------------------
// Symbols far louder than the others
// ---------------------------------------------------------------------------

/** Times the middle power of the symbols read that one of them may count with.
 *  A flat fading channel is above it in one symbol of 250. */
inline constexpr double kAirLoudSymbol = 8.0;

/**
 * An attempt sums products of symbols, so a few that are 30 dB louder than the
 * rest decide it alone and outweigh all that come later: a click, or symbols
 * from before a gain ahead of the receiver has stepped. Their share is held to
 * what they would have at the limit; all others keep theirs, bit for bit. Which
 * ones are loud shows only once there are others, so the share of a symbol can
 * change after it was read.
 */
class AirLoudSymbols {
public:
    void clear() { power_.clear(); sorted_.clear(); limit_ = 0.0; }
    /** The power of the next symbol. True when the share of one before it has
     *  changed. */
    bool add(double power);
    /** What symbol i, in the order read, is to be multiplied by. */
    double share(size_t i) const { return limit_ > 0.0 && power_[i] > limit_ ? std::sqrt(limit_ / power_[i]) : 1.0; }

private:
    std::vector<double> power_, sorted_;
    double limit_ = 0.0;               ///< in force; 0: no symbol is over it
};

// ---------------------------------------------------------------------------
// The reader
// ---------------------------------------------------------------------------

class AirPilotReader {
public:
    /** `preamble_symbols` is the symbol durations of one padded preamble,
     *  M_sh + K. A `P_pre` of 0 is a stream without preambles. Throws
     *  std::invalid_argument when the plan is null or not of these parameters. */
    AirPilotReader(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
                   uint32_t P_pre, uint32_t preamble_symbols, std::shared_ptr<AirTimingTurns> turns = nullptr);

    /** A new F0: nothing stored, rate and correction 0, and the read offset
     *  `f_read_hz`. The first symbol read is symbol `s0` of frame 0, which is
     *  `frame_in_interval` frames after a preamble. Throws std::invalid_argument
     *  for an s0 of a frame's length or more, or a frame_in_interval of P_pre or
     *  more (any but 0 without preambles). */
    void reset(double f_read_hz = 0.0, uint32_t s0 = 0, uint32_t frame_in_interval = 0, bool without = false);

    /** Of the preambles P_pre puts into the stream, the one before frame `frame`
     *  was not sent: that frame follows the one before it at once. */
    void preambleAbsent(uint64_t frame) { absent_.push_back(frame); }
    /** Whether a preamble is counted before frame `frame`. */
    bool preambleBefore(uint64_t frame) const {
        return frame > 0 && preamblesBefore(frame) != preamblesBefore(frame - 1);
    }

    /** Hold back symbols far louder than the others (AirLoudSymbols), in every
     *  value but raw(). Survives reset(). */
    void holdLoud(bool on) { hold_loud_ = on; }
    /** Whether values given out before have changed by that since the last call. */
    bool takeRescaled() { const bool was = rescaled_; rescaled_ = false; return was; }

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
    /** The rate from a counter decision's slip, which is in samples per S
     *  symbols: rate = -slip / S. Replaces the rate: it is the reading of
     *  values not yet corrected (rate 0). */
    void   setSlip(double slip);

    /** Symbol duration j of symbol s of frame i. Throws std::out_of_range for a
     *  symbol of frame 0 before the first one read. */
    uint64_t symbolNumber(uint64_t frame, uint32_t s) const;
    /** First sample of symbol s of frame i relative to F0, the window's move
     *  included (it may be negative). The preamble before frame i, if any,
     *  ends at symbolStart(i, 0) under the same model. */
    int64_t  symbolStart(uint64_t frame, uint32_t s) const;

    /** The symbol the next read() takes. */
    uint64_t nextFrame() const { return (q_.size() + s0_) / plan_->symbols; }
    uint32_t nextSymbol() const { return static_cast<uint32_t>((q_.size() + s0_) % plan_->symbols); }
    int64_t  nextStart() const { return symbolStart(nextFrame(), nextSymbol()); }

    /** Read the next symbol in stream order from the Ls samples that begin at
     *  F0 + nextStart(), and return its values referenced to the model. */
    PilotValues read(const ComplexSample* samples);

    /** The two halves of read(), for readers that share a transform. transform()
     *  gives the pilot bins of the N samples at `window`, the carrier offset
     *  turned out as if the first of them were sample `first` of a count the
     *  caller keeps (read() counts from F0, so `first` is nextStart() plus the
     *  prefix). accept() stores such values as the next symbol, its window taken
     *  to be the one at nextStart(), and returns them referenced to the model.
     *  A constant difference between two counts turns every value alike and
     *  changes nothing the pair products, the boundary products, or the timing
     *  read. */
    PilotValues transform(const ComplexSample* window, int64_t first);
    PilotValues accept(const PilotValues& values);

    size_t symbolsRead() const { return q_.size(); }
    size_t framesRead() const { return (q_.size() + s0_) / plan_->symbols; }   ///< frames completed, frame 0 included

    /** The FFT values of a stored symbol, and the same referenced to the model
     *  as it is now. Throw std::out_of_range for a symbol not read. */
    const PilotValues& raw(uint64_t frame, uint32_t s) const;
    PilotValues        referenced(uint64_t frame, uint32_t s) const;
    /** Every stored symbol referenced to the model as it is now, frame by
     *  frame; the first (s0 > 0) and the last may be partial. */
    std::vector<std::vector<PilotValues>> referencedFrames() const;

    /** Pilot timing over every stored symbol, once the word and the counter of
     *  frame 0 are known. */
    AirPilotTiming timing(uint8_t word, uint32_t frame0_counter, double near_bd = 0.0, double reach = 0.0) const;

    /** The stored symbol, in stream order, from which on the pilots carry this
     *  word and counter; 0 unless the ones before it plainly do not. An attempt
     *  opened at a late look begins before a station that has just come on.
     *  Symbols of digital silence carry nothing. */
    size_t signalFrom(uint8_t word, uint32_t frame0_counter) const;

private:
    size_t      index(uint64_t frame, uint32_t s) const;
    uint64_t    preamblesBefore(uint64_t frame) const {
        if (p_pre_ == 0 || without_) return 0;
        uint64_t n = (frame + frame_in_interval_) / p_pre_;
        for (const uint64_t f : absent_) n -= f <= frame;
        return n;
    }
    double      model(uint64_t j) const { return rate_ * static_cast<double>(j); }
    PilotValues referencedAt(size_t i) const;
    const std::vector<PilotValues>& stripped(uint8_t word, uint32_t frame0_counter) const;   ///< every stored symbol, its signs taken off
    uint64_t    numberAt(size_t i) const;

    std::shared_ptr<const AirPilotPlan> plan_;
    std::vector<size_t> pilot_bins_;
    std::vector<double> pilot_value_sign_;
    size_t   fft_size_, cp_, sym_len_;
    double   sample_rate_;
    uint32_t p_pre_, pre_symbols_;
    uint32_t s0_ = 0, frame_in_interval_ = 0;
    bool     without_ = false;          ///< read as a stream without preambles, whatever P_pre is
    std::vector<uint64_t> absent_;      ///< frames whose preamble was not sent
    double   f_read_ = 0.0, c_app_ = 0.0, rate_ = 0.0;
    std::unique_ptr<FFTEngine> fft_;
    ComplexBuf in_, out_;
    std::vector<PilotValues> q_;   ///< raw, in stream order
    std::vector<int64_t>     u_;   ///< window move of each stored symbol
    bool           hold_loud_ = false, rescaled_ = false;
    AirLoudSymbols loud_;          ///< of the symbols in q_
    /// stripped() of the symbols so far and their timing, good while the word,
    /// the counter, and the rate stay the same.
    struct Stripped {
        bool     any = false;
        uint8_t  word = 0;
        uint32_t counter = 0;
        double   rate = 0.0;
        std::vector<PilotValues> v;
        AirPilotTimer timer;
    };
    mutable Stripped stripped_;
};

} // namespace gw
