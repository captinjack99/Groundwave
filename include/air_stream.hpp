/**
 * @file air_stream.hpp
 * @brief The broadcast stream encoder and decoder of the stream air
 *        interface: packets to the data cells of frame after frame, and the
 *        data cells of frame after frame back to packets. Cells only: no
 *        OFDM, no pilots, no preamble, no carrier.
 *
 * The layer joins the frame arithmetic (air_frame.hpp), the codeword codec
 * (air_codeword.hpp), the two interleavers (air_interleave.hpp), and the
 * impulse detector (air_detector.hpp) to the packet layer of link_modes.hpp.
 *
 * Numbering
 *   frame counter f   0 .. 63, the frame's place in its superframe.
 *   superframe Z      a count the caller keeps. At the encoder it is whatever
 *                     the caller starts with (the number only labels frames).
 *                     At the decoder it is relative to the caller's own start:
 *                     the superframe of the first frame fed is any number the
 *                     caller likes, and it rises by one at every wrap of f,
 *                     also across frames that never came. `setMode` uses the
 *                     same numbers.
 *   absolute frame    A = Z x 64 + f; the stream cell index of cell (s, d) of a
 *                     frame is Q = (A S + s) D + d.
 *
 * Restart periods, the codeword grid, and the tails are those of air_frame.hpp.
 * A codeword (a "unit" below) is a full word, or the shortened tail word, and
 * carries the repetition cells that follow it: the last full word before a
 * repeated tail, or the shortened word.
 *
 * Memory and allocation (encoder and decoder alike)
 *   Allocated when the object is built, and again when a mode change is
 *   scheduled (the new mode's codec, its tables, and its interleaver ring), so
 *   schedule a change ahead of the frame it applies to:
 *     the codec of each mode (LDPC encoder and decoder, outer code, mapper),
 *     one cell buffer of up to two codewords, one frame of cells, flags and
 *     variances, the container buffer, a block buffer pair (dense modes) of
 *     the longest block with its permutations, and one ring of D_il + 1 cells
 *     for each convolutional (B_c, P) pair in use.
 *   After that a call allocates nothing, with these exceptions (all in code the
 *   layer calls and does not own): the filler cell sequence is built per call
 *   in a frame that holds filler (start-up frames, the frames of a flush, and
 *   frames before the first block of a mid-superframe start); the codec's
 *   decoder and outer-code calls may allocate; the
 *   detector keeps its symbol history in a deque that grows by chunks until the
 *   layer releases old symbols; a period whose length or mode was not
 *   scheduled builds its tables when first met.
 */
#pragma once

#include "air_codeword.hpp"
#include "air_detector.hpp"
#include "air_frame.hpp"
#include "air_interleave.hpp"
#include "link_modes.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

/** What both ends are configured with. */
struct AirStreamConfig {
    AirPlan  plan;                       ///< the numerology (D from the real allocation)
    uint8_t  mode = 48;                  ///< the mode of the first superframe
    uint32_t interleaver_seed = kAirDefaultInterleaverSeed;
    bool     preamble_restarts = kAirPreambleRestarts;
    uint32_t P_pre = 1;                  ///< frames between preambles; read only with `preamble_restarts`
    /** 0 for a uniform stream or the strong layer of a layered mode, 1 for the
     *  weak layer. A weak stream's codeword indices and filler index have 0x8000
     *  added, so that two layers with nothing to say do not send equal bits
     *  (which would put every cell on a corner and raise the power). */
    uint8_t  layer = 0;
};

/** The interleaver seed of the weak layer's stream. */
inline uint32_t airWeakLayerSeed(uint32_t interleaver_seed) { return mix32(interleaver_seed, 1, 0x4C50u); }

// =========================================================================
// Encoder
// =========================================================================

struct AirStreamEncoderStats {
    uint64_t frames = 0;             ///< frames emitted
    uint64_t containers = 0;         ///< containers pulled from the packetizer
    uint64_t container_bytes = 0;    ///< their sizes, header and CRC included (6 bytes a container)
    uint64_t filler_cells = 0;       ///< cells on the air that carry filler
    uint64_t flush_cells = 0;        ///< input cells given up to flushes (sum of D_il over flushes)
};

class AirStreamEncoder {
public:
    explicit AirStreamEncoder(const AirStreamConfig& cfg);
    ~AirStreamEncoder();
    AirStreamEncoder(const AirStreamEncoder&) = delete;
    AirStreamEncoder& operator=(const AirStreamEncoder&) = delete;

    /** False when the plan, mode, or restart choice is refused; `reason()` says why. */
    bool ok() const;
    const std::string& reason() const;
    const AirFrame& frame() const;

    /** The first frame to emit is frame `f` of superframe `Z`. A start inside a
     *  period sends filler up to the first codeword (robust mode) or block
     *  (dense mode) the grid allows; the container sequence starts at 0 and
     *  the codeword numbers are the grid's. Call before the first
     *  `emitFrame`; calling again restarts the stream there, dropping what was
     *  pulled and not yet sent, and any scheduled mode change.
     *  A restart keeps the mode in force at the time, which is the mode of the
     *  frame that was next (the configuration's before the first start), and it
     *  does not clear the statistics. */
    bool start(uint64_t Z, uint32_t f);

    /** As above, in `mode`, whatever ran before. False (nothing changed,
     *  `reason()` says why) for a refused mode. Allocates the mode's tables if
     *  it was not used before. */
    bool start(uint64_t Z, uint32_t f, uint8_t mode);

    /** A mode change takes effect only at an f = 0, and only at one whose
     *  preceding superframe has not been laid out yet (its last period has not
     *  started), because a robust mode's last period is shortened by the
     *  flush. Returns the superframe `Z_effective` whose first frame carries
     *  the new mode: the one after the next frame's superframe when that
     *  superframe's last period has not started, else the one after. False
     *  (nothing scheduled) when a change is already scheduled, the mode is
     *  refused, or `start` has not been called. Allocates the new mode's
     *  tables. */
    bool scheduleModeChange(uint8_t mode, uint64_t& Z_effective);

    /** The scheduled change can still be taken back: the last period before its
     *  superframe, whose length the change decides, has not been laid out. */
    bool canCancelModeChange() const;
    /** Takes it back: the frames are those of a stream it was never scheduled
     *  on. False (nothing changed) unless canCancelModeChange(). */
    bool cancelModeChange();

    /** No frame of superframe `Z_end` or later will be emitted: a robust mode's
     *  last period before it is shortened by the flush, so that everything sent
     *  arrives. False (nothing changed) before `start`, or when the last period
     *  before `Z_end` has already been laid out. `start` forgets the end. */
    bool scheduleEnd(uint64_t Z_end);
    /** Forgets the end, unless the last period before it has been laid out. */
    bool cancelEnd();

    /** Write the S x D data cells of frame `f` of superframe `Z` to `out`. The
     *  frame must be the one after the last emitted. Containers come from
     *  `src` as codewords are built. False (nothing written) for another
     *  frame, a frame before `start`, or a period the layer refuses. */
    bool emitFrame(uint64_t Z, uint32_t f, LinkPacketizer& src, ComplexSample* out);

    /** The container payload bytes (container size less 6) the next `emitFrame`
     *  takes from its packetizer: the room it offers, whatever is queued. 0 is
     *  usual on low-rate modes, and is also the answer before `start`. Changes
     *  nothing and allocates nothing. */
    size_t nextFramePayloadBytes() const;

    /** As above, less what the service message of `src` takes of it, waiting
     *  or already started: the room left for the queued packets. */
    size_t nextFramePayloadBytes(const LinkPacketizer& src) const;

    /** The frames still to be emitted until a receiver has every packet byte
     *  pulled so far: on robust modes through the whole interleaver delay and a
     *  repeated tail, on dense modes through the end of the block. Containers
     *  that took nothing from the queue do not count. 0 when nothing is
     *  outstanding, and after `start`. */
    size_t framesUntilSent() const;

    /** The frame `emitFrame` expects next. */
    uint64_t nextSuperframe() const;
    uint32_t nextFrame() const;
    /** The mode of the next frame, also just before the first frame of a change. */
    uint8_t  currentMode() const;
    /** The container sequence number the next container takes. */
    uint8_t  sequence() const;
    const AirStreamEncoderStats& stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Decoder
// =========================================================================

/** What one `feedFrame` call did. A codeword is "completed" when its last cell
 *  arrived (on a robust mode, left the de-interleaver). */
struct AirStreamFrameReport {
    bool     accepted = false;      ///< the frame was taken (false: out of order, wrong size, or the layer refused it)
    uint32_t completed = 0;         ///< codewords completed in this call (decoded + failed + lost)
    uint32_t decoded = 0;           ///< accepted: outer code and container CRC-32 passed
    uint32_t failed = 0;            ///< decode attempted and rejected
    uint32_t lost = 0;              ///< not decoded: a cell never came (a gap); reported lost by count
    uint32_t blocks_completed = 0;  ///< interleaver blocks completed (dense modes)
    uint32_t frames_missing = 0;    ///< frames between the previous frame and this one that never came
    uint32_t reported_lost = 0;     ///< containers the depacketizer was told are lost in this call
    int64_t  first_codeword = -1;   ///< index of the first codeword completed since the start (-1 until one)
};

struct AirStreamDecoderStats {
    uint64_t frames = 0;
    uint64_t frames_missing = 0;
    uint64_t completed = 0, decoded = 0, failed = 0, lost = 0;
    uint64_t reported_lost = 0;
    /** The first codeword the decoder completed since its start: its index in
     *  its period, the period's restart frame (absolute), and the stream cell
     *  index of its first cell. -1 / 0 until there is one. */
    int64_t  first_index = -1;
    uint64_t first_period_frame = 0;
    uint64_t first_start_cell = 0;
    /** Detector states applied to codeword cells (counts of cells). */
    uint64_t cells_impulse = 0, cells_rescaled = 0, cells_erased = 0;
};

class AirStreamDecoder {
public:
    explicit AirStreamDecoder(const AirStreamConfig& cfg);
    ~AirStreamDecoder();
    AirStreamDecoder(const AirStreamDecoder&) = delete;
    AirStreamDecoder& operator=(const AirStreamDecoder&) = delete;

    bool ok() const;
    const std::string& reason() const;
    const AirFrame& frame() const;

    /** The mode of every superframe from `Z_from` on (until another call says
     *  otherwise). The mode of the first superframe is the configuration's. A
     *  robust mode's last period before a change is shortened by the flush, so
     *  the call may come any time before the last codeword of that period
     *  begins, also inside the superframe before `Z_from`; the running period
     *  is then laid out again. A later call leaves the decoder with the wrong
     *  grid for the end of that period (its codewords fail or are reported
     *  lost). Allocates the mode's tables.
     *  False for a refused mode, or a `Z_from` below one already given. */
    bool setMode(uint64_t Z_from, uint8_t mode);

    // --- For a layered decoder, which holds two of these ----------------------

    /** As setMode, and `layered` says that the containers of those superframes
     *  are of a layered mode (the depacketizer then takes all four flags). */
    bool setMode(uint64_t Z_from, uint8_t mode, bool layered);

    /** The stream ends before superframe `Z_from`: its last period is shortened
     *  by the flush, and no frame from `Z_from` on is fed. */
    bool endStream(uint64_t Z_from);

    /** reset(), with `mode` as the mode of the tune-in that follows. Allocates
     *  nothing when `mode` was prepared. */
    bool restart(uint8_t mode);

    /** Build the tables of `mode` now. */
    bool prepareMode(uint8_t mode);

    /** The cells of the frames fed from now on have been judged by the
     *  caller's detector: this object's detector does not take them. */
    void setCellsJudged(bool judged);

    /** Weak layer (`AirStreamConfig::layer` 1): how far the layer is from
     *  failing, 0 to 1, from the mean posterior magnitude of the last 8
     *  codewords decoded or failed. 0 before the first. */
    float confidence() const;

    /** The detector runs on robust modes (default on). Off: cells go to the
     *  decoder as received. */
    void setDetectorEnabled(bool on);
    bool detectorEnabled() const;

    /** A codeword with a cell that never came (a gap, or the frames before
     *  the tune-in) is reported lost without a decode (default). On: it is
     *  decoded with those cells erased and lost only if that fails. Blocks and
     *  codewords that started before the first frame fed are never decoded. */
    void setDecodeWithErasures(bool on);

    /** Take the S x D equalized cells and noise variances of frame `f` of
     *  superframe `Z`. Frames come in increasing order (A = Z x 64 + f);
     *  frames skipped between two calls are the caller's gap: the layer treats
     *  their cells as never received, and tells `sink` the exact number of
     *  codewords lost. The first call is the tune-in: the layer starts with the
     *  first codeword (robust mode) or block (dense mode) whose first cell is
     *  at or after the first cell fed, and waits for a whole one (the grid
     *  rule: a codeword caught in part is lost). Frames kept from before the
     *  mode was known are fed first, in order, after `setMode`. A variance that
     *  is not finite or not above 0 marks an erased cell. */
    AirStreamFrameReport feedFrame(uint64_t Z, uint32_t f, const ComplexSample* cells,
                                   const float* noise_var, LinkDepacketizer& sink);

    /** Forget the stream and every mode change told: the next `feedFrame` is a
     *  tune-in in the configuration's mode. Nothing is reported to a
     *  depacketizer. */
    void reset();

    /** The detector's causal result for stream symbol `symbol` (absolute frame
     *  x S + s). `feedFrame` gives the detector a whole frame at once, so the
     *  result is known only after the frame that holds the symbol was fed: too
     *  late for an equalizer that needs it while the symbol is fresh. False
     *  when no detector is running or the symbol is not held. */
    bool provisional(uint64_t symbol, AirDetResult& out) const;

    const AirStreamDecoderStats& stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Layered modes
// =========================================================================
//
// One encoder and one decoder for every mode of the table. In a uniform mode
// they are the plain stream; in a layered mode two streams, each in its base
// mode, share the cells (layer_cells.hpp). The strong stream runs all the time.
// The weak stream starts with a layered superframe like a new transmitter, and
// ends, with its flush, before a uniform one. Modes change at a superframe
// boundary, between any two modes.

class AirLayeredEncoder {
public:
    /** `cfg.mode` may be any mode, layered or uniform; `cfg.layer` is not read. */
    explicit AirLayeredEncoder(const AirStreamConfig& cfg);
    ~AirLayeredEncoder();
    AirLayeredEncoder(const AirLayeredEncoder&) = delete;
    AirLayeredEncoder& operator=(const AirLayeredEncoder&) = delete;

    bool ok() const;
    const std::string& reason() const;
    const AirFrame& frame() const;

    /** As AirStreamEncoder::start, for both layers. */
    bool start(uint64_t Z, uint32_t f);
    bool start(uint64_t Z, uint32_t f, uint8_t mode);

    /** As AirStreamEncoder::scheduleModeChange. */
    bool scheduleModeChange(uint8_t mode, uint64_t& Z_effective);
    /** As in AirStreamEncoder, for both layers. */
    bool canCancelModeChange() const;
    bool cancelModeChange();

    /** As AirStreamEncoder::emitFrame. `weak` is read only in a layered mode. */
    bool emitFrame(uint64_t Z, uint32_t f, LinkPacketizer& strong, LinkPacketizer& weak,
                   ComplexSample* out);

    uint8_t currentMode() const;                 ///< mode of the next frame
    bool    layered() const;                     ///< the next frame is layered

    /** The two streams, for their payload room, sequence, and statistics. The
     *  weak one is null until a layered mode has been used. Its figures mean
     *  something only while `layered()` is true. */
    const AirStreamEncoder& strong() const;
    const AirStreamEncoder* weak() const;

    /** Frames still to be emitted until a receiver has every packet byte of
     *  either layer pulled so far. */
    size_t framesUntilSent() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct AirLayeredFrameReport {
    bool     accepted = false;           ///< as AirStreamFrameReport::accepted, of the strong stream
    bool     layered = false;            ///< the frame's mode is layered
    AirStreamFrameReport strong;         ///< the only one that counts for lock
    AirStreamFrameReport weak;           ///< all zero outside layered frames and a layer's end
    float    weak_confidence = 0.f;      ///< AirStreamDecoder::confidence() of the weak layer
};

class AirLayeredDecoder {
public:
    explicit AirLayeredDecoder(const AirStreamConfig& cfg);
    ~AirLayeredDecoder();
    AirLayeredDecoder(const AirLayeredDecoder&) = delete;
    AirLayeredDecoder& operator=(const AirLayeredDecoder&) = delete;

    bool ok() const;
    const std::string& reason() const;
    const AirFrame& frame() const;

    /** As AirStreamDecoder::setMode. */
    bool setMode(uint64_t Z_from, uint8_t mode);
    /** One detector judges the received cells, before the split. */
    void setDetectorEnabled(bool on);
    void setDecodeWithErasures(bool on);
    /** False: the weak layer is not decoded and nothing is said of it. For a
     *  caller that asks only whether the strong layer decodes. Takes effect at
     *  the next reset(). On by default. */
    void setWeakWanted(bool on);
    void reset();

    /** As AirStreamDecoder::feedFrame. Packets of the two layers come out of
     *  `strong` and `weak`; the weak one is told of a stream break when its
     *  layer ends. No memory is allocated here. */
    AirLayeredFrameReport feedFrame(uint64_t Z, uint32_t f, const ComplexSample* cells,
                                    const float* noise_var, LinkDepacketizer& strong,
                                    LinkDepacketizer& weak);

    bool provisional(uint64_t symbol, AirDetResult& out) const;

    const AirStreamDecoderStats& strongStats() const;
    /** All zero until a layered mode has been used. */
    const AirStreamDecoderStats& weakStats() const;
    /** Cells the shared detector changed in layered frames. */
    uint64_t layeredCellsJudged() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gw
