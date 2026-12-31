/**
 * @file app_state.hpp
 * @brief Application state — shared data between DSP engine and GUI
 *
 * AppState is the single source of truth for all runtime configuration,
 * live measurements, and persistent preset data. It is designed to be
 * updated by the DSP/audio thread and read by the GUI thread; callers
 * must hold the mutex when modifying shared fields.
 *
 * Preset system: 8 named slots, each storing a complete modem config.
 * Alarm system:  per-parameter thresholds; updateAlarms() checks stats.
 */

#pragma once

#include "types.hpp"
#include "band_plan.hpp"
#include "routing.hpp"
#include "soundcard_modem.hpp"
#include "multi_stream.hpp"
#include "service_descriptor.hpp"
#include "ldpc.hpp"
#include "reed_solomon.hpp"
#include <algorithm>
#include <array>
#include <string>
#include <vector>
#include <algorithm>
#include <mutex>
#include <chrono>
#include <cstring>
#include <cmath>
#include <optional>

namespace gw {

// =========================================================================
// Preset Configuration
// =========================================================================

static constexpr size_t NUM_PRESETS = 13;
/** The empty slot a user saves their own setting to. */
static constexpr int kCustomPresetSlot = 7;

/** A modem setting a user can load by name. */
struct PresetConfig {
    char        name[64]     = "Untitled";
    bool        valid        = false;
    OFDMParams  ofdm;
    FrameParams frame;
    ModemConfig modem;
    /// The streams saved with two channels, one bit each (saveToPreset). A
    /// layered mode makes every stream of carrier 1 stereo without it.
    uint32_t    stereo_streams = 0;

    void setName(const char* n) {
        // UTF-8: a name too long is cut between letters, never inside one.
        size_t len = std::strlen(n);
        if (len > sizeof(name) - 1) {
            len = sizeof(name) - 1;
            while (len > 0 && (static_cast<unsigned char>(n[len]) & 0xC0) == 0x80) --len;
        }
        std::memcpy(name, n, len);
        name[len] = '\0';
    }
    std::string getName() const { return std::string(name); }
};

/** Set a preset's occupied bandwidth.
 *
 *  Both fields must move together: ModemConfig::signal_bw sizes the TX/RX
 *  LPFs and is what the passband validity check uses, while
 *  OFDMParams::target_bw_hz is what the guard-band calculation reads to keep
 *  the active subcarriers inside that window (AudioEngine::syncConfig
 *  mirrors one into the other on every sync).
 *
 *  Every factory slot carries a real bandwidth that fits inside (0, Nyquist)
 *  around its center frequency. A signal_bw of 0 means automatic, which the
 *  engine, the tools, and the configuration loader all resolve with
 *  autoSignalBandwidthHz().
 */
inline void setPresetBandwidth(PresetConfig& p, float bw_hz) {
    p.modem.signal_bw   = bw_hz;
    p.ofdm.target_bw_hz = bw_hz;
}

/** Built-in factory presets */
inline void initFactoryPresets(std::array<PresetConfig, NUM_PRESETS>& presets) {
    // 0 — Robust (narrowband, BPSK, strong FEC)
    {
        auto& p = presets[0];
        p.setName("Robust");
        p.valid = true;
        p.ofdm.fft_size       = 256;
        p.ofdm.modulation     = Modulation::BPSK;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_4;
        p.frame.fec_rate      = FECRate::Rate_1_4;
        p.modem.center_freq   = 12000.f;
        p.modem.sample_rate   = 48000;
        setPresetBandwidth(p, 8000.f);    // 41 carriers, 8.0-16.0 kHz
    }
    // 1 — Standard (QPSK 1/2, default params)
    {
        auto& p = presets[1];
        p.setName("Standard");
        p.valid = true;
        p.ofdm.fft_size       = 256;
        p.ofdm.modulation     = Modulation::QPSK;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_8;
        p.frame.fec_rate      = FECRate::Rate_1_2;
        p.modem.center_freq   = 12000.f;
        p.modem.sample_rate   = 48000;
        setPresetBandwidth(p, 16000.f);   // 85 carriers, 4.0-20.0 kHz
    }
    // 2 — HD Audio (QAM16 3/4)
    {
        auto& p = presets[2];
        p.setName("HD Audio");
        p.valid = true;
        p.ofdm.fft_size       = 512;
        p.ofdm.modulation     = Modulation::QAM16;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_8;
        p.frame.fec_rate      = FECRate::Rate_3_4;
        p.modem.center_freq   = 12000.f;
        p.modem.sample_rate   = 48000;
        setPresetBandwidth(p, 16000.f);   // 169 carriers, 4.0-20.0 kHz
    }
    // 3 — High Capacity (QAM64 4/5)
    {
        auto& p = presets[3];
        p.setName("High Capacity");
        p.valid = true;
        p.ofdm.fft_size       = 1024;
        p.ofdm.modulation     = Modulation::QAM64;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_16;
        p.frame.fec_rate      = FECRate::Rate_4_5;
        p.modem.center_freq   = 12000.f;
        p.modem.sample_rate   = 48000;
        setPresetBandwidth(p, 20000.f);   // 425 carriers, 2.0-22.0 kHz
    }
    // 4 — Ultra HD (QAM256 8/9, 96kHz)
    {
        auto& p = presets[4];
        p.setName("Ultra HD");
        p.valid = true;
        p.ofdm.fft_size       = 2048;
        p.ofdm.modulation     = Modulation::QAM256;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_32;
        p.ofdm.sample_rate    = 96000;
        p.frame.fec_rate      = FECRate::Rate_8_9;
        p.modem.sample_rate   = 96000;
        p.modem.center_freq   = 24000.f;
        setPresetBandwidth(p, 40000.f);   // 853 carriers, 4.0-44.0 kHz
    }
    // 5 — Broadcast Studio (QAM1024, 192kHz, 9/10 FEC)
    {
        auto& p = presets[5];
        p.setName("Broadcast Studio");
        p.valid = true;
        p.ofdm.fft_size       = 4096;
        p.ofdm.modulation     = Modulation::QAM1024;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_32;
        p.ofdm.sample_rate    = 192000;
        p.frame.fec_rate      = FECRate::Rate_9_10;
        p.modem.sample_rate   = 192000;
        p.modem.center_freq   = 48000.f;
        setPresetBandwidth(p, 80000.f);   // 1705 carriers, 8.0-88.0 kHz
    }
    // 6 — Emergency (BPSK 1/4, max robustness)
    {
        auto& p = presets[6];
        p.setName("Emergency");
        p.valid = true;
        p.ofdm.fft_size       = 512;
        p.ofdm.modulation     = Modulation::BPSK;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_4;
        p.frame.fec_rate      = FECRate::Rate_1_4;
        p.modem.center_freq   = 12000.f;
        p.modem.sample_rate   = 48000;
        setPresetBandwidth(p, 6000.f);    // 63 carriers, 9.0-15.0 kHz
    }
    // 7 — Custom (empty, user-editable)
    {
        auto& p = presets[7];
        p.setName("Custom");
        p.valid = false;
        // Not applied while invalid, but keep the geometry coherent for the
        // moment the user saves over this slot.
        setPresetBandwidth(p, 16000.f);
    }
    // 8 to 12: stereo on two layers (link mode 60, Mid 2/3 + Side 2/3). A
    // weak signal gives the program in mono, a stronger one gives stereo.
    // The pair below is what switching stereo off leaves.
    const auto stereo = [&presets](int slot, const char* name, uint32_t device_rate,
                                   uint32_t ofdm_rate, uint16_t fft, float center_hz,
                                   float bw_hz) {
        auto& p = presets[static_cast<size_t>(slot)];
        p.setName(name);
        p.valid = true;
        p.ofdm.fft_size       = fft;
        p.ofdm.modulation     = Modulation::QPSK;
        p.ofdm.cyclic_prefix  = CyclicPrefix::CP_1_8;
        p.ofdm.sample_rate    = ofdm_rate;
        p.frame.fec_rate      = FECRate::Rate_1_2;
        p.frame.layered_mode  = 60;
        p.modem.sample_rate   = device_rate;
        p.modem.center_freq   = center_hz;
        setPresetBandwidth(p, bw_hz);
    };
    // Mid and Side kb/s: 13.8 each, 35.5 each, and 30.8 each.
    stereo(8,  "Stereo Voice",         48000,  48000, 256, 12000.f, 16000.f);
    stereo(9,  "Stereo Music",         96000,  96000, 512, 24000.f, 40000.f);
    stereo(10, "Stereo FM Super-Wide", 192000, 48000, 512, 78250.f, 34500.f);
    // The most the FCC allows a station that keeps its own stereo and RDS, and
    // one whose program is mono.
    stereo(11, "Stereo FM 61 to 99 kHz", 384000, 48000, 512, 79950.f, 37800.f);
    stereo(12, "Stereo FM 20 to 99 kHz (mono station)", 384000, 96000, 1024, 59500.f, 78400.f);
}

// =========================================================================
// Carriers
// =========================================================================

/** Second carrier of a two-carrier configuration.
 *
 *  Carrier 1 is not a CarrierState: it stays in AppState::ofdm,
 *  AppState::frame and AppState::modem.center_freq (with AppState::plan1
 *  when its numerology came from a band plan), so every existing reader keeps
 *  working. A CarrierState carries the same things for carrier 2, with the
 *  same meaning of each field:
 *    - ofdm: the numerology. ofdm.sample_rate is the carrier's OFDM rate (for a
 *      planned carrier, the device rate over the plan's decimation);
 *      ofdm.modulation is the constellation of the transmit mode.
 *    - frame: fec_rate (the code rate of the transmit mode) and
 *      preamble_interval. The link mode index is
 *      linkModeIndex(ofdm.modulation, frame.fec_rate) (link_modes.hpp), -1
 *      when the mode table has none; consumers refuse that loudly.
 *    - center_hz: tuned center at the device (RealIF) or 0 (IQPair).
 *    - plan: when set, ofdm (fft_size, cp_samples, sample_rate, explicit_runs,
 *      pilot_spacing, pilot_boost_db, dc_null, guards 0) and center_hz were
 *      derived from it by derivePlan() at the device rate, and the plan is
 *      what gets saved. Unset = guard-based numerology, saved field by field.
 *
 *  Streams: stream_mask selects, by bit (bit i = AppState::stream_configs[i]),
 *  the streams that ride this carrier. Carrier 1 carries every enabled stream
 *  not named here (AppState::carrier1StreamMask()), so a stream is on exactly
 *  one carrier.
 *
 *  Not persisted when disabled: a carrier-2 entry exists in a saved file only
 *  while enabled is true. */
struct CarrierState {
    bool        enabled   = false;
    OFDMParams  ofdm;
    FrameParams frame;
    double      center_hz = 12000.0;
    uint32_t    stream_mask = 0;
    std::optional<CarrierSpec> plan;
    ChannelRoute tx_route;                 ///< device channels it transmits on; default real(0)
    ChannelRoute rx_route;                 ///< device channels it receives from; default real(0)
    /// Percent of the station's reference this carrier is set to; 0 = the
    /// level comes from the transmit gain, as before routes existed.
    double       injection_percent = 0.0;
};

/** Device channels, pass-through, and the capture side's fixed gain. */
struct RoutingSettings {
    /// 0 and 0 = the device is opened as before (one mixed capture channel,
    /// mono duplicated on playback); every route must then be real(0) and
    /// there is no pass-through.
    uint16_t capture_channels  = 0;
    uint16_t playback_channels = 0;
    std::vector<PassThroughEntry> pass_through;
};

/** Pilot reference, spectrum check, and calibration tone. */
struct CalibrationSettings {
    double pilot_injection_percent = 0.0;   ///< station's pilot injection; 0 = no pilot reference
    double pilot_hz                = 19000.0;
    bool   spectrum_check          = true;  ///< before key-up, when a pass-through exists
    double spectrum_check_s        = 2.0;
    double tone_level_dbfs_peak    = -20.0;
    double full_scale_volts_peak   = 0.0;   ///< display only; 0 = unknown
};

// =========================================================================
// Alarm System
// =========================================================================

struct AlarmThresholds {
    float snr_low_db    =  6.0f;  ///< Alarm when SNR falls below this
    float ber_high      =  1e-3f; ///< Alarm when BER exceeds this
    float evm_high_pct  = 30.0f;  ///< Alarm when EVM% exceeds this
    float level_low_db  = -60.0f; ///< Alarm when the RX level at the converter is below this
    float level_high_db =  -3.0f; ///< Alarm when the RX level at the converter is above this
    float agc_ripple_db =  6.0f;  ///< Alarm when AGC ripple exceeds this (pumping)
    bool  alarm_sync_loss   = true;
    bool  alarm_audio_clip  = true;
    bool  alarm_agc_pump    = true;  ///< Enable AGC-pumping alarm
};

struct AlarmEvent {
    using Clock = std::chrono::steady_clock;
    enum class Type : uint8_t {
        SNR_LOW, BER_HIGH, EVM_HIGH, SYNC_LOST, AUDIO_CLIP,
        LEVEL_LOW, LEVEL_HIGH, ALARM_CLEAR
    };
    Type        type;
    float       value;
    Clock::time_point timestamp;
    bool        active;

    const char* typeName() const {
        switch (type) {
            case Type::SNR_LOW:    return "SNR Low";
            case Type::BER_HIGH:   return "BER High";
            case Type::EVM_HIGH:   return "EVM High";
            case Type::SYNC_LOST:  return "Sync Lost";
            case Type::AUDIO_CLIP: return "Audio Clip";
            case Type::LEVEL_LOW:  return "Level Low";
            case Type::LEVEL_HIGH: return "Level High";
            case Type::ALARM_CLEAR:return "Alarm Clear";
            default: return "Unknown";
        }
    }
};

struct AlarmStatus {
    bool snr_low      = false;
    bool ber_high     = false;
    bool evm_high     = false;
    bool sync_lost    = false;
    bool audio_clipped = false;
    bool level_low    = false;
    bool level_high   = false;
    bool agc_pumping  = false;   ///< AGC ripple exceeds threshold
    bool muted        = false;   ///< Alarm output muted (but still tracked)

    bool anyActive() const {
        return snr_low || ber_high || evm_high ||
               sync_lost || audio_clipped || level_low || level_high ||
               agc_pumping;
    }

    /** Overall alarm severity: 0=ok, 1=warning, 2=critical */
    int severity() const {
        if (sync_lost || audio_clipped || level_high) return 2;
        if (snr_low || ber_high || evm_high || level_low ||
            agc_pumping) return 1;
        return 0;
    }
};

static constexpr size_t ALARM_LOG_SIZE = 64;

// =========================================================================
// Spectrum / Waterfall Data
// =========================================================================

static constexpr size_t SPECTRUM_BINS    = 512;  ///< Display resolution
static constexpr size_t WATERFALL_ROWS   = 128;  ///< History lines

struct SpectrumData {
    std::array<float, SPECTRUM_BINS> freqs_hz  = {};
    std::array<float, SPECTRUM_BINS> power_db  = {};
    // Count of analyzer updates (= waterfall rows pushed to the display). The
    // SpectrumWidget owns the actual scrolling waterfall image and builds each
    // row from `power_db`, so no full history buffer is kept here — the old
    // SPECTRUM_BINS×WATERFALL_ROWS array was 256 KB of never-rendered dead
    // state refilled every frame. This counter is the one signal
    // consumers (and tests) need: that fresh spectrum frames are arriving.
    size_t  waterfall_write_row = 0;
    float   peak_db      = -80.f;
    float   noise_floor  = -80.f;
    float   sample_rate  = 48000.f;

    void initFreqs(float sr) {
        sample_rate = sr;
        const float bin_hz = sr / (2.f * static_cast<float>(SPECTRUM_BINS));
        for (size_t i = 0; i < SPECTRUM_BINS; ++i) {
            freqs_hz[i] = static_cast<float>(i) * bin_hz;
        }
    }

    void clear() {
        power_db.fill(-80.f);
        waterfall_write_row = 0;
        peak_db = -80.f;
        noise_floor = -80.f;
    }
};

// =========================================================================
// Constellation Data
// =========================================================================

static constexpr size_t CONSTELLATION_MAX = 2048;

struct ConstellationData {
    std::vector<float> i_vals; ///< In-phase values
    std::vector<float> q_vals; ///< Quadrature values
    size_t write_pos = 0;
    bool   full      = false;

    ConstellationData() {
        i_vals.resize(CONSTELLATION_MAX, 0.f);
        q_vals.resize(CONSTELLATION_MAX, 0.f);
    }

    void push(float i, float q) {
        i_vals[write_pos] = i;
        q_vals[write_pos] = q;
        write_pos = (write_pos + 1) % CONSTELLATION_MAX;
        if (write_pos == 0) full = true;
    }

    void push(const ComplexBuf& syms) {
        for (const auto& s : syms) push(s.real(), s.imag());
    }

    size_t count() const {
        return full ? CONSTELLATION_MAX : write_pos;
    }

    void clear() {
        write_pos = 0;
        full = false;
        std::fill(i_vals.begin(), i_vals.end(), 0.f);
        std::fill(q_vals.begin(), q_vals.end(), 0.f);
    }
};

// =========================================================================
// Level Meters
// =========================================================================

struct LevelMeter {
    static constexpr float PEAK_HOLD_SECS = 2.0f;
    static constexpr float DECAY_DB_PER_SEC = 20.0f;

    float   rms_db      = -60.f;
    float   peak_db     = -60.f;
    float   clip_db     = 0.f;   ///< Full-scale reference
    bool    clipping    = false;
    bool    live        = false;  ///< there is a reading; false at rest
    bool    converter   = true;   ///< the reading is of a converter's samples: false in the
                                  ///< baseband loopback and while an IQ file plays
    using Clock = std::chrono::steady_clock;
    Clock::time_point peak_hold_time = Clock::now();

    void update(float new_rms_db, float dt_sec) {
        update(new_rms_db, dt_sec, new_rms_db >= -0.5f);
    }

    void update(float new_rms_db, float dt_sec, bool is_clipping) {
        rms_db = new_rms_db;
        clipping = is_clipping;
        live = true;
        if (new_rms_db > peak_db) {
            peak_db = new_rms_db;
            peak_hold_time = Clock::now();
        } else {
            auto elapsed = std::chrono::duration<float>(
                Clock::now() - peak_hold_time).count();
            if (elapsed > PEAK_HOLD_SECS) {
                peak_db -= DECAY_DB_PER_SEC * dt_sec;
                if (peak_db < -60.f) peak_db = -60.f;
            }
        }
    }

    /** 0.0 = -60 dBFS, 1.0 = 0 dBFS */
    float normalizedLevel() const {
        return std::max(0.f, (rms_db + 60.f) / 60.f);
    }
    float normalizedPeak() const {
        return std::max(0.f, (peak_db + 60.f) / 60.f);
    }
};

// =========================================================================
// Computed Modem Parameters (derived, not stored)
// =========================================================================

struct ComputedParams {
    size_t active_subcarriers   = 0;
    size_t data_subcarriers     = 0;
    size_t pilot_subcarriers    = 0;
    size_t bits_per_ofdm_sym    = 0;
    float  symbol_duration_ms   = 0.f;
    float  subcarrier_spacing_hz = 0.f;

    /** data_subcarriers x bits / symbol_duration: before any coding. What the
     *  link delivers of it is carrierLinkRate()'s (link_rate.hpp). */
    float  gross_bitrate_bps    = 0.f;

    float  signal_bandwidth_hz  = 0.f;     ///< OFDM-OCCUPIED bandwidth
                                           ///  (active_subcarriers × spacing)
    float  cp_overhead_pct      = 0.f;     ///< CP airtime cost (1/4..1/32)
    float  pilot_overhead_pct   = 0.f;     ///< Pilot subcarrier fraction

    static ComputedParams compute(const OFDMParams& o) {
        ComputedParams c;
        c.subcarrier_spacing_hz = static_cast<float>(
            static_cast<double>(o.sample_rate) / o.fft_size);
        c.symbol_duration_ms = 1000.f * static_cast<float>(o.symbolDuration());

        // Count data / pilot subcarriers EXACTLY as the modem does.
        // carrierCounts() (types.hpp) walks the same activeCarrierRuns() /
        // runPilotOffsets() pair that computeAllocation() uses, so the
        // readout cannot drift from the allocation: the active region is two
        // contiguous runs either side of the DC null, and each run carries a
        // pilot every pilot_spacing carriers PLUS one on its last carrier.
        // A hand-rolled mirror of that rule is what this used to be, and it
        // went stale the moment the allocation changed.
        const CarrierCounts cc = carrierCounts(o);
        c.pilot_subcarriers  = cc.pilots;
        c.data_subcarriers   = cc.data;
        c.active_subcarriers = cc.active;
        c.pilot_overhead_pct = cc.active > 0
            ? 100.f * static_cast<float>(cc.pilots) / static_cast<float>(cc.active)
            : 0.f;

        uint8_t bps = bitsPerSymbol(o.modulation);
        c.bits_per_ofdm_sym  = c.data_subcarriers * bps;

        float sym_dur_s = static_cast<float>(o.symbolDuration());
        // CP overhead: 1 − (fft_size / symbol_length).
        if (sym_dur_s > 0.f) {
            c.gross_bitrate_bps = static_cast<float>(c.bits_per_ofdm_sym) / sym_dur_s;
            float useful_dur = static_cast<float>(o.fft_size) /
                               static_cast<float>(o.sample_rate);
            c.cp_overhead_pct = 100.f * (1.f - useful_dur / sym_dur_s);
        }
        c.signal_bandwidth_hz = c.active_subcarriers * c.subcarrier_spacing_hz;
        return c;
    }
};

// =========================================================================
// Link-budget panel inputs
// =========================================================================

// User-entered link-budget parameters. Owned by AppState so they persist
// across restarts (serialized to config) rather than living only in the
// panel's spinboxes. Defaults mirror the panel's initial widget values.
struct LinkBudgetInputs {
    float tx_power_w    = 1.0f;
    float tx_gain_db    = 0.0f;
    float rx_gain_db    = 0.0f;
    float cable_loss_db = 2.0f;   ///< feedline + connectors, TX+RX total
    float freq_mhz      = 98.0f;
    float tx_height_m   = 30.0f;
    float rx_height_m   = 2.0f;
    int   terrain_idx   = 2;
    float nf_db         = 8.0f;
    float margin_db     = 3.0f;
};

// =========================================================================
// Engine status (what the running DSP chain is ACTUALLY doing)
// =========================================================================

/** What the engine reports for carrier 2. Carrier 1 stays in the
 *  EngineStatus fields and in AppState::stats, so existing readers are
 *  unchanged. */
struct CarrierReadout {
    bool        enabled  = false;   ///< AppState::carrier2.enabled when the engine was built
    bool        running  = false;   ///< its link was built: it transmits and decodes
    std::string note;               ///< restriction in force ("" = none)
    ModemStats  stats;              ///< carrier 2's frames, SNR, EVM, FER, sync state, offsets
    size_t      frame_payload_bytes = 0;
    uint8_t     tx_mode     = 0;    ///< link mode index
    uint32_t    stream_mask = 0;    ///< streams it carries
    float       level_db    = 0.f;  ///< level applied on the summed route
    uint64_t    acquisitions = 0, codewords = 0, codewords_ok = 0;
};

/** What the calibration reference and spectrum check currently say. */
struct CalibrationReadout {
    bool   pilot_valid = false, pilot_present = false;
    double pilot_amplitude_dbfs_peak = -200.0, pilot_hz = 0.0, pilot_snr_db = 0.0;
    double fs_per_percent = 0.0;                 ///< 0 = no reference
    bool   spectrum_checked = false, spectrum_clear = false;
    std::string spectrum_result;                 ///< refusal sentence, or "" when clear
    std::array<double, 2> injection_percent{};   ///< per carrier, as set
    bool   tone_active = false;
};

/** State the engine reports alongside ModemStats: the choices it made or
 *  refused, so the UI can show what is on the air rather than what was
 *  requested. Written by the engine thread under AppState::mtx. */
struct EngineStatus {
    // ---- Outer code on the transmit chain ----
    size_t rs_codewords        = 0;     ///< RS codewords per LDPC payload, 0 = off
    size_t rs_parity_bytes     = 0;     ///< Parity bytes per LDPC payload
    size_t ldpc_payload_bytes  = 0;     ///< LDPC payload capacity, floor(k/8)
    size_t frame_payload_bytes = 0;     ///< Audio bytes one frame can carry

    // ---- Inner decoder on the receive chain ----
    bool        orbgrand_requested = false;
    bool        orbgrand_active    = false;  ///< false when refused for this code
    std::string decoder_note;               ///< why a request was refused ("" = none)

    // ---- Why carrier 1 is not on the air ----
    /// The sentence that refused carrier 1's link, or that holds it off the
    /// air ("" = nothing does). Kept apart from last_notice, which any later
    /// notice replaces.
    std::string link_refusal;

    // ---- Audio loss protection actually embedded, per stream ----
    std::array<std::string, MAX_STREAMS> stream_protection{};
    /// What each stereo stream puts on the air ("Stereo 48.0 kb/s", "Sent as
    /// mono: needs 24 kb/s", "Source is mono"); empty for any other stream.
    std::array<std::string, MAX_STREAMS> stream_sent{};
    /// Opus frames of transmit audio discarded per stream since the last
    /// rebuild: packets the frames had no room for, in bytes or in packet
    /// count (MultiStreamCoordinator::droppedPackets()). Nonzero means the
    /// streams oversubscribe the transport.
    std::array<uint64_t, MAX_STREAMS> stream_dropped_packets{};
    /// The same for the engine's own codec (no stream enabled).
    uint64_t audio_dropped_packets = 0;

    // ---- Transmit pacing and device health ----
    float    tx_queue_ms        = 0.f;  ///< Audio queued ahead of the output device
    uint64_t tx_short_writes    = 0;    ///< Bursts the transmit path could not take whole
    uint64_t capture_overruns   = 0;    ///< Capture frames lost to a full RX ring
    uint64_t playback_underruns = 0;    ///< Output frames zero-filled for want of TX
    uint64_t resyncs_forced     = 0;    ///< Re-acquisitions forced by capture overruns
    /// Radio audio device (the modem's duplex device): 0 = not in use
    /// (loopback), 1 = running, 2 = stopped by the system (unplugged, audio
    /// service restart; the engine retries), 3 = running but the output is
    /// not consuming samples.
    int      radio_audio_state  = 0;
    /// Audio monitor output: 0 = not started (no device requested or engine
    /// stopped), 1 = running, 2 = failed to open or lost.
    int      monitor_state      = 0;

    // ---- Converter filters (real-IF modes; 0 taps in complex loopback) ----
    size_t tx_lpf_taps     = 0;
    size_t rx_lpf_taps     = 0;
    bool   lpf_over_budget = false;

    // ---- Carrier 2 ----
    CarrierReadout carrier2;

    // ---- Calibration and device levels ----
    CalibrationReadout calibration;
    std::vector<float> capture_peak_dbfs;   ///< per capture channel, last tick
    std::vector<float> playback_peak_dbfs;  ///< per playback channel, last tick
    uint64_t capture_clipped_samples = 0;

    // ---- Last user-visible engine message ----
    std::string last_notice;
    uint64_t    notice_seq = 0;             ///< Bumped on every new notice
};

// =========================================================================
// AppState — master application state
// =========================================================================

struct AppState {
    // ---- Configuration (live) ----
    OFDMParams  ofdm;
    FrameParams frame;
    ModemConfig modem;
    /// Share of carrier 1's subcarriers held back for peak reduction (0 = off),
    /// as the engine's setting has it. Not saved in a configuration file.
    float       papr_reserve_fraction = 0.f;
    /// True when the device rate is to be the highest rate the selected
    /// playback and capture devices share (see resolveAutomaticDeviceRate()),
    /// false when modem.sample_rate was chosen by hand or read from a file
    /// that carries no automatic marker. modem.sample_rate always holds the
    /// rate in force: what software loopback runs at, and what the devices
    /// resolved to the last time they were opened. A new state is automatic.
    /// applyPreset() leaves it alone: a preset is numerology, not the device.
    bool device_rate_automatic = true;

    // ---- Carriers ----
    // Carrier 1 is ofdm / frame / modem.center_freq above. When its numerology
    // was derived from a band plan, plan1 holds the plan (the saved form) and
    // ofdm, modem.center_freq hold what derivePlan() made of it at
    // modem.sample_rate. applyPreset() clears plan1: a preset is guard-based.
    std::optional<CarrierSpec> plan1;
    /// Optional second carrier (CarrierState::enabled). See CarrierState.
    CarrierState carrier2;
    /// Carrier 1's routes and injection (carrier 2's are in carrier2).
    /// applyPreset() leaves all of these alone: a preset is numerology, not wiring.
    ChannelRoute carrier1_tx_route;
    ChannelRoute carrier1_rx_route;
    double       carrier1_injection_percent = 0.0;
    RoutingSettings     routing;
    CalibrationSettings calibration;

    // ---- Presets ----
    std::array<PresetConfig, NUM_PRESETS> presets;
    int  active_preset_slot = -1;  ///< -1 = custom (not from preset)
    bool preset_modified    = false;

    // ---- Alarm system ----
    AlarmThresholds  alarm_thresh;
    AlarmStatus      alarm_status;
    std::vector<AlarmEvent> alarm_log; ///< Circular log
    /// Monotonic count of events ever appended to alarm_log. The panel's
    /// change detection compares against this — comparing the list-widget
    /// count to alarm_log.size() froze the log display permanently once
    /// the circular buffer filled (size pinned at ALARM_LOG_SIZE).
    uint64_t alarm_log_revision = 0;

    // ---- Live measurements ----
    ModemStats      stats;
    EngineStatus    engine_status;
    LevelMeter      tx_meter;
    LevelMeter      rx_meter;
    float           agc_gain_db  = 0.f;  ///< RX AGC gain; NaN while an IQ file replaces the input (no AGC in that path)

    // ---- Visualization ----
    SpectrumData    spectrum;
    ConstellationData constellation;

    // ---- TX control ----
    bool  tx_enabled  = false;
    float tx_gain_db  = 0.f;   ///< TX output gain

    // ---- Multi-stream audio configuration (up to MAX_STREAMS) ----
    std::array<StreamConfig, MAX_STREAMS> stream_configs{};
    std::array<float,        MAX_STREAMS> stream_rms_db{};   // RX level per stream, last second; L when stereo
    std::array<float,        MAX_STREAMS> stream_rms_right_db{};
    std::array<StreamImage,  MAX_STREAMS> stream_audio{};    // what arrived in the last second

    // ---- The station (service_descriptor.hpp) ----
    /// Name this station sends, with those of its streams
    /// (StreamConfig::name). UTF-8.
    char station_name[kServiceNameBytes + 1] = {0};
    /// Streams this listener has turned off (bit i = stream i): they are
    /// received but not played. Nothing that arrives changes it.
    uint32_t rx_streams_off = 0;
    /// What the station heard on each carrier says of itself. Written by the
    /// engine; `heard` is false before the first message and without a lock.
    struct ServiceHeard { bool heard = false; ServiceDescriptor station; };
    std::array<ServiceHeard, 2> service_heard{};

    // ---- Link-budget panel inputs (persisted across restarts) ----
    LinkBudgetInputs link_budget;

    // ---- Thread safety ----
    mutable std::mutex mtx;

    // (GUI window visibility is managed by Qt QDialog/QAction — not stored here)

    AppState() {
        initFactoryPresets(presets);
        spectrum.initFreqs(static_cast<float>(ofdm.sample_rate));
        alarm_log.reserve(ALARM_LOG_SIZE);
        // Apply preset 1 (Standard) as default
        applyPreset(1);

        // Seed multi-stream configs: stream 0 enabled by default, others off.
        for (size_t i = 0; i < MAX_STREAMS; ++i) {
            auto& sc = stream_configs[i];
            sc.enabled     = (i == 0);
            sc.sample_rate = 48000;
            sc.channels    = 1;
            sc.bitrate_bps = 24000;
            sc.weight      = 1.0f;
            sc.frame_ms    = 20;
            sc.app         = OpusApplication::Audio;
            stream_rms_db[i] = -60.f;
            stream_rms_right_db[i] = -60.f;
        }
    }

    // ---- Preset operations ----

    /// A pinned preamble (frame.profile_long_syms) belongs to the carrier, not to a
    /// preset: applyPreset() keeps the carrier's pin, and saveToPreset() stores a preset
    /// without one (0 = automatic).
    void applyPreset(int slot) {
        if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return;
        if (!presets[slot].valid) return;
        const uint8_t  pin_long_syms = frame.profile_long_syms;
        const bool     from_layers   = frame.layered_mode != 0;
        ofdm               = presets[slot].ofdm;
        frame              = presets[slot].frame;
        frame.profile_long_syms = pin_long_syms;
        modem              = presets[slot].modem;
        plan1.reset();
        active_preset_slot = slot;
        preset_modified    = false;
        // Two layers carry stereo, so that preset's channels end with it. A
        // stream set to Stereo on one layer stays so: a preset never takes
        // stereo away from it.
        if (frame.layered_mode != 0) setCarrier1StreamChannels(2);
        else if (from_layers)        setCarrier1StreamChannels(1);
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (((carrier1StreamMask() & presets[slot].stereo_streams) >> i) & 1u) stream_configs[i].channels = 2;
        spectrum.initFreqs(static_cast<float>(ofdm.sample_rate));
    }

    /** Every stream on carrier 1 to `n` channels. */
    void setCarrier1StreamChannels(uint8_t n) {
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if ((carrier1StreamMask() >> i) & 1u) stream_configs[i].channels = n;
    }

    void saveToPreset(int slot) {
        if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return;
        presets[slot].ofdm  = ofdm;
        presets[slot].frame = frame;
        presets[slot].frame.profile_long_syms = 0;
        presets[slot].modem = modem;
        presets[slot].stereo_streams = 0;
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (((carrier1StreamMask() >> i) & 1u) && stream_configs[i].channels == 2)
                presets[slot].stereo_streams |= 1u << i;
        presets[slot].valid = true;
        active_preset_slot  = slot;
        preset_modified     = false;
    }

    void copyPreset(int src, int dst) {
        if (src < 0 || src >= static_cast<int>(NUM_PRESETS)) return;
        if (dst < 0 || dst >= static_cast<int>(NUM_PRESETS)) return;
        presets[dst] = presets[src];
    }

    // ---- Carrier helpers ----

    /** Streams riding carrier 1: every enabled stream that carrier 2 does not
     *  claim (bit i = stream_configs[i]). */
    uint32_t carrier1StreamMask() const {
        uint32_t m = 0;
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (stream_configs[i].enabled) m |= (1u << i);
        if (carrier2.enabled) m &= ~carrier2.stream_mask;
        return m;
    }

    // ---- Alarm operations ----

    void updateAlarms() {
        AlarmStatus prev = alarm_status;

        alarm_status.snr_low  = stats.snr_db < alarm_thresh.snr_low_db
                                 && stats.sync_state >= SyncState::Locked;
        alarm_status.ber_high = stats.ber_estimate > alarm_thresh.ber_high
                                 && stats.frames_rx > 10;
        alarm_status.evm_high = stats.evm_percent > alarm_thresh.evm_high_pct;
        // A lock on a signal too weak to decode is not lost; the BER alarm
        // says that.
        // Lit by a lost lock, and then it stays until reception is back or the
        // alarm is acknowledged. The receiver is soon Searching again, so a
        // loss that no call saw as Lost is told by the frame count of the run
        // that was receiving (a rebuild starts the count again).
        const bool received = stats.rx_status == RxStatus::Receiving ||
                              stats.rx_status == RxStatus::TooWeak;
        if (stats.frames_rx < heard_frames_) heard_frames_ = 0;
        if (received) heard_frames_ = std::max<uint64_t>(stats.frames_rx, 1);
        const bool gone = !received &&
            (prev.sync_lost || stats.sync_state == SyncState::Lost ||
             (heard_frames_ != 0 && stats.sync_state == SyncState::Searching));
        alarm_status.sync_lost = alarm_thresh.alarm_sync_loss && gone
                                  && !sync_loss_acknowledged_;
        if (received || stats.sync_state != SyncState::Lost)
            sync_loss_acknowledged_ = false;
        // A meter at rest has no level to be low.
        alarm_status.level_low  = rx_meter.live && rx_meter.rms_db < alarm_thresh.level_low_db;
        // level_high now compares against the configured "Level high (dBFS)"
        // threshold (previously it ignored level_high_db entirely and was
        // driven by the audio-clip flag, so the spinbox was dead). The
        // audio-clip alarm is its own status, gated by its checkbox.
        // A reading that is not a converter's cannot overload one.
        alarm_status.level_high = rx_meter.converter &&
                                  rx_meter.rms_db > alarm_thresh.level_high_db;
        alarm_status.audio_clipped = alarm_thresh.alarm_audio_clip
                                      && rx_meter.clipping;
        // AGC pumping: gain ripple over the rolling window exceeds the
        // configured threshold. Indicates the AGC is chasing peaks
        // (release too short or input dynamics too fast) which makes
        // decoded audio sound "breathing" or unstable.
        alarm_status.agc_pumping = alarm_thresh.alarm_agc_pump
                                    && stats.agc_ripple_db >
                                        alarm_thresh.agc_ripple_db
                                    && stats.sync_state >= SyncState::Acquiring;

        // Log transitions
        auto logEvent = [&](bool cur, bool prev_val, AlarmEvent::Type t, float val) {
            if (cur != prev_val) {
                if (alarm_log.size() >= ALARM_LOG_SIZE)
                    alarm_log.erase(alarm_log.begin());
                alarm_log.push_back({t, val,
                    AlarmEvent::Clock::now(), cur});
                ++alarm_log_revision;
            }
        };
        logEvent(alarm_status.snr_low,      prev.snr_low,
                 AlarmEvent::Type::SNR_LOW,  stats.snr_db);
        logEvent(alarm_status.ber_high,     prev.ber_high,
                 AlarmEvent::Type::BER_HIGH, stats.ber_estimate);
        logEvent(alarm_status.evm_high,     prev.evm_high,
                 AlarmEvent::Type::EVM_HIGH, stats.evm_percent);
        logEvent(alarm_status.sync_lost,    prev.sync_lost,
                 AlarmEvent::Type::SYNC_LOST, 0.f);
        logEvent(alarm_status.audio_clipped,prev.audio_clipped,
                 AlarmEvent::Type::AUDIO_CLIP, rx_meter.rms_db);

        // Auto re-arm: Mute/Acknowledge silences the CURRENT alarm episode;
        // once every condition has cleared, new alarms must alert again.
        // (The mute used to be permanent — nothing ever cleared it, so one
        // Acknowledge disabled critical-alarm blinking for the whole
        // session, despite the tooltip promising re-arm.)
        if (alarm_status.muted && !alarm_status.anyActive())
            alarm_status.muted = false;
    }

    void acknowledgeAlarms() {
        alarm_status.muted = true;
        // The loss that is showing is taken note of; the next one lights again.
        if (alarm_status.sync_lost) {
            sync_loss_acknowledged_ = true;
            heard_frames_ = 0;
        }
    }
    bool     sync_loss_acknowledged_ = false;
    uint64_t heard_frames_ = 0;   ///< frames_rx when last receiving, 0 = not since
    void clearAlarmMute() {
        alarm_status.muted = false;
    }
    void clearAlarmLog() {
        alarm_log.clear();
        // The alarm panel redraws when the revision moves; without the bump
        // a cleared log stayed on screen until the next alarm arrived.
        ++alarm_log_revision;
    }

    // ---- Derived parameters ----

    ComputedParams computedParams() const {
        // Mirror modem.signal_bw into OFDMParams.target_bw_hz so the
        // auto-guard logic constrains the active subcarrier region to
        // fit inside the configured signal bandwidth. This makes the
        // displayed "OFDM-occupied BW" track the user's BW slider —
        // and matches what the engine actually does when configuring
        // OFDMModulator (see audio_engine.cpp syncConfig).
        OFDMParams o = ofdm;
        o.target_bw_hz = modem.signal_bw;
        o.papr_reserve_fraction = papr_reserve_fraction;
        // A signal_bw of 0 is "automatic": the engine resolves it to
        // autoSignalBandwidthHz, so the displayed numbers do the same. A
        // planned carrier's run list does not read target_bw_hz.
        if (o.target_bw_hz == 0.f && !plan1.has_value())
            o.target_bw_hz = autoSignalBandwidthHz(modem.sample_rate, modem.center_freq);
        return ComputedParams::compute(o);
    }

    // ---- DSP thread interface (mutex-protected) ----

    void setStats(const ModemStats& s) {
        std::lock_guard<std::mutex> lock(mtx);
        stats = s;
    }

    ModemStats getStats() const {
        std::lock_guard<std::mutex> lock(mtx);
        return stats;
    }

    void pushConstellationSamples(const ComplexBuf& syms) {
        std::lock_guard<std::mutex> lock(mtx);
        constellation.push(syms);
    }
};

} // namespace gw
