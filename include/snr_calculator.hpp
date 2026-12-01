/**
 * @file snr_calculator.hpp
 * @brief SNR thresholds, FM SCA channel model, and range/link budget calculator
 *
 * Provides three tiers of analysis for broadcast engineers:
 *
 * 1. **ModCod SNR Thresholds**: the Es/N0 (dB) at which each modulation+FEC
 *    combination decodes a Short-block codeword at frame error rate 1e-2 on
 *    AWGN: the constellation's BICM capacity limit plus a finite-length
 *    decoder loss fitted to the measured waterfall (see computeThreshold).
 *
 * 2. **FM SCA Channel Model**: translates RF-level SNR at the receiver
 *    into SCA baseband SNR, accounting for:
 *      - the triangular (f^2) noise spectrum after the main discriminator,
 *        which is what makes the 92 kHz slot noisier than the 67 kHz one
 *      - SCA injection level relative to main carrier deviation
 *      - the SCA subcarrier's own FM improvement, 3*D^2*(B_sca/W)
 *      - De-emphasis and filtering losses
 *    See the block comment above rfToScaSNR() for the full derivation.
 *
 * 3. **Link Budget / Range Calculator**: given transmitter ERP, antenna
 *    heights, frequency, and terrain type, computes:
 *      - Free-space or Hata-model path loss
 *      - Received signal level
 *      - RF SNR → SCA SNR → margin for each ModCod
 *      - Maximum range for each ModCod
 *
 * Reference: ITU-R P.1546, Okumura-Hata model, ETSI EN 302 755 (DVB-T2),
 *            FCC 73.319 (SCA technical standards)
 */
#pragma once

#include "types.hpp"
#include "app_state.hpp"
#include "hierarchical_mod.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <cstdint>
#include <array>
#include <algorithm>

namespace gw {

// =========================================================================
// Naming helpers
// =========================================================================

inline const char* modulationName(Modulation m) {
    switch (m) {
        case Modulation::BPSK:    return "BPSK";
        case Modulation::QPSK:    return "QPSK";
        case Modulation::QAM16:   return "16-QAM";
        case Modulation::QAM64:   return "64-QAM";
        case Modulation::QAM256:  return "256-QAM";
        case Modulation::QAM1024: return "1024-QAM";
        case Modulation::QAM4096: return "4096-QAM";
        default: return "???";
    }
}

inline const char* fecRateName(FECRate r) {
    switch (r) {
        case FECRate::Rate_1_4:  return "1/4";
        case FECRate::Rate_1_3:  return "1/3";
        case FECRate::Rate_2_5:  return "2/5";
        case FECRate::Rate_1_2:  return "1/2";
        case FECRate::Rate_3_5:  return "3/5";
        case FECRate::Rate_2_3:  return "2/3";
        case FECRate::Rate_3_4:  return "3/4";
        case FECRate::Rate_4_5:  return "4/5";
        case FECRate::Rate_5_6:  return "5/6";
        case FECRate::Rate_8_9:  return "8/9";
        case FECRate::Rate_9_10: return "9/10";
        default: return "???";
    }
}

// =========================================================================
// ModCod SNR Threshold
// =========================================================================

/**
 * Es/N0 threshold for a ModCod: the Es/N0 at the OFDM demodulator input
 * (Es = mean energy of one data-carrier constellation symbol, CP excluded;
 * N0 = noise density in the occupied band — the definition the test gates use)
 * at which a Short-block codeword decodes with frame error rate 1e-2 under
 * the default decoder (layered min-sum BP) on AWGN.
 *
 * threshold = BICM limit + finite-length decoder loss, where
 *   - the BICM limit is the Es/N0 at which the bit-interleaved capacity of
 *     this Gray-labelled constellation equals R x log2(M) (bicmLimitDb(),
 *     a table computed offline by Gauss-Hermite integration; square QAM as
 *     two independent Gray PAM dimensions, BPSK as one real dimension);
 *   - the decoder loss is 1.4 + 3.4 x (1 - R) + 0.3 x max(0, log2 M - 4) dB,
 *     fitted to the closing Es/N0 the AWGN gate (tests/benchmark_waterfall
 *     --awgn-gate: FER <= 1e-2 at two consecutive 0.5 dB points, 100 frames)
 *     measures on the ladder BPSK 1/2 .. 256-QAM 3/4. Measured closing
 *     minus this model on the gate's 0.5 dB grid: BPSK 1/2 +0.5, QPSK 1/2
 *     0.0, QPSK 3/4 0.0, 16-QAM 1/2 +0.5, 16-QAM 3/4 0.0, 64-QAM 2/3 0.0,
 *     64-QAM 5/6 0.0, 256-QAM 3/4 -0.5 dB. Outside that ladder (rates
 *     below 1/2 or above 5/6, 1024/4096-QAM) the loss is extrapolated.
 *
 * The previous model (Gaussian-input Shannon + a loss growing with the code
 * rate) had the rate trend backwards and read 1-2.5 dB optimistic at low
 * rates on dense constellations (16-QAM 1/2 by 2.5 dB).
 *
 * shannon_limit_db keeps the Gaussian-input Shannon limit 10·log10(2^C - 1)
 * for reference; impl_loss_db is everything above it (constellation/BICM
 * loss plus decoder loss), so threshold = shannon + impl_loss still holds.
 * ORBGRAND is not modelled: it is opt-in and refused wherever its query
 * budget cannot cover the redundancy (see orbgrand.hpp).
 */
struct ModCodThreshold {
    Modulation modulation;
    FECRate    fec_rate;
    float      shannon_limit_db;    ///< Gaussian-input Shannon limit (dB)
    float      bicm_limit_db;       ///< BICM capacity limit of this constellation (dB)
    float      impl_loss_db;        ///< threshold - shannon_limit (dB)
    float      threshold_db;        ///< Required Es/N0 (FER 1e-2, Short block)
    float      spectral_eff;        ///< Coded spectral efficiency (bits/sym)
};

/**
 * Es/N0 (dB) at which the BICM capacity of the Gray-labelled constellation
 * reaches R x log2(M) bits per symbol. Rows BPSK, QPSK, 16/64/256/1024/4096-
 * QAM; columns the eleven code rates 1/4 .. 9/10 in FECRate order. Computed
 * offline (80-point Gauss-Hermite quadrature per PAM level, bisection to
 * 0.01 dB); cross-checked against a 200 000-sample Monte-Carlo estimate to
 * within 0.03 dB.
 */
inline float bicmLimitDb(Modulation mod, FECRate fec) {
    static constexpr float kTable[7][11] = {
        { -6.81f, -5.27f, -4.22f, -2.82f, -1.54f, -0.70f,  0.38f,  1.07f,  1.57f,  2.52f,  2.74f },
        { -3.80f, -2.26f, -1.21f,  0.19f,  1.47f,  2.31f,  3.39f,  4.08f,  4.58f,  5.53f,  5.75f },
        {  0.61f,  2.36f,  3.59f,  5.28f,  6.89f,  7.95f,  9.31f, 10.16f, 10.76f, 11.87f, 12.12f },
        {  3.65f,  5.82f,  7.35f,  9.44f, 11.41f, 12.72f, 14.39f, 15.43f, 16.14f, 17.44f, 17.73f },
        {  6.05f,  8.67f, 10.59f, 13.25f, 15.68f, 17.25f, 19.25f, 20.49f, 21.34f, 22.86f, 23.19f },
        {  8.14f, 11.23f, 13.53f, 16.77f, 19.80f, 21.69f, 24.03f, 25.48f, 26.48f, 28.24f, 28.61f },
        { 10.06f, 13.60f, 16.27f, 20.11f, 23.75f, 26.05f, 28.80f, 30.46f, 31.60f, 33.61f, 34.03f },
    };
    int row = -1;
    switch (mod) {
        case Modulation::BPSK:    row = 0; break;
        case Modulation::QPSK:    row = 1; break;
        case Modulation::QAM16:   row = 2; break;
        case Modulation::QAM64:   row = 3; break;
        case Modulation::QAM256:  row = 4; break;
        case Modulation::QAM1024: row = 5; break;
        case Modulation::QAM4096: row = 6; break;
        default: break;
    }
    int col = -1;
    switch (fec) {
        case FECRate::Rate_1_4:  col = 0;  break;
        case FECRate::Rate_1_3:  col = 1;  break;
        case FECRate::Rate_2_5:  col = 2;  break;
        case FECRate::Rate_1_2:  col = 3;  break;
        case FECRate::Rate_3_5:  col = 4;  break;
        case FECRate::Rate_2_3:  col = 5;  break;
        case FECRate::Rate_3_4:  col = 6;  break;
        case FECRate::Rate_4_5:  col = 7;  break;
        case FECRate::Rate_5_6:  col = 8;  break;
        case FECRate::Rate_8_9:  col = 9;  break;
        case FECRate::Rate_9_10: col = 10; break;
        default: break;
    }
    if (row >= 0 && col >= 0) return kTable[row][col];
    // Not a coded ModCod (FECRate::None or an unknown value): fall back to
    // the Gaussian-input Shannon limit of the nominal spectral efficiency.
    const float se  = static_cast<float>(bitsPerSymbol(mod)) * codeRateValue(fec);
    const float lin = std::pow(2.0f, se) - 1.0f;
    return (lin > 1e-10f) ? 10.0f * std::log10(lin) : -10.0f;
}

/**
 * Compute the SNR threshold for any ModCod combination.
 */
inline ModCodThreshold computeThreshold(Modulation mod, FECRate fec) {
    ModCodThreshold t;
    t.modulation = mod;
    t.fec_rate   = fec;

    const float bps = static_cast<float>(bitsPerSymbol(mod));
    const float R   = codeRateValue(fec);
    t.spectral_eff = bps * R;

    // Gaussian-input Shannon limit: Es/N0_min = 2^C - 1 (linear)
    const float shannon_lin = std::pow(2.0f, t.spectral_eff) - 1.0f;
    t.shannon_limit_db = (shannon_lin > 1e-10f)
        ? 10.0f * std::log10(shannon_lin) : -10.0f;

    t.bicm_limit_db = bicmLimitDb(mod, fec);

    // Finite-length decoder loss above the BICM limit (see the struct doc
    // for the fit and the measurements behind it).
    const float decoder_loss = 1.4f + 3.4f * (1.0f - R) +
                               0.3f * std::max(0.0f, bps - 4.0f);

    t.threshold_db = t.bicm_limit_db + decoder_loss;
    t.impl_loss_db = t.threshold_db - t.shannon_limit_db;
    return t;
}

/**
 * Required Es/N0 (dB) of one link mode: computeThreshold() of its modulation and
 * code rate, less 10 log10(repeat) because a repeated codeword's cells add their
 * LLRs (`repeat` copies gain that much). A repeat of 0 is read as 1. The rejection
 * a receive filter owes a neighbor is this plus an interference margin, so the
 * filter planner asks for it per mode instead of a single figure.
 */
inline float linkModeRequiredEsN0Db(Modulation mod, FECRate fec, uint8_t repeat = 1) {
    const float rep = static_cast<float>(repeat > 0 ? repeat : 1);
    return computeThreshold(mod, fec).threshold_db - 10.0f * std::log10(rep);
}

/**
 * Compute thresholds for ALL valid ModCod combinations.
 * Returns a sorted vector (ascending by threshold_db).
 */
inline std::vector<ModCodThreshold> computeAllThresholds() {
    std::vector<ModCodThreshold> all;

    static const Modulation mods[] = {
        Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
        Modulation::QAM64, Modulation::QAM256, Modulation::QAM1024,
        Modulation::QAM4096
    };
    static const FECRate rates[] = {
        FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
        FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
        FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
        FECRate::Rate_8_9, FECRate::Rate_9_10
    };

    for (auto m : mods) {
        for (auto r : rates) {
            all.push_back(computeThreshold(m, r));
        }
    }

    // Sort by threshold
    std::sort(all.begin(), all.end(),
              [](const ModCodThreshold& a, const ModCodThreshold& b) {
                  return a.threshold_db < b.threshold_db;
              });
    return all;
}

/**
 * Compute SNR thresholds for hierarchical HP and LP layers.
 *
 * The HP layer threshold is based on the effective HP constellation
 * (reduced-order QAM), while LP requires the full constellation SNR.
 * The α parameter creates an SNR gap between layers.
 *
 * HP effective SNR gain: 20·log10(α) dB above uniform QAM threshold
 * LP effective SNR penalty: depends on α and constellation geometry
 */
struct HierThreshold {
    float hp_threshold_db;    ///< Minimum SNR for HP layer QEF
    float lp_threshold_db;    ///< Minimum SNR for LP layer QEF
    float hp_spectral_eff;    ///< HP coded spectral efficiency
    float lp_spectral_eff;    ///< LP coded spectral efficiency
    float coverage_gain_db;   ///< HP coverage improvement over uniform (dB)
};

inline HierThreshold computeHierThreshold(
        const HierarchicalConfig& hier,
        FECRate hp_fec, FECRate lp_fec) {
    HierThreshold h{};

    uint8_t hp_bps = hier.effectiveHP();
    uint8_t lp_bps = hier.effectiveLP();
    uint8_t total  = hp_bps + lp_bps;
    if (hp_bps == 0 || lp_bps == 0) return h;

    // The distance ratio that matters is the one the constellation REALISES,
    // hierRealizedAlpha() = min over axes carrying HP bits of
    // (alpha - 1)·M_lp + 1 — not the configured alpha, which is only the
    // cluster-offset scale (QPSK/16-QAM at alpha 2 realises 3.0). Floored so
    // the log10 terms below stay finite for any config (hierRealizedAlpha
    // already returns 1 for a non-physical alpha or an invalid split).
    const float alpha = std::max(hierRealizedAlpha(hier), 1e-2f);

    // HP layer: effectively decoding a reduced-order constellation whose
    // points are `alpha` times further apart than the LP spacing.
    // HP threshold ≈ threshold for (2^hp_bps)-QAM at the HP FEC rate
    //                minus the α gain: 20·log10(α) dB
    float hp_R = codeRateValue(hp_fec);
    h.hp_spectral_eff = static_cast<float>(hp_bps) * hp_R;
    float hp_shan = std::pow(2.0f, h.hp_spectral_eff) - 1.0f;
    float hp_shan_db = (hp_shan > 1e-10f) ? 10.0f * std::log10(hp_shan) : -10.0f;
    float alpha_gain_db = 20.0f * std::log10(alpha);
    h.hp_threshold_db = hp_shan_db + 2.0f - alpha_gain_db;

    // LP layer: needs full constellation SNR + penalty from non-uniform spacing
    // LP sees the combined constellation — threshold is near the uniform
    // total-QAM threshold at the LP FEC rate, plus a penalty for reduced
    // LP minimum distance: ~20·log10((α·M_lp + 1)/(M_lp + 1))
    float lp_R = codeRateValue(lp_fec);
    h.lp_spectral_eff = static_cast<float>(lp_bps) * lp_R;
    float full_eff = static_cast<float>(total) * lp_R;
    float full_shan = std::pow(2.0f, full_eff) - 1.0f;
    float full_shan_db = (full_shan > 1e-10f) ? 10.0f * std::log10(full_shan) : -10.0f;
    // LP levels per axis: the LP bits need not split evenly across I and Q
    // (hierAxisSplit is the same arithmetic the mapper builds with), so use
    // the I-axis count rather than 2^(lp_bps/2).
    const float M_lp = static_cast<float>(1u << hierAxisSplit(hp_bps, lp_bps).lp_i);
    float lp_penalty = 20.0f * std::log10((alpha * M_lp + 1.0f) / (M_lp + 1.0f));
    h.lp_threshold_db = full_shan_db + 2.5f + lp_penalty;

    // Uniform reference: what threshold would total-QAM at hp_fec need?
    float uniform_eff = static_cast<float>(total) * hp_R;
    float uniform_shan = std::pow(2.0f, uniform_eff) - 1.0f;
    float uniform_db = (uniform_shan > 1e-10f) ? 10.0f * std::log10(uniform_shan) : -10.0f;
    h.coverage_gain_db = (uniform_db + 2.0f) - h.hp_threshold_db;

    return h;
}

// =========================================================================
// FM SCA Channel Model
// =========================================================================

/** FM SCA subcarrier parameters */
struct SCAChannelParams {
    float carrier_freq_mhz  = 98.0f;   ///< FM carrier frequency (MHz)
    float sca_freq_khz      = 67.0f;   ///< SCA subcarrier frequency (kHz): 67 or 92
    float sca_deviation_khz = 7.5f;    ///< SCA subcarrier peak deviation (kHz)
    float sca_audio_bw_khz  = 5.0f;    ///< SCA baseband (audio) bandwidth W (kHz)
    float sca_injection_pct = 10.0f;   ///< SCA injection as % of total deviation
    float main_deviation_khz = 75.0f;  ///< Main channel peak deviation (kHz)
    float if_bandwidth_khz  = 200.0f;  ///< FM receiver IF bandwidth (kHz)
    float deemph_loss_db    = 2.0f;    ///< De-emphasis and filtering loss (dB)
    float receiver_nf_db    = 6.0f;    ///< Receiver noise figure (dB)
    float receiver_bw_khz   = 200.0f;  ///< Receiver noise bandwidth (kHz)
    float antenna_gain_dbi  = 0.0f;    ///< Receive antenna gain (dBi)
};

/**
 * FM SCA channel model.
 *
 * An SCA service is FM-on-FM: an audio program frequency-modulates a
 * subcarrier at `sca_freq_khz`, and that subcarrier is one component of the
 * composite baseband that frequency-modulates the main carrier. Two
 * separate mechanisms therefore set the SCA baseband SNR.
 *
 * 1. Triangular noise after the MAIN discriminator. Above threshold an FM
 *    demodulator's output noise power spectral density rises as f^2, so a
 *    subcarrier sitting at f_sca in a slot of width B_sca sees
 *
 *      C/N_sca = (dF_inj^2 / 2) * CNR_rf * B_if / (f_sca^2 * B_sca)
 *
 *    where dF_inj = injection% x main_deviation is the peak deviation the
 *    SCA subcarrier itself imposes on the main carrier, and CNR_rf is the
 *    carrier-to-noise ratio measured in the receiver IF bandwidth B_if.
 *    This is why the 92 kHz slot is worse than the 67 kHz one and why
 *    injection enters as 20*log10(injection%).
 *
 * 2. The SCA subcarrier's OWN discriminator gain. For deviation ratio
 *    D = dF_sca / W and subcarrier transmission bandwidth
 *    B_sca = 2*(dF_sca + W) (Carson), the standard above-threshold result is
 *
 *      SNR_out = 3 * D^2 * (B_sca / W) * (C/N_sca)
 *
 *    which is the usual 3*D^2*(D+1) improvement re-expressed against a
 *    carrier-to-noise ratio measured in B_sca rather than in W.
 *
 * The previous model defined the "audio bandwidth" as 2*dF_sca, which made
 * D identically 0.5 and cancelled the deviation out of the model entirely
 * -- lower deviation then predicted MORE FM gain. W is now a real
 * parameter (`sca_audio_bw_khz`), so D is a genuine modulation index.
 *
 * Reference: the triangular-noise and 3*D^2*(D+1) FM-improvement results as
 * given in the standard communication-systems treatments (Carlson; Taub &
 * Schilling), plus Carson's rule for B_sca.
 */

/** SCA subcarrier transmission bandwidth (kHz), Carson's rule. */
inline float scaCarsonBwKhz(const SCAChannelParams& sca) {
    const float w = std::max(sca.sca_audio_bw_khz, 0.1f);
    return 2.0f * (std::max(sca.sca_deviation_khz, 0.0f) + w);
}

/** Gain of the SCA subcarrier's own FM demodulator, in dB:
 *  3 * D^2 * (B_sca / W) with D = dF_sca / W. */
inline float scaFmGainDb(const SCAChannelParams& sca) {
    const float w = std::max(sca.sca_audio_bw_khz, 0.1f);
    const float d = std::max(sca.sca_deviation_khz, 0.0f) / w;
    const float bw_ratio = scaCarsonBwKhz(sca) / w;
    const float lin = std::max(3.0f * d * d * bw_ratio, 1e-12f);
    return 10.0f * std::log10(lin);
}

/** dB the SCA subcarrier's carrier-to-noise ratio sits BELOW the RF CNR,
 *  from the triangular noise spectrum after the main discriminator.
 *  Returns a value to ADD to the RF CNR (normally negative). */
inline float scaTriangularNoiseDb(const SCAChannelParams& sca) {
    const float f_sca = std::max(sca.sca_freq_khz, 0.1f);
    const float b_sca = std::max(scaCarsonBwKhz(sca), 0.1f);
    const float dev_inj = std::max(sca.main_deviation_khz, 0.0f) *
                          std::max(sca.sca_injection_pct, 1e-3f) / 100.0f;
    const float ratio = (dev_inj * dev_inj * 0.5f) *
                        std::max(sca.if_bandwidth_khz, 0.1f) /
                        (f_sca * f_sca * b_sca);
    return 10.0f * std::log10(std::max(ratio, 1e-12f));
}

/** Total dB between the RF CNR and the SCA baseband SNR (excluding the
 *  below-threshold collapse). */
inline float scaTotalGainDb(const SCAChannelParams& sca) {
    return scaTriangularNoiseDb(sca) + scaFmGainDb(sca) - sca.deemph_loss_db;
}

/** FM threshold: below this RF CNR the capture effect collapses. */
inline constexpr float scaFmThresholdDb() { return 10.0f; }

/**
 * Compute the SCA baseband SNR from the RF signal-to-noise ratio.
 * @param rf_snr_db    RF SNR at the receiver input, in `if_bandwidth_khz` (dB)
 * @param sca          SCA channel parameters
 * @return SCA baseband SNR in dB
 */
inline float rfToScaSNR(float rf_snr_db, const SCAChannelParams& sca) {
    if (rf_snr_db < scaFmThresholdDb()) {
        // Below FM threshold — FM capture effect collapses and the SCA
        // service degrades far faster than the linear model predicts.
        return rf_snr_db - 30.0f; // Essentially unusable
    }
    return rf_snr_db + scaTotalGainDb(sca);
}

/**
 * Compute RF SNR required to achieve a target SCA baseband SNR.
 * Inverse of rfToScaSNR() above the FM threshold.
 */
inline float scaToRfSNR(float sca_snr_db, const SCAChannelParams& sca) {
    return sca_snr_db - scaTotalGainDb(sca);
}

// =========================================================================
// Propagation Models
// =========================================================================

/** Terrain/environment type for Hata model */
enum class TerrainType : uint8_t {
    FreeSpace = 0,    ///< Free-space path loss (theoretical best case)
    OpenRural = 1,    ///< Open/rural area
    Suburban  = 2,    ///< Suburban area
    Urban     = 3,    ///< Urban area (small/medium city)
    DenseUrban = 4,   ///< Dense urban (large city)
};

inline const char* terrainName(TerrainType t) {
    switch (t) {
        case TerrainType::FreeSpace:  return "Free Space";
        case TerrainType::OpenRural:  return "Open/Rural";
        case TerrainType::Suburban:   return "Suburban";
        case TerrainType::Urban:      return "Urban";
        case TerrainType::DenseUrban: return "Dense Urban";
        default: return "???";
    }
}

/** Propagation model parameters */
struct PropagationParams {
    float erp_watts      = 1000.0f;  ///< Effective radiated power (Watts)
    float freq_mhz       = 98.0f;    ///< Carrier frequency (MHz)
    float tx_height_m    = 100.0f;   ///< TX antenna height (meters AGL)
    float rx_height_m    = 2.0f;     ///< RX antenna height (meters AGL)
    float rx_antenna_dbi = 0.0f;     ///< RX antenna gain (dBi)
    float cable_loss_db  = 2.0f;     ///< Feedline/connector loss (dB)
    TerrainType terrain  = TerrainType::Suburban;
};

/**
 * Free-space path loss (FSPL) in dB.
 * @param distance_km  Distance in kilometers
 * @param freq_mhz     Frequency in MHz
 */
inline float freeSpacePathLoss(float distance_km, float freq_mhz) {
    if (distance_km <= 0.f || freq_mhz <= 0.f) return 0.f;
    // FSPL = 20·log10(d_km) + 20·log10(f_MHz) + 32.44
    return 20.0f * std::log10(distance_km)
         + 20.0f * std::log10(freq_mhz)
         + 32.44f;
}

/**
 * Okumura-Hata path loss model (150-1500 MHz, 1-20 km).
 * Extended with corrections for different terrain types.
 *
 * @param distance_km  Distance (km), valid range 1-20 km
 * @param freq_mhz     Frequency (MHz), valid range 150-1500
 * @param hb_m         Base station height (m), valid range 30-200
 * @param hm_m         Mobile height (m), valid range 1-10
 * @param terrain      Terrain type
 * @return Path loss in dB
 */
inline float hataPathLoss(float distance_km, float freq_mhz,
                           float hb_m, float hm_m, TerrainType terrain) {
    // Clamp to model validity range (extrapolate gracefully outside)
    float d = std::max(0.1f, distance_km);
    float f = std::max(100.0f, std::min(1500.0f, freq_mhz));
    float hb = std::max(30.0f, std::min(200.0f, hb_m));
    float hm = std::max(1.0f, std::min(10.0f, hm_m));

    // Small/medium city mobile antenna correction
    float a_hm = (1.1f * std::log10(f) - 0.7f) * hm
               - (1.56f * std::log10(f) - 0.8f);

    // Base Hata formula (urban, small/medium city)
    float L_urban = 69.55f + 26.16f * std::log10(f)
                  - 13.82f * std::log10(hb) - a_hm
                  + (44.9f - 6.55f * std::log10(hb)) * std::log10(d);

    switch (terrain) {
        case TerrainType::FreeSpace:
            return freeSpacePathLoss(d, f);

        case TerrainType::OpenRural:
            // Hata open area correction
            return L_urban - 4.78f * std::log10(f) * std::log10(f)
                   + 18.33f * std::log10(f) - 40.94f;

        case TerrainType::Suburban:
            // Hata suburban correction
            return L_urban - 2.0f * std::pow(std::log10(f / 28.0f), 2.0f) - 5.4f;

        case TerrainType::Urban:
            return L_urban;

        case TerrainType::DenseUrban: {
            // Large city correction for mobile antenna
            float a_hm_large;
            if (f >= 400.0f) {
                a_hm_large = 3.2f * std::pow(std::log10(11.75f * hm), 2.0f) - 4.97f;
            } else {
                a_hm_large = 8.29f * std::pow(std::log10(1.54f * hm), 2.0f) - 1.1f;
            }
            return L_urban + (a_hm - a_hm_large); // Replace correction
        }

        default:
            return L_urban;
    }
}

// =========================================================================
// Link Budget
// =========================================================================

/** Result of a link budget calculation for one ModCod */
struct LinkBudgetEntry {
    Modulation modulation;
    FECRate    fec_rate;
    float      threshold_db;     ///< Required SCA SNR (dB)
    float      margin_db;        ///< SNR margin at reference distance
    float      max_range_km;     ///< Maximum range for QEF (km)
    float      net_bitrate_bps;  ///< Net data rate (bps)
    float      spectral_eff;     ///< Spectral efficiency (bits/sym)
    bool       viable;           ///< True if achievable at reference distance
};

/** Complete link budget result */
struct LinkBudget {
    // Input parameters
    PropagationParams prop;
    SCAChannelParams  sca;
    float ref_distance_km = 10.0f;   ///< Reference distance for margin calc

    // Computed RF values
    float erp_dbw       = 0.f;       ///< ERP in dBW
    float erp_dbm       = 0.f;       ///< ERP in dBm
    float path_loss_db  = 0.f;       ///< Path loss at ref distance
    float rx_level_dbm  = 0.f;       ///< Received signal level at ref distance
    float noise_floor_dbm = 0.f;     ///< Receiver noise floor
    float rf_snr_db     = 0.f;       ///< RF SNR at ref distance
    float sca_snr_db    = 0.f;       ///< SCA baseband SNR at ref distance
    float fm_gain_db    = 0.f;       ///< FM demodulation gain

    // Per-ModCod results
    std::vector<LinkBudgetEntry> entries;

    // Hierarchical results (if applicable)
    bool has_hier = false;
    HierThreshold hier_thresh;
    float hier_hp_margin_db  = 0.f;
    float hier_lp_margin_db  = 0.f;
    float hier_hp_range_km   = 0.f;
    float hier_lp_range_km   = 0.f;
};

/**
 * Compute the full link budget.
 *
 * @param prop    Propagation parameters
 * @param sca     SCA channel parameters
 * @param ref_km  Reference distance for margin calculations
 * @param ofdm    OFDM parameters (for net bitrate computation)
 * @param hier    Optional hierarchical config (nullptr = skip)
 * @param hp_fec  HP FEC rate (for hierarchical)
 * @param lp_fec  LP FEC rate (for hierarchical)
 */
inline LinkBudget computeLinkBudget(
        const PropagationParams& prop,
        const SCAChannelParams& sca,
        float ref_km,
        const OFDMParams& ofdm,
        const HierarchicalConfig* hier = nullptr,
        FECRate hp_fec = FECRate::Rate_1_2,
        FECRate lp_fec = FECRate::Rate_3_4) {
    LinkBudget lb;
    lb.prop = prop;
    lb.sca  = sca;
    lb.ref_distance_km = ref_km;

    // ERP
    lb.erp_dbw = 10.0f * std::log10(std::max(0.001f, prop.erp_watts));
    lb.erp_dbm = lb.erp_dbw + 30.0f;

    // Path loss at reference distance
    if (prop.terrain == TerrainType::FreeSpace) {
        lb.path_loss_db = freeSpacePathLoss(ref_km, prop.freq_mhz);
    } else {
        lb.path_loss_db = hataPathLoss(ref_km, prop.freq_mhz,
                                        prop.tx_height_m, prop.rx_height_m,
                                        prop.terrain);
    }

    // Received signal level
    lb.rx_level_dbm = lb.erp_dbm - lb.path_loss_db
                    + prop.rx_antenna_dbi - prop.cable_loss_db;

    // Noise floor: kTB + NF
    // k = -174 dBm/Hz, B in Hz
    float noise_bw_hz = sca.receiver_bw_khz * 1000.0f;
    lb.noise_floor_dbm = -174.0f + 10.0f * std::log10(noise_bw_hz)
                       + sca.receiver_nf_db;

    // RF SNR
    lb.rf_snr_db = lb.rx_level_dbm - lb.noise_floor_dbm;

    // SCA baseband SNR
    lb.sca_snr_db = rfToScaSNR(lb.rf_snr_db, sca);

    // FM gain for display: the SCA subcarrier's own discriminator gain.
    // (The triangular-noise term is already inside lb.sca_snr_db.)
    lb.fm_gain_db = scaFmGainDb(sca);

    // Compute OFDM-derived net bitrate parameters
    auto cp = ComputedParams::compute(ofdm, FrameParams{});
    float sym_rate = (cp.symbol_duration_ms > 0.f)
        ? 1000.0f / cp.symbol_duration_ms : 0.f;
    float data_syms = static_cast<float>(cp.data_subcarriers);

    // Per-ModCod entries
    auto all_thresh = computeAllThresholds();
    lb.entries.reserve(all_thresh.size());

    for (const auto& t : all_thresh) {
        LinkBudgetEntry e;
        e.modulation    = t.modulation;
        e.fec_rate      = t.fec_rate;
        e.threshold_db  = t.threshold_db;
        e.spectral_eff  = t.spectral_eff;
        e.margin_db     = lb.sca_snr_db - t.threshold_db;
        e.viable        = (e.margin_db >= 0.f);

        // Net bitrate: data_subcarriers × bps × code_rate × symbol_rate
        float bps = static_cast<float>(bitsPerSymbol(t.modulation));
        e.net_bitrate_bps = data_syms * bps * codeRateValue(t.fec_rate) * sym_rate;

        // Max range: find distance where SCA SNR = threshold
        // Binary search over distance
        float lo = 0.1f, hi = 500.0f;
        for (int iter = 0; iter < 40; ++iter) {
            float mid = (lo + hi) / 2.0f;
            float pl;
            if (prop.terrain == TerrainType::FreeSpace) {
                pl = freeSpacePathLoss(mid, prop.freq_mhz);
            } else {
                pl = hataPathLoss(mid, prop.freq_mhz,
                                   prop.tx_height_m, prop.rx_height_m,
                                   prop.terrain);
            }
            float rx = lb.erp_dbm - pl + prop.rx_antenna_dbi - prop.cable_loss_db;
            float rf_snr = rx - lb.noise_floor_dbm;
            float sca_snr = rfToScaSNR(rf_snr, sca);

            if (sca_snr > t.threshold_db)
                lo = mid;
            else
                hi = mid;
        }
        e.max_range_km = lo;

        lb.entries.push_back(e);
    }

    // Hierarchical thresholds
    if (hier && hier->enabled) {
        lb.has_hier = true;
        lb.hier_thresh = computeHierThreshold(*hier, hp_fec, lp_fec);
        lb.hier_hp_margin_db = lb.sca_snr_db - lb.hier_thresh.hp_threshold_db;
        lb.hier_lp_margin_db = lb.sca_snr_db - lb.hier_thresh.lp_threshold_db;

        // HP range (binary search)
        auto rangeSearch = [&](float thresh) -> float {
            float lo = 0.1f, hi = 500.0f;
            for (int iter = 0; iter < 40; ++iter) {
                float mid = (lo + hi) / 2.0f;
                float pl;
                if (prop.terrain == TerrainType::FreeSpace)
                    pl = freeSpacePathLoss(mid, prop.freq_mhz);
                else
                    pl = hataPathLoss(mid, prop.freq_mhz,
                                       prop.tx_height_m, prop.rx_height_m,
                                       prop.terrain);
                float rx = lb.erp_dbm - pl + prop.rx_antenna_dbi - prop.cable_loss_db;
                float sca_snr = rfToScaSNR(rx - lb.noise_floor_dbm, sca);
                if (sca_snr > thresh) lo = mid; else hi = mid;
            }
            return lo;
        };

        lb.hier_hp_range_km = rangeSearch(lb.hier_thresh.hp_threshold_db);
        lb.hier_lp_range_km = rangeSearch(lb.hier_thresh.lp_threshold_db);
    }

    return lb;
}

} // namespace gw
