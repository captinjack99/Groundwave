/**
 * @file spectrum_analyzer.cpp
 * @brief Real-time power spectrum analyzer implementation
 */

#include "spectrum_analyzer.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <memory>     // std::make_unique (not transitive under libc++)

namespace gw {

// =========================================================================
// Construction
// =========================================================================

SpectrumAnalyzer::SpectrumAnalyzer(const SpectrumConfig& cfg)
    : cfg_(cfg)
{
    if (cfg_.fft_size < 64)
        throw std::invalid_argument("SpectrumAnalyzer: fft_size must be >= 64");

    fft_     = std::make_unique<FFTEngine>(cfg_.fft_size);
    fft_in_  .resize(cfg_.fft_size, ComplexSample(0.f, 0.f));
    fft_out_ .resize(cfg_.fft_size, ComplexSample(0.f, 0.f));
    window_  .resize(cfg_.fft_size, 1.f);
    power_avg_.resize(SPECTRUM_BINS, 1e-10f);  // tiny floor
    noise_scratch_.resize(SPECTRUM_BINS, -80.f);

    // Ring buffer: hold two FFT windows worth of samples
    sample_buf_ .resize(cfg_.fft_size * 2, 0.f);
    complex_buf_.resize(cfg_.fft_size * 2, ComplexSample(0.f, 0.f));

    computeWindow();
}

// =========================================================================
// Window Function (Hann)
// =========================================================================

void SpectrumAnalyzer::computeWindow() {
    const size_t N = cfg_.fft_size;
    double sum = 0.0;
    for (size_t i = 0; i < N; ++i) {
        double w = 0.5 * (1.0 - std::cos(2.0 * M_PI * static_cast<double>(i)
                                          / static_cast<double>(N - 1)));
        window_[i] = static_cast<float>(w);
        sum += w;
    }
    // Coherent gain of the window. Normalising |X|^2 by sum(w)^2 rather
    // than by N^2 is what makes the display read true dBFS: with 1/N^2 and
    // a Hann window a full-scale sine came out 12.0 dB low.
    window_sum_ = (sum > 0.0) ? sum : 1.0;
}

// =========================================================================
// Input Push
// =========================================================================

void SpectrumAnalyzer::pushSamples(const float* samples, size_t count) {
    std::lock_guard<std::mutex> lock(mtx_);
    const size_t bufsz = sample_buf_.size();
    for (size_t i = 0; i < count; ++i) {
        sample_buf_[buf_write_pos_] = samples[i];
        buf_write_pos_ = (buf_write_pos_ + 1) % bufsz;
        if (buf_fill_ < bufsz) ++buf_fill_;
    }
    if (buf_fill_ >= cfg_.fft_size) {
        has_new_data_ = true;
    }
}

void SpectrumAnalyzer::pushComplex(const ComplexSample* samples, size_t count) {
    std::lock_guard<std::mutex> lock(mtx_);
    const size_t bufsz = complex_buf_.size();
    for (size_t i = 0; i < count; ++i) {
        complex_buf_[buf_write_pos_] = samples[i];
        buf_write_pos_ = (buf_write_pos_ + 1) % bufsz;
        if (buf_fill_ < bufsz) ++buf_fill_;
    }
    if (buf_fill_ >= cfg_.fft_size) {
        has_new_data_ = true;
    }
}

// =========================================================================
// FFT + Power
// =========================================================================

void SpectrumAnalyzer::runFFT() {
    const size_t N     = cfg_.fft_size;
    const size_t bufsz = sample_buf_.size();

    // Build windowed FFT input from ring buffer (most recent N samples)
    if (cfg_.complex_input) {
        // Complex baseband: full spectrum in bins 0..N-1
        size_t start = (buf_write_pos_ + bufsz - N) % bufsz;
        for (size_t i = 0; i < N; ++i) {
            ComplexSample s = complex_buf_[(start + i) % bufsz];
            fft_in_[i] = s * window_[i];
        }
    } else {
        // Real passband: use real part only → one-sided spectrum, bins 0..N/2
        size_t start = (buf_write_pos_ + bufsz - N) % bufsz;
        for (size_t i = 0; i < N; ++i) {
            float s = sample_buf_[(start + i) % bufsz];
            fft_in_[i] = ComplexSample(s * window_[i], 0.f);
        }
    }

    // Run forward FFT
    fft_->forward(fft_in_, fft_out_);

    // Compute power and bin into SPECTRUM_BINS display bins.
    //
    // Scaling: |X[k]|^2 / sum(w)^2 is the squared amplitude of a complex
    // exponential at bin k, so a full-scale complex tone reads 0 dBFS. For
    // real input the negative-frequency half is discarded, and it carries
    // half of every non-DC tone's amplitude, so those bins take x4 in power
    // (x2 in amplitude) and a full-scale real sine also reads 0 dBFS.
    const float inv_sw2 = static_cast<float>(1.0 / (window_sum_ * window_sum_));
    const float leak   = cfg_.avg_leak;
    const size_t output_bins = cfg_.complex_input ? N : N / 2;
    const float  bin_ratio   = static_cast<float>(output_bins)
                               / static_cast<float>(SPECTRUM_BINS);

    // Use center of mass for each display bin
    for (size_t d = 0; d < SPECTRUM_BINS; ++d) {
        size_t fft_start = static_cast<size_t>(static_cast<float>(d) * bin_ratio);
        size_t fft_end   = static_cast<size_t>(static_cast<float>(d + 1) * bin_ratio);
        if (fft_end <= fft_start) fft_end = fft_start + 1;
        if (fft_end > output_bins) fft_end = output_bins;

        float power = 0.f;
        for (size_t b = fft_start; b < fft_end; ++b) {
            // fftshift for complex input: display bin 0 is -fs/2, so the
            // FFT's negative half (N/2..N-1) is presented first. Without it
            // the trace wraps in mid-plot and every negative frequency is
            // labelled one full fs too high.
            const size_t k = cfg_.complex_input ? ((b + N / 2) % N) : b;
            float re = fft_out_[k].real();
            float im = fft_out_[k].imag();
            float pw = (re * re + im * im) * inv_sw2;
            if (!cfg_.complex_input && k != 0) pw *= 4.f;   // one-sided
            power += pw;
        }
        power /= static_cast<float>(fft_end - fft_start);

        // Exponential average (leak=0: instant, leak=1: frozen)
        power_avg_[d] = leak * power_avg_[d] + (1.f - leak) * power;
    }
}

float SpectrumAnalyzer::binToDb(float linear_power) const {
    const float floor = 1e-12f;
    return 10.f * std::log10(std::max(linear_power, floor)) + cfg_.ref_db;
}

// =========================================================================
// Update (GUI thread)
// =========================================================================

bool SpectrumAnalyzer::update(SpectrumData& out_data) {
    bool new_data = false;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!has_new_data_) return false;
        has_new_data_ = false;
        new_data = true;
        runFFT();
    }

    // Convert averaged power to dB and write to SpectrumData
    float peak = -80.f;

    // Frequency axis. Complex input is a two-sided spectrum centred on the
    // tuned frequency, so display bin 0 is -fs/2 and the middle bin is DC.
    const float sr = cfg_.sample_rate;
    const float hz_per_display_bin = (cfg_.complex_input)
        ? sr / static_cast<float>(SPECTRUM_BINS)
        : sr / (2.f * static_cast<float>(SPECTRUM_BINS));
    const float bin_offset = cfg_.complex_input
        ? static_cast<float>(SPECTRUM_BINS / 2) : 0.f;

    for (size_t i = 0; i < SPECTRUM_BINS; ++i) {
        out_data.freqs_hz[i] =
            (static_cast<float>(i) - bin_offset) * hz_per_display_bin;
        float db = binToDb(power_avg_[i]);
        out_data.power_db[i] = db;
        noise_scratch_[i] = db;

        if (db > peak) peak = db;
    }

    out_data.peak_db = peak;
    // Noise floor: a real 20th percentile of the display bins. The fixed
    // `db < -30` gate it replaces qualified no bins at all whenever a
    // strong or broadband signal filled the display, and the previous
    // frame's value was then left in place as if it were a measurement.
    {
        const size_t idx = SPECTRUM_BINS / 5;   // 20th percentile
        std::nth_element(noise_scratch_.begin(),
                         noise_scratch_.begin() + static_cast<ptrdiff_t>(idx),
                         noise_scratch_.end());
        out_data.noise_floor = noise_scratch_[idx];
    }

    // Advance the waterfall-row counter. The SpectrumWidget owns the actual
    // scrolling waterfall image and builds each row from `power_db`, so we no
    // longer maintain a separate full history buffer here — that was 256 KB of
    // never-rendered dead work refilled every frame (#49). The counter alone
    // tells consumers a fresh row is available.
    out_data.waterfall_write_row = (out_data.waterfall_write_row + 1) % WATERFALL_ROWS;

    return new_data;
}

// =========================================================================
// Reset
// =========================================================================

void SpectrumAnalyzer::reset() {
    std::lock_guard<std::mutex> lock(mtx_);
    std::fill(sample_buf_.begin(),  sample_buf_.end(),  0.f);
    std::fill(complex_buf_.begin(), complex_buf_.end(), ComplexSample(0.f, 0.f));
    std::fill(power_avg_.begin(),   power_avg_.end(),   1e-10f);
    buf_write_pos_ = 0;
    buf_fill_      = 0;
    has_new_data_  = false;
}

} // namespace gw
