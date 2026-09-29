# Changelog

## Unreleased (after 0.1.0 beta)

A correctness pass over the whole modem. Most of it is invisible when the link
is clean and decisive when it is not: timing, channel estimation, the real-IF
front end, the transmit clock, the outer code and the configuration loader all
changed. **Both ends of a link must run the same build** — the pilot pattern,
the converter filters, the preamble handling and the `.raw` file format of the
command-line tools differ from 0.1.0.

### OFDM physical layer

- **Carrier allocation is a list of contiguous runs.** Pilots sit on the first
  and last carrier of every run and every `pilot_spacing`-th carrier in
  between, so no carrier is ever extrapolated past a band edge and nothing is
  interpolated across a gap. `pilot_spacing` below 2 is refused (it left no
  data carriers); configurations are clamped to 2..64.
- **FFT-window position no longer matters.** The channel estimator measures
  the window's own delay, divides the resulting phase ramp out before
  interpolating and puts it back after, per run. A window anywhere in the
  cyclic prefix now equalises to float precision (about −135 dB EVM in
  complex loopback, previously up to +29 dB at 16 samples early).
  Acquisition searches the delay on the full-band preamble estimate, which is
  unambiguous over the whole FFT, so a window opened at the CP's first sample
  is found too (it used to alias onto delay 0 at FFT 1024: +36 dB EVM).
- **MMSE/Wiener channel estimation rewritten**: complex correlation, a
  distortionless solve, neighbour windows chosen inside the carrier's own run.
  Its weights are now tuned to the SNR each preamble measures instead of a
  fixed 20 dB prior. With it enabled (the default in the GUI and the
  command-line tools; `--no-mmse` turns it off) every preamble picks the
  Wiener filter or the local pilot interpolator for that burst, by which one
  reconstructs the preamble's full-band channel better. Neither wins
  everywhere: the Wiener filter holds up on long echoes (FFT 256, an echo 6 dB
  down 16 samples late, noiseless: −31.7 dB EVM against −8.2 dB), while its
  delay-spread prior over-smooths short echoes at high SNR (4 samples, 35 dB:
  −29.2 dB against −34.6 dB). Across FFT 256/1024, 9.6/19.2 kHz, SNR 15 dB to
  noiseless and echoes up to 64 samples, the per-burst choice stays within
  0.3 dB of the better estimator.
- **The reported SNR is honest on the Wiener path.** With the Wiener
  estimator active, every data symbol used to replace the preamble's SNR and
  noise variance with the filter's pilot-residual figure, which is built
  partly from each pilot's own value and read 4–4.5 dB high (per-sample SNR
  12 dB, FFT 256: 16.4 dB reported against 12.2 dB measured), so every LLR
  scaled by `noiseVariance()` was over-confident. Both paths now report the
  preamble's estimate, which tracks the measured payload EVM within about
  1 dB from 3 to 30 dB; the filter's own in-burst noise estimate (now from
  symbol-to-symbol pilot differences, pilot-boost corrected) only tunes its
  prior.
- **Pilot interpolation follows echoes.** The local (non-Wiener) path
  chooses at every preamble between a linear chord
  and cubic interpolation, by which one reconstructs that preamble's own
  full-band estimate better. An echo 6 dB down 4 samples late now equalises
  to −42.7 dB EVM instead of −26.5 dB (FFT 256, noiseless); a flat channel in
  noise keeps the chord's result.
- **Preamble SNR and noise estimates are unbiased.** The receive AGC's gain
  step between the two long training symbols is fitted out (a 0.5 dB step
  alone used to cap the estimate near 28 dB); the averaging bias at low SNR is
  removed; noise is normalised by the carriers that actually contribute; a
  per-carrier noise variance now weights the LLRs. A noiseless loopback reads
  as a 140 dB ceiling instead of 0 dB.
- **Timing and clock.** A pilot-slope fine-timing loop parks the window at the
  CP centre; the pilot tracker's memory follows every window move; the phase
  tracker runs closed-loop; the displayed clock offset is a true sample-rate
  offset in ppm. The CP-correlation timing gate (an API the engine does not
  use) compares equal-length windows, so an aligned window reads zero instead
  of half a sample off, averages over every symbol it is given, and never
  asks for more than one sample of correction per call.
- **AFC clock tracking settles the same way at every FFT size.** The
  sample-rate loop's gains are per OFDM symbol and critically damped, so at
  ±150 ppm it settles within 10 % in 240–440 symbols at FFT 64, 256 and 1024
  and every codeword length (it varied from about 110 to 730 symbols with
  the FFT size). With AFC on, the fine-timing slips act only beyond a quarter
  of the CP: running both loops on the same error made the rate take
  1,500–2,700 symbols to settle, and with long codewords it never did. The
  displayed clock offset with AFC on is the loop's rate estimate, without
  the proportional term's jitter.
- **Periodic preambles keep what the loops learned.** A preamble inside a
  lock that was never lost re-measures the channel, noise and window delay
  but keeps the phase PLL's frequency, the measured clock rate and the
  fine-timing state; the clock readout no longer drops to 0 ppm at every
  preamble interval.
- **Synchronisation.** A short-preamble detector (delay-and-correlate, bounded
  correlation coefficient) triggers acquisition; the CP-correlation coarse
  search covers the whole symbol period. The integer-CFO estimate (off by
  default) remains a diagnostic that is never applied: with this preamble a
  whole-bin carrier offset cannot be told from a timing offset, and applying
  it took a CFO-free link to +11 dB EVM.
- The CFO readout shows the offset actually being corrected (the preamble
  derotation plus the PLL residual); it read 0 Hz unless AFC was on.
- **Every codeword bit is transmitted.** A codeword whose length is not a
  multiple of the bits per constellation symbol lost its last bits (16-QAM at
  n = 2250/2430, 256-QAM at n = 2250/2430/2700); the last symbol is now
  zero-padded. At 256-QAM 8/9 and 9/10 the decoder did not converge even on a
  perfect channel before this.
- **CP windowing is overlap-add.** The taper now lives entirely in the first W
  prefix samples, cross-fading with the previous symbol's cyclic postfix, so
  the FFT window sees an exactly cyclic symbol (no inter-carrier interference)
  and symbol boundaries no longer dip to zero. Far from the band it works as a
  window should (FFT 1024 / 9.6 kHz, 3–6 kHz beyond the edge: −34 dB
  rectangular, −72 dB at a 25 % taper). Tapers of two samples or less are
  treated as off.
- FFTW plans are built once per size and shared; the modulator's preamble
  reuses its own FFT engine.

### Real-IF front end

- **Converter filters sized per allocation.** The TX and RX lowpass filters
  have their passband flat to the outermost carrier and are sized from the
  mixing image and a share of the cyclic prefix, instead of a 129-tap filter
  with its cutoff on the band edge. Every configuration from FFT 64 to 1024
  and 2.4 to 19.2 kHz now reaches −29 dB EVM or better on a clean real-IF
  loop (narrow bands were at −13 to +1 dB). `lpf_taps` / `tx_lpf_taps`:
  0 = automatic, 1 = no filter, N = forced length. The plan is reported to
  the engine and shown in the Info panel.
- **AGC is level control**: gain constant across symbol-sized blocks, at most
  0.5 dB per step, seeded from the first non-silent block, and locked by the
  engine once a frame is acquired. The seed is taken when the loop is first
  free to move, so a receiver that starts with the squelch shut (which holds
  the AGC) reaches its gain as soon as the squelch opens — it used to walk
  there at 0.5 dB per block, about 8 dB in the first 0.1 s of a signal that
  needed 31 dB.
- **Squelch reads the pre-AGC input** (its thresholds are true dBFS again) and
  holds the AGC while the gate is shut.
- **Rate adaptation moved to complex baseband**; each mixer runs at its own
  direction's rate, so capture/playback rates that differ from the OFDM rate
  put the carrier where it belongs.
- Polyphase resampler, decimator and interpolator redesigned (correct
  transition bands, unity gain, measured stopband; 44.1 ↔ 48 kHz now
  88–110 dB SDR depending on direction and test signal, from about 5 dB).
  CIC registers use defined modular arithmetic. IQ-imbalance estimation is
  level-independent.
- Spectrum analyzer calibrated to 0 dBFS full scale, with an fftshifted axis
  for complex input and a real noise-floor estimate.
- **Audio devices are found by identity, not by position.** A device chosen
  in the device dialog or a stream's input picker carries its backend id and
  name to the engine, which opens it from its own enumeration by that
  identity (a name several devices share is settled by the chosen position,
  or refused). A device unplugged since it was chosen is reported and the
  engine stays in loopback, instead of opening whichever soundcard now holds
  its index. Stream input devices are saved by name in the configuration
  file (`input_device_name`, up to miniaudio's full 255-byte name length).
  Capture overruns and playback underruns are counted; the counters are
  zeroed before a device starts and an overrun event is published only after
  its lost samples are counted.
- WAV I/O: IQ files parse the RIFF chunk list properly (extensible format,
  fact chunks, over-declared sizes), and every write is checked. An IQ
  recording that hits a write error (disk full) keeps the audio captured up to
  that point readable: the header is still patched, and nothing is appended
  after the failure. Recordings past 4 GiB clamp the header to the largest
  size a RIFF header can state instead of wrapping it.
- The loopback AWGN helper noises each sample exactly once.

### FEC and outer code

- **LDPC payload capacity is floor(k/8) bytes** (`payloadBytes()`); the frame,
  the outer code and the tools all use it. `infoBytes()` is only a buffer size.
- **Reed–Solomon is active at every code rate.** A payload longer than one
  255-byte codeword is split into byte-interleaved codewords (two at the Short
  8/9 and 9/10 rates, 2–5 at the Normal block), each with 16 parity bytes. It
  used to switch itself off at 8/9 and 9/10. A failed RS decode leaves the
  block exactly as received.
- **Frames are accepted on Reed–Solomon plus CRC**, never on the decoder's
  "converged" flag.
- **Layered min-sum BP is the default decoder.** ORBGRAND is opt-in and is
  refused, with the reason shown, wherever its query budget cannot cover the
  redundancy (at the Short block everything below 8/9, at the Normal block
  every rate); a hopeless search is
  abandoned after one syndrome check. BICM-ID's inner soft-output decoder
  falls back to BP when a frame fails.
- BICM-ID prior-aware demapping clamps its LLRs like the first pass.

### Modulation and mapping

- Anti-Gray labelling is a closed-form construction (1024- and 4096-QAM built
  in under a millisecond; the old search never terminated there).
- Symbol mappers keep their packed constellation per instance (no shared
  cache that a recycled address could alias).
- Per-carrier noise-variance demapping enforces its size contract.
- Hierarchical modulation validates its split (no overflow at large splits),
  reports the realised HP/LP distance ratio, and shares one TX/RX
  symbol-count contract.
- The Side reconstructor is stable at every sample rate from 8 to 96 kHz.
- The 2×N MIMO pipeline's modulator now uses the space-time Alamouti layout
  its demodulator decodes.

### Framing, configuration and presets

- Configuration files: hardened JSON parser (depth, size and non-finite
  limits), every field range-checked and clamped with a message, saved
  atomically. Files are written as version 3; version-2 files are migrated
  (their old fixed filter lengths become automatic).
- Presets round-trip every modem field and carry a real bandwidth that fits
  their centre frequency.
- Frame header version is checked; streams are scheduled fairly when a frame
  is oversubscribed, with deferral instead of starvation.
- AMC seeds its SNR average from the first measurement and, when the channel
  falls below every threshold, drops to the most robust mode instead of
  holding the current one.

### Link budget and models

- **Threshold model**: required Es/N0 is now the constellation's BICM capacity
  limit plus a finite-length decoder loss fitted to the measured waterfall.
  It agrees with the measured AWGN closing points within 0.5 dB from BPSK 1/2
  to 256-QAM 3/4 (the old Gaussian-Shannon model was up to 2.5 dB optimistic).
- FM SCA channel model rebuilt as a proper FM-on-FM model (triangular noise
  after the main discriminator, the subcarrier's own FM improvement), so
  deviation and subcarrier frequency now move the result the right way.
- Hierarchical thresholds use the realised distance ratio.

### Audio

- Opus streams are tagged voice or music: voice uses the VOIP application with
  inband FEC (and a loss estimate high enough for libopus to emit it); music
  uses the audio application with FEC off. DRED sets the voice signal hint,
  since libopus only produces it on the SILK path. The protection each stream
  really embeds is shown in the Streams panel.
- Encoders are CBR; a frame carries every Opus frame that is due; packets that
  do not fit wait for the next frame. A frame holds at most 15 packets: a
  stream set-up that needs more (short Opus frames, several streams) is now
  reported with the share of audio it loses, instead of being accepted and
  losing about a third of its audio silently. The Info panel shows the Opus
  frames each stream has had dropped.
- Packet sizes are planned with libopus's own CBR arithmetic (nearest-byte
  rounding, the 300 kb/s-per-channel bitrate ceiling and the 1276-byte packet
  cap), checked against the library over 52,260 encodes (8–48 kHz, 2.5–60 ms,
  mono and stereo). The previous `bitrate × duration / 8` rounded up, so at
  60 ms a planned packet could come out one byte over its share and about
  44 % of that stream's audio was dropped while the plan said it fit.
- Stream decoders run at 48 kHz (a 16 kHz stream no longer plays at 3×).
- DRED recovery conceals only the frames it did not fill.

### Engine and application

- **Transmit is device-clocked**: frames are produced on the playback device's
  demand with a bounded lead; loopback runs on a virtual clock. Audio sources
  run at exactly 1× on that clock.
- TX and RX coding chains are separate, so a PLS-driven modcod change keeps the
  channel estimate and timing.
- Acquisition: short-preamble trigger, matched-filter second stage, then
  fineSync; the FFT window opens half a CP early; the AGC locks on acquisition
  and unlocks on loss; capture overruns force a clean resync. The overrun
  notice comes at most once every 5 s, with the samples lost and the number
  of device overruns since the last one.
- **A radio audio device that stops is noticed.** A device the system stops
  (USB interface unplugged, audio service restart) is reported at once and
  reopened, by identity, every 3 s until it is back; an output that stays
  open but stops consuming samples for a second is reported too (with a
  device-clocked transmitter it used to just stop sending, silently). The
  Info panel shows either state next to the TX queue.
- Error notices ("Nothing can be transmitted", encoder failures, a PLS that
  disagrees with the hierarchical setting) are reported once per occurrence,
  again after a Stop/Start or a reconfiguration, instead of once per process.
  A frame whose length disagrees with what the receiver slices is not sent.
- During IQ-file playback the AGC gain and ripple readouts show that the AGC
  is not in the signal path instead of the live input's AGC.
- Loopback AWGN is the design Es/N0 (data-carrier symbol energy over the
  in-band noise density).
- The audio monitor is a stereo mix (mono streams centred, Mid/Side decoded to
  left/right) with bounded latency; its state drives the status-bar
  indicator.
- A new Engine section in the Info panel shows the outer code, decoder,
  hierarchy, converter filters, TX queue, device xruns, per-stream protection
  and the last engine notice.
- The received constellation no longer shows the empty carriers of a
  codeword's last symbol as a cluster at the origin.
- GUI: light theme fixes, status colours via properties, layout reset and
  Operate mode fixes, preset-menu leaks, spectrum axis and autorange checks.

### Command-line tools

- `gw_modem` survives a clock slip. It now sends a preamble every 50 frames
  (the engine's framing), refreshes its channel estimate from each one, runs
  the fine-timing loop, and drops the lock after 8 consecutive CRC failures to
  search for the next preamble; the summary counts lock losses. Measured in
  the internal loop: a 3-sample slip is absorbed with no loss, a 37- or
  150-sample slip costs one lock loss and 2 % of the frames (before, every
  frame after the slip was lost). `--slip n` injects one for testing, and
  both cases are ctest gates. `gw_modem` and `gw_decode` run the Wiener
  estimator by default, like the GUI (`--no-mmse` for the local interpolator
  only).
- `gw_encode` writes the preamble at the start of the `.raw` file and
  `gw_decode` acquires on it (files from 0.1.0 are refused with a message);
  the window is backed off half a CP from the sync peak.
- Capacity checks name the modcod and the packet size; a trailing partial audio
  frame is kept; I/O errors are fatal and clean up; arguments are parsed
  strictly; Ctrl-C stops cleanly.
- `gw_modem`: device-paced TX, AGC lock on acquisition, stricter acquisition,
  payload-match and xrun reporting; `--snr` is a per-sample passband SNR.
- WAV input accepts 16/24/32-bit PCM and 32-bit float, plain or extensible.

### Build and CI

- **Runs on any x86-64 CPU.** The tree is compiled for the baseline
  instruction set; with `ENABLE_SIMD` the AVX2/FMA kernels sit in one
  translation unit of their own and are used only when the CPU and the OS
  support them. It used to be compiled with `/arch:AVX2` throughout, which
  let AVX instructions run ahead of any check (measured: no speed-up from it).
- MIT licence. vcpkg manifest pins libopus (and an optional DRED feature).
- `-DBUILD_GUI=OFF` builds the library, tools and every test with no Qt.
- Install rules; per-test timeouts; an ASan/UBSan job and a ThreadSanitizer
  job for the threaded suites on Linux; an MSVC Debug leg (runtime checks and
  iterator debugging) next to the Release one on Windows.
- Warning-free under MSVC `/W4 /WX /permissive-` and GCC
  `-Wall -Wextra -Wpedantic -Werror`.

### Tests

New suites: FFT-window tolerance across the whole CP, real-IF EVM floor with
the AGC locked, Es/N0-calibrated decoding gates (QPSK 1/2 at 4.5 dB, 64-QAM
2/3 at 16 dB), narrow bands, the hierarchical TX/RX contract, front-end
regressions (IQ files, resampler placement, AGC blocks, converter-filter
plan, AGC seeding when the squelch opens), a `gw_encode` → `gw_decode` round
trip at every rate, an AWGN waterfall gate against the threshold model,
channel estimation on echoes, and the real engine run headless across
on-the-fly VCM changes and GUI-style rebuilds (GUI builds only). Existing suites were made
stricter: CRC-based acceptance, zero pre-decode errors on noiseless channels,
multi-codeword RS at every rate, config migration, and harder channels where
the improved receiver had outgrown the old ones. The GUI walker keeps its
settings in a scratch INI store instead of the user's registry.

### Known limitations

- Not yet proven off-air on a real exciter and receiver.
- A frame that is mostly zero padding concentrates symbol energy at the symbol
  start; there is no energy-dispersal scrambler yet (a wire-format change).
- Carrier offsets beyond ±N/(2·symbol length) subcarriers (±83 Hz at FFT 256
  / 48 kHz) are not acquired. SSB tuning errors of hundreds of Hz will need a
  coarse estimate from the short training block before acquisition.
- The factory presets carry little audio at their most robust settings
  (Emergency and Robust cannot sustain 6 kb/s Opus in real time); the
  use-case preset set comes next.
