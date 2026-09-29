# Digital audio over FM SCA

*What the subsidiary carrier is, why you'd put a digital waveform on it, and
how to drive it with Groundwave.*

This is the use case Groundwave was built for — the **SCA** in the old name
(DSCA-NG = *Digital SCA, Next Generation*). If you operate or experiment with
an FM broadcast signal and want to carry digital audio in its spare subcarrier
space, start here.

---

## 1. Where SCA lives in the FM signal

An FM station doesn't transmit one audio signal — it transmits a **composite
baseband** (the "MPX") that the exciter frequency-modulates onto the carrier.
Stacked up by frequency, that baseband looks like this:

| Region | What's there |
|---|---|
| 0 – 15 kHz | Main channel — mono (L+R) audio |
| 19 kHz | Stereo pilot tone |
| 23 – 53 kHz | Stereo subcarrier (L−R, double-sideband around 38 kHz) |
| 57 kHz | RDS / RBDS data subcarrier |
| **~60 – 96 kHz** | **SCA — the subsidiary-carrier region** |

The **SCA** (Subsidiary Communications Authority, US; SCA subcarriers
generally) is the room above RDS. Two center frequencies are classic:
**67 kHz** and **92 kHz**. That's the spare capacity Groundwave targets.

In the US, SCA operation is governed by **FCC §73.319** — the same emission
mask Groundwave overlays on its spectrum display. The practical constraints:
SCA injection is limited (roughly **≤10%** of total modulation for a single
SCA, with caps on the combined total), and the SCA must not degrade the main
channel. Outside the US the regulator differs but the physics and the layout
are the same.

## 2. Analog SCA vs. digital SCA

Analog SCA has been in use for decades — it's how radio reading services for
the blind, foreign-language and ethnic programming, in-store background music,
and assorted data services reach dedicated receivers. But analog SCA is
narrowband FM on the subcarrier: **one mono channel, ~5 kHz of audio
bandwidth, no error correction**, and it gets noisy fast because the high end
of the FM baseband is where the demodulator's triangular noise is worst.

Putting a **coded OFDM** waveform on the same subcarrier changes what fits:

| | Analog SCA | Groundwave (digital SCA) |
|---|---|---|
| Channels | one mono | **several** Opus stereo (or mono) streams |
| Audio | band-limited (~5 kHz) | full-band Opus |
| Errors | none — noise is audible | **LDPC + Reed-Solomon FEC**, plus Opus loss protection (inband FEC on voice streams, DRED where enabled, concealment everywhere) |
| Behavior in fades | hiss, then unusable | graceful — adaptive modcod, concealment |
| Licensing | (codec-dependent) | royalty-free: open OFDM + open Opus |

The same space that carried one reading service can carry, say, an English
program, a Spanish program, and a music feed — each with cleaner audio than
the analog original.

## 3. How Groundwave maps onto a subcarrier

Groundwave produces a complex-baseband OFDM signal, then upconverts it to a
**center frequency** and shapes it to a **signal bandwidth**. Those two
controls *are* the SCA placement:

- **Center Frequency = the subcarrier.** Set it to 67 000 or 92 000 Hz.
- **Signal Bandwidth = how wide the digital signal sits** around the
  subcarrier. A realistic digital SCA occupies roughly **25–36 kHz**.
- **Sample rate must reach the subcarrier.** To place energy at 67 kHz you
  need a Nyquist above 67 kHz, i.e. a **≥ 150 kHz** sample rate — which is why
  the built-in **"SCA 67 kHz" channel preset runs at 192 kHz**. (At the
  default 48 kHz sample rate, Nyquist is only 24 kHz — fine for soundcard
  loopback, not for a real 67 kHz subcarrier.)
- **The emission mask.** The mask comes mainly from the guard carriers and
  the optional CP windowing (overlap-add; `cp_window_pct`, 0-25 % of the
  cyclic prefix, in the `ofdm` block of a saved configuration): the TX
  converter low-pass is sized automatically for image rejection with its
  passband flat to the outermost carrier, and short enough to stay within the
  cyclic prefix. A mask-critical deployment can raise `cp_window_pct` and, if
  it needs more, force a longer TX filter (`tx_lpf_taps` in the `modem`
  block) at a stated EVM cost.
  The spectrum widget's **View → FCC §73.319 mask** overlay shows the limit
  against your live signal.

The subcarrier allocation is DC-centered with guard bands at the physical band
edges, so the occupied bandwidth you set is the bandwidth the carriers
actually use — what you see on the mask overlay is what goes out.

## 4. Putting it on the air

The honest signal path, transmit side:

```
Groundwave TX  →  passband OFDM at Fc (e.g. 67 kHz)  →  your FM exciter's
                                                         SCA / subcarrier input
                                                         (or summed into the MPX
                                                          ahead of the exciter)
```

And receive side:

```
FM receiver tuned to the station  →  composite/MPX or wideband-FM output
                                  →  Groundwave RX (downconvert from Fc, decode)
                                  →  audio out
```

A sane bring-up order — **prove each stage before the next**:

1. **Software loopback first.** Launch the app, pick the **SCA 67 kHz**
   preset, press **TX**. The TX→RX chain runs entirely in software: watch the
   waterfall fill, the constellation lock, and the InfoPanel report a live
   bitrate. Drag the band lines on the spectrum to see Fc/BW move under the
   §73.319 mask. Nothing is on the air yet.
2. **Virtual cable.** Route the app's output to its input through a virtual
   audio cable (`gw_modem --mode vcable`) to exercise the real soundcard path
   end-to-end.
3. **Bench loop.** Exciter SCA input → off-air or sample receiver → back into
   Groundwave, at low power into a dummy load.
4. **On the air**, within your license and the injection limits.

## 5. What rate to expect

The SCA subcarrier is not a friendly channel — it sits where the FM
demodulator's noise is worst and injection is capped — so the **realistic
operating window is the robust end of the modcod ladder**:

- **QPSK to 16-QAM, ~22–44 kbps** for solid coverage. That's enough for one to
  a few Opus stereo programs that already sound better than analog SCA or
  HD2/HD3 at the same rate.
- **64-QAM (~92 kbps)** only on strong local signals.
- The **256-QAM / 1024-QAM** rows the modem *can* do are strong-signal
  headroom, not a real SCA operating point — treat them as a ceiling, not a
  target.

Groundwave's adaptive modcod (AMC/VCM) picks the densest mode the channel will
carry and steps down gracefully as conditions change, so you don't have to
pin one rate.

For the full throughput-vs-SNR ladder and a measured comparison against HD
Radio in the same spectrum, see
[`HD_RADIO_COMPARISON.md`](HD_RADIO_COMPARISON.md). Regenerate the numbers
yourself:

```
cmake --build build --config Release --target scorecard benchmark_waterfall
./build/Release/scorecard.exe           # throughput / SNR ladder
./build/Release/benchmark_waterfall.exe # BER/FER waterfalls (AWGN + Watterson-HF)
```

## 6. Honest status

Everything here is validated in **software loopback and Monte-Carlo
simulation** — the waveform decodes bit-exact in loopback and over AWGN, and
the threshold model the link budget uses agrees with the measured AWGN
waterfall to within 0.5 dB from BPSK 1/2 to 256-QAM 3/4. What is **not** yet
tested: a real exciter's SCA injection and mask behavior, FM multipath, the
high-baseband noise penalty on an actual demodulator, and a real receiver.
Those are exactly the unknowns that decide whether a bench result becomes an
on-air one.

In other words: the modem and codec are modern and measured; the deployment is
unproven. This is a beta and an engineering project, not a turnkey broadcast
product — but the SCA subcarrier is a real, underused slice of spectrum, and
putting clean, royalty-free digital audio there is a genuinely useful thing to
build toward.
