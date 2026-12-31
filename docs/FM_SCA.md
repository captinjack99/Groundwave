# Digital audio over FM SCA

*What the subsidiary carrier is, why you'd put a digital waveform on it, and
how to drive it with Groundwave.*

This is the use case Groundwave was built for, and the **SCA** in its old name
(DSCA-NG, *Digital SCA, Next Generation*). If you operate or experiment with
an FM broadcast signal and want to carry digital audio in its spare subcarrier
space, start here.

---

## 1. Where SCA lives in the FM signal

An FM station doesn't transmit one audio signal. It transmits a **composite
baseband** (the "MPX") that the exciter frequency-modulates onto the carrier.
Stacked up by frequency, that baseband looks like this:

| Region | What's there |
|---|---|
| 0 to 15 kHz | Main channel: mono (L+R) audio |
| 19 kHz | Stereo pilot tone |
| 23 – 53 kHz | Stereo subcarrier (L−R, double-sideband around 38 kHz) |
| 57 kHz | RDS / RBDS data subcarrier |
| **~60 – 99 kHz** | **SCA, the subsidiary-carrier region** |

The **SCA** (Subsidiary Communications Authority, US; SCA subcarriers
generally) is the room above RDS. Two center frequencies are classic:
**67 kHz** and **92 kHz**. That's the spare capacity Groundwave targets.

In the US, SCA operation is governed by **FCC §73.319**. While the station sends
its own program in stereo, the subcarriers and their significant sidebands have
to lie between 53 and 99 kHz, and together they may take 20 % of the modulation.
With a mono program, or with none, they may use 20 to 99 kHz and take 30 %. In
every case no more than 10 % may come from subcarriers above 75 kHz, and none of
it may degrade the main channel. Outside the US the regulator differs but the
physics and the layout are the same.

## 2. Analog SCA vs. digital SCA

Analog SCA has been in use for decades. It is how radio reading services for
the blind, foreign-language and ethnic programming, in-store background music,
and assorted data services reach dedicated receivers. But analog SCA is
narrowband FM on the subcarrier: **one mono channel, ~5 kHz of audio
bandwidth, no error correction**, and it gets noisy fast because the high end
of the FM baseband is where the demodulator's triangular noise is worst.

Putting a **coded OFDM** waveform on the same subcarrier changes what fits:

| | Analog SCA | Groundwave (digital SCA) |
|---|---|---|
| Channels | one mono | up to seven Opus streams, each mono or stereo |
| Audio | narrow, about 5 kHz | Opus, at the bit rate the mode allows |
| Errors | none; noise is heard | **LDPC and Reed-Solomon FEC**, plus Opus loss protection (inband FEC on voice streams, DRED where enabled, concealment) |
| Weak signal | hiss, then unusable | the receiver reports "too weak" when too few codewords decode |
| Licensing | (depends on the codec) | royalty-free: open OFDM and open Opus |

The space that carried one reading service can carry, for example, an English
program, a Spanish program, and a music feed.

## 3. How Groundwave maps onto a subcarrier

Groundwave produces a complex-baseband OFDM signal, moves it to a **center
frequency**, and limits it to a **signal bandwidth**. Those two controls are the
SCA placement. This layout has been run in software loopback:

| Setting | Value |
|---|---|
| Sample rate | 192,000 Hz |
| FFT size | 1024 |
| Center frequency | 78,500 Hz |
| Signal bandwidth | 34,300 Hz |

The carriers then occupy about 61.3 to 95.5 kHz, above RDS and below 96 kHz.
Check the edges against your own license and injection limits. A signal as wide
as this does not fit around 67 kHz: centered there it would cover RDS and the
top of the stereo subcarrier.

- **The sample rate must reach the subcarrier.** The band has to stay below half
  the sample rate, so this layout needs a 192 kHz sound card or interface. The
  default 48 kHz stops at 24 kHz, which is enough for soundcard loopback and not
  for an SCA.
- **The last three kilohertz.** 99 kHz is past what a 192 kHz card can send, which is
  why the layout above stops at 95.5. The two channels that go up to the FCC's
  limit need a card or a virtual cable that runs at 384 kHz.
- **The edges of the signal.** They come mainly from the guard carriers and the
  optional CP windowing (overlap-add; `cp_window_pct`, 0 to 25 % of the cyclic
  prefix, in the carrier's entry of a saved configuration). The transmit converter's
  low-pass is sized automatically for image rejection, with its passband flat to
  the outermost carrier, and short enough to stay within the cyclic prefix. For
  steeper edges raise `cp_window_pct` and, if that is not enough, force a longer
  transmit filter (`tx_lpf_taps` in the `modem` block) at some cost in EVM.
  **View → Show FCC §73.319 limits** shades what lies outside the band the rule
  allows, so you can see your live signal against it.
- **The station's own signals.** RDS ends 1.6 kHz below the wide channels, and it
  is about as strong as they are. The receiver notices such a neighbor and fades
  each symbol in and out, so that it does not leak into the carriers. In
  simulation 4096-QAM 9/10, the fastest mode, decodes beside them. Under an echo that
  arrives more than about a third of the cyclic prefix late (on these channels
  half a millisecond, or 130 km of detour) it goes back to a plain cut by itself.

## 4. Putting it on the air

The signal path, transmit side:

```
Groundwave TX  →  passband OFDM at the center frequency  →  your FM exciter's
                                                             SCA / subcarrier input
                                                             (or summed into the MPX
                                                              ahead of the exciter)
```

And receive side:

```
FM receiver tuned to the station  →  composite/MPX or wideband-FM output
                                  →  Groundwave RX (same channel settings, decode)
                                  →  audio out
```

Prove each stage before the next:

1. **Software loopback first.** Start the program and, in the TX panel, set
   **FFT** to 1024, **Rate** to 192 kHz, **Fc** to 78500, and **BW** to 34300, in
   that order. Press **F5**. The transmitter and receiver run entirely in
   software: the waterfall fills, the constellation locks, and the Info panel
   shows the bit rate. Nothing is on the air yet.

   The **Channel** list of the TX panel sets a whole carrier in one step, with a
   smaller rate and FFT size for the same band. These seven are for FM:

   | Channel | Band | Center | Width |
   |---|---|---|---|
   | SCA 67 kHz (narrow, 7.5 kHz) | 63.25 to 70.75 kHz | 67,000 | 7,500 |
   | SCA 67 kHz (wide, 10 kHz) | 62 to 72 kHz | 67,000 | 10,000 |
   | SCA 92 kHz (narrow, 7 kHz) | 88.5 to 95.5 kHz | 92,000 | 7,000 |
   | SCA 90.5 kHz (wide, 10 kHz) | 85.5 to 95.5 kHz | 90,500 | 10,000 |
   | SCA Super-Wide 61–95.5 kHz | 61 to 95.5 kHz | 78,250 | 34,500 |
   | SCA FCC limit 61–99 kHz (with stereo, RDS) | 61 to 98.9 kHz | 79,950 | 37,800 |
   | Mono station 20–99 kHz (no stereo, no RDS) | 20.3 to 98.7 kHz | 59,500 | 78,400 |

   The first five need a device rate of 192 kHz and the last two 384 kHz. The
   last one is for a station that sends its own program in mono and turns off its
   stereo pilot and RDS, since it covers their place. Radios stay in mono by
   themselves then: they look for the 19 kHz pilot before they decode a stereo
   difference signal, and this channel begins above it. Some radios also listen
   for noise just above 100 kHz and turn down the treble when they hear it.
   Whether a channel that ends at 99 sets that off has not been tried yet, so
   check it on a few radios first.

   Picking a channel changes the mode only when the one in use cannot carry a
   voice stream on it.

   The command-line tool runs the same layout:

   ```
   gw_modem --mode internal -s 192000 -c 78500 --bw 34300 -F 1024
   ```

2. **Virtual cable.** Set a virtual audio cable to 192 kHz, find its device
   numbers, and run the real sound path through it:

   ```
   gw_modem --list
   gw_modem --mode vcable --pb <playback number> --cap <capture number> -s 192000 -c 78500 --bw 34300 -F 1024
   ```

3. **Bench loop.** Exciter SCA input, then an off-air or sample receiver, then
   back into Groundwave, at low power into a dummy load.
4. **On the air**, within your license and the injection limits.

## 5. What rate to expect

An SCA subcarrier is a hard channel. It sits where the FM demodulator's noise is
worst, and its injection is limited, so expect to work at the robust end of the
modes. For the layout above, the net bit rate and the signal-to-noise ratio each
mode needs (Es/N0 at the demodulator, from the modem's threshold model) are
these, with one preamble per superframe (the default):

| Mode | Net bit rate | Es/N0 |
|---|---|---|
| QPSK 1/2 | 21.5 kbit/s | 3.3 dB |
| QPSK 3/4 | 34.3 kbit/s | 5.6 dB |
| 16-QAM 1/2 | 43.0 kbit/s | 8.4 dB |
| 16-QAM 3/4 | 68.5 kbit/s | 11.6 dB |
| 64-QAM 2/3 | 90.2 kbit/s | 15.9 dB |

The two channels that need a 384 kHz card carry more in the same modes:

| Mode | 61 to 99 kHz | 20 to 99 kHz | Es/N0 |
|---|---|---|---|
| QPSK 1/2 | 24.1 kbit/s | 50.3 kbit/s | 3.3 dB |
| 16-QAM 1/2 | 48.4 kbit/s | 100.6 kbit/s | 8.4 dB |
| 64-QAM 2/3 | 101.5 kbit/s | 211.1 kbit/s | 15.9 dB |
| 64-QAM 9/10 | 136.2 kbit/s | 283.4 kbit/s | 20.1 dB |
| 256-QAM 9/10 | 181.3 kbit/s | 377.2 kbit/s | 26.1 dB |
| 1024-QAM 9/10 | 227.0 kbit/s | 472.2 kbit/s | 32.2 dB |
| 4096-QAM 9/10 | 272.4 kbit/s | 566.7 kbit/s | 38.2 dB |

QPSK carries one to a few Opus streams. A voice stream is in stereo from 16
kb/s and a music stream from 24 kb/s. Treat 64-QAM and above as something for
strong signals only. You choose the mode at the transmitter; the receiver reads
it from the signal.

### Stereo for weak and strong listeners

A two-layer mode puts the Mid of a stereo program on a strong layer and the Side
on a weak one. A receiver with a weak signal keeps the program in mono, with a
width made from the Mid, and a receiver with a stronger signal hears the true
stereo. Voice in stereo needs 7.7 kb/s in each layer. Each of the three wide channels
gives that in all twelve two-layer modes, a 10 kHz SCA channel only in the
fastest four (2/3 + 2/3 and 3/4 + 2/3), and the 7 and 7.5 kHz channels in none.
Rates and required signal are in
[`ARCHITECTURE_MS_HIER.md`](ARCHITECTURE_MS_HIER.md).

For the throughput and SNR ladder and a comparison with HD Radio, see
[`HD_RADIO_COMPARISON.md`](HD_RADIO_COMPARISON.md). To regenerate the numbers:

```
cmake --build build --config Release --target scorecard benchmark_waterfall
./build/Release/scorecard.exe           # throughput and SNR ladder
./build/Release/benchmark_waterfall.exe # BER/FER waterfalls (AWGN and Watterson HF)
```

## 6. Status

Everything here has been checked in **software loopback and simulation**. In the
AWGN waterfall test, from BPSK 1/2 to 256-QAM 3/4, the codec closes between 0 and
1 dB below the Es/N0 the threshold model gives. **Not** yet tested: a real
exciter's SCA injection, FM multipath, the noise of a real
demodulator high in the baseband, and a real receiver. Those decide whether a
bench result becomes an on-air one. This is a beta and an engineering project,
and it is not a finished broadcast product.
