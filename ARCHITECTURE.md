# Groundwave architecture

Groundwave is a software-defined modem for carrying digital audio on an FM
station's SCA subcarrier, and, since the waveform is band-agnostic, on any
audio-bandwidth channel. For what that means and how to deploy it, see
[`README.md`](README.md) and [`docs/FM_SCA.md`](docs/FM_SCA.md).

## Principles

1. **Complex baseband throughout.** Signal processing operates on
   `std::complex<float>`.
2. **Frequency-domain preamble.** Known symbols are defined in the frequency
   domain and IFFT'd for transmission. The receiver FFTs what it receives and
   divides by the known symbols.
3. **One namespace.** Everything is in `gw::`.
4. **Portable C++17**, with no compiler-specific builtins outside guarded code.
5. **One air format.** The packet and container layout is defined in one place
   and used by the transmitter and the receiver.

## Signal chain

```
TX: Audio → Opus (per stream) → packets (CarrierTx::push)
    → codeword containers (pointer and sequence header, CRC-32)
    → scrambler → Reed-Solomon outer code (the modes that have one)
    → QC-LDPC encode → bit permutation → QAM map (with the mode's repetitions)
    → cell interleaver over the codeword stream
    → data cells of a fixed-length frame; mode and frame counter as signs on
      the pilots; a preamble before the first frame and then before frame 0 of
      each superframe (or before every frame with f mod P_pre = 0, or none)
    → OFDM mod (IFFT + CP, optional PAPR reduction and overlap-add CP
      windowing) → TX channelizer (level, ramps, interpolation to the device
      rate, mixer) → Soundcard

RX: Soundcard → DC blocker (optional, real input) → RX channelizer (mixer,
    channel lowpass down to the OFDM rate, squelch, AGC)
    → sample-rate tracking resampler (when AFC is on)
    → search, on two ways at once: the preamble's long block, or the cyclic
      prefixes of all symbols and then the pilots; carrier offset check
    → CP remove → FFT
    → channel estimate (from the preamble and the pilots; Wiener or local
      interpolation, chosen per preamble) → mode and frame counter read from
      the pilots → check for lost samples → refresh of paths, delays, offset,
      drift, and noise from the frame's pilots → equalize (noise variance per
      cell)
    → cell deinterleaver → impulse detector (robust modes) → codeword assembly
    → soft demap (piecewise-linear, exact max-log values) → sum of the
      repeated copies → bit deinterleave
    → layered min-sum BP (25 iterations) → Reed-Solomon → descrambler
    → container CRC-32 → packets (CRC-16 each) → Opus → Audio
```

## What is sent

**Streams.** The application sends up to seven audio streams, each coded as one
Opus channel, or in stereo as an Opus stereo packet or a Mid and a Side packet.
Stream number 7 is reserved.

**Packet.** The unit the application hands to a carrier.

```
[stream: 3 bits][length: 11 bits][flags: 2 bits] [data: length bytes] [CRC-16: 2B]
```

The flags name an ordinary, Mid, or Side packet in an ordinary mode, and number
a stereo pair in a two-layer mode.

**Two layers.** Twelve modes send two QPSK codeword streams on the same cells,
joined into 16 points: the Mid on the strong layer and the Side on the weak one
([`docs/ARCHITECTURE_MS_HIER.md`](docs/ARCHITECTURE_MS_HIER.md)).

**Container.** The information bytes of one codeword. Packets run across
containers.

```
[pointer: 11 bits][sequence: 5 bits] [data: C - 6 bytes] [CRC-32: 4B]
```

The pointer gives the first packet header that starts in the container
(0x7FF: none). A packet that fails its CRC-16 and a container that fails its
CRC-32 are dropped. `include/link_modes.hpp` is the authoritative definition.

**Codeword stream.** The mode table fixes constellation, code rate, outer code,
and repetition. Containers are scrambled, coded, and mapped into a continuous
stream of codewords that runs across frame boundaries. Codeword numbering and
the cell interleaver (convolutional for the robust broadcast modes, block for
the dense ones) are laid out over superframes of 64 frames; the last codeword
of a period is shortened, repeated, or followed by filler so that the period
ends on it (`include/air_frame.hpp`, `include/air_codeword.hpp`,
`include/air_stream.hpp`).

**Frame.** A fixed number of OFDM symbols, at least 100 ms, with no header.

**Pilot word.** The signs on the pilots are the product of the pilot value, a
plan-seeded pattern, a static 8-bit word that carries the mode, and the pattern
of the frame counter (0 to 63). A receiver that tunes in reads the mode and the
counter from them (`include/air_pilots.hpp`).

**Preamble.** A short training block and K identical long symbols (K = 2 to
16, fixed by the modes the carrier declares or pinned in its plan). One stands
before the first frame of every transmission. After it the transmitter sends,
by its setting (`AirPreambles`), one before frame 0 of each superframe of 64
frames (the beacon, the default), one before every frame with f mod P_pre = 0,
where P_pre is a power of two that puts them about 1 s apart (the cadence), or
none. The setting is `FrameParams::preambles` (`"preambles"` in a
configuration file). Between two beacons the preambles of the cadence would take 3 to 11 % of
the air time on the presets and the channels of the list; the beacon takes 0.2
to 1.5 %. A receiver is not told the setting and goes by what it finds.

**Tuning in without a preamble.** Beside the search for preambles the receiver
adds up the cyclic prefixes over up to 512 symbols and tries each peak against
the pilot pattern, which gives the symbol's place in the frame and the whole
subcarriers of the offset (`include/air_search.hpp`).
An attempt then reads the word and the counter from the pilots, symbol by
symbol, starting at any symbol (`include/air_tune_in.hpp`). A second reading of
the counter confirms the lock, or the first container that decodes, whichever is
earlier. The channel for the first frames comes from their pilots. A narrow
interferer is filtered out ahead of this search. The search also runs beside a
lock on which nothing decodes, and what it finds elsewhere moves the lock
(`src/carrier_air_search.inl`).

**Between preambles.** In a lock the mode and the counter are known, so every
pilot is. The receiver fits paths, delays, the carrier offset, and the clock's
drift to the pilots of the last symbols and refreshes the channel estimate with
them (`src/ofdm_pilot_refresh.inl`). It keeps a noise figure for each carrier
(`include/cell_noise.hpp`), and one for each symbol that a burst of noise lies
on. When the pilots stop fitting, it looks for a step in time, samples lost or
repeated on the way in, and reads the frame again with the step taken out
(`src/carrier_slip.inl`).

## In the library and out of reach of a user

The source tree holds code that no part of the program or the command-line tools
uses on the air: the ORBGRAND decoder, iterative demapping (BICM-ID), the
PLS signaling block, and the MIMO pipeline. Some of these still have menu items or configuration keys. The program says they are
not available when one is turned on.

## FFT

The FFT is a built-in radix-2 transform. An FFTW 3 backend can be selected with
`-DUSE_FFTW3=ON`.
