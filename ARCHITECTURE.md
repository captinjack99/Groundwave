# Groundwave v2 — Ground-Up Rebuild

> **Context.** Groundwave is a software-defined modem for carrying digital
> audio on an FM station's SCA subcarrier (and, since the waveform is
> band-agnostic, on any audio-bandwidth channel). For what that means and how
> to deploy it, see [`README.md`](README.md) and [`docs/FM_SCA.md`](docs/FM_SCA.md).
> This document is the engineering record of the **v2 rewrite** — the v1 bugs
> that forced it and the principles that replaced them.

## Critical Bugs Found in v1

### 1. Preamble / Channel Estimation Fundamentally Broken
The preamble is generated as **time-domain** pseudo-random complex samples:
```cpp
// TX: generates time-domain samples directly
preamble_long_[i] = complex(cos(phase), sin(phase));
```
But `processPreamble()` takes the **FFT of received samples** and divides by
this time-domain reference as if it were a frequency-domain reference:
```cpp
fft_->forward(fft_input_, fft_output_);
h1[i] = fft_output_[i] / preamble_long_[i];  // WRONG: mixing domains
```
**Fix:** Preamble must be defined in the **frequency domain** (known BPSK
symbols on all active subcarriers), then IFFT'd for transmission. The receiver
FFTs the received preamble and divides by the known frequency-domain reference.

### 2. Transmitter Uses Legacy Real-Only Path
`buildAndModulateFrame()` calls `modulate()` and `generatePreamble()` which
return `SampleBuffer` (real float), **discarding the Q channel entirely**.
The complex baseband architecture was added to the modulator but never
connected to the transmitter or soundcard modem.

### 3. Frame Format TX/RX Mismatch
- TX `FrameBuilder::addPacket()` writes `[stream_id(1B)][length(1B)]`
- RX `FrameParser::parse()` reads `[packet_size(2B)]` (big-endian uint16)
These don't match. Different byte offsets cascade into total corruption.

### 4. Namespace Inconsistency
- `OFDMModulator` in `gw::`
- `OFDMDemodulator` in `gw::modulation::`
This causes confusing include paths and link errors.

### 5. GRAND `__builtin_popcount` — Not Portable
MSVC doesn't support `__builtin_popcount`. Need `_mm_popcnt_u32` or a
portable fallback.

### 6. Half-Implemented Subsystems Polluting Core
FBMC-OQAM, MIMO, polyphase filters, integer CFO, adaptive ModCod,
hierarchical modulation — all partially implemented, none integrated
into a working signal chain. These create compilation issues and
confuse the architecture.

---

## v2 Architecture Principles

1. **Complex baseband throughout** — No legacy real paths. Every DSP
   block operates on `std::complex<float>`.

2. **Frequency-domain preamble** — Known BPSK symbols defined in freq
   domain, IFFT'd for TX. RX FFTs received preamble, divides by known
   freq symbols. Correct by construction.

3. **One namespace** — Everything in `gw::`. No nested namespaces for
   core components.

4. **Incremental build** — Core chain first, loopback verified, then
   features added one at a time.

5. **MSVC-portable** — No GCC builtins. Use `<bit>` header (C++20) or
   portable fallbacks.

6. **Single air format** — Unambiguous packet and container layout,
   documented in one place, used identically by TX and RX.

---

## Signal Chain (as built today)

```
TX: Audio → Opus (per stream) → packets (CarrierTx::push)
    → codeword containers (pointer and sequence header, CRC-32)
    → scrambler → Reed-Solomon outer code (the modes that have one)
    → QC-LDPC encode → bit permutation → QAM map (with the mode's repetitions)
    → cell interleaver over the codeword stream
    → data cells of a fixed-length frame; mode and frame counter as signs on
      the pilots; a preamble before frames with f mod P_pre = 0
    → OFDM mod (IFFT + CP, optional PAPR reduction and overlap-add CP
      windowing) → TX channelizer (level, ramps, interpolation to the device
      rate, mixer) → Soundcard

RX: Soundcard → DC blocker (optional, real input) → RX channelizer (mixer,
    channel lowpass down to the OFDM rate, squelch, AGC)
    → sample-rate tracking resampler (when AFC is on)
    → preamble search on the long block, carrier offset check
    → CP remove → FFT
    → channel estimate (from the preamble and the pilots; Wiener or local
      interpolation, chosen per preamble) → mode and frame counter read from
      the pilots → equalize (noise variance per cell)
    → cell deinterleaver → impulse detector (robust modes) → codeword assembly
    → soft demap (piecewise-linear, exact max-log values) → sum of the
      repeated copies → bit deinterleave
    → layered min-sum BP (25 iterations) → Reed-Solomon → descrambler
    → container CRC-32 → packets (CRC-16 each) → Opus → Audio
```

## What Is Sent

**Packet.** The unit the application hands to a carrier.

```
[stream: 3 bits][length: 11 bits][flags: 2 bits, zero] [data: length bytes] [CRC-16: 2B]
```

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
16, fixed by the modes the carrier declares or pinned in its plan), sent before
frames with f mod P_pre = 0, where P_pre is a power of two that puts the
preambles about 1 s apart.

## Build Phases

### Phase 1: Core DSP Chain (this session)
- types.hpp — Core types, enums, constants
- fft_engine.hpp/cpp — built-in radix-2 DIT Cooley-Tukey engine with
  precomputed twiddles (no external FFT library); an optional FFTW3
  single-precision backend sits behind `-DUSE_FFTW3=ON`
- symbol_mapper.hpp/cpp — QAM map/demap with soft output
- ofdm.hpp/cpp — Modulator + Demodulator + Synchronizer
- frame.hpp/cpp — Frame builder + parser
- codec.hpp/cpp — Simple repetition/no-FEC placeholder
- loopback_test.cpp — End-to-end verification
- CMakeLists.txt

### Phase 2: FEC + Audio
- LDPC encoder/decoder (planned as DVB-S2 matrices; built as the project's
  own girth-conditioned QC-LDPC protograph codes, 11 rates, Short and
  Normal blocks)
- Opus codec integration
- Bit interleaver

### Phase 3: Soundcard + I/Q
- Soundcard modem (miniaudio)
- I/Q up/downconversion
- AGC

### Phase 4: GUI
- Qt6 Widgets application (single implementation)
- Spectrum/constellation display
- Preset system

### Phase 5: Advanced Features
- Hierarchical modulation
- Adaptive ModCod
- PAPR reduction
