<img src="assets/icon/groundwave_256.png" width="80" align="right" alt="Groundwave icon: OFDM subcarrier bars with a DC notch and one pilot tone"/>

# Groundwave

*Digital voice, down to earth.*

**Put digital audio on an FM station's SCA subcarrier — in software.**

Groundwave is a software-defined modem that carries broadcast-quality
digital audio in the **subsidiary-carrier (SCA)** space of an FM
broadcast signal: the spare room above the stereo and RDS subcarriers,
the classic 67 / 92 kHz real estate that analog SCA and HD2/HD3 already
use. Where a traditional SCA puts a single noisy ~5 kHz mono channel on
the subcarrier, Groundwave puts a coded **OFDM** waveform there carrying
**several Opus-coded stereo programs at once**, with forward error
correction and graceful degradation — open codecs, no vocoder chips, and
every dB of the link visible on screen.

The waveform is **band-agnostic**, so the same modem drives any
audio-bandwidth channel — a soundcard, a virtual cable, a VHF/UHF link —
but FM SCA is the use case it was built for and named after. A Qt6
desktop app handles live operation and diagnostics, command-line tools
cover scripted use, and the whole chain runs in **software loopback** so
you can watch it decode end-to-end before it ever touches a transmitter.

> New to SCA, or want to deploy on a real station? See
> [**`docs/FM_SCA.md`**](docs/FM_SCA.md) — what the subsidiary carrier is and
> how to put Groundwave on it — and
> [`docs/HD_RADIO_COMPARISON.md`](docs/HD_RADIO_COMPARISON.md) for an honest,
> numbers-backed comparison against HD Radio.

> **⚠️ Beta — v0.1.** The DSP core is well tested (the full TX→RX chain
> decodes bit-exact in software loopback and over AWGN, with a 25-suite
> test gate) but the application is young. Expect rough edges in the UI
> and workflow, config formats and CLI flags that may still change, and
> hardware-radio paths that are still being shaken out on real soundcards.
> Issue reports and feedback are very welcome.

> Formerly published as DSCA-NG.

![build](https://github.com/captinjack99/Groundwave/actions/workflows/build.yml/badge.svg)

## Highlights

- **Complex-baseband OFDM** physical layer with configurable FFT size
  (64–16384), cyclic prefix, pilot spacing, and frequency-domain preamble
  for correct-by-construction channel estimation.
- **Modulation** from BPSK through QAM-4096, plus **hierarchical
  modulation** (HP/LP layers) for graceful-degradation stereo via a
  Mid/Side split.
- **FEC**: girth-conditioned **QC-LDPC** (protograph construction, 4-cycle
  free) over 11 code rates, decoded by **ORBGRAND**, layered min-sum BP, or
  iterative **BICM-ID**, with an optional **Reed-Solomon** outer code.
- **Audio**: per-stream **Opus** encode/decode (up to 8 streams), with
  optional **DRED** (Opus 1.5 Deep REDundancy) neural packet-loss recovery
  and inband-FEC fallback.
- **Adaptive link**: VCM/AMC ModCod scheduling, in-band PLS signalling,
  AFC/AGC, and sample-rate-offset (SFO) correction for clock drift.
- **Qt6 GUI**: live spectrum + waterfall, constellation, eye diagram,
  time-domain scope, channel response, link budget, per-stream mixer,
  alarms, and a preset system with JSON config persistence.
- **CLI tools**: `gw_encode`, `gw_decode`, and `gw_modem` for
  headless / scripted use.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) and
[`docs/ARCHITECTURE_MS_HIER.md`](docs/ARCHITECTURE_MS_HIER.md) for the design.

## What it's for

The driving idea: an FM station already has spare subcarrier capacity it
mostly isn't using. Analog SCA has filled that space for decades with
low-fidelity mono services — reading services for the visually impaired,
second-language and ethnic programming, niche music, background-music
feeds, simple data. Groundwave brings that space up to date:

- **More programs in the same slot.** Several Opus stereo (or mono)
  streams where analog SCA carried one mono channel.
- **Far better audio.** Full-band Opus instead of a band-limited analog
  subcarrier, and it stays clean down to low bitrates where HD2/HD3's
  codec turns swishy.
- **It degrades instead of dropping.** FEC plus Opus inband-FEC/DRED ride
  through fades rather than muting; adaptive modcod trades rate for reach
  as the channel changes.
- **Royalty-free, top to bottom.** Open OFDM, open Opus, no per-receiver
  or per-broadcaster license.

Because the waveform is band-agnostic, the same software is also a
general OFDM audio modem — useful for VHF/UHF amateur digital voice,
point-to-point audio over a virtual cable, or just learning how a modern
coded-OFDM link works, since every stage is on screen.

> **Status:** validated in software loopback and Monte-Carlo simulation,
> not yet proven off-air on a real exciter and receiver. See the honest
> caveats in [`docs/FM_SCA.md`](docs/FM_SCA.md) and
> [`docs/HD_RADIO_COMPARISON.md`](docs/HD_RADIO_COMPARISON.md).

## Repository layout

| Path | Contents |
|------|----------|
| `include/`, `src/` | Core DSP library (`gw_core`): OFDM, LDPC, framing, codecs, modem |
| `gui/`, `main.cpp` | Qt6 application (`groundwave`) |
| `cli/` | Command-line tools |
| `docs/` | The [FM SCA guide](docs/FM_SCA.md), [HD Radio comparison](docs/HD_RADIO_COMPARISON.md), and Mid/Side design notes |
| `tests/` | Unit + integration tests (run via `ctest`) and the GUI walker |
| `vcpkg-overlay/` | Overlay port to build libopus with DRED enabled |
| `external/` | Vendored single-header dependencies (miniaudio) |

## Building

Requires **CMake ≥ 3.16**, a **C++17** compiler, **Qt 6**, and **libopus**.

### Windows (MSVC + vcpkg)

```powershell
vcpkg install opus:x64-windows
cmake -B build -G "Visual Studio 17 2022" -A x64 ^
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake ^
  -DBUILD_GUI=ON -DBUILD_TESTS=ON -DBUILD_CLI=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

See [`BUILD_WINDOWS.md`](BUILD_WINDOWS.md) for the detailed Windows setup
(Qt install, deployment, troubleshooting).

### Linux

```bash
sudo apt install build-essential cmake ninja-build libopus-dev pkg-config \
  qt6-base-dev qt6-base-private-dev libgl1-mesa-dev
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_GUI=ON -DBUILD_TESTS=ON -DBUILD_CLI=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

### macOS

```bash
brew install opus qt@6 cmake ninja
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$(brew --prefix qt@6)" \
  -DBUILD_GUI=ON -DBUILD_TESTS=ON -DBUILD_CLI=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

### Optional: DRED-enabled libopus

DRED neural packet-loss recovery requires a libopus built with deep-PLC.
The stock libopus builds fine — DRED is simply inert and the modem falls
back to inband FEC. To enable it, build opus from the overlay port:

```
vcpkg install "opus[core,dred]:x64-windows" --overlay-ports=vcpkg-overlay
```

See [`vcpkg-overlay/README.md`](vcpkg-overlay/README.md).

## Running

- **GUI**: launch `groundwave`. Pick a preset (F2–F8), press **TX**, and the
  built-in software loopback runs the full TX→RX chain; the diagnostics
  panels show the live constellation, spectrum, eye, and sync state.
- **CLI**: `gw_encode` / `gw_decode` move audio ↔ modem frames as
  files; `gw_modem` runs a live session — software loopback (with
  optional AWGN), TX/RX against real audio devices, or a virtual-cable
  end-to-end loop. Run any tool with `--help` for options.

## Tests

`ctest` runs the full suite (DSP primitives, OFDM chain, LDPC, Reed-Solomon,
PLS, SFO, DRED, hierarchical mod, and an end-to-end integration test that
drives the complete TX→RX engine). The GUI walker
([`tests/gui_walker.cpp`](tests/gui_walker.cpp)) is a separate manual QA
harness that exercises every GUI control with the engine running.

## License

See [`LICENSE`](LICENSE).
