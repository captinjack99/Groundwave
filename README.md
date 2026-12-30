<img src="assets/icon/groundwave_256.png" width="80" align="right" alt="Groundwave icon: OFDM subcarrier bars with a DC notch and one pilot tone"/>

# Groundwave

*Digital voice, down to earth.*

**Put digital audio on an FM station's SCA subcarrier, in software.**

Groundwave is a software-defined modem that carries digital audio in the
**subsidiary-carrier (SCA)** space of an FM broadcast signal, the room above
the stereo and RDS subcarriers where analog SCA services have long sat at 67
and 92 kHz. A traditional SCA is one mono channel with about 5 kHz of audio.
Groundwave puts a coded **OFDM** signal there that carries up to seven Opus
audio streams at once, each in mono or stereo, with forward error correction.

The waveform is **band-agnostic**, so the same modem also drives a soundcard, a
virtual cable, or any other audio-bandwidth link. FM SCA is the use it was built
for and named after. A Qt 6 desktop program handles live operation and
diagnostics, command-line tools cover scripted use, and the whole chain runs in
**software loopback**, so you can watch it decode before it touches a
transmitter.

> New to SCA, or want to deploy on a real station? See
> [**`docs/FM_SCA.md`**](docs/FM_SCA.md), what the subsidiary carrier is and
> how to put Groundwave on it, and
> [`docs/HD_RADIO_COMPARISON.md`](docs/HD_RADIO_COMPARISON.md) for an honest
> comparison with HD Radio.

> **⚠️ Beta, v0.1.** The DSP core is tested: the transmit and receive chain
> recovers the data it sent in software loopback and over added noise, and each
> push builds and tests on Linux and Windows. The application is young. Expect
> rough edges in the interface, configuration files and command-line flags that
> may still change, and little experience so far with real soundcards and
> radios. Issue reports and feedback are very welcome.

> Formerly published as DSCA-NG.

![build](https://github.com/captinjack99/Groundwave/actions/workflows/build.yml/badge.svg)

## Highlights

- **Complex-baseband OFDM** with a choice of FFT size (64 to 16384), cyclic
  prefix, and pilot spacing, and a preamble defined in the frequency domain.
- **Modulation** from BPSK through 4096-QAM.
- **FEC**: QC-LDPC codes (protograph construction, free of 4-cycles) at 11 code
  rates, decoded by layered min-sum belief propagation, with a **Reed-Solomon**
  outer code on the modes the mode table gives one (16 parity bytes per RS
  codeword, two byte-interleaved codewords when the payload is longer than one
  255-byte codeword). Data is accepted only when it passes its CRC.
- **Audio**: up to seven **Opus** streams, each mono or stereo. Music goes as
  Opus stereo, and voice as a Mid and a Side packet. Each stream is set to voice or music: voice streams
  run Opus's VoIP application with **inband FEC**, and music streams run the
  audio application and rely on packet loss concealment. A stream can also carry
  **DRED** (Opus Deep REDundancy) when libopus was built with it (see below) and
  the configuration file asks for it. The program shows which protection each
  stream has.
- **Stereo on two layers**: twelve modes put the Mid of a stereo program on a
  strong QPSK layer and the Side on a weak one. A listener with a weak signal
  keeps the whole program in mono, with a width made from the Mid, and a
  listener with a stronger signal hears the true stereo. The change is a
  crossfade, without a gap. The presets **Stereo Voice**, **Stereo Music**, and
  the three **Stereo FM** ones set it up. See
  [`docs/ARCHITECTURE_MS_HIER.md`](docs/ARCHITECTURE_MS_HIER.md) for the rates,
  the signal each layer needs, and the limits.
- **The station says what it sends**: its name, and for each stream a name, mono
  or stereo, voice or music, and the packet length, about once a second and in
  at most 1 % of the payload. A listener needs the channel's settings only: every
  stream that arrives is played, and the receive panel shows the names and has a
  check box to turn a stream off. Names are entered in the stream panel.
- **Receiver**: reads the mode and its place in the stream from the pilots, with
  no header in the frames, and corrects carrier and sample-rate offsets (AFC,
  AGC, SFO tracking). The operator chooses the mode at the transmitter.
- **Qt 6 GUI**: live spectrum and waterfall, constellation, eye diagram, scope,
  channel response, link budget, per-stream settings and level meters, alarms,
  and presets saved in a JSON configuration file.
- **Command-line tools**: `gw_encode`, `gw_decode`, and `gw_modem` for
  headless and scripted use.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the design.

## What it's for

An FM station has spare subcarrier capacity that it mostly does not use. Analog
SCA has filled that space for decades with low-fidelity mono services such as
reading services for the visually impaired, second-language and ethnic
programming, niche music, background-music feeds, and simple data. Groundwave
brings that space up to date:

- **More programs in the same slot.** Several Opus streams where analog SCA
  carried one mono channel, in stereo where the bit rate allows: from 16 kb/s a
  stream for voice and 24 kb/s for music. Stereo on two layers needs a wider
  channel than SSB: a 2.3 kHz channel cannot carry it.
- **Better audio.** Opus in place of a narrow analog subcarrier.
- **Protection against errors.** LDPC and Reed-Solomon coding, with Opus's own
  loss protection behind them, cover short fades that an analog channel would
  let through as noise.
- **Royalty-free.** Open OFDM and open Opus, with no license fee per receiver or
  per broadcaster.

Because the waveform is band-agnostic, the same software is also a general OFDM
audio modem, useful for VHF and UHF amateur digital voice, point-to-point audio
over a virtual cable, or learning how a coded OFDM link works, since each stage
is on screen.

> **Status:** validated in software loopback and simulation, and not yet proven
> off the air with a real exciter and receiver. See the caveats in
> [`docs/FM_SCA.md`](docs/FM_SCA.md) and
> [`docs/HD_RADIO_COMPARISON.md`](docs/HD_RADIO_COMPARISON.md).

## Repository layout

| Path | Contents |
|------|----------|
| `include/`, `src/` | Core DSP library (`gw_core`): OFDM, LDPC, framing, codecs, modem |
| `gui/`, `main.cpp` | Qt6 application (`groundwave`) |
| `cli/` | Command-line tools |
| `docs/` | The [FM SCA guide](docs/FM_SCA.md) and the [HD Radio comparison](docs/HD_RADIO_COMPARISON.md) |
| `tests/` | Unit + integration tests (run via `ctest`) and the GUI walker |
| `vcpkg-overlay/` | Overlay port to build libopus with DRED enabled |
| `external/` | Vendored single-header dependencies (miniaudio) |

## Building

Requires **CMake ≥ 3.16**, a **C++17** compiler and **libopus**. **Qt 6** is
needed only for the GUI: `-DBUILD_GUI=OFF` builds the core library, the CLI
tools and the test suite with no Qt on the machine at all (only the
`engine_test_*` programs, `gui_rate_test`, `gui_repair_test`,
`gui_session_test`, and `stereo_send_test` need the GUI build). The
`ctest --test-dir` lines below need CMake 3.20; with an older one, run `ctest`
from inside the build directory.

> **CPU requirements.** The binaries, the published release included, run
> on any x86-64 CPU. `ENABLE_SIMD` (default `ON`) adds AVX2/FMA kernels in one
> translation unit of their own, and they are used only when the CPU and the
> operating system report AVX2 and FMA at run time; everything else is
> compiled for the baseline instruction set. `-DENABLE_SIMD=OFF` leaves the
> kernels out.

### Windows (MSVC + vcpkg)

`vcpkg.json` is a manifest: the toolchain file installs the pinned libopus
into the build tree at configure time, so there is no separate
`vcpkg install` step. `builtin-baseline` fixes the ports catalog, so the same
tag builds against the same Opus version months apart.

```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake `
  -DBUILD_GUI=ON -DBUILD_TESTS=ON -DBUILD_CLI=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure -j 8
```

The full test suite takes about an hour and a half one test at a time on a recent
desktop PC; `-j 8` runs eight at once.

Qt 6 is **not** in the manifest (building it from source under vcpkg takes the
better part of an hour). Install it separately (with the Qt online installer, or a
classic-mode `vcpkg install qt6:x64-windows`) and point the build at it with
`-DCMAKE_PREFIX_PATH=<your Qt6 prefix>`. A classic-mode vcpkg Qt6 next to the
toolchain file is picked up automatically.

See [`BUILD_WINDOWS.md`](BUILD_WINDOWS.md) for the detailed Windows setup
(Qt install, deployment, troubleshooting).

The programs need Windows 10 version 1903 or later to open files and folders
whose names have letters outside the system's code page (a user folder named
"Łukasz", for example).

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

DRED packet-loss recovery requires a libopus built with deep PLC. With a stock
libopus the program builds and runs, DRED does nothing, and streams fall back to the
concealment Opus offers without it. To enable it, select the manifest's `dred`
feature, point vcpkg at the overlay port, and set `opus_dred_frames` on the
stream in the configuration file:

```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake `
  -DVCPKG_OVERLAY_PORTS=vcpkg-overlay -DVCPKG_MANIFEST_FEATURES=dred
```

See [`vcpkg-overlay/README.md`](vcpkg-overlay/README.md).

## Running

- **GUI**: launch `groundwave`. Pick a preset (the Presets menu, or Ctrl+1
  to Ctrl+9 and Ctrl+0), press **TX**
  (F5), and the built-in software loopback runs the transmitter and the receiver.
  The diagnostics panels show the live constellation, spectrum, eye, and sync
  state.
- **Command line**: `gw_encode` and `gw_decode` move audio to and from the
  carrier's stream as files (the same signal the GUI sends). `-F`, `-s`, and `-c`
  pick the FFT size, sample rate, and center frequency, and must match at both
  ends. So must the preamble's length, which follows from `-m`, `-f`,
  `--declare`, or `--long-syms`; the decoder reads the mode itself from the
  signal. `gw_encode --station` and `--stream-name` put names in the file, and
  `gw_decode` prints what the station says of itself; `--stream` picks one of
  several streams. A file that starts or ends part way through a transmission
  decodes up to its last whole codeword. A transmission starts with a preamble
  and then sends one per superframe of 64 frames; `--preambles cadence` in
  `gw_encode` and `gw_modem` sends about one a second instead, and
  `--preambles none` sends no more. In the window the choice stands in the TX
  panel as **At the start and once per superframe**, **Repeated**, and **At the
  start only**; a saved configuration and a custom preset keep it
  (`"preambles"`: `beacon`, `cadence`, or `none`, per carrier), and `--plan`
  takes it from the file. It can be changed on the air without stopping the
  stream, and the net rate shown follows it. With `none`, a receiver run with
  `--no-pilot-search` finds the station only from its start. The receiver needs
  no setting. `gw_modem` runs a live
  session: software loopback (with optional noise and a test clock slip),
  transmit or receive on real audio devices, or a loop through a virtual cable.
  It takes `--station`, `--stream-name`, and `--stream` as the two file tools do.
  `gw_decode` exits 3 when it finds nothing to decode. For stereo, `gw_encode`
  and `gw_modem` take `--stereo auto|mono|opus|ms`, `--layers <mid
  rate>+<side rate>`, `--alpha 1|2`, `--mid-bps`, and `--side-bps`, and
  `gw_decode` takes `--side received|blend`. Run any tool with `--help` for its
  options.

## Tests

`ctest` runs the full suite: DSP primitives, the OFDM chain and FFT-window
tolerance, LDPC, Reed-Solomon, the air interface and receiver, the real-IF
passband link, an AWGN waterfall gate against the threshold model, configuration
files, and a `gw_encode` to `gw_decode` round trip at every mode the tools
accept. `ctest -N` lists the current set. A GUI build adds tests that run the
program's audio engine and main window. The GUI walker
([`tests/gui_walker.cpp`](tests/gui_walker.cpp)) is a separate manual harness
that operates the GUI controls with the engine running. It keeps its settings in
a scratch INI store, so it never touches your own preferences.

## License

SPDX-License-Identifier: MIT. See [`LICENSE`](LICENSE), which also lists the
third-party components (Qt 6, libopus, miniaudio) that keep their own terms.
