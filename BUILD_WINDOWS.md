# Groundwave — Windows Build Guide
## Visual Studio 2022 + vcpkg + Qt6

---

## Prerequisites

### 1. Visual Studio 2022

Download from https://visualstudio.microsoft.com/downloads/

During install, select the **"Desktop development with C++"** workload.
This gives you MSVC 19.x, CMake, and the Developer PowerShell.

Verify in Developer PowerShell:
```powershell
cl.exe
# Should print: Microsoft (R) C/C++ Optimizing Compiler Version 19.xx.xxxxx
cmake --version
# Should print: cmake version 3.28+ (bundled with VS)
```

### 2. vcpkg (Package Manager)

```powershell
# Clone vcpkg to a permanent location (e.g., C:\vcpkg)
cd C:\
git clone https://github.com/microsoft/vcpkg.git
cd vcpkg
.\bootstrap-vcpkg.bat

# Add to your PATH (or set VCPKG_ROOT)
[Environment]::SetEnvironmentVariable("VCPKG_ROOT", "C:\vcpkg", "User")
[Environment]::SetEnvironmentVariable("Path", "$env:Path;C:\vcpkg", "User")

# Restart your terminal after setting env vars
```

### 3. Install Dependencies via vcpkg

**Opus needs no manual step.** `vcpkg.json` in the repository root is a vcpkg
*manifest*: when you configure with the vcpkg toolchain file, vcpkg installs
libopus into `build/vcpkg_installed/` automatically, at the version fixed by
the manifest's `builtin-baseline`. That pin is what makes two builds of the
same tag, months apart, link the same Opus.

**Qt 6 is separate.** It is deliberately not in the manifest — building Qt
from source under vcpkg takes the better part of an hour — so install it once,
either through vcpkg or with the Qt online installer described just below:

```powershell
cd C:\vcpkg

# 20-40 minutes on first build — go get coffee
.\vcpkg install qt6:x64-windows
.\vcpkg list | Select-String "qt6-base"
# Should show:
#   qt6-base:x64-windows   6.x.x     ...
```

A Qt 6 installed this way sits next to the toolchain file and the build finds
it without further flags. For any other Qt, pass
`-DCMAKE_PREFIX_PATH=<your Qt6 prefix>`.

Skip Qt entirely if you only want the core library, the CLI tools and the
tests: configure with `-DBUILD_GUI=OFF` (see *Tests-only build* below).

**Alternative: Qt Online Installer** — If you already have Qt6 installed via
the Qt online installer (https://www.qt.io/download-qt-installer-oss), you
can skip the vcpkg Qt6 install. Set `CMAKE_PREFIX_PATH` to your Qt install:
```powershell
$env:CMAKE_PREFIX_PATH = "C:\Qt\6.7.0\msvc2019_64"
```

---

## Build Steps

Open **Developer PowerShell for VS 2022** (from Start menu or VS).

### Extract the project

```powershell
# Navigate to where you extracted the zip
cd C:\Users\YourName\Projects\groundwave
```

### Configure

```powershell
# With vcpkg (recommended — installs Opus from the manifest and picks up a
# classic-mode vcpkg Qt6 automatically)
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake" `
    -DCMAKE_BUILD_TYPE=Release
```

You should see vcpkg install libopus from the manifest, then:
```
-- Running vcpkg install - done
-- FFT backend: built-in radix-2
-- Found Opus via CMake config
-- Configuring done
-- Generating done
```

If you're using the Qt Online Installer instead of vcpkg Qt6:
```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake" `
    -DCMAKE_PREFIX_PATH="C:\Qt\6.7.0\msvc2019_64" `
    -DCMAKE_BUILD_TYPE=Release
```

### Build

```powershell
cmake --build build --config Release --parallel
```

### Run Tests

```powershell
cd build
ctest -C Release --output-on-failure -j 8
```

The full suite takes about an hour and a half one test at a time on a recent
desktop PC; `-j 8` runs eight at once.

Expected output ends with every registered suite passing:
```
100% tests passed, 0 tests failed out of <N>
```
`<N>` grows as suites are added — `ctest -N` lists the current set. Each suite
carries its own `TIMEOUT`, so a hung suite is reported by name instead of
stalling the run.

Each suite is a standalone executable that prints per-assertion detail
when run directly, e.g.:
```powershell
.\Release\gui_test.exe
```

### Run the GUI

```powershell
.\Release\groundwave.exe
```

In manifest mode vcpkg copies only the manifest's own DLLs (libopus) next to
the executables. A Qt 6 installed separately — classic-mode vcpkg or the Qt
installer — is not copied, so a freshly built `groundwave.exe` (and
`gui_walker.exe`) stops at start-up with 0xC0000135 until Qt's DLLs and the
`platforms\qwindows.dll` plugin can be found. Either run `windeployqt` once
per build directory:
```powershell
# Find windeployqt (vcpkg or Qt installer)
C:\vcpkg\installed\x64-windows\tools\Qt6\bin\windeployqt.exe .\Release\groundwave.exe
# OR from Qt installer:
C:\Qt\6.7.0\msvc2019_64\bin\windeployqt.exe .\Release\groundwave.exe
```
or, for a vcpkg Qt, put its `bin` directory on `PATH` and copy the platform
plugin beside the executable:
```powershell
$env:Path = "C:\vcpkg\installed\x64-windows\bin;" + $env:Path
New-Item -ItemType Directory -Force .\Release\platforms | Out-Null
Copy-Item C:\vcpkg\installed\x64-windows\Qt6\plugins\platforms\qwindows.dll .\Release\platforms\
.\Release\groundwave.exe
```

The GUI keeps its preferences in the registry under
`HKCU\Software\Groundwave\MainWindow`. The GUI walker
(`.\Release\gui_walker.exe <log> all <seed>`) operates every control, so it
redirects its settings to a scratch INI store under `%TEMP%` and leaves those
preferences alone.

---

## Build Options

| Option | Default | Description |
|--------|---------|-------------|
| `BUILD_GUI` | `ON` | Build the Qt6 GUI. `OFF` removes the Qt6 dependency entirely — no `find_package(Qt6)`, no GUI translation units |
| `BUILD_CLI` | `ON` | Build the command-line tools |
| `BUILD_TESTS` | `ON` | Build test executables (registration lives in `tests/CMakeLists.txt`) |
| `GW_ENABLE_AUDIO` | `ON` | Enable real soundcard I/O via miniaudio |
| `ENABLE_SIMD` | `ON` | Build the AVX2/FMA kernels, used only on CPUs that have them (see below) |
| `USE_FFTW3` | `OFF` | Use FFTW3 single-precision instead of the built-in FFT |
| `GW_ALLOW_SYNCED_BUILD_DIR` | `OFF` | Allow a build directory inside a cloud-synced folder (see *Troubleshooting*) |

**About `ENABLE_SIMD`.** `ON` compiles `src/simd_avx2.cpp` — and only that
file — with `/arch:AVX2`; the rest of the tree is compiled for the baseline
x86-64 instruction set. The kernels in it are called only after a run-time
check that the CPU and the operating system support AVX2 and FMA
(`gw::cpuHasAvx2Fma()`, `include/cpu_features.hpp`), so the same binary runs
on any x86-64 CPU, including a VM that masks AVX2 out of CPUID, and takes the
scalar path there. `OFF` leaves the kernels out altogether.

Example with hardware audio enabled:
```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake" `
    -DGW_ENABLE_AUDIO=ON
```

---

## Troubleshooting

### "The build directory is inside a cloud-synced folder"
- The configure step refuses a build directory under Google Drive, OneDrive,
  Dropbox or iCloud: the sync client uploads every object file and locks it
  while the compiler and the linker are still writing it. A Windows
  `Documents` folder is often inside OneDrive
- The source can stay where it is. Put only the build tree elsewhere:
  `cmake -S . -B C:\build\groundwave ...`, then use that path wherever this
  guide says `build`
- To do that once for every build, add a `CMakeUserPresets.json` (git-ignored)
  whose `binaryDir` points outside the synced folder and configure with
  `cmake --preset <name>`
- `-DGW_ALLOW_SYNCED_BUILD_DIR=ON` builds there anyway

### "Could not find Qt6"
- Verify: `C:\vcpkg\installed\x64-windows\share\Qt6\Qt6Config.cmake` exists
- Or set `-DCMAKE_PREFIX_PATH=<your Qt6 path>`

### "Could not find Opus"
- The manifest install must have run: the configure log should contain
  `Running vcpkg install - done`, and
  `build\vcpkg_installed\x64-windows\share\Opus\OpusConfig.cmake` should exist
- Manifest mode only engages when `-DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake`
  is passed; without it, nothing installs Opus
- The CMake output should say "Found Opus via CMake config"

### LNK2019 unresolved externals for Opus
- Make sure you're using `x64-windows` triplet, not `x86-windows`
- Rebuild with `-A x64` in the cmake configure step

### "Qt6::moc not found" or AUTOMOC errors
- Ensure `qt6-base` and `qt6-tools` are installed via vcpkg
- `.\vcpkg install qt6[tools]:x64-windows`

### Missing DLLs at runtime (0xC0000135, or "no Qt platform plugin")
- Copy DLLs: `windeployqt .\Release\groundwave.exe`
- Or add vcpkg bin to PATH: `$env:Path += ";C:\vcpkg\installed\x64-windows\bin"`
  and copy `platforms\qwindows.dll` beside the executable (see *Run the GUI*)

### Tests-only build (no GUI, no Qt needed)

`-DBUILD_GUI=OFF` needs no Qt at all: the Qt lookup and the `gw_gui` library
both live inside the `if(BUILD_GUI)` block, and every ctest suite — `gui_test`
included, which is compiled with `GW_HEADLESS` — links `gw_core` only. The
exceptions are the `engine_test_*` programs, `gui_rate_test`,
`gui_repair_test`, `gui_session_test`, and `stereo_send_test`, which run the Qt-based engine or main window and are
therefore registered only in a GUI build.

```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake" `
    -DBUILD_GUI=OFF -DBUILD_TESTS=ON -DBUILD_CLI=ON
cmake --build build --config Release --parallel
cd build
ctest -C Release --output-on-failure
```

Each suite is also runnable on its own for per-assertion detail, e.g.
`.\Release\gui_test.exe`.

---

## Quick Copy-Paste (full sequence)

```powershell
# One-time setup (skip if already done). Opus comes from the manifest at
# configure time; only Qt6 is installed by hand.
cd C:\
git clone https://github.com/microsoft/vcpkg.git
cd vcpkg
.\bootstrap-vcpkg.bat
.\vcpkg install qt6:x64-windows

# Build Groundwave
cd C:\Users\YourName\Projects\groundwave
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake"
cmake --build build --config Release --parallel
cd build
ctest -C Release --output-on-failure
.\Release\gui_test.exe
.\Release\groundwave.exe
```
