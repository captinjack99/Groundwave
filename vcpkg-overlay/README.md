# vcpkg overlay — Opus with DRED / deep PLC

The default vcpkg `opus` port (1.5.2) is built **without** Deep REDundancy
(DRED), so `OPUS_SET_DRED_DURATION` and `opus_dred_*` return
`OPUS_UNIMPLEMENTED` at runtime. That blocks the use of DRED (decoder-side
recovery).

This overlay differs from the upstream `opus` port in two ways:
  1. a **`dred` feature** that passes `-DOPUS_DRED=ON` to Opus's CMake build
     (which auto-enables deep PLC), and
  2. it sources the **official release tarball** (`opus-1.5.2.tar.gz` from
     downloads.xiph.org) instead of the GitHub source archive. With DRED on,
     the build needs the generated neural-model data files (`dnn/*_data.h`,
     ~2 MB) — these are too large for git and are absent from the GitHub
     archive; only the release tarball bundles them.

## Build with DRED (manifest mode — the normal path)

The repository root carries a vcpkg manifest, so Opus is installed at CMake
configure time. Select the manifest's `dred` feature and point vcpkg at this
overlay; both are ordinary configure-time settings, so the choice is recorded
in the build directory and survives every later `cmake --build`:

```powershell
# Run from the repository root.
cmake -B build -G "Visual Studio 17 2022" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="C:\vcpkg\scripts\buildsystems\vcpkg.cmake" `
    -DVCPKG_OVERLAY_PORTS=vcpkg-overlay `
    -DVCPKG_MANIFEST_FEATURES=dred
```

Overlay ports take precedence over the versioned catalog, so this port is used
regardless of the manifest's `builtin-baseline`. Requires internet access
during the build (for the model download); the resulting `opus.dll`/`opus.lib`
are ~2 MB larger and land in `build/vcpkg_installed/x64-windows/`, which the
Groundwave build and the deploy step pick up automatically.

## Rebuild Opus with DRED (classic-mode vcpkg)

Only needed when building without the vcpkg toolchain file, or to make the
DRED Opus visible to other projects on the machine:

```powershell
# Run from the repository root.
& C:\vcpkg\vcpkg.exe remove opus:x64-windows
& C:\vcpkg\vcpkg.exe install "opus[core,dred]:x64-windows" `
    --overlay-ports=".\vcpkg-overlay"
```

The new `opus.dll`/`opus.lib` replace the stubbed ones in
`C:\vcpkg\installed\x64-windows\`. Pass `--overlay-ports` on every future
classic-mode `vcpkg install opus` so the DRED build stays pinned (a plain
`vcpkg upgrade` would otherwise revert to the stubbed upstream port).
