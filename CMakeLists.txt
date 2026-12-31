cmake_minimum_required(VERSION 3.16)

# --- Build-directory guard ------------------------------------------------
# A build tree inside a cloud-synced folder (Google Drive, OneDrive, Dropbox,
# iCloud) is a slow and unreliable build: the sync client uploads every
# object file and holds it open while the compiler and the linker are still
# writing it. Refuse that here, before project(), so the refusal comes before
# the compiler checks and the vcpkg manifest install write anything large.
# Only the build tree is checked; the source tree may live anywhere.
#   cmake -S . -B <a directory outside the synced folder> ...
# -DGW_ALLOW_SYNCED_BUILD_DIR=ON builds there anyway.
option(GW_ALLOW_SYNCED_BUILD_DIR
       "Allow a build directory inside a cloud-synced folder" OFF)
if(NOT GW_ALLOW_SYNCED_BUILD_DIR)
    get_filename_component(_gw_binary_dir "${CMAKE_BINARY_DIR}" REALPATH)
    if(_gw_binary_dir MATCHES
       "/(My Drive|Google Drive|GoogleDrive[^/]*|OneDrive[^/]*|Dropbox[^/]*|iCloudDrive|iCloud Drive|Mobile Documents)(/|$)")
        message(FATAL_ERROR
            "The build directory is inside a cloud-synced folder:\n"
            "  ${_gw_binary_dir}\n"
            "The sync client uploads the object files and locks them while "
            "the compiler is writing them. Use a build directory outside the "
            "synced folder:\n"
            "  cmake -S \"${CMAKE_SOURCE_DIR}\" -B <directory outside it> ...\n"
            "(a CMakeUserPresets.json whose binaryDir points outside it does "
            "the same for every preset), or pass "
            "-DGW_ALLOW_SYNCED_BUILD_DIR=ON to build here anyway.")
    endif()
    unset(_gw_binary_dir)
endif()

project(Groundwave
    # 0.x = beta: the waveform and DSP are solid and tested, but the app
    # is young and the API/UX will still shift. Signal that openly.
    VERSION 0.1.0
    DESCRIPTION "Open OFDM digital voice modem (beta)"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# --- Build options -------------------------------------------------------
# Declared here, BEFORE any find_package(), so that switching a component
# off actually removes the dependency it pulls in. BUILD_GUI=OFF used to
# still require Qt6 at configure time because find_package(Qt6) sat above
# the option; a CLI-only or container build now needs no Qt at all.
option(BUILD_GUI   "Build the Qt6 GUI application"        ON)
option(BUILD_CLI   "Build the command-line tools"         ON)
option(BUILD_TESTS "Build the test executables"           ON)
option(USE_FFTW3   "Use FFTW3 single-precision instead of the built-in FFT" OFF)
option(ENABLE_SIMD "Build the runtime-dispatched AVX2/FMA kernels on x86-64" ON)
option(GW_ENABLE_AUDIO "Enable hardware audio via miniaudio" ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Werror)
    # GCC's -O3 + _FORTIFY_SOURCE stringop-overflow/-overread heuristic
    # mis-bounds memcpy/std::copy into runtime-sized std::vector buffers
    # (it derives a size upper bound from the no-overflow constraint and
    # flags it against PTRDIFF_MAX). These are documented false positives
    # — the copies are provably in-bounds and guarded by the FEC tests.
    # Keep them as WARNINGS (still visible in build logs) but don't fail
    # the build, so a GCC heuristic quirk can't block CI. Real overflow
    # bugs are still caught by the other -Werror classes and by MSVC
    # /W4 /WX. GCC-only; Clang's analysis doesn't exhibit this.
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        add_compile_options(-Wno-error=stringop-overflow
                            -Wno-error=stringop-overread)
    endif()
elseif(MSVC)
    # /W4 with /WX = warnings-as-errors. Selective GLOBAL suppressions only
    # for warnings that fire in Qt-MOC-generated or template code and carry
    # no signal:
    #   C4127 — conditional expression is constant (Qt MOC + if-constexpr)
    #   C4458 — declaration hides class member (Qt MOC-generated code)
    #   C4505 — unreferenced local function (template instantiations)
    # C4244 (int→smaller) and C4267 (size_t→smaller) are NOT suppressed
    # globally anymore — those are the exact narrowing classes we want
    # flagged in the DSP core. They are scoped PRIVATE to the Qt GUI target
    # (gw_gui) below, where Qt's int-sized APIs make them unavoidable
    # noise.
    add_compile_options(/W4 /WX /permissive- /wd4127 /wd4458 /wd4505)
    add_definitions(-D_CRT_SECURE_NO_WARNINGS -DNOMINMAX -D_USE_MATH_DEFINES)
endif()

# Version info for the about dialog. GW_VERSION_* is stable across
# reconfigures, so it stays a directory-wide definition. GW_BUILD_DATE is
# NOT: it changes every minute, and as a global definition it perturbed the
# compile command line of every target on every reconfigure, forcing needless
# rebuilds and defeating compiler caches. It is applied with
# target_compile_definitions to the only two targets that read it (gw_gui,
# via help_dialog.cpp and main_window.cpp, and gui_test).
string(TIMESTAMP BUILD_TIMESTAMP "%Y-%m-%d %H:%M" UTC)
add_compile_definitions(
    GW_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    GW_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    GW_VERSION_PATCH=${PROJECT_VERSION_PATCH}
)

# Optional FFTW3 backend — falls back to the built-in radix-2 engine.
# To enable: -DUSE_FFTW3=ON  (requires FFTW3F installed via vcpkg or system)
if(USE_FFTW3)
    find_package(FFTW3f CONFIG QUIET)
    if(NOT FFTW3f_FOUND)
        find_library(FFTW3F_LIB NAMES fftw3f)
        find_path(FFTW3F_INC fftw3.h)
        if(FFTW3F_LIB AND FFTW3F_INC)
            add_library(FFTW3::fftw3f UNKNOWN IMPORTED)
            set_target_properties(FFTW3::fftw3f PROPERTIES
                IMPORTED_LOCATION "${FFTW3F_LIB}"
                INTERFACE_INCLUDE_DIRECTORIES "${FFTW3F_INC}")
        else()
            message(FATAL_ERROR "USE_FFTW3 requested but FFTW3f not found")
        endif()
    endif()
    add_compile_definitions(GW_USE_FFTW3)
    message(STATUS "FFT backend: FFTW3 single-precision")
else()
    message(STATUS "FFT backend: built-in radix-2")
endif()

# SIMD switch. The tree is compiled for the compiler's baseline instruction
# set everywhere. With ENABLE_SIMD on an x86-64 target the AVX2/FMA kernels
# are added in ONE translation unit of their own (src/simd_avx2.cpp, the only
# file given AVX2 code generation) and called only after a runtime CPU check
# (src/simd_helpers.cpp, include/cpu_features.hpp), so the same binary
# runs on any x86-64 CPU and uses AVX2 where the CPU and OS have it. The
# tree used to be compiled with /arch:AVX2 (-mavx2 -mfma) throughout, which
# let the compiler put AVX instructions anywhere — static initializers and
# the prologue of main() included — ahead of any check; measured in MSVC
# Release it bought nothing (the AWGN waterfall gate ran 17.8 s against
# 18.0 s with no SIMD at all). ARM builds have no kernels of this kind;
# what include/four.hpp does four at a time runs on NEON there.
set(GW_SIMD_KERNELS OFF)
if(ENABLE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64|x64")
    set(GW_SIMD_KERNELS ON)
endif()

# Find Opus: try CMake config first (vcpkg/Windows), fall back to pkg-config (Linux)
find_package(Opus CONFIG QUIET)
if(Opus_FOUND)
    # vcpkg / CMake config provides Opus::opus target
    set(OPUS_TARGET Opus::opus)
    message(STATUS "Found Opus via CMake config")
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(OPUS REQUIRED opus)
    set(OPUS_TARGET "")  # Will use OPUS_LIBRARIES / OPUS_INCLUDE_DIRS instead
    message(STATUS "Found Opus via pkg-config: ${OPUS_LIBRARIES}")
endif()

# --- Windows: paths in any script ------------------------------------------
# Every program carries a manifest that sets its code page to UTF-8, so that
# argv and the narrow file functions take UTF-8 (assets/windows/utf8.manifest).
# Called once in each directory that adds executables, after the last one.
function(gw_utf8_programs)
    if(NOT MSVC)
        return()
    endif()
    get_property(_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
    foreach(_t ${_targets})
        get_target_property(_type ${_t} TYPE)
        if(_type STREQUAL "EXECUTABLE")
            target_sources(${_t} PRIVATE
                ${PROJECT_SOURCE_DIR}/assets/windows/utf8.manifest)
        endif()
    endforeach()
endfunction()

# --- Core DSP (no Qt) ---
add_library(gw_core STATIC
    src/fft_engine.cpp
    src/symbol_mapper.cpp
    src/ofdm.cpp
    src/preamble_search.cpp
    src/band_plan.cpp
    src/channelizer.cpp
    src/frame.cpp
    src/ldpc.cpp
    src/interleaver.cpp
    src/opus_codec.cpp
    src/stereo_decoder.cpp
    src/iq_converter.cpp
    src/soundcard_modem.cpp
    src/spectrum_analyzer.cpp
    src/orbgrand.cpp
    src/mmse_estimator.cpp
    src/hw_audio.cpp
    src/wasapi_duplex.cpp
    src/routing.cpp
    src/papr_reducer.cpp
    src/pls.cpp
    src/link_modes.cpp
    src/far_count.cpp
    src/air_detector.cpp
    src/air_frame.cpp
    src/air_pilots.cpp
    src/air_acquire.cpp
    src/air_search.cpp
    src/air_tune_in.cpp
    src/air_interleave.cpp
    src/air_codeword.cpp
    src/air_stream.cpp
    src/layer_cells.cpp
    src/air_status.cpp
    src/air_control.cpp
    src/service_descriptor.cpp
    src/air_pilot_reader.cpp
    src/air_clock.cpp
    src/carrier_tx.cpp
    src/carrier_link.cpp
    src/carrier_rx.cpp
    src/reed_solomon.cpp
    src/side_reconstructor.cpp
    src/layer_pairing.cpp
    src/pair_tracker.cpp
    src/stereo_pair.cpp
    src/stereo_encoder.cpp
    src/calibration.cpp
    src/simd_helpers.cpp
)
if(GW_SIMD_KERNELS)
    target_sources(gw_core PRIVATE src/simd_avx2.cpp)
    target_compile_definitions(gw_core PRIVATE GW_ENABLE_SIMD)
    if(MSVC)
        set_source_files_properties(src/simd_avx2.cpp PROPERTIES
                                    COMPILE_OPTIONS "/arch:AVX2")
    else()
        set_source_files_properties(src/simd_avx2.cpp PROPERTIES
                                    COMPILE_OPTIONS "-mavx2;-mfma")
    endif()
    message(STATUS "SIMD: AVX2/FMA kernels, dispatched at run time")
else()
    message(STATUS "SIMD: scalar only")
endif()
target_include_directories(gw_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${OPUS_INCLUDE_DIRS}
)
find_package(Threads REQUIRED)
if(OPUS_TARGET)
    target_link_libraries(gw_core PUBLIC ${OPUS_TARGET} Threads::Threads)
else()
    target_link_libraries(gw_core PUBLIC ${OPUS_LIBRARIES} Threads::Threads)
endif()
if(USE_FFTW3)
    target_link_libraries(gw_core PUBLIC FFTW3::fftw3f)
endif()

# Hardware audio support (miniaudio: WASAPI on Windows, ALSA/PulseAudio on Linux,
# CoreAudio on macOS). Default ON now that virtual-cable loopback testing is the
# primary integration scenario.
if(GW_ENABLE_AUDIO)
    target_compile_definitions(gw_core PUBLIC GW_ENABLE_AUDIO)
    if(UNIX AND NOT APPLE)
        target_link_libraries(gw_core PUBLIC dl m pthread)
    elseif(APPLE)
        find_library(COREAUDIO_LIB CoreAudio)
        find_library(AUDIOUNIT_LIB AudioUnit)
        find_library(COREFOUNDATION_LIB CoreFoundation)
        target_link_libraries(gw_core PUBLIC
            ${COREAUDIO_LIB} ${AUDIOUNIT_LIB} ${COREFOUNDATION_LIB})
    elseif(WIN32)
        # The modem's own WASAPI layer (src/wasapi_duplex.cpp) needs ole32 (COM)
        # and avrt (AvSetMmThreadCharacteristicsW, linked directly there). The
        # audio library still loads avrt.dll and mmdevapi.dll itself at run
        # time for the monitor, the microphone, and enumeration; winmm is its.
        target_link_libraries(gw_core PUBLIC ole32 avrt winmm)
    endif()
endif()

# --- GUI library and application (Qt6) ---
# Everything Qt lives inside this block: with -DBUILD_GUI=OFF the build
# never looks for Qt6 and never compiles a GUI translation unit.
if(BUILD_GUI)
    # In vcpkg manifest mode the toolchain puts only THIS build's
    # vcpkg_installed tree on CMAKE_PREFIX_PATH. Qt6 is deliberately not in
    # vcpkg.json (CI installs it separately; building it from source under
    # vcpkg takes the better part of an hour), so a developer whose Qt6 came
    # from a classic-mode `vcpkg install qt6:x64-windows` would otherwise
    # stop finding it. Fall back to the classic tree — appended, so an
    # explicitly supplied Qt always wins.
    find_package(Qt6 QUIET COMPONENTS Core Gui Widgets OpenGLWidgets)
    if(NOT Qt6_FOUND AND DEFINED VCPKG_TARGET_TRIPLET)
        set(_gw_vcpkg_root "$ENV{VCPKG_ROOT}")
        if(DEFINED CMAKE_TOOLCHAIN_FILE)
            get_filename_component(_gw_tc "${CMAKE_TOOLCHAIN_FILE}" ABSOLUTE)
            get_filename_component(_gw_tc "${_gw_tc}" DIRECTORY)   # scripts/buildsystems
            get_filename_component(_gw_tc "${_gw_tc}" DIRECTORY)   # scripts
            get_filename_component(_gw_vcpkg_root "${_gw_tc}" DIRECTORY)
            unset(_gw_tc)
        endif()
        set(_gw_classic "${_gw_vcpkg_root}/installed/${VCPKG_TARGET_TRIPLET}")
        if(EXISTS "${_gw_classic}/share/Qt6/Qt6Config.cmake")
            message(STATUS "Qt6 not on the prefix path; falling back to the "
                           "classic-mode vcpkg tree at ${_gw_classic}")
            list(APPEND CMAKE_PREFIX_PATH "${_gw_classic}")
        endif()
        unset(_gw_classic)
        unset(_gw_vcpkg_root)
    endif()
    find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGLWidgets)

    add_library(gw_gui STATIC
        gui/data_bridge.cpp
        gui/audio_engine.cpp
        gui/widgets/spectrum_widget.cpp
        gui/widgets/constellation_widget.cpp
        gui/widgets/meter_widget.cpp
        gui/widgets/scope_widget.cpp
        gui/panels/tx_panel.cpp
        gui/panels/rx_panel.cpp
        gui/panels/alarm_panel.cpp
        gui/panels/info_panel.cpp
        gui/panels/stream_panel.cpp
        gui/panels/link_budget_panel.cpp
        gui/widgets/hier_flow_widget.cpp
        gui/panels/tuning_panel.cpp
        gui/widgets/channel_response_widget.cpp
        gui/widgets/eye_diagram_widget.cpp
        gui/dialogs/preset_dialog.cpp
        gui/dialogs/alarm_config_dialog.cpp
        gui/dialogs/device_dialog.cpp
        gui/dialogs/help_dialog.cpp
        gui/dialogs/stereo_dialog.cpp
        gui/main_window.cpp
    )
    # AUTOMOC is a target property, not a global one: only the Qt targets
    # pay for the moc scan. There are no .ui files, so AUTOUIC is not needed;
    # AUTORCC is needed only by the executable that embeds icon.qrc.
    set_target_properties(gw_gui PROPERTIES AUTOMOC ON)
    target_include_directories(gw_gui PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/gui
    )
    target_link_libraries(gw_gui PUBLIC
        gw_core Qt6::Core Qt6::Gui Qt6::Widgets Qt6::OpenGLWidgets
    )
    target_compile_definitions(gw_gui PRIVATE GW_BUILD_DATE="${BUILD_TIMESTAMP}")
    # Qt's APIs take int sizes, so size_t→int (C4267) and int→smaller (C4244)
    # narrowings are unavoidable noise in GUI/MOC code. Scope those two
    # suppressions to the GUI target only — the DSP core (gw_core) and CLI
    # now compile WITHOUT them so genuine narrowing bugs there are caught
    # by /WX.
    if(MSVC)
        target_compile_options(gw_gui PRIVATE /wd4244 /wd4267)
    endif()

    # icon.qrc embeds the window/about icon PNGs (AUTORCC); the Windows
    # .rc gives the EXE its Explorer/taskbar icon. Regenerate the rasters
    # with assets/icon/make_icon.py after editing the SVG masters.
    add_executable(groundwave main.cpp assets/icon/icon.qrc)
    set_target_properties(groundwave PROPERTIES AUTORCC ON)
    if(WIN32)
        target_sources(groundwave PRIVATE assets/icon/groundwave.rc)
    endif()
    target_link_libraries(groundwave PRIVATE gw_gui)
    # WIN32_EXECUTABLE TRUE = no attached console (cleaner shipping). Toggle
    # to FALSE during dev to see stderr.
    set_target_properties(groundwave PROPERTIES MACOSX_BUNDLE TRUE WIN32_EXECUTABLE TRUE)

    # gui_walker: automated GUI fuzzer that drives every control of the live
    # MainWindow and detects crashes/hangs/Qt-warnings. Console subsystem so
    # its diagnostics are visible. Dev/QA tool — not shipped, and not a ctest
    # suite, so it is built with the GUI rather than with BUILD_TESTS.
    add_executable(gui_walker tests/gui_walker.cpp)
    target_link_libraries(gui_walker PRIVATE gw_gui)
    target_include_directories(gui_walker PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

# --- CLI tools (gw_encode, gw_decode, gw_modem) ---
if(BUILD_CLI)
    add_executable(gw_encode cli/gw_encode.cpp)
    target_link_libraries(gw_encode PRIVATE gw_core)
    target_include_directories(gw_encode PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_SOURCE_DIR}/include)

    add_executable(gw_decode cli/gw_decode.cpp)
    target_link_libraries(gw_decode PRIVATE gw_core)
    target_include_directories(gw_decode PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_SOURCE_DIR}/include)

    add_executable(gw_modem cli/modem_cli.cpp)
    target_link_libraries(gw_modem PRIVATE gw_core)
    target_include_directories(gw_modem PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_SOURCE_DIR}/include)

    add_executable(scorecard tools/scorecard.cpp)
    target_link_libraries(scorecard PRIVATE gw_core)
    target_include_directories(scorecard PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include)

    # exit_chart: semi-analytic EXIT-chart tool for the BICM-ID receiver —
    # tabulates the demapper + decoder extrinsic-MI transfer curves at a chosen
    # modcod/Es/N0 and reports whether the convergence tunnel is open.
    add_executable(exit_chart tools/exit_chart.cpp)
    target_link_libraries(exit_chart PRIVATE gw_core)
    target_include_directories(exit_chart PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include)

    # cfo_demo: carrier-frequency-offset before/after demonstration. Sweeps CFO
    # and reports info-bit errors for the uncorrected (offset-discarded) path
    # vs the corrected (Moose-derotated) default path through the full pipeline.
    add_executable(cfo_demo tools/cfo_demo.cpp)
    target_link_libraries(cfo_demo PRIVATE gw_core)
    target_include_directories(cfo_demo PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

gw_utf8_programs()

# --- Installation ---
# `cmake --install <builddir>` lays out the runnable tools plus the license
# and README. The Qt runtime is NOT installed here: Qt's deployment tooling
# (windeployqt / macdeployqt) has to inspect the built binary to decide which
# plugins and DLLs to copy, and CMake has no portable equivalent. After
# installing a GUI build on Windows, run
#     windeployqt --release --no-translations --compiler-runtime <bindir>/groundwave.exe
# (the same command release.yml uses when it packages the release zip), or
# make sure the Qt bin directory is on PATH. On Linux the distribution's Qt6
# packages already provide the runtime; on macOS use macdeployqt on the bundle.
include(GNUInstallDirs)
set(GW_INSTALL_TARGETS "")
if(BUILD_GUI)
    list(APPEND GW_INSTALL_TARGETS groundwave)
endif()
if(BUILD_CLI)
    list(APPEND GW_INSTALL_TARGETS gw_encode gw_decode gw_modem)
endif()
if(GW_INSTALL_TARGETS)
    install(TARGETS ${GW_INSTALL_TARGETS}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        BUNDLE  DESTINATION .)
endif()
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE
    ${CMAKE_CURRENT_SOURCE_DIR}/README.md
    DESTINATION ${CMAKE_INSTALL_DOCDIR})

# --- Tests ---
# Registration lives in tests/CMakeLists.txt. enable_testing() must be called
# from the top-level list file for `ctest` to see the suites.
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
