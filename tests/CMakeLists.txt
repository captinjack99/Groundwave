# Test executables and ctest registration.
#
# Included from the top-level CMakeLists.txt via add_subdirectory(tests)
# under BUILD_TESTS, after enable_testing(). Every suite is a standalone
# console executable that links gw_core only — no Qt — so the whole test
# tree builds and runs in a -DBUILD_GUI=OFF container. The exception is the
# engine_test_* programs, which run the Qt-based AudioEngine and are registered
# only when the GUI library is built.
#
# tests/gui_walker.cpp is NOT built here: it drives a live MainWindow, needs
# Qt, and registers no ctest suite, so it is built with the GUI instead.

# GCC 15 at -O3 reports a null copy and a free of an offset pointer inside its
# own standard library headers, for vector copies that are in bounds. The
# sanitizer job runs the same suites and checks both at run time. They stay
# visible as warnings here; the library and the programs keep them as errors.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 15)
    add_compile_options(-Wno-error=nonnull -Wno-error=free-nonheap-object)
endif()

# Keep the suites next to the other executables (<build>/Release on a
# multi-config generator, <build> on a single-config one) rather than under
# <build>/tests, which is where a subdirectory would otherwise put them.
# Documentation, scripts and habit all point at the flat layout.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR})

foreach(T loopback_test frame_test fec_test codec_test modem_test)
    add_executable(${T} ${T}.cpp)
    target_link_libraries(${T} gw_core)
endforeach()

# Headless value-sanity walk of the GUI readouts. Compiled with GW_HEADLESS
# so it pulls in no Qt; GW_BUILD_DATE is the only build-stamp consumer
# outside gw_gui.
add_executable(gui_test gui_test.cpp)
target_compile_definitions(gui_test PRIVATE
    GW_HEADLESS
    GW_BUILD_DATE="${BUILD_TIMESTAMP}")
target_include_directories(gui_test PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(gui_test gw_core)

# New-module unit tests (Phase 1-5 additions)
add_executable(dsp_primitives_test dsp_primitives_test.cpp)
target_link_libraries(dsp_primitives_test gw_core)

# End-to-end integration test that drives the full TX→RX engine pipeline
# in headless mode. This is the test that catches integration bugs the
# isolated unit tests miss: FEC-change crashes, modcod-rebuild races,
# tick-latency regressions, threshold-monotonicity bugs.
add_executable(integration_test integration_test.cpp)
target_link_libraries(integration_test gw_core)

# Direct encoder-validity test: encode random info, verify Hc^T = 0.
# Catches encoder bugs faster than full TX→RX cycles.
add_executable(ldpc_encoder_test ldpc_encoder_test.cpp)
target_link_libraries(ldpc_encoder_test gw_core)

# Bisects the OFDM chain stage-by-stage to localize bit-loss bugs.
add_executable(ofdm_chain_test ofdm_chain_test.cpp)
target_link_libraries(ofdm_chain_test gw_core)

# Reed-Solomon outer-code integrity over the FULL chain (info -> RS ->
# LDPC -> OFDM -> demod -> LDPC -> RS) + RS capacity (<=8 byte errors
# corrected, 9+ flagged uncorrectable). Guards the RS-capacity logic
# audio_engine.cpp mirrors.
add_executable(rs_chain_test rs_chain_test.cpp)
target_link_libraries(rs_chain_test gw_core)

# Malformed-input fuzz suite: deserializeConfig, FrameParser::parse,
# RingBuffer, and the WAV loader — "no crash, no UB, error/empty, never
# NaN/garbage". Needs cli/ on the include path for wav_io.hpp.
add_executable(fuzz_test fuzz_test.cpp)
target_link_libraries(fuzz_test gw_core)
target_include_directories(fuzz_test PRIVATE ${PROJECT_SOURCE_DIR}/cli)

# Real-passband (IF) loopback: allocation band contract (DC-centered,
# guards at the physical band edges, target_bw honored) + full
# upconvert->AGC->downconvert round-trip with wide-scan acquisition,
# clean and at 20 dB AWGN. The one path complex_loopback can't see.
add_executable(passband_loopback_test passband_loopback_test.cpp)
target_link_libraries(passband_loopback_test gw_core)

# BER/FER vs Es/N0 waterfall benchmark over AWGN + a Watterson HF channel
# (2-tap independent Rayleigh fading, configurable Doppler). Full mode
# prints tables; --smoke runs a fast finite+monotonic gate for ctest.
add_executable(benchmark_waterfall benchmark_waterfall.cpp)
target_link_libraries(benchmark_waterfall gw_core)

# Reed-Solomon outer-code round-trip + error-correction validation.
add_executable(reed_solomon_test reed_solomon_test.cpp)
target_link_libraries(reed_solomon_test gw_core)

# Side-channel reconstructor (predictive graceful-degradation).
add_executable(side_reconstructor_test side_reconstructor_test.cpp)
target_link_libraries(side_reconstructor_test gw_core)

# OFDM CP windowing (Tukey taper) — OOB suppression + clean-channel
# BER preservation + legacy-path equivalence when disabled.
add_executable(cp_window_test cp_window_test.cpp)
target_link_libraries(cp_window_test gw_core)

# QC-LDPC protograph (girth-conditioned) vs legacy base matrices:
# encoder validity, 4-cycle (girth) count, and marginal-SNR AWGN BER
# A/B at the high rates.
add_executable(ldpc_protograph_test ldpc_protograph_test.cpp)
target_link_libraries(ldpc_protograph_test gw_core)

# Sample-rate-offset (SFO) loop: arbitrary-ratio resampler + the SRO
# control loop holding lock under an injected clock offset.
add_executable(sfo_test sfo_test.cpp)
target_link_libraries(sfo_test gw_core)

# PLS bootstrap robustness: Reed-Muller FEC + soft-combine vs the legacy
# CRC + repetition, over an AWGN BPSK channel.
add_executable(pls_test pls_test.cpp)
target_link_libraries(pls_test gw_core)

# DRED decoder-side burst recovery vs PLC. Skips cleanly if the
# linked libopus lacks DRED.
add_executable(dred_test dred_test.cpp)
target_link_libraries(dred_test gw_core)

# Value-sanity sweep of the GUI bitrate/subcarrier readouts: asserts the
# displayed ComputedParams match the modem's real allocation and stay
# physically sane across every modcod / FFT / sample-rate / signal-BW combo
# (guards the size_t-underflow "bitrate through the roof" class of bug).
add_executable(computed_params_test computed_params_test.cpp)
target_link_libraries(computed_params_test gw_core)

# Anti-Gray (BICM-ID-friendly) constellation labeling: Gray byte-stability,
# raised nearest-neighbor Hamming distance, bit-exact anti-Gray round-trip,
# PWL==exact LLR under anti-Gray, a POSITIVE demapper-EXIT slope (vs Gray's
# flat curve), and a converging BICM-ID loop with the textbook iter-1
# penalty / converged-gain signature.
add_executable(labeling_test labeling_test.cpp)
target_link_libraries(labeling_test gw_core)

# FFT-window position tolerance: complex loopback with the window swept
# across every position in the cyclic prefix, FFT 64/256/1024 at 19.2 and
# 9.6 kHz target bands; EVM below -60 dB and within 3 dB of zero offset.
add_executable(window_offset_test window_offset_test.cpp)
target_link_libraries(window_offset_test gw_core)

# Receiver under a fractional-sample delay, a drifting sample clock and a
# small carrier offset, driven the way the engine drives it (window half a CP
# early, Wiener on and off, fine timing, PLL on and off): EVM gates per
# numerology. Catches pilot-grid aliasing in the window search and carrier
# offsets the receiver measured but did not correct.
add_executable(link_impairment_test link_impairment_test.cpp)
target_link_libraries(link_impairment_test gw_core)

# Explicit run lists as an allocation (validation, preamble from the run
# table, short-block comb spectrum, level normalization, one-sided and
# index-0 plans) and acquisition on a notched plan under fractional delay.
add_executable(run_alloc_test run_alloc_test.cpp)
target_link_libraries(run_alloc_test gw_core)
add_test(NAME run_alloc_test COMMAND run_alloc_test)

# estimateWideCFO on the short block: +/-24 subcarrier offsets, random
# position, AWGN, three plans (SSB passband, notched, default guards).
add_executable(wide_cfo_test wide_cfo_test.cpp)
target_link_libraries(wide_cfo_test gw_core)
add_test(NAME wide_cfo_test COMMAND wide_cfo_test)

# Real-IF clean-channel floor with the AGC locked after acquisition:
# FFT 256 / 19.2 kHz EVM <= -30 dB, FFT 1024 256-QAM 5/6 delivers every
# codeword. rf_harness.hpp is the shared TX-modem -> RX-modem link model.
add_executable(passband_floor_test passband_floor_test.cpp)
target_link_libraries(passband_floor_test gw_core)

# Real-IF coded performance at defined Es/N0 (data-carrier definition, with
# the per-sample conversion computed and cross-checked at the FFT output):
# QPSK 1/2 >= 98 % of 200 codewords at 4.5 dB, 64-QAM 2/3 at 16 dB.
add_executable(passband_snr_test passband_snr_test.cpp)
target_link_libraries(passband_snr_test gw_core)

# Narrow-band real-IF decode: FFT 256 / 4.8 kHz, FFT 64 / 9.6 kHz,
# FFT 256 / 2.4 kHz, every codeword on a clean channel.
add_executable(narrowband_test narrowband_test.cpp)
target_link_libraries(narrowband_test gw_core)

# Front-end regressions: IQPlayer against hostile / non-canonical headers,
# carrier placement with the resampler on, AGC per-block gain and step limit.
add_executable(frontend_test frontend_test.cpp)
target_link_libraries(frontend_test gw_core)

# Channel estimation on multipath, linear (non-Wiener) path: echoes the
# pilot chord could not follow, and the per-preamble choice between the
# chord and cubic interpolation against both forced.
add_executable(multipath_estimate_test multipath_estimate_test.cpp)
target_link_libraries(multipath_estimate_test gw_core)

# Stream receiver on two equal paths: fixed echoes up to three quarters of the
# prefix, echoes closer than the band resolves, and fading.
add_executable(echo_link_test echo_link_test.cpp)
target_link_libraries(echo_link_test gw_core)
foreach(section fixed short fading tracker slow drift slip tone takeover)
    add_test(NAME echo_link_test_${section} COMMAND echo_link_test ${section})
endforeach()

# The receiving end of a stream: mono and two-channel packets, out as L, R.
add_executable(stereo_decoder_test stereo_decoder_test.cpp)
target_link_libraries(stereo_decoder_test gw_core)
add_test(NAME opus_stereo_decoder_test COMMAND stereo_decoder_test)

# Band plan: Hz-described carriers to FFT size, CP samples, run list and
# decimation, the refusals, and that every accepted plan builds a modulator,
# demodulator and allocation that match it.
add_executable(band_plan_test band_plan_test.cpp)
target_link_libraries(band_plan_test gw_core)
# One entry per section, each under a minute.
foreach(part plans carriers filters modes link keepout)
    add_test(NAME band_plan_test_${part} COMMAND band_plan_test ${part})
endforeach()

# Configuration file version 4 (carriers, plans), the strict JSON parser, and
# session persistence (loadSessionState / saveSessionState). Qt-free.
add_executable(config_v4_test config_v4_test.cpp)
target_link_libraries(config_v4_test gw_core)
# Two entries: the engine agreement case alone, and everything else.
add_test(NAME config_v4_test COMMAND config_v4_test rest)
add_test(NAME config_v4_agreement_test COMMAND config_v4_test agreement)

# Every factory preset builds, passes the checks, and decodes by itself.
add_executable(config_presets_test config_presets_test.cpp)
target_link_libraries(config_presets_test gw_core)
add_test(NAME config_presets_test COMMAND config_presets_test)

add_executable(air_pilots_test air_pilots_test.cpp)
target_link_libraries(air_pilots_test gw_core)
add_test(NAME air_pilots_test COMMAND air_pilots_test)

# Frame arithmetic of the stream air interface: frame length by rule, period grid,
# interleaver class and parameters, tune-in positions, burst length, rates.
add_executable(air_frame_test air_frame_test.cpp)
target_link_libraries(air_frame_test gw_core)
add_test(NAME air_frame_test COMMAND air_frame_test)

# The far end's long symbol count from made-up looks: figures, a repeated
# preamble, two transmitters, every reset, and this end's own count.
add_executable(far_count_test far_count_test.cpp)
target_link_libraries(far_count_test gw_core)
add_test(NAME far_count_test COMMAND far_count_test)

# Block and convolutional cell interleavers and their de-interleavers.
add_executable(air_interleave_test air_interleave_test.cpp)
target_link_libraries(air_interleave_test gw_core)
add_test(NAME air_interleave_test COMMAND air_interleave_test)
# Codeword codec of the stream air interface: full words against recorded fingerprints,
# shortened words and repetition cells, golden vectors 9 to 12, loopback with and without noise.
add_executable(air_codeword_test air_codeword_test.cpp)
target_link_libraries(air_codeword_test gw_core)
add_test(NAME air_codeword_test COMMAND air_codeword_test)

# LowRate LDPC codes (1/4, 1/3, 2/5 Short): structure, round trip, a
# fixed-seed FER gate, recommended normalization, existing matrices unchanged.
add_executable(ldpc_lowrate_test ldpc_lowrate_test.cpp)
target_link_libraries(ldpc_lowrate_test gw_core)
add_test(NAME ldpc_lowrate_test COMMAND ldpc_lowrate_test)

# Per-carrier channelizer: rate factors, filter plan, passband, stopband, delay,
# block independence, squelch delay line, AGC seed and hold, wide and narrow
# filters, retune, transmit lead-in and lead-out, the neighbor and composite
# gates, and the loopback through CarrierTx and CarrierRx.
add_executable(channelizer_test channelizer_test.cpp)
target_link_libraries(channelizer_test gw_core)
# It runs as several entries of similar length that can run side by side. Every
# section of the default run is in exactly one of them: the _sections entry
# fails when the program has a section that none of the lists below names.
set(GW_CHANNELIZER_modefloor modefloor)
set(GW_CHANNELIZER_modefloorqpsk modefloorqpsk)
set(GW_CHANNELIZER_modefloorcp64 modefloorcp64)
set(GW_CHANNELIZER_modefloorcp32 modefloorcp32)
set(GW_CHANNELIZER_modefloorcontrols modefloorcontrols)
set(GW_CHANNELIZER_modefloorbounds modefloorbounds)
set(GW_CHANNELIZER_modefloorbound24 modefloorbound24)
set(GW_CHANNELIZER_modefloorboundsteps modefloorboundsteps)
set(GW_CHANNELIZER_mixed mixed)
set(GW_CHANNELIZER_mixedswapped mixedswapped)
set(GW_CHANNELIZER_neighbor neighbor)
set(GW_CHANNELIZER_neighborshort neighborshort)
set(GW_CHANNELIZER_widefloor widefloor)
set(GW_CHANNELIZER_wideacq wideacq)
set(GW_CHANNELIZER_rest rate capture exact plan plancache foreign pass stop
    delay block agc wide retune tx refuse loop composite calib unlike
    mix skirt)
set(GW_CHANNELIZER_TESTS "")
set(GW_CHANNELIZER_COVERED "")
foreach(P modefloor modefloorqpsk modefloorcp64 modefloorcp32 modefloorcontrols
          modefloorbounds modefloorbound24 modefloorboundsteps
          mixed mixedswapped neighbor neighborshort
          widefloor wideacq rest)
    add_test(NAME channelizer_test_${P}
             COMMAND channelizer_test ${GW_CHANNELIZER_${P}})
    list(APPEND GW_CHANNELIZER_TESTS channelizer_test_${P})
    list(APPEND GW_CHANNELIZER_COVERED ${GW_CHANNELIZER_${P}})
endforeach()
add_test(NAME channelizer_test_sections
         COMMAND channelizer_test --covers ${GW_CHANNELIZER_COVERED})

# Level calibration: pilot detector accuracy and refusals, injection
# arithmetic, spectrum check on a synthetic composite, calibration tone.
add_executable(calibration_test calibration_test.cpp)
target_link_libraries(calibration_test gw_core)
add_test(NAME calibration_test COMMAND calibration_test)

# --- ctest registration ---
foreach(T loopback_test frame_test fec_test codec_test modem_test
          gui_test dsp_primitives_test integration_test ldpc_encoder_test
          ofdm_chain_test reed_solomon_test side_reconstructor_test
          cp_window_test ldpc_protograph_test sfo_test
          pls_test dred_test computed_params_test rs_chain_test fuzz_test
          labeling_test passband_loopback_test window_offset_test
          passband_floor_test passband_snr_test narrowband_test
          multipath_estimate_test
          link_impairment_test)
    add_test(NAME ${T} COMMAND ${T})
endforeach()

# The front-end regressions run as several entries that can run side by side:
# the burst-start series take most of the time.
foreach(P front burst first_qpsk first_qpsk_held first_qam first_qam_held
          first_qam_margin)
    add_test(NAME frontend_test_${P} COMMAND frontend_test ${P})
endforeach()

# The command-line tools, end to end: gw_encode then gw_decode on a generated
# WAV at every mode, other plans, cut files, and the failure exits. Only when
# the tools exist (BUILD_CLI); the test drives the real executables by path, in
# three parts that may run at the same time.
if(TARGET gw_encode AND TARGET gw_decode)
    add_executable(cli_roundtrip_test cli_roundtrip_test.cpp)
    target_link_libraries(cli_roundtrip_test gw_core)
    add_dependencies(cli_roundtrip_test gw_encode gw_decode)
    if(TARGET gw_modem)
        add_dependencies(cli_roundtrip_test gw_modem)
    endif()
    foreach(PART modes cuts rest)
        add_test(NAME cli_roundtrip_${PART}_test
                 COMMAND cli_roundtrip_test $<TARGET_FILE:gw_encode>
                         $<TARGET_FILE:gw_decode> ${CMAKE_CURRENT_BINARY_DIR} ${PART})
    endforeach()
endif()

# The tools and the file readers on files: names outside ASCII, stereo, cut-off
# and self-overwriting input, and sparse files over 2 GB.
if(TARGET gw_encode AND TARGET gw_decode AND TARGET gw_modem)
    add_executable(cli_files_test cli_files_test.cpp)
    target_link_libraries(cli_files_test gw_core)
    add_dependencies(cli_files_test gw_encode gw_decode gw_modem)
    add_test(NAME cli_files_test
             COMMAND cli_files_test $<TARGET_FILE:gw_encode>
                     $<TARGET_FILE:gw_decode> $<TARGET_FILE:gw_modem>
                     ${CMAKE_CURRENT_BINARY_DIR})
endif()

# Stereo through the tools: one-layer and layered modes, noise between the two
# layers, and the refusals.
if(TARGET gw_encode AND TARGET gw_decode AND TARGET gw_modem)
    add_executable(cli_stereo_test cli_stereo_test.cpp)
    target_link_libraries(cli_stereo_test gw_core)
    add_dependencies(cli_stereo_test gw_encode gw_decode gw_modem)
    add_test(NAME cli_stereo_test
             COMMAND cli_stereo_test $<TARGET_FILE:gw_encode>
                     $<TARGET_FILE:gw_decode> $<TARGET_FILE:gw_modem>
                     ${CMAKE_CURRENT_BINARY_DIR})
endif()

# gw_modem across a clock slip, end to end through the real executable. The
# receiver is CarrierRx on the stream air interface (FFT 256, QPSK 1/2: frames
# of 186 ms, a preamble every 4 frames). The slip is dropped at the first pass
# after a third of the run at which the receiver has cut at least half a
# preamble interval of frames, so it falls in the middle of one.
# Measured, 3 runs of each:
#  - 3 samples dropped (inside the cyclic prefix), -d 8: 610 to 613 codewords,
#    all accepted, no lock loss.
#  - 37 samples dropped, receiver not told (past the CP), -d 13: 3 codewords of
#    995 to 1000 fail and the lock holds. Gate: at least 90 % of codewords
#    accepted and at most 1 lock loss.
#  - 37 samples dropped and notifySamplesLost() called, -d 13: 1 lock loss, a
#    second acquisition, and every codeword cut is accepted (995 to 1001). Gate:
#    at least one lock loss and a second acquisition.
if(TARGET gw_modem)
    # The gates are gw_modem's own exit status (0 only when the run met its
    # limits: --min-accepted percent of the received codewords accepted, at most
    # --max-lock-losses lock losses, and --min-received percent of the frames
    # the run itself transmitted cut by the receiver; 3, 5, 6, 7 otherwise). No
    # PASS_REGULAR_EXPRESSION: ctest would then ignore the exit status.
    # --min-received replaces a floor on the absolute codeword count, which
    # failed on a loaded machine: the run lasts a fixed wall-clock time. Share
    # of the transmitted frames received: 251 of 252, 409 of 410, and 410 of
    # 412 (the frames passed while searching are not cut). The gate is 90 %.
    add_test(NAME gw_modem_slip_tracked_test
             COMMAND gw_modem --mode internal -d 8 --slip 3 --min-received 90)
    add_test(NAME gw_modem_reacquire_test
             COMMAND gw_modem --mode internal -d 13 --slip 37 --min-accepted 90
                     --max-lock-losses 1 --min-received 90)
    set_tests_properties(gw_modem_reacquire_test PROPERTIES
        FAIL_REGULAR_EXPRESSION "dropped never")
    add_test(NAME gw_modem_slip_notify_test
             COMMAND gw_modem --mode internal -d 13 --slip 37 --slip-notify
                     --max-lock-losses 1 --min-received 90)
    # Exit status covers: all codewords accepted, at most 1 lock loss, at
    # least 90 % of the transmitted frames received. The regular expressions
    # cover the rest: at least one lock loss and a second acquisition (the
    # point of the test).
    set_tests_properties(gw_modem_slip_notify_test PROPERTIES
        FAIL_REGULAR_EXPRESSION "dropped never;Lock losses  : 0[^0-9];Acquisitions : [01][^0-9]")
    # The option that tunes in at preambles alone: a clean run stays clean.
    add_test(NAME gw_modem_preambles_only_test
             COMMAND gw_modem --mode internal -d 8 --no-pilot-search --min-received 90)
endif()

set(GW_TEST_MONITOR_DEVICE "none" CACHE STRING "Playback device the engine's audio monitor uses under ctest; none = no device")
# The real AudioEngine, headless, across mid-flight modcod changes (settings handed
# over on the fly, GUI-style rebuilds). It needs Qt Core, so it exists only in GUI builds.
# Qt's DLLs are not deployed next to the test executables (BUILD_WINDOWS.md,
# "Run the GUI"), so on Windows the test runs with Qt's bin directory — which
# in a vcpkg tree also holds Qt's own dependencies — at the front of PATH.
if(TARGET gw_gui)
    # The engine's cases are eight programs that share engine_test_common.hpp.
    # Each runs as one or more entries naming the sections it runs
    # ("<program> --list" names them all), so that they can run side by side.
    # The longest single sections have an entry each. A new section goes into
    # one of its program's lists: the program's engine_test_sections_ entry
    # fails until it does. The target "engine_test" builds all eight.
    set(GW_ENGINE_PROGRAMS link carriers repairs planner stream monitor files search)

    set(GW_ENGINE_link_ENTRIES link)
    set(GW_ENGINE_link
        steady settings-live gui-rebuilds announced-change refused-pair tx-modcod key-off-on
        packet-plan packet-plan-multi rate-check real-if)

    set(GW_ENGINE_carriers_ENTRIES
        carriers carriers_channel carriers_rate neighbor neighbor_noise neighbor_sense)
    set(GW_ENGINE_carriers
        carrier-pair overlap carrier2-off file-seam tools carrier-notices
        modes-kept notices-once start-refusals carrier2-rate)
    set(GW_ENGINE_carriers_channel chan-planned chan-rates chan-bursts chan-fft512)
    set(GW_ENGINE_carriers_rate
        auto-rate auto-rate-exclusive open-failures snapshots high-rate)
    set(GW_ENGINE_neighbor chan-neighbor)
    set(GW_ENGINE_neighbor_noise chan-neighbor-noise)
    set(GW_ENGINE_neighbor_sense chan-neighbor-sense)

    set(GW_ENGINE_repairs_ENTRIES repairs repairs_burst repairs_fixb repairs_fixd)
    set(GW_ENGINE_repairs
        legacy-device pass-exact capture-channels iq-route full-scale pass-carrier
        cal-pilot cal-spectrum cal-tone wide-offset)
    set(GW_ENGINE_repairs_burst burst-start squelch-off fixb2-drift rebuild-request)
    set(GW_ENGINE_repairs_fixb
        fixb1-refused fixb1-rebuild fixb1-calibration fixb1-margin fixb2-blocked
        fixb2-mode fixb2-mode-one fixb2-unit-peak)
    set(GW_ENGINE_repairs_fixd
        fixb2-tone-ref fixb2-checked-entry fixb2-rate-retry fixb2-rate-below
        fixb2-iq-pair fixb2-ref-band fixd-iq-pairs fixd-ref-band fixd-peak-moved
        fixd-dc-blocker first-frame-gain)

    set(GW_ENGINE_planner_ENTRIES
        planner mixed_modes changing_modes unequal_levels unequal_close profile_plan close_neighbor)
    set(GW_ENGINE_planner
        preamble-floor profile-pins farend rejected-input image-dc mirrored-pair)
    set(GW_ENGINE_mixed_modes mixed-modes)
    set(GW_ENGINE_changing_modes changing-modes)
    set(GW_ENGINE_unequal_levels unequal-levels)
    set(GW_ENGINE_unequal_close unequal-close)
    set(GW_ENGINE_profile_plan profile-from-plan)
    set(GW_ENGINE_close_neighbor close-neighbor)

    # The engine on the stream air interface.
    set(GW_ENGINE_stream_ENTRIES stream stream_status)
    set(GW_ENGINE_stream
        feed-plan start-audio pause-resume robust-fft64 own-codec two-carriers
        mode-change preambles-change front-end front-end-iq front-end-tuner held-burst
        latency far-end)
    set(GW_ENGINE_stream_status status-text status-move status-noise status-device status-restart)

    # What a listener hears and reads on it.
    set(GW_ENGINE_monitor_ENTRIES monitor card_clock live_edits capture_hole device_queue device_health readouts)
    set(GW_ENGINE_monitor two-carriers same-carrier rates catch-up late-lock no-streams)
    set(GW_ENGINE_card_clock card-clock)
    set(GW_ENGINE_live_edits live-edits)
    set(GW_ENGINE_capture_hole capture-hole)
    set(GW_ENGINE_device_queue tx-queue)
    set(GW_ENGINE_device_health counters-reset overrun-notice pass-long-frame)
    set(GW_ENGINE_readouts level other-station squelch-lock status-line)

    # Recordings, replay, and the devices.
    set(GW_ENGINE_files_ENTRIES files)
    set(GW_ENGINE_files
        replay-pace record-close record-limits start-change iq-rate replay-load
        input-silent)

    # The search without a preamble, and streams that send none.
    set(GW_ENGINE_search_ENTRIES search search_tuner search_two)
    set(GW_ENGINE_search hold gap)
    set(GW_ENGINE_search_tuner oscillator)
    set(GW_ENGINE_search_two two-carriers)

    set(GW_ENGINE_TARGETS)
    set(GW_ENGINE_TESTS)
    # A listener and a two-channel program.
    add_executable(engine_test_stereo engine_test_stereo.cpp)
    target_link_libraries(engine_test_stereo gw_gui)
    list(APPEND GW_ENGINE_TARGETS engine_test_stereo)
    foreach(E reception voice losses layers-music layers-voice layers-search layers-presets changes upward sending)
        add_test(NAME engine_test_stereo_${E} COMMAND engine_test_stereo ${E})
        list(APPEND GW_ENGINE_TESTS engine_test_stereo_${E})
    endforeach()
    # A listener on default settings and a station that announces its streams.
    add_executable(engine_test_service engine_test_service.cpp)
    target_link_libraries(engine_test_service gw_gui)
    list(APPEND GW_ENGINE_TARGETS engine_test_service)
    foreach(E streams pair slow foreign changes)
        add_test(NAME engine_test_service_${E} COMMAND engine_test_service ${E})
        list(APPEND GW_ENGINE_TESTS engine_test_service_${E})
    endforeach()
    foreach(P ${GW_ENGINE_PROGRAMS})
        add_executable(engine_test_${P} engine_test_${P}.cpp)
        target_link_libraries(engine_test_${P} gw_gui)
        list(APPEND GW_ENGINE_TARGETS engine_test_${P})
        set(GW_ENGINE_ALL_SECTIONS)
        foreach(E ${GW_ENGINE_${P}_ENTRIES})
            add_test(NAME engine_test_${E} COMMAND engine_test_${P} ${GW_ENGINE_${E}})
            list(APPEND GW_ENGINE_ALL_SECTIONS ${GW_ENGINE_${E}})
            list(APPEND GW_ENGINE_TESTS engine_test_${E})
        endforeach()
        add_test(NAME engine_test_sections_${P}
                 COMMAND engine_test_${P} --covers ${GW_ENGINE_ALL_SECTIONS})
        list(APPEND GW_ENGINE_TESTS engine_test_sections_${P})
    endforeach()
    # Reads the queue of a simulated device by the clock on the wall: on a computer that
    # other tests keep busy, the engine's late ticks show in it.
    set_tests_properties(engine_test_device_queue PROPERTIES RUN_SERIAL TRUE)
    # The window's net rate against the link the engine builds.
    add_executable(gui_rate_test gui_rate_test.cpp)
    target_link_libraries(gui_rate_test gw_gui)
    add_test(NAME gui_rate_test COMMAND gui_rate_test)
    list(APPEND GW_ENGINE_TARGETS gui_rate_test)
    list(APPEND GW_ENGINE_TESTS gui_rate_test)
    add_executable(gui_repair_test gui_repair_test.cpp)
    target_link_libraries(gui_repair_test gw_gui)
    add_test(NAME gui_repair_test COMMAND gui_repair_test)
    list(APPEND GW_ENGINE_TARGETS gui_repair_test)
    list(APPEND GW_ENGINE_TESTS gui_repair_test)
    # A stereo source on the sending side: capture, WAV, test tone, and the form
    # on the air.
    add_executable(stereo_send_test stereo_send_test.cpp)
    target_link_libraries(stereo_send_test gw_gui)
    add_test(NAME stereo_send_test COMMAND stereo_send_test)
    list(APPEND GW_ENGINE_TARGETS stereo_send_test)
    list(APPEND GW_ENGINE_TESTS stereo_send_test)
    # Scenes for the search without preambles; run by hand.
    add_executable(scenes_engine_test scenes_engine_test.cpp)
    target_link_libraries(scenes_engine_test gw_gui)
    list(APPEND GW_ENGINE_TARGETS scenes_engine_test)
    add_custom_target(engine_test)
    add_dependencies(engine_test ${GW_ENGINE_TARGETS})
    foreach(T ${GW_ENGINE_TESTS})
        set_property(TEST ${T} APPEND PROPERTY ENVIRONMENT "GW_MONITOR_DEVICE=${GW_TEST_MONITOR_DEVICE}")
    endforeach()
    set_property(TEST gui_rate_test gui_repair_test stereo_send_test APPEND PROPERTY ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
    # Some cases write files, and 9e runs the tools: the output directory and
    # the tool paths.
    foreach(T ${GW_ENGINE_TARGETS})
        target_compile_definitions(${T} PRIVATE
            GW_TEST_OUT_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        if(TARGET gw_encode AND TARGET gw_decode)
            add_dependencies(${T} gw_encode gw_decode)
            target_compile_definitions(${T} PRIVATE
                GW_ENCODE_EXE="$<TARGET_FILE:gw_encode>"
                GW_DECODE_EXE="$<TARGET_FILE:gw_decode>")
        endif()
    endforeach()
    if(WIN32)
        if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.22)
            set_tests_properties(${GW_ENGINE_TESTS} PROPERTIES ENVIRONMENT_MODIFICATION
                "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt6::Core>")
        else()
            # ENVIRONMENT_MODIFICATION needs CMake 3.22 and is ignored before
            # it. ENVIRONMENT replaces the variable, so the PATH seen at
            # configure time follows Qt's directory; its separators are
            # escaped so the property keeps it as one entry.
            string(REPLACE ";" "\\;" GW_CONFIGURE_PATH "$ENV{PATH}")
            set_tests_properties(${GW_ENGINE_TESTS} PROPERTIES ENVIRONMENT
                "PATH=$<TARGET_FILE_DIR:Qt6::Core>\\;${GW_CONFIGURE_PATH}")
        endif()
    endif()
endif()

# gui_test.cpp again, built with GW_GUI_SESSION_TESTS and linked to the GUI
# library: the session save/restore call sites of MainWindow and the spectrum
# drag-to-tune check, against a scratch settings store beside the executable.
# It runs on Qt's offscreen platform; QT_PLUGIN_PATH points at the Qt plugin
# directory of the Qt that was linked (the vcpkg layout puts it next to bin).
if(TARGET gw_gui)
    add_executable(gui_session_test gui_test.cpp)
    target_compile_definitions(gui_session_test PRIVATE GW_GUI_SESSION_TESTS)
    target_link_libraries(gui_session_test gw_gui)
    add_test(NAME gui_session_test COMMAND gui_session_test)
    set_property(TEST gui_session_test APPEND PROPERTY ENVIRONMENT "GW_MONITOR_DEVICE=${GW_TEST_MONITOR_DEVICE}")
    set_property(TEST gui_session_test APPEND PROPERTY ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
    if(WIN32 AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.22)
        set_tests_properties(gui_session_test PROPERTIES ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt6::Core>;QT_PLUGIN_PATH=set:$<TARGET_FILE_DIR:Qt6::Core>/../Qt6/plugins")
    endif()
    # The same program again from a folder named with letters outside ASCII: the
    # settings and every saved file must still be written and found.
    if(WIN32)
        add_test(NAME gui_session_utf8_path_test
                 COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:gui_session_test>
                         -DWORK=${CMAKE_CURRENT_BINARY_DIR}
                         -P ${CMAKE_CURRENT_SOURCE_DIR}/utf8_path_run.cmake)
        set_property(TEST gui_session_utf8_path_test APPEND PROPERTY
                     ENVIRONMENT "GW_MONITOR_DEVICE=${GW_TEST_MONITOR_DEVICE}")
        if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.22)
            set_tests_properties(gui_session_utf8_path_test PROPERTIES ENVIRONMENT_MODIFICATION
                "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt6::Core>;QT_PLUGIN_PATH=set:$<TARGET_FILE_DIR:Qt6::Core>/../Qt6/plugins;QT_QPA_PLATFORM=set:offscreen")
        endif()
    endif()
endif()

# The waterfall benchmark's default mode is a long sweep; register only its
# FAST --smoke variant (a few SNR points) as the ctest gate, asserting the
# BER/FER waterfall is finite and monotone-non-increasing.
add_test(NAME benchmark_waterfall_smoke
         COMMAND benchmark_waterfall --smoke)

# The measured-vs-modeled comparison, asserted: every AWGN row of the ladder
# must close within 1 dB of its measured Es/N0 and within [-1.0, +2.0] dB of
# computeThreshold. A bounded run
# (0.5 dB steps, 100 frames per point, AWGN only).
add_test(NAME benchmark_waterfall_awgn_gate
         COMMAND benchmark_waterfall --awgn-gate)

# exit_chart's full run sweeps two EXIT curves; register only its FAST
# --selftest variant as the ctest gate: J/Jinv round-trip, MI estimator in
# [0,1] tracking I_A, and a monotone demapper EXIT curve. The exit_chart
# tool target is built under BUILD_CLI, so only wire the test when it exists.
if(TARGET exit_chart)
    add_test(NAME exit_chart_selftest COMMAND exit_chart --selftest)
endif()

# --- Per-test timeouts ---
# Without these, a deadlock in any suite hangs until the job-level time limit of
# the hosted builds kills the whole run, with no indication of which suite hung
# or whether the rest passed. In a Release build most tests take a few seconds;
# the slow ones are in long_tests.txt (see the end of this file). A Debug build
# takes three to ten times as long.
set(GW_TEST_TIMEOUT_DEFAULT 300)   # seconds
set(GW_TEST_TIMEOUT_LONG    1200)  # Monte-Carlo / sweep suites

get_property(GW_REGISTERED_TESTS DIRECTORY PROPERTY TESTS)
set_tests_properties(${GW_REGISTERED_TESTS} PROPERTIES
                     TIMEOUT ${GW_TEST_TIMEOUT_DEFAULT})

# Suites that run Monte-Carlo sweeps or exhaustive parameter walks rather
# than fixed-size round trips. computed_params_test is the slowest of the
# set (a few hundred thousand configurations).
foreach(T benchmark_waterfall_smoke benchmark_waterfall_awgn_gate
          ldpc_protograph_test labeling_test
          passband_loopback_test integration_test rs_chain_test
          dsp_primitives_test computed_params_test passband_snr_test
          window_offset_test link_impairment_test multipath_estimate_test
          frontend_test_first_qpsk
          frontend_test_first_qam ${GW_ENGINE_TESTS}
          ${GW_CHANNELIZER_TESTS})
    if(TEST ${T})
        set_tests_properties(${T} PROPERTIES TIMEOUT ${GW_TEST_TIMEOUT_LONG})
    endif()
endforeach()
if(TEST exit_chart_selftest)
    set_tests_properties(exit_chart_selftest PROPERTIES
                         TIMEOUT ${GW_TEST_TIMEOUT_LONG})
endif()

# CarrierTx and the carrier_link.hpp configuration helpers.
add_executable(carrier_tx_test carrier_tx_test.cpp)
target_link_libraries(carrier_tx_test gw_core)
add_test(NAME carrier_tx_test COMMAND carrier_tx_test)

# CarrierTx in layered modes: one entry a part, the plans apart.
add_executable(carrier_tx_layered_test carrier_tx_layered_test.cpp)
target_link_libraries(carrier_tx_layered_test gw_core)
foreach(part budget changes plan)
    add_test(NAME carrier_tx_layered_test_${part} COMMAND carrier_tx_layered_test ${part})
endforeach()
foreach(fft 64 128 256 1024)
    foreach(part flags rate hold pairs)
        add_test(NAME carrier_tx_layered_test_${part}_${fft} COMMAND carrier_tx_layered_test ${part} ${fft})
    endforeach()
endforeach()

# PreambleSearch against a direct double-precision reference.
add_executable(preamble_search_test preamble_search_test.cpp)
target_link_libraries(preamble_search_test gw_core)
add_test(NAME preamble_search_test COMMAND preamble_search_test)

# The pooled per-frame channel estimate at low SNR, through CarrierTx and CarrierRx.
add_executable(low_snr_estimate_test low_snr_estimate_test.cpp)
target_link_libraries(low_snr_estimate_test gw_core)
foreach(part real0 real1 real2 real3 genie large)
    add_test(NAME low_snr_estimate_test_${part} COMMAND low_snr_estimate_test ${part})
endforeach()

# CarrierRx behind CarrierTx: loopback, impairments, chunking, lock loss and
# recovery, noise, mode changes.
set(GW_CARRIER_LINK_GROUPS basic recovery acquire frontend)
foreach(group ${GW_CARRIER_LINK_GROUPS})
    add_executable(carrier_link_${group}_test carrier_link_${group}_test.cpp)
    target_link_libraries(carrier_link_${group}_test gw_core)
endforeach()
# The default runs as several entries that can run at the same time. Every
# section of every program belongs to exactly one of them;
# carrier_link_test_covered fails when one is left out.
set(GW_CARRIER_LINK_SECTIONS "")
function(gw_carrier_link_entry entry group)
    list(JOIN ARGN "," names)
    add_test(NAME carrier_link_test_${entry} COMMAND carrier_link_${group}_test --run ${names})
    set_tests_properties(carrier_link_test_${entry} PROPERTIES TIMEOUT ${GW_TEST_TIMEOUT_LONG})
    set(GW_CARRIER_LINK_SECTIONS ${GW_CARRIER_LINK_SECTIONS} ${ARGN} PARENT_SCOPE)
endfunction()
gw_carrier_link_entry(basic basic clean impairments noise_modes chunking controls many_packets)
gw_carrier_link_entry(recovery recovery signal_removed samples_dropped slip_recovery big_configs
                      tx_restart mode_change)
gw_carrier_link_entry(window_fft64_a acquire window_tracking_fft64_a)
gw_carrier_link_entry(window_fft64_b acquire window_tracking_fft64_b)
gw_carrier_link_entry(window_fft128_a acquire window_tracking_fft128_a)
gw_carrier_link_entry(window_fft128_b acquire window_tracking_fft128_b)
gw_carrier_link_entry(window_ssb_a acquire window_tracking_ssb_a)
gw_carrier_link_entry(window_ssb_b acquire window_tracking_ssb_b)
gw_carrier_link_entry(grid_fft64 acquire acq_grid_fft64)
gw_carrier_link_entry(grid_fft128 acquire acq_grid_fft128)
gw_carrier_link_entry(grid_ssb acquire acq_grid_ssb)
gw_carrier_link_entry(edge acquire accept_edge check_scan_exact lock_latency)
gw_carrier_link_entry(start_sweep acquire start_sweep)
gw_carrier_link_entry(false_lock_fft64 acquire false_lock_gate_fft64)
gw_carrier_link_entry(false_lock_fft128 acquire false_lock_gate_fft128)
gw_carrier_link_entry(false_lock_ssb acquire false_lock_gate_ssb)
gw_carrier_link_entry(payload_false_fft64 acquire payload_known_false_fft64)
gw_carrier_link_entry(payload_false_fft128 acquire payload_known_false_fft128)
gw_carrier_link_entry(payload_false_ssb acquire payload_known_false_ssb)
gw_carrier_link_entry(wide acquire noise wide_validation wide_search_range wide_lock wide_outside)
gw_carrier_link_entry(wide_drift acquire wide_drift drift_rate wide_zero_offset wide_noise)
gw_carrier_link_entry(small_fft acquire pcheck_small_fft first_codeword)
gw_carrier_link_entry(small_fft_acq_fft64 acquire small_fft_acq_fft64)
gw_carrier_link_entry(small_fft_acq_fft128 acquire small_fft_acq_fft128)
gw_carrier_link_entry(small_fft_acq_ssb acquire small_fft_acq_ssb)
gw_carrier_link_entry(frontend frontend frontend_retuned drift_frontend retune_window undo_history
                      drift_limit guards guards_scale)
gw_carrier_link_entry(guards_garbage frontend guards_garbage)
gw_carrier_link_entry(handover frontend handover_8k)
gw_carrier_link_entry(handover_16k frontend handover_16k)
gw_carrier_link_entry(handover_16k_shift frontend handover_16k_shift)
gw_carrier_link_entry(far_fft64_floor frontend far_end_fft64_floor)
gw_carrier_link_entry(far_fft64 frontend far_end_fft64)
gw_carrier_link_entry(far_ssb_floor frontend far_end_ssb_floor)
gw_carrier_link_entry(far_ssb frontend far_end_ssb)
gw_carrier_link_entry(far_fft128_floor frontend far_end_fft128_floor)
gw_carrier_link_entry(far_fft128 frontend far_end_fft128)
gw_carrier_link_entry(far_fft256_floor frontend far_end_fft256_floor)
gw_carrier_link_entry(far_fft256 frontend far_end_fft256)
gw_carrier_link_entry(far_rest frontend far_end_clock far_end_state far_end_quiet)
gw_carrier_link_entry(far_live_quarter frontend far_end_live_quarter)
gw_carrier_link_entry(far_live_1024 frontend far_end_live_1024)
gw_carrier_link_entry(far_live_4096 frontend far_end_live_4096)
gw_carrier_link_entry(far_quarter frontend far_end_quarter)
list(JOIN GW_CARRIER_LINK_SECTIONS "," GW_CARRIER_LINK_ALL)
set(GW_CARRIER_LINK_PROGRAMS "")
foreach(group ${GW_CARRIER_LINK_GROUPS})
    list(APPEND GW_CARRIER_LINK_PROGRAMS $<TARGET_FILE:carrier_link_${group}_test>)
endforeach()
list(JOIN GW_CARRIER_LINK_PROGRAMS "," GW_CARRIER_LINK_PROGRAMS)
add_test(NAME carrier_link_test_covered
         COMMAND ${CMAKE_COMMAND} -DPROGRAMS=${GW_CARRIER_LINK_PROGRAMS}
                 -DREGISTERED=${GW_CARRIER_LINK_ALL}
                 -P ${CMAKE_CURRENT_SOURCE_DIR}/carrier_link_covered.cmake)

# Routing layer: route text, validation, deinterleave, pass-through bit
# exactness, summing, I/Q routes, full-scale report, software loopback, and the
# whole-frame ring copies of the multi-channel device path (the null backend
# only; no real device is opened).
add_executable(routing_test routing_test.cpp)
target_link_libraries(routing_test gw_core)
add_test(NAME routing_test COMMAND routing_test)

# The automatic device rate (highest rate two devices share): the pure
# resolution on lists of native rates; no device is opened.
add_executable(device_rate_test device_rate_test.cpp)
target_link_libraries(device_rate_test gw_core)
add_test(NAME device_rate_test COMMAND device_rate_test)

# The exclusive-mode device layer on a real device. Opens streams ONLY on the
# VB-Audio cable pair, found by exact name; returns 77 (Skipped) when either
# end is missing, so machines without the cable skip it.
if(WIN32 AND GW_ENABLE_AUDIO)
    add_executable(wasapi_cable_test wasapi_cable_test.cpp)
    target_link_libraries(wasapi_cable_test gw_core)
    add_test(NAME wasapi_cable_test COMMAND wasapi_cable_test)
    set_tests_properties(wasapi_cable_test PROPERTIES
        SKIP_RETURN_CODE 77 LABELS hardware TIMEOUT 120
        ENVIRONMENT "GW_MONITOR_DEVICE=none")
endif()

# Float to driver sample formats and back (pure; no device).
add_executable(sample_convert_test sample_convert_test.cpp)
target_link_libraries(sample_convert_test gw_core)
add_test(NAME sample_convert_test COMMAND sample_convert_test)

# Per-symbol impulse and dropout detector (receiver side).
add_executable(air_detector_test air_detector_test.cpp)
target_link_libraries(air_detector_test gw_core)
add_test(NAME air_detector_test COMMAND air_detector_test)

# Broadcast stream encoder and decoder: packets to frames of cells and back.
add_executable(air_stream_test air_stream_test.cpp)
target_link_libraries(air_stream_test gw_core)
foreach(part vectors events)
    add_test(NAME air_stream_test_${part} COMMAND air_stream_test ${part})
endforeach()

# The cells of a layered mode: join and split.
add_executable(layer_cells_test layer_cells_test.cpp)
target_link_libraries(layer_cells_test gw_core)
add_test(NAME layer_cells_test COMMAND layer_cells_test)

# Layered modes: streams, loss points, confidence, mode changes, impulses. The
# first two groups are split so that they run side by side.
add_executable(air_layered_test air_layered_test.cpp)
target_link_libraries(air_layered_test gw_core)
foreach(plan 0 1 2 3)
    add_test(NAME air_layered_test_clean_${plan} COMMAND air_layered_test clean ${plan})
endforeach()
foreach(mode RANGE 52 63)
    add_test(NAME air_layered_test_loss_${mode} COMMAND air_layered_test loss ${mode})
endforeach()
foreach(part apart confidence changes misc)
    add_test(NAME air_layered_test_${part} COMMAND air_layered_test ${part})
endforeach()

# The link-control message and its place in the packet queue.
add_executable(air_control_test air_control_test.cpp)
target_link_libraries(air_control_test gw_core)
add_test(NAME air_control_test COMMAND air_control_test)

# The tools on a stereo stream that is not stream 0.
if(TARGET gw_decode)
    add_executable(cli_stream_pair_test cli_stream_pair_test.cpp)
    target_link_libraries(cli_stream_pair_test gw_core)
    add_dependencies(cli_stream_pair_test gw_decode)
    add_test(NAME cli_stream_pair_test
             COMMAND cli_stream_pair_test $<TARGET_FILE:gw_decode> ${CMAKE_CURRENT_BINARY_DIR})
endif()

# What a station says of itself, and how a listener reads it.
add_executable(service_descriptor_test service_descriptor_test.cpp)
target_link_libraries(service_descriptor_test gw_core)
add_test(NAME service_descriptor_test COMMAND service_descriptor_test)

# The padded preamble of the modulator.
add_executable(air_preamble_test air_preamble_test.cpp)
target_link_libraries(air_preamble_test gw_core)
add_test(NAME air_preamble_test COMMAND air_preamble_test)

# The demodulator's symbol hold and preview.
add_executable(equalizer_hold_test equalizer_hold_test.cpp)
target_link_libraries(equalizer_hold_test gw_core)
add_test(NAME equalizer_hold_test COMMAND equalizer_hold_test)

# Pilot values from samples and the pilot timing, on the test signal of the
# stream air interface.
add_executable(air_pilot_reader_test air_pilot_reader_test.cpp)
target_link_libraries(air_pilot_reader_test gw_core)
add_test(NAME air_pilot_reader_test COMMAND air_pilot_reader_test)

# Reading word and counter from any symbol, with the search in front: a few
# tune-ins a plan, the failed places, and noise with the readers forced to start.
add_executable(air_tune_in_test air_tune_in_test.cpp)
target_link_libraries(air_tune_in_test gw_core)
add_test(NAME air_tune_in_test_units COMMAND air_tune_in_test units)
foreach(plan 0 1 2 3)
    add_test(NAME air_tune_in_test_plan${plan} COMMAND air_tune_in_test plan ${plan})
endforeach()
foreach(plan 0 3 7)
    add_test(NAME air_tune_in_test_loud${plan} COMMAND air_tune_in_test loud ${plan})
endforeach()

# Every number of tune-ins that start at a preamble, to compare two builds.
add_executable(air_tune_in_dump air_tune_in_dump.cpp)
target_link_libraries(air_tune_in_dump gw_core)

# Stream encoder: the next frame's payload, frames until sent, and restarts.
add_executable(air_encoder_test air_encoder_test.cpp)
target_link_libraries(air_encoder_test gw_core)
add_test(NAME air_encoder_test COMMAND air_encoder_test)

# Counter thresholds, and the decisions from pilot values to a confirmed lock.
add_executable(air_acquire_test air_acquire_test.cpp)
target_link_libraries(air_acquire_test gw_core)
add_test(NAME air_acquire_test_thresholds COMMAND air_acquire_test thresholds)
foreach(case 0 1 2)
    add_test(NAME air_acquire_test_fading${case} COMMAND air_acquire_test fading ${case})
endforeach()
foreach(plan RANGE 0 5)
    add_test(NAME air_acquire_test_plan${plan} COMMAND air_acquire_test plan ${plan})
endforeach()

# Finding a signal from its cyclic prefix and its pilots: the transmitter's
# signal and noise, one entry a plan and section.
add_executable(air_search_test air_search_test.cpp)
target_link_libraries(air_search_test gw_core)
add_test(NAME air_search_test_units COMMAND air_search_test units)
add_test(NAME air_search_test_filter COMMAND air_search_test filter)
foreach(plan RANGE 0 3)
    add_test(NAME air_search_test_align${plan} COMMAND air_search_test align ${plan})
    add_test(NAME air_search_test_noise${plan} COMMAND air_search_test noise ${plan})
    add_test(NAME air_search_test_paths${plan} COMMAND air_search_test paths ${plan})
endforeach()
foreach(plan 0 1 2 3 7 11)
    add_test(NAME air_search_test_rule${plan} COMMAND air_search_test against ${plan})
endforeach()

# Transmitter frame clock: clock time to superframe and frame.
add_executable(air_clock_test air_clock_test.cpp)
target_link_libraries(air_clock_test gw_core)
add_test(NAME air_clock_test COMMAND air_clock_test)

# Carrier configuration of the stream air interface.
add_executable(carrier_air_config_test carrier_air_config_test.cpp)
target_link_libraries(carrier_air_config_test gw_core)
add_test(NAME carrier_air_config_test COMMAND carrier_air_config_test)

# Link-layer parts that do not depend on a frame format: mode table, scrambler,
# packets and containers, bit-permutation selector, preamble length rule.
add_executable(link_modes_test link_modes_test.cpp)
target_link_libraries(link_modes_test gw_core)
add_test(NAME link_modes_test COMMAND link_modes_test)

# Stream codewords on a channel: every mode through the stream layer, codeword
# loss, white noise gates, repetition gain, energy dispersal, bad input.
add_executable(air_codeword_channel_test air_codeword_channel_test.cpp)
target_link_libraries(air_codeword_channel_test gw_core)
add_test(NAME air_codeword_channel_test COMMAND air_codeword_channel_test)

# CarrierTx on the stream air interface, checked at known positions.
add_executable(carrier_air_tx_test carrier_air_tx_test.cpp)
target_link_libraries(carrier_air_tx_test gw_core)
add_test(NAME carrier_air_tx_test COMMAND carrier_air_tx_test)

# What CarrierTx sends, received with known timing: one entry a plan.
add_executable(carrier_air_loop_test carrier_air_loop_test.cpp)
target_link_libraries(carrier_air_loop_test gw_core)
foreach(plan RANGE 0 4)
    add_test(NAME carrier_air_loop_test_${plan} COMMAND carrier_air_loop_test ${plan})
endforeach()

# The locked receiver of the stream air interface.
add_executable(carrier_rx_air_test carrier_rx_air_test.cpp)
target_link_libraries(carrier_rx_air_test gw_core)
foreach(section fft64_48 fft64_12 ssb_48 default_48 default_12 controls losses)
    add_test(NAME carrier_rx_air_test_${section} COMMAND carrier_rx_air_test ${section})
endforeach()

# CarrierTx into CarrierRx in the layered modes: both layers and their pairs.
add_executable(carrier_rx_layered_test carrier_rx_layered_test.cpp)
target_link_libraries(carrier_rx_layered_test gw_core)
add_test(NAME carrier_rx_layered_test_first COMMAND carrier_rx_layered_test first)
foreach(mode RANGE 52 63)
    add_test(NAME carrier_rx_layered_test_loss${mode} COMMAND carrier_rx_layered_test loss ${mode})
endforeach()
foreach(plan RANGE 3)
    add_test(NAME carrier_rx_layered_test_clean${plan} COMMAND carrier_rx_layered_test clean ${plan})
endforeach()
set(gw_layered_parts
    "tune 0 56 0" "tune 0 57 0" "tune 0 60 0" "tune 1 56 0" "tune 2 52 0"
    "tune 0 52 1" "tune 0 60 1" "tune 1 56 1" "tune 2 52 1" "tune 2 60 1" "tune 3 56 1"
    "apart 0 56" "apart 0 60" "apart 2 52" "apart 2 60" "dead 0" "dead 2" "queued 0" "queued 2"
    "missed 0 56 58 0" "missed 0 60 62 0" "missed 0 60 10 0" "missed 2 56 58 0"
    "missed 0 56 58 1" "missed 0 60 62 1" "missed 0 60 10 1" "missed 2 56 58 1"
    "hole 0 52" "hole 0 60" "hole 2 56")
foreach(change "60 10" "10 60" "60 12" "56 58")
    foreach(plan 0 2)
        list(APPEND gw_layered_parts "change ${change} 1 ${plan}" "change ${change} 0 ${plan}")
    endforeach()
endforeach()
foreach(part ${gw_layered_parts})
    string(REPLACE " " "_" name "${part}")
    separate_arguments(part)
    add_test(NAME carrier_rx_layered_test_${name} COMMAND carrier_rx_layered_test ${part})
endforeach()

# CarrierTx into CarrierRx on the stream air interface: one entry a plan.
add_executable(carrier_air_link_test carrier_air_link_test.cpp)
target_link_libraries(carrier_air_link_test gw_core)
foreach(plan RANGE 0 3)
    add_test(NAME carrier_air_link_test_${plan} COMMAND carrier_air_link_test ${plan})
endforeach()

# CarrierTx on the stream air interface: restarts, holes in the sample stream,
# mode changes, and the peak reducer.
add_executable(carrier_air_restart_test carrier_air_restart_test.cpp)
target_link_libraries(carrier_air_restart_test gw_core)
foreach(part restart hole mode papr)
    add_test(NAME carrier_air_restart_test_${part} COMMAND carrier_air_restart_test ${part})
endforeach()
add_test(NAME carrier_air_restart_test_announce COMMAND carrier_air_restart_test announce)
add_test(NAME carrier_air_restart_test_withdrawn COMMAND carrier_air_restart_test withdrawn)

# CarrierTx on the stream air interface allocates no more than its encoder.
add_executable(carrier_air_alloc_test carrier_air_alloc_test.cpp)
target_link_libraries(carrier_air_alloc_test gw_core)
add_test(NAME carrier_air_alloc_test COMMAND carrier_air_alloc_test)

# The noise of each carrier from its cells: with the vector instructions, and
# with the plain loop. It needs the header alone.
foreach(kind cell_noise_test cell_noise_plain_test)
    add_executable(${kind} cell_noise_test.cpp)
    target_include_directories(${kind} PRIVATE ${CMAKE_SOURCE_DIR}/include)
    add_test(NAME ${kind} COMMAND ${kind})
endforeach()
target_compile_definitions(cell_noise_plain_test PRIVATE GW_FOUR_PLAIN)

# How a symbol is cut out of the signal: a soft edge beside a strong neighbor, a
# hard one under a long echo.
add_executable(soft_edge_test soft_edge_test.cpp)
target_link_libraries(soft_edge_test gw_core)
add_test(NAME soft_edge_test COMMAND soft_edge_test)

# The two widest FM channels in the fastest mode beside a station's own signals,
# through the channel filters at 384 kHz.
add_executable(fm_channels_test fm_channels_test.cpp)
target_link_libraries(fm_channels_test gw_core)
add_test(NAME fm_channels_test COMMAND fm_channels_test)

# The pilots' tracker, driven directly.
add_executable(pilot_refresh_test pilot_refresh_test.cpp)
target_link_libraries(pilot_refresh_test gw_core)
foreach(section held offset certain)
    add_test(NAME pilot_refresh_test_${section} COMMAND pilot_refresh_test ${section})
endforeach()

# The stream receiver losing an attempt or a lock, and what it decodes after that.
add_executable(carrier_rx_loss_test carrier_rx_loss_test.cpp)
target_link_libraries(carrier_rx_loss_test gw_core)
foreach(section noise otherplan timing clockloop missed slip holes notnumber lowest limits tiny early wrong noisy interferer edge gaps lowestbeside onset beside echo waiting bursts waitlimit stall)
    add_test(NAME carrier_rx_loss_test_${section} COMMAND carrier_rx_loss_test ${section})
endforeach()

# The word and the counter read a second time beside the stream receiver's lock.
add_executable(carrier_rx_change_test carrier_rx_change_test.cpp)
target_link_libraries(carrier_rx_change_test gw_core)
add_test(NAME carrier_rx_change_test COMMAND carrier_rx_change_test)

add_executable(carrier_rx_look_test carrier_rx_look_test.cpp)
target_link_libraries(carrier_rx_look_test gw_core)
foreach(section change counter jump clock quiet unread noise follow forced)
    foreach(plan RANGE 3)
        add_test(NAME carrier_rx_look_test_${section}${plan} COMMAND carrier_rx_look_test ${section} ${plan})
    endforeach()
endforeach()

# The stream receiver tuning in by itself, without being told word or counter.
add_executable(carrier_rx_acquire_test carrier_rx_acquire_test.cpp)
target_link_libraries(carrier_rx_acquire_test gw_core)
foreach(plan RANGE 0 4)
    add_test(NAME carrier_rx_acquire_test_tune${plan} COMMAND carrier_rx_acquire_test tune ${plan})
    add_test(NAME carrier_rx_acquire_test_clock${plan} COMMAND carrier_rx_acquire_test clock ${plan})
endforeach()
foreach(section chunks failed frontend afc link cost)
    add_test(NAME carrier_rx_acquire_test_${section} COMMAND carrier_rx_acquire_test ${section})
endforeach()
foreach(plan 0 1)
    add_test(NAME carrier_rx_acquire_test_fading${plan} COMMAND carrier_rx_acquire_test fading ${plan})
endforeach()

# What the locked receiver follows: a clock error and a carrier drift.
add_executable(pilot_start_test pilot_start_test.cpp)
target_link_libraries(pilot_start_test gw_core)
foreach(plan RANGE 10)
    add_test(NAME pilot_start_test_plan${plan} COMMAND pilot_start_test ${plan})
endforeach()

add_executable(carrier_rx_pilot_lock_test carrier_rx_pilot_lock_test.cpp)
target_link_libraries(carrier_rx_pilot_lock_test gw_core)
foreach(plan RANGE 10)
    add_test(NAME carrier_rx_pilot_lock_test_plan${plan} COMMAND carrier_rx_pilot_lock_test plan ${plan})
endforeach()
add_test(NAME carrier_rx_pilot_lock_test_edges COMMAND carrier_rx_pilot_lock_test edges)
foreach(plan 0 1 2 3 5 10)
    add_test(NAME carrier_rx_pilot_lock_test_hardware${plan} COMMAND carrier_rx_pilot_lock_test hardware ${plan})
endforeach()

# The search without preambles inside the receiver: what it finds, and the
# attempts and locks that come of it.
add_executable(carrier_rx_search_test carrier_rx_search_test.cpp)
target_link_libraries(carrier_rx_search_test gw_core)
foreach(plan RANGE 10)
    add_test(NAME carrier_rx_search_test_align${plan} COMMAND carrier_rx_search_test align ${plan})
endforeach()
foreach(plan 0 1 2 3 5 7)
    add_test(NAME carrier_rx_search_test_same${plan} COMMAND carrier_rx_search_test same ${plan})
endforeach()
foreach(section single afc config)
    add_test(NAME carrier_rx_search_test_${section} COMMAND carrier_rx_search_test ${section})
endforeach()
add_executable(carrier_rx_comes_on_test carrier_rx_comes_on_test.cpp)
target_link_libraries(carrier_rx_comes_on_test gw_core)
foreach(section 0 1 2 3 4 5 6 7 8 9 10 dense)
    add_test(NAME carrier_rx_comes_on_test_${section} COMMAND carrier_rx_comes_on_test ${section})
endforeach()
add_executable(scenes_signals_test scenes_signals_test.cpp)
target_link_libraries(scenes_signals_test gw_core)
# Six still paths, on the plans whose pilots tell the fewest delays apart.
add_test(NAME scenes_signals_test_paths2 COMMAND scenes_signals_test check_paths 2 0)
add_test(NAME scenes_signals_test_paths4 COMMAND scenes_signals_test check_paths 4 0)
add_test(NAME scenes_signals_test_paths10 COMMAND scenes_signals_test check_paths 10 0)
add_executable(carrier_rx_beside_test carrier_rx_beside_test.cpp)
target_link_libraries(carrier_rx_beside_test gw_core)
foreach(section station anew word weak noise)
    foreach(plan 0 1 2 3)
        add_test(NAME carrier_rx_beside_test_${section}${plan} COMMAND carrier_rx_beside_test ${section} ${plan})
    endforeach()
endforeach()
foreach(plan 7 8 10)
    add_test(NAME carrier_rx_beside_test_station${plan} COMMAND carrier_rx_beside_test station ${plan})
    add_test(NAME carrier_rx_beside_test_anew${plan} COMMAND carrier_rx_beside_test anew ${plan})
endforeach()
add_test(NAME carrier_rx_beside_test_word10 COMMAND carrier_rx_beside_test word 10)
foreach(plan 0 3)
    add_test(NAME carrier_rx_beside_test_calls${plan} COMMAND carrier_rx_beside_test calls ${plan})
    add_test(NAME carrier_rx_beside_test_afc${plan} COMMAND carrier_rx_beside_test afc ${plan})
    add_test(NAME carrier_rx_beside_test_same${plan} COMMAND carrier_rx_beside_test same ${plan})
endforeach()
add_executable(carrier_rx_covered_test carrier_rx_covered_test.cpp)
target_link_libraries(carrier_rx_covered_test gw_core)
foreach(plan RANGE 10)
    add_test(NAME carrier_rx_covered_test_${plan} COMMAND carrier_rx_covered_test ${plan})
endforeach()
add_executable(carrier_rx_rise_test carrier_rx_rise_test.cpp)
target_link_libraries(carrier_rx_rise_test gw_core)
add_test(NAME carrier_rx_rise_test_weak1 COMMAND carrier_rx_rise_test weak 1 12.5 250 5)
add_test(NAME carrier_rx_rise_test_weak2 COMMAND carrier_rx_rise_test weak 2 8.5 100 6)
add_test(NAME carrier_rx_rise_test_reset0 COMMAND carrier_rx_rise_test reset 0)
add_test(NAME carrier_rx_rise_test_reset3 COMMAND carrier_rx_rise_test reset 3)
add_executable(carrier_rx_cost_test carrier_rx_cost_test.cpp)
target_link_libraries(carrier_rx_cost_test gw_core)
foreach(plan 0 3 5 8)
    add_test(NAME carrier_rx_cost_test_check${plan} COMMAND carrier_rx_cost_test check ${plan} 6)
endforeach()
add_executable(scenes_input_test scenes_input_test.cpp)
target_link_libraries(scenes_input_test gw_core)
add_executable(carrier_preambles_test carrier_preambles_test.cpp)
target_link_libraries(carrier_preambles_test gw_core)
add_test(NAME carrier_preambles_test_capacity COMMAND carrier_preambles_test capacity)
add_test(NAME carrier_preambles_test_stereo COMMAND carrier_preambles_test stereo)
add_test(NAME carrier_preambles_test_clean COMMAND carrier_preambles_test clean)
foreach(plan RANGE 0 10)
    foreach(what start middle change beacon loss)
        add_test(NAME carrier_preambles_test_${what}${plan} COMMAND carrier_preambles_test ${what} ${plan})
    endforeach()
endforeach()

add_executable(carrier_rx_lost_test carrier_rx_lost_test.cpp)
target_link_libraries(carrier_rx_lost_test gw_core)
foreach(plan 0 1 3 5)
    add_test(NAME carrier_rx_lost_test_end${plan} COMMAND carrier_rx_lost_test end ${plan})
    add_test(NAME carrier_rx_lost_test_fade${plan} COMMAND carrier_rx_lost_test fade ${plan})
    add_test(NAME carrier_rx_lost_test_alone${plan} COMMAND carrier_rx_lost_test alone ${plan} 2)
    add_test(NAME carrier_rx_lost_test_same${plan} COMMAND carrier_rx_lost_test same ${plan})
    add_test(NAME carrier_rx_lost_test_back${plan} COMMAND carrier_rx_lost_test back ${plan} 2)
endforeach()
# Weak streams that give locks which do not hold; the seeds are ones that once
# made the same lock for ever.
add_executable(carrier_rx_weak_test carrier_rx_weak_test.cpp)
target_link_libraries(carrier_rx_weak_test gw_core)
foreach(plan 1 4 10)
    add_test(NAME carrier_rx_weak_test${plan} COMMAND carrier_rx_weak_test ${plan})
endforeach()
add_executable(carrier_rx_air_lock_test carrier_rx_air_lock_test.cpp)
target_link_libraries(carrier_rx_air_lock_test gw_core)
foreach(plan RANGE 10)
    add_test(NAME carrier_rx_air_lock_test_bare${plan} COMMAND carrier_rx_air_lock_test bare ${plan})
    add_test(NAME carrier_rx_air_lock_test_beside${plan} COMMAND carrier_rx_air_lock_test beside ${plan})
    add_test(NAME carrier_rx_air_lock_test_onpilot${plan} COMMAND carrier_rx_air_lock_test onpilot ${plan})
endforeach()
foreach(plan 0 1 2 3 5 7)
    add_test(NAME carrier_rx_air_lock_test_outside${plan} COMMAND carrier_rx_air_lock_test outside ${plan})
    add_test(NAME carrier_rx_air_lock_test_foreign${plan} COMMAND carrier_rx_air_lock_test foreign ${plan} 40)
    add_test(NAME carrier_rx_air_lock_test_race${plan} COMMAND carrier_rx_air_lock_test race ${plan})
    add_test(NAME carrier_rx_air_lock_test_payload${plan} COMMAND carrier_rx_air_lock_test payload ${plan})
endforeach()
foreach(plan 0 3 5)
    add_test(NAME carrier_rx_air_lock_test_layers${plan} COMMAND carrier_rx_air_lock_test layers ${plan})
endforeach()
foreach(plan 0 3)
    add_test(NAME carrier_rx_air_lock_test_dies${plan} COMMAND carrier_rx_air_lock_test dies ${plan})
endforeach()
foreach(plan 0 1 2 4 5)
    add_test(NAME carrier_rx_air_lock_test_late${plan} COMMAND carrier_rx_air_lock_test late ${plan})
endforeach()
foreach(plan 7 8 9)
    add_test(NAME carrier_rx_air_lock_test_image${plan} COMMAND carrier_rx_air_lock_test image ${plan})
endforeach()
add_test(NAME carrier_rx_air_lock_test_offsets COMMAND carrier_rx_air_lock_test offsets)
add_test(NAME carrier_rx_air_lock_test_rest COMMAND carrier_rx_air_lock_test rest 3)
add_test(NAME carrier_rx_air_lock_test_noise COMMAND carrier_rx_air_lock_test noise 0 40)
foreach(plan 0 1 2 3)
    add_test(NAME carrier_rx_air_lock_test_gain${plan} COMMAND carrier_rx_air_lock_test gain ${plan})
endforeach()

add_executable(carrier_rx_track_test carrier_rx_track_test.cpp)
target_link_libraries(carrier_rx_track_test gw_core)
foreach(section drift preambles still tone aliases filter images rate held loop)
    add_test(NAME carrier_rx_track_test_${section} COMMAND carrier_rx_track_test ${section})
endforeach()
foreach(plan 0 1 2 3 4 5)
    add_test(NAME carrier_rx_track_test_clock${plan} COMMAND carrier_rx_track_test clock ${plan})
endforeach()

# What the stream receiver keeps and gives back after a lost lock or a failed
# attempt to tune in.
add_executable(carrier_rx_recover_test carrier_rx_recover_test.cpp)
target_link_libraries(carrier_rx_recover_test gw_core)
foreach(plan 0 1 3)
    add_test(NAME carrier_rx_recover_test_afc${plan} COMMAND carrier_rx_recover_test afc ${plan})
    add_test(NAME carrier_rx_recover_test_demod${plan} COMMAND carrier_rx_recover_test demod ${plan})
    add_test(NAME carrier_rx_recover_test_retune${plan} COMMAND carrier_rx_recover_test retune ${plan})
endforeach()
add_test(NAME carrier_rx_recover_test_afc_clock0 COMMAND carrier_rx_recover_test afc 0 10 150)
add_test(NAME carrier_rx_recover_test_afc_clock3 COMMAND carrier_rx_recover_test afc 3 10 -150 150)
add_test(NAME carrier_rx_recover_test_held COMMAND carrier_rx_recover_test held)

# The lock that a decoded container confirms: sooner than by the second reads,
# never under a wrong word or counter, and every packet once and in order.
add_executable(carrier_rx_lock_test carrier_rx_lock_test.cpp)
target_link_libraries(carrier_rx_lock_test gw_core)
foreach(plan 0 1 3 4)
    add_test(NAME carrier_rx_lock_test_sooner${plan} COMMAND carrier_rx_lock_test sooner ${plan} 48)
    add_test(NAME carrier_rx_lock_test_silent${plan} COMMAND carrier_rx_lock_test silent ${plan})
    add_test(NAME carrier_rx_lock_test_once${plan} COMMAND carrier_rx_lock_test once ${plan} 48)
    add_test(NAME carrier_rx_lock_test_hole${plan} COMMAND carrier_rx_lock_test hole ${plan} 48)
endforeach()
foreach(plan 0 1 3)
    add_test(NAME carrier_rx_lock_test_counter${plan} COMMAND carrier_rx_lock_test counter ${plan} 9)
    add_test(NAME carrier_rx_lock_test_counter_all${plan} COMMAND carrier_rx_lock_test counter ${plan})
    add_test(NAME carrier_rx_lock_test_change${plan} COMMAND carrier_rx_lock_test change ${plan} 48 9)
    add_test(NAME carrier_rx_lock_test_mode${plan} COMMAND carrier_rx_lock_test mode ${plan})
    add_test(NAME carrier_rx_lock_test_noise${plan} COMMAND carrier_rx_lock_test noise ${plan} 100)
endforeach()
add_test(NAME carrier_rx_lock_test_once_dense COMMAND carrier_rx_lock_test once 0 20)
# Fading that makes the first counter wrong now and then, the edge of the offset
# range with a clock 200 ppm off, and a mode with four copies of every codeword.
add_test(NAME carrier_rx_lock_test_fade COMMAND carrier_rx_lock_test time 1 48 13 110 5 0 0 2)
add_test(NAME carrier_rx_lock_test_edge COMMAND carrier_rx_lock_test time 0 48 1 40 3 200 15.9)
add_test(NAME carrier_rx_lock_test_copies COMMAND carrier_rx_lock_test time 3 2 1 40)
add_test(NAME carrier_rx_lock_test_seeds COMMAND carrier_rx_lock_test seeds)

# When a locked listener is told "Signal found, too weak": times to show and to clear,
# restart of the sums, a series worked out by hand, and changes an hour.
add_executable(air_status_test air_status_test.cpp)
target_link_libraries(air_status_test gw_core)
add_test(NAME air_status_test COMMAND air_status_test)

# Numbering of Mid and Side packets, the pair hold queue, the Mid/Side mixer,
# and the stereo encoder.
add_executable(layer_pairing_test layer_pairing_test.cpp)
target_link_libraries(layer_pairing_test gw_core)
foreach(part rules random deep)
    add_test(NAME layer_pairing_test_${part} COMMAND layer_pairing_test ${part})
endforeach()
add_executable(stereo_pair_test stereo_pair_test.cpp)
target_link_libraries(stereo_pair_test gw_core)
foreach(part queue mixer crossfade gap)
    add_test(NAME stereo_pair_test_${part} COMMAND stereo_pair_test ${part})
endforeach()
add_executable(stereo_pair_stream_test stereo_pair_stream_test.cpp)
target_link_libraries(stereo_pair_stream_test gw_core)
add_test(NAME stereo_pair_stream_test COMMAND stereo_pair_stream_test)

add_executable(stereo_encoder_test stereo_encoder_test.cpp)
target_link_libraries(stereo_encoder_test gw_core)
add_test(NAME stereo_encoder_test COMMAND stereo_encoder_test)

# --- The slow tests ---
# long_tests.txt names the tests that take more than 4 s in a Release build.
# They carry the label "long": `ctest -LE long` runs the others in a minute or
# two. A new slow test goes into it, or the Debug leg on Windows, where a test
# takes ten times as long, runs out of time. Nine programs keep their quickest
# test out of it, so that the Debug leg runs some of them.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS long_tests.txt)
file(STRINGS long_tests.txt GW_LONG_TESTS)
get_property(GW_REGISTERED_TESTS DIRECTORY PROPERTY TESTS)
foreach(T ${GW_LONG_TESTS})
    if(T IN_LIST GW_REGISTERED_TESTS)
        set_property(TEST ${T} APPEND PROPERTY LABELS long)
    endif()
endforeach()
# A test's own TIMEOUT wins over `ctest --timeout`, so a build that runs many
# times slower (the sanitizers) stretches the limits here.
set(GW_TEST_TIMEOUT_SCALE 1 CACHE STRING "Whole number the time limit of every test is multiplied by")
if(GW_TEST_TIMEOUT_SCALE GREATER 1)
    foreach(T ${GW_REGISTERED_TESTS})
        get_test_property(${T} TIMEOUT GW_LIMIT)
        if(GW_LIMIT)
            math(EXPR GW_LIMIT "${GW_LIMIT} * ${GW_TEST_TIMEOUT_SCALE}")
            set_tests_properties(${T} PROPERTIES TIMEOUT ${GW_LIMIT})
        endif()
    endforeach()
endif()
# On Windows a failed check of the Debug library goes to the log instead of
# opening an error box, which hangs a hosted build until its time limit.
if(MSVC)
    get_property(GW_TEST_PROGRAMS DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
    add_library(gw_debug_reports OBJECT debug_reports.cpp)
    foreach(T ${GW_TEST_PROGRAMS})
        get_target_property(GW_TYPE ${T} TYPE)
        if(GW_TYPE STREQUAL "EXECUTABLE")
            target_sources(${T} PRIVATE $<TARGET_OBJECTS:gw_debug_reports>)
        endif()
    endforeach()
endif()
# The test programs too get the UTF-8 code page on Windows.
gw_utf8_programs()
