# Changelog

## Unreleased (after 0.1.0 beta)

A correctness pass over the whole modem. Most of it is invisible when the link
is clean and decisive when it is not: timing, channel estimation, the real-IF
front end, the transmit clock, the outer code and the configuration loader all
changed. **Both ends of a link must run the same build**: the pilot pattern,
the converter filters, the short training block, the preamble handling, and
the `.raw` file format of the command-line tools differ from 0.1.0.

The first part of the placement layer is in the library as well: a band plan
stated in Hz, carrier allocations given as explicit run lists, a carrier-offset
estimate wide enough for SSB tuning errors, and a new air interface (next
section). The engine and the command-line tools send and receive through it,
so the GUI, `gw_modem`, `gw_encode`, and `gw_decode` all put the same signal on
the air.

The front end for several carriers is in the library too: a channelizer per
carrier, a routing layer for real and I/Q channels with pass-through, and
level calibration against the stereo pilot. The engine runs its carriers
through the channelizers whenever two carriers share a device or a carrier's
OFDM rate differs from the device rate, and routes them to device channels
when the configuration gives channel counts, and sets their level by
injection when a pilot or a calibration tone gives it a reference.

### Engine, window, and tools

- **Two FM channels up to the FCC's limit.** "SCA FCC limit" fills 61 to 99 kHz
  above stereo and RDS (24 kb/s in QPSK 1/2, 272 kb/s in 4096-QAM 9/10), and "Mono
  station" fills 20 to 99 kHz for a station that turns off its stereo and RDS (50
  and 567 kb/s). Both need a device at 384 kHz, and each has a stereo preset.
- **The FCC overlay shows the real rule.** It drew a mask of -25 and -35 dB around
  the signal, which 47 CFR 73.319 does not contain. It now shades what lies
  outside the band the rule leaves to subcarriers: 53 to 99 kHz beside a stereo
  program and 20 to 99 kHz beside a mono one.
- **The receiver takes about a quarter less of the processor** in the fastest
  modes, over a third less on a processor without AVX2, and decodes the same bits
  as before: four parity checks at a time, flat tables for the soft bits, a table
  for the outer code, and a transform four values wide. All of it works on any
  x86-64 or 64-bit ARM processor. The AVX2 version of the error correction was
  slower than the new loop and is gone.
- **Figures and keys in the window's texts are current:** the net rates of HD
  Audio and Emergency in the help, and the preset keys in the TX button's tip.
- **A WAV file that states a rate above 1 MHz is refused** with a notice. A
  damaged header held the engine up for half a minute at the start.
- **The audio queue follows another choice of preambles made on the air.** Its
  bound stayed that of the old choice, up to 111 ms of audio off.
- **The station heard goes with its receiver.** Its name and streams stayed on
  the screen after Stop, after a refused link, and after carrier 2 was turned
  off.
- **The TX button counts both carriers.** It read "TX ON, NOT SENT" while
  carrier 2 alone was on the air. Its tip names a carrier that sends nothing.
- **A station or stream name typed on the air interrupts nothing.** It goes out
  with the next message. Typing it restarted the link, and the audio device with
  it.
- **The meters rest after Stop or a lost radio device.** The level meters, the
  clip lamp, and the level alarms no longer keep the last reading.
- **The status line shows a mode's repeats:** "BPSK 1/2 x4" sends every cell
  four times.
- **The tools take `--pilot-spacing`** (`gw_encode`, `gw_decode`, and
  `gw_modem`; 2 to 32, default 8, the same at both ends).
- **A mono stream of a source in opposite phase is told of.** Left and right
  would cancel to silence; after 3 s of it a notice says so. A microphone is
  opened with two channels where it has them, also for mono streams.
- **A refused carrier 2 no longer takes carrier 1 down.** Two carriers receive
  with no stream assigned. When sending, a carrier without a stream, or carrier 2
  on an input device that carrier 1 uses, sends nothing and says why. The
  net rate on screen is then carrier 1's own. A preset that would leave carrier 2
  refused is still not loaded.
- **A stereo preset no longer leaves the stream in Stereo:** a preset without
  stereo that is loaded after it sets the stream to one channel. A stream set to
  Stereo by hand stays in stereo, and a preset saved with it brings it back.
- **A settings file loads the defaults for what it leaves out,** also for the
  streams, alarms, link budget, presets, transmit gain, station name, and the
  streams the listener has turned off.
- **A station that was covered by a stronger one comes back.** In a few of a
  hundred cases the receiver kept its lock and never decoded again.
- **A station that has been too weak is heard as soon as it comes up.** The
  search could rest for up to 75 s after its failed attempts.
- **`gw_decode` and `gw_modem` keep the stereo of every stream.** On a stream
  other than stream 0 they lost 3 % of the Sides.

### Stereo

- **A stereo stream is left and right from the source to the monitor.** A
  capture device opens with two channels, a WAV source keeps left and right,
  the test tone differs between them, and the monitor and the stream recording
  keep both.
- **Ordinary modes carry stereo.** Music goes as Opus stereo from 24 kb/s (28
  with 10 ms packets). Voice goes as a Mid and a Side packet from 16 kb/s,
  because Opus stereo with in-band FEC keeps two people who talk at once only 1
  to 3 dB apart up to 48 kb/s, and the pair 27 to 30 dB. Below
  these rates a stream is sent as mono, and the Streams panel says so.
- **Twelve two-layer modes** put Mid on a strong QPSK layer and Side on a weak
  one, with code rates of 1/4 to 3/4 and a ratio of 1 or 2 between the layers.
  No other constellations are offered on two layers. A listener with a weak
  signal keeps the whole program in mono, with a width made from the Mid, and a
  listener with a stronger signal hears the true stereo. The change is a
  crossfade, without a gap. At ratio 2 the second layer costs a mono listener
  0.8 to 2.0 dB. Voice in stereo needs 7.7 kb/s in each layer, so a 2.3 kHz
  SSB channel cannot carry stereo this way.
- **The receiver shows what it hears:** Mono, Stereo, Part stereo, or Mono
  (width synthesized), and says when the signal is too weak for stereo.
- **A mode change is announced to listeners** on the screen only, with the time
  left, and takes effect after one to two superframes (14 to 28 s on the
  default plan). One taken back before listeners were told of it never goes on
  the air.
- **Controls.** The **Stereo…** button beside the Modulation box opens the
  two-layer settings. `gw_encode` and `gw_modem` take `--stereo`, `--layers`,
  `--alpha`, `--mid-bps`, and `--side-bps`, `gw_decode` takes `--side`, and a
  configuration file holds the layers in the carrier's entry.
- **A station says what it sends.** A service descriptor on stream 7 names the
  station and lists its streams: number, mono, stereo, or Mid and Side, voice or
  music, packet length, and a name of up to 31 bytes. It goes out at the start of
  a transmission, on a change, and about once a second, less often where that
  would take more than 1 % of the payload (every 20 to 50 s on Robust and
  Emergency). The bit rate of the streams is planned around it. The receive panel
  shows it and has a check box for each stream; one that is turned off stays off
  and is kept in the configuration file (`listen_off`). The station's name
  (`station_name`) and the streams' names are entered in the stream panel. No
  setting of the listener changes by what arrives.
- **`gw_encode` takes `--station` and `--stream-name`**, and `gw_decode` prints
  what the file says of itself. `gw_decode` takes `--stream`; without it, where
  the station announces no stream 0, the first stream it announces and sends is
  decoded. `gw_modem` takes all three options and prints the station likewise.
- **Three stereo presets.** **Stereo Voice** (13.8 + 13.8 kb/s, 16 kHz on a
  48 kHz card), **Stereo Music** (35.5 + 35.5 kb/s, 40 kHz on a 96 kHz card), and
  **Stereo FM Super-Wide** (30.8 + 30.8 kb/s, 61 to 95.5 kHz on a 192 kHz card)
  also set the stream to Stereo. The **Custom** slot stays where it was, and
  Ctrl+9 and Ctrl+0 load the first two of them.
- **Measured** through two engines in software: voice at 11.6 + 11.6 kb/s on
  the default channel keeps 27 to 30 dB between left and right, and music at
  32.4 + 32.4 kb/s in a 40 kHz channel keeps 42 dB.

### Stream air interface

- **The eight channels of the transmit panel work.** Each now sets the whole
  carrier (rate, FFT size, prefix, pilots, center, and width), changes the
  mode only when the one in use cannot carry a voice stream there, and is
  refused with the needed device rate when the device cannot do it.
- **After the signal goes,** Sync Lost stays lit until reception is back or you
  press Mute, BER High goes out, and the FER reading shows a dash.
- **The window says what a keyed transmitter is doing.** With the engine
  stopped or the configuration refused, the button reads "TX ON · NOT SENT"
  and gives the reason.
- **The alarm log shows the time of day** of each event.
- **A recording that cannot start says why.**
- **Saving and loading a configuration no longer holds up the transmitter.**

The broadcast carrier has a new air interface. Nothing made by an earlier
build, whether a transmission, a capture, or a `.raw` file, decodes with this
one.

- **The documents and the help describe what the program does.** Features that
  cannot be turned on are no longer listed as working, the FM SCA guide gives a
  layout that runs (center 78,500 Hz, bandwidth 34,300 Hz, 192 kHz, FFT 1024),
  and the help states configuration file versions 2 to 5.
- **Keep-outs far from the carrier are now kept out.** The receive filter also
  meets the floor of a keep-out that lies beyond the mixing image or the alias
  edge, or the plan is refused and says by how many dB it misses.
- **No header in the frames.** The mode, the frame counter, and the check of
  the plan travel as signs on the pilots, which the receiver removes once it
  knows them, so every data cell carries payload.
- **Codewords run across frames.** The data cells of all frames form one
  stream, cut into codewords from fixed restart points in a superframe of 64
  frames. The robust modes pass a convolutional interleaver and the dense
  modes a block interleaver, so a short fade or a burst of noise is spread
  over many codewords.
- **One preamble per superframe.** A transmission starts with a preamble and
  then sends one before frame 0 of each superframe of 64 frames, 0.2 to 1.5 %
  of the air time, where one about every second takes 3 to 15 %. `gw_encode`
  and `gw_modem` take `--preambles beacon|cadence|none` for one per superframe,
  one about a second, or no more after the first. The window has the same
  choice in the TX panel, a saved configuration keeps it as `"preambles"` per
  carrier, and it can be changed on the air without losing a packet. The net
  rate shown follows it. The receiver needs no setting. A preamble is padded, so its start does not run into the symbol
  before it.
- **The frame counter follows the clock.** A transmitter that restarts comes
  back on the counter it would have had, and a listener keeps its place.
- **Tuning in is a state of its own.** The receiver reads the mode and the
  counter from the pilots, confirms them, and shows "Acquiring..." meanwhile.
  The frames that pass while it does so are kept and decoded afterward, so the
  packets in them are not lost. The receive gain is held from the moment a
  preamble is found.
- **A listener does not have to wait for a preamble.** The receiver also finds
  a signal by the repeated start of every symbol, reads the mode and the counter
  from the pilots at whatever point it came in, and locks as soon as the first
  data decodes. The same search runs while a lock decodes nothing, so another
  station on the frequency, or the same one started anew, is found without
  waiting for the old lock to end. A steady tone or a narrow interferer in the
  band no longer keeps a receiver from tuning in. `--no-pilot-search` in
  `gw_decode` and `gw_modem` goes back to preambles alone.
- **A lock lasts through a weak spell and a mode change.** When nothing
  decodes, the receiver keeps its place and reads the mode and the counter
  again from the samples it holds, first soon and then at most 10 s apart. If
  either is new it goes on from there, without tuning in again. The clock
  correction rests while the pilots do not read as that mode and counter.
- **The channel is followed between preambles.** The estimate used to come from
  the last preamble and age until the next one. The receiver now reads the
  paths, their delays, the carrier offset, the clock's drift, and the noise from
  the pilots of the frames themselves.
- **Lost samples are mended in place.** A sound card or a USB link that drops or
  repeats samples used to cost everything up to the next preamble. So did a
  computer too busy to fetch the sound in time, even when only a few
  milliseconds of it were gone. The receiver
  now finds from the pilots where the samples went missing and how many, and
  decodes on from there. A step it cannot tell from a fade is left alone, and
  the next preamble decides.
- **Noise is judged carrier by carrier.** Hum, an interferer, or a filter's edge
  that spoils some carriers no longer lowers the confidence in the others.
- **A crash of noise spoils only what lies under it.** The receiver now tells
  from the data which symbols of a frame were hit and how hard, and the decoder
  takes those cells for the guesses they are. Bursts as strong as the signal or
  6 dB stronger, up to a third of a frame long and about one in every three
  frames, cost 2.1 % of the codewords in QPSK 2/3 where they cost 5.4 %, and
  7.3 % in 64-QAM 3/4 where they cost 13.6 %.
- **A mode change can be told ahead.** A transmitter built on the library can
  announce the new mode and the superframe it starts in, and the receiver
  changes over with no packet lost. Off by default; the application does not
  use it yet, and there a listener finds a new mode by itself within seconds.
- **The status line says what a listener can do.** It reads "Searching...",
  "Signal found, acquiring...", the mode as constellation and code rate, or
  "Signal found, too weak", in the status bar, the RX panel, and for carrier 2
  in the Info panel. SNR, EVM, MER, and the offsets show a dash without a lock,
  also after a stop or a lost device, and no alarm is raised on a figure that
  is not there. The receiver's own estimator resets and stall drops are said as
  notices, as rejected input samples are.
- **Dropouts and noise bursts are recognized.** A detector marks the symbols a
  burst or a hole has hit, and the decoder gives them little or no weight. A
  short dropout on a preamble costs no more than one between preambles.
- **The clock correction (AFC) no longer dulls the band's edges.** Its
  resampler kept the level of the outer carriers only on whole samples, and
  the dense modes lost up to a fifth of their codewords with it on.
- **A receiver keeps up on slower computers.** The search for a signal with
  long preambles and the codeword decoder take a fraction of the time they
  took, with the same results.
- **The format fixes the frame length.** Plan files are version 5. Files of
  versions 2 to 4 still load.
- **The command-line tools use it too.** A `.raw` file decodes from its first
  preamble to its last whole codeword. A file made with another set of declared
  modes decodes when both sets give the same preamble length. `gw_decode`
  passes the outer carriers flat, exits 0 with a note when a file goes on after
  its signal has ended, and still exits 5 when there is a gap in the audio.
- **Names with any letters work on Windows.** The programs run with the UTF-8
  code page, so a user folder or a file named in any script opens, saves, and
  prints correctly. This needs Windows 10 version 1903 or later.
- **A stereo stream decodes to a stereo WAV.** `gw_decode` wrote mono whatever
  was sent. It now says how many channels it wrote, and `gw_encode` warns when
  the bit rate is too low to send a stereo input in stereo.
- **The tools say what is wrong with a file.** `gw_encode` warns about a cut-off
  WAV, refuses to write over its input, and lists its exit codes in `--help`.
  WAV files and I/Q recordings over 2 GB are read, where they were called too
  short or refused.
- **Carriers need eight pilots.** A plan with fewer is refused with a sentence.
  The tools do not run FFT 64: the default pilot spacing gives it only six,
  and with eight or more the frame is longer than the pilot word covers.
- **Replay IQ from WAV runs at the file's own speed**, and a long file no
  longer stops the engine while it loads.
- **Recordings survive.** A stream recording states its length while it runs
  and when the program closes, and ends with a sentence on a full disk or at
  4 GB. An IQ recording ends with a sentence when the sample rate changes, and
  a file at another rate than the receiver's is not replayed.
- **No holes after hours of listening.** The sound card's clock and the
  transmitter's differ a little, and the buffer between them ran dry or filled
  up in time. The sound is now played up to 0.05 % slower or faster to keep it.
- **A setting changed while the engine starts is applied.**
- **An input device that delivers nothing is reported** after 1 s, and the
  last mode and SNR are not left on show.

### Device rates, preamble, and carrier planning

Plans, captures, and configuration files written before this group of changes
are not compatible where noted.

- **Windows devices open in exclusive mode at the driver's own rates.** The
  audio layer asks the driver which rates and sample formats it accepts
  (`IAudioClient::IsFormatSupported`) and opens an event-driven exclusive
  stream at the chosen rate, so a device offers every rate it supports and not
  only the one set in Windows Sound. Automatic picks the highest rate both
  directions support. A pair with no common exclusive rate falls back to
  shared mode with a notice; a rate picked by hand opens in exclusive mode only
  and is refused with a sentence if the device cannot run it. Exclusive mode
  silences other programs on that device while the modem runs. A monitor or
  microphone on an endpoint the radio holds is closed with a notice.
  `gw_modem` lists each device's exclusive rates and its shared-mode format.
- **Any OFDM rate converts to any device rate.** The channelizer gained an
  exact-ratio converter (windowed sinc, 80 dB stopband) for ratios the integer
  stages do not reach, so 44100 Hz against a 48000 Hz device now runs.
- **The preamble length follows the carrier.** A preamble carries K long
  symbols, from 2 to 16. K is the larger of what the carrier's most robust
  mode needs and what its data-carrier count needs to be acquired at all; a
  carrier 16 symbols cannot cover is refused. Acquisition and the periodic
  preamble check use one statistic with thresholds set from a stated
  false-alarm rate, replacing the thresholds by FFT size. On a plan that is
  not narrow, two long symbols can be acquired from 21 data carriers, and at
  QPSK 1/2 a carrier with 24 or more keeps K = 2. The count comes from the
  modes the carrier declares (the configured mode, the VCM slots, and the
  whole adaptive ladder), not from the mode being sent, so two ends with the
  same plan build the same preamble.
- **A plan can pin its preamble length.** `"frame_profile": {"long_syms": 6}`
  in a carrier entry, 2 to 16, or 0 for automatic; both ends must carry the
  same value. A pin below the K that automatic would pick for the plan's
  declared modes is refused at load and at start with a sentence naming the
  field, the value, and the limit; it is never raised. The TX panel has a
  field for carrier 1's pin, "Pre".
- **The receiver reports a far end with another preamble length.** It counts
  the long preamble symbols the far end sends. When the count differs from its
  own, the engine says so once per change, again after 60 s if it persists,
  naming both counts and what to change. The count takes at least 10 of the
  far end's preambles (4 for a far end of 16).
- **The receiver refuses what it cannot decode.** A preamble whose measured
  offset is past the correction limit is refused instead of locked on. The
  timing estimate no longer jumps by a pilot-grid alias period at low signal
  level, and a window found displaced at a periodic preamble is moved back
  instead of dropping the lock. A cyclic prefix longer than half the FFT is
  refused. The periodic check at FFT 8192 takes 8 ms where a direct search
  took 1.3 s.
- **I/Q routes track DC instead of blocking it.** A seeded second-order
  tracker with its cutoff at one eighth of the distance to the nearest used
  subcarrier replaces the fixed blocker and its start refusal on I/Q routes.
  The DC blocker setting applies to real routes only.
- **Several carriers may share an I/Q pair, each centered on its own band.**
  A one-sided I/Q carrier is planned around its own band and decimated like
  any other; a band that contains 0 Hz is decimated too. The refusal for
  sharing a pair is gone; the neighbor rule decides. Numerology (FFT size,
  OFDM rate, center) of I/Q plans differs from earlier builds, and captures
  made with the old numerology do not decode.
- **Neighbor gaps follow the mode.** The rejection a carrier needs from its
  neighbor, its keep-outs, and 0 Hz is its highest mode's required SNR plus
  16.3 dB plus the interferer's level, measured by decoding at the planned
  minimum gap for QPSK 1/2, 1024-QAM 8/9, and 4096-QAM 9/10. An adaptive
  carrier whose top modes cannot be met has its ladder capped with a notice;
  a fixed or VCM carrier is refused with the planner's sentence. Some carrier
  pairs that were accepted now need a wider gap (the FFT 512 pair in the
  tests: 4143.75 Hz, was 3862.5 Hz).
- **Configuration and engine judge a plan the same way.** Load, save, and
  start give the same verdict and sentence. A saved plan records the
  numerology it was derived with and loads with a notice when that has
  changed. An unplanned carrier's OFDM rate is kept if the converter reaches
  it and refused if not, at load and at save; it used to save as written and
  load as 48000 Hz.

### OFDM physical layer

- **A strong signal beside the band no longer leaks into it.** The receiver cut
  each symbol out with hard ends, and RDS at 57 kHz held a channel at 61 kHz to an
  SNR of 31 dB: 1024-QAM and 4096-QAM did not decode beside a station's own
  signals. Beside such a neighbor the cut now gets a soft edge in the last quarter
  of the cyclic prefix, which leaves about 60 dB. The receiver compares both cuts
  on the preamble and then on the pilots, and changes from the hard one only when
  the soft one is clearly better, which it is not under a long echo.
- **Carrier allocation is a list of contiguous runs.** Pilots sit on the first
  and last carrier of every run and every `pilot_spacing`-th carrier in
  between, so no carrier is ever extrapolated past a band edge and nothing is
  interpolated across a gap. `pilot_spacing` below 2 is refused (it left no
  data carriers); configurations are clamped to 2..64.
- **FFT-window position no longer matters.** The channel estimator measures
  the window's own delay, divides the resulting phase ramp out before
  interpolating and puts it back after, per run. A window anywhere in the
  cyclic prefix now equalizes to float precision (about −135 dB EVM in
  complex loopback, previously up to +29 dB at 16 samples early).
  Acquisition searches the delay on the full-band preamble estimate, which is
  unambiguous over the whole FFT, so a window opened at the CP's first sample
  is found too (it used to alias onto delay 0 at FFT 1024: +36 dB EVM).
- **MMSE/Wiener channel estimation rewritten**: complex correlation, a
  distortionless solve, neighbor windows chosen inside the carrier's own run.
  With it enabled (the default in the GUI and the command-line tools;
  `--no-mmse` turns it off) its weights are built from the echoes and the noise
  each preamble shows.
- **Strong and late echoes no longer break the link.** The receiver measures
  the arrival time and strength of every path from each preamble, builds the
  channel estimate from them, keeps the FFT window centered on the group of
  paths in place of the strongest one, and shortens its averaging when the
  channel moves. Two equally strong paths half a cyclic prefix apart that fade
  independently at 0.5 Hz used to lose 42 to 59 % of the 16-QAM codewords at any
  signal level; they now lose none at 24 dB over the
  mode's limit and under 1 % at 12 dB. An echo at nine tenths of the prefix lost
  64 to 69 % and now loses none. Over 209 channels no case got worse by more
  than 1 codeword in 1000. The transmitted signal is unchanged.
- **The reported SNR is honest on the Wiener path.** With the Wiener
  estimator active, every data symbol used to replace the preamble's SNR and
  noise variance with the filter's pilot-residual figure, which is built
  partly from each pilot's own value and read 4–4.5 dB high (per-sample SNR
  12 dB, FFT 256: 16.4 dB reported against 12.2 dB measured), so every LLR
  scaled by `noiseVariance()` was over-confident. Both paths now report the
  preamble's estimate, which tracks the measured payload EVM within about
  1 dB from 3 to 30 dB; the filter's own in-burst noise estimate (now from
  symbol-to-symbol pilot differences, pilot-boost corrected) only tunes its
  prior.
- **Speech over SSB survives the radio's filter.** The ripple of a voice filter
  is a pair of echoes about 25 dB down. Pilots 8 carriers apart hardly tell
  such an echo from its image 32 samples away, and with the image taken the
  channel between the pilots was wrong by enough to lose 64-QAM 9/10. The
  receiver now holds each echo against its images by the power on the data
  carriers, and what its estimate still misses on a carrier is read from the
  data cells and taken out for the decoder. In 168 simulated recordings
  within 20 Hz of tuning the loss fell from 5.5 % of the codewords to 0.24 %,
  and in 48 recordings 37 Hz off from 70 % to 0.1 %. Nothing changes on the
  air.
- **Pilot interpolation follows echoes.** The local (non-Wiener) path
  chooses at every preamble between a linear chord
  and cubic interpolation, by which one reconstructs that preamble's own
  full-band estimate better. An echo 6 dB down 4 samples late now equalizes
  to −42.7 dB EVM instead of −26.5 dB (FFT 256, noiseless); a flat channel in
  noise keeps the chord's result.
- **Preamble SNR and noise estimates are unbiased.** The receive AGC's gain
  step between the two long training symbols is fitted out (a 0.5 dB step
  alone used to cap the estimate near 28 dB); the averaging bias at low SNR is
  removed; noise is normalized by the carriers that actually contribute; a
  per-carrier noise variance now weights the LLRs. A noiseless loopback reads
  as a 140 dB ceiling instead of 0 dB.
- **The Wiener estimator holds up at negative SNR.** Below an estimated SNR
  of 8 dB it removes and restores the delay ramp with a smoothed delay that
  follows a clock drift, where it used to blend pilots taken with a delay
  estimate that jittered from symbol to symbol. Through the whole receiver,
  BPSK 1/2 sent four times now loses 1 % of its codewords at −6.30 dB Es/N0
  (was −3.35 dB) and BPSK on the rate-1/4 code at −4.37 dB (was −1.24 dB).
  No higher mode got worse: QPSK 1/2 moved from 2.15 to 1.72 dB, 64-QAM 2/3
  from 14.88 to 14.54 dB, and 1024-QAM 2/3 from 24.58 to 24.51 dB. A window
  shift now moves the estimator's delay with it.
- **The short training block is sent at the data symbols' mean power.** With
  `normalize_level` off it went out 3.2 dB low on a guard-based plan and
  2.9 dB low on a notched one; the comb amplitude now comes from the plan's
  own carrier counts (`shortCombAmplitude`). At QPSK 1/2's 1 % point on the
  SSB plan the detector's plateau rose from 0.22 to 0.37. The block's peak
  stays under the data symbols' 1e-4 amplitude on guard-based plans and
  0.9 dB over it on the notched plan measured. With `normalize_level` on
  nothing changes.
- **The per-carrier noise variance is shrunk toward the scalar estimate**
  by as much as the carriers agree with each other. White noise costs about
  0.3 dB less at the most robust modes, and a band with a real noise step
  (10 dB across part of the band) keeps its per-carrier weights.
- **Timing and clock.** A pilot-slope fine-timing loop parks the window at the
  CP center; the pilot tracker's memory follows every window move; the phase
  tracker runs closed-loop; the displayed clock offset is a true sample-rate
  offset in ppm. The CP-correlation timing gate (an API the engine does not
  use) compares equal-length windows, so an aligned window reads zero instead
  of half a sample off, averages over every symbol it is given, and never
  asks for more than one sample of correction per call.
- **AFC clock tracking settles the same way at every FFT size.** The
  sample-rate loop's gains are per OFDM symbol and critically damped, so at
  ±150 ppm it settles within 10 % in 240–440 symbols at FFT 64, 256 and 1024
  and every codeword length (it varied from about 110 to 730 symbols with
  the FFT size). With AFC on, the fine-timing slips act only beyond a quarter
  of the CP: running both loops on the same error made the rate take
  1,500–2,700 symbols to settle, and with long codewords it never did. The
  displayed clock offset with AFC on is the loop's rate estimate, without
  the proportional term's jitter.
- **Periodic preambles keep what the loops learned.** A preamble inside a
  lock that was never lost re-measures the channel, noise and window delay
  but keeps the phase PLL's frequency, the measured clock rate and the
  fine-timing state; the clock readout no longer drops to 0 ppm at every
  preamble interval.
- **Synchronization.** A short-preamble detector (delay-and-correlate, bounded
  correlation coefficient) triggers acquisition; the CP-correlation coarse
  search covers the whole symbol period. The integer-CFO estimate (off by
  default) remains a diagnostic that is never applied: with this preamble a
  whole-bin carrier offset cannot be told from a timing offset, and applying
  it took a CFO-free link to +11 dB EVM.
- The CFO readout shows the offset actually being corrected (the preamble
  derotation plus the PLL residual); it read 0 Hz unless AFC was on.
- **Timing tracking cannot lock onto a pilot-grid alias.** The window-delay
  search used while tracking stays inside one alias period of the pilot grid
  and no longer thins the pilot set on wide allocations. A delay with a
  fractional part, which any two sound cards produce and a clock offset
  sweeps through continuously, used to send the estimate a whole grid period
  off (FFT 512 / 48 kHz with default guards, half a sample: +8.4 dB EVM on
  a noiseless channel; FFT 1024 / 40 kHz: +20.1 dB). The same cases now
  measure −65 dB and −95 dB.
- **Small carrier offsets are corrected.** An offset under 0.8 % of the
  subcarrier spacing used to be dropped, and with the Wiener estimator on
  and AFC off it became a fixed rotation of every carrier (1.0 Hz at FFT 256:
  8.5° and −17.0 dB EVM while the SNR read 31.5 dB). Whether a measured
  offset is real is now judged against the noise of the preamble measurement
  itself, and the Wiener estimator's smoothing follows a common phase step.
  The same case measures −132 dB.
- **Every codeword bit is transmitted.** A codeword whose length is not a
  multiple of the bits per constellation symbol lost its last bits (16-QAM at
  n = 2250/2430, 256-QAM at n = 2250/2430/2700); the last symbol is now
  zero-padded. At 256-QAM 8/9 and 9/10 the decoder did not converge even on a
  perfect channel before this.
- **CP windowing is overlap-add.** The taper now lives entirely in the first W
  prefix samples, cross-fading with the previous symbol's cyclic postfix, so
  the FFT window sees an exactly cyclic symbol (no inter-carrier interference)
  and symbol boundaries no longer dip to zero. Far from the band it works as a
  window should (FFT 1024 / 9.6 kHz, 3–6 kHz beyond the edge: −34 dB
  rectangular, −72 dB at a 25 % taper). Tapers of two samples or less are
  treated as off.
- **A band plan in Hz** (`band_plan.hpp`). A carrier is described by its
  frequency segments, subcarrier spacing, and cyclic-prefix duration, and
  `derivePlan` works out the OFDM rate, FFT size, cyclic-prefix samples, and
  run list for a given device rate. A 7.5 kHz slot centered on 67 kHz at a
  192 kHz device comes out as a 12 kHz OFDM rate, FFT 128, and 79 carriers at
  93.75 Hz (67 data, 12 pilots). A plan that cannot work is refused with a
  sentence saying what to change, and nothing is widened to make it fit: a
  run under 3 carriers, fewer than 24 data carriers, a segment or acquisition
  range that folds below 0 Hz or above half the device rate, a mixing image
  closer than 2 subcarrier spacings, a realized spacing more than a factor of
  2 from the request, a pilot boost outside 0 to 12 dB, and a layout of many
  short runs whose predicted timing jitter passes 1.0 sample at 10 dB.
  `validateCarriers` refuses carriers that overlap or that mix device rates
  or routes.
- **Allocations can be explicit run lists.** `OFDMParams::explicit_runs` and
  `cp_samples` take a plan's runs and prefix directly; a malformed list
  (empty, out of range, out of order, overlapping, or touching runs) throws.
  With the list empty the guard arithmetic fills it as before and the long
  preamble is bit-identical to the previous one. The allocation and both
  preamble sections read the same run list.
- **New short training block.** Its comb sits on the active carriers whose
  index is a multiple of 4, so the block is exactly periodic in a quarter of
  the FFT and puts nothing into notches or guards. The signs along the comb
  form a known sequence. The detector's metric is within 0.01 of the old
  block's from 100 dB down to 0 dB and its threshold is unchanged. The block
  differs on air from the previous one for every configuration.
- **Wide carrier-offset estimate** (`OFDMSynchronizer::estimateWideCFO`). The
  short block now gives the carrier offset over ±24 subcarriers, the range an
  SSB tuning error needs. Across that range at 20, 10, and 5 dB on three
  plans, with DC up to the block's own level and echoes out to the cyclic
  prefix, no wrong offset was accepted. Acquisition does not call it yet.
- **Optional fixed transmit level.** With `OFDMParams::normalize_level` the
  short block, the long preamble, and the data symbols all leave the
  modulator at −20 dBFS RMS for any allocation (within 0.01 dB on four
  allocations). It is off by default, so existing levels are unchanged.
- **Timing on notched allocations.** The window-delay search matches adjacent
  runs coherently and combines widely separated groups of runs by power. Two
  runs 288 bins apart at FFT 512 used to put the window one or two samples
  off at a fractional delay (−4.7 dB EVM at half a sample, noiseless, with
  the Wiener estimator); the same case now stays below −70 dB. On the
  default allocation the window jitter at 10 dB fell from 0.038 to 0.017
  sample rms.
- FFTW plans are built once per size and shared; the modulator's preamble
  reuses its own FFT engine.

### Real-IF front end

- **Converter filters sized per allocation.** The TX and RX lowpass filters
  have their passband flat to the outermost carrier and are sized from the
  mixing image and a share of the cyclic prefix, instead of a 129-tap filter
  with its cutoff on the band edge. Every configuration from FFT 64 to 1024
  and 2.4 to 19.2 kHz now reaches −29 dB EVM or better on a clean real-IF
  loop (narrow bands were at −13 to +1 dB). `lpf_taps` / `tx_lpf_taps`:
  0 = automatic, 1 = no filter, N = forced length. The plan is reported to
  the engine and shown in the Info panel.
- **AGC is level control**: gain constant across symbol-sized blocks, at most
  0.5 dB per step, seeded from the first non-silent block, and locked by the
  engine once a frame is acquired. The seed is taken when the loop is first
  free to move, so a receiver that starts with the squelch shut (which holds
  the AGC) reaches its gain as soon as the squelch opens. It used to walk
  there at 0.5 dB per block, about 8 dB in the first 0.1 s of a signal that
  needed 31 dB.
- **Squelch reads the pre-AGC input** (its thresholds are true dBFS again) and
  holds the AGC while the gate is shut.
- **Rate adaptation moved to complex baseband**; each mixer runs at its own
  direction's rate, so capture/playback rates that differ from the OFDM rate
  put the carrier where it belongs.
- Polyphase resampler, decimator and interpolator redesigned (correct
  transition bands, unity gain, measured stopband; 44.1 ↔ 48 kHz now
  88–110 dB SDR depending on direction and test signal, from about 5 dB).
  CIC registers use defined modular arithmetic. IQ-imbalance estimation is
  level-independent.
- Spectrum analyzer calibrated to 0 dBFS full scale, with an fftshifted axis
  for complex input and a real noise-floor estimate.
- **Audio devices are found by identity, not by position.** A device chosen
  in the device dialog or a stream's input picker carries its backend id and
  name to the engine, which opens it from its own enumeration by that
  identity (a name several devices share is settled by the chosen position,
  or refused). A device unplugged since it was chosen is reported and the
  engine stays in loopback, instead of opening whichever soundcard now holds
  its index. Stream input devices are saved by name in the configuration
  file (`input_device_name`, up to miniaudio's full 255-byte name length).
  Capture overruns and playback underruns are counted; the counters are
  zeroed before a device starts and an overrun event is published only after
  its lost samples are counted.
- WAV I/O: IQ files parse the RIFF chunk list properly (extensible format,
  fact chunks, over-declared sizes), and every write is checked. An IQ
  recording that hits a write error (disk full) keeps the audio captured up to
  that point readable: the header is still patched, and nothing is appended
  after the failure. Recordings past 4 GiB clamp the header to the largest
  size a RIFF header can state instead of wrapping it.
- The loopback AWGN helper noises each sample exactly once.
- **Burst start.** A transmit key-up sends a short lead-in of the burst's own
  training periods and ramps only that, so no preamble or frame sample is
  attenuated; key-off sends a lead-out. `enable_tx_lead_in` set to false
  gives the old ramp over the first samples of the buffer. With the receive
  squelch armed, the audio passes through a fixed delay line so the samples
  that opened the gate are kept, the AGC is seeded from the first samples of
  each burst, and its gain is held until the receiver locks, the gate
  closes, or two seconds pass. At 64-QAM 2/3, 3 dB above its 1 % point, the
  first frame after key-up decodes in 60 of 60 bursts; with the AGC running
  free it decoded in 35 of 60, because the gain was still moving during the
  preamble. The seed needs a burst at least 10 dB over the idle floor.
- The squelch no longer locks the AGC for good when `squelch.enabled` is
  false.

### Front end for several carriers (new)

- **Channelizer** (`channelizer.hpp`). One per carrier and direction: a
  mixer, a channel filter that decimates by a whole number up to 64 or
  converts by a ratio with both terms at most 160, a squelch with a delay
  line, an AGC with a burst seed and hold, wide and narrow receive filters
  of one length for acquisition with a carrier offset, and the transmit
  lead-in and lead-out. A rate pair outside those ratios is refused; nothing
  is approximated. Loopback through both directions decodes with no failed
  codeword at 48 kHz, at 192 kHz decimated by 16, at 48 kHz to 32 kHz, at
  44.1 kHz to 48 kHz, and at 19.2 kHz.
- **The filter plan refuses what does not fit.** The channel filters of both
  directions together get half the cyclic prefix. A keep-out or a neighbor
  carrier that the receive filter cannot remove by 30 dB inside that budget
  is refused when the band is planned, with the cyclic prefix or the
  distance to change. A mixing image may still lengthen the filter past the
  budget, with a note, as before. A keep-out in the notch between two
  segments of one carrier, on subcarriers the carrier does not use, is
  accepted: the plan notes that the channel filter does not remove it and
  the receiver relies on those subcarriers being unused.
- **Two carriers on one device need a measured gap.** `validateCarriers`
  asks both receive filters and names the gap that works for both, and
  whether the cyclic prefix or a carrier's own mixing image sets it. At FFT
  256 and 48 kHz undecimated the gap between occupied bands is 6,562.5 Hz
  with a cyclic prefix of 32 or 64 samples and 3,750 Hz with 128. At 192 kHz
  decimated by 16 it is 35, 21, and 10 subcarrier spacings at a cyclic
  prefix of 8, 32, and 64 samples. At those gaps a neighbor of equal power
  costs less than 0.2 dB at the 64-QAM 2/3 threshold. A composite with L+R
  and L−R 20 dB above the carrier moves the carrier's AGC by 0.001 dB and
  does not open its squelch.
- **Routing layer** (`routing.hpp`). Real and I/Q routes per carrier and
  direction, several carriers summed on one output channel, and pass-through
  of a capture channel to a playback channel with a whole-sample delay.
  Pass-through is a copy and is bit exact in float32, including negative
  zero and NaN payloads. A sum above full scale is reported and never
  limited. The I/Q receive path has a complex DC blocker and a balance
  correction that is frozen during frames. Channels are numbered from 0 in
  route strings: `real(0)`, `iq(0,1)`.
- **Multi-channel device I/O.** `HWAudioDevice::startDuplexChannels` carries
  whole interleaved frames with no mono average on capture and no
  duplication on playback, and refuses a device that cannot open the channel
  counts asked for instead of letting the audio system convert.
- **Calibration** (`calibration.hpp`). A pilot detector reads the 19 kHz
  pilot of the captured composite (within 0.041 dB on a synthetic composite
  at 192 and 384 kHz, 30 dB pilot SNR in 100 Hz, ten noise seeds). A carrier's level is set as an injection in
  percent from the pilot or from a calibration tone read on the station's
  monitor. A spectrum check refuses to key a carrier onto a segment whose
  mean level is more than 6 dB over the floor or that holds a line more than
  20 dB over it; those two thresholds are settings and have not been tried
  on a real composite. The floor is read from the guard and reference
  bands only (their 25th percentile), so a signal that fills just a
  carrier's own segment is refused: a band 10 dB up across one segment
  reads 10.6 dB over the floor. A plan that leaves fewer than 32 floor bins
  is refused as one the check cannot judge. A signal that fills a segment
  and its guards alike reads clear unless a reference band elsewhere is
  given; the engine gives one per carrier.
- **The wide receive filter has a floor too.** While a receiver searches
  its acquisition range its filter is wide; it must still remove 20 dB of
  a neighbor or keep-out, or the plan lengthens the filter or is refused.
  With a neighbor 10 dB stronger every burst still decodes down to 12.1 dB
  of rejection and fails near 10 dB.
- **Two I/Q carriers cannot share one I/Q pair.** The channel filter is
  centered on the tuned frequency, so each carrier's passband contains the
  other's band. `validateCarriers` says so when it is told the carriers'
  pairs; it used to name a gap that the filter planner then refused.
- **The neighbor gap counts the transmit image.** At an OFDM rate below
  the device rate a neighbor's transmit filter leaves an image in the
  receiver's band. Two carriers are accepted only where the receive
  rejection and that image together stay 28.2 dB under the signal. At
  192 kHz with decimation 16 and a short prefix, 35 spacings measured
  -25.6 dB and 36 spacings -29.1 dB; 36 is the minimum. The gap search no
  longer names a gap that would put the neighbor past half the device
  rate. Routing refusals number carriers from 1.

### FEC and outer code

- **LDPC payload capacity is floor(k/8) bytes** (`payloadBytes()`); the
  codeword, the outer code and the tools all use it. `infoBytes()` is only a buffer size.
- **The Reed–Solomon outer code belongs to the mode.** The mode table says
  which modes have it; the Engine menu has no switch for it, and a settings
  file that still carries `enable_rs_outer` loads with a note. A payload longer
  than one 255-byte codeword is split into byte-interleaved codewords, each
  with 16 parity bytes. A failed RS decode leaves the block exactly as
  received.
- **The net bit rate shown is the link's.** The Info panel, the link budget,
  and the preset list give the rate of the carrier as the engine builds it,
  preambles and codeword headers counted, or a dash with the reason for a
  carrier that cannot run.
- **Codewords are accepted on Reed–Solomon plus CRC**, never on the decoder's
  "converged" flag.
- **Layered min-sum BP is the default decoder.** ORBGRAND is opt-in and is
  refused, with the reason shown, wherever its query budget cannot cover the
  redundancy (at the Short block everything below 8/9, at the Normal block
  every rate); a hopeless search is
  abandoned after one syndrome check. BICM-ID's inner soft-output decoder
  falls back to BP when a frame fails.
- BICM-ID prior-aware demapping clamps its LLRs like the first pass.
- **Min-sum normalization is set per code rate.** A decoder built from a
  rate and block size starts at the factor measured for that code: 0.95 at
  rate 1/4, 0.90 at 1/3 and 2/5, 0.85 at 1/2 (Short block), and 0.75
  everywhere else as before. Eb/N0 at a frame error rate of 1e-2 improves by
  1.44 dB at rate 1/4, 1.13 dB at 1/3, 0.42 dB at 2/5, and 0.20 dB at 1/2,
  with nothing changed on the air. Decoder output at those rates changes for
  every caller. `setNormalization` refuses a factor that is not finite and
  positive.
- **New low-rate codes** (`LDPCConstruction::LowRate`, Short block): rate 1/4
  (n 2112, k 528), rate 1/3 (k 720, 2160 bits sent, 80 punctured), and rate
  2/5 (k 880, 2200 bits sent, 88 punctured), with k a whole number of bytes
  and no 4-cycles. At a frame error rate of 1e-2 they are 0.24 to 0.31 dB
  better than the existing codes at their tuned factors; the larger
  difference is lower down, where the existing 1/4 and 1/3 codes flatten
  near 3e-3 and the new ones do not. The existing matrices are unchanged.
- `LDPCDecoder` can be built from an explicit matrix and refuses a malformed
  one.

### Link layer (new)

`link_modes.hpp` holds the mode table and the packet format, and
`carrier_link.hpp` the carrier built on them. The engine and the command-line
tools share both.

- **The engine runs on `CarrierLink`.** A preamble goes out when the
  transmission starts, after every transmit discontinuity, and once per
  superframe. The 15-packets-per-frame
  limit and the per-tick frame caps are gone.
- **Settings the air interface cannot carry are refused, not replaced.** A
  modulation and code-rate pair with no mode in the table (QPSK 2/5, for
  one) gives one message and nothing is
  transmitted until the setting is changed; no restart is needed after that.
  ORBGRAND, BICM-ID, and decision-directed estimation are reported once as
  not available and decoding carries on with BP. An eighth stream is
  reported once as reserved and the other seven run. Pre-FEC BER is no
  longer measured.
- **The command-line tools use the same carrier.** A `gw_encode` file decodes
  in the library receiver and library output decodes in `gw_decode`, both
  directions tested. `gw_decode` exits 3 with one line when it finds no
  preamble, no frame, no accepted codeword, or no packet. The default audio bitrate follows the mode, and a
  `-b` the mode cannot carry is refused. `gw_modem` sends and receives
  through the same carrier, and places its test slip by frame count.
- **Configuration files are version 5**: `device`, and `carriers` holding one
  or two carriers, each with its numerology or a band plan. Files of versions
  2 to 4 still load. A carrier saved with a band plan is derived again on
  load, and a plan that is refused fails the load with its reason. The JSON
  reader refuses cut-off input, trailing text, duplicate keys, and a field of
  the wrong type, with the position or the field's name, and applies a file
  whole or not at all.
- **The application keeps its state between runs.** It is saved on exit and
  loaded at start. Transmit is never saved as on and is off after any load,
  so opening a configuration cannot key the transmitter. A session file that
  cannot be read is set aside and the application starts with defaults.
- **Edits in the TX panel are checked before they apply.** One that the modem
  cannot run goes back to the last valid value and says why. Dragging the
  center frequency or bandwidth in the spectrum display is checked the same
  way, and a refused drag leaves the tuning where it was.
- **Audio bitrates are planned on the link's average rate.** A packet that
  does not fit the end of one frame continues in the next, so the engine
  sizes each stream to the bytes the link carries per second. The default
  configuration (QPSK 1/2, 20 ms Opus frames) no longer reports that its
  stream does not fit.
- **The Info panel shows why a requested decoder is not in use.**
- **The engine runs a second carrier.** With carrier 2 enabled in the
  configuration, each carrier has its own converter and its own streams,
  the two real passbands are summed to the device with each carrier 6 dB
  below the single-carrier level, and each receiver takes its carrier out
  of the sum. A sum above full scale is reported and is not limited.
  Adaptive modulation, VCM, peak reduction, the spectrum trace, and IQ
  record and playback act on carrier 1; carrier 2 keeps its configured mode
  and the engine says so once. The Info panel shows carrier 2's state, link
  mode, streams, sync, SNR, FER, frame counts, level, and any restriction
  in force.
- **Two carriers start together or not at all.** Bands that overlap once
  each carrier's acquisition range is added, a mode the air interface does
  not have, a carrier with no stream, or one input device feeding both
  carriers is refused with one message, and neither carrier transmits until
  the setting is corrected.
- **A carrier's OFDM rate no longer has to be the device rate.** The engine
  puts such a carrier on a channelizer, which decimates by a whole number
  or converts by a ratio: a planned carrier decimated by 8 from 48 kHz, a
  32 kHz carrier on a 48 kHz device, and a 48 kHz carrier on 192 and
  384 kHz devices all run with no failed frame. A pair of rates the
  channelizer cannot convert exactly is refused with one message and
  nothing is transmitted. It used to run at the wrong rate.
- **Two carriers run on channelizers.** Each receiver's filter is planned
  against the other carrier, so a neighbor at the smallest gap the plan
  accepts (7,455 Hz at FFT 256, 48 kHz, cyclic prefix 1/4) leaks 64 dB or
  more below the carrier and moves its EVM by 0.2 dB or less at 30 dB SNR.
  Two carriers at FFT 512 with a cyclic prefix of 1/4 no longer lose their
  first frame after a start. Keying off and on five times with the squelch
  armed at 64-QAM 3/4 loses no frame while keyed on, and a frame decodes
  within 0.4 s of each key-on.
- **The engine routes carriers to device channels.** With the channel counts
  set in the configuration, each carrier is sent and received on its own
  real channel or I/Q pair, several carriers can share a playback channel,
  and a capture channel can be passed through to a playback channel with a
  delay. The device is then opened with exactly those channel counts and
  whole interleaved frames, and the source and tap files are interleaved
  the same way. Pass-through measured bit exact over 240,000 frames at a
  delay of 480 samples. A carrier added to a passed-through composite 20 dB
  above it decodes from the output with no failed frame and leaves the
  pilot untouched (123 dB down in the difference). Noise on another capture
  channel does not reach a carrier (EVM unchanged at −62.85 dB). An I/Q
  carrier locks on its pair and decodes nothing with I and Q exchanged. A
  sum above full scale is reported once and is not limited. The capture
  gain acts on the carriers only: pass-through and the channel peak and
  clip readouts see the capture before it. With the channel counts at 0
  the device is opened as before, one mixed channel. Pass-through needs a
  capture to pace it, so it passes nothing in software loopback without a
  source file, and the engine says so.
- **The pass-through does not depend on the carriers.** It runs whenever
  the routing is valid and a device or source file exists, also when a
  carrier is refused or keyed off. A carrier edit or an adaptive-modulation
  step rebuilds only the carriers: the device, the router, and the delay
  stay as they are, and the passed-through signal is bit exact across the
  rebuild. A change of device, rate, channel counts, routes, or
  pass-through entries still reopens the device, and the engine says which
  change it was and that the pass-through stops, before it does. On a real
  device each pass-through adds a fixed margin of 50 ms to its configured
  delay so that a late engine tick does not cut the signal; an underrun is
  made up so the delay stays constant, counted, and reported once. That
  margin has not yet been run on a device. The frames dropped or inserted
  to make up a gap shift the passed-through signal only; the carriers'
  samples stay where they are. A carrier edit is checked again against the
  rates the open device runs at, without reopening it, and a carrier the
  device's real rate cannot carry is refused while the pass-through keeps
  running.
- **Device recovery.** An automatic device rate that resolved to 0 is
  looked for again every few seconds, and the audio is built when the
  devices give a rate. A selected radio device that did not open is looked
  for again and the audio rebuilt, up to three times; that retry has not
  been run on a device. An OFDM rate above an automatically chosen device
  rate is refused with a sentence that names both rates. A device that
  does not open at its automatic rate is tried at the next lower rate the
  devices list, and a System Default device that the audio system moves to
  another card rebuilds the audio.
- **The automatic device rate works with System Default and with 44.1 kHz
  devices.** With System Default selected the rate lists came back empty,
  so the first hardware run with default settings transmitted nothing. The
  automatic rate is now always one the program supports: the highest
  supported rate both devices list, else the lowest supported rate at or
  above what they offer (48000 for 44100), with the audio system
  resampling and a notice that names both figures.
- **The TX panel shows and sets the device rate.** It showed the OFDM
  rate as the Rate, limited center and bandwidth to half the OFDM rate,
  and a bandwidth edit could move a carrier at 67 kHz below 24 kHz. An
  edit that moves another field now says so. The Rate list offers only
  rates the edit check accepts, and the spectrum axis follows the OFDM
  rate, the rate its data is at.
- **Save and load agree on the device rate.** A device rate the loader
  would change is refused at save, a file with Automatic on and such a
  rate is refused at load, and a version 4 file without a device section
  loads Automatic and 48000 Hz with a note instead of the session's
  values.
- **Two I/Q carriers on one receive pair are refused at Start and at
  load,** with the sentence that says they share the pair; the receive
  filter request of an I/Q carrier is centered on 0. Choosing a channel
  preset while the device rate is Automatic no longer writes the device
  rate; the preset still sets the OFDM rate, center, and bandwidth.
- **Carrier level by injection.** With a pass-through and the station's
  pilot injection in the configuration, the engine reads the 19 kHz pilot
  on the passed-through channel, ahead of the capture gain, and sets each
  carrier that has an injection in percent from it. A carrier's peak is
  measured on a copy of its own transmit chain, so the figure holds with
  and without peak reduction. On a synthetic composite a 10 % carrier
  peaks 0.08 dB from its target. A carrier with an injection and no
  reference yet is not keyed, and the engine says why. In direct mode the
  reference comes from a calibration tone at the carrier's center
  (`startCalibrationTone`, `stopCalibrationTone`) and the reading the
  station's monitor gives for it (`setMonitorInjection`); the tone is
  refused while the transmitter is keyed. The tone's reference is dropped,
  with a notice, when the playback device, the device rate, or the route
  it was measured on changes, and when the engine is stopped. A pilot
  measured on the chain replaces it, and a monitor reading is refused
  while a pilot reference exists. A carrier on another route than the one
  the reference was measured on is held, and the notice names both routes.
  The pilot reference is taken once the pilot has been present for a full
  averaging window: a pilot that appeared after silence used to give a
  reference 200 times too small. The carrier's peak is measured on a
  worker thread when the carriers are built, so no tick waits for it (it
  took 24 ms of one tick). Across a carrier edit or an adaptive-modulation
  step the last figure stays as the level until the new one arrives; it
  moved 0.10 dB across a step.
- **The spectrum is checked before key-up.** When a pass-through runs and
  the check is on, the engine listens for 2 s at each key-on with the
  carriers silent and the pass-through still playing. A segment that is
  occupied is not keyed and one message names it; a tone 30 dB over the
  floor inside the segment is refused, and the pass-through stays bit
  exact meanwhile. The engine adds a reference band of 32 subcarrier
  spacings beside each carrier, outside every carrier's segments and
  guards, so a signal that fills a segment and its guards is refused too
  (noise across both read 26.4 dB over the floor). The check and the pilot
  read the pass-through entry that carries carrier 1's channel. A carrier
  on another entry's channel, a band that cannot be built, or a plan with
  no free stretch for the reference refuses keying while the check is on,
  with one sentence.
- **A carrier offset inside the plan's acquisition range is acquired and
  handed to the converter.** The engine now passes the plan's range to the
  receiver (it did not, so only the fine estimator's range was searched).
  At lock it retunes the carrier's converter by the offset the receiver
  found and narrows the receive filter; at a lock loss it retunes back and
  widens. On a 2.4 kHz plan at a 16 kHz OFDM rate, offsets of ±4,669 Hz
  lock, and a 60 s run at 64-QAM 2/3 keeps one lock. The engine gives the
  receiver the exact instant of the converter's step, and the handover
  loses no frame: 0 failed frames after the first lock at both offsets, at
  QPSK 1/2 and 64-QAM 2/3, and over the 60 s run (176 frames). With AFC on
  the filter stays wide and the engine says so. A carrier that drifts at
  5 Hz/s on that plan is followed at QPSK 1/2 (33 of 34 frames, 16 drift
  handovers, no lock lost) and at 64-QAM 2/3 at 35 dB (86 of 88 frames,
  14 drift handovers).
- **The receiver follows the drift rate.** It used to correct a drifting
  carrier only at each periodic preamble, so the offset that built up
  between two preambles leaked power between subcarriers. It now estimates
  the rate from successive preambles and removes it inside each frame. On
  the 2.4 kHz plan 1024-QAM 8/9 at 45 dB decodes 98 % of codewords at
  1 Hz/s (65 % before) and 95 % at 2 Hz/s (none before), and 64-QAM 2/3 at
  35 dB loses nothing at 5 Hz/s. The rate is used only when it stands
  clear of its own noise, and a carrier that does not drift is received
  exactly as before. `CarrierLinkConfig::follow_drift_rate` turns it off.
- **Two I/Q carriers on different pairs run.** The filter request counted
  a carrier on another I/Q pair as a neighbor and refused the pair.
- **An I/Q carrier and the DC blocker.** With the blocker on, a cutoff
  above a tenth of the distance from 0 Hz to the carrier's nearest used
  subcarrier refuses a carrier that can run 256-QAM or above and gives the
  others a notice. On a carrier straddling 0 Hz at 31.25 Hz spacing,
  1024-QAM 8/9 decodes 240 of 240 codewords up to 3 Hz, 211 at 5 Hz, and
  none at 20 Hz.
- **An adaptive-modulation step on carrier 1 rebuilds only its link.** The
  converters, the transmit queue, and the burst stay; the receive
  oscillator goes back to the center for the new receiver's search, and the
  offset is handed over again after the new lock (measured back at
  +900.005 Hz for a 900 Hz shift, one burst for the whole run, no failed
  frame). It used to leave the converter retuned with a receiver that
  searched around the wrong frequency. With one carrier on channel routes
  the DSP is no longer rebuilt for the step.
- **A held carrier no longer stops the other.** A carrier that waits for
  its injection reference, or whose mode or frame was refused, ends its
  burst and takes no part in the mix; the other carrier goes on
  transmitting.
- **Bursts.** The receive AGC's hold after a burst seed lasts three
  preamble-and-frame lengths, at least 0.5 s. Every frame the transmitter
  makes in a burst decodes, first and last included, with the squelch on
  and off, on one carrier and on two (64-QAM 2/3 and 3/4, noise 30 dB
  under the carrier, 30 bursts with the squelch off).
- **The loader, the saver, and the GUI refuse the carrier pairs the engine
  refuses.** They now count the receiver's carrier-offset pull-in range when
  two carriers are checked; without it they accepted pairs that the engine
  then refused at Start.
- **`gw_decode` does not refuse a file by its length.** A file that is not a
  whole number of frames is decoded as far as it goes, with a warning.
- **The device rate can follow the device.** With the automatic setting and
  a hardware device pair, the engine takes the highest rate both devices
  list. When they share none it takes the higher of the two, lets the audio
  backend resample the other direction, and says once which device is
  resampled from which rate. In Windows shared mode a device lists one
  rate, its mix format, so that is the rate the carrier's converters run
  at. An explicit rate is kept, and software loopback keeps its configured
  rate. Two devices that list no rate at all are refused. The TX panel's
  Automatic entry names the rate in use and says in its tooltip which
  device is resampled.
- **The engine and the command-line tools are tested against each other
  through files.** The engine's passband is decoded by `gw_decode`, and a
  file from `gw_encode` is decoded by the engine, at QPSK 1/2 with FFT 256,
  16-QAM 3/4 with FFT 512, and 64-QAM 2/3 with FFT 1024. The engine and the
  tools build a carrier by the same frame and preamble rules. The
  `preamble_interval` setting is no longer used by the link layer, and a
  configuration file that carries another value loads with a note.
- **An automatic bandwidth is the same number everywhere.** The engine, the
  TX panel, the configuration loader, and the tools all take 80 % of the
  widest band that fits symmetrically around the center frequency (19.2 kHz
  at a 12 kHz center and 48 kHz sampling). The TX panel used to take up to
  98 %, and the engine run without the GUI passed the unresolved zero on.
  An explicit bandwidth is unchanged.
- **A locked receiver checks where each periodic preamble falls.** A
  preamble found elsewhere ends the lock and the search starts again from
  there, so a transmitter restart or an unreported clock slip costs about one
  preamble interval and not the whole no-frame limit. One preamble that
  cannot be read is passed over and the channel estimate stays; two in a row
  end the lock.
- **Acquisition no longer locks on a sidelobe or on the later of two
  preambles.** A search window that opened inside the short training block
  could lock at the same wrong position on every attempt and never recover;
  one 150-sample slip then cost 184 of 185 frames. A weak narrow-search
  peak now brings in the wide scan, both long training bodies must
  correlate, and the earliest preamble in the window is taken.
- **The receive buffer is sized from the configuration.** Long frames on
  narrow plans and FFT 8192 and 16384 now decode. A frame longer than 12 s
  is refused when the carrier is configured.
- **Queues have limits.** The transmit packet queue refuses a push past
  1 MiB, and the receive side holds at most 4,096 undelivered packets and
  counts what it drops.
- **`gw_decode` and `gw_modem` report partial failure in their exit
  status.** `gw_decode` exits 0 when everything decoded, 5 when some
  codewords failed or lock was lost, and 3 when nothing decoded. `gw_modem`
  exits 0, 3, 5, 6, or 7 against `--min-accepted`, `--max-lock-losses`, and
  `--min-received` (the share of the frames the run itself sent).
- **Adaptive modulation only steps between modes the link has,** ranked by
  net link rate. With two carriers a step rebuilds carrier 1's link alone,
  and carrier 2 keeps its lock.
- **Bitrate planning with unequal stream weights** gives a starved stream
  the 6 kb/s minimum and splits the rest by weight.
- **A center frequency or bandwidth edit on a carrier that follows a band
  plan is refused,** from the spectrum display and the TX panel alike.
- **A session that cannot be saved at exit is not lost.** The previous
  session file is kept and the reason is shown at the next start. Refused
  session files are kept under numbered names.
- **`GW_MONITOR_DEVICE` selects the audio monitor's playback device.**
  `none` opens no device, and a device name opens that device with no
  fallback to the default. The test suite runs with `none` unless
  `GW_TEST_MONITOR_DEVICE` names a device at configure time.

- **Mode table.** A 6-bit index selects modulation, code, block size, outer
  code, repetition, and, in a two-layer mode, the two layers' modes and their
  ratio. The table (id 5) defines 60 modes, twelve of them on two layers: BPSK
  and QPSK 1/2 sent four times and twice, BPSK through 4096-QAM on the
  existing Short codes with Reed-Solomon, and BPSK and QPSK on the new rate
  1/4 and 1/3 codes without it. BPSK 1/4 loses 1 % of its codewords at
  −4.86 dB Es/N0 and BPSK 1/3 at −3.59 dB.
- **Containers and packets.** Each codeword carries a 6-byte container (an
  11-bit pointer to the first packet that starts in it, a 5-bit sequence
  number, and a CRC-32).
  Packets have a 2-byte header (stream, length) and may continue into the
  next codeword, so a packet no longer has to fit one codeword. A lost
  codeword loses the packets that touch it and the pointer picks up at the
  next one.
- **Bit order per mode.** The order of a full codeword's bits is chosen from
  two measured on every mode of 256-QAM and above: a seeded permutation, and
  the `BitInterleaver` default order, which modes 26, 29, 38, 39, 41, 42, and
  43 use (256-QAM 2/3 and 5/6, and 4096-QAM at every rate but 4/5), where it
  measured better by 0.05 to 0.42 dB. `link_modes_test` pins the choice.
- **Scrambler.** Container bytes and filler cells are scrambled with a PRBS
  seeded from the frame counter and the codeword index, so a mostly padded
  frame no longer piles its energy at the start of the symbol.
- **Every packet carries a CRC-16** after its data. A loss of exactly 32
  containers that nobody reported could otherwise join the head of one packet
  to the tail of another; the joined packet is now dropped and counted.
- **`CarrierTx`, `CarrierRx`, and `CarrierLink`** (`carrier_link.hpp`) are one
  carrier end to end: packets in, complex baseband at the carrier's OFDM
  rate out, and back. The receiver is the engine's acquisition and tracking
  with frames cut by counting. A preamble precedes the first frame, every
  frame after a transmit discontinuity, and every N-th frame after that. In
  loopback with a fractional delay at every tenth of a sample, ±100 ppm of
  clock offset, and carrier offsets up to 20 Hz, no codeword fails after
  lock at 3 dB above each mode's own loss point, and 60 s of noise produces
  no acquisition and no packet.
- **Acquisition with a wide carrier offset.** A plan with an acquisition
  range makes `CarrierRx` estimate the offset on the short training block,
  remove it, and then acquire as before; the correction is dropped at every
  lock loss and estimated again. On a 2.4 kHz SSB-style plan (FFT 256 at
  8 kHz, range ±312.5 Hz) every one of 60 trials across the range locks at
  QPSK 1/2, 3 dB above its 1 % point, with no failed codeword. At 1 dB
  under the 1 % point 36 of 40 trials with an offset still lock. An offset outside the range gives no packet,
  and 1,200 s of noise at each of four levels gives no acquisition. A range
  of 0 behaves as before.
- **A locked receiver follows a drifting carrier.** At every periodic
  preamble it measures the offset left on the two long training symbols and
  retunes its own correction by it, phase continuous and by at most 0.15
  subcarrier at a time. On the SSB plan a drift of 5 Hz/s is held for a
  minute with no failed codeword, with or without an acquisition range; a
  drift of 1 Hz/s used to hold 7.5 s. It stops following between 5 and
  6 Hz/s there, which is the limit per preamble. A correction that would
  pass the acquisition range plus one spacing (16 spacings on a plan with
  no range) drops the lock with its own counted reason, so a carrier that
  walks out of the filter is searched for again and not followed blind.
- **With an acquisition range, the earliest preamble in the search window
  is taken.** The wide path could lock on a later one and skip the frames
  between (at FFT 16384, five of six runs decoded nothing).
- **`CarrierRx::coarseOffsetHz()` and `frontEndRetuned()`** let a front end
  that retunes to the carrier take over the receiver's offset correction at
  a stated sample without losing a codeword. `cfoHz()` reports the signal's
  whole offset, including what the front end has taken over. The handover
  takes the fraction of a sample at which the converter's step falls: a
  step put on a whole sample is a 105 degree phase error at 4,669 Hz and a
  16 kHz rate and cost the frame it landed in. With the exact instant, 80
  of 80 handovers lose nothing, up to 1024-QAM 8/9. A receiver drift
  retune and a front-end retune reported after it now add up; the drift
  retune used to be dropped, which lost the lock under 5 Hz/s.

### Air interface, acquisition, and low-SNR reception (second pass)

The transmitted signal changes here and does not interoperate with commit
fdb9f8e or anything before it, for two reasons: the preamble is covered, and
the pilots carry a sign that changes. **Both ends of a link must run this
version.**

- **The preamble is covered.** Each long body is the Zadoff-Chu sequence on
  the active carriers times a fixed ±1 cover, so a body moved by whole
  subcarriers correlates 8.49 to 28.20 dB below the peak (FFT 64 to FFT
  8192) where a bare chirp's peak only moves. K long bodies follow the short
  block, with K set by the plan's declared mode set. The body's peak is 6.92
  to 9.86 dB over its mean (4x oversampling, FFT 64 to FFT 8192), against
  2.75 to 3.77 dB bare.
- **The pilots change sign.** Each pilot of each OFDM symbol is sent times +1
  or −1 from a fixed pseudo-random sequence, set by the pilot's position and
  the count of symbols since the last frame start or preamble. The receiver
  divides every pilot by its own signed reference, so channel, phase, and
  timing readings are unchanged. A constant comb made payload look like a
  preamble: stage A fired on 3320 of 4000 payload windows on the FFT 64 plan.
  It now fires on 22, 1, and 6 of 4000 on FFT 64, FFT 128, and the SSB plan,
  and none confirm.
- **Pilots within one subcarrier of a carrier's center stay constant.** Beside
  a DC null the I/Q route's DC tracker removes part of the signal on those
  subcarriers, and a changing sign made that a fresh error every symbol: up
  to 102 of 480 codewords of 4096-QAM 9/10 at 52 dB lost at a carrier offset
  of 0.3 subcarrier, up to 396 at 0.5. Now none are lost at 0.3, and at 0.5
  a 0.2 Hz DC drift at 31.25 Hz spacing still loses 11 (see the known
  limits).
- **The preamble search has stages.** Stage A correlates the stream with the
  long-body reference over a grid of whole-subcarrier offsets, with a
  threshold that counts the K bodies and the grid at a false-alarm
  probability of 1e-6. A side-lobe check, an edge alignment, and a
  confirmation on the short block follow, then a lock that stays provisional
  while the receiver is Acquiring and is undone if the pilots do not give the
  mode and the frame counter. A block whose following symbols
  keep correlating is not confirmed. Noise, and payload at −4.37 and 30 dB,
  acquire in 0 of 60 streams on each of three plans. At FFT 8192 the search
  takes 5.8 to 6.3 % of real time with a preamble in the window and 7.0 to
  8.5 % on noise, on a loaded machine over three repeats (17.5 to 21.7 %
  and 8.1 to 9.9 % before the cut), and 4.0 and 4.9 % at the least-loaded
  timing. The active-bin offset scan below adds 8 % to a window that holds
  a preamble (22.48 to 24.29 ms at FFT 8192) and nothing on noise.
- **The fine offset comes from a scan over the active bins,** in steps of
  0.02 subcarrier and then a fit of the residual, where a full-band estimate
  was mostly noise on a narrow plan. rms error at −4.37 dB, in subcarriers:
  FFT 64 0.0083 to 0.0092, FFT 128 0.0165 to 0.0172, SSB plan 0.0112 to
  0.0125, default 0.0245 to 0.0258 (carrier offsets of 0, 0.45, and 5
  subcarriers). A lock also measures the offset left on
  the active bins and corrects it when the metric gains 10 %; this has not
  fired in 35,985 locks.
- **Narrow plans search past their range.** A plan whose active band is under
  half the FFT searches 12 subcarriers beyond its acquisition range, so a
  preamble just outside is refused where it used to alias into the range and
  be dropped after a provisional lock (SSB plan, 100 bursts a cell at 10 and
  30 dB, 23 to 30, 32, and 36 subcarriers out: 7 to 18 of 100 bursts, none
  now).
- **Window tracking has a third rule.** The window delay follows a timing
  step of 2 to 4 samples after two readings when the pilots at the old delay
  have gone dead and the new delay's are alive; otherwise the six-reading
  hold stays. At FFT 64 and 15 dB such steps go from 1010 to 1031 of 1200
  codewords (84 to 86 %) to 1178 to 1200 (98 to 100 %).
- **Below 8 dB the receiver pools the channel estimate per frame.** One
  estimate from the preamble bodies and all the frame's pilots equalizes the
  frame when the preamble SNR is under 8 dB (`pooled_estimate_threshold_db`).
  A frame stays on the per-symbol estimate when its pilots do not fit or its
  timing moved after the preamble. BPSK on the rate-1/4 code at −4.37 dB,
  codewords decoded, off to on: FFT 64 92.62 to 99.96 %, FFT 128 98.42 to
  100.00, SSB plan 89.62 to 99.96, default 98.04 to 99.96. The 1 % points
  move to −4.62, −4.66, −4.60, and −4.62 dB (from −3.75, −4.27, −3.73, and
  −4.18); the stated −4.37 dB stays. 1024-QAM 8/9 at 30 dB decodes the same
  on and off.
- **The Wiener estimator follows a steady rotation** of a few hundredths of a
  hertz, too small for the preamble or one symbol pair to measure. It used to
  lag by a constant phase and read 1 to 2.7 dB worse in EVM; with a neighbor
  present, 256-QAM at 30 dB settled 0.6 to 1.0 dB behind the carrier alone
  and now settles within 0.1 dB.
- **A front-end retune is marked in the frame.** The receiver equalizes the
  stepped symbol with the estimate it had and restarts the smoothing at the
  next one, so a step leaves no twelve-symbol tail: 80 of 80 handovers at
  1024-QAM 8/9 lose nothing. A retune report reaching back the documented 64
  samples is accepted at every moment (it was one sample short). A gain that
  moves inside a preamble body is corrected at first acquisition.
- **The transmit image floor is at least 30 dB.** When the span budget stops
  the transmit filter short of the floor its neighbors ask (CP 16: 33 taps,
  42.75 dB, where 41 would give 68.6), `ChannelFilterPlan::tx_floor_met` is
  false and the engine says so once, naming the figure reached, and again
  only if the figure changes.
  `iqImageSourcePowerRel` and `iqPairImageRejectionDb` count the I/Q image
  geometry for the band plan and the I/Q balance start notices alike. The
  balance settle table was re-measured (worst of nine runs, dB after 2, 5,
  10, 60, and 120 s: 40.8, 44.0, 50.2, 55.3, 58.8 to 38.0, 43.8, 49.8, 55.2,
  58.7). The start notice quotes the lowest figure from each second on, not
  these readings (next section).
- **Gaps beside a neighbor of another numerology grew.** A neighbor whose own
  receive plan cannot be met is taken from its transmit-only plan; the
  fallback had left the victim's 48.1 dB image rejection on it, a skirt 4 to
  6 dB short. 1024-QAM 8/9 beside FFT 128 now needs 35 spacings (was 33 to
  34); 4096-QAM 9/10 needs 37 to 38 (was 36 to 37). Beside QPSK 1/2 both pin
  at 56 spacings (was 53 for 1024-QAM). A carrier's link configuration is
  read on the engine's own thread, so a read made while a rebuild is queued
  sees the rebuilt carrier.

New test executables: `preamble_search_test` (309 checks, the search against
a direct reference at FFT 64, 256, 2048, and 8192) and `low_snr_estimate_test`
(42 checks, 17 of the first 32 of which fail with pooling off). Moved gates: the
window-realignment check at −4.37 dB runs 400 bursts (was 40) and allows 5 %
realigned (was none; measured 5 of 400 on FFT 64); stage A on payload is
gated at 2 x the noise count + 8, and 28 of 4000 on FFT 64; the routing DC
cells run at offsets 0.3 and 0.5; the unwindowed-prefix out-of-band gate
moved from −20.0 to −19.0 dB.

Known limits of this round:

- The unwindowed prefix's out-of-band ratio is about 1 dB worse (−20.51 to
  −19.60 dB) because band-edge pilots change sign.
- Stage A fires on about 0.55 % of payload windows on the smallest plan (22
  of 4000); none confirm.
- An I/Q carrier centered away from 0 Hz whose band reaches 0 Hz does not get
  steady pilots there; with its null at index −60 and a 0.5 subcarrier
  offset, 4096-QAM 9/10 loses 201 of 480 codewords.
- At a 0.5 subcarrier offset, 0.2 Hz of DC drift at 31.25 Hz spacing still
  loses 11 of 480 codewords at 4096-QAM with the pilot sign sequence the
  code ships (5 to 14 over 14 sequences): the DC tracker's own limit.
- 4096-QAM 9/10 at FFT 256 with CP 128 loses 1.6 % of codewords at every
  level from 38 to 58 dB.

### Review fixes to the second pass

- **Two I/Q carriers must read the same pair of channels or disjoint
  pairs.** The same two channels in the opposite order, or pairs that share
  one channel, are refused when a configuration is loaded, saved, or edited,
  with the sentence the engine gives at start ("Carriers 1 and 2 share
  channel 0 but not the same I/Q pair."), whatever the carriers' bands. The
  band planner also compares two carriers that read the same two channels in
  opposite order in one frame, with one carrier's center and band negated,
  so an overlap, a gap that is too small, or an image collision between
  them is judged as it is on one route. The engine never starts such a
  pair, so that comparison matters to a caller of the planner alone.
  `band_plan_test` covers the planner side ("swapped routes"), `engine_test`
  and `config_v4_test` the refusal at load, save, and start.
- **The pooled estimate costs under 2 % of its frame.** Its delay search ran
  on a fixed grid and took longer than the frame lasted on large FFT sizes.
  It now runs on four inverse transforms of the demodulator's own FFT engine
  and a few Newton steps, with its work buffers kept between calls. One
  call on a 12-symbol frame at 0 dB, before and after: FFT 4096 at 48 kHz
  556 to 3.7 ms (frame 1152 ms), FFT 8192 at 96 kHz 1966 to 7.2 ms (1152
  ms), FFT 16384 at 96 kHz 8264 to 14.9 ms (2304 ms), FFT 32768 at 192 kHz
  28,483 to 33.7 ms (2304 ms). At every size from FFT 64 to FFT 32768 the
  call is now 0.3 to 1.5 % of the frame. The 32 original checks of
  `low_snr_estimate_test` pass unchanged. Two plans were added (FFT 2048
  with CP 256 at 48 kHz, FFT 8192 with CP 1024 at 96 kHz): pooling lifts the
  decoded share of 20 bursts from 87.08 to 100.00 % and from 75.67 to
  99.92 %, and a timing gate at FFT 8192 and 16384 at 96 kHz needs the call
  under 25 % of the frame (0.6 to 1.0 % measured, 171 and 359 % before).
- **Capture buffers are reserved once per frame.** The pooled estimate's
  capture of symbols and pilots no longer allocates per symbol. A test that
  replaces the global allocator counts none in a second frame at FFT 1024 (12
  symbols, with capture, without it, and in the pooled estimate).
- **The search's persistence guard refuses a true preamble once in 100,000
  looks, not once in 1000.** The guard rejects a block whose following
  bodies still correlate with the long body, which is how a payload mistaken
  for a preamble is stopped. At its old setting, a true preamble was refused
  by chance in about one look in a thousand and the window then moved past
  it, so the first preamble of a burst was lost until the next periodic one.
  On the SSB plan one noise sequence lost its first preamble at −3.37,
  −4.37, and −5.37 dB and not at 30 dB. Sweeping the burst's start over 1500
  sample positions with that noise, 3 positions were missed at each of the
  three low levels and none are now. A block followed by more long symbols
  is still refused in 289 of 289 windows on FFT 64 and 294 of 294 on the SSB
  plan at −4.37 dB, and in 300 of 300 at 10 and 30 dB, and real preambles
  are refused in none. The case first fails when the probability is lowered
  to 1e-8 (3 of 289 FFT 64 windows not refused), so three decades of margin
  remain. `testStartSweep` in `carrier_link_acquire_test`
  sweeps 257 start positions at −4.37 dB and at 30 dB and fails with the old
  setting (3 missed).
- **The one-symbol displacement test has an edge margin of 4.6.** At
  acquisition and in the periodic preamble check, a body one symbol outside
  the block must now beat the real edge body by 4.6 units of the body
  statistic before the block is moved or the lock is dropped. A noise body
  used to outrank a real one by chance (about 4.6e-4 a side at the FFT 64
  floor), which cost two of 4000 FFT 64 bursts at −4.37 dB their lock at the
  periodic check. Failed bursts, before and after both changes, of 4000
  bursts of three frames a cell (a burst fails with other than one
  acquisition, a dropped provisional lock, or a frame not cut), at −3.37,
  −4.37, and −5.37 dB: SSB plan 1, 1, 3 and 0, 0, 0. FFT 64 1, 5, 19 and 0,
  2, 7. FFT 128 none before or after.
- **The accept limit of the carrier offset is tested at its edge.** In
  `testAcceptEdge` of `carrier_link_acquire_test` a preamble 0.1
  subcarrier inside the limit locks and one 0.1 outside is refused, with
  the refusal counted and nothing locked, on FFT 64 and the SSB plan, with
  and without an acquisition range of 24, at 30 and −1.37 dB. A lock whose
  checked offset lies outside the accepted range is refused and counted. The
  residual-gain limit of 1.1 was measured again against the current search
  (4000 locks a plan at −4.37 dB): the largest ratio on a right lock is
  1.007 on the SSB plan and 1.014 on FFT 64, 0 of 8001 locks are wrong, and
  the earlier search's wrong locks read 1.21 to 2.02.
- **A lock that began with the search does not estimate the offset again.**
  The demodulator took the carrier offset at such a lock a second time, and
  its own estimate was not zero in 25 of 11,996 SSB locks and 5 of 11,993
  FFT 64 locks over the three low levels (none of 12,000 on FFT 128). On the
  SSB plan at −5.37 dB it applied 5.93 Hz to a preamble the search had read
  at −0.023 subcarrier, and the first frame failed. That burst now
  acquires and cuts its frame. Callers that do not come from a search keep
  the estimate.
- **A drift retune clears the channel estimator's rotation sums.** They had
  kept turning the pilots by the offset the retune removed. At 30 dB with a
  rotation of 0.008 rad per symbol, the 20 symbols after the retune read
  0.78 to 1.6 dB better in EVM than when the sums are left, on three plans.
  Turning the sums by the step's phase instead was measured and cost one
  plan (FFT 256 at 48 kHz) up to 3 dB, so they are cleared. While they build
  up again the EVM stays up to 2.1 dB above the no-rotation case.
  `ofdm_chain_test` section P covers it.
- **The preamble gain correction reads the magnitude of the correlation
  between bodies.** A small residual rotation was read as a gain step and
  corrected. The residual is now measured against the phase-aligned last
  body.
- **The preamble is sized for the largest need of any declared mode.** K is
  the largest that any declared mode needs, and the transmitter starts in the
  declared mode with the lowest loss point (ties go to the lowest index). Five
  pairs of defined modes rank differently by required Es/N0 and by loss point,
  so neither ordering alone sizes a set.
- **One hypothesis count serves the K rule, the validation, and the
  search.** `preambleSearchHypothesesFor` counts the offsets the receiver's
  search tests, including the extra reach of a narrow plan. The rule and the
  validation used 89 on the SSB plan where the search used 137, so the
  threshold in the K rule is now 21.51 where it was 21.08. K and frame length
  stay the same on FFT 64 at 12 kHz (K 5), FFT 128 at 24 kHz (K 3), the SSB
  plan (K 4, minimum 2), and the default plan (K 2). On synthetic narrow
  plans (FFT 256 with 14 to 60 carriers) the minimum K differs on 3 of 47.
  `testSearchHypothesesAgree` checks the grid, the threshold, and the
  refusal of one K fewer than the minimum on five plans.
- **A transmit filter length set by hand is judged as built.** With carrier
  1's filter forced to 5, 9, or 17 taps beside 1024-QAM 8/9 at the smallest
  accepted gap (53 spacings at 48 kHz, FFT 128, CP 16), the image left in
  carrier 2's band is down by −2.9, 3.7, and 14.2 dB against the 48.1 dB
  asked, and the planner accepted all three. The pair is now refused, at load
  and at start, with a sentence that names the length ("Carrier 1's transmit
  filter length is set by hand to 9 taps, which leaves too much of its image
  in the neighbor's band ...") and offers automatic, a longer filter, or
  more gap. Forced lengths of 33, 65, and 129 taps pass at that gap.
  `ChannelFilterPlan::tx_floor_met` is now measured for a forced filter, and
  the notice says when the length was set by hand. `engine_test` 17i covers
  a QPSK carrier forced to 9 taps beside 1024-QAM 8/9.
- **The balance start notice quotes the lowest figure reached from each
  second on.** The worst of nine runs dips between its table points (48.8 dB
  at 30 s, against 53.1 dB read by interpolation, and 55.2 dB at 240 s), so
  a time read off the old table could be shorter than the router needs. The
  planner now holds the figure from a second until the next measured one
  (38.0 dB from 2 s, 43.8 dB from 5 s, 48.8 dB from 10 s, 55.2 dB from 60
  s). The engine's figures are the planner's. Seconds to settle, before and
  after: a
  carrier needing 38.5 dB 2.2 to 5 s, 48.1 dB 8.2 to 10 s, 49 dB 9.1 to 60
  s, 50 dB 10.7 to 60 s, 55 dB 56.1 to 60 s, and above 55.2 dB "more than
  four minutes of signal, if at all" where interpolation had allowed up to
  58.7 dB. The notice says the time holds for an imbalance that is the same
  across the band, and that if the imbalance changes across the band the
  estimate may stop at 37.9 to 49.6 dB, as it did in the cases measured.
  The router keeps no running figure of the imbalance's slope or of the
  rejection reached, so the notice states both cases.
- **A load never keeps what the session held.** A configuration file always
  sets a carrier's pinned preamble from the file: a missing `frame_profile`,
  or a missing key in it, means automatic. A carrier entry
  is optional in every key, for carrier 1 as for carrier 2: a key it lacks
  takes the default of its field (16-QAM, CP 1/8, no window, no reserve,
  FEC 1/2, preamble every 50, FFT 256, 48 kHz, automatic guards, and the
  default streams, routes, and injection), never the value the session
  held. Files of version 2 and 3 stay an edit of the session except for the
  pins, which they reset. `config_v4_test` covers it ("A load never keeps a
  pin the session held", "Every key of a carrier entry is optional").
- **Pins stay with the carrier, not the preset.** A preset never stores a
  pinned preamble, applying one keeps the carrier's pin, and a preset whose
  modes need more than a kept pin allows is not applied, with the reason
  ("Preset N not applied: ..." in the status bar, a red line in the preset
  dialog). This holds in every caller of `AppState::applyPreset` and
  `saveToPreset`, and New Config gives an automatic pin. The information panel
  shows carrier 2's pin in a read-only "Preamble" row ("automatic", or
  "pinned: long_syms K"), set in the configuration file. `gui_test`
  `test_pins_stay_with_the_carrier` has 9 checks.
- **A pinned K cannot sit below what automatic would pick.** The floor of a
  pinned `long_syms` is the K derived for the declared modes (never below 2),
  so with BPSK 1/4 declared a pin of 2 is refused on FFT 64 at 12 kHz, where
  automatic picks 5, and the sentence names the 5. In the TX panel one step
  up from automatic (0 to 1) lands on the derived K.
- **`gw_encode`, `gw_decode`, and `gw_modem` take the preamble length.**
  `--long-syms N`, `--declare m:r,m:r`, and `--plan file` with `--carrier N`
  build and decode the carrier of a GUI setup that pins its preamble, runs VCM
  slots, or adapts its modulation. `--plan` reads carrier N's pinned preamble
  and mode from a configuration file, and the numerology still comes from
  `-F`, `-s`, `-c`, and `--bw`. A file holds no VCM slots or adaptive ladder,
  so `--declare` names them, and options on the line win over the plan.
  `cli_roundtrip_test` section 6 (15 checks) encodes with a declared mode or a
  pinned preamble, decodes with the same settings, and gets nothing when a
  setting that changes the preamble is left out.
- **A radio audio device that will not open is tried three times and
  reported once.** A listed device that is busy, refuses exclusive control,
  or fails with a driver error or no answer is tried at once and then
  retried 3 times (a hung driver about a minute apart). The engine then names the
  device and the reason ("The radio audio device 'Cable' and 'Mic' did not
  open in 3 tries: Windows refused exclusive use of it. Running in loopback
  ...") and stops rebuilding for it until the device selection changes or
  the engine restarts. A busy device no longer recovers by itself once the
  other program lets go, and the busy sentence says so. A device that has
  gone keeps its own rule. `engine_test` 12g: a refusing device is opened 4
  times in 30 s (the first open and 3 tries) with one notice, and with a
  device change at 15.5 s 8 times with 2 notices.
- **Link configuration snapshots read the right state at every stage.** A
  read from the engine's own thread is direct. While the engine thread runs
  and no shutdown is requested, the read is queued and waited for, so it
  sees the first build and any queued rebuild. During a shutdown, or when
  the queue fails, the read waits up to 20 s for the thread to finish and
  then reads the torn-down state, and with no thread it is direct. A read
  before startup gives the default link, and one right after `startup()`
  sees the built carrier. `engine_test` 12h (`testSnapshotStates`) covers
  each stage, including a reader through `shutdown()` (about 3000 built
  reads, none odd).
- **The transmit-floor notice is said once.** It was repeated at every
  rebuild. It is now said when its sentence differs from the last one said
  for that carrier, and cleared when the shortfall goes away or the engine
  restarts. `engine_test` 17c counts one notice across two forced rebuilds
  (3 without the comparison).
- **The neighbor gate in `engine_test` 11c runs over five noise seeds.** A
  carrier's EVM beside a neighbor is compared with the power mean of five
  runs of the carrier alone under the same seeds, and the 0.5 dB bound is
  unchanged. Readings: carrier 1 −32.52 dB with the neighbor against −32.54
  dB alone (+0.02 dB), carrier 2 −32.44 against −32.38 (−0.06 dB). A lone
  reference 0.7 dB better than the pair's fails the gate (+0.72 dB on
  carrier 1 and +0.64 dB on carrier 2), and a separate check reads +0.63 to
  +0.64 dB for 0.7 dB less SNR against its limit of at least 0.5.
- **The far end's preamble length is counted over several preambles.** The
  receiver places the first long symbol of the other station's preamble by the
  padded short part ahead of it, reads the 17 symbols from there, and adds the
  evidence for 2 to 16 long symbols over distinct preambles, one total for each
  of two transmitters. A count is reported when one leads every other by a
  fixed margin, so it takes at least 10 preambles (4 for a far end of 16), and
  a matching far end ends on this end's own count and reports nothing. A
  station of another count can be locked on for a few frames, and its preambles
  count all the same: one that sends all the time was reported after 10 to 26 of
  them. The report is withdrawn when a frame behind a further preamble of the
  lock decodes, when the station is not heard for 20 s or 6 preamble intervals,
  or when the front end retunes.
- **A cell of any size no longer stops the impulse detector.** One data cell of
  about 1e19 or more kept its search for the noise from ending.

### Receiver hardening, strict input, and new-timing recovery (third pass)

- **A few corrupted input samples no longer silence a receiver.** Three
  samples near the largest float could leave a receiver locked and delivering
  nothing for good: a value that is not a number reached the timing loop, was
  converted to an integer, and made the loop discard about twelve hours of
  samples. The receiver now replaces any input sample that is not a finite
  number, or whose real or imaginary part is past 1e12, by zero and counts
  it. The timing loop ignores a value that is not a number, an estimator
  found holding one is reset with a lock drop, and a locked receiver that
  consumes four frame lengths of samples without cutting a frame drops the
  lock and searches again, whatever the cause. The counters are
  `samples_rejected`, `state_resets`, and `stall_drops` in `CarrierRxStats`.
  `CarrierRxFrame::power` and `clockPpm()` never return a value that is not a
  number. `carrier_link_frontend_test --guards` runs each layer alone, the three
  samples that caused the fault, and 200 bursts of random garbage.
- **The receiver does not depend on input scale, and says when it drops
  samples.** The same bursts deliver the same packets at their normal level
  and with peaks at 32,767, 8,388,607, 2.1e9, and 1e11, so I/Q data stored as
  floating-point numbers at integer scale needs no gain stage. When samples
  are rejected the engine raises one notice per carrier with the count, again
  no sooner than a minute later, and `gw_decode` and `gw_modem` print a
  warning line with the count at the end of a run.
- **A second transmission with new timing is no longer missed.** A receiver
  that stayed locked after one transmission cut its frames blind, and a new
  transmission whose timing did not continue the old one (a pause that is not
  a whole number of frames, or a transmitter restart) had its preamble
  swallowed by one of them. When a frame now decodes nothing and its pilots
  do not read as the declared word, the receiver searches the samples it has
  just cut for a preamble that the periodic cadence does not account for,
  steps back to it, drops the lock, and acquires the new transmission from the
  samples it already holds. `CarrierRxStats::lookback_relocks` counts the
  events, and `carrier_rx_loss_test timing` checks it.
- **Resetting the receiver forgets a far-end length seen once,** so a look
  before a reset no longer pairs with a look after it.
- **A device that gave up opening gets its tries again.** Choosing the device
  again, even the same one, or changing an explicit sample rate gives the
  open its three tries and the notice again.
- **A configuration file that loads now loads to a state that saves and loads
  again unchanged.** A center and bandwidth that cannot be placed together in
  the passband are refused instead of repaired twice, and what the engine
  would refuse the loader refuses with the same sentence.
- **Whole-number keys are read strictly.** A key that holds a fraction, a
  value outside its range, or something that is not a number is refused with
  the key and the range, instead of being rounded or wrapped.
- **The command-line tools read every numeric option strictly:** digits only,
  in range, the whole argument. Negative values that wrapped, spaces, and
  plus signs are refused with the option named.
- **An absurd carrier-offset search range no longer overflows an integer.** A
  range that is not a number, or wider than half the largest FFT, is refused
  as before, and a search is not built for it.
- **Two tests no longer depend on the platform's allocator or float
  rounding.** `low_snr_estimate_test` counts every form of `new`, and
  `carrier_tx_test` pins a fingerprint of the transmit samples with a
  tolerance of 1e-6 of their norm in place of a bit hash (the Windows and
  Linux math libraries differ by one float step on a few FFT twiddles).
- **Transmit samples are the same bit for bit on Windows and Linux.** The FFT
  twiddle factors are computed in double precision and rounded once to float,
  and the filter coefficients of the side-channel reconstructor are built the
  same way. `carrier_tx_test` prints the same sample hash on both platforms.
  On Windows the default plan's samples did not change; at FFT 1024 and
  above a few samples may move by one float step.
- **A timing correction that is huge or not a number can no longer overflow
  an integer.** The fine-timing loop converts and adds its steps with
  saturation, the synchronizer's timing step ignores a reading that is not a
  number, and the PAPR reserve fraction is bounded before it becomes a tone
  count.
- **Two test gates no longer pass or fail by the draw.** Both tests now make
  their noise with a generator written out in the test, so Windows and Linux
  see the same samples and print the same figures. `multipath_estimate_test`
  judges each noisy case on the mean error power over 3 to 600 noise
  realizations (it used one seed, and 10 of 30 seeds exceeded its 0.5 dB
  bound); the pooled worst excess is 0.35 dB and the bound stays 0.5 dB.
  Noiseless cases at the round-off floor are gated on an absolute level of
  -100 dB. `low_snr_estimate_test` replaces "0 of 480 accepted frames decode
  worse than per-symbol" with a rate: at most 4 of about 7,700 accepted
  frames over four plans (measured 1; 8 in 46,765 in a longer run), and its
  "frames offered" floor moves from 300 to 1200 with the larger sample.

### Modulation and mapping

- Anti-Gray labeling is a closed-form construction (1024- and 4096-QAM built
  in under a millisecond; the old search never terminated there).
- Symbol mappers keep their packed constellation per instance (no shared
  cache that a recycled address could alias).
- Per-carrier noise-variance demapping enforces its size contract.
- The Side reconstructor is stable at every sample rate from 8 to 96 kHz.
- The 2×N MIMO pipeline's modulator now uses the space-time Alamouti layout
  its demodulator decodes.

### Framing, configuration and presets

- Configuration files: hardened JSON parser (depth, size and non-finite
  limits), every field range-checked and clamped with a message, saved
  atomically. Files are written as version 5; version-2 files are migrated
  (their old fixed filter lengths become automatic).
- Files of version 4 and later can name each carrier's transmit and receive route, its
  injection in percent, the device's channel counts, pass-through entries
  with a delay, and the calibration settings. A file without these keys
  loads as before: one mixed channel, no pass-through, level from the TX
  gain. With the channel counts set, a route that does not match the
  carrier's band plan (an I/Q plan on a real route or the reverse) is
  refused with the route to use. A state the loader would refuse or clamp
  is refused on save as well.
- The device sample rate can be set to automatic, which is the default for
  a new session and the first entry of the TX panel's rate list. A file
  marks it with `automatic` in its device section; a file without the mark
  keeps the rate it carries.
- Presets round-trip every modem field and carry a real bandwidth that fits
  their center frequency.
- Streams are scheduled fairly when a frame is oversubscribed, with deferral instead of starvation.
- AMC seeds its SNR average from the first measurement and, when the channel
  falls below every threshold, drops to the most robust mode instead of
  holding the current one.

### Link budget and models

- **Threshold model**: required Es/N0 is now the constellation's BICM capacity
  limit plus a finite-length decoder loss fitted to the measured waterfall.
  It agrees with the measured AWGN closing points within 0.5 dB from BPSK 1/2
  to 256-QAM 3/4 (the old Gaussian-Shannon model was up to 2.5 dB optimistic).
- FM SCA channel model rebuilt as a proper FM-on-FM model (triangular noise
  after the main discriminator, the subcarrier's own FM improvement), so
  deviation and subcarrier frequency now move the result the right way.

### Audio

- Opus streams are tagged voice or music: voice uses the VOIP application with
  inband FEC (and a loss estimate high enough for libopus to emit it); music
  uses the audio application with FEC off. DRED sets the voice signal hint,
  since libopus only produces it on the SILK path. The protection each stream
  really embeds is shown in the Streams panel.
- Encoders are CBR, and packets that do not fit in a frame wait for the next
  one. A stream set-up that the frame cannot carry in real time is reported
  when it is chosen, with the share of audio it would lose, instead of being
  accepted and losing audio silently. The Info panel shows the Opus frames
  each stream has had dropped.
- Packet sizes are planned with libopus's own CBR arithmetic (nearest-byte
  rounding, the 300 kb/s-per-channel bitrate ceiling and the 1276-byte packet
  cap), checked against the library over 52,260 encodes (8–48 kHz, 2.5–60 ms,
  mono and stereo). The previous `bitrate × duration / 8` rounded up, so at
  60 ms a planned packet could come out one byte over its share and about
  44 % of that stream's audio was dropped while the plan said it fit.
- Stream decoders run at 48 kHz (a 16 kHz stream no longer plays at 3×).
- DRED recovery conceals only the frames it did not fill.

### Engine and application

- **Transmit is device-clocked**: frames are produced on the playback device's
  demand with a bounded lead; loopback runs on a virtual clock. Audio sources
  run at exactly 1× on that clock.
- A capture overrun forces a clean resync of the receiver. The overrun notice
  comes at most once every 5 s, with the samples lost and the number of device
  overruns since the last one. The AGC locks when the receiver locks and
  unlocks when it loses the signal.
- **A radio audio device that stops is noticed.** A device the system stops
  (USB interface unplugged, audio service restart) is reported at once and
  reopened, by identity, every 3 s until it is back; an output that stays
  open but stops consuming samples for a second is reported too (with a
  device-clocked transmitter it used to just stop sending, silently). The
  Info panel shows either state next to the TX queue.
- **The audio device's real sample rate is checked.** The rate the device
  runs at is read back after it opens. If it differs from the requested
  rate the engine says so, and if the signal band does not fit below half
  the real rate it refuses to start the radio audio. On Windows the modem
  device is opened without the system's automatic rate conversion.
- In complex loopback the receiver now sees an idle channel while the
  transmitter is keyed off, so key-off and key-on behave as they do on air.
- Error notices (a setting the air interface cannot carry, a frame that cannot
  be built, a packet the carrier refuses) are reported once per occurrence,
  and again after a Stop/Start or a reconfiguration, instead of once per
  process.
- During IQ-file playback the AGC gain and ripple readouts show that the AGC
  is not in the signal path instead of the live input's AGC.
- Loopback AWGN is the design Es/N0 (data-carrier symbol energy over the
  in-band noise density).
- The audio monitor is a stereo mix (mono streams centered, stereo streams with
  their left and right) with bounded latency; its state drives the status-bar
  indicator.
- A new Engine section in the Info panel shows the outer code, decoder,
  converter filters, TX queue, device xruns, per-stream protection
  and the last engine notice.
- The received constellation shows the data cells of the last frame that
  completed a decoded codeword.
- GUI: light theme fixes, status colors via properties, layout reset and
  Operate mode fixes, preset-menu leaks, spectrum axis and autorange checks.

### Command-line tools

- `gw_encode` takes `-m` and `-f` from the link mode table and refuses a pair
  the table does not define, listing the 44 modes it accepts. At FFT 256 and
  48 kHz six of them net less than Opus's 6000 bit/s minimum (BPSK 1/4 to
  2/3 and QPSK 1/4) and are refused with that figure. A
  trailing partial audio frame is kept and the last frame is padded.
- `gw_modem` survives a clock slip. Measured in the internal loop with QPSK
  1/2 and about 390 frames, a 3-sample slip is absorbed with every codeword
  accepted and no lock loss. A 37-sample slip the receiver is not told about
  costs 4 codewords (99 % accepted) and no lock loss, and one it is told
  about costs one lock loss and a new acquisition at the next preamble with
  every codeword accepted. `--slip n` injects a slip and `--slip-notify`
  tells the receiver; the three cases are ctest gates. `gw_modem` and
  `gw_decode` run the Wiener estimator by default, like the GUI (`--no-mmse`
  for the local interpolator only).
- I/O errors are fatal and clean up, arguments are parsed strictly, and Ctrl-C
  stops cleanly.
- `gw_modem`: device-paced TX with a bounded lead and a preamble after a
  playback underrun, AGC lock taken from the receiver state, payload-match
  and xrun reporting; `--snr` is a per-sample passband SNR. The summary
  counts frames, codewords, packets, acquisitions, and lock losses.
- WAV input accepts 16/24/32-bit PCM and 32-bit float, plain or extensible.

### Build and CI

- **Runs on any x86-64 CPU.** The tree is compiled for the baseline
  instruction set; with `ENABLE_SIMD` the AVX2/FMA kernels sit in one
  translation unit of their own and are used only when the CPU and the OS
  support them. It used to be compiled with `/arch:AVX2` throughout, which
  let AVX instructions run ahead of any check (measured: no speed-up from it).
- MIT license. vcpkg manifest pins libopus (and an optional DRED feature).
- `-DBUILD_GUI=OFF` builds the library, tools and every test with no Qt.
- Install rules; per-test timeouts; an ASan/UBSan job and a ThreadSanitizer
  job for the threaded suites on Linux; an MSVC Debug leg (runtime checks and
  iterator debugging) next to the Release one on Windows.
- Warning-free under MSVC `/W4 /WX /permissive-` and GCC
  `-Wall -Wextra -Wpedantic -Werror`.
- The configure step refuses a build directory inside a cloud-synced folder
  (Google Drive, OneDrive, Dropbox, iCloud), where the sync client locks
  object files mid-build; `-DGW_ALLOW_SYNCED_BUILD_DIR=ON` overrides.
  `CMakeUserPresets.json` is git-ignored for per-machine build locations.

### Tests

New suites: FFT-window tolerance across the whole CP, real-IF EVM floor with
the AGC locked, Es/N0-calibrated decoding gates (QPSK 1/2 at 4.5 dB, 64-QAM
2/3 at 16 dB), narrow bands, front-end
regressions (IQ files, resampler placement, AGC blocks, converter-filter
plan, AGC seeding when the squelch opens), a `gw_encode` → `gw_decode` round
trip at every mode the tools accept, an AWGN waterfall gate against the threshold model,
channel estimation on echoes, and the real engine run headless across
on-the-fly VCM changes and GUI-style rebuilds (GUI builds only). Existing suites were made
stricter: CRC-based acceptance, zero pre-decode errors on noiseless channels,
multi-codeword RS at every rate, config migration, and harder channels where
the improved receiver had outgrown the old ones. The GUI walker keeps its
settings in a scratch INI store instead of the user's registry.

A link-impairment suite covers what a link between two sound cards adds and
the loopback tests never had: a fractional-sample delay at every tenth of a
sample across eighteen FFT, guard, and cyclic-prefix geometries, a ±100 ppm
clock offset, and carrier offsets from 0.05 Hz to 20 Hz, with the Wiener
estimator and the phase PLL each on and off. The engine suite adds a
modcod change that the receiver learns only from the pilots, a key-off and
key-on, and the device-rate decision.

The engine itself now runs through its real-IF front end in test. A loopback
channel on the real passband samples applies a clock offset, a fractional
delay, and noise, which is what a second sound card does to the signal
(the clock offset is a sample-rate offset and a carrier offset at once).
Seven engine cases run on it: clean, +30 and −60 ppm with half a sample of
delay at 30 dB, AFC on, FFT 512, 64-QAM 2/3, and a transmitter-side modcod
change. Each locks once and stays locked with no failed frame, and the
clock readout lands within 3 ppm of the injected offset.

Four suites cover the placement-layer work: `band_plan_test` (accepted plans
built and checked carrier by carrier, and every refusal checked for its
reason), `run_alloc_test` (explicit run lists, the short block, transmit
level, and timing on notched allocations at every tenth of a sample),
`wide_cfo_test`, and `ldpc_lowrate_test`. `carrier_tx_test` and
the `carrier_link_*_test` programs cover the carrier classes, the latter with the
impairments a real link adds, a signal that goes away and comes back,
dropped samples, and a transmitter restart. The test loopback channel can
add a synthetic FM composite (audio, pilot, stereo subcarrier, and an
RDS-like signal), a frequency shift, and noise that rises 6 dB per octave.
`channelizer_test`, `routing_test`, and `calibration_test` cover the front
end for several carriers: filter plans and their refusals, passband ripple
within 0.03 dB, block-size independence bit for bit, the neighbor and
composite gates, bit-exact pass-through, I/Q image rejection, and the pilot
reading across ten noise seeds. `channelizer_test` runs in about a minute;
its long neighbor sweeps and codeword-loss confirmations run with `--full`.
The integration case for persistent decision-directed tracking moved from
14 to 13 dB, where the better estimator still leaves it something to gain:
89 failed codewords against 108 without it over ten seeds. At 14 dB both
arms now lose 16. The gain holds only for a slow phase walk (0.02 rad per
symbol); at 0.05 rad per symbol and above, persistence costs bit errors.
`engine_test` runs on simulated time: its results no longer depend on how
busy the machine is, and it takes about 40 s where it took 160 s. The AWGN waterfall gate's
rate-1/2 references moved with the decoder: BPSK 0.4 to −0.2 dB, QPSK 3.2 to
2.8 dB, and 16-QAM 9.5 to 8.4 dB.

### Known limitations

- Not yet proven off-air on a real exciter and receiver.
- Nothing in the GUI edits a band plan or the second carrier yet. They are
  set in the configuration file.
- Two carriers at a 48 kHz device rate need a cyclic prefix of 1/4 and about
  7.5 kHz between occupied bands; at 1/8 no pair of 5 kHz carriers fits
  below the device Nyquist frequency. A higher device rate with decimation
  narrows the gap. Two carriers have not been run through a sound card.
- Routes, channel counts, pass-through, injection, and the calibration
  settings are set in the configuration file only; nothing in the GUI
  starts the calibration tone or enters the monitor reading yet.
- The spectrum check's thresholds (6 dB mean, 20 dB for a line) and the
  pilot reading have been tried on synthetic composites only.
- Handing a carrier offset to the converter costs one frame at 64-QAM and
  above. A drifting carrier has not been run through the engine: its test
  channel has no frequency ramp.
- The TX panel's one rate list sets a carrier's OFDM rate and the device
  rate together. With the automatic device rate chosen the carrier keeps
  the OFDM rate it had and the panel does not show it; picking a rate by
  hand to change it leaves automatic. A 48 kHz carrier on a 192 kHz device
  is still limited to 24 kHz.
- The automatic device rate has been tried only in Windows shared mode on
  two built-in devices and a virtual cable; exclusive mode and USB
  interfaces are not probed.
- The front end for several carriers has not met hardware. Pass-through is
  bit exact only where the device carries float32 untouched, the pilot
  calibration has not been compared with a modulation monitor, and nothing
  has been run at 92 kHz on a 192 kHz converter.
- ORBGRAND, BICM-ID, decision-directed channel estimation, VCM, and adaptive
  modulation are not available on the new link layer.
- The GUI carries seven streams; the eighth is reserved.
- Stereo has been measured in software only, and no listening test has been
  made.
- Carrier offsets beyond ±N/(2·symbol length) subcarriers (±83 Hz at FFT 256
  / 48 kHz) are acquired only on a plan that states an acquisition range.
  The engine does not yet widen its receive filter by that range, so in the
  engine the range is limited by the converter filter.
- The most robust modes still give up some margin in the receiver. BPSK 1/2
  sent four times loses 1 % of its codewords at −7.25 dB Es/N0 at the
  codec and at −6.30 dB through the whole receiver; BPSK on the rate-1/4
  code at −4.79 dB and −4.37 dB. About 0.5 % of streams at −6 to −5 dB miss
  their first preamble.
- With AFC off, a sample-clock offset leaves an EVM floor set by the pilot
  smoothing lag: at ±100 ppm the worst symbol measures −26.8 dB at FFT 512
  and −21.6 dB at FFT 1024 / 40 kHz.
- The factory presets carry little audio at their most robust settings
  (Emergency and Robust cannot sustain 6 kb/s Opus in real time).
