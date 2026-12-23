/**
 * @file help_dialog.cpp
 */
#include "help_dialog.hpp"
#include "../style.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTabWidget>
#include <QTextBrowser>
#include <QPushButton>
#include <QLabel>

namespace gw {

HelpDialog::HelpDialog(QWidget* parent) : QDialog(parent) {
    setWindowTitle("Groundwave — Help");
    setMinimumSize(820, 620);
    buildUi();
}

void HelpDialog::showTab(int index) {
    if (tabs_ && index >= 0 && index < tabs_->count()) {
        tabs_->setCurrentIndex(index);
    }
}

void HelpDialog::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(20, 18, 20, 16);
    root->setSpacing(14);

    auto* title = new QLabel("Groundwave Help");
    // The title sits on the dialog ground, so it takes the theme's text
    // colour; the document panes below are a deliberately dark reading
    // surface in both themes and carry their own colours.
    title->setStyleSheet(
        QString("font-size: 22px; font-weight: 300; color: %1; "
                "letter-spacing: 0.5px;").arg(style::textMain().name()));
    root->addWidget(title);

    tabs_ = new QTabWidget(this);
    tabs_->setDocumentMode(true);
    tabs_->addTab(makeBrowser(guideHtml()),           "User Guide");
    tabs_->addTab(makeBrowser(conceptsHtml()),        "RF / DSP Concepts");
    tabs_->addTab(makeBrowser(shortcutsHtml()),       "Keyboard Shortcuts");
    tabs_->addTab(makeBrowser(troubleshootingHtml()), "Troubleshooting");
    tabs_->addTab(makeBrowser(aboutHtml()),           "About");
    root->addWidget(tabs_, 1);

    auto* button_row = new QHBoxLayout;
    button_row->addStretch();
    auto* close_btn = new QPushButton("Close");
    close_btn->setFixedWidth(90);
    connect(close_btn, &QPushButton::clicked, this, &QDialog::close);
    button_row->addWidget(close_btn);
    root->addLayout(button_row);
}

QTextBrowser* HelpDialog::makeBrowser(const QString& html) {
    auto* tb = new QTextBrowser();
    tb->setOpenExternalLinks(true);
    tb->setStyleSheet(
        "QTextBrowser { background: #0E0E14; border: 1px solid #1C1C24; "
        "  border-radius: 8px; padding: 14px; color: #C7C7CC; "
        "  font-size: 12px; line-height: 1.55; }");
    tb->setHtml(html);
    return tb;
}

// =========================================================================
// Content
// =========================================================================

QString HelpDialog::guideHtml() const {
    return R"HTML(
<h2 style="color:#F2F2F7; font-weight:300; margin-bottom:0;">User Guide</h2>
<p style="color:#8E8E93;">A 5-minute orientation. Skim the headings; read what you need.</p>

<p>Groundwave carries digital audio — several Opus-coded stereo programs
at once — in the <b>SCA subcarrier</b> space of an FM broadcast signal,
the spare room above the stereo and RDS subcarriers (classically 67 and
92 kHz). You configure the waveform here and watch it decode in loopback
before feeding it to a transmitter. The waveform is band-agnostic, so it
also drives a soundcard or any audio-bandwidth link. See the
<b>RF / DSP Concepts</b> tab for what SCA is.</p>

<h3 style="color:#0099FF;">1. The first time you run Groundwave</h3>
<p>The application opens in <b>software loopback</b> mode by default. The
transmitter encodes audio into an OFDM signal; the receiver decodes the
same signal back to audio — entirely inside the software, with no
soundcard or radio involved. This lets you see every part of the chain
working before connecting real hardware.</p>
<p>Press <b>F5</b> (or click <code>TX</code> in the TX panel) to enable
transmission. The waterfall fills with a colored signal, the
constellation widget populates, and the InfoPanel shows live bitrate.</p>

<h3 style="color:#0099FF;">2. Picking a Preset</h3>
<p>The <b>Ctrl+1</b>–<b>Ctrl+8</b> keys load the 8 built-in presets
(preset slot <i>N</i> = <b>Ctrl+(N+1)</b>). Each preset chooses a
complete modem configuration (modulation, FEC, FFT, sample rate,
center frequency):</p>
<ul>
  <li><b>Ctrl+1 — Robust:</b> BPSK / Rate 1/4 — survives noisy channels but
      carries little audio</li>
  <li><b>Ctrl+2 — Standard:</b> QPSK / Rate 1/2 — balanced default</li>
  <li><b>Ctrl+3 — HD Audio:</b> 16-QAM / Rate 3/4 — clean stereo at moderate SNR</li>
  <li><b>Ctrl+4 — High Capacity:</b> 64-QAM / Rate 4/5 — needs good SNR</li>
  <li><b>Ctrl+5 — Ultra HD:</b> 256-QAM / Rate 8/9 — wide channel, premium audio</li>
  <li><b>Ctrl+6 — Broadcast Studio:</b> 1024-QAM, 192 kHz SR — top quality, top SNR</li>
  <li><b>Ctrl+7 — Emergency:</b> BPSK, 1/4, 6 kHz wide, for last-resort robustness.
      It carries about 830 bit/s of data, too little for live audio, and a
      receiver takes about 3.5 to 5 s to tune in to a clean signal</li>
  <li><b>Ctrl+8 — Custom:</b> empty slot, save your own via Presets → Manage Presets…</li>
</ul>

<h3 style="color:#0099FF;">3. Reading the Status</h3>
<p>The <b>Status</b> dock on the right shows live RX measurements:</p>
<ul>
  <li><b>Status line</b>: Searching..., Signal found, acquiring..., the mode,
      or Signal found, too weak (see Concepts).</li>
  <li><b>SNR / EVM / BER</b> — signal quality from best to most
      revealing of trouble.</li>
  <li><b>Active / Data / Pilot subcarriers</b> — derived from your
      OFDM configuration.</li>
  <li><b>Spectral Efficiency</b> — bits per second per hertz of
      occupied bandwidth.</li>
  <li><b>Hierarchical Layers</b> — only shown when hierarchical
      modulation is on; see Concepts.</li>
</ul>

<h3 style="color:#0099FF;">4. Adding Multi-Stream Audio</h3>
<p>Open the <b>Streams + Scope</b> dock at the bottom. Each row
configures one of 8 independent audio streams. Enable a stream, set its
bitrate, pick a source (Test Tone / Silence / Mic / File), and the
engine starts carrying that stream over the modem.</p>
<p>Each enabled stream's decoded audio is routed to its own output
channel of the playback device. On a stereo speaker (2 channels),
streams 0–7 wrap modulo-2 into L/R with soft clipping. On a
multi-channel virtual cable (VB-CABLE 16ch, VoiceMeeter), you get
true 1-to-1 routing.</p>

<h3 style="color:#0099FF;">5. Going Live: Hardware Audio</h3>
<p>Open <b>Engine → Audio Devices…</b>. Pick a Playback device (where
the modulated TX signal goes — typically a virtual audio cable feeding
your FM exciter) and a Capture device (where the RX signal comes
back). Tick <b>Enable Hardware Audio</b> and click <b>Apply</b>.</p>
<p>The TX/RX path now traverses real audio hardware; loopback is
disabled. The InfoPanel still shows live status; the SNR readout
reflects the actual channel quality.</p>

<h3 style="color:#0099FF;">6. Persistence</h3>
<p><b>File → Save Config…</b> writes the entire app state (presets,
streams, alarm thresholds, current modcod, hierarchical settings) to a
JSON file. <b>Load Config…</b> restores it. Use this to keep
per-installation configurations or to share a setup with a remote site.</p>
)HTML";
}

QString HelpDialog::conceptsHtml() const {
    return R"HTML(
<h2 style="color:#F2F2F7; font-weight:300; margin-bottom:0;">RF / DSP Concepts</h2>
<p style="color:#8E8E93;">What every term in the GUI means, in plain
language.</p>

<h3 style="color:#0099FF;">FM SCA (Subsidiary Carrier)</h3>
<p>An FM broadcast signal has spare room above its stereo (38 kHz) and
RDS (57 kHz) subcarriers — the <b>SCA</b> region, classically at
<b>67 kHz</b> and <b>92 kHz</b>. Analog SCA puts one narrowband mono
channel there (reading services, background music, ethnic programming);
Groundwave puts a coded OFDM waveform there instead, carrying several
Opus stereo programs with error correction. <i>Center Frequency</i>
places the signal on the subcarrier — reaching 67 kHz needs the
192 kHz-sample-rate preset, since Nyquist must clear the subcarrier.
<i>Signal Bandwidth</i> sets how wide it sits (~25–36 kHz is realistic),
and the <b>FCC §73.319 mask</b> overlay (View menu) shows the emission
limit it has to live within. This is the use case Groundwave was built
for; the waveform is otherwise band-agnostic.</p>

<h3 style="color:#0099FF;">OFDM</h3>
<p><b>Orthogonal Frequency-Division Multiplexing.</b> Splits the
available bandwidth into many narrow subcarriers, each carrying a small
piece of the data. Tolerates multipath much better than a single wide
carrier. <i>FFT size</i> is the number of subcarriers; larger FFT means
narrower subcarriers (finer frequency resolution) but longer symbol
duration.</p>

<h3 style="color:#0099FF;">Cyclic Prefix (CP)</h3>
<p>A copy of the end of each OFDM symbol prepended to its front. Acts
as a guard interval against multipath delay spread — as long as
echoes arrive within CP duration, they don't cause inter-symbol
interference. CP fractions in this app: 1/4 (heavy multipath), 1/8
(default), 1/16, 1/32 (clean channels).</p>

<h3 style="color:#0099FF;">Modulation (Constellation)</h3>
<p>How many bits each subcarrier carries per symbol period. Higher
order = more bits but needs higher SNR. Required Es/N0 at FEC rate 1/2
(the modem's threshold model, frame error rate 1e-2 on AWGN; the Link
Budget panel shows it for every rate):</p>
<table style="margin-left:18px; color:#C7C7CC;">
<tr><td><b>BPSK</b></td><td>1 bit/sym</td><td>~0.3 dB</td></tr>
<tr><td><b>QPSK</b></td><td>2 bits/sym</td><td>~3.3 dB</td></tr>
<tr><td><b>16-QAM</b></td><td>4 bits/sym</td><td>~8.4 dB</td></tr>
<tr><td><b>64-QAM</b></td><td>6 bits/sym</td><td>~13.1 dB</td></tr>
<tr><td><b>256-QAM</b></td><td>8 bits/sym</td><td>~17.6 dB</td></tr>
<tr><td><b>1024-QAM</b></td><td>10 bits/sym</td><td>~21.7 dB</td></tr>
<tr><td><b>4096-QAM</b></td><td>12 bits/sym</td><td>~25.6 dB</td></tr>
</table>

<h3 style="color:#0099FF;">FEC (Forward Error Correction)</h3>
<p><b>LDPC</b> (Low-Density Parity-Check) codes add redundant bits so the
receiver can fix bit errors. <i>Code rate</i> = info / total bits. Lower
rate = stronger protection at the cost of throughput:</p>
<ul>
  <li><b>Rate 1/4</b> — strongest, suitable for very weak channels</li>
  <li><b>Rate 1/2</b> — balanced default</li>
  <li><b>Rate 9/10</b> — least redundancy, needs a clean channel</li>
</ul>
<p>An <b>outer Reed-Solomon</b> code wraps the LDPC payload of the modes the
mode table gives one, to mop up residual byte errors in the LDPC waterfall
region: 16 parity bytes per RS codeword, with a payload over 255 bytes
split into two byte-interleaved codewords. The Info panel's <b>Engine</b>
section shows the outer code of the mode on the air.</p>
<p>The receive decoder is <b>layered min-sum belief propagation</b>.
ORBGRAND is opt-in (Engine menu) and only used where its query budget
covers the code; elsewhere the engine refuses it and says why.</p>

<h3 style="color:#0099FF;">Hierarchical Modulation</h3>
<p>A single QAM constellation that encodes <b>two</b> bit streams with
different protection:</p>
<ul>
  <li>The <b>HP (High Priority)</b> layer carries the most important
      bits, robust to noise.</li>
  <li>The <b>LP (Low Priority)</b> layer carries enhancement bits,
      requires higher SNR.</li>
</ul>
<p>The parameter <b>α</b> spaces the HP clusters apart: α = 1 is
uniform QAM (no hierarchy), and larger α makes the HP layer decode at a
lower SNR while the LP layer needs a higher one. α is not itself the
HP/LP distance ratio the DVB-T literature quotes: on an axis carrying
M<sub>LP</sub> LP levels the realised ratio is (α − 1)·M<sub>LP</sub> + 1.
The Hierarchical dialog shows the realised ratio next to α.</p>
<p>This app pairs HP/LP with <b>Mid/Side</b> stereo:</p>
<ul>
  <li><b>Mid</b> (stream 0) rides HP — survives even at marginal SNR.</li>
  <li><b>Side</b> (stream 1) rides LP — drops out first under stress.</li>
</ul>
<p>When LP is failing, the receiver synthesizes a plausible Side from
the decoded Mid (all-pass-cascade decorrelator with smooth
LLR-confidence-driven crossfade), so the stereo image degrades
gracefully to a coherent decorrelated-stereo before going mono.</p>

<h3 style="color:#0099FF;">AMC and VCM</h3>
<p><b>Adaptive Modulation and Coding</b> (AMC): the receiver measures
SNR and the transmitter chooses the most-throughput ModCod that
still decodes reliably. <b>Variable Coding and Modulation</b> (VCM): a
fixed schedule that cycles through multiple ModCods within a
superframe, useful for broadcasts that need both robust and
high-throughput slots in the same channel.</p>

<h3 style="color:#0099FF;">PAPR Reduction</h3>
<p>OFDM signals have <b>P</b>eak-to-<b>A</b>verage <b>P</b>ower
<b>R</b>atio of 8–13 dB. High PAPR drives FM exciters or RF
amplifiers into nonlinear behavior, creating out-of-band emissions.
<i>Tone Reservation</i> reserves a few guard subcarriers and fills
them with kernel-shifted tones that null large time-domain peaks.</p>

<h3 style="color:#0099FF;">AFC, AGC, Squelch</h3>
<ul>
  <li><b>AFC</b> (Automatic Frequency Correction): a 2nd-order PLL
      tracks small residual carrier offset; an SRO estimator tracks
      sample-clock drift in PPM.</li>
  <li><b>AGC</b> (Automatic Gain Control): level control only. It
      scales the RX input toward a target RMS, changing gain once per
      OFDM-symbol-sized block by at most 0.5 dB per step (default), and it is
      locked once a frame is acquired (unlocked again on loss of lock),
      so it never modulates the gain inside a frame. <i>Attack</i> /
      <i>Release</i> set how fast it follows while unlocked.</li>
  <li><b>Squelch</b>: watches the raw input level ahead of the AGC and
      mutes RX while it is quiet, with separate open and close
      thresholds (hysteresis) so it does not chatter on marginal
      signals. While the gate is shut the AGC holds its gain, so it
      cannot wind up on the idle noise floor.</li>
</ul>

<h3 style="color:#0099FF;">Receive status line</h3>
<p>The status bar, the RX panel, and the Info panel (carrier 2) show one of
four lines:</p>
<ul>
  <li><b>Searching...</b> no signal has been recognized yet.</li>
  <li><b>Signal found, acquiring...</b> a station's preamble and pilots have
      been read and the receiver is tuning in. Wait.</li>
  <li>The mode, for example <b>QPSK 1/2</b> (constellation and code rate): the
      station is being received.</li>
  <li><b>Signal found, too weak</b>: the receiver is locked on the station,
      but too few codewords decode to hear it. Improve the antenna or the
      level.</li>
</ul>
<p>SNR, EVM, MER, and the frequency and clock offsets show a dash while the
receiver has no lock. The EVM also shows a dash until the first codeword of a
lock has decoded.</p>
)HTML";
}

QString HelpDialog::shortcutsHtml() const {
    return R"HTML(
<h2 style="color:#F2F2F7; font-weight:300; margin-bottom:0;">Keyboard Shortcuts</h2>
<p style="color:#8E8E93;">All single-key and Ctrl-combination shortcuts.</p>

<h3 style="color:#0099FF;">Preset Selection</h3>
<p style="color:#8E8E93;">Preset slot <i>N</i> = <b>Ctrl+(N+1)</b>.</p>
<table cellpadding="6">
<tr><td><code style="color:#0099FF;">Ctrl+1</code></td><td>Robust (BPSK, 1/4)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+2</code></td><td>Standard (QPSK, 1/2)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+3</code></td><td>HD Audio (16-QAM, 3/4)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+4</code></td><td>High Capacity (64-QAM, 4/5)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+5</code></td><td>Ultra HD (256-QAM, 8/9)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+6</code></td><td>Broadcast Studio (1024-QAM, 9/10)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+7</code></td><td>Emergency (BPSK, 1/4)</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+8</code></td><td>Custom (user-defined; empty by default)</td></tr>
</table>

<h3 style="color:#0099FF;">Transmit / Receive Control</h3>
<table cellpadding="6">
<tr><td><code style="color:#0099FF;">F5</code></td><td>Toggle TX on/off</td></tr>
<tr><td><code style="color:#0099FF;">F9</code></td><td>Start engine</td></tr>
<tr><td><code style="color:#0099FF;">F10</code></td><td>Stop engine</td></tr>
</table>

<h3 style="color:#0099FF;">File / Export</h3>
<table cellpadding="6">
<tr><td><code style="color:#0099FF;">Ctrl+S</code></td><td>Save configuration to JSON</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+O</code></td><td>Load configuration from JSON</td></tr>
<tr><td><code style="color:#0099FF;">Ctrl+E</code></td><td>Export spectrum to PNG</td></tr>
</table>

<h3 style="color:#0099FF;">Help</h3>
<table cellpadding="6">
<tr><td><code style="color:#0099FF;">F1</code></td><td>Open this Help dialog</td></tr>
</table>
<p style="color:#8E8E93;">Theme (Light / Dark), spectrum display options,
and <b>Operate mode</b> (hides the engineering panels) are on the
<b>View</b> menu; Operate mode is also on the toolbar. Device and
hierarchical configuration open as floating palettes — the app keeps
running while they're up.</p>

<h3 style="color:#0099FF;">Spectrum Widget</h3>
<table cellpadding="6">
<tr><td>Drag band lines</td><td>Retune: center line moves Fc, either edge resizes the bandwidth (engine retunes on release)</td></tr>
<tr><td>Hover</td><td>Frequency + level readout under the pointer</td></tr>
<tr><td>Click</td><td>Place primary cursor (frequency readout)</td></tr>
<tr><td>Shift + click</td><td>Place delta cursor (Δf readout)</td></tr>
<tr><td>Right-drag</td><td>Box-zoom the frequency axis</td></tr>
<tr><td>Ctrl + wheel</td><td>Zoom the frequency axis about the pointer</td></tr>
<tr><td>Middle / Ctrl-drag</td><td>Pan the zoomed frequency window</td></tr>
<tr><td>Mouse wheel</td><td>Zoom the dB (amplitude) range; disables auto-range</td></tr>
<tr><td>Double-click</td><td>Full frequency span + re-enable auto-range</td></tr>
<tr><td>View menu</td><td>Cursors, FCC mask, peak hold, averaging, colormap, auto-range</td></tr>
</table>

<h3 style="color:#0099FF;">Constellation Widget</h3>
<table cellpadding="6">
<tr><td>Click</td><td>Toggle EVM-detail mode (per-symbol error magnitude)</td></tr>
</table>
)HTML";
}

QString HelpDialog::troubleshootingHtml() const {
    return R"HTML(
<h2 style="color:#F2F2F7; font-weight:300; margin-bottom:0;">Troubleshooting</h2>
<p style="color:#8E8E93;">Common problems and the fix for each.</p>

<h3 style="color:#0099FF;">"Searching..." right after enabling TX</h3>
<p>Wait a few seconds. The receiver tunes in at a preamble, which the plan
sends at a regular interval, and then reads the mode from the pilots. The line
goes from <b>Searching...</b> to <b>Signal found, acquiring...</b> to the mode.
Narrow plans take longer.</p>
<p>If it persists: open Tuning panel and check <b>AFC enabled</b>. If
you're in HW audio mode, verify the playback and capture devices
actually carry signal — try setting both to the same loopback device.</p>
<p>If a selected device is missing when the engine starts, it does
<b>not</b> fall back to another device (the default output is usually
the speakers); it stays in software loopback and says so in the status
bar and in the Info panel's last engine notice.</p>

<h3 style="color:#0099FF;">"Hardware audio failed to start"</h3>
<p>Two common causes:</p>
<ul>
  <li>The chosen device is exclusively held by another application.
      Close everything else using audio and retry.</li>
  <li>The device doesn't support mono. The app falls back to (1,1),
      (2,1), (1,2), (2,2), and (0,0) automatically — but a virtual
      cable with hard channel requirements may still refuse. Try a
      different device.</li>
</ul>

<h3 style="color:#0099FF;">"Slow tick" messages in the log</h3>
<p>The engine logs <code>[engine] slow tick: TX=X RX=Y total=N ms</code>
whenever a tick's TX and RX work together exceed 25 ms. If you're seeing this constantly with
QAM-256 or higher at FFT ≥ 1024:</p>
<ul>
  <li>Drop FFT size to 512 if you don't need the spectral efficiency.</li>
  <li>Leave ORBGRAND and BICM-ID off (Engine menu): both add decoding
      work on top of the layered min-sum decoder, which already stops at
      25 iterations per codeword.</li>
</ul>

<h3 style="color:#0099FF;">Audio sounds distorted / glitchy</h3>
<p>Check the TX meter for clipping (red bar at top). Reduce TX gain.</p>
<p>Open the Tuning panel and look at <b>AGC Ripple</b>. If &gt; 6 dB
the AGC is pumping — increase Release time, decrease Attack, or both.</p>
<p>If only one channel is glitchy and you're in M/S hierarchical mode:
that's the LP (Side) layer dropping out under marginal SNR. The
graceful-degradation algorithm crossfades to a synthesized Side, so
glitches should not be audible — if they are, file a bug.</p>

<h3 style="color:#0099FF;">"Center freq must be &lt; Nyquist"</h3>
<p>Your Fc + BW/2 exceeds SR/2 (Nyquist). Open the TX panel and either
lower Fc, narrow BW, or raise sample rate. <b>Auto-clamp to Nyquist</b>
(checkbox under the BW slider) will do this automatically going forward.</p>

<h3 style="color:#0099FF;">Hierarchical layer status shows "FAIL" but signal is fine</h3>
<p>You may have asymmetric hierarchical modulation enabled (e.g.,
QPSK/64-QAM with a 2+4 split). The receiver handles this branch but
the M/S parallel chain only activates for symmetric splits (HP bits
= LP bits, e.g., QPSK/16-QAM with 2+2 or 16-QAM/256-QAM with 4+4).
In asymmetric modes the HP/LP frame counters are derived from the
same codeword, so they show identical confidence.</p>

<h3 style="color:#0099FF;">App crashes on startup</h3>
<p>Run from a terminal: <code>groundwave.exe 2&gt; engine.log</code> and check
<code>engine.log</code> for the panic message. Common causes: missing
Qt6 DLLs (run <code>windeployqt</code>), or Opus library mismatch
(reinstall the matching version from vcpkg).</p>

<h3 style="color:#0099FF;">"Preset file won't load" / Config file silently ignored</h3>
<p>The loader reads config files of version 2 and 3 and saves version 3
(version-2 files are migrated: their old fixed 129-tap filter lengths
become automatic). Out-of-range fields are corrected rather than
rejected, and every correction is listed in a message after loading. A
file that cannot be parsed is reported with the reason.</p>
)HTML";
}

QString HelpDialog::aboutHtml() const {
    return R"HTML(
<h2 style="color:#F2F2F7; font-weight:300; margin-bottom:0;">About Groundwave</h2>

<p style="color:#C7C7CC; font-size:13px;">
<b>Groundwave — digital voice, down to earth</b><br/>
A software-defined modem for carrying digital audio on an FM station's
<b>SCA subcarrier</b> — several Opus-coded stereo programs in the spare
subsidiary-carrier space above stereo and RDS — with the same waveform
driving a soundcard or any audio-bandwidth link. Built end-to-end in
C++17 with Qt 6 for the GUI and miniaudio + Opus for I/O.</p>

<h3 style="color:#0099FF;">Features</h3>
<ul>
  <li>OFDM with FFT 64 – 16384, CP 1/4 – 1/32</li>
  <li>Modulations BPSK through QAM-4096 (uniform and hierarchical)</li>
  <li>LDPC FEC at 11 rates from 1/4 to 9/10 with layered min-sum decoding</li>
  <li>Reed-Solomon outer code on the modes the mode table gives one (16 parity bytes per codeword, interleaved codewords)</li>
  <li>Up to 8 simultaneous Opus-coded audio streams; voice streams carry inband FEC, and the UI shows the protection each stream actually embeds</li>
  <li>Mid/Side stereo over hierarchical modulation with predictive Side reconstruction</li>
  <li>Adaptive Modulation &amp; Coding driven by measured SNR</li>
  <li>Channel estimation per carrier run, delay-compensated: Wiener (MMSE) or local pilot interpolation, chosen at every preamble</li>
  <li>PAPR reduction via tone reservation</li>
  <li>Spectral mask from guard carriers and optional CP windowing, with real-IF converter filters sized per allocation (image rejection, bounded delay spread)</li>
  <li>Decoded audio mixed to a stereo monitor (mono streams centred, Mid/Side streams to left/right)</li>
  <li>Multi-stream, virtual-audio-cable compatible</li>
</ul>

<h3 style="color:#0099FF;">Test infrastructure</h3>
<p>The ctest suite covers FEC, the OFDM chain and FFT-window tolerance,
DSP primitives, end-to-end DSP integration, LDPC matrix correctness,
Reed-Solomon error correction, the real-IF passband link (EVM floor,
narrow bands, Es/N0-calibrated decoding gates), an AWGN waterfall gate
against the threshold model, a command-line round trip at every code
rate, configuration persistence and the GUI's state logic. A separate
walker drives every GUI control with the engine running. Everything
builds warning-free at <code>/W4 /WX /permissive-</code> (MSVC) and
<code>-Wall -Wextra -Wpedantic -Werror</code> (GCC/Clang).</p>

<h3 style="color:#0099FF;">License &amp; Dependencies</h3>
<p>Qt 6 (LGPL), miniaudio (public domain), libopus (BSD), FFTW 3
(optional, GPL). Groundwave itself is MIT licensed (see LICENSE).</p>

<p style="color:#48484E; font-size:10px; margin-top:24px;">
Built )HTML" GW_BUILD_DATE R"HTML( UTC · Qt )HTML" QT_VERSION_STR R"HTML(
</p>
)HTML";
}

} // namespace gw
