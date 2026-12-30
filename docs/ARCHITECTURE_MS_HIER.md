# Stereo on Two Layers: Architecture

## Idea

A stereo program is split into Mid = (L + R)/2 and Side = (L − R)/2. In a
layered mode the Mid goes on a strong layer and the Side on a weak layer of the
same cells. A listener with a weak signal keeps the whole program in mono, with a
width made from the Mid. A listener with a stronger signal hears the true stereo.
The change between the two is a crossfade without a gap.

Stereo does not depend on layers. In an ordinary mode, music goes as Opus stereo
and voice as a Mid and a Side packet.

## How a stream is sent

| Mode | Content | Form |
|---|---|---|
| Ordinary | music | Opus stereo from 24 kb/s (28 kb/s with 10 ms packets), mono below |
| Ordinary | voice | Mid and Side, half of the rate each, from 16 kb/s, mono below |
| Layered | either | Mid on the strong layer, Side on the weak one, from 6 kb/s of Side rate |

A stream already in stereo stays there down to 2 kb/s under its limit. Voice
uses the pair because Opus stereo with in-band FEC keeps two people who talk at
once only 1 to 3 dB apart up to 48 kb/s, where the pair keeps 27 to 30 dB. `include/stereo_form.hpp` holds the rule.

The Mid encoder is the one a mono stream has. The Side has the same packet
duration and content type, constant bit rate, DTX, and no FEC or DRED. A silent
Side is sent as a one-byte marker.

In a layered mode, all enabled streams share the strong layer by weight (mono
streams whole, stereo streams as their Mid), and the stereo streams' Sides share
the weak layer by the same weights.

## Layers

Each layer is an ordinary QPSK codeword stream with its own code, interleaving,
and CRCs. The two are joined cell by cell into 16 points (`layer_cells.hpp`).
The ratio alpha, 1 or 2, sets how much of the power the strong layer gets. The
receiver takes max-log soft values for each layer from the same cell and decodes
the two independently.

There are twelve layered modes. Each pair of code rates exists with alpha 2 (even
mode number) and alpha 1 (odd). The needed signal is the Es/N0 in white noise at
which a layer loses 1 % of its codewords.

| Modes | Code rate, Mid + Side | Mid needs, alpha 2 / 1 | Side needs, alpha 2 / 1 |
|---|---|---|---|
| 52, 53 | 1/4 + 1/4 | −1.0 / 0.0 dB | 8.2 / 5.4 dB |
| 54, 55 | 1/3 + 1/3 | 0.3 / 1.4 dB | 9.4 / 6.5 dB |
| 56, 57 | 1/2 + 1/3 | 2.9 / 4.5 dB | 9.5 / 6.7 dB |
| 58, 59 | 2/3 + 1/2 | 5.2 / 7.6 dB | 11.7 / 8.7 dB |
| 60, 61 | 2/3 + 2/3 | 5.2 / 7.6 dB | 13.7 / 10.6 dB |
| 62, 63 | 3/4 + 2/3 | 6.6 / 9.3 dB | 13.7 / 10.6 dB |

Against a uniform QPSK mode at the Mid's code rate, the second layer costs a mono
listener 0.8 to 2.0 dB at alpha 2 and 1.8 to 4.7 dB at alpha 1. Alpha 1 brings
the Side in about 3 dB earlier.

Net rates in kb/s, Mid + Side, packet headers included, for the setting the
program starts with, a wide one, and the TX panel's channel list,
with one preamble per superframe (the default):

| Channel | 52, 53 | 54, 55 | 56, 57 | 58, 59 | 60, 61 | 62, 63 |
|---|---|---|---|---|---|---|
| Start setting, 4 to 20 kHz on a 48 kHz card | (5.4 + 5.4) | (7.3 + 7.3) | (9.9 + 7.3) | 13.8 + 9.9 | 13.8 + 13.8 | 15.7 + 13.8 |
| Stereo Music, 40 kHz wide on a 96 kHz card | 13.8 + 13.8 | 18.9 + 18.9 | 25.4 + 18.9 | 35.5 + 25.4 | 35.5 + 35.5 | 40.4 + 35.5 |
| SCA Super-Wide | 12.0 + 12.0 | 16.4 + 16.4 | 22.0 + 16.4 | 30.8 + 22.0 | 30.8 + 30.8 | 35.1 + 30.8 |
| SCA FCC limit, 61 to 99 kHz | 13.1 + 13.1 | 17.9 + 17.9 | 24.1 + 17.9 | 33.8 + 24.1 | 33.8 + 33.8 | 38.5 + 33.8 |
| Mono station, 20 to 99 kHz | 27.3 + 27.3 | 37.4 + 37.4 | 50.3 + 37.4 | 70.3 + 50.3 | 70.3 + 70.3 | 80.1 + 70.3 |
| Wide 0.3 to 23.7 kHz | 8.1 + 8.1 | 11.1 + 11.1 | 15.0 + 11.1 | 20.9 + 15.0 | 20.9 + 20.9 | 23.8 + 20.9 |
| L+R Mono | (5.0 + 5.0) | (6.8 + 6.8) | (9.2 + 6.8) | 12.9 + 9.2 | 12.9 + 12.9 | 14.7 + 12.9 |
| SCA 67 or 90.5 kHz, 10 kHz wide | (3.6 + 3.6) | (5.0 + 5.0) | (6.7 + 5.0) | (9.4 + 6.7) | 9.4 + 9.4 | 10.7 + 9.4 |
| SCA 67 kHz, 7.5 kHz wide | (2.5 + 2.5) | (3.5 + 3.5) | (4.7 + 3.5) | (6.5 + 4.7) | (6.5 + 6.5) | (7.4 + 6.5) |
| SCA 92 kHz, 7 kHz wide | (2.3 + 2.3) | (3.2 + 3.2) | (4.2 + 3.2) | (5.9 + 4.2) | (5.9 + 5.9) | (6.8 + 5.9) |
| HF Narrowband, 3 kHz | (1.0 + 1.0) | (1.4 + 1.4) | (1.8 + 1.4) | (2.6 + 1.8) | (2.6 + 2.6) | (2.9 + 2.6) |

Voice in stereo needs at least 7.7 kb/s in each layer. Rates in parentheses fall
short of that. A 2.3 kHz SSB channel cannot carry stereo on two layers.

## Pairing

Every packet header has two flag bits. In an ordinary mode they name the packet:
ordinary, Mid, or Side. The Side of a frame is sent just before its Mid, so the
receiver waits for nothing. In a layered mode both layers carry, for pair number
n, entry n mod 64 of a fixed sequence (`packet_role.hpp`). Three packets in a row
fix n mod 64, and the container count settles the rest (`layer_pairing.hpp`). A
Side whose number is not certain is not used. A stream whose flags stay zero is
an ordinary stream.

## The hold

The weak layer's Side can complete after its Mid. A receiver on a plan that
declares a layered mode therefore holds every stream back, from its first packet,
by one interleaving unit of the plan in whole frames, plus one packet
(`pairHoldPackets()`). The figure is the same for all twelve modes, so a change
between them does not move the audio. A plan without layered modes holds nothing.
A receiver that meets a layered mode its plan did not declare starts the hold
then, with one concealed gap. A Side that comes after its Mid has played is
counted and dropped.

## Confidence and crossfade

The receiver makes a second Side from the Mid (`SideReconstructor`), matched in
level to the received one, and mixes the two with equal power:

    S = sin(w π/2) · S_received + g · cos(w π/2) · S_synthesized
    L = M + S,  R = M − S

The weight w follows the confidence in the received Side, which comes from the
weak layer decoder's mean posterior magnitude over its last eight codewords,
scaled for each code rate. It falls in at most 20 ms and rises in at most 50 ms
from one end to the other. A Side that passed its CRC is exact. Confidence says
how close the weak layer is to failing. An ordinary mono program is never
widened.

Each stream reads as Mono, Stereo, Part stereo, or Mono (width synthesized).

## Loss, weak signal, and mode changes

- At tune-in, a codeword of either layer that decodes confirms the lock. From
  then on lock, "Signal found, too weak", and mode tracking follow the strong
  layer only.
- When fewer than half of the weak layer's codewords of the last 2 s decode, the
  receiver reports that the signal is too weak for stereo. The report clears when
  9 in 10 decode over 8 s. The program plays on.
- A lost Mid is concealed by Opus, from its in-band FEC or DRED where it has
  some. A lost Side is replaced by the synthesized one.
- A change of mode is announced to listeners on the screen, with the time left,
  and takes effect after one to two superframes (14 to 28 s on the default plan).
  Nothing is added to the sound. No Mid is lost. A sender changing to a slower
  weak layer drops the Sides that would arrive too late. A listener who misses
  the announcement loses about as much as at a change between ordinary modes.

## Setting it up

- **Window:** the **Stereo…** button beside the Modulation box opens **Stereo on
  Two Layers**. The **Mid layer** and **Side layer** readouts show the two
  layers. Each stream is set to Mono or Stereo in the Streams panel.
- **Command line:** `gw_encode` and `gw_modem` take `--stereo auto|mono|opus|ms`,
  `--layers <mid rate>+<side rate>`, `--alpha 1|2`, `--mid-bps`, and
  `--side-bps`. `gw_decode` takes `--side received|blend`.
- **Configuration file:** a carrier's entry, or a preset's, holds
  `"layers": {"mid_rate": "2/3", "side_rate": "1/2", "ratio": 2}`.

## Measured

Through two engines, voice at 11.6 + 11.6 kb/s on the default channel keeps 27 to
30 dB between left and right, and music at 32.4 + 32.4 kb/s in a 40 kHz channel
keeps 42 dB (rates of the audio alone). All figures on this page are from simulation and software loopback.

## Where the code is

`link_modes.hpp` (modes), `air_stream.hpp` (layered streams), `carrier_link.hpp`
(rates and the hold), `stereo_encoder.hpp`, `stereo_decoder.hpp`, and
`stereo_pair.hpp` (audio).
