# Chiptune Box

A generative music box for the RP2040-Zero. It composes music forever, with no recordings or stored songs: every key, tempo, chord progression and melody is made up live on the chip.

Twelve styles: Arcade, Ambient, Night Drive, Music Box, Deep Drone, Dungeon, Jazz, Classical, Country, Pop, Celtic and Lofi. An auto mode gambles on a new style every few minutes.

## Listen

Renders of the same engine (the first 100 seconds of each style) are in [`previews/`](previews/).

## Repository layout

```
README.md
LICENSE
chiptune_box_encoder/chiptune_box_encoder.ino   encoder build (recommended)
chiptune_box_button/chiptune_box_button.ino     one-button build
previews/                                       12 MP3 renders, one per style
```

## Pick a build

The two sketches share the same music engine and differ only in the controls. Open one folder in the Arduino IDE and upload it.

| Folder | Controls | Wiring |
|---|---|---|
| [`chiptune_box_encoder`](chiptune_box_encoder/) | Rotary encoder with a push switch | KY-040: CLK to GP2, DT to GP3, SW to GP4 |
| [`chiptune_box_button`](chiptune_box_button/) | One push button | Button from GP4 to GND |

### Encoder build

- Turn: pick a style (stops auto mode).
- Hold the button and turn: volume.
- Short press: a new song in this style.
- Long press (about a second, acts when you let go): back to auto mode.

### One-button build

- 1 click: a new song in this style.
- 2 clicks: next style.
- 3 clicks: back to auto mode.
- Hold: volume. It ramps while you hold, and each new hold goes the other way.

### Both builds

- The volume is remembered. It is saved to flash 3 seconds after the last change and restored at power-up, so it is not reset each time. A saved level of 0 starts at 16 so the box never looks dead.
- USB serial monitor at 115200: `1`-`9` and `0` pick a style, `c` Celtic, `l` Lofi, `n` next, `a` auto, `r` re-roll, `+`/`-` volume, `f` fuller sound on/off, `p` status (CPU load, underruns), `?` help.

## How it works

- Each tune picks a random key, tempo, scale and chord progression within the limits of its style.
- Most styles follow a song form: intro, verses, choruses and a bridge, with a last chorus lifted up a step. The chorus replays one hook note for note.
- The melody grows from a short motif built on rhythm cells and contour rules (steps, leaps that recover, phrases that resolve). Chords are voice-led, sections end on a dominant turnaround, and the IV chord sometimes turns minor.
- Bass, drums, chords, arpeggio and lead come in and out as layers, with fills, breakdowns, ghost notes and slow volume swells. Notes get a light timing humanization.
- The synth runs at 44.1 kHz stereo: band-limited saw and pulse oscillators, plucked strings (Karplus-Strong with body resonance), FM electric piano, per-voice filters, detuned unison, sub-bass, chorus, reverb and light saturation.
- If the CPU gets close to its limit it lightens itself (no chorus, then no reverb) instead of crackling.

## Hardware

- Waveshare RP2040-Zero (any RP2040 board should work with pin changes
