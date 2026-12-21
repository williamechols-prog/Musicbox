# Chiptune Box

A generative music box for the RP2040-Zero. It composes music forever, with no recordings or stored songs: every key, tempo, chord progression and melody is made up live on the chip.

Twelve styles: Arcade, Ambient, Night Drive, Music Box, Deep Drone, Dungeon, Jazz, Classical, Country, Pop, Celtic and Lofi. An auto mode gambles on a new style every few minutes.

## How it works

- Each tune picks a random key, tempo, scale and chord progression within the limits of its style.
- Most styles follow a song form: intro, verses, choruses and a bridge, with a last chorus lifted up a step. The chorus replays one hook note for note.
- The melody grows from a short motif built on rhythm cells and contour rules (steps, leaps that recover, phrases that resolve). Chords are voice-led, sections end on a dominant turnaround, and the IV chord sometimes turns minor.
- Drums use soft noise and per-style kits; basses reach down low. Notes get a light timing humanization.
- Bass, drums, chords, arpeggio and lead come in and out as layers. There are drum fills, breakdowns with a crash, ghost notes and slow volume swells.
- The synth runs at 44.1 kHz stereo: band-limited saw and pulse oscillators, plucked strings (Karplus-Strong with body resonance), FM electric piano, per-voice filters, detuned unison, sub-bass, chorus, reverb and light saturation.
- If the CPU gets close to its limit it lightens itself (no chorus, then no reverb) instead of crackling.

## Hardware

- Waveshare RP2040-Zero (any RP2040 board should work with pin changes)
- Audio out: PWM on GP14 through an RC filter to an amp, and/or S/PDIF on GP10 to a TOSLINK transmitter module (or coax through 430 ohm and 100 nF)
- Optional rotary encoder (KY-040): CLK to GP2, DT to GP3, SW to GP4

The wiring details are in the header comment of the sketch.

## Build

1. Install the Raspberry Pi Pico/RP2040 core by Earle Philhower in the Arduino IDE.
2. Select the board "Waveshare RP2040 Zero" at 133 MHz.
3. Open `chiptune_box/chiptune_box.ino` and upload.

## Controls

- Encoder: turn to pick a style, short press to re-roll, long press for auto mode.
- USB serial monitor at 115200: `1`-`9` and `0` pick a style, `c` Celtic, `l` Lofi, `n` next, `a` auto, `r` re-roll, `+`/`-` volume, `f` fuller sound on/off, `p` status (CPU load, underruns), `?` help.

## Previews

Rendered by a host build of the same engine, in `previews/`.

## Status

v5. Tested in simulation (S/PDIF decode, clipping, cycle budget on a Cortex-M0+ emulator) and on a real board. Newer changes are tuned by ear, so expect to adjust style levels and tones.

## License

MIT
