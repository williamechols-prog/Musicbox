/*
  CHIPTUNE BOX  -  a generative music box for the RP2040-Zero   [encoder build: hold + turn = volume]
  ===========================================================

  It composes music forever: twelve styles (Arcade, Ambient, Night Drive, Music
  Box, Deep Drone, Dungeon, Jazz, Classical, Country, Pop, Celtic, Lofi), random keys and
  tempos, and an "auto" mode that gambles on a new style every few minutes.
  Stereo engine: detuned unison, sub-bass, chorus, reverb and a little tube
  warmth. Outputs: PWM audio (small amp / speaker) and S/PDIF (optical or coax).

  v5 changes: drums are smoother (soft noise instead of chip static, rounder
  snares, quieter hats, per-style kits and levels; Arcade keeps its chip noise);
  basses reach lower; songs now have a form (intro, verses, choruses, a bridge,
  a last chorus lifted a step) with an exact-repeat hook; chords are voice-led,
  sections end on a dominant turnaround, the IV sometimes turns minor; melodies
  follow rhythm cells and contour rules and resolve; light timing humanization.

  v4 changes: band-limited (PolyBLEP) saw and pulse oscillators, so far less
  digital fizz; per-voice filters (warm basses, soft leads and pads); three drum
  kits (hard, refined and brushes) in place of raw white-noise hats; ghost notes,
  fills every 8 bars, breakdowns with a crash, phrase endings that land on the
  chord root, call-and-response melodies and slow volume swells. PWM output is
  dithered and noise-shaped. The synth now runs from RAM, and if the CPU ever
  gets close to its limit it lightens itself (no chorus, then no reverb)
  instead of crackling.

  BOARD    Arduino IDE + "Raspberry Pi Pico/RP2040" core (Earle Philhower).
           Board: "Waveshare RP2040 Zero". CPU speed: 133 MHz (default).
           Save this file as chiptune_box/chiptune_box.ino.

  PWM OUT  GP14 ->[1k]--+--[1k]--+---||--- 10k pot --- amp input
                        |        |   10uF  (pot bottom to GND)
                      10nF     10nF  (+ side of the 10uF faces the filter)
                        |        |
                       GND      GND
           Mono (L+R mixed) by default. For stereo set PWM_STEREO 1 and build
           the same filter again from GP15 for the right channel.
           Share GND with the amp. Start with the pot turned low.

  OPTICAL  GP10 -> signal-in of a TOSLINK transmitter module (TOTX178 style),
           module VCC to 3V3 (or 5V if the module wants it), GND to GND.
  COAX     GP10 ->[430 ohm]--||-- 100nF --- RCA centre pin, RCA shield to GND.
           (roughly 0.5 V p-p into the 75 ohm input of the receiver)
           Plain 16-bit / 44.1 kHz stereo. The rate is locked to the PWM clock
           (44.11 kHz, 300 ppm fast, well inside what S/PDIF receivers accept).

  CONTROLS (all optional, it plays fine with nothing but the audio wiring)
           Rotary encoder: A = GP2, B = GP3, switch = GP4, common to GND.
             turn          pick a style (stops auto mode)
             hold + turn   volume (press and keep it down while you turn)
             short press   re-roll: new key, tempo and tune in this style
             long press    back to AUTO mode (gamble) and pick something new
                           (acts when you let go, and not if you turned the volume)
           USB serial monitor (115200):  1-9 and 0 pick a style, c Celtic, l Lofi, n next, a auto, r re-roll,
             + / - volume, f fuller-sound on/off (to hear what it adds),
             p status: CPU avg/peak, shed level, PWM and S/PDIF underruns; ? help

  If one encoder click skips two styles, change ENC_TRANSITIONS_PER_STEP to 2.
  VOLUME  is remembered: it is saved to flash 3 s after the last change and restored at power-up.
  CPU     The synthesizer runs on the RP2040's second core (USE_CORE1 1), so the
          first core is left for the outputs, the controls and USB. 'p' shows the
          average and the worst-case load. A brief peak over 100 % is harmless (a
          93 ms buffer absorbs it). Only 'underruns' above 0, or an average above
          ~85 %, mean trouble: then set FX_REVERB or FX_CHORUS to 0.
*/

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#ifdef HOST_TEST
  #include <stdio.h>
  #include <stdlib.h>
  #define __not_in_flash_func(f) f
#else
  #include <Arduino.h>
  #include "hardware/pwm.h"
  #include "hardware/clocks.h"
  #include "hardware/irq.h"
  #include <EEPROM.h>
  #include "hardware/gpio.h"
  #include "hardware/pio.h"
  #include "hardware/dma.h"
#endif

// The Arduino IDE builds with -Os by default; the synth is 25 % faster with -O2.
#pragma GCC optimize ("O2")

// ------------------------------------------------------------------ config
#define AUDIO_PIN    14            // PWM audio (left, or mono L+R)
#define AUDIO_PIN_R  15            // PWM right channel (only with PWM_STEREO 1)
#define SPDIF_PIN    10            // S/PDIF out
#define ENC_A        2
#define ENC_B        3
#define ENC_SW       4
#define ENC_TRANSITIONS_PER_STEP 4

#ifndef USE_CORE1
#define USE_CORE1    1             // synth runs on the RP2040's second core (recommended)
#endif
#ifndef ENABLE_PWM
#define ENABLE_PWM   1             // PWM audio on GP14
#endif
#ifndef ENABLE_SPDIF
#define ENABLE_SPDIF 1             // S/PDIF out on GP10
#endif
#ifndef PWM_STEREO
#define PWM_STEREO   0             // 0: GP14 = L+R   1: GP14 = L, GP15 = R
#endif
// fuller-sound features: 1 = on, 0 = off (saves CPU)
#ifndef FX_UNISON
#define FX_UNISON 1                // detuned second oscillator on lead / pads / arp
#endif
#ifndef FX_SUB
#define FX_SUB    1                // octave-down sine under the bass
#endif
#ifndef FX_CHORUS
#define FX_CHORUS 1                // stereo chorus on lead / pads / arp
#endif
#ifndef FX_REVERB
#define FX_REVERB 1                // stereo reverb
#endif
#ifndef FX_SAT
#define FX_SAT    1                // soft saturation + low shelf warmth
#endif

#define SAMPLE_RATE  44100
#define RING_SIZE    4096          // power of two
#define DLEN         16384         // delay line, power of two (max 371 ms)
#define ENVMAX       (1UL << 24)
#define NUM_STYLES   12
#define MASTER_DEFAULT 128

// voices
#define NUM_VOICES 9
#define V_LEAD  0
#define V_BASS  1
#define V_PAD0  2      // 2,3,4
#define V_KICK  5
#define V_NOISE 6      // snare noise (and the hat in the classic kit)
#define V_ARP   7
#define V_HAT   8      // hat / cymbal, and the snare's body tone in the refined kits

// The synth and composer run from RAM (__not_in_flash_func). Code fetched through the flash cache can
// stall for thousands of cycles on a cold miss (brief CPU spikes), and the compiler would otherwise
// inline these into loop1(), which lives in flash: hence noinline on renderFrame / renderBlocks.

// The Arduino IDE inserts auto-generated function prototypes above the first function, which is
// above the struct definition. Any type used in a function signature needs a forward declaration here.
struct Voice;

enum { W_PULSE, W_TRI, W_SAW, W_SINE, W_NOISE, W_FM, W_KS };   // FM: electric piano, KS: plucked string
enum { E_OFF, E_ATK, E_DEC, E_SUS, E_REL };

// arrangement layers
#define L_DRUMS 1
#define L_ARP   2
#define L_PAD   4
#define L_BASS  8
#define L_LEAD  16

#define REST 100

#ifdef HOST_TEST
static void noteLog(int voice, int midi);
#define NOTELOG(v, m) noteLog(v, m)
#else
#define NOTELOG(v, m)
#endif

// ------------------------------------------------------------------ tables
static int16_t  sineTab[1025];
static uint32_t noteInc[128];

static void initTables() {
  for (int i = 0; i <= 1024; i++)
    sineTab[i] = (int16_t)lrintf(32767.0f * sinf(6.2831853f * (float)i / 1024.0f));
  for (int n = 0; n < 128; n++) {
    double f = 440.0 * pow(2.0, (n - 69) / 12.0);
    noteInc[n] = (uint32_t)(f * 4294967296.0 / SAMPLE_RATE);
  }
}

// ------------------------------------------------------------------ random
static uint32_t rngState = 2463534242UL;
static inline uint32_t rnd() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return rngState;
}
static inline uint32_t rr(uint32_t n) {            // 0 .. n-1
  return (uint32_t)(((uint64_t)rnd() * n) >> 32);
}

// ------------------------------------------------------------------ voices
struct Voice {
  uint32_t phase, inc, tgt, phase2;
  uint32_t env, sus, atk, dec, rel;
  uint16_t duty, lfsr;
  int16_t  nout;
  uint8_t  wave, state, vol, gshift;
  uint8_t  mode2, uni, subvol;     // mode2: 0 none, 1 detuned twin, 2 sub-octave sine
  uint8_t  vib, ksi;               // vibrato depth (a shift, 0 = off); which string buffer this voice owns
  uint16_t wait;                   // samples to hold the note back (strum / roll)
  uint16_t klen, kpos, kdamp;      // plucked string: length, position, damping (256 = none)
  int16_t  kc;                     // string tuning: coefficient of the fractional-delay allpass (Q15)
  int32_t  kx, ky;                 // allpass memory
  int32_t  lp, lp2;                // filter memory (main oscillator, detuned twin)
  uint8_t  fb, fe, hp, fk;         // filter: base cutoff (255 = no filter), envelope amount, 1 = high-pass, current coefficient
  int32_t  bl1, bb1, bl2, bb2;     // guitar body: two resonators (state: low, band)
};
static Voice V[NUM_VOICES];

#define KSLEN 512
static int16_t  ksBuf[NUM_VOICES][KSLEN];   // one plucked-string delay line per voice (8 KB)
static uint8_t  ksBright = 128;             // 1..255: how bright a pluck starts (set per style)
static uint8_t  ksPick = 0;                 // 0 = off; else where the string is plucked, in 1/256 of its length (about 40 = near the bridge)
static uint8_t  noiseSoft = 1;               // 1: drum noise is smooth multi-level noise, 0: two-level chip noise
static int8_t   fltSweep = 0;               // slow filter movement added to every filtered voice
static uint8_t  ksBody = 0;                 // 0 = off; else how strongly the guitar body rings (set per style)
static int32_t  vibVal = 0;                 // shared vibrato LFO, +-32767
static uint32_t vibPh = 0;
static uint8_t fxOn = 1;           // runtime switch for the fuller sound ('f' on serial)
// Load shedding. If the synth cannot keep up it lightens itself instead of dropping out:
//   level 1: no chorus, no detuned pad twins   (saves roughly 10 % of the budget)
//   level 2: also no reverb                    (saves roughly 25 % more)
// The controller watches how much of its time budget each block of 32 samples uses.
static uint8_t  shed = 0;
static uint32_t loadAvg = 0;                   // smoothed load, Q8: 256 = the whole budget
static uint16_t shedUp = 0, shedDown = 0;
static void shedUpdate(uint32_t usedQ8) {      // call once per block
  loadAvg = (uint32_t)((int32_t)loadAvg + (((int32_t)usedQ8 - (int32_t)loadAvg + 8) >> 4));   // rounded
  if (loadAvg > 238) {                         // above ~93 % of real time
    shedDown = 0;
    if (++shedUp >= 40 && shed < 2) { shed++; shedUp = 0; }          // about 30 ms of it
  } else {
    shedUp = 0;
    if (loadAvg < 205) { if (++shedDown >= 4000 && shed > 0) { shed--; shedDown = 0; } }   // below 80 % for ~3 s
    else shedDown = 0;
  }
}

// per-voice low-pass, set by the style: base cutoff (255 = off) and how far each note's envelope opens it
static uint8_t fltBaseCfg[NUM_VOICES], fltEnvCfg[NUM_VOICES];
static void setFlt(int voice, uint8_t base, uint8_t env) { fltBaseCfg[voice] = base; fltEnvCfg[voice] = env; }

static uint32_t __not_in_flash_func(msRate)(uint32_t ms) {
  uint32_t n = (uint32_t)((uint64_t)SAMPLE_RATE * ms / 1000);
  if (n < 1) n = 1;
  uint32_t r = ENVMAX / n;
  return r ? r : 1;
}

// Karplus-Strong pluck: a burst of (softened) noise circulating in a short delay line.
static void __not_in_flash_func(ksPluck)(uint8_t i, uint32_t inc, uint16_t damp) {
  Voice &v = V[i];
  // Loop delay = L - 0.5 (the two-point average) + D (a first-order allpass), and it has to equal
  // the period P in samples. With L = floor(P) the allpass delay D = frac(P) + 0.5 stays in 0.5..1.5.
  uint32_t P256 = (uint32_t)((1ULL << 40) / inc);       // 256 * period in samples
  uint32_t L = P256 >> 8, D = (P256 & 255) + 128;       // D in 1/256 samples
  if (L > KSLEN) L = KSLEN;
  if (L < 8) L = 8;
  v.kc = (int16_t)((((int32_t)(256 - D)) << 15) / (int32_t)(256 + D));
  v.kx = 0; v.ky = 0;
  v.klen = (uint16_t)L; v.kpos = 0; v.kdamp = damp > 256 ? 256 : damp;
  float a = ksBright / 256.0f;
  int32_t gain = (int32_t)(256.0f * sqrtf((2.0f - a) / a));   // same loudness however soft the burst is
  int32_t x = 0, al = ksBright;
  int16_t *b = ksBuf[i];
  for (uint32_t k = 0; k < L; k++) {
    int32_t r = (int32_t)(rnd() >> 17) - 16384;
    x += ((r - x) * al) >> 8;
    int32_t y = (((x * gain) >> 8) * 5) >> 3;
    b[k] = (int16_t)(y > 30000 ? 30000 : (y < -30000 ? -30000 : y));
  }
  if (ksPick) {                                          // pick position: a comb that thins out the harmonics a real pick skips
    uint32_t d = (L * ksPick) >> 8;
    if (d < 1) d = 1;
    for (uint32_t k = L; k-- > d;) b[k] = (int16_t)((b[k] - b[k - d]) >> 1);
    for (uint32_t k = 0; k < d && k < L; k++) b[k] = (int16_t)(b[k] >> 1);
  }
  v.bl1 = v.bb1 = v.bl2 = v.bb2 = 0;
}

static void __not_in_flash_func(voiceStart)(uint8_t i, uint8_t wave, uint32_t inc, uint8_t vol,
                       uint16_t atkMs, uint16_t decMs, uint8_t sus8,
                       uint16_t relMs, uint16_t duty) {
  Voice &v = V[i];
  v.wave = wave; v.inc = inc; v.tgt = inc; v.gshift = 0;
  v.vol = vol; v.duty = duty;
  v.sus = (uint32_t)sus8 << 16;
  v.atk = msRate(atkMs); v.dec = msRate(decMs); v.rel = msRate(relMs);
  v.state = E_ATK;                 // envelope continues from its current level
  v.mode2 = 0;
  v.vib = 0; v.wait = 0; v.ksi = i;
  { int f = fltBaseCfg[i]; if (f != 255) { f += fltSweep; f = f < 24 ? 24 : (f > 250 ? 250 : f); } v.fb = (uint8_t)f; }
  v.fe = fltEnvCfg[i]; v.hp = 0;
  if (v.lfsr == 0) v.lfsr = 1;
  if (wave == W_KS) ksPluck(i, inc, duty);          // for a string, 'duty' is the damping
}
static inline void setUni(uint8_t i, uint8_t shift) {
#if FX_UNISON
  if (fxOn && shift) { V[i].mode2 = 1; V[i].uni = shift; }
#else
  (void)i; (void)shift;
#endif
}
static inline void setSub(uint8_t i, uint8_t vol) {
#if FX_SUB
  if (fxOn && vol) { V[i].mode2 = 2; V[i].subvol = vol; }
#else
  (void)i; (void)vol;
#endif
}
static void __not_in_flash_func(voiceOff)(uint8_t i) {
  if (V[i].state != E_OFF) V[i].state = E_REL;
}

static inline int32_t sineAt(uint32_t phase) {
  uint32_t idx = phase >> 22;
  int32_t a = sineTab[idx], b = sineTab[idx + 1];
  return a + (((b - a) * (int32_t)((phase >> 6) & 0xFFFF)) >> 16);
}

// PolyBLEP: a saw or pulse edge is a jump, and a jump has endless harmonics that fold back
// below Nyquist as inharmonic fizz. Smoothing the one sample on each side of every edge with a
// short polynomial removes most of that. d = distance from the edge in phase units, d < inc.
static inline __attribute__((always_inline)) int32_t blepB(uint32_t d, uint32_t inc) {   // (1 - d/inc)^2 in Q15
  uint32_t x = d / ((inc >> 16) + 1);                          // 0..65535
  int32_t one = 65535 - (int32_t)(x > 65535 ? 65535 : x);
  return ((one >> 1) * (one >> 1)) >> 15;
}
// p = phase relative to the edge. Only the window of one step either side of the edge needs the
// correction (a single unsigned compare tells), which is a few percent of samples at most.
static inline __attribute__((always_inline)) int32_t blepAt(uint32_t p, uint32_t inc) {
  if (p + inc >= (inc << 1)) return 0;
  if (p < inc) return -blepB(p, inc);                          // just after the edge
  return blepB(0u - p, inc);                                   // just before it
}

static inline __attribute__((always_inline)) int32_t waveAt(uint8_t wave, uint32_t phase, uint32_t duty, uint32_t inc) {
  switch (wave) {
    case W_PULSE: {
      int32_t v = ((phase >> 16) < duty) ? 32000 : -32000;
      int32_t c = blepAt(phase, inc) - blepAt(phase - (duty << 16), inc);   // rising edge at 0, falling at the duty point
      return c ? v + ((32000 * c) >> 15) : v;
    }
    case W_TRI: {
      int32_t p = (int32_t)(phase >> 16);
      return (p < 32768) ? (2 * p - 32768) : (98303 - 2 * p);
    }
    case W_SAW: {
      int32_t v = (int32_t)(phase >> 16) - 32768, c = blepAt(phase, inc);
      return c ? v - c : v;                                    // 32768 * c / 32768
    }
    default:                                     // W_SINE
      return sineAt(phase);
  }
}

// Returns the main oscillator; b2 gets the detuned twin (0 when there is none).
static inline int32_t voiceRender(Voice &v, int32_t &b2) {
  b2 = 0;
  if (v.state == E_OFF) return 0;
  if (v.wait) { v.wait--; return 0; }
  switch (v.state) {
    case E_ATK:
      v.env += v.atk;
      if (v.env >= ENVMAX) { v.env = ENVMAX - 1; v.state = E_DEC; }
      break;
    case E_DEC:
      if (v.env > v.sus + v.dec) v.env -= v.dec;
      else {
        v.env = v.sus;
        if (v.sus == 0) { v.state = E_OFF; return 0; }
        v.state = E_SUS;
      }
      break;
    case E_REL:
      if (v.env > v.rel) v.env -= v.rel;
      else { v.env = 0; v.state = E_OFF; return 0; }
      break;
    default: break;
  }
  if (v.gshift) v.inc += ((int32_t)v.tgt - (int32_t)v.inc) >> v.gshift;
  uint32_t inc = v.inc;
  if (v.vib) inc += (uint32_t)((((int32_t)(inc >> 14) * vibVal) >> (15 + v.vib)) * 16384);
  uint32_t np = v.phase + inc;
  bool carry = np < v.phase;
  v.phase = np;
  int32_t e = (int32_t)(v.env >> 9);             // 0..32767
  int32_t s;
  if (v.wave == W_NOISE) {                       // 15-bit LFSR clocked by the phase carry
    if (carry) {
      if (noiseSoft) {                           // smooth white noise: far less harsh than the two-level chip noise
        v.lfsr = (uint16_t)(v.lfsr * 25173u + 13849u);
        v.nout = (int16_t)((int16_t)v.lfsr >> 1);
      } else {
        uint16_t b = (v.lfsr ^ (v.lfsr >> 1)) & 1;
        v.lfsr = (v.lfsr >> 1) | (b << 14);
        v.nout = (v.lfsr & 1) ? 30000 : -30000;
      }
    }
    s = v.nout;
  } else if (v.wave == W_KS) {                   // plucked string: average two neighbours, a little damping
    int16_t *b = ksBuf[v.ksi];
    uint16_t p = v.kpos, n = (uint16_t)(p + 1);
    if (n >= v.klen) n = 0;
    s = b[p];
    int32_t x = ((s + b[n]) * (int32_t)v.kdamp + 256) >> 9;     // two-point average, with a little loss (rounded)
    int32_t y = ((v.kc * (x - v.ky) + 16384) >> 15) + v.kx;     // allpass: tunes the string to the exact pitch
    v.kx = x; v.ky = y;
    b[p] = (int16_t)(y > 32767 ? 32767 : (y < -32767 ? -32767 : y));
    v.kpos = n;
    if (ksBody) {                                // guitar body: an air resonance near 100 Hz and a top-plate one near 215 Hz
      int32_t h1 = s - v.bl1 - ((v.bb1 * 4096) >> 15);           // state-variable resonators (f = 0.0150 / 0.0307, Q 8)
      v.bb1 += (h1 * 491) >> 15;  v.bl1 += (v.bb1 * 491) >> 15;
      int32_t h2 = s - v.bl2 - ((v.bb2 * 4096) >> 15);
      v.bb2 += (h2 * 1006) >> 15; v.bl2 += (v.bb2 * 1006) >> 15;
      s += (((v.bb1 >> 3) + (v.bb2 >> 3)) * (int32_t)ksBody) >> 8;
    }
  } else if (v.wave == W_FM) {                   // electric piano: sine phase-modulated by itself, bright at first
    int32_t m = (sineAt(v.phase) * e) >> 15;
    s = sineAt(v.phase + (uint32_t)(m * (int32_t)v.duty));
  } else {
    s = waveAt(v.wave, v.phase, v.duty, inc);
  }
  if (v.fb != 255) {                             // optional low-pass (or high-pass) whose cutoff follows the envelope
    int32_t k = v.fb;
    if (v.fe) k += (((255 - k) * (e >> 7) * (int32_t)v.fe) >> 16);
    v.fk = (uint8_t)k;
    v.lp += ((s - v.lp) * k) >> 8;
    s = v.hp ? (s - v.lp) : v.lp;
  }
  int32_t g = (e * (int32_t)v.vol) >> 8;           // envelope x volume, 0..32640: one multiply per oscillator
  int32_t a = (s * g) >> 15;
  if (v.mode2) {
    uint32_t i2 = (v.mode2 == 1) ? inc + (inc >> v.uni) : (inc >> 1);
    if (v.mode2 == 1 && shed && v.ksi >= V_PAD0 && v.ksi < V_PAD0 + 3) return a;   // shedding: no pad twins
    v.phase2 += i2;
    int32_t s2 = waveAt(v.mode2 == 1 ? v.wave : (uint8_t)W_SINE, v.phase2, v.duty, i2);
    if (v.fb != 255 && v.mode2 == 1) { v.lp2 += ((s2 - v.lp2) * (int32_t)v.fk) >> 8; s2 = v.lp2; }
    int32_t c = (s2 * g) >> 15;
    if (v.mode2 == 2) a += (c * (int32_t)v.subvol) >> 8;
    else b2 = c;
  }
  return a;
}

// ------------------------------------------------------------------ scales
static const int8_t SC_MAJ[7]  = {0, 2, 4, 5, 7, 9, 11};
static const int8_t SC_MIN[7]  = {0, 2, 3, 5, 7, 8, 10};
static const int8_t SC_LYD[7]  = {0, 2, 4, 6, 7, 9, 11};
static const int8_t SC_PHR[7]  = {0, 1, 3, 5, 7, 8, 10};
static const int8_t SC_PMAJ[5] = {0, 2, 4, 7, 9};
static const int8_t SC_PMIN[5] = {0, 3, 5, 7, 10};
static const int8_t SC_DOR[7]  = {0, 2, 3, 5, 7, 9, 10};

static int __not_in_flash_func(degNote)(const int8_t *mode, int len, int deg) {
  int oct = deg / len, idx = deg % len;
  if (idx < 0) { idx += len; oct--; }
  return mode[idx] + 12 * oct;
}

// ------------------------------------------------------------------ styles
struct Style {
  const char *name;
  uint8_t  bpmLo, bpmHi;
  const int8_t *mel; uint8_t melLen;
  const int8_t *chd;
  int8_t   prog[3][4];
  uint8_t  stepsPerChord;
  uint8_t  layersAvail, layersCore;   // core layers are never switched off
  // lead
  uint8_t  leadWave, leadVol, leadSus, leadOct, leadRest, leadHold, leadGrid, motifBars;
  uint16_t leadDuty, leadAtk, leadDec, leadRel;
  int8_t   degLo, degHi;
  // bass
  uint8_t  bassWave, bassVol, bassSus, bassVar;
  uint16_t bassPat, bassDec, bassRel;
  // arp
  uint8_t  arpWave, arpVol, arpEvery, arpMode, arpOct, arpSkip;
  uint16_t arpDuty, arpDec;
  // pad
  uint8_t  padWave, padVol, padSeventh, padGlide;
  uint16_t padAtk, padRel;
  // drums
  uint16_t kickPat, snarePat, hatPat;
  uint8_t  drumVol;
  // delay
  uint16_t delayMs;
  uint8_t  delaySteps, delayFb, delaySend;
  uint16_t gain;                 // per-style loudness trim, 128 = 1.0
  // fuller sound
  uint8_t  leadUni, padUni, arpUni;   // unison detune as a shift (8 = 6.8 cents, 9 = 3.4); 0 = off
  uint8_t  bassSub;                   // sub-octave level, 0..255
  uint8_t  chorus;                    // chorus mix, 0..255
  uint8_t  revSend, revFb, revDamp, revWet;   // reverb send, decay, damping, return
  // added with jazz, classical, country and pop
  uint8_t  swing;                     // 8th-note swing: 0 straight, 85 = full triplet feel
  uint8_t  bassMode;                  // 0 pattern, 1 walking line, 2 root-fifth alternating
  uint8_t  padVoicing;                // 0 root-3rd-5th (or 7th), 1 jazz shell: 3rd-7th-9th
  uint8_t  snapN;                     // chord tones the lead lands on at strong beats (3..5)
  uint8_t  leadVib, padVib;           // vibrato depth as a shift (6 wide, 8 gentle, 0 off)
  uint8_t  leadBend;                  // slide up into notes from this many semitones below (0 = none)
  uint8_t  padSus;                    // sustain level of the pad / comping voices (255 = held like a pad)
  uint8_t  strumMs;                   // roll the comping chord: delay between its notes
  uint16_t padDec, padDuty;           // pad decay (ms); FM depth or string damping for pad voices
  uint16_t compPat;                   // re-strike the comping chord on these steps (0 = it just follows the chords)
  uint16_t hatDec;                    // hat / ride length in ms
  // added in v4
  uint8_t  kit;                       // drums: 0 classic noise, 1 refined (tone + shaped noise), 2 brushes
  uint8_t  breakBars;                 // every this many bars the rhythm drops out for one bar (0 = never)
  uint8_t  noFill;                    // 1: no drum fills
  // added in v5
  uint8_t  chipNoise;                 // 1: harsh two-level LFSR noise (Arcade); else smooth multi-level noise
  uint8_t  lowBass;                   // 1: bass sits an octave lower
  uint8_t  secBars, form;             // song form: bars per section (0 = free-running) and which form
  uint8_t  human;                     // timing looseness, 0 = machine tight
};
static Style cur;

static uint16_t pat(const char *s) {
  uint16_t m = 0;
  for (int i = 0; i < 16 && s[i]; i++) if (s[i] == 'x') m |= (uint16_t)1 << i;
  return m;
}
static void setProg(int p, int a, int b, int c, int d) {
  cur.prog[p][0] = a; cur.prog[p][1] = b; cur.prog[p][2] = c; cur.prog[p][3] = d;
}

static void defineStyle(uint8_t i) {
  memset(&cur, 0, sizeof(cur));
  cur.degLo = -2; cur.leadGrid = 2; cur.motifBars = 2; cur.stepsPerChord = 16;
  cur.drumVol = 90; cur.padGlide = 13; cur.arpSkip = 20; cur.bassVar = 20; cur.gain = 128;
  cur.chorus = 100; cur.revSend = 60; cur.revFb = 200; cur.revDamp = 100; cur.revWet = 200;
  cur.snapN = 3; cur.padSus = 255; cur.padDec = 200; cur.padDuty = 0x8000; cur.hatDec = 35;
  cur.lowBass = 1; cur.human = 2;
  ksBright = 128; ksPick = 0; ksBody = 0;
  for (int k = 0; k < NUM_VOICES; k++) setFlt(k, 255, 0);
  switch (i) {
    case 0:  // ---------------------------------------------- ARCADE
      cur.breakBars = 16; cur.noFill = 1; cur.chipNoise = 1; cur.lowBass = 0; cur.secBars = 8; cur.form = 1; cur.human = 0; cur.name = "Arcade"; cur.leadUni = 9; cur.bassSub = 60; cur.chorus = 50; cur.revSend = 40; cur.revFb = 200; cur.revWet = 170; cur.layersCore = L_BASS; cur.gain = 122; cur.bpmLo = 126; cur.bpmHi = 152;
      cur.mel = SC_PMAJ; cur.melLen = 5; cur.chd = SC_MAJ;
      setProg(0, 0, 4, 5, 3); setProg(1, 0, 5, 3, 4); setProg(2, 5, 3, 0, 4);
      cur.layersAvail = L_DRUMS | L_ARP | L_BASS | L_LEAD;
      cur.leadWave = W_PULSE;
      { static const uint16_t d[3] = {0x2000, 0x4000, 0x8000}; cur.leadDuty = d[rr(3)]; }
      cur.leadVol = 68; cur.leadAtk = 2; cur.leadDec = 150; cur.leadSus = 90; cur.leadRel = 60;
      cur.leadOct = 1; cur.leadRest = 30; cur.leadHold = 2; cur.leadGrid = 2;
      cur.bassWave = W_TRI; cur.bassVol = 110; cur.bassPat = pat("x.x.x.x.x.x.x.x.");
      cur.bassDec = 140; cur.bassSus = 150; cur.bassRel = 40;
      cur.arpWave = W_PULSE; cur.arpDuty = 0x2000; cur.arpVol = 34; cur.arpEvery = 1;
      cur.arpMode = 1; cur.arpOct = 1; cur.arpSkip = 12; cur.arpDec = 60;
      cur.kickPat = pat("x...x...x...x..."); cur.snarePat = pat("........x.......");
      cur.hatPat = pat("..x...x...x...x."); cur.drumVol = 52;
      cur.delayMs = 140; cur.delayFb = 70; cur.delaySend = 36;
      break;
    case 1:  // ---------------------------------------------- AMBIENT
      cur.kit = 2; cur.name = "Ambient"; cur.padUni = 8; cur.bassSub = 80; cur.chorus = 150; cur.revSend = 130; cur.revFb = 246; cur.revWet = 210; cur.layersCore = L_PAD; cur.gain = 94; cur.bpmLo = 52; cur.bpmHi = 66;
      cur.mel = SC_PMAJ; cur.melLen = 5; cur.chd = SC_LYD;
      setProg(0, 0, 5, 3, 4); setProg(1, 0, 3, 5, 4); setProg(2, 0, 2, 3, 4);
      cur.stepsPerChord = 32;
      cur.layersAvail = L_PAD | L_BASS | L_LEAD | L_ARP;
      cur.leadWave = W_SINE; cur.leadVol = 70; cur.leadAtk = 15; cur.leadDec = 1400;
      cur.leadSus = 40; cur.leadRel = 1800; cur.leadOct = 2; cur.leadRest = 62;
      cur.leadHold = 6; cur.leadGrid = 4; cur.motifBars = 4; cur.degLo = 0;
      cur.bassWave = W_SINE; cur.bassVol = 90; cur.bassPat = pat("x...............");
      cur.bassDec = 5000; cur.bassSus = 190; cur.bassRel = 1500; cur.bassVar = 0;
      cur.arpWave = W_SINE; cur.arpVol = 26; cur.arpEvery = 4; cur.arpMode = 3;
      cur.arpOct = 2; cur.arpSkip = 50; cur.arpDec = 1000;
      cur.padWave = W_TRI; cur.padVol = 46; cur.padAtk = 2500; cur.padRel = 3500;
      cur.padSeventh = 1; cur.padGlide = 13;
      cur.delayMs = 360; cur.delayFb = 150; cur.delaySend = 110;
      break;
    case 2:  // ---------------------------------------------- NIGHT DRIVE
      cur.kit = 1; cur.breakBars = 16; setFlt(V_BASS, 50, 170); setFlt(V_LEAD, 100, 110); cur.secBars = 8; cur.form = 1; cur.name = "Night Drive"; cur.leadUni = 8; cur.padUni = 8; cur.arpUni = 9; cur.bassSub = 90; cur.chorus = 130; cur.revSend = 70; cur.revFb = 222; cur.revWet = 190; cur.layersCore = L_BASS; cur.gain = 206; cur.bpmLo = 96; cur.bpmHi = 112;
      cur.mel = SC_MIN; cur.melLen = 7; cur.chd = SC_MIN;
      setProg(0, 0, 5, 2, 6); setProg(1, 0, 3, 5, 6); setProg(2, 0, 6, 5, 6);
      cur.layersAvail = L_DRUMS | L_ARP | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_SAW; cur.leadVol = 48; cur.leadAtk = 6; cur.leadDec = 220;
      cur.leadSus = 130; cur.leadRel = 150; cur.leadOct = 1; cur.leadRest = 50;
      cur.leadHold = 3; cur.leadGrid = 2;
      cur.bassWave = W_SAW; cur.bassVol = 82; cur.bassPat = pat("x.x.x.x.x.x.x.x.");
      cur.bassDec = 100; cur.bassSus = 90; cur.bassRel = 40; cur.bassVar = 12;
      cur.arpWave = W_PULSE; cur.arpDuty = 0x4000; cur.arpVol = 26; cur.arpEvery = 2;
      cur.arpMode = 1; cur.arpOct = 1; cur.arpSkip = 10; cur.arpDec = 130;
      cur.padWave = W_SAW; cur.padVol = 15; cur.padAtk = 700; cur.padRel = 1000;
      cur.padGlide = 12;
      cur.kickPat = pat("x...x...x...x..."); cur.snarePat = pat("....x.......x...");
      cur.hatPat = pat("x.x.x.x.x.x.x.x."); cur.drumVol = 31;
      cur.delaySteps = 3; cur.delayFb = 85; cur.delaySend = 60;
      break;
    case 3:  // ---------------------------------------------- MUSIC BOX
      cur.kit = 2; cur.name = "Music Box"; cur.padUni = 9; cur.bassSub = 50; cur.chorus = 90; cur.revSend = 100; cur.revFb = 235; cur.revWet = 200; cur.layersCore = L_LEAD; cur.gain = 133; cur.bpmLo = 76; cur.bpmHi = 100;
      cur.mel = SC_PMAJ; cur.melLen = 5; cur.chd = SC_MAJ;
      setProg(0, 0, 4, 5, 3); setProg(1, 0, 3, 4, 3); setProg(2, 5, 3, 0, 4);
      cur.stepsPerChord = 32;
      cur.layersAvail = L_LEAD | L_ARP | L_BASS | L_PAD;
      cur.leadWave = W_SINE; cur.leadVol = 80; cur.leadAtk = 1; cur.leadDec = 800;
      cur.leadSus = 0; cur.leadRel = 200; cur.leadOct = 2; cur.leadRest = 42;
      cur.leadHold = 1; cur.leadGrid = 2;
      cur.arpWave = W_SINE; cur.arpVol = 46; cur.arpEvery = 2; cur.arpMode = 1;
      cur.arpOct = 2; cur.arpSkip = 30; cur.arpDec = 600;
      cur.bassWave = W_SINE; cur.bassVol = 55; cur.bassPat = pat("x.......x.......");
      cur.bassDec = 900; cur.bassSus = 0; cur.bassRel = 100; cur.bassVar = 15;
      cur.padWave = W_SINE; cur.padVol = 20; cur.padAtk = 1500; cur.padRel = 3000;
      cur.delayMs = 250; cur.delayFb = 110; cur.delaySend = 90;
      break;
    case 4:  // ---------------------------------------------- DEEP DRONE
      cur.kit = 2; cur.name = "Deep Drone"; cur.padUni = 8; cur.bassSub = 100; cur.chorus = 160; cur.revSend = 140; cur.revFb = 250; cur.revWet = 220; cur.layersCore = L_PAD; cur.gain = 91; cur.bpmLo = 40; cur.bpmHi = 52;
      cur.mel = SC_PMIN; cur.melLen = 5; cur.chd = SC_MIN;
      setProg(0, 0, 5, 0, 6); setProg(1, 0, 3, 0, 5); setProg(2, 0, 6, 5, 0);
      cur.stepsPerChord = 64;
      cur.layersAvail = L_PAD | L_BASS | L_LEAD | L_ARP;
      cur.leadWave = W_SINE; cur.leadVol = 70; cur.leadAtk = 5; cur.leadDec = 3800;
      cur.leadSus = 0; cur.leadRel = 600; cur.leadOct = 2; cur.leadRest = 80;
      cur.leadHold = 1; cur.leadGrid = 4; cur.motifBars = 4; cur.degLo = 0;
      cur.bassWave = W_SINE; cur.bassVol = 100; cur.bassPat = pat("x...............");
      cur.bassDec = 7000; cur.bassSus = 200; cur.bassRel = 3000; cur.bassVar = 0;
      cur.arpWave = W_PULSE; cur.arpDuty = 0x2000; cur.arpVol = 14; cur.arpEvery = 4;
      cur.arpMode = 3; cur.arpOct = 1; cur.arpSkip = 65; cur.arpDec = 300;
      cur.padWave = W_SAW; cur.padVol = 17; cur.padAtk = 4500; cur.padRel = 5500;
      cur.padGlide = 14;
      cur.delayMs = 370; cur.delayFb = 165; cur.delaySend = 100;
      break;
    case 5:  // ---------------------------------------------- DUNGEON
      cur.kit = 1; cur.noFill = 1; cur.secBars = 8; cur.form = 2; cur.name = "Dungeon"; cur.leadUni = 9; cur.padUni = 8; cur.bassSub = 80; cur.chorus = 110; cur.revSend = 110; cur.revFb = 238; cur.revWet = 200; cur.layersCore = L_BASS; cur.gain = 145; cur.bpmLo = 74; cur.bpmHi = 90;
      cur.mel = SC_PHR; cur.melLen = 7; cur.chd = SC_PHR;
      setProg(0, 0, 1, 0, 4); setProg(1, 0, 6, 5, 4); setProg(2, 0, 3, 1, 0);
      cur.layersAvail = L_DRUMS | L_ARP | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_PULSE; cur.leadDuty = 0x2000; cur.leadVol = 52; cur.leadAtk = 4;
      cur.leadDec = 600; cur.leadSus = 30; cur.leadRel = 400; cur.leadOct = 1;
      cur.leadRest = 58; cur.leadHold = 4; cur.leadGrid = 4;
      cur.bassWave = W_TRI; cur.bassVol = 112; cur.bassPat = pat("x.......x.x.....");
      cur.bassDec = 320; cur.bassSus = 120; cur.bassRel = 100; cur.bassVar = 10;
      cur.arpWave = W_TRI; cur.arpVol = 30; cur.arpEvery = 2; cur.arpMode = 2;
      cur.arpOct = 1; cur.arpSkip = 40; cur.arpDec = 220;
      cur.padWave = W_SAW; cur.padVol = 13; cur.padAtk = 1800; cur.padRel = 2500;
      cur.kickPat = pat("x.......x.x....."); cur.snarePat = 0;
      cur.hatPat = pat("..x.....x..x...."); cur.drumVol = 56;
      cur.delayMs = 310; cur.delayFb = 120; cur.delaySend = 70;
      break;
    case 6:  // ---------------------------------------------- JAZZ
      // swung 8ths, ii-V-I changes, electric piano comping 3rd-7th-9th, walking bass, ride cymbal
      cur.kit = 1; cur.noFill = 1; cur.secBars = 8; cur.form = 2; cur.human = 3; cur.name = "Jazz"; cur.bassSub = 40; cur.chorus = 40; cur.revSend = 70; cur.revFb = 215; cur.revWet = 150;
      cur.layersCore = L_BASS | L_PAD; cur.gain = 118; cur.bpmLo = 112; cur.bpmHi = 144; cur.swing = 80;
      cur.mel = SC_MAJ; cur.melLen = 7; cur.chd = SC_MAJ; cur.snapN = 5;
      setProg(0, 1, 4, 0, 5); setProg(1, 0, 5, 1, 4); setProg(2, 2, 5, 1, 4);
      cur.layersAvail = L_DRUMS | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_FM; cur.leadDuty = 34000; cur.leadVol = 62; cur.leadAtk = 3; cur.leadDec = 900;
      cur.leadSus = 20; cur.leadRel = 160; cur.leadOct = 1; cur.leadRest = 45; cur.leadHold = 3; cur.leadGrid = 2;
      cur.bassMode = 1; cur.bassWave = W_TRI; cur.bassVol = 105; cur.bassDec = 520; cur.bassSus = 30; cur.bassRel = 90;
      cur.padWave = W_FM; cur.padDuty = 26000; cur.padVol = 24; cur.padAtk = 2; cur.padDec = 800; cur.padSus = 0; cur.padRel = 140;
      cur.padVoicing = 1; cur.strumMs = 12; cur.compPat = pat("x.....x...x.....");
      cur.kickPat = pat("x...x...x...x..."); cur.snarePat = 0;
      cur.hatPat = pat("x...x.x.x...x.x."); cur.hatDec = 130; cur.drumVol = 36;
      cur.delayMs = 180; cur.delayFb = 30; cur.delaySend = 24;
      break;
    case 7:  // ---------------------------------------------- CLASSICAL
      // chamber music: plucked-string arpeggios, slow string pad, cello-ish bass, violin-ish line with vibrato
      setFlt(V_PAD0, 40, 230); setFlt(V_PAD0 + 1, 40, 230); setFlt(V_PAD0 + 2, 40, 230); setFlt(V_LEAD, 60, 170); cur.secBars = 8; cur.form = 2; cur.human = 3; cur.name = "Classical"; cur.leadUni = 9; cur.padUni = 8; cur.bassSub = 40; cur.chorus = 90; cur.revSend = 120; cur.revFb = 240; cur.revWet = 215;
      cur.layersCore = L_PAD; cur.gain = 161; cur.bpmLo = 56; cur.bpmHi = 72;
      cur.mel = SC_MAJ; cur.melLen = 7; cur.chd = SC_MAJ;
      setProg(0, 0, 4, 5, 2); setProg(1, 3, 0, 3, 4); setProg(2, 0, 5, 3, 4);
      if (rr(100) < 35) {                                      // now and then in the minor
        cur.mel = SC_MIN; cur.chd = SC_MIN;
        setProg(0, 0, 5, 2, 6); setProg(1, 0, 3, 6, 2); setProg(2, 0, 5, 3, 4);
      }
      cur.layersAvail = L_ARP | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_SAW; cur.leadVol = 36; cur.leadAtk = 45; cur.leadDec = 600; cur.leadSus = 150; cur.leadRel = 300;
      cur.leadOct = 1; cur.leadRest = 42; cur.leadHold = 4; cur.leadGrid = 2; cur.leadVib = 7;
      cur.arpWave = W_KS; cur.arpDuty = 255; cur.arpVol = 46; cur.arpEvery = 1; cur.arpMode = 1;
      cur.arpOct = 1; cur.arpSkip = 6; cur.arpDec = 1600; ksBright = 200;
      cur.padWave = W_SAW; cur.padVol = 15; cur.padAtk = 800; cur.padRel = 1600; cur.padGlide = 13;
      cur.bassWave = W_TRI; cur.bassVol = 95; cur.bassPat = pat("x.......x......."); cur.bassDec = 1100;
      cur.bassSus = 90; cur.bassRel = 300; cur.bassVar = 8;
      cur.delayMs = 300; cur.delayFb = 60; cur.delaySend = 40;
      break;
    case 8:  // ---------------------------------------------- COUNTRY
      // boom-chick: alternating root-fifth bass, soft strummed guitar on 2 and 4, pedal-steel-style lead, slapback
      cur.kit = 2; cur.secBars = 8; cur.form = 1; cur.human = 3; cur.name = "Country"; cur.leadUni = 0; cur.bassSub = 30; cur.chorus = 40; cur.revSend = 60; cur.revFb = 205; cur.revWet = 140;
      cur.layersCore = L_BASS | L_PAD; cur.gain = 287; cur.bpmLo = 98; cur.bpmHi = 122; cur.swing = 28;
      cur.mel = SC_PMAJ; cur.melLen = 5; cur.chd = SC_MAJ;
      setProg(0, 0, 3, 4, 0); setProg(1, 0, 5, 3, 4); setProg(2, 0, 0, 3, 4);
      cur.layersAvail = L_DRUMS | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_KS; cur.leadDuty = 251; cur.leadVol = 56; cur.leadAtk = 1; cur.leadDec = 380; cur.leadSus = 105; cur.leadRel = 110;
      cur.leadOct = 1; cur.leadRest = 48; cur.leadHold = 4; cur.leadGrid = 2; cur.leadVib = 0; cur.leadBend = 0;   // a picked string, not a synth tone
      cur.bassMode = 2; cur.bassWave = W_TRI; cur.bassVol = 100; cur.bassPat = pat("x.......x.......");
      cur.bassDec = 420; cur.bassSus = 0; cur.bassRel = 80;
      cur.padWave = W_KS; cur.padDuty = 254; cur.padVol = 44; cur.padAtk = 1; cur.padDec = 380; cur.padSus = 110; cur.padRel = 70;
      ksBright = 150; ksPick = 40; ksBody = 55; cur.strumMs = 14; cur.compPat = pat("....x.......x...");
      cur.kickPat = pat("x.......x......."); cur.snarePat = pat("....x.......x...");
      cur.hatPat = pat("x.x.x.x.x.x.x.x."); cur.hatDec = 60; cur.drumVol = 23;
      cur.delayMs = 115; cur.delayFb = 45; cur.delaySend = 40;
      break;
    case 9:  // ---------------------------------------------- POP
      // major hooks over I-V-vi-IV, piano chords, driving synth bass, four on the floor
      cur.kit = 1; cur.breakBars = 16; setFlt(V_BASS, 45, 190); setFlt(V_LEAD, 110, 100); cur.secBars = 8; cur.form = 1; cur.name = "Pop"; cur.leadUni = 9; cur.bassSub = 60; cur.chorus = 80; cur.revSend = 80; cur.revFb = 210; cur.revWet = 160;
      cur.layersCore = L_BASS | L_PAD; cur.gain = 176; cur.bpmLo = 100; cur.bpmHi = 124;
      cur.mel = SC_MAJ; cur.melLen = 7; cur.chd = SC_MAJ;
      setProg(0, 0, 4, 5, 3); setProg(1, 5, 3, 0, 4); setProg(2, 0, 5, 3, 4);
      cur.layersAvail = L_DRUMS | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_SAW; cur.leadVol = 44; cur.leadAtk = 4; cur.leadDec = 320; cur.leadSus = 110; cur.leadRel = 140;
      cur.leadOct = 1; cur.leadRest = 34; cur.leadHold = 3; cur.leadGrid = 2;
      cur.bassWave = W_SAW; cur.bassVol = 82; cur.bassPat = pat("x.x.x.x.x.x.x.x."); cur.bassDec = 130;
      cur.bassSus = 100; cur.bassRel = 40; cur.bassVar = 26;
      cur.padWave = W_FM; cur.padDuty = 30000; cur.padVol = 26; cur.padAtk = 2; cur.padDec = 520; cur.padSus = 0; cur.padRel = 120;
      cur.compPat = pat("x..x..x.x..x..x."); cur.strumMs = 6;
      cur.kickPat = pat("x...x...x...x..."); cur.snarePat = pat("....x.......x...");
      cur.hatPat = pat("x.x.x.x.x.x.x.x."); cur.drumVol = 36;
      cur.delaySteps = 3; cur.delayFb = 60; cur.delaySend = 40;
      break;
    case 10:  // --------------------------------------------- CELTIC
      // a reel in a dorian mode: tin-whistle melody, harp-like picked arpeggios, drone pad, root-fifth bass, bodhran
      setFlt(V_PAD0, 40, 200); setFlt(V_PAD0 + 1, 40, 200); setFlt(V_PAD0 + 2, 40, 200); setFlt(V_LEAD, 140, 60);
      cur.secBars = 8; cur.form = 3; cur.name = "Celtic"; cur.bassSub = 20; cur.chorus = 30; cur.revSend = 70; cur.revFb = 215; cur.revWet = 150;
      cur.layersCore = L_PAD | L_ARP; cur.gain = 236; cur.bpmLo = 100; cur.bpmHi = 124;
      cur.mel = SC_DOR; cur.melLen = 7; cur.chd = SC_DOR; cur.snapN = 4;
      setProg(0, 0, 6, 3, 6); setProg(1, 0, 2, 6, 3); setProg(2, 0, 3, 6, 0);
      cur.layersAvail = L_DRUMS | L_ARP | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_TRI; cur.leadVol = 54; cur.leadAtk = 18; cur.leadDec = 500; cur.leadSus = 190; cur.leadRel = 90;
      cur.leadOct = 1; cur.leadRest = 20; cur.leadHold = 1; cur.leadGrid = 2; cur.leadVib = 8;
      cur.arpWave = W_KS; cur.arpDuty = 252; cur.arpVol = 40; cur.arpEvery = 1; cur.arpMode = 1;
      cur.arpOct = 1; cur.arpSkip = 14; cur.arpDec = 900;
      ksBright = 150; ksPick = 56; ksBody = 70;
      cur.padWave = W_SAW; cur.padVol = 13; cur.padAtk = 900; cur.padRel = 1400; cur.padGlide = 13;
      cur.bassMode = 2; cur.bassWave = W_TRI; cur.bassVol = 80; cur.bassDec = 300; cur.bassSus = 0; cur.bassRel = 70;
      cur.bassPat = pat("x.......x.......");
      cur.kit = 2; cur.noFill = 1;
      cur.kickPat = pat("x...x.x.x...x.x."); cur.snarePat = 0; cur.hatPat = 0; cur.drumVol = 23;
      cur.delayMs = 210; cur.delayFb = 40; cur.delaySend = 26;
      break;
    default:  // ----------------------------------------------- LOFI
      // lazy boom-bap at a slow tempo: wobbly dusty electric piano on jazzy 7th chords, round bass, soft drums
      cur.kit = 2; cur.noFill = 1; cur.secBars = 8; cur.form = 2; cur.human = 5; cur.name = "Lofi"; cur.bassSub = 30; cur.chorus = 120; cur.revSend = 80; cur.revFb = 205; cur.revWet = 120;
      setFlt(V_PAD0, 70, 150); setFlt(V_PAD0 + 1, 70, 150); setFlt(V_PAD0 + 2, 70, 150); setFlt(V_LEAD, 80, 90); setFlt(V_BASS, 60, 60);
      cur.layersCore = L_PAD | L_BASS; cur.gain = 153; cur.bpmLo = 68; cur.bpmHi = 84; cur.swing = 52;
      cur.mel = SC_PMIN; cur.melLen = 5; cur.chd = SC_MIN; cur.snapN = 4;
      setProg(0, 0, 3, 6, 2); setProg(1, 0, 5, 2, 6); setProg(2, 3, 6, 0, 5);
      cur.layersAvail = L_DRUMS | L_PAD | L_BASS | L_LEAD;
      cur.leadWave = W_FM; cur.leadDuty = 20000; cur.leadVol = 44; cur.leadAtk = 6; cur.leadDec = 1100; cur.leadSus = 20; cur.leadRel = 220;
      cur.leadOct = 1; cur.leadRest = 62; cur.leadHold = 3; cur.leadGrid = 2;
      cur.bassWave = W_TRI; cur.bassVol = 110; cur.bassPat = pat("x.....x...x....."); cur.bassDec = 420; cur.bassSus = 40; cur.bassRel = 120;
      cur.padWave = W_FM; cur.padDuty = 16000; cur.padVol = 30; cur.padAtk = 4; cur.padDec = 1400; cur.padSus = 40; cur.padRel = 260;
      cur.padVoicing = 1; cur.padVib = 8; cur.padSeventh = 1; cur.strumMs = 16; cur.compPat = pat("x.....x.....x...");
      cur.kickPat = pat("x......x..x....."); cur.snarePat = pat("....x.......x..."); cur.hatPat = pat("x.x.x.x.x.x.x.x."); cur.hatDec = 45; cur.drumVol = 36;
      cur.delayMs = 330; cur.delayFb = 50; cur.delaySend = 34;
      break;
  }
  if (cur.degHi == 0) cur.degHi = cur.melLen + 2;
  noiseSoft = cur.chipNoise ? 0 : 1;
}

static const char *STYLE_NAMES[NUM_STYLES] =
  {"Arcade", "Ambient", "Night Drive", "Music Box", "Deep Drone", "Dungeon", "Jazz", "Classical", "Country", "Pop", "Celtic", "Lofi"};
static const char *NOTE_NAMES[12] =
  {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};

// ------------------------------------------------------------------ song state
struct Song {
  int      tonic;            // MIDI note of the key's root, C3..B3
  uint32_t step;             // 16th-note counter
  uint8_t  prog;
  int      rootDeg;
  int      chord[5];         // semitones above tonic: root, 3rd, 5th, 7th, 9th
  int      nextRoot;         // root of the next chord (for the walking bass)
  uint8_t  bassFlip;         // root / fifth alternation
  uint8_t  layers;
  int8_t   arpPos, arpDir;
  uint8_t  leadGate;
  int      bpm;
  int      dyn;              // phrase dynamics, percent (a slow swell over 32 bars)
  int      lastLead;         // last lead note, MIDI
  uint8_t  secType;          // current section: 0 verse, 1 chorus, 2 bridge
  int      lift;             // semitones the key has been raised for the last chorus
};
static Song song;
static uint8_t  styleIdx = 0;
static int      lastBass = 0;              // walking bass: the previous note
static uint32_t samplesPerStep = 5000, stepCnt = 0, stepLen = 5000;   // stepLen differs from samplesPerStep when swinging
static int8_t   motif[16];
static int8_t   hook[16];                   // the tune's hook: played note for note in every chorus
static int8_t   padPrev[3] = {57, 61, 64};   // last pad voicing, for smooth voice leading
static int8_t   leadDeg = 0;

// delay line
static int16_t  dbuf[DLEN];
static uint32_t dpos = 0, dlen = 8000;
static int32_t  dlp = 0, dlp2 = 0;
static int32_t  dcAccL = 0, dcAccR = 0, shL = 0, shR = 0;

// chorus (two modulated delay lines, one per ear)
#define CBUF   1024
#define CMASK  (CBUF - 1)
#define CBASE  441                  // 10 ms centre delay
#define CDEPTH 220                  // +/- sweep, in samples (up to 5 ms)
static int16_t  cbufL[CBUF], cbufR[CBUF];
static uint32_t cpos = 0, lfoL = 0, lfoR = 0x40000000UL;

// reverb: 4 combs + 2 allpasses per ear (Freeverb-style lengths)
// The reverb runs at half the sample rate (22 kHz): its tail is darkened anyway
// and this halves its CPU cost. Lengths are Freeverb's, halved.
#define COMB_MAX 700
#define AP_MAX   300
static const uint16_t COMB_LEN[8] = {558, 594, 638, 678, 569, 605, 650, 689};
static const uint16_t AP_LEN[4]   = {278, 220, 289, 232};
static int16_t  combBuf[8][COMB_MAX];
static int16_t  apBuf[4][AP_MAX];
static uint16_t combPos[8], apPos[4];
static int32_t  combLp[8];
static int32_t  revG = 100;         // reverb input trim, set per song from the decay
static int32_t  revAcc = 0, revPL = 0, revPR = 0, revCL = 0, revCR = 0;
static uint8_t  revTog = 0;

// master / fade / auto
static uint8_t  masterVol = MASTER_DEFAULT;
static uint32_t fade = 0;
static int8_t   fadeDir = 1;
static int32_t  fadeOutRate = 1;       // 1 = 1.5 s fade (auto), 3 = 0.5 s (encoder / serial)
static volatile int8_t reqStyle = -1;  // style requests from the other core / controls
static bool     pendingSwitch = false;
static uint8_t  pendingStyle = 0;
static bool     autoMode = true;
static uint32_t autoCnt = 0;
static bool     statusDirty = false;

static inline int clampMidi(int m) {          // fold by octaves so the note stays in key
  while (m > 96) m -= 12;
  while (m < 28) m += 12;
  return m;
}

static int __not_in_flash_func(snapChord)(int midi) {
  int best = midi, bd = 99;
  for (int k = 0; k < cur.snapN; k++)
    for (int o = -4; o <= 4; o++) {
      int c = song.tonic + song.chord[k] + 12 * o;
      int d = c > midi ? c - midi : midi - c;
      if (d < bd) { bd = d; best = c; }
    }
  return best;
}

// ------------------------------------------------------------------ composer
static void __not_in_flash_func(clampMotif)(int i) {
  if (motif[i] == REST) return;
  if (motif[i] > cur.degHi) motif[i] = cur.degHi;
  if (motif[i] < cur.degLo) motif[i] = cur.degLo;
}

static const char *RHY[8] = {
  "x.x.x.x.x.x.x.x.", "x..x..x.x..x..x.", "x.x...x.x.x...x.", "x...x.x.x...x.x.",
  "x.x.x...x.x.x...", "x..x.x..x..x.x..", "x.....x...x.....", "x.x.x.x.....x.x."};
static void __not_in_flash_func(newMotif)() {
  int d = leadDeg, last = 0;
  int mid = (cur.degLo + cur.degHi) / 2;
  bool tmpl = (cur.leadGrid == 2) && rr(100) < 75;         // most tunes use a proper rhythm cell
  uint16_t mask = tmpl ? pat(RHY[rr(8)]) : 0;
  for (int i = 0; i < 16; i++) {
    bool rest;
    if (tmpl) {
      rest = !((mask >> i) & 1) || (int)rr(100) < (((i & 3) == 0) ? cur.leadRest / 3 : cur.leadRest * 3 / 5);
    } else {
      int restP = ((i & 3) == 0) ? cur.leadRest / 2 : cur.leadRest;
      bool offGrid = (i % cur.leadGrid) != 0;
      rest = (offGrid && (int)rr(100) < 88) || (int)rr(100) < restP;
    }
    if (rest) { motif[i] = REST; continue; }
    int r = (int)rr(100), st;
    if (last >= 3 || last <= -3) st = (last > 0 ? -1 : 1) * (r < 75 ? 1 : 2);      // a leap is answered by a step back
    else if (r < 30) st = 1; else if (r < 60) st = -1;
    else if (r < 73) st = 2; else if (r < 86) st = -2;
    else if (r < 93) st = 3; else if (r < 97) st = -3;
    else st = rr(2) ? 4 : -4;
    if (d > mid + 2 && st > 0 && rr(100) < 60) st = -st;                            // drift back toward the middle
    if (d < mid - 2 && st < 0 && rr(100) < 60) st = -st;
    d += st; last = st;
    if (d > cur.degHi) d = cur.degHi - (int)rr(3);
    if (d < cur.degLo) d = cur.degLo + (int)rr(3);
    motif[i] = (int8_t)d;
  }
  if (rr(100) < 55) {                              // call and response: the second half answers the first
    for (int i = 0; i < 8; i++) {
      if (motif[i] == REST) { motif[8 + i] = REST; continue; }
      int sh = (rr(2) ? 1 : -1) * (1 + (int)rr(2));
      motif[8 + i] = (int8_t)(motif[i] + sh);
      clampMotif(8 + i);
    }
  }
  for (int j = 15; j >= 0; j--) if (motif[j] != REST) {   // the phrase comes to rest on a stable scale degree
    int dd = motif[j], best = dd;
    static const int8_t tryOff[5] = {0, 1, -1, 2, -2};
    for (int c = 0; c < 5; c++) {
      int cd = dd + tryOff[c], m = ((cd % cur.melLen) + cur.melLen) % cur.melLen;
      if (m == 0 || m == 2 || m == 4) { best = cd; break; }
    }
    motif[j] = (int8_t)best; clampMotif(j);
    leadDeg = motif[j];
    break;
  }
}

static void __not_in_flash_func(mutateMotif)() {
  for (int i = 0; i < 16; i++) {
    if ((int)rr(100) >= 14) continue;
    if (motif[i] == REST) {
      if ((i % cur.leadGrid) == 0 && (int)rr(100) >= cur.leadRest) {
        motif[i] = (int8_t)(leadDeg + (int)rr(5) - 2);
        clampMotif(i);
      }
    } else if ((int)rr(100) < cur.leadRest / 2) {
      motif[i] = REST;
    } else {
      motif[i] += rr(2) ? 1 : -1;
      clampMotif(i);
    }
  }
}

// The three pad voices: a held pad that glides between chords, or (when the style has a
// comping pattern) a chord that is struck again and again: piano, guitar, strings.
static void __not_in_flash_func(padVoices)(bool strike) {
  if (!(song.layers & L_PAD)) return;
  for (int k = 0; k < 3; k++) {
    int semis;
    if (cur.padVoicing == 1) semis = song.chord[k == 0 ? 1 : (k == 1 ? 3 : 4)];     // 3rd, 7th, 9th
    else semis = song.chord[(k == 2 && cur.padSeventh) ? 3 : k];
    int pc = (song.tonic + semis) % 12, prev = padPrev[k];            // voice leading: each voice takes the nearest octave
    int dUp = ((pc - prev) % 12 + 12) % 12;                          // of its new chord tone, so chords move smoothly
    int midi = prev + (dUp <= 6 ? dUp : dUp - 12);
    int lo = cur.padVoicing == 1 ? 55 : 50, hi = lo + 21;
    while (midi > hi) midi -= 12;
    while (midi < lo) midi += 12;
    padPrev[k] = (int8_t)midi;
    uint32_t inc = noteInc[midi];
    if (cur.padWave <= W_SINE) {
      if (k == 1) inc += inc >> 9;         // slight detune for width
      if (k == 2) inc -= inc >> 9;
    }
    Voice &v = V[V_PAD0 + k];
    if (strike || v.state == E_OFF) {
      voiceStart(V_PAD0 + k, cur.padWave, inc, cur.padVol, cur.padAtk, cur.padDec, cur.padSus,
                 cur.padRel, cur.padDuty);
      setUni(V_PAD0 + k, cur.padUni);
      v.vib = cur.padVib;
      if (strike && cur.strumMs) v.wait = (uint16_t)(k * cur.strumMs * (SAMPLE_RATE / 1000));
    } else {
      v.rel = msRate(cur.padRel);
      if (v.state == E_REL) v.state = E_ATK;
    }
    if (!strike) { v.tgt = inc; v.gshift = cur.padGlide; }
    NOTELOG(V_PAD0 + k, midi);
  }
}
// comping styles strike on their own pattern, so the held-pad version does nothing for them
static void __not_in_flash_func(padChord)() {
  if (!cur.compPat) padVoices(false);
}
static void __not_in_flash_func(padStrike)() {
  padVoices(true);
}

static void __not_in_flash_func(evolveLayers)() {
  uint8_t bit = 1 << rr(5);
  if (!(cur.layersAvail & bit)) return;
  bool wasOn = (song.layers & bit) != 0;
  if (wasOn && (cur.layersCore & bit)) return;
  if ((int)rr(100) >= (wasOn ? 45 : 85)) return;     // layers come in more readily than they go
  uint8_t nl = song.layers ^ bit;
  if (__builtin_popcount(nl) < 2) return;
  if (!(nl & (L_LEAD | L_PAD))) return;          // always keep a melodic anchor
  song.layers = nl;
  if (!(nl & L_PAD)) { for (int k = 0; k < 3; k++) voiceOff(V_PAD0 + k); }
  else if (bit == L_PAD) padChord();
  if (!(nl & L_BASS)) voiceOff(V_BASS);
  if (!(nl & L_ARP))  voiceOff(V_ARP);
  if (!(nl & L_LEAD)) voiceOff(V_LEAD);
}

// Drum voices. pct is the hit's velocity in percent, so accents and ghost notes can differ.
static inline uint8_t velo(int base, int pct) {
  int v = base * pct / 100;
  return (uint8_t)(v > 255 ? 255 : (v < 1 ? 1 : v));
}
static void __not_in_flash_func(kick)(int pct) {
  voiceStart(V_KICK, W_SINE, noteInc[52], velo(cur.drumVol, pct), 1, 170, 0, 30, 0);
  V[V_KICK].tgt = noteInc[27]; V[V_KICK].gshift = 11;
}
static void __not_in_flash_func(snare)(int pct) {
  if (cur.kit == 0) {                              // classic chip noise burst
    voiceStart(V_NOISE, W_NOISE, 0x50000000UL, velo(cur.drumVol * 3 / 4, pct), 1, 120, 0, 30, 0);
  } else if (cur.kit == 1) {                       // refined: a tone for the shell, a rounded noise body, no hiss
    voiceStart(V_NOISE, W_NOISE, 0x50000000UL, velo(cur.drumVol * 9 / 10, pct), 1, 135, 0, 30, 0);
    V[V_NOISE].fb = 85;
    voiceStart(V_HAT, W_TRI, noteInc[55], velo(cur.drumVol * 9 / 16, pct), 1, 110, 0, 20, 0);
    V[V_HAT].tgt = noteInc[47]; V[V_HAT].gshift = 10;
  } else {                                         // brushes: a soft swish, no shell
    voiceStart(V_NOISE, W_NOISE, 0x30000000UL, velo(cur.drumVol * 4 / 5, pct), 14, 210, 0, 60, 0);
    V[V_NOISE].fb = 80;
  }
  if (cur.human) V[V_NOISE].wait = (uint16_t)(cur.human * 30 + rr(cur.human * 50 + 1));   // the backbeat sits a hair late
}
static void __not_in_flash_func(hat)(int pct) {
  if (cur.kit == 0) {
    voiceStart(V_NOISE, W_NOISE, 0xC0000000UL, velo(cur.drumVol * 11 / 20, pct), 1, cur.hatDec, 0, 20, 0);
  } else if (cur.kit == 1) {                       // high-passed noise on its own voice: it no longer cuts the snare
    voiceStart(V_HAT, W_NOISE, 0xC0000000UL, velo(cur.drumVol * 3 / 4, pct), 1, cur.hatDec, 0, 15, 0);
    V[V_HAT].fb = 120; V[V_HAT].hp = 1;
  } else {                                         // brush tap
    voiceStart(V_HAT, W_NOISE, 0x70000000UL, velo(cur.drumVol * 4 / 5, pct), 3, cur.hatDec, 0, 15, 0);
    V[V_HAT].fb = 110;
  }
  if (cur.human) V[V_HAT].wait = (uint16_t)rr(cur.human * 45 + 1);
}
static void __not_in_flash_func(crash)() {
  voiceStart(V_HAT, W_NOISE, 0xB0000000UL, velo(cur.drumVol * 3 / 5, 100), 1, 900, 0, 200, 0);
  V[V_HAT].fb = 80; V[V_HAT].hp = 1;
}
static int8_t __not_in_flash_func(nearestPitch)(int midi, int pc) {          // the note with pitch class pc closest to midi
  int best = pc, bd = 999;
  for (int o = -8; o <= 12; o++) { int c = pc + 12 * o; int d = c > midi ? c - midi : midi - c; if (d < bd) { bd = d; best = c; } }
  return (int8_t)best;
}

// ---- song form: sections of secBars bars. Types: 0 verse, 1 chorus, 2 bridge.
static const uint8_t FORM1[8] = {0, 0, 1, 0, 1, 2, 1, 1};   // verse verse CHORUS verse CHORUS bridge CHORUS CHORUS(key up)
static const uint8_t FORM2[4] = {0, 0, 2, 0};                // A A B A
static const uint8_t FORM3[4] = {0, 0, 1, 1};                // tune twice, then the lively part twice
static uint8_t __not_in_flash_func(formLen)() {
  return cur.form == 1 ? 8 : 4;
}
static uint8_t __not_in_flash_func(formType)(uint32_t si) {
  uint32_t i = si % formLen();
  return cur.form == 1 ? FORM1[i] : (cur.form == 2 ? FORM2[i] : FORM3[i]);
}
static void __not_in_flash_func(applyLayers)(uint8_t nl) {
  uint8_t old = song.layers;
  if (__builtin_popcount(nl) < 2 || !(nl & (L_LEAD | L_PAD))) return;
  song.layers = nl;
  if (!(nl & L_PAD)) { for (int k = 0; k < 3; k++) voiceOff(V_PAD0 + k); }
  else if (!(old & L_PAD)) padChord();
  if (!(nl & L_BASS)) voiceOff(V_BASS);
  if (!(nl & L_ARP))  voiceOff(V_ARP);
  if (!(nl & L_LEAD)) voiceOff(V_LEAD);
}
static void __not_in_flash_func(enterSection)(uint32_t si) {
  uint8_t len = formLen(), idx = (uint8_t)(si % len), type = formType(si);
  if (idx == 0 && song.lift) { song.tonic -= song.lift; song.lift = 0; }          // back home for the next round
  if (cur.form == 1 && idx == len - 1) { song.tonic += 2; song.lift = 2; }       // last chorus: up a step
  song.secType = type;
  uint8_t A = cur.layersAvail, C = cur.layersCore, L;
  if (si == 0) {                                                                   // intro: no drums, no lead
    L = (uint8_t)((A & (L_PAD | L_ARP | L_BASS)) | C);
    if (!(L & (L_LEAD | L_PAD))) L |= A & L_LEAD;
  } else if (type == 1) L = A;                                                     // chorus: everything
  else if (type == 2) L = (uint8_t)((A & ~(L_DRUMS | L_ARP)) | C);                 // bridge: thin and open
  else L = (uint8_t)((cur.form == 1 ? (A & ~L_ARP) : A) | C);                      // verse
  applyLayers(L);
}

static void __not_in_flash_func(sequencerStep)() {
  uint32_t s = song.step;
  uint8_t sp = s & 15;
  uint32_t bar = s >> 4;
  if (sp == 0 && cur.secBars && (bar % cur.secBars) == 0) enterSection(bar / cur.secBars);

  if ((s % cur.stepsPerChord) == 0) {
    uint32_t ci = s / cur.stepsPerChord;
    if (cur.secBars) song.prog = song.secType == 1 ? 0 : (song.secType == 2 ? 2 : 1);
    else if ((ci & 3) == 0 && ci > 0 && rr(100) < 35) song.prog = rr(3);
    song.rootDeg = cur.prog[song.prog][ci & 3];
    bool turn = cur.secBars && cur.stepsPerChord == 16 && (bar % cur.secBars) == (uint32_t)(cur.secBars - 1) && (ci & 3) == 3
                && (cur.chd == SC_MAJ || cur.chd == SC_MIN || cur.chd == SC_DOR);
    if (turn) song.rootDeg = 4;                                                     // the last chord of a section leans on the dominant
    for (int k = 0; k < 5; k++) song.chord[k] = degNote(cur.chd, 7, song.rootDeg + 2 * k);
    if (turn && cur.chd != SC_MAJ) song.chord[1]++;                                 // a major third: the pull back home
    else if (cur.chd == SC_MAJ && song.rootDeg == 3 && rr(100) < 14) song.chord[1]--;   // now and then the IV turns minor
    song.nextRoot = degNote(cur.chd, 7, cur.prog[song.prog][(ci + 1) & 3]);
    padChord();
  }

  bool lastOfSec = cur.secBars && (bar % cur.secBars) == (uint32_t)(cur.secBars - 1);
  bool brkBar = (song.layers & L_DRUMS) && (cur.secBars ? (lastOfSec && formType(bar / cur.secBars + 1) == 1 && song.secType != 1)
                                                        : (cur.breakBars && (bar % cur.breakBars) == (uint32_t)(cur.breakBars - 1)));
  uint8_t lay = brkBar ? (uint8_t)(song.layers & ~(L_BASS | L_ARP)) : song.layers;   // the rhythm section drops out for a bar

  if (sp == 0) {                                   // ---- bar start
    { int t = (int)(bar & 31); if (t > 16) t = 32 - t; song.dyn = 90 + t;
      if (cur.secBars) song.dyn = 86 + t / 2 + (song.secType == 1 ? 12 : (song.secType == 2 ? -8 : 0)) - (bar < (uint32_t)cur.secBars ? 8 : 0); }
    { int t = (int)(bar % 24); if (t > 12) t = 24 - t; fltSweep = (int8_t)(t * 3 - 18 + (cur.secBars && song.secType == 1 ? 14 : 0)); }
    if (brkBar) { voiceOff(V_BASS); voiceOff(V_ARP); }
    if (bar > 0 && (bar & 3) == 0 && !cur.secBars) evolveLayers();
    if (bar > 0 && !cur.secBars && rr(100) < 2) {  // occasional key change
      song.tonic = 48 + ((song.tonic - 48 + (rr(2) ? 5 : 7)) % 12);
      padChord();
    }
    if ((bar % cur.motifBars) == 0) {
      if (cur.secBars && song.secType == 1) memcpy(motif, hook, 16);                   // the chorus: the hook, note for note
      else if (cur.secBars && song.secType == 2 && (bar % cur.secBars) == 0) newMotif();   // the bridge: a fresh idea
      else if (rr(100) < 40) newMotif(); else mutateMotif();
    }
  }

  // ---- comping: strike the chord on the pattern. A chord change that falls between hits
  // (country: the guitar waits for beat 2) just lets the old chord die away.
  if (cur.compPat) {
    bool chordStep = (s % cur.stepsPerChord) == 0, hit = ((cur.compPat >> sp) & 1) != 0;
    if (hit && (chordStep || rr(100) >= 8)) padStrike();
    else if (chordStep) for (int k = 0; k < 3; k++) voiceOff(V_PAD0 + k);
  }

  // ---- bass
  const int bOff = cur.lowBass ? 24 : 12, bLo = cur.lowBass ? 28 : 31, bHi = cur.lowBass ? 50 : 52;
  if (lay & L_BASS) {
    if (cur.bassMode == 1) {                         // walking line: a note on every beat
      if ((sp & 3) == 0) {
        int nb = (int)((s % cur.stepsPerChord) >> 2), nbeats = (int)(cur.stepsPerChord >> 2);
        int midi;
        if (nb == 0) midi = song.tonic - bOff + song.chord[0];
        else if (nb == nbeats - 1) midi = song.tonic - bOff + song.nextRoot + (rr(2) ? 1 : -1);  // chromatic approach
        else {                                       // a chord tone, but not the note we just played
          int tries = 0;
          do {
            midi = song.tonic - bOff + song.chord[1 + (int)rr(3)];
            while (midi > bHi) midi -= 12;
            while (midi < bLo) midi += 12;
          } while (midi == lastBass && ++tries < 4);
        }
        while (midi > bHi) midi -= 12;
        while (midi < bLo) midi += 12;
        lastBass = midi;
        voiceStart(V_BASS, cur.bassWave, noteInc[midi], cur.bassVol, 3, cur.bassDec,
                   cur.bassSus, cur.bassRel, 0x8000);
        setSub(V_BASS, midi >= 38 ? cur.bassSub : 0);
        if (cur.human) V[V_BASS].wait = (uint16_t)rr(cur.human * 25 + 1);
        if (nb != nbeats - 1) { NOTELOG(V_BASS, midi); }
      }
    } else if ((cur.bassPat >> sp) & 1) {
      int semis = song.chord[0];
      if (cur.bassMode == 2) {                       // boom: root, then fifth, root, fifth...
        song.bassFlip ^= 1;
        if (song.bassFlip) semis = song.chord[2];
      } else {
        int r = (int)rr(100);
        if (r < cur.bassVar) semis = song.chord[2];
        else if (r < cur.bassVar + cur.bassVar / 2) semis += 12;
      }
      int midi = song.tonic - bOff + semis;
      while (midi < bLo) midi += 12;
      while (midi > bHi + 4) midi -= 12;
      voiceStart(V_BASS, cur.bassWave, noteInc[midi], cur.bassVol, 3, cur.bassDec,
                 cur.bassSus, cur.bassRel, 0x8000);
      setSub(V_BASS, midi >= 38 ? cur.bassSub : 0);
      if (cur.human) V[V_BASS].wait = (uint16_t)rr(cur.human * 25 + 1);
      NOTELOG(V_BASS, midi);
    }
  }

  // ---- arpeggio
  if ((lay & L_ARP) && cur.arpVol && (s % cur.arpEvery) == 0 &&
      (int)rr(100) >= cur.arpSkip) {
    int n;
    if (cur.arpMode == 1) { n = song.arpPos % 6; song.arpPos = (song.arpPos + 1) % 6; }
    else if (cur.arpMode == 2) {
      n = song.arpPos;
      song.arpPos += song.arpDir;
      if (song.arpPos >= 5) { song.arpPos = 5; song.arpDir = -1; }
      if (song.arpPos <= 0) { song.arpPos = 0; song.arpDir = 1; }
    } else n = (int)rr(6);
    int semis = (n < 3) ? song.chord[n] : song.chord[n - 3] + 12;
    int midi = clampMidi(song.tonic + 12 * cur.arpOct + semis);
    voiceStart(V_ARP, cur.arpWave, noteInc[midi], cur.arpVol, 1, cur.arpDec, 0, 30,
               cur.arpDuty);
    setUni(V_ARP, cur.arpUni);
    if (cur.human) V[V_ARP].wait = (uint16_t)rr(cur.human * 40 + 1);
    NOTELOG(V_ARP, midi);
  }

  // ---- lead. The last beat of every fourth bar resolves onto the chord's root: a cadence.
  {
    bool cadence = (bar & 3) == 3 && sp == 12;
    bool play = (song.layers & L_LEAD) && (motif[sp] != REST || (cadence && rr(100) < 70));
    if (play) {
      int midi;
      if (motif[sp] == REST) midi = song.lastLead;
      else midi = song.tonic + 12 * cur.leadOct + degNote(cur.mel, cur.melLen, motif[sp]);
      if ((sp & 7) == 0 || ((sp & 3) == 0 && (song.secType == 1 && cur.secBars ? true : rr(100) < 50))) midi = snapChord(midi);
      if (cadence) midi = nearestPitch(midi, song.tonic + song.chord[0]);
      midi = clampMidi(midi);
      song.lastLead = midi;
      int vol = cur.leadVol * song.dyn / 100;
      vol -= (int)rr(vol / 6 + 1);
      voiceStart(V_LEAD, cur.leadWave, noteInc[midi], (uint8_t)(vol > 255 ? 255 : vol), cur.leadAtk,
                 cur.leadDec, cur.leadSus, cur.leadRel, cur.leadDuty);
      setUni(V_LEAD, cur.leadUni);
      V[V_LEAD].vib = cur.leadVib;
      if (cur.human) V[V_LEAD].wait = (uint16_t)rr(cur.human * 55 + 1);
      if (cur.leadBend && rr(100) < 60) {              // slide up into the note, pedal-steel style
        V[V_LEAD].inc = noteInc[midi - cur.leadBend]; V[V_LEAD].gshift = 12;
      }
      song.leadGate = cadence ? cur.leadHold * 2 : cur.leadHold;
      NOTELOG(V_LEAD, midi);
    } else if (song.leadGate && --song.leadGate == 0) {
      voiceOff(V_LEAD);
    }
  }

  // ---- drums: accents, ghost notes, fills and the break
  if (song.layers & L_DRUMS) {
    int dp = song.dyn;                                         // ~90..106
    bool fillBar = !cur.noFill && (bar & 7) == 7;
    if (brkBar) {                                              // the rhythm drops out; a snare roll builds into the next bar
      if (sp >= 8) snare((30 + (sp - 8) * 10) * dp / 100);
    } else {
      if ((cur.kickPat >> sp) & 1) { if (rr(100) < 94) kick((sp == 0 ? 100 : 82 + (int)rr(20)) * dp / 100); }
      bool snareHit = (cur.snarePat >> sp) & 1;
      if (fillBar && sp >= 12) snare((55 + (sp - 12) * 14) * dp / 100);          // roll into the next bar
      else if (snareHit) snare((92 + (int)rr(14)) * dp / 100);
      else {
        bool hh = cur.hatPat && ((cur.hatPat >> sp) & 1);
        if (hh || (cur.hatPat && rr(100) < 5 && (sp & 1)))
          hat(((sp & 3) == 2 ? 108 : ((sp & 1) ? 58 : 84)) * dp / 100 - (int)rr(10));
        if (cur.kit && cur.snarePat && ((cur.snarePat >> ((sp + 1) & 15)) & 1) && (sp & 1) && rr(100) < 9)
          snare(26);                                           // ghost note just before the backbeat
      }
    }
    if (sp == 0 && bar > 0 && cur.kit && (cur.secBars ? ((bar % cur.secBars) == 0 && song.secType == 1)
                                                       : (((bar & 7) == 0) || (cur.breakBars && (bar % cur.breakBars) == 0))))
      crash();
  }
}

static void startSong(uint8_t idx) {
  memset(V, 0, sizeof(V));
  for (int i = 0; i < NUM_VOICES; i++) V[i].lfsr = 1;
  styleIdx = idx;
  defineStyle(idx);
  song.tonic = 48 + (int)rr(12);
  song.bpm = cur.bpmLo + (int)rr(cur.bpmHi - cur.bpmLo + 1);
  samplesPerStep = (uint32_t)SAMPLE_RATE * 15 / song.bpm;
  stepLen = samplesPerStep;
  stepCnt = stepLen;                              // first step fires at once
  song.bassFlip = 0;
  song.step = 0; song.prog = rr(3); song.arpPos = 0; song.arpDir = 1; song.leadGate = 0;
  song.dyn = 90; song.lastLead = 60;
  song.layers = cur.layersAvail;
  if (__builtin_popcount(song.layers) > 3) song.layers &= ~((1 << rr(5)) & ~cur.layersCore);
  if (__builtin_popcount(song.layers) < 2 || !(song.layers & (L_LEAD | L_PAD)))
    song.layers = cur.layersAvail;
  for (int i = 0; i < 16; i++) motif[i] = REST;
  leadDeg = (cur.degLo + cur.degHi) / 2;
  for (int tries = 0; tries < 8; tries++) {         // the hook: a tune with enough notes to remember
    newMotif();
    int n = 0; for (int i = 0; i < 16; i++) if (motif[i] != REST) n++;
    if (n >= 6) break;
  }
  memcpy(hook, motif, 16);
  newMotif();
  song.secType = 0; song.lift = 0; fltSweep = 0;
  padPrev[0] = 57; padPrev[1] = 61; padPrev[2] = 64;
  uint32_t dl = cur.delaySteps ? (uint32_t)cur.delaySteps * samplesPerStep
                               : (uint32_t)cur.delayMs * SAMPLE_RATE / 1000;
  if (dl > DLEN - 1) dl = DLEN - 1;
  dlen = dl;
  memset(dbuf, 0, sizeof(dbuf)); dlp = 0; dlp2 = 0;
  memset(combBuf, 0, sizeof(combBuf)); memset(apBuf, 0, sizeof(apBuf));
  memset(cbufL, 0, sizeof(cbufL)); memset(cbufR, 0, sizeof(cbufR));
  for (int i = 0; i < 8; i++) { combPos[i] = 0; combLp[i] = 0; }
  for (int i = 0; i < 4; i++) apPos[i] = 0;
  revAcc = revPL = revPR = revCL = revCR = 0;
#if FX_REVERB
  { float f = cur.revFb / 256.0f; revG = (int32_t)(256.0f * sqrtf(1.0f - f * f)); }
#endif
  statusDirty = true;
}

// ------------------------------------------------------------------ audio render
static inline int32_t clip16(int32_t x) {
  return x > 32767 ? 32767 : (x < -32767 ? -32767 : x);
}
static inline int32_t softClip(int32_t x) {
  if (x > 24000) x = 24000 + ((x - 24000) >> 2);
  else if (x < -24000) x = -24000 + ((x + 24000) >> 2);
  return clip16(x);
}

// stereo placement of each voice (128 = centre) and which bus it feeds
static const uint8_t PAN[NUM_VOICES] = {146, 128, 100, 128, 156, 128, 112, 108, 140};
static const uint8_t PANL[NUM_VOICES] = {110, 128, 156, 128, 100, 128, 144, 148, 116};   // 256 - PAN
static const uint8_t BUS_MEL[NUM_VOICES] = {1, 0, 1, 1, 1, 0, 0, 1, 0};   // 1: lead/pads/arp

#if FX_REVERB
static inline int32_t div256(int32_t x) { return (x + ((x >> 31) & 255)) >> 8; }   // rounds toward 0
static inline int32_t combRun(int k, int32_t in, int32_t fb, int32_t damp) {
  uint16_t p = combPos[k];
  int32_t o = combBuf[k][p];
  combLp[k] += div256((o - combLp[k]) * (256 - damp));     // darkened feedback
  combBuf[k][p] = (int16_t)clip16(in + div256(combLp[k] * fb));
  if (++p >= COMB_LEN[k]) p = 0;
  combPos[k] = p;
  return o;
}
static inline int32_t apRun(int k, int32_t in) {
  uint16_t p = apPos[k];
  int32_t bo = apBuf[k][p];
  apBuf[k][p] = (int16_t)clip16(in + bo / 2);
  if (++p >= AP_LEN[k]) p = 0;
  apPos[k] = p;
  return bo - in;
}
// in: mono send. wl/wr: reverb return, unit gain for sustained input.
static inline void reverbRun(int32_t in, int32_t g, int32_t fb, int32_t damp, int32_t &wl, int32_t &wr) {
  int32_t x = div256(in * g);                              // keeps the wet level the same whatever the decay
  int32_t sl = 0, sr = 0;
  for (int k = 0; k < 4; k++) { sl += combRun(k, x, fb, damp); sr += combRun(k + 4, x, fb, damp); }
  wl = apRun(1, apRun(0, sl >> 2));
  wr = apRun(3, apRun(2, sr >> 2));
}
#endif

static void __attribute__((noinline)) __not_in_flash_func(renderFrame)(int16_t *outL, int16_t *outR) {
  if (reqStyle >= 0) { pendingStyle = (uint8_t)reqStyle; fadeOutRate = 3; fadeDir = -1; reqStyle = -1; }
  if (++stepCnt >= stepLen) {
    stepCnt = 0;
    uint32_t s0 = song.step;
    sequencerStep(); song.step++;
    // swing: the first 8th of each beat lasts longer than the second
    stepLen = !cur.swing ? samplesPerStep
            : ((s0 & 2) ? (samplesPerStep * (256u - cur.swing)) >> 8
                        : (samplesPerStep * (256u + cur.swing)) >> 8);
  }
  vibPh += 535640u;                                // ~5.5 Hz vibrato
  { int32_t t = (int32_t)(vibPh >> 16); if (t >= 32768) t = 65535 - t; vibVal = t * 2 - 32767; }

  // ---- voices into two stereo buses
  int32_t mL = 0, mR = 0;            // melodic bus: lead, pads, arp
  int32_t rL = 0, rR = 0;            // rhythm bus: bass, kick, noise
  int32_t nz = 0;
  for (int i = 0; i < NUM_VOICES; i++) {
    int32_t b, a = voiceRender(V[i], b);
    if (!a && !b) continue;
    int32_t l = a, r = a;
    if (b) { l = (3 * a + b) >> 2; r = (a + 3 * b) >> 2; }   // unison twin leans to the other ear
    l = (l * PANL[i]) >> 7;
    r = (r * PAN[i]) >> 7;
    if (BUS_MEL[i]) { mL += l; mR += r; }
    else { rL += l; rR += r; if (i == V_NOISE) nz = a; }
  }

  // ---- chorus on the melodic bus
#if FX_CHORUS
  if (!shed) {
    cbufL[cpos & CMASK] = (int16_t)clip16(mL);
    cbufR[cpos & CMASK] = (int16_t)clip16(mR);
    lfoL += 29000; lfoR += 36500;                            // ~0.30 Hz and ~0.37 Hz
    uint32_t pl = lfoL >> 16, pr = lfoR >> 16;
    int32_t tl = (pl < 32768) ? (int32_t)pl : (int32_t)(65535 - pl);
    int32_t tr = (pr < 32768) ? (int32_t)pr : (int32_t)(65535 - pr);
    int32_t dl = (CBASE << 8) + ((tl * (CDEPTH << 8)) >> 15);
    int32_t dr = (CBASE << 8) + ((tr * (CDEPTH << 8)) >> 15);
    uint32_t il = cpos - (dl >> 8), ir = cpos - (dr >> 8);
    int32_t l0 = cbufL[il & CMASK], l1 = cbufL[(il - 1) & CMASK];
    int32_t r0 = cbufR[ir & CMASK], r1 = cbufR[(ir - 1) & CMASK];
    int32_t wl = l0 + (((l1 - l0) * (dl & 255)) >> 8);
    int32_t wr = r0 + (((r1 - r0) * (dr & 255)) >> 8);
    int32_t cm = fxOn ? cur.chorus : 0;
    mL += (wl * cm) >> 8;
    mR += (wr * cm) >> 8;
    cpos++;
  }
#endif

  // ---- echo (ping-pong-ish: left tap and a half-delay right tap)
  int32_t dry = (mL + mR + rL + rR) >> 1;
  int32_t wet = dbuf[(dpos - dlen) & (DLEN - 1)];
  int32_t wet2 = dbuf[(dpos - (dlen >> 1)) & (DLEN - 1)];
  dlp += (wet - dlp) >> 1;
  dlp2 += (wet2 - dlp2) >> 1;
  dbuf[dpos & (DLEN - 1)] = (int16_t)clip16(((dry * cur.delaySend) >> 8) + ((dlp * cur.delayFb) >> 8));
  dpos++;

  int32_t L = mL + rL + dlp;
  int32_t R = mR + rR + dlp2 - (dlp2 >> 2);

  // ---- reverb
#if FX_REVERB
  if (shed < 2) {
    revAcc += ((((mL + mR) >> 1) * cur.revSend) >> 8) + ((nz * 50) >> 8);
    int32_t wl, wr;
    if ((revTog ^= 1) == 0) {                 // every second frame: run the reverb
      reverbRun(revAcc >> 1, revG, cur.revFb, cur.revDamp, revCL, revCR);
      revAcc = 0;
      wl = (revPL + revCL) >> 1; wr = (revPR + revCR) >> 1;   // midpoint between old and new
      revPL = revCL; revPR = revCR;
    } else { wl = revCL; wr = revCR; }
    int32_t rw = fxOn ? cur.revWet : 0;
    L += (wl * rw) >> 8;
    R += (wr * rw) >> 8;
  }
#endif

  // ---- fades between songs
  if (fadeDir) {
    int32_t f = (int32_t)fade + (fadeDir > 0 ? 1 : -fadeOutRate);
    if (f >= 65535) { f = 65535; fadeDir = 0; }
    if (f <= 0)     { f = 0; fadeDir = 0; pendingSwitch = true; }
    fade = (uint32_t)f;
  }
  if (pendingSwitch) { pendingSwitch = false; startSong(pendingStyle); fadeDir = 1; }

  // ---- auto mode: gamble on a new style now and then
  if (autoMode && autoCnt && --autoCnt == 0) {
    uint8_t n;
    do { n = rr(NUM_STYLES); } while (n == styleIdx);
    pendingStyle = n; fadeDir = -1; fadeOutRate = 1;
    autoCnt = (uint32_t)(150 + rr(271)) * SAMPLE_RATE;   // 2.5 to 7 minutes
  }

  // ---- master: level, fade, warmth, DC block, limiter
  int32_t g = (int32_t)cur.gain * (int32_t)masterVol;     // 128 * 256 = 1.0
  int32_t fg = (int32_t)(fade >> 8);
  L = (((L * g) >> 15) * fg) >> 8;
  R = (((R * g) >> 15) * fg) >> 8;
#if FX_SAT
  shL += (L - shL) >> 5; shR += (R - shR) >> 5;          // low shelf: a little extra body below ~200 Hz
  L += (shL * 70) >> 8;  R += (shR * 70) >> 8;
  L = clip16(L); R = clip16(R);
  L -= (((L * ((L * L) >> 15)) >> 15) * 21845) >> 16;     // cubic soft saturation
  R -= (((R * ((R * R) >> 15)) >> 15) * 21845) >> 16;
#endif
  dcAccL += ((L << 8) - dcAccL) >> 11; L -= dcAccL >> 8;  // ~3 Hz high-pass removes DC offset
  dcAccR += ((R << 8) - dcAccR) >> 11; R -= dcAccR >> 8;
  *outL = (int16_t)softClip(L);
  *outR = (int16_t)softClip(R);
}

// ------------------------------------------------------------------ requests
static void requestStyle(uint8_t idx) { reqStyle = (int8_t)idx; }
static void setAuto(bool on) {
  autoMode = on;
  if (on) {
    autoCnt = (uint32_t)(150 + rr(271)) * SAMPLE_RATE;
    uint8_t n;
    do { n = rr(NUM_STYLES); } while (n == styleIdx);
    requestStyle(n);
  }
}

// ------------------------------------------------------------------ PWM quantiser
// The PWM has only about 11.5 bits at 44.1 kHz (about 3000 steps). Plain truncation turns quiet
// passages and reverb tails into grit. Half an LSB of triangular dither removes that, and first-order
// error feedback pushes the leftover noise up towards 20 kHz, away from the ear and into the RC filter.
static inline int32_t pwmQuant(int32_t y, int32_t half, int32_t &err, uint32_t &seed) {
  seed = seed * 1664525u + 1013904223u;
  int32_t r1 = (int32_t)((seed >> 16) & 0x7FFF);
  seed = seed * 1664525u + 1013904223u;
  int32_t r2 = (int32_t)((seed >> 16) & 0x7FFF);
  int32_t d = (r1 + r2 - 32767) >> 1;                    // triangular, +-0.5 LSB (one LSB = 32768 here)
  int32_t u = y * half + err + d;
  int32_t q = (u + 16384) >> 15;
  err = u - (q << 15);
  return half + q;
}

// ================================================================== S/PDIF encoder
// 16-bit stereo, biphase-mark coded. One "cell" is half a bit; the PIO sends one
// cell per clock, so a frame is 128 cells = 4 words (cell 0 is bit 0 of a word).
// Subframe (32 slots): 0-3 preamble, 4-27 audio (16-bit data in slots 12-27, LSB
// first), 28 V, 29 U, 30 channel status, 31 even parity over slots 4-31.
static uint16_t bmcByte[2][256];     // [level before][data byte] -> 16 cells, last cell = bit 15
static uint8_t  bmcNib[2][16];       // same for 4 data bits -> 8 cells
static uint8_t  preTab[3][2];        // [B, M, W][level before] -> 8 cells
static uint8_t  csBits[24];          // 192 bits of channel status
static uint8_t  spLevel = 0;         // level of the last cell sent
static uint8_t  spFrame = 0;         // frame number inside the 192-frame block

static uint8_t preFromString(const char *t) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) if (t[i] == '1') v |= (uint8_t)(1u << i);
  return v;
}
static void spdifInit() {
  for (int lvl = 0; lvl < 2; lvl++) {
    for (int v = 0; v < 256; v++) {
      uint32_t cells = 0; int l = lvl;
      for (int b = 0; b < 8; b++) {
        l ^= 1;                                  // every bit starts with a transition
        cells |= (uint32_t)l << (2 * b);
        if ((v >> b) & 1) l ^= 1;                // a 1 has another one mid-bit
        cells |= (uint32_t)l << (2 * b + 1);
      }
      bmcByte[lvl][v] = (uint16_t)cells;
    }
    for (int v = 0; v < 16; v++) {
      uint32_t cells = 0; int l = lvl;
      for (int b = 0; b < 4; b++) {
        l ^= 1; cells |= (uint32_t)l << (2 * b);
        if ((v >> b) & 1) l ^= 1;
        cells |= (uint32_t)l << (2 * b + 1);
      }
      bmcNib[lvl][v] = (uint8_t)cells;
    }
  }
  // preambles B (block start), M (left), W (right); first column = previous cell was 0
  static const char *PRE0[3] = {"11101000", "11100010", "11100100"};
  static const char *PRE1[3] = {"00010111", "00011101", "00011011"};
  for (int i = 0; i < 3; i++) { preTab[i][0] = preFromString(PRE0[i]); preTab[i][1] = preFromString(PRE1[i]); }
  memset(csBits, 0, sizeof(csBits));
  csBits[0] = 0x04;      // consumer, PCM audio, copying permitted
  csBits[3] = 0x00;      // 44.1 kHz, clock accuracy level II (1000 ppm)
  spLevel = 0; spFrame = 0;
}

static inline uint64_t spdifSub(int16_t sample, uint8_t cbit, int pre) {
  uint32_t audio = (uint16_t)sample;
  uint8_t  par = (uint8_t)(__builtin_parity(audio) ^ cbit);     // V = U = 0
  uint8_t  nib = (uint8_t)((cbit << 2) | (par << 3));
  uint8_t  p8 = preTab[pre][spLevel];
  uint8_t  lvl = p8 >> 7;
  uint16_t c0 = bmcByte[lvl][0];                 lvl = c0 >> 15;   // slots 4-11 (aux + 16-bit padding)
  uint16_t c1 = bmcByte[lvl][audio & 255];       lvl = c1 >> 15;   // slots 12-19
  uint16_t c2 = bmcByte[lvl][audio >> 8];        lvl = c2 >> 15;   // slots 20-27
  uint8_t  c3 = bmcNib[lvl][nib];                lvl = c3 >> 7;    // slots 28-31
  spLevel = lvl;
  return (uint64_t)p8 | ((uint64_t)c0 << 8) | ((uint64_t)c1 << 24) |
         ((uint64_t)c2 << 40) | ((uint64_t)c3 << 56);
}

static inline void spdifFrame(int16_t l, int16_t r, uint32_t *w) {
  uint8_t cbit = (csBits[spFrame >> 3] >> (spFrame & 7)) & 1;
  uint64_t a = spdifSub(l, cbit, spFrame == 0 ? 0 : 1);
  uint64_t b = spdifSub(r, cbit, 2);
  w[0] = (uint32_t)a; w[1] = (uint32_t)(a >> 32);
  w[2] = (uint32_t)b; w[3] = (uint32_t)(b >> 32);
  if (++spFrame >= 192) spFrame = 0;
}

// ================================================================== RP2040 layer
#ifndef HOST_TEST

static int16_t  ringL[RING_SIZE], ringR[RING_SIZE];
static volatile uint32_t rdIdx = 0;      // PWM read position (real time)
static volatile uint32_t wrIdx = 0;
static volatile uint32_t rdSp = 0;       // S/PDIF encoder read position (a little ahead)
static volatile bool engineReady = false; // core 0 has finished setting the engine up
static volatile uint32_t underruns = 0;
static int32_t  lastL = 0, lastR = 0;
static uint32_t wrapTop = 3000, wrapHalf = 1500;
static uint     pwmSlice;
static uint32_t maxBlockUs = 0;
static uint32_t sumBlockUs = 0, nBlocks = 0;       // for the average load

#if ENABLE_PWM
  #define FREE_IDX rdIdx
#else
  #define FREE_IDX rdSp
#endif

#if defined(PWM_DEFAULT_IRQ_NUM)
  #define BOX_PWM_IRQ PWM_DEFAULT_IRQ_NUM()
#else
  #define BOX_PWM_IRQ PWM_IRQ_WRAP
#endif

static int32_t  pwmErrL __attribute__((unused)) = 0, pwmErrR __attribute__((unused)) = 0;
static uint32_t pwmSeedL __attribute__((unused)) = 0x1234567u, pwmSeedR __attribute__((unused)) = 0x7654321u;
static inline uint16_t toLevel(int32_t y, int32_t &err, uint32_t &seed) {
  int32_t lv = pwmQuant(y, (int32_t)wrapHalf, err, seed);
  if (lv < 0) lv = 0;
  if (lv > (int32_t)wrapTop) lv = (int32_t)wrapTop;
  return (uint16_t)lv;
}

#if ENABLE_PWM
static void __not_in_flash_func(pwmIrq)() {
  pwm_clear_irq(pwmSlice);
  int32_t l, r;
  if (rdIdx != wrIdx) {
    __dmb();
    uint32_t i = rdIdx & (RING_SIZE - 1);
    l = ringL[i]; r = ringR[i];
    rdIdx = rdIdx + 1;
    lastL = l; lastR = r;
  } else { l = lastL; r = lastR; underruns = underruns + 1; }
#if PWM_STEREO
  pwm_set_gpio_level(AUDIO_PIN, toLevel(l, pwmErrL, pwmSeedL));
  pwm_set_gpio_level(AUDIO_PIN_R, toLevel(r, pwmErrR, pwmSeedR));
#else
  pwm_set_gpio_level(AUDIO_PIN, toLevel((l + r) >> 1, pwmErrL, pwmSeedL));
#endif
}
#endif

// ---- S/PDIF: PIO shifts out one cell per clock, DMA ping-pongs between blocks
#if ENABLE_SPDIF
#define SP_FRAMES  128                         // frames per block (2.9 ms)
#define SP_WORDS   (SP_FRAMES * 4)
#define SP_BLOCKS  8                           // power of two
static uint32_t spBuf[SP_BLOCKS][SP_WORDS];
static volatile uint32_t spPlayed = 0;         // blocks the DMA has finished
static uint32_t spEncoded = 0;                 // blocks written so far
static volatile uint32_t spUnder = 0;          // times the DMA ran out of encoded data
static int spChA = -1, spChB = -1, spSm = -1;
static PIO spPio = pio0;
static const uint16_t spPioProg[1] = { 0x6001 };   // out pins, 1   (one cell per PIO clock)

static void __not_in_flash_func(spdifDmaIrq)() {
  for (int k = 0; k < 2; k++) {
    uint32_t n = spPlayed;
    int ch = (n & 1) ? spChB : spChA;          // A plays even blocks, B plays odd
    if (!(dma_hw->ints0 & (1u << ch))) return;
    dma_hw->ints0 = 1u << ch;
    spPlayed = n + 1;
    if (spEncoded <= n + 2) spUnder = spUnder + 1;
    dma_channel_set_read_addr(ch, spBuf[(n + 2) & (SP_BLOCKS - 1)], false);
    dma_channel_set_trans_count(ch, SP_WORDS, false);
  }
}

// Encode as many blocks as the DMA has freed and the render side has data for.
static void __not_in_flash_func(spdifService)() {
  while (spEncoded < spPlayed + SP_BLOCKS && (uint32_t)(wrIdx - rdSp) >= SP_FRAMES) {
    __dmb();
    uint32_t *dst = spBuf[spEncoded & (SP_BLOCKS - 1)];
    uint32_t r = rdSp;
    for (int i = 0; i < SP_FRAMES; i++) {
      uint32_t k = (r + i) & (RING_SIZE - 1);
      spdifFrame(ringL[k], ringR[k], dst + 4 * i);
    }
    rdSp = r + SP_FRAMES;
    spEncoded++;
  }
}

static void setupSpdif(uint32_t pwmPeriod) {
  spdifService();                              // top up the first blocks (setup() already primed them)
  pio_program_t prog;
  memset(&prog, 0, sizeof(prog));
  prog.instructions = spPioProg; prog.length = 1; prog.origin = -1;
  uint off = pio_add_program(spPio, &prog);
  spSm = pio_claim_unused_sm(spPio, true);
  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, off, off);
  sm_config_set_out_pins(&c, SPDIF_PIN, 1);
  sm_config_set_out_shift(&c, true, true, 32);           // LSB first, autopull every 32 cells
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  // 128 cells per frame, and the PWM sample period is pwmPeriod clocks: the two
  // outputs share one clock and can never drift apart.
  sm_config_set_clkdiv_int_frac(&c, pwmPeriod / 128, (pwmPeriod % 128) * 2);
  pio_gpio_init(spPio, SPDIF_PIN);
  gpio_set_drive_strength(SPDIF_PIN, GPIO_DRIVE_STRENGTH_8MA);
  gpio_set_slew_rate(SPDIF_PIN, GPIO_SLEW_RATE_FAST);
  pio_sm_set_consecutive_pindirs(spPio, spSm, SPDIF_PIN, 1, true);
  pio_sm_init(spPio, spSm, off, &c);

  spChA = dma_claim_unused_channel(true);
  spChB = dma_claim_unused_channel(true);
  for (int k = 0; k < 2; k++) {
    int ch = k ? spChB : spChA, other = k ? spChA : spChB;
    dma_channel_config dc = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, true);
    channel_config_set_write_increment(&dc, false);
    channel_config_set_dreq(&dc, pio_get_dreq(spPio, spSm, true));
    channel_config_set_chain_to(&dc, other);
    dma_channel_configure(ch, &dc, &spPio->txf[spSm], spBuf[k], SP_WORDS, false);
    dma_channel_set_irq0_enabled(ch, true);
  }
  irq_add_shared_handler(DMA_IRQ_0, spdifDmaIrq, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
  irq_set_enabled(DMA_IRQ_0, true);
}

static void startSpdif() {
  dma_channel_start(spChA);                    // fills the PIO FIFO
  pio_sm_set_enabled(spPio, spSm, true);
}
#endif

// Render until the ring is full. With service = true the S/PDIF encoder is kept fed in
// between (single-core build); with the synth on core 1 core 0 does that itself.
static void __attribute__((noinline)) __not_in_flash_func(renderBlocks)(bool service) {
  (void)service;
  while ((uint32_t)(wrIdx - FREE_IDX) < (RING_SIZE - 64)) {
    uint32_t t0 = micros();
    uint32_t w = wrIdx;
    for (int i = 0; i < 32; i++) {
      uint32_t k = w & (RING_SIZE - 1);
      renderFrame(&ringL[k], &ringR[k]);
      w++;
    }
    __dmb();                                   // samples are in memory before the index moves
    wrIdx = w;
    uint32_t dt = micros() - t0;
    if (dt > maxBlockUs) maxBlockUs = dt;
    sumBlockUs += dt; nBlocks++;
    shedUpdate((dt << 8) / 725u);                 // the budget for 32 samples is about 725 us
#if ENABLE_SPDIF
    if (service) spdifService();
#endif
  }
#if ENABLE_SPDIF
  if (service) spdifService();
#endif
}

static void startAudio() {
  uint32_t clk = clock_get_hz(clk_sys);
  wrapTop = clk / SAMPLE_RATE - 1;
  wrapHalf = wrapTop / 2;
  uint32_t period = wrapTop + 1;               // clocks per sample
#if ENABLE_PWM
  gpio_set_function(AUDIO_PIN, GPIO_FUNC_PWM);
#if PWM_STEREO
  gpio_set_function(AUDIO_PIN_R, GPIO_FUNC_PWM);
#endif
  pwmSlice = pwm_gpio_to_slice_num(AUDIO_PIN);
  pwm_config cfg = pwm_get_default_config();
  pwm_config_set_clkdiv(&cfg, 1.0f);
  pwm_config_set_wrap(&cfg, wrapTop);
  pwm_init(pwmSlice, &cfg, false);
  pwm_set_gpio_level(AUDIO_PIN, wrapHalf);
#if PWM_STEREO
  pwm_set_gpio_level(AUDIO_PIN_R, wrapHalf);
#endif
  pwm_clear_irq(pwmSlice);
  pwm_set_irq_enabled(pwmSlice, true);
  irq_set_exclusive_handler(BOX_PWM_IRQ, pwmIrq);
  irq_set_enabled(BOX_PWM_IRQ, true);
#endif
#if ENABLE_SPDIF
  setupSpdif(period);
  startSpdif();
#endif
#if ENABLE_PWM
  pwm_set_enabled(pwmSlice, true);
#endif
  (void)period;
}

// ------------------------------------------------------------------ controls
static int8_t  encAcc = 0;
static uint8_t encPrev = 0;
static const int8_t encTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static void onEncoder(int dir) {
  autoMode = false;
  uint8_t n = (styleIdx + NUM_STYLES + dir) % NUM_STYLES;
  requestStyle(n);
}

#define VOL_STEP 10                           // master volume change per click while the knob is held down
static bool volTurned = false;                // the knob was turned while pressed: this press was a volume change

static void bumpVol(int dir) {
  int v = (int)masterVol + dir * VOL_STEP;
  masterVol = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
  volTurned = true;
  statusDirty = true;
}

static void pollEncoder() {
  uint8_t cur2 = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  int8_t d = encTable[(encPrev << 2) | cur2];
  encPrev = cur2;
  encAcc += d;
  int8_t step = 0;
  if (encAcc >= ENC_TRANSITIONS_PER_STEP)       { encAcc = 0; step = +1; }
  else if (encAcc <= -ENC_TRANSITIONS_PER_STEP) { encAcc = 0; step = -1; }
  if (step) {
    if (digitalRead(ENC_SW) == LOW) bumpVol(step);   // button held: volume
    else onEncoder(step);                            // otherwise: style
  }
}

static void pollButton() {
  static bool down = false;
  static uint32_t t0 = 0;
  bool d = digitalRead(ENC_SW) == LOW;
  uint32_t now = millis();
  if (d && !down) { down = true; t0 = now; volTurned = false; encAcc = 0; }
  else if (!d && down) {
    if (!volTurned) {
      if (now - t0 > 800) setAuto(true);                      // long press: AUTO mode
      else if (now - t0 > 30) requestStyle(styleIdx);         // short press: re-roll
    }
    down = false; volTurned = false; encAcc = 0;
  }
}

static void printStatus() {
  char b[96];
  snprintf(b, sizeof(b), "[box] %s | key %s | %d bpm | %s | vol %u", STYLE_NAMES[styleIdx],
           NOTE_NAMES[song.tonic % 12], song.bpm, autoMode ? "AUTO" : "locked",
           (unsigned)masterVol);
  Serial.println(b);
}

// ------------------------------------------------------------------ remembered volume
// The volume is kept in the RP2040's flash (EEPROM emulation) and restored at power-up. It is written
// once, VOL_SAVE_MS after the last change, and only if it differs from what is stored, so the flash
// sees a write only when you actually settle on a new level. The write briefly pauses the chip
// (tens of ms): you may hear one tiny blip a few seconds after you stop turning the volume.
#define VOL_SAVE_MS 3000
#define VOL_MIN_START 16                      // a saved "0" would look like a dead box, so start at 16 at least
static uint8_t  volSaved = MASTER_DEFAULT;
static uint8_t  volSeen = MASTER_DEFAULT;
static uint32_t volChangedAt = 0;

static void volLoad() {
  EEPROM.begin(16);
  if (EEPROM.read(0) == 0xC5 && (uint8_t)(EEPROM.read(1) ^ EEPROM.read(2)) == 0xFF) {
    uint8_t v = EEPROM.read(1);
    masterVol = v < VOL_MIN_START ? VOL_MIN_START : v;
  }
  volSaved = volSeen = masterVol;
}

static void volPoll() {
  uint32_t now = millis();
  if (masterVol != volSeen) { volSeen = masterVol; volChangedAt = now; }
  else if (volSeen != volSaved && (uint32_t)(now - volChangedAt) >= VOL_SAVE_MS) {
    EEPROM.write(0, 0xC5);
    EEPROM.write(1, masterVol);
    EEPROM.write(2, (uint8_t)~masterVol);
    EEPROM.commit();
    volSaved = masterVol;
  }
}

static void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if ((c >= '1' && c <= '9' && c - '1' < NUM_STYLES) || (c == '0' && NUM_STYLES >= 10)) {
      autoMode = false; requestStyle(c == '0' ? 9 : c - '1');
    }
    else if (c == 'c') { autoMode = false; requestStyle(10); }
    else if (c == 'l') { autoMode = false; requestStyle(11); }
    else if (c == 'n') onEncoder(+1);
    else if (c == 'a') setAuto(true);
    else if (c == 'r') requestStyle(styleIdx);
    else if (c == '+') { masterVol = masterVol > 239 ? 255 : masterVol + 16; statusDirty = true; }
    else if (c == '-') { masterVol = masterVol < 16 ? 0 : masterVol - 16; statusDirty = true; }
    else if (c == 'f') { fxOn = !fxOn; Serial.println(fxOn ? "[box] fuller sound ON" : "[box] fuller sound OFF"); }
    else if (c == 'p') {
      float cpu = (float)maxBlockUs * SAMPLE_RATE / (32.0f * 1e6f) * 100.0f;
      float avg = nBlocks ? (float)sumBlockUs / (float)nBlocks * SAMPLE_RATE / (32.0f * 1e6f) * 100.0f : 0.0f;
      char b[120];
#if ENABLE_SPDIF
      snprintf(b, sizeof(b), "[box] CPU avg %.1f%% peak %.1f%%  shed %u  pwm underruns %u  spdif underruns %u  layers %02x",
               avg, cpu, (unsigned)shed, (unsigned)underruns, (unsigned)spUnder, song.layers);
#else
      snprintf(b, sizeof(b), "[box] CPU avg %.1f%% peak %.1f%%  shed %u  pwm underruns %u  layers %02x",
               avg, cpu, (unsigned)shed, (unsigned)underruns, song.layers);
#endif
      Serial.println(b);
      maxBlockUs = 0; sumBlockUs = 0; nBlocks = 0;
      printStatus();
    } else if (c == '?') {
      Serial.println("1-9 and 0 style, c Celtic, l Lofi, n next, a auto, r re-roll, +/- volume, f fuller on/off, p status");
    }
  }
}

bool core1_separate_stack = true;          // gives core 1 an 8 KB stack (Arduino-Pico looks for this)

void setup() {
  Serial.begin(115200);
  initTables();
  spdifInit();
  rngState = rp2040.hwrand32() ^ micros();
  if (rngState == 0) rngState = 2463534242UL;
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encPrev = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  volLoad();                                      // restore the saved volume
  startSong(rr(NUM_STYLES));                      // gamble on the first style
  fade = 0; fadeDir = 1;
  autoMode = true;
  autoCnt = (uint32_t)(150 + rr(271)) * SAMPLE_RATE;
  engineReady = true;                             // lets core 1 start rendering
#if USE_CORE1
  while ((uint32_t)(wrIdx - FREE_IDX) < (RING_SIZE - 128)) delay(1);   // wait for the pre-fill
#if ENABLE_SPDIF
  spdifService();
#endif
#else
  renderBlocks(true);                             // pre-fill before the output starts
#endif
  startAudio();
}

void loop() {
#if USE_CORE1
#if ENABLE_SPDIF
  spdifService();
#endif
#else
  renderBlocks(true);
#endif
  pollEncoder();
  pollButton();
  pollSerial();
  volPoll();
  if (statusDirty) { statusDirty = false; printStatus(); }
}

#if USE_CORE1
void setup1() {}
void loop1() {                                    // core 1: the synthesizer
  if (!engineReady) return;
  renderBlocks(false);
  delayMicroseconds(150);
}
#endif

#else
// ================================================================== host test harness
static FILE *noteFile = NULL;
static uint64_t gSamples = 0;
static long badNotes = 0, totalNotes = 0;

static void noteLog(int voice, int midi) {
  int pc = ((midi - song.tonic) % 12 + 12) % 12;
  bool ok = false;
  for (int i = 0; i < cur.melLen; i++) if (cur.mel[i] == pc) ok = true;
  for (int i = 0; i < 7; i++) if (cur.chd[i] == pc) ok = true;
  totalNotes++;
  if (!ok) badNotes++;
  if (noteFile) fprintf(noteFile, "%.3f,%d,%d,%d,%d\n", (double)gSamples / SAMPLE_RATE, voice, midi,
                    song.tonic, ok ? 1 : 0);
}

static void wavHeader(FILE *f, uint32_t n) {         // stereo 16-bit
  uint32_t byteRate = SAMPLE_RATE * 4, dataLen = n * 4, riff = 36 + dataLen;
  uint16_t fmt = 1, ch = 2, align = 4, bits = 16;
  uint32_t sr = SAMPLE_RATE, fmtLen = 16;
  fwrite("RIFF", 1, 4, f); fwrite(&riff, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
  fwrite(&fmtLen, 4, 1, f); fwrite(&fmt, 2, 1, f); fwrite(&ch, 2, 1, f);
  fwrite(&sr, 4, 1, f); fwrite(&byteRate, 4, 1, f); fwrite(&align, 2, 1, f);
  fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&dataLen, 4, 1, f);
}

// ---- independent S/PDIF decoder: reads the cell stream like a receiver would
static int cellAt(const uint32_t *w, uint64_t i) { return (w[i >> 5] >> (i & 31)) & 1; }

static long spdifVerify(const int16_t *L, const int16_t *R, const uint32_t *w, uint32_t nframes,
                        long &blocks) {
  long errs = 0;
  uint8_t cs[24]; memset(cs, 0, sizeof(cs));
  static const char *P0[3] = {"11101000", "11100010", "11100100"};   // B, M, W after a 0
  blocks = 0;
  for (uint32_t f = 0; f < nframes; f++) {
    int ff = f % 192;
    int cbitSeen[2] = {0, 0};
    for (int sub = 0; sub < 2; sub++) {
      uint64_t base = ((uint64_t)f * 2 + sub) * 64;
      int prev = base ? cellAt(w, base - 1) : 0;
      // preamble: with prev = 1 the pattern is inverted
      int want = sub ? 2 : (ff == 0 ? 0 : 1);
      for (int i = 0; i < 8; i++) {
        int c = cellAt(w, base + i);
        int expect = (P0[want][i] == '1') ^ prev;
        if (c != expect) { errs++; break; }
      }
      int lvl = cellAt(w, base + 7);
      uint32_t bits = 0;                          // slot s -> bit s
      for (int slot = 4; slot < 32; slot++) {
        int c0 = cellAt(w, base + 2 * slot), c1 = cellAt(w, base + 2 * slot + 1);
        if (c0 == lvl) errs++;                    // every bit cell must start with a transition
        if (c1 != c0) bits |= 1u << slot;
        lvl = c1;
      }
      int ones = __builtin_popcount(bits >> 4);
      if (ones & 1) errs++;                       // even parity over slots 4..31
      if (bits & 0xFFu << 4) errs++;              // slots 4..11 (aux/padding) must be 0
      int16_t got = (int16_t)((bits >> 12) & 0xFFFF);
      if (got != (sub ? R[f] : L[f])) errs++;
      if (bits & (1u << 28)) errs++;              // validity flag clear
      if (bits & (1u << 29)) errs++;              // user bit clear
      cbitSeen[sub] = (bits >> 30) & 1;
    }
    if (cbitSeen[0] != cbitSeen[1]) errs++;
    if (cbitSeen[0]) cs[ff >> 3] |= (uint8_t)(1u << (ff & 7));
    if (ff == 191) {                              // end of block: compare channel status
      static const uint8_t expect[24] = {0x04};
      if (memcmp(cs, expect, 24) != 0) errs++;
      memset(cs, 0, sizeof(cs));
      blocks++;
    }
  }
  return errs;
}

int main(int argc, char **argv) {
  if (argc < 5) { printf("usage: %s style secs seed out.wav [log.csv] [master]\n", argv[0]); return 1; }
  int style = atoi(argv[1]); double secs = atof(argv[2]);
  uint32_t seed = (uint32_t)atoi(argv[3]); const char *out = argv[4];
  if (argc > 5 && strcmp(argv[5], "-") != 0) noteFile = fopen(argv[5], "w");
  if (argc > 6) masterVol = (uint8_t)atoi(argv[6]);
  if (getenv("FX_OFF")) fxOn = 0;
  initTables(); spdifInit();
  rngState = seed ? seed : 1;
  autoMode = false;
  startSong(style);
  fade = 65535; fadeDir = 0;
  uint32_t n = (uint32_t)(secs * SAMPLE_RATE);
  int16_t *bl = (int16_t *)malloc(n * 2), *br = (int16_t *)malloc(n * 2);
  uint32_t *words = (uint32_t *)malloc((size_t)n * 16);
  int32_t peak = 0; double sl = 0, sr = 0, sum = 0, slr = 0; long clipped = 0, near = 0;
  for (uint32_t i = 0; i < n; i++, gSamples++) {
    int16_t l, r;
    renderFrame(&l, &r);
    bl[i] = l; br[i] = r;
    spdifFrame(l, r, words + 4 * (size_t)i);
    int32_t a = l < 0 ? -l : l, b2 = r < 0 ? -r : r;
    if (b2 > a) a = b2;
    if (a > peak) peak = a;
    if (a >= 32767) clipped++;
    if (a > 24000) near++;
    sl += (double)l * l; sr += (double)r * r; slr += (double)l * r; sum += l + r;
  }
  FILE *f = fopen(out, "wb");
  wavHeader(f, n);
  for (uint32_t i = 0; i < n; i++) { fwrite(&bl[i], 2, 1, f); fwrite(&br[i], 2, 1, f); }
  fclose(f);
  long blocks = 0;
  long errs = spdifVerify(bl, br, words, n, blocks);
  double rl = sqrt(sl / n), rr2 = sqrt(sr / n);
  printf("%-12s key %-2s %3d bpm | peak %5d rms %5.0f/%5.0f corr %.2f dc %4.0f clip %ld near %.3f%% | "
         "notes %ld off-scale %ld | layers %02x | spdif errs %ld (%ld blocks)\n",
         cur.name, NOTE_NAMES[song.tonic % 12], song.bpm, peak, rl, rr2,
         (sl > 0 && sr > 0) ? slr / sqrt(sl * sr) : 0.0, sum / (2.0 * n), clipped,
         100.0 * near / n, totalNotes, badNotes, song.layers, errs, blocks);
  if (noteFile) fclose(noteFile);
  return errs ? 2 : 0;
}
#endif
