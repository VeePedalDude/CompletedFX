# SaturnMod

The Sega Saturn sound chip (SCSP) from [SaturnVerb](../../Reverb/SaturnVerb/), turned into a modulation pedal. The chip's effect DSP could do two things the Saturn's reverbs never used:

- reads from its delay memory at an address a signal moves, smoothly, with an interpolating fraction
- a multiplier driven by a signal

Those two features make chorus, flanging, phasing, tremolo and pitch shifting. This sketch emulates the DSP and runs nine modulation programs written for it, one step at a time. Each program's LFO feeds the chip through its own inputs.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

Every knob works the same way: more = more.

| Control | Job |
|---|---|
| KNOB_1 | Rate: slow → fast (RING MOD: the carrier's pitch; ROTARY: the slow speed) |
| KNOB_2 | Depth |
| KNOB_3 | Feedback: per program (see below) |
| KNOB_4 | Drive: clean boost up to halfway, then the chip saturates |
| KNOB_5 | Tone: dark → bright (the wet) |
| KNOB_6 | Mix: dry → wet |
| SW1 | Program scroll: each flip steps to the next program. LED_2 blinks its number |
| SW2 | LO-FI: half the sample rate and 12-bit linear sample memory |
| SW3 | Wave scroll: each flip steps to the next LFO shape. LED_2 blinks its number. A new shape glides in, so it never clicks |
| SW4 | Dynamic: depth (and a little rate) follows how hard you play |
| FS1 | Bypass (on release). LED_1 lit when on |
| FS2 | Hold: Ramp. The rate speeds up while held and slows back when you let go. On ROTARY it's the fast/slow switch, and the horn and drum change speed at different rates |
| FS1 + FS2 | Tap both together: tap tempo. LED_2 flashes the tempo; turn Rate to leave it |

### Programs (SW1)

| # | Program | KNOB_3 Feedback does |
|---|---|---|
| 1 | CHORUS: three voices | third voice level |
| 2 | FLANGER | regeneration |
| 3 | VIBRATO | regeneration |
| 4 | PHASER: four stages | feedback |
| 5 | TREMOLO | chop: smooth → square |
| 6 | HARMONIC TREM: lows and highs swap | crossover 200 Hz → 2 kHz |
| 7 | RING MOD | carrier wobble |
| 8 | ROTARY: horn and drum | horn ↔ drum balance |
| 9 | DETUNE: voices shifted up and down | regeneration |

### Waves (SW3)

1 Sine, 2 Triangle, 3 Square, 4 Ramp up, 5 Ramp down, 6 Random steps, 7 Random drift.

ROTARY always spins. On RING MOD the carrier takes the shape.

## Pre and post conditioning

The conditioning is the same as SaturnVerb's: fixed, and set in the TWEAK ZONE.

**In:**
- EXTS boost, `PRE_BOOST_DB`. Default 0 dB.
- Subsonic and ultrasonic cut.
- Soft input gate: −60 dBFS, 2:1, at most 18 dB of reduction. It never fully mutes.

**Out (the SATURN BOOST):**
- Mixer boost, `POST_BOOST_DB`. Default +6 dB, which is one step of the chip's 6 dB mixer.
- DAC smoothing: subsonic and ultrasonic cut.
- The "16-bit wall": a smooth limiter and soft clip.

Bypass passes your untouched input, so the effect comes in louder than bypass.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- TerrariumDuino.h is pasted into the sketch, so there are no extra files to add.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes sweep depths, rate range, ramp times, rotary speeds and edge smoothing.

`SaturnMod.txt` is a plain-text copy of the `.ino`, for reading on any device.

## The DSP programs

The `dsp/` folder holds the SCSP microprograms as source (`.scsp`), all written for this pedal. The sketch already has them compiled in, so you only need these to study or change a program's internals. VIBRATO runs the flanger program, and RING MOD runs the tremolo program. The modulated-read and signal-multiplier behaviour follows MAME's scspdsp.cpp (BSD-3).
