# SaturnVerb

A Sega Saturn sound chip (SCSP) running inside the pedal. The Saturn had no fixed reverb: each game loaded its own program, up to 128 steps, into the chip's effect DSP. This sketch emulates that DSP and runs reverb programs on it one step at a time, so the reverb comes out with the chip's own grain. Emulated parts include:

- the 24-bit accumulator
- 13-bit coefficients
- the 16-bit "float" sample memory
- modulated, interpolated reads

There are eight programs: ROOM, HALL, PLATE, ECHO, MULTI-TAP, SWELL, CHORUS-VERB and ECHO-VERB. On top of them sit LO-FI, a ducker, an extra feedback loop, Freeze and Infinite. There's also the SATURN BOOST: fixed gain staging, named after the console's audio path.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

Every knob works the same way: more = more.

| Control | Job |
|---|---|
| KNOB_1 | Mix: dry → wet |
| KNOB_2 | Decay: short → long (echo programs: how many repeats) |
| KNOB_3 | Size: small → huge; also how much SW4 feeds back |
| KNOB_4 | Drive: clean boost up to halfway, then the chip's own clipping and grit |
| KNOB_5 | Pre-delay 0–200 ms (ECHO / MULTI-TAP / ECHO-VERB: the echo time; SWELL: how slowly it swells in) |
| KNOB_6 | Mod: off → a deeper, faster wobble in the tail |
| SW1 | Program scroll: each flip steps ROOM → HALL → PLATE → ECHO → MULTI-TAP → SWELL → CHORUS-VERB → ECHO-VERB. LED_2 blinks the program number |
| SW2 | LO-FI: half the sample rate and 12-bit linear sample memory |
| SW3 | Duck: the reverb backs off while you play and blooms when you stop |
| SW4 | Feedback: an extra loop from the chip's output back to its input (Size sets how much) |
| FS1 | Bypass (on release). LED_1 lit when on |
| FS2 | Hold: Freeze (LED_2 solid) |
| FS1 + FS2 | Infinite feedback on/off (LED_2 flashes), with a leveller so it can ring indefinitely |

## Pre and post conditioning

The conditioning is fixed and set in the TWEAK ZONE.

**In:**
- EXTS boost, `PRE_BOOST_DB`. Default 0 dB. Raise it for a weak pickup or a grittier chip.
- Subsonic and ultrasonic cut.
- Soft input gate: −60 dBFS, 2:1, at most 18 dB of reduction. It never fully mutes, and reverb tails ring out untouched.

**Out (the SATURN BOOST):**
- Mixer boost, `POST_BOOST_DB`. Default +6 dB, which is one step of the chip's 6 dB mixer.
- DAC smoothing: subsonic and ultrasonic cut.
- The "16-bit wall": a smooth limiter and soft clip.

Bypass passes your untouched input, so the effect comes in louder than bypass. With DRIVE adding up to +9 dB of its own, keep `PRE_BOOST_DB` + `POST_BOOST_DB` at about +12 or less if you don't want it squashed.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- TerrariumDuino.h is pasted into the sketch, so there are no extra files to add.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.

`SaturnVerb.txt` is a plain-text copy of the `.ino`, for reading on any device.

## The DSP programs

The `dsp/` folder holds the SCSP microprograms as source (`.scsp`). The sketch already has them compiled in, so you only need these to study or change a program's internals.

- ROOM is jo_engine's reverb (MIT License, Copyright (c) 2012-2026 Johannes Fetz, github.com/johannes-fetz/joengine), with one all-pass given a modulated read.
- HALL, PLATE, ECHO, MULTI-TAP, CHORUS-VERB and ECHO-VERB were written for this pedal.
- SWELL runs HALL with a swell on its input.
- The modulated-read behaviour follows MAME's scspdsp.cpp (BSD-3).
