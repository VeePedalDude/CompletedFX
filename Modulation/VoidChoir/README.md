# The Ancient Void Choir of Discarded Gears

A mechanical 12-voice chorus with a grain arpeggiator and a clock-driven modulation engine. It started as a chase for an old rack unit's super-saturated 12-voice chorus. My 8-bit experiments got folded into it along the way:
- the stepped triangle from the NES bass channel is the main LFO;
- the grain windows are stepped the same way;
- every LFO divides down from one master clock.

The result is 12 voices locked to corroded gear teeth. Fast rates feel like a sequencer and slow rates feel glacial.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## How it works

- **Choir:** 12 delay voices, each with its own spread, depth, speed and phase. A third of them ride the stepped triangle on the main buffer. The rest ride PWM A or PWM B on a second buffer that also gets the grains.
- **Grains:** two pitched-up grain lanes under stepped windows, gated by PWM A and B. Lane A plays an octave and a fifth up (3x) and lane B plays 2.5x. Hold FS2 and they become a 6-step arpeggiator that also steps the base delay. The steps are hard on purpose; each grain picks up its new pitch only as it starts, so steps don't click.
- **Low lane:** everything below 120 Hz skips the choir and stays tight and centred, for thumping on a 7- or 8-string.
- **Sub:** the flip-flop octave down from the Parasit Studio experiments that didn't make the cut last time, now tracked cleanly.
- **Feedback swell:** hold FS1 and the feedback swells into self-oscillation. It rings out when you let go.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Base: centre delay, tight metallic to wide (8–26 ms) |
| KNOB_2 | Depth (0–4 ms) |
| KNOB_3 | Mix: dry to full wet |
| KNOB_4 | Rate: master clock, glacial (0.03 Hz) to frantic (5 Hz) |
| KNOB_5 | Drive: CCW clean, CW saturated (wet only, loudness held). With Crush on, it also sets how hard it crushes |
| KNOB_6 | Duty: PWM gate width |
| SW1 | Crush |
| SW2 | Sub (octave down) |
| SW3 | Link B: PWM B locked to the rotor clock |
| SW4 | Link A: PWM A locked to the rotor clock |
| FS1 | Tap = bypass. Hold = feedback swell; it works from bypass too, rings out, then goes back to bypass |
| FS2 | Hold = rotor (6-step grain arpeggiator); LED_2 ticks the clock |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes the crush bits and blend, the swell times, the low-lane crossover, the grain lane pitches and the rotor patterns.
- `KNOB_FULL_SCALE` is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common).

`VoidChoir.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
