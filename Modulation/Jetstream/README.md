# Jetstream

A classic flanger with every control put to work. A copy of your signal is delayed by a fraction of a millisecond up to about 20 ms and mixed back in. Where the two cancel you get notches, and sweeping the delay sweeps the notches: the jet.

- **Manual** says where the sweep sits, **Width** how far it travels, **Rate** how fast.
- **Regen** feeds the copy back for the metallic ring, and each pass gets darker, like an old bucket-brigade flanger.
- **Through-zero** delays the dry too, so the sweep passes through zero for the tape-flange whoosh with a full cancel in the middle.
- **Shape** steps through seven sweep shapes, and Envelope lets your picking drive the sweep instead.

The deep bass stays clean at every setting, and a slow level keeper evens out Regen peaks and cancelling mixes without pumping.

Built December 2026.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Manual: where the sweep is centred, 0.2-10 ms (Width at 0 = a parked flange) |
| KNOB_2 | Width: how far the sweep travels around Manual, 0-4 octaves |
| KNOB_3 | Rate: sweep speed, 0.03-8 Hz. In Envelope mode, how fast the sweep falls back |
| KNOB_4 | Regen: feedback. Rings, screams near the top, never clips |
| KNOB_5 | Color: tone of the flanged copy, dark and woolly CCW, glassy CW |
| KNOB_6 | Mix: dry to wet. Noon = classic 50/50 with the deepest notches, CW = pitch vibrato |
| SW1 | Regen polarity: off = positive (metallic), on = negative (hollow) |
| SW2 | Through-zero: the dry is delayed too, so the sweep passes through zero |
| SW3 | Envelope: your picking drives the sweep instead of the LFO |
| SW4 | Shape: every flip steps to the next sweep shape: 1 Triangle, 2 Sine, 3 Rise, 4 Fall, 5 Square glide, 6 Drift, 7 Steps. LED_2 blinks the shape's number. Power-up = Triangle |
| FS1 | Bypass |
| FS2 | Tap = tap tempo (one sweep per tap; turn Rate to take over again). Hold = freeze the sweep where it is |
| LED_1 (D22) | Effect on |
| LED_2 (D23) | Blinks once per sweep, solid while frozen |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- **Check `KNOB_FULL_SCALE` first.** It is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common). This matters a lot here: with the wrong value, noon reads low on every knob, and the sweep comes out slower, narrower, darker and drier. The flange can sound weak even though nothing is broken.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes:
  - the sweep ranges and how far a fast, wide sweep may bend pitch (`SWEEP_MAX_BEND`);
  - how round the shapes' corners are (`CORNER_ROUND`);
  - the Regen ceiling and loop low cut (`REGEN_MAX`, `LOOP_LOWCUT_HZ`);
  - the Color range (`COLOR_DARK_HZ`, `COLOR_BRIGHT_HZ`);
  - the envelope range (`ENV_FLOOR_DB`, `ENV_TOP_DB`);
  - the bass crossover (`BASS_KEEP_HZ`);
  - input and output boost (`PRE_BOOST_DB`, `POST_BOOST_DB`).
- Near full Regen, the crackle you can hear is the feedback building up. That's intended: the limit is there to find by ear.

`Jetstream.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
