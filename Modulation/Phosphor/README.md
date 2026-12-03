# Phosphor

A waveform-picture flanger. Like an oscilloscope, Phosphor keeps taking a "picture" of the last few milliseconds of your playing:

- **Peaks** in the picture become taps of a multi-tap comb.
- **Dips** become inverted taps.
- **Each tap's delay** is how long ago its peak happened.

A pitched note repeats its peaks once per cycle, so the comb tunes itself to whatever you play. The scope's time base then sweeps, zooming the picture in and out. That slides the comb's teeth across your harmonics, and the slide is the flange. Chords and noise make messier pictures and stranger combs.

The same picture also draws two octaves. The octave up swells with the wave's peaks. The octave down flips on its dips. Inverse swaps them so they fill the valleys instead.

Built December 2026.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Window: picture length, 8-40 ms (12 ms covers a low E) |
| KNOB_2 | Refresh: pictures per second, 2-40 |
| KNOB_3 | Taps: how many peaks and dips become taps, 1-12. Fewer = cleaner flange, noon = 4 |
| KNOB_4 | Feedback: comb regeneration. Rings in key near the top, never clips |
| KNOB_5 | Sweep: how fast the time base zooms, 0.05-2 Hz. Full CCW = still (the comb sits tuned to the note) |
| KNOB_6 | Mix: dry to full comb. The bass below 150 Hz stays clean at every setting |
| SW1 | Octave up: drawn from the wave's positive half. It runs through the comb |
| SW2 | Octave down: flips on each dip. It goes around the comb so the bass stays whole |
| SW3 | Inverse: the octaves trade halves and fill the wave's valleys |
| SW4 | Roam. Off: the taps lock to the note's period, so the sweep is smooth and the comb rings on the note's harmonics at the top of each sweep. On: the taps sit wherever each picture caught them, and the comb jumps around with your playing |
| FS1 | Bypass |
| FS2 | Freeze: tap = latch, hold = while held |
| LED_1 (D22) | Effect on |
| LED_2 (D23) | Blinks with each new picture, solid while frozen |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes:
  - the sweep width (`SWEEP_DEPTH_OCT`) and how far it can bend pitch (`SWEEP_MAX_BEND`);
  - how much the strongest tap leads (`LEAD_SHARE`);
  - the octave levels;
  - the bass crossover (`BASS_KEEP_HZ`);
  - input and output boost (`PRE_BOOST_DB`, `POST_BOOST_DB`).
- With a long Window, the sweep tops out around 0.4 Hz so it stays a flange and doesn't become a vibrato. For faster sweeps, shorten the Window or raise `SWEEP_MAX_BEND`.
- `KNOB_FULL_SCALE` is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common).

`Phosphor.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
