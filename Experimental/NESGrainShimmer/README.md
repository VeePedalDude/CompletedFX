# NES Grain Shimmer

A grain shimmer built from three pitched voices (octave down, a fifth up, two octaves up) fed back through console-style saturation, with a parallel sub octave and a ring-style octave up beside it. A "violin bow" swell turns it into 80s string-machine pads, and a freeze footswitch grabs a loop you can hold forever and swap for a new one without a gap.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Gain: pre and post gain together, in 16 steps |
| KNOB_2 | A2 | Tilt: voice balance (octave down to octaves up) and tone pivot |
| KNOB_3 | A3 | Parallel: sub octave + octave up level |
| KNOB_4 | A4 | Rate: LFO speed (range set by SW3) |
| KNOB_5 | A5 | Bow: swell attack, decay, sustain and release in one knob |
| KNOB_6 | A6 | Mix: dry to wet |
| SW4 | D7 | LFO target: up = vibrato (pitch), down = tilt motion |
| SW3 | D8 | LFO range: up = 0.1-15 Hz, down = audio rate (15-2000 Hz) |
| SW2 | D9 | Swell on (down) |
| SW1 | D10 | Octave up on (down) |
| FS1 | D25 | Bypass: tap to toggle (10 ms crossfade) |
| FS2 | D26 | Freeze: hold to capture (60-500 ms), release to loop. Hold again while looping to capture a new loop; the old one keeps playing and crossfades over on release |

## Notes

- Experimental. Once frozen, the loop keeps playing until power-off (bypass mutes it but doesn't clear it).
- With the swell on, a frozen loop holds the swell open, so it doesn't die when you stop playing.
- In audio-rate mode the vibrato is smoothed heavily, so most of the motion lands on tilt rather than pitch.
- All tuning constants are in the `Cfg` block at the top of the sketch.
