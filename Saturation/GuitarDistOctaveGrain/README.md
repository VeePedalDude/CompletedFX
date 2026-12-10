# GuitarDistOctaveGrain

A gated square-wave fuzz with octaves, a parallel wavefolder, and a three-voice grain pitch shifter, all run through a SID-style filter and a 6-bit console DAC. It ranges from buzzy, chip-style fuzz to stacked chord clouds above and below your note.

Based on Console Guitar Synth, from an original by John Summers (https://www.youtube.com/@johnsummers7121).

**Platform:** Daisy Seed, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Ring: how much the tracked pulse carrier rings against the fuzz |
| KNOB_2 | A2 | Fold: level of the parallel wavefolder |
| KNOB_3 | A3 | Volume: master output |
| KNOB_4 | A4 | Grains: level of the three pitch-shifted voices |
| KNOB_5 | A5 | Cutoff: the SID filter |
| KNOB_6 | A6 | LFO rate: fully down stops the LFO; up to 8 Hz |
| SW4 | D7 | LFO shape: square, sine, triangle, saw |
| SW3 | D8 | LFO target: volume, cutoff, ring, octave blend, grain pitch |
| SW2 | D9 | Octave: down, up, both |
| SW1 | D10 | Harmony: free (0.5 / 1.5 / 2.0), major, minor, sus2, sus4, 5th+octave, 4th+octave |
| FS1 | D25 | LFO on/off |
| LED_1 | D22 | Lit while the LFO is on |
| LED_2 | D23 | Blinks the new position number after SW1-SW4 step |

SW1-SW4 step to the next option each time the switch is flipped on, and the position wraps around at the end.

## Notes

- The tuning constants (drive, fold amount, grain size, LFO depths, DAC bits and rate) are grouped near the top of the sketch.
- The harmony voicings leave out the root. Your own note comes from the dry fuzz path.
