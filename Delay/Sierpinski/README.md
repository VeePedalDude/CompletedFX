# Sierpinski

A fractal delay. The repeats are cut into slices and dealt out across three taps by a curve that traces the edge of a Sierpinski triangle. Its turns pitch the slices up or down, flip them backwards, and fold the sound going in.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Time: 60 to 900 ms |
| KNOB_2 | A2 | Feedback: how long the repeats last. Near max they hold at a steady level instead of dying |
| KNOB_3 | A3 | Mix: the dry stays full up to about 60%, then gives way to the repeats |
| KNOB_4 | A4 | Depth: four steps, how many times the fractal folds in on itself, so how finely it slices |
| KNOB_5 | A5 | Macro: how far the turns shift pitch, which taps feed back, and how hard the sound going in is folded |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max |
| SW1 | D10 | Quantize: turn pitches snap to the nearest semitone |
| SW2 | D9 | Reflect: slices on the turns play backwards |
| SW3 | D8 | Deep: slow, long grains from twice as far back, on the later turns |
| SW4 | D7 | Fractal: on = the fractal deals the slices. Off = the taps take turns, no pitch, no folding |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Hold: tap = on/off, hold = only while held. The fractal stops where it is |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Blinks each time the fractal starts over. While held, a short blink every quarter second |

## Notes

- Feedback near max holds a steady wash by design. Pull it back to let the repeats fade.
- Delay times, tap spacing, fractal depths, pitch ratios, feedback tone and the folder's drive are all in the TWEAK ZONE at the top of the sketch.
