# Dragon Curve

A fractal delay. A curve draws itself turn by turn while you play, and every step, turn and lap of it decides which repeat speaks, how loud, and whether it comes back as a fifth, an octave or backwards.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Time: 80 to 900 ms. Turning it glides the repeats in pitch, like tape |
| KNOB_2 | A2 | Feedback: how long the repeats last. Near max they hold at a steady level instead of dying |
| KNOB_3 | A3 | Mix: the dry stays full up to about 60%, then gives way to the repeats |
| KNOB_4 | A4 | Structure: four steps, how many times the curve folds and how finely it chops the repeats |
| KNOB_5 | A5 | Govern: how hard the curve steers the repeats. From noon the grains start to shift pitch |
| KNOB_6 | A6 | Drive/Boost: drive into the repeats up to noon, then up to +16 dB louder |
| SW1 | D10 | Fast Swell: the dry fades in after each pick, like a violin |
| SW2 | D9 | Retrace: backwards grains on the curve's turns and laps |
| SW3 | D8 | Body: a resonant body that follows the way the curve faces |
| SW4 | D7 | Turn Bloom: a burst of fifth and octave grains on every turn |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Geometry Hold: tap = on/off, hold = only while held. The curve stops where it is |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Geometry held |

## The math

The dragon curve is what you get if you fold a strip of paper in half, over and over in the same direction, then open every fold to a right angle. Each fold doubles the number of turns, and the left/right pattern of those turns (the paperfolding sequence) never repeats in a simple way, yet the path never crosses itself.

The pedal grows it as an L-system, a tiny grammar that rewrites a string over and over:

- Start with `F`
- Every pass, replace `F` with `F+G` and `G` with `F-G`
- `F` and `G` mean step forward, `+` and `-` mean turn right or left

Structure picks 2 to 5 passes, so the string grows from a handful of moves to dozens. A "turtle" then walks it on a square grid, one move per slice of the delay time.

The walk is what plays the delay. `F` and `G` steps fire the main and second taps, and turns fire the third, pitched up or down. The taps sit at 2/3, 1 and 4/3 of Time, so the echoes fall in a swung, uneven pattern. Pitch comes from grains that read the delay line faster or slower than it was written: 1.498× is a fifth up, 2× an octave up, 0.5× an octave down. Where the turtle is, which way it faces, how often it has visited a spot and how close it is to its own trail set the weights and pitches. When the walk finishes it loops back to the start.

## Notes

- Feedback near max holds a steady wash by design. Pull it back to let the repeats fade.
- Delay times, tap spacing, curve depths, swell speed and the boost range are all in the TWEAK ZONE at the top of the sketch.
