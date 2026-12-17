# Golers Verb

Shine a laser on a wall and it breaks into speckle. Look at it long enough and some people swear there's writing in it. This is a reverb made of that speckle, and there is writing in it. It's what you played.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Decay: 0.3 s to 30 s, about 3 s at noon |
| KNOB_2 | A2 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_3 | A3 | Surface: glossy, fine sparkle (CCW) to matte, big slow patches (CW) |
| KNOB_4 | A4 | Coherence: smooth reverb (CCW) to full speckle (CW) |
| KNOB_5 | A5 | Beam: where the code sits, low and droning (CCW) to high and glassy (CW) |
| KNOB_6 | A6 | Mix: dry (CCW), dry with the reverb under it at noon, only the reverb (CW) |
| SW1 | D10 | Rain: every flip steps to the next one, falling, still, rising, downpour |
| SW2 | D9 | Shimmer: the tail climbs in octaves as it dies away |
| SW3 | D8 | Feedback: the code goes back into the reverb, and between notes it reads its own writing |
| SW4 | D7 | Sober: no code, just the reverb |
| FS1 | D25 | Bypass: tap to toggle |
| FS2 | D26 | Tap = Freeze (the tail is held and the code keeps running; tap again to let go), hold = Breakthrough (code everywhere until you let go) |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Flickers with the code, blinks the option number when you flip SW1, lit while frozen |

## Notes

- Experimental. Dig in and the code comes forward. Play softly and it stays down in the tail.
- There's no control for which alphabet it writes in. The pedal decides.
- Look at a recording of it in a spectrogram.
- Very quiet playing may not bring up any code.
- If the code is too loud or too quiet, change `CODE_DB`. If the high tones are too sharp, raise `CODE_SOFTEN`.
- The boost is always on, and gets louder and grittier as the pedal warms up, so it's louder than bypass with Level at noon. Set `BOOST_COLD_DB` and `BOOST_HOT_DB` to 0 for no pre boost. All tuning constants are in the TWEAK ZONE at the top of the sketch.

Pitch tracking from the Console Guitar Synth, based on original by [John Summers](https://www.youtube.com/@johnsummers7121).
