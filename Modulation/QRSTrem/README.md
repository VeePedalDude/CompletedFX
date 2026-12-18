# QRS Trem

A tremolo with a heartbeat. The volume doesn't swing on a sine wave: it pulses the way a heart does, with a breath riding underneath. Pick and the heart thumps along with you. Turn on the drums and a lub-dub kit plays on the beat, pushing your guitar aside on every hit.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | BPM: 20 to 400. It never holds dead steady, a heart doesn't |
| KNOB_2 | A2 | Strength: how deep the beat cuts, how hard the thumps hit |
| KNOB_3 | A3 | Kinetics: lazy and wide (CCW) to sharp and snappy (CW). Tightens the drums too |
| KNOB_4 | A4 | Tone: open (CCW) to heard through a stethoscope (CW) |
| KNOB_5 | A5 | Drive: guitar drive, and the drums' volume. CCW = drums silent |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max |
| SW1 | D10 | Systole: pieces of what you just played come back reversed, early in each beat |
| SW2 | D9 | Half: drums on every other beat |
| SW3 | D8 | Diastole: the same, late in each beat |
| SW4 | D7 | Lub only: no dub, just a four-on-the-floor kick |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Drums: tap = on/off, hold = only while held |
| LED_1 | D22 | Effect on. With drums on, it flashes on every hit |
| LED_2 | D23 | Flashes on each beat |

## Notes

- Drive gets louder as you turn it up: it's a boost as well as a drive.
- The drums power up off. Tap FS2, and bring Drive up past halfway to hear them.
- Voicings, snippet timing, drum pitches and how far the guitar ducks under the kick are all in the TWEAK ZONE at the top of the sketch.
