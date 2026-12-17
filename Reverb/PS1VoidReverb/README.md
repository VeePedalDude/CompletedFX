# PS1 Void Reverb

The PlayStation's own reverb, two grain delays to feed it and tear it up, and a small creature from the same era that listens to you and fidgets with the controls when it thinks you aren't looking.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Predelay: 0 to 300 ms |
| KNOB_2 | A2 | Loud: thicker, dirtier core tone, and how hard the color hits the reverb |
| KNOB_3 | A3 | Time: grain delay time, 30 to 600 ms |
| KNOB_4 | A4 | Feedback: off (CCW), then grain repeats, then the whole wet goes back round. Past about 85% it never dies |
| KNOB_5 | A5 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_6 | A6 | Mix: core tone (CCW) to only the wet (CW) |
| SW1 | D10 | Grain B: shimmer grains after the reverb |
| SW2 | D9 | Fifth: on = shimmer a fifth up, off = an octave up |
| SW3 | D8 | Series: on = grain A feeds the reverb, off = side by side |
| SW4 | D7 | Grain A: a grain delay at your own pitch |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Main feedback: tap = on/off, hold = only while held |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | The creature: slow blip = asleep, solid = you hit a note, steady pulse = listening, slow blink = fading, fast rattle = frenzy |

## Notes

- It powers up bypassed. Tap FS1.
- It's a good bit louder than bypass with Loud and Level at noon, so start with Level low.
- If the dirt on the reverb feels too polite, raise `COLOR_PRE_MAX` or `COLOR_GRIT_MAX`.
- The boost is always on, and gets louder and grittier as the pedal warms up. Set `BOOST_COLD_DB` and `BOOST_HOT_DB` to 0 for no pre boost. All tuning constants are in the TWEAK ZONE at the top of the sketch.

The PS1 reverb came to me through other builds. If you did the original port, email veepedaldude@gmail.com and I'll credit you or take it down.
