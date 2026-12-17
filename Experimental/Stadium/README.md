# Stadium

Play something and a stadium full of people sings it back: late, a bit flat, in whatever octave they can manage. Play it again and they start to know it, so more of them join in, sooner and louder. Stop, and they cheer.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Crowd: ten people (CCW) to ten thousand (CW) |
| KNOB_2 | A2 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_3 | A3 | Sobriety: drunk, late and flat (CCW) to sober and in tune (CW) |
| KNOB_4 | A4 | Distance: 30-600 ms to the far stand. Farther is later, duller and rings longer |
| KNOB_5 | A5 | Roar: the murmur while you play and the cheer when you stop |
| KNOB_6 | A6 | Mix: dry (CCW), dry with the crowd under it at noon, only the crowd (CW) |
| SW1 | D10 | Chant: every flip steps to the next one, OH, LA, NA, OLE |
| SW2 | D9 | Claps: on the beat when sober, late and rushing when drunk |
| SW3 | D8 | PA: your guitar comes through the stadium's speakers, echoes and all |
| SW4 | D7 | Feedback: every flip steps to the next path: Crowd (the singing goes round the stands and builds), Howl (the PA squeals on your note), both, off |
| FS1 | D25 | Bypass: tap to toggle |
| FS2 | D26 | Tap = Cheer, hold = Encore (everyone sings your last notes at full volume while your guitar drops back) |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Blinks the option number when you flip SW1 or SW4 (one long blink = feedback off); lit once the crowd knows your tune |

## Notes

- Experimental. Repeat a riff a few times: they need to hear it before they know it.
- For Howl, hold a note for two or three seconds. Every new pick knocks it back.
- It's a slightly different crowd every time you power up.
- The boost is always on, and gets louder and grittier as the pedal warms up, so it's louder than bypass with Level at noon. Set `BOOST_COLD_DB` and `BOOST_HOT_DB` to 0 for no pre boost.
- Very fast picking, beyond about 8 notes a second, starts to lose them.
- If the murmur is too quiet for you, raise `MURMUR_DB`. All tuning constants are in the TWEAK ZONE at the top of the sketch.

Pitch tracking from the Console Guitar Synth, based on original by [John Summers](https://www.youtube.com/@johnsummers7121).
