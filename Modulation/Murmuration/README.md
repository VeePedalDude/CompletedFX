# Murmuration

A chorus has two or three voices. This one has 128, and they can see each other. Left alone, every voice wanders on its own and you get a huge shimmering crowd. Turn up Sync and they start to follow their neighbours, until the whole sky turns at once.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Voices: 1 (CCW), about a quarter of them at noon, all 128 (CW) |
| KNOB_2 | A2 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_3 | A3 | Sync: how strongly they follow each other. Past noon the flock forms |
| KNOB_4 | A4 | Spread: tight and flangey (CCW) to wide and deep (CW) |
| KNOB_5 | A5 | Rate: how fast they wheel, 0.02 to 4 Hz |
| KNOB_6 | A6 | Mix: dry (CCW), half and half at noon, only the flock (CW) |
| SW1 | D10 | Sections: the flock splits into 8 parts, each singing its own band |
| SW2 | D9 | Startle: a hard pick scatters them, and they find each other again while the note rings |
| SW3 | D8 | Waves: every voice swells and fades as it turns, so a formed flock breathes |
| SW4 | D7 | Arrival: they join one after another, the last one a second after you play |
| FS1 | D25 | Bypass: tap to toggle |
| FS2 | D26 | Tap = Freeze (the last second you played keeps feeding the flock; tap again to let go), hold = Scatter (they fly apart until you let go) |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Lit when the flock has formed, blinks while frozen |

## Notes

- Start with Voices up and sweep Sync slowly past noon.
- It's a slightly different flock every time you power up.
- If you hear dropouts, lower `VOICES` to 96.
- The boost is always on, and gets louder and grittier as the pedal warms up, so it's louder than bypass with Level at noon. Set `BOOST_COLD_DB` and `BOOST_HOT_DB` to 0 for no pre boost. All tuning constants are in the TWEAK ZONE at the top of the sketch.
