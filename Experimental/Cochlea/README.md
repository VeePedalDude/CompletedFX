# Cochlea

A halo of 61 resonators, one per semitone, poised at the edge of oscillation the way the hair cells in your inner ear are. Below the edge they ring like sympathetic strings; at the edge quiet notes bloom nearly as big as loud ones; past it they sing on their own. Only the partials of the note you just played are allowed to sustain, so the halo is always made of what you play. Around it: a slow-gear swell locked to your tempo, a smeared delay timed to your picking, and a FreqOut-style feedback voice that grows out of your note.

**Platform:** Daisy Seed, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it. Build with Tools > Optimize > "Faster (-O2)".

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Edge: short ring (CCW) up to ~15 s, the edge itself at noon (endless bloom), past it the last note keeps singing |
| KNOB_2 | A2 | Partials: strongest partial only (pure) up to every partial within 20 dB |
| KNOB_3 | A3 | Bow: swell shape, locked to your tempo. Reverse crescendo (CCW), held bow, then staccato (CW). Also sets how fast the feedback blooms |
| KNOB_4 | A4 | Bright: halo tilt, dark to bright |
| KNOB_5 | A5 | Sense: how hard you must pick to restart the swell |
| KNOB_6 | A6 | Level: unity at noon, +12 dB at max |
| SW4 | D7 | Swell the dry guitar |
| SW3 | D8 | Swell the halo (best with both on) |
| SW2 | D9 | Feedback: fundamental |
| SW1 | D10 | Feedback: octave. Both SW1 + SW2 = natural (octave, then it leaps to the 12th) |
| FS1 | D25 | Bypass: tap to toggle, hold for momentary |
| FS2 | D26 | Tap = Freeze (the halo becomes a drone), hold = Infinite delay while held |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Halo sounding; slow blink = Freeze |

## Notes

- Experimental. CPU is high (estimated 60-77% of the Daisy), so leave other code out of it.
- Mute the strings to stop the feedback voice; otherwise it outlives the string by a few seconds, then fades.
- Level above noon drives the output into a soft safety knee with hot pickups. Lower `LEVEL_MAX` in the TWEAK ZONE if you want a cleaner top end.
- All tuning constants are in the TWEAK ZONE at the top of the sketch.
