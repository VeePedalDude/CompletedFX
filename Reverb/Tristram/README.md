# Tristram

Dark, rhythmic echoes walking down into a huge stone room. Flip SW1 and the wet side goes through a mid-90s soundcard: a small converter and amp, voiced toward a certain town's theme.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Mix: the dry stays full up to noon, then gives way to the wet |
| KNOB_2 | A2 | Spacing: how far apart the echoes fall, 85 to 285 ms |
| KNOB_3 | A3 | Feedback: how many times the echoes come back |
| KNOB_4 | A4 | Room: how long the chamber rings, 2 to 12 s |
| KNOB_5 | A5 | Damping: bright stone (CCW) to highs that die off fast (CW) |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max. With SW1 on it also drives the old amp |
| SW1 | D10 | Soundcard: the wet side through the period EQ, converter and amp |
| SW2 | D9 | Diffuse: smears the echoes into each other |
| SW3 | D8 | Return: a little of the chamber feeds back into the echoes |
| SW4 | D7 | Double: a detuned double on the wet side, and a wider drift on the echoes |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Freeze: tap = on/off, hold = only while held. The room holds and stops listening |
| FS1 + FS2 | both | Infinite: the room holds forever and keeps listening, so what you play stacks on top. Tap FS2 to let go |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | A slow blink with the echoes' drift. On = frozen or infinite |

## Notes

- Only the wet goes through the soundcard; your dry attack stays clean.
- Echo taps, room size, damping, the soundcard's rate and filters, and the double are all in the TWEAK ZONE at the top of the sketch.
