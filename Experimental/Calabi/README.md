# Calabi

A spectral memory. Your playing is broken into its frequencies and written onto five sheets of a winding surface. Reading heads trail behind the writers, so what comes back is your sound with its frequencies folded, swapped, smeared and remembered. Freeze it and the heads keep reading what's there.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_2 | A2 | Rate: how fast the heads travel |
| KNOB_3 | A3 | Fold: how many times the spectrum folds over on itself |
| KNOB_4 | A4 | Offset: how far the reading heads trail the writing heads |
| KNOB_5 | A5 | Persistence: how long the sheets remember, and how much is written back |
| KNOB_6 | A6 | Mix: the dry stays full up to noon, then gives way to the wet |
| SW1 | D10 | Preserve: folded (off) or every frequency stays put (on) |
| SW2 | D9 | Transport: the heads' travel pushes the phase along, so the wet drifts and smears |
| SW3 | D8 | Prism: each head also reads narrow slices of the opposite sheets |
| SW4 | D7 | Invert: the reading heads read the spectrum upside down |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Freeze: tap = on/off, hold = only while held |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | On = frozen |

## Notes

- The dry path is untouched and comes straight through. The wet runs about 27 ms behind it (the time one analysis window takes). Set `DRY_ALIGN = true` to line the dry up with it instead.
- The wet covers about 140 Hz to 8 kHz.
- Persistence and Fold are level-matched, so turning them doesn't jump the volume.
- Ranges, rates, memory times and the level-matching table are all in the TWEAK ZONE at the top of the sketch.
