# Poincare

A reverb with no walls. Sound leaves you, goes all the way around a small closed universe, and comes back from every direction at once. Flip SW1 and the universe changes shape: many returns become one focused return from the far side.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Mix: the dry stays full up to noon, then gives way to the wet |
| KNOB_2 | A2 | Radius: the size of the universe, 3 m to 30 m |
| KNOB_3 | A3 | Absorption: rings long (CCW) to dies fast and dark (CW) |
| KNOB_4 | A4 | Distance: how far you stand from the source. Further = the returns spread wider |
| KNOB_5 | A5 | Motion: how far and how fast SW3 and SW4 move things. CCW = still |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max |
| SW1 | D10 | Sphere: Poincare space (off) or the plain 3-sphere (on) |
| SW2 | D9 | Disperse: highs and lows drift apart as they travel |
| SW3 | D8 | Orbit: you circle the source |
| SW4 | D7 | Breathe: the universe slowly swells and shrinks |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Freeze: tap = on/off, hold = only while held. The universe holds and stops listening |
| FS1 + FS2 | both | Infinite: it holds and keeps listening, so what you play stacks on top. Tap FS2 to let go |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | On = frozen or infinite |

## Notes

- The dry path is untouched. You only hear what came back around the universe, never the straight path.
- Radius, Distance and SW1 are level-matched, so turning them doesn't jump the volume.
- At high Motion with SW4 on, the breathing bends the pitch of the tail. That's the effect, not a fault.
- Ranges, ring times, motion rates, freeze behaviour and the level-matching table are all in the TWEAK ZONE at the top of the sketch.
