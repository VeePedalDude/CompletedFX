# Menger

A reverb inside a stone Menger sponge: a cube with tunnels cut through it, smaller tunnels through those, down to four levels. Your guitar rattles through the cavities, the walls can slowly breathe, and the stone itself can ring along.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Mix: the dry stays full up to noon, then gives way to the wet |
| KNOB_2 | A2 | Size: the sponge from 3 m to 13.5 m across. Bigger = longer, lower and darker |
| KNOB_3 | A3 | Recursion: how deep the tunnels go, 1 to 4 levels. Deeper = denser, shorter, more hollow |
| KNOB_4 | A4 | Absorption: hard ringing stone (CCW) to a room that soaks the sound up fast (CW) |
| KNOB_5 | A5 | Deformation: how far and how fast the walls move. CCW = still |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max |
| SW1 | D10 | Diffuse: clear first reflections (off) or smeared into the tail (on) |
| SW2 | D9 | Solid: hear the air in the cavities (off) or the stone body ringing along (on) |
| SW3 | D8 | Travel: the sponge breathes as one (off) or waves of strain ripple through the levels (on) |
| SW4 | D7 | Mutate: the tunnels between levels pinch shut and open, and a shortcut opens to the core |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Freeze: tap = on/off, hold = only while held. The room holds and stops listening |
| FS1 + FS2 | both | Infinite: the room holds and keeps listening, so what you play stacks on top. Tap FS2 to let go |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | On = frozen or infinite |

## Notes

- The dry path is untouched; only the wet goes into the sponge.
- Recursion and the switches are level-matched, so turning them doesn't jump the volume.
- At high Deformation the moving walls bend the pitch of the tail. That's the effect, not a fault.
- Ranges, motion rates, freeze behaviour and the level-matching tables are all in the TWEAK ZONE at the top of the sketch.
