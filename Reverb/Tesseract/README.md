# Tesseract

A reverb built from a four-dimensional hypercube turning in front of you. Every part of the shape answers your playing, and as it turns, the room breathes, swells and turns itself inside out, just like the animations. A Rate knob sets how fast it turns.

On top of that sit octave-up and reverse grains pulled off the reflections, Shimmer, a compressor and colour stages that move with the shape, Freeze with its own echo for playing over the pad, and an Infinite delay.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = both full, CW wet |
| KNOB_2 | Decay: 0.6 s to 25 s |
| KNOB_3 | Size |
| KNOB_4 | Tone: noon = flat; CCW darker, CW brighter |
| KNOB_5 | Rate: how fast the tesseract turns |
| KNOB_6 | Grains: level of the pitched grains |
| SW1 | Octave-up grains |
| SW2 | Reverse grains (SW1 + SW2: the shape decides each grain) |
| SW3 | Rotation: one plane (the classic turn) / two planes at once |
| SW4 | Shimmer: grains taken from the tail and fed back (needs SW1 or SW2) |
| FS1 | Bypass (acts on release) |
| FS2 | Freeze (acts on release). While frozen your guitar gets the compressor, the colour and a simple echo |
| FS1 + FS2 held | Infinite delay: the echo holds what you just played while you play over it. Let go to release |

LED_1 is lit when the effect is on. LED_2 is solid when frozen, blinks fast during Infinite, and otherwise blinks with the rotation.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- Pots that stop short of full scale: see `KNOB_FULL_SCALE`.

`Tesseract.txt` is a plain-text copy of the `.ino`, for reading on any device.
