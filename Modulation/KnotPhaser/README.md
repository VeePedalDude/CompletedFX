# KnotPhaser

A phaser steered by a bead winding a torus knot: by default a trefoil, three times round the tube for every two times round the ring. It's a rebuild of Möbius Phaser V2 with a new modulation engine. Octave down, octave up, stutter and crush are all driven by the same knot.

- **Round the tube:** the sweep. Notches rise over the top and fall underneath.
- **Round the ring:** the stage spread breathes wider and narrower.
- **Outer vs inner rim:** the bead runs faster on the outer rim, where octave up is louder and crush lighter. On the inner rim, octave down is louder and crush heavier.
- **Ribs on the tube:** the stutter chops once per rib, staying open longer over the top.

The knot shape is `KNOT_P` and `KNOT_Q` in the TWEAK ZONE. Try 2,5, 3,4, 3,5 or 2,7 for other interlocking rhythms.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Rate (tube windings per second) |
| KNOB_2 | Depth: how far the notches sweep |
| KNOB_3 | Spread; with an octave switch on, also the octave level |
| KNOB_4 | Drive: CCW clean, CW saturated |
| KNOB_5 | Resonance (notches stay deep at any setting) |
| KNOB_6 | Level, noon = unity (−12 to +12 dB) |
| SW1 | Crush |
| SW2 | Stutter |
| SW3 | Octave up |
| SW4 | Octave down |
| FS1 | Tap = bypass on/off, hold = flip it while held |
| FS2 | Tap = freeze the motion on/off, hold = freeze while held (LED_2 solid = frozen, flashing = held) |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.

`KnotPhaser.txt` is a plain-text copy of the `.ino`, for reading on any device.
