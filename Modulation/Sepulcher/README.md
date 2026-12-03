# Sepulcher of Returning Stars

A gravitational comb, phaser and shimmer halo, steered by a three-body orbit. Three bodies pull on each other (Velocity-Verlet gravity), and each one is a band voice:

- **Left/right position:** the body's comb delay time, from short flange (0.5 ms) to wide chorus (25 ms).
- **Height:** its brightness.
- **How tightly they're packed:** where the gravity phaser cuts.
- **How close they are to the centre:** how deep the sub goes.
- **Energy, spin and collisions:** grit, feedback tone and the shimmer's motion.

Tight formations sound tighter, wide orbits sound wider, and collisions add grit. Playing harder adds mass to the bodies, so your dynamics bend the orbits.

Finished on Valentine's Day 2026, rebuilt December 2026.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Gravity: orbit pull, and how deep the gravity phaser cuts |
| KNOB_2 | Sim rate: how fast the orbits evolve |
| KNOB_3 | Wet: dry to full comb in each band (also brings in the sub and ringer) |
| KNOB_4 | Shimmer: halo level, an octave up, moved by the orbits |
| KNOB_5 | Feedback: comb regeneration. Howls near the top, never clips |
| KNOB_6 | Eccentric: stretches the orbits into ellipses |
| SW1 | Collision: close passes repel and spit grit |
| SW2 | Gravity well: a wandering centre mass pulls the bodies |
| SW3 | Reverse: the halo plays backwards and its motion mirrors |
| SW4 | Chaos lock: stronger centre pull and more damping, a tighter pocket |
| FS1 | Tap = next orbit preset (figure-8, triangle, chaos). Hold = slingshot: the bodies fling apart, and fall back in when you let go |
| FS2 | Tap = bypass on/off. While bypassed, hold = on while held |
| LED_1 (D22) | Effect on |
| LED_2 (D23) | Preset: double blink, triple blink, chaotic flicker |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes:
  - the orbit physics;
  - the phaser range;
  - the flange reach (`DELAY_SHORT_MS`);
  - the halo pitch (`HALO_PITCH`: 2 = octave, 1.5 = fifth, 3 = octave + fifth);
  - the sub level;
  - the slingshot strength and settle time.
- `KNOB_FULL_SCALE` is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common).

`Sepulcher.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
