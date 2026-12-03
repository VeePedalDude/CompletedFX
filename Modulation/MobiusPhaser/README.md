# MobiusPhaser

A barber pole phaser steered by a Möbius strip. Two phaser voices ride the turning strip half a lap apart, so the notches climb (or fall) forever with no audible restart.

- Each voice fades out where the strip lies flat at its seam, so the sweep's jump back is never heard.
- On the Möbius setting, a voice comes back on the back of the strip after one lap: feedback flips, the drive gets harder and the tone darkens. It takes two laps to get home.
- The stages fan out across the strip's width, spreading and sharpening as it stands up mid-lap.
- Drive lives inside the phaser stages, so the grit sweeps with the notches.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Rate (laps per second) |
| KNOB_2 | Span: how far the notches climb per lap |
| KNOB_3 | Width: classic notches → fanned out and sharper |
| KNOB_4 | Feedback (notches stay deep at any setting) |
| KNOB_5 | Mix: CCW dry, noon full phaser, CW vibrato only |
| KNOB_6 | Drive: CCW to noon clean boost, noon to CW saturation |
| SW1 | Möbius strip (flips every lap) / plain band |
| SW2 | Cut: adds a second band at half speed |
| SW3 | Fall / Rise |
| SW4 | Stages scroll, each flip: 2 → 4 → 6 → 8 → 12. LED_2 flashes 1–5 |
| FS1 | Bypass |
| FS2 | Hold to spin up, let go to wind down |
| LED_2 | Strip side (one blink every two laps) |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.

`MobiusPhaser.txt` is a plain-text copy of the `.ino`, for reading on any device.
