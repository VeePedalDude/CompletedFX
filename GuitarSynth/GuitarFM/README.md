# GuitarFM

A polyphonic FM guitar synth in the style of the YM2612, the Sega Genesis / Mega Drive sound chip. An FFT tracker finds up to six notes in what you play. Each note gets its own four-operator FM voice, wired in one of the chip's eight algorithms.

How hard you pick sets how far the modulators are driven: hard notes come out bright, soft ones are close to a sine. Picking a ringing note again restarts its brightness contour. A guitar lane (lead or clean) can be mixed in alongside the synth.

**Platform:** Daisy Seed on the PedalPCB Terrarium pin layout, Arduino IDE + DaisyDuino, single file. It reads the pins directly, so no helper file is needed.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | FM depth: CCW near-sine, CW the full patch |
| KNOB_2 | A2 | Guitar volume: the guitar lane, summed with the synth |
| KNOB_3 | A3 | Touch: CCW every note at the A1 depth; CW depth follows picking strength |
| KNOB_4 | A4 | Rate: vibrato, depth-LFO and arp speed |
| KNOB_5 | A5 | Contour: how long the modulators take to die away after the pick (CCW a short blip, CW held) |
| KNOB_6 | A6 | Synth volume |
| SW1 | D10 | Vibrato on/off |
| SW2 | D9 | Delay on/off (three console-style repeats) |
| SW3 | D8 | Guitar lane voice: lead / clean |
| SW4 | D7 | Patch advance (each switch to ON steps forward): 1 electric piano, 2 slap bass, 3 brass, 4 bell, 5 organ, 6 two-operator (VRC7 style) |
| FS2 | D26 | LFO → FM depth: tap toggles, hold = momentary |
| FS1 | D25 | Tap = arp over the held notes (0/7/12 on a single note); hold = harmony a fifth up, momentary |
| LED_2 | D23 | Blinks the patch number; otherwise pulses with the LFO when engaged |
| LED_1 | D22 | Arp cycle pulse; solid during a harmony hold |

## Tracking

- Up to six notes at once, from B1 (61.7 Hz) up, so drop D and 7-string tunings track. Mains hum at 60 Hz is ignored.
- Single notes lock on in about 50 ms and sit within about 1 cent.
- Each pick restarts the tracker's window, so fast repeated notes and chord changes come through cleanly.
- A note that is an exact octave or overtone of a lower note in the same chord isn't given its own voice. The chord still sounds right, because the root and third remain.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is a named `#define` at the top of the `.ino`, grouped by section (FM engine, contour, touch, guitar lane, tracker, rate).

`GuitarFM.txt` is a plain-text copy of the `.ino`, for reading on any device.

## Credits

Guitar conditioning and pitch tracking come from VeePedalDude's Console Guitar Synth, based on an original by John Summers (https://www.youtube.com/@johnsummers7121).
