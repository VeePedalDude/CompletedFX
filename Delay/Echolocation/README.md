# Echolocation

Your guitar as sonar. Your playing goes out through a sonar transmitter into the sea, bounces off a target, the surface and the seabed, and comes back up through an old receiver. The water darkens every echo the further it travels.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Mix: the dry stays full up to noon, then gives way to the sea |
| KNOB_2 | A2 | Range: how far away the target is, 12 to 340 m. The echoes spread out and darken with distance |
| KNOB_3 | A3 | Depth: how deep the water is, 12 to 180 m, which moves the seabed returns |
| KNOB_4 | A4 | Motion: the target drifts, so the echoes bend in pitch |
| KNOB_5 | A5 | Regen: how much of the echo goes back out again |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max. Past noon the receiver is pushed harder |
| SW1 | D10 | Thermocline: a warm layer over cold water bends the sound, and the echoes wander |
| SW2 | D9 | Seabed: off = soft sediment, on = a hard, metallic bottom that rings |
| SW3 | D8 | Repeater: the receiver re-sends what it hears, saturated, for longer echo trains |
| SW4 | D7 | Old set: a narrow, overdriven vintage receiver, with its noise and hum |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Ping: sends the last 100 ms you played out as a sonar pulse, even after you stop |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | A ping is going out, or echoes are coming back |

## Notes

- The echoes always die away; Regen and the repeater stretch them out but never let them run away.
- The sea, the transmitter and the receiver are all adjustable in the TWEAK ZONE at the top of the sketch.
