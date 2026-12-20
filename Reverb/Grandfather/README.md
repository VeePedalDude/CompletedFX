# Grandfather

An early-digital reverb and delay. It's a late-70s / early-80s rack in a pedal: your signal goes in through an analog front end, is sampled at 24 kHz with 12 bits, run through a comb-and-allpass reverb and a dark single-repeat delay, and comes back out through the matching analog back end. Five rooms, from a small room to a cosmic wash.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Decay: how long the reverb rings, within the room you're in |
| KNOB_2 | A2 | Delay: the delay's time, 20 to 400 ms. Turning it glides the repeat in pitch, like tape |
| KNOB_3 | A3 | Tone: dark to bright, on the reverb and the repeat |
| KNOB_4 | A4 | Diffusion: separate echoes (CCW) to a smooth wash (CW) |
| KNOB_5 | A5 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_6 | A6 | Mix: the dry stays full up to noon, then gives way to the reverb |
| SW1 | D10 | Presence: off = a dark, quiet repeat. On = brighter and louder |
| SW2 | D9 | Routing: off = the reverb feeds the delay. On = they each get the input |
| SW3 | D8 | Room: flip it either way to step to the next room: Room, Plate, Hall, Cathedral, Cosmos |
| SW4 | D7 | Delay on or off |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Freeze: tap = on/off, hold = only while held. The reverb stops taking in new sound and rings on |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Blinks the room number after a change. On = frozen, fast blink = held frozen. A flicker = you're hitting the converter hard, like an old rack's peak light |

## The period sound

The whole signal, dry included, goes through the era's chain: an input op-amp stage, emphasis around the converters, steep brick-wall filters at 10 kHz, and 12-bit converters, then an output stage with a little low-end weight. The hiss steps with your playing, the top is dull and smooth, and hot, bright notes crunch.

Every unit is a little different. Change `FILTER_UNIT` in the TWEAK ZONE and you get another one.

## Notes

- Bits, emphasis, converter behaviour, the filters' character and both analog stages are in the ERA section of the TWEAK ZONE. There's also an optional compander, the early pedal-delay sound, which breathes more but makes the tails seem shorter.
- Press bypass for your clean signal: the effect itself always colours the dry, as the old racks did.
