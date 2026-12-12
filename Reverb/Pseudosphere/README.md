# Pseudosphere

A reverb set on the impossible horn: a surface curved like a saddle at every point, which can't exist whole in our space, so it ends at a sharp rim and narrows forever upward. Your sound travels round and round it to reach you, and the echoes thicken the further they wind. A Rate knob walks you around the horn.

The switches turn the horn into an instrument: its circles ring as tuned resonators, in octaves or fifths, they can climb forever without ever getting higher, and they can follow the note you play. The tone control and the colour stages move with where you stand on the horn. There's also a compressor, Freeze with its own echo for playing over the pad, and an Infinite delay.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = both full, CW wet |
| KNOB_2 | Decay: 0.6 s to 25 s |
| KNOB_3 | Size |
| KNOB_4 | Tone: CCW darker, CW brighter, with a resonant corner that moves with the horn |
| KNOB_5 | Rate: how fast you circle the horn, and how fast Endless climbs |
| KNOB_6 | Horn: level of the ringing circles (SW1) |
| SW1 | Horn: the horn's circles ring as tuned resonators |
| SW2 | Interval: octaves apart / fifths apart |
| SW3 | Endless: the ringing circles climb forever |
| SW4 | Follow: the circles tune to the note you play (off = low E) |
| FS1 | Bypass (acts on release) |
| FS2 | Freeze (acts on release). While frozen your guitar gets the compressor, the colour and a simple echo |
| FS1 + FS2 held | Infinite delay: the echo holds what you just played while you play over it. Let go to release |

LED_1 is lit when the effect is on. LED_2 is solid when frozen, blinks fast during Infinite, and otherwise lights while you're on the source's side of the horn.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- CPU load is close to CemeteryVerb's; listen for strain before raising counts.
- Pots that stop short of full scale: see `KNOB_FULL_SCALE`.

`Pseudosphere.txt` is a plain-text copy of the `.ino`, for reading on any device.
