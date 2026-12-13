# Ghost Doppler

A reverb inside a room whose walls move. Every echo bends in pitch as it comes back, the way a sound would off a wall that's moving toward you or away. Slow walls give a drifting, seasick bloom; fast ones a shimmering, chorused wash. Push lets your playing shove the walls outward and then they spring back, so a hard strum sags the tail's pitch before it rings back up. Five room shapes are on a scroll switch, and the walls travel to the new shape while you play.

The colour stages follow the room, and the full setup is here too: a compressor, Freeze with its own echo for playing over the pad, and an Infinite delay.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = both full, CW wet |
| KNOB_2 | Decay: 0.5 s to 20 s |
| KNOB_3 | Size |
| KNOB_4 | Tone |
| KNOB_5 | Speed: how fast the walls move (0 = a still room) |
| KNOB_6 | Rate: how often the walls swing back and forth |
| SW1 | Breathe (all walls together) / Sway (each wall its own rhythm) |
| SW2 | Push: your playing pushes the walls out |
| SW3 | Shape (scroll): Golden, Studio, Cube, Hall, Shaft; LED_2 flashes the number |
| SW4 | Early reflections |
| FS1 | Bypass (acts on release) |
| FS2 | Freeze (acts on release). The walls keep moving, so the pad keeps bending. Your guitar gets the compressor, the colour and a simple echo |
| FS1 + FS2 held | Infinite delay: the echo holds what you just played while you play over it. Let go to release |

LED_1 is lit when the effect is on. LED_2 flashes the shape number after a scroll. Otherwise it's solid when frozen, blinks fast during Infinite, and lights while the walls are coming toward you.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes the room shapes, the wall speed and travel, and where the player and listener stand.
- To see the real CPU load, set `CPU_PRINT = true` and open the Serial Monitor (Tools → USB support: CDC).
- Pots that stop short of full scale: see `KNOB_FULL_SCALE`.

`GhostDoppler.txt` is a plain-text copy of the `.ino`, for reading on any device.
