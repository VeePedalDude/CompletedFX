# Rank48

Two rooms that multiply each other. The reverb runs on the new 48-multiplication algorithms for 4×4 matrices, the first to beat Strassen in 56 years. Product sets how much each room is multiplied by the other, from clean halls to a ring-modulated haze. Ghost lets you hear the algorithm itself working inside the tail. Seven different algorithms are on a scroll switch. They all give the same exact answer, and you only hear the difference once Ghost is up.

The tone and colour stages are driven by the math as it runs. There's also a compressor, Freeze with its own echo for playing over the pad, and an Infinite delay.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = both full, CW wet |
| KNOB_2 | Decay: 0.6 s to 25 s |
| KNOB_3 | Size |
| KNOB_4 | Tone: CCW darker, CW brighter, with a corner that follows the math |
| KNOB_5 | Product: 0 = two clean rooms; up = each room multiplied by the other |
| KNOB_6 | Ghost: 0 = exact; up = the algorithm's inner workings come apart in time (needs some Product) |
| SW1 | Spin: the rooms' mixing turns slowly, faster while you play |
| SW2 | Orbit: the algorithm moves while the answer stays the same (heard with Ghost up) |
| SW3 | Scheme (scroll): every flip steps to the next of seven algorithms; LED_2 flashes the number |
| SW4 | Carrier: off = Drift (slow), on = Ring (sample by sample) |
| FS1 | Bypass (acts on release) |
| FS2 | Freeze (acts on release). While frozen your guitar gets the compressor, the colour and a simple echo |
| FS1 + FS2 held | Infinite delay: the echo holds what you just played while you play over it. Let go to release |

LED_1 is lit when the effect is on. LED_2 flashes the scheme number after a scroll. Otherwise it's solid when frozen, blinks fast during Infinite, and lights while the Ghost is loud.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- CPU load is close to CemeteryVerb's. To see the real load, set `CPU_PRINT = true` and open the Serial Monitor (Tools → USB support: CDC).
- Pots that stop short of full scale: see `KNOB_FULL_SCALE`.
- The algorithms come from the PLinOpt library (Dumas, Pernet, Sedoglavic, CeCILL-B licence); credits are in the sketch header.

`Rank48.txt` is a plain-text copy of the `.ino`, for reading on any device.
