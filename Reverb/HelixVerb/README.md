# HelixVerb

A granular reverb read from DNA. Two strands of a real gene fragment loop past a read head, and what it reads keeps turning, recolouring and regraining the tail, so a single held chord keeps changing texture, brightness and grain long after you stop playing. A grain cloud floats on top at unity or an octave up. It can be fed back into the reverb to build, or sent round its own loop to hang in the air.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Decay: 0.45 s to 9 s |
| KNOB_2 | Read Rate: how fast the read head moves along the strands |
| KNOB_3 | Strand Offset: which part of one strand is read against the other |
| KNOB_4 | Routing Depth: how far the strands can turn the reverb |
| KNOB_5 | Damping: CCW bright, CW dark |
| KNOB_6 | Mix: CCW dry, noon = both full, CW wet |
| SW1 | Recycling: grains go round their own loop at unity pitch |
| SW2 | Replication: grains are fed back into the reverb |
| SW3 | Grain pitch: unity / +1 octave |
| SW4 | Grain cloud on/off (off fades out both grain returns) |
| FS1 | Bypass |
| FS2 | Not used |

LED_1 is lit when the effect is on. LED_2 flashes when the read head finds the strands disagree.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- To see the real CPU load, set `CPU_PRINT = true` and open the Serial Monitor (Tools → USB support: CDC).
- Pots that stop short of full scale: see `KNOB_FULL_SCALE`.

`HelixVerb.txt` is a plain-text copy of the `.ino`, for reading on any device.
