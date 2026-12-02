# CemeteryVerb

The "Take 2" cemetery impulse response rebuilt as an algorithmic reverb. There's no IR loader and no convolution. The measured IR became:

- 128 early-reflection taps: the exact echo pattern of the first 600 ms
- three feedback delay networks: Bloom (~1.5 s swell), Body (~15 s) and Long (~25 s faint tail)
- an EQ per network, fitted to the IR's tone

With every knob at noon, it matches the IR.

On top of that sit a grain cloud with six pitch modes, Shimmer, Freeze, Infinite, and the **Ouija board**: your playing pushes a planchette around a board, and each letter it passes gives its own few reverb lines a faint nudge.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = IR balance, CW wet |
| KNOB_2 | Decay: noon = measured |
| KNOB_3 | Size: noon = measured space |
| KNOB_4 | Tone: noon = flat; CCW darker, CW brighter |
| KNOB_5 | Early reflections (SW2 off) / Cloud amount (SW2 on) |
| KNOB_6 | Predelay |
| SW1 | Drift + Ouija board (off = both fully off). LED_1 flicks when a letter is crossed |
| SW2 | Cloud: grains of your playing scattered into the reverb |
| SW3 | Pitch scroll: each flip steps Smear → Octave up → Fifth → Octave down → Octaves → Reverse. LED_2 flashes the mode number |
| SW4 | Shimmer: grains taken from the tail and fed back (needs SW2) |
| FS1 | Bypass |
| FS2 | Freeze |
| FS1 + FS2 | Infinite (both LEDs blink); tap FS2 to leave |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- To check CPU load on your pedal: set `CPU_PRINT = true` and open the USB serial monitor (Tools → USB support → CDC).

`CemeteryVerb.txt` is a plain-text copy of the `.ino`, for reading on any device.
