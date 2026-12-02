# CemeteryDelay

CemeteryVerb's echo pattern and grains, turned into a delay. It has two delays that can feed each other:

- **Main:** bold, clean repeats. Reads land on whole samples, so nothing blurs a repeat. The **Busy** knob fills each repeat cycle with the cemetery IR's 24 strongest echoes, scaled to the delay time and added strongest first. It goes from one clean echo to the cemetery's own rhythm.
- **Grain:** a delay made of grains. With **Smear** fully CCW it's a clean second delay at ¾ of Time. Fully CW it's the scattered grain cloud. The pitch modes are on a scroll switch.

Changing Time crossfades to the new time, with no pitch bend and no click.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Mix: CCW dry, noon = both full, CW wet |
| KNOB_2 | Time: 80 ms–2 s (the grain delay follows at ¾) |
| KNOB_3 | Repeats |
| KNOB_4 | Busy: one echo → the cemetery's echo pattern |
| KNOB_5 | Grain delay level (SW2 on) |
| KNOB_6 | Smear: tight grain delay → grain cloud |
| SW1 | Ouija board: your playing moves a planchette; each letter it passes lifts two of the Busy echoes for a few seconds; YES/NO lean the grains forward/back. LED_1 flicks on each letter |
| SW2 | Grain delay on |
| SW3 | Pitch scroll: each flip steps Smear → Octave up → Fifth → Octave down → Octaves → Reverse. LED_2 flashes the mode number |
| SW4 | Routing scroll: each flip steps 1 Parallel → 2 Main→Grain → 3 Grain→Main → 4 Cross. LED_1 flashes the number |
| FS1 | Bypass |
| FS2 | Freeze: what's in the delays loops forever, new playing stays out |
| FS1 + FS2 | Infinite: repeats never fade and you keep layering (both LEDs blink); tap FS2 to leave |

Every feedback path has a low cut, a high cut and a limiter. Builds up at extreme settings (Cross + Octave up + full Repeats) are held at a safe level.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The sketch forces full-speed compiling itself, so the Optimize menu setting doesn't matter.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range.
- To check CPU load on your pedal: set `CPU_PRINT = true` and open the USB serial monitor (Tools → USB support → CDC).

`CemeteryDelay.txt` is a plain-text copy of the `.ino`, for reading on any device.
