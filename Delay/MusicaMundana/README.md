# Musica Mundana

A delay whose repeats turn into a chorus, and each repeat spreads a little wider than the one before. A second line sits off the beat beside it. Three grain delays can be switched in, you can freeze it, and a footswitch empties it. Underneath is a layer of sacred numbers that you feel more than hear.

Changing Time crossfades to the new time, with no pitch bend and no click.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Time: 60 ms–1.2 s. Tap tempo takes over until you move it |
| KNOB_2 | Feedback: fully down = one repeat; long tails live in the top half |
| KNOB_3 | Mix: CCW dry, CW wet (equal-power) |
| KNOB_4 | Depth of the chorus on the repeats and the shimmer on the dry signal. The bottom eighth fades both out |
| KNOB_5 | Motion: chorus rate and grain size together. Up = faster chorus and smaller, grainier grains |
| KNOB_6 | Level: off, about the bypassed guitar at noon, +12 dB at full |
| SW1 / SW2 | Grain delay: SW1 = Cantor (smooth), SW2 = Cloud (scattered), both = Litany (slices) |
| SW3 | Pitch: Cantor an octave up, Cloud octaves and fifths, Litany an octave down |
| SW4 | Reverse: Cantor and Litany backwards, Cloud some grains backwards |
| FS1 | Tap = tap tempo, hold = freeze |
| FS2 | Jubilee: empties every line. It also happens on its own after a long silence |
| LED_1 | Blinks at the repeat time, and goes dark on every seventh |
| LED_2 | Flickers as it runs, solid while frozen |

Level mode: hold FS2 while powering up. KNOB_1 sets the input gain (0 to +21 dB), LED_1 lights on clipping, and a tap on FS2 saves it.

Bypass is true bypass in hardware.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- **Check `KNOB_FULL_SCALE` first.** It is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common).
- Values safe to change by ear are in **VOICING** at the top of the `.ino`, each with its unit and a safe range. The **SACRED NUMBERS** change the meaning more than the sound.

`MusicaMundana.txt` is a plain-text copy of the `.ino`, for reading on any device.
