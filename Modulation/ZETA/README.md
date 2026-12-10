# ZETA

A modulation engine built from the zeros of the Riemann zeta function. One engine drives four processes at once: chorus, phaser, tremolo and a resonant filter. Each one can be switched in on its own. With one zero you get plain, classic modulation. Add more and the motion grows more complex, but it stays deterministic and never loops.

- **Order** brings in more of the engine. Low orders are conventional, and high orders turn intricate.
- **Drive** pushes the sound before and after the processes, and the boost breathes along with the modulation.
- **FS2** brings in a second layer of higher zeros running at audio rate: FM on the chorus, growl on the phaser and filter, and ring-style tremolo.
- The resonant filter carries its own colour, which comes in as Order rises.

Built December 2026.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Rate: speed of the whole engine (slowest layer 0.05-5 Hz). The audio layer follows it |
| KNOB_2 | Depth: how hard every process is pushed, audio layer included |
| KNOB_3 | Order: how much of the engine contributes. CCW = one smooth sine, CW = complex. Also brings in the filter's colour |
| KNOB_4 | Decay: how much the higher parts of the engine fade. CCW = all equal, CW = mostly the first |
| KNOB_5 | Drive: boost before and after the processes, clean CCW, driven CW. Gets louder as you turn it up, about +9 dB at max |
| KNOB_6 | Mix: dry to wet |
| SW1 (D10) | Resonant filter on/off |
| SW2 (D9) | Tremolo on/off |
| SW3 (D8) | Phaser on/off |
| SW4 (D7) | Chorus on/off |
| FS1 | Bypass |
| FS2 | Tap = audio-rate layer on/off |
| LED_1 (D22) | Effect on |
| LED_2 (D23) | Follows the modulation |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- The Terrarium hardware support is pasted into the sketch, so there's no extra header to keep alongside it.
- **Check `KNOB_FULL_SCALE` first.** It is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common). With the wrong value every knob tops out early, and the drive, depth and mix never reach full.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes:
  - the rate range and how far the engine's maths may bend chorus pitch (`CHORUS_MAX_CENTS`);
  - the phaser and filter ranges and their sweep-speed ceilings;
  - the filter colour (`FILTER_COLOR`, `FILTER_COLOR_RES`);
  - the drive ranges (`DRIVE_MAX_DB`, `POST_DRIVE_MAX_DB`) and how much louder Drive gets (`DRIVE_RISE_DB`);
  - input and output boost (`PRE_BOOST_DB`, `POST_BOOST_DB`);
  - the audio layer's speed and how hard it hits each process (`AUDIO_*`).
- With every knob at max and everything on, the output limiter catches peaks as resonance and drive stack up. That's intended: the limit is there to find by ear.

`ZETA.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
