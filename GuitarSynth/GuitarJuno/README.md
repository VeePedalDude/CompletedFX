# GuitarJuno

A polyphonic Juno-style analog synth played from a guitar. An FFT tracker finds up to six notes in what you play, and each note gets its own voice: a DCO (sawtooth, pulse with PWM and a sub octave), a 24 dB/oct resonant low-pass, an envelope, a shared LFO and the BBD chorus.

Nothing becomes a MIDI note on the way. Each voice is handed the string's own frequency every few milliseconds, so bends, slides and vibrato come through as pitch rather than as note events. How hard you pick a note opens that note's filter and sets its envelope depth, the way velocity does on a keyboard.

**Platform:** Daisy Seed on the PedalPCB Terrarium pin layout, Arduino IDE + DaisyDuino, single file with the hardware helper pasted in. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Cutoff: filter frequency, dark to open |
| KNOB_2 | A2 | Guitar: the guitar lane's volume, summed with the synth |
| KNOB_3 | A3 | Resonance: flat to on the edge of whistling |
| KNOB_4 | A4 | Touch: how far your picking opens each note's filter |
| KNOB_5 | A5 | Envelope: plucky and short to a slow swell with a long tail |
| KNOB_6 | A6 | Synth: the synth's volume |
| SW1 | D10 | Patch: every flip steps to the next of eight. LED_2 blinks the number |
| SW2 | D9 | Chorus: every flip steps off → I → II. LED_2 blinks the mode |
| SW3 | D8 | Lane: the guitar lane's voice, off = lead, on = clean |
| SW4 | D7 | Fast: the LFO and the arp run faster |
| FS1 | D25 | Tap = arp over the held notes (0/7/12 on a single note); hold = harmony a fifth up, momentary |
| FS2 | D26 | Tap = LFO into the filter on/off; hold = momentary |
| LED_1 | D22 | Arp cycle pulse; solid during a harmony hold |
| LED_2 | D23 | Blinks the patch number, and the chorus mode when that changes |

## Patches

| # | Name | Character |
|---|---|---|
| 1 | POLYSYNTH | The Juno's signature saw-and-pulse stack |
| 2 | STRINGS | Slow attack, chorused, long release |
| 3 | BRASS | Filter swell on the attack, pulse-led |
| 4 | BASS | Sub-heavy, short, tight filter |
| 5 | PAD | Soft, wide, long everything |
| 6 | ORGAN | Square, no envelope movement, fast |
| 7 | SWEEP | Long filter sweep with resonance |
| 8 | PLUCK | Short, bright, percussive |

Each patch is one row of a table near the top of the sketch — oscillator mix, pulse width and PWM, cutoff, resonance, the full ADSR, LFO amounts, keyboard tracking and a level trim. A patch can be re-shaped a row at a time without touching any code.

## LIFE: the pitch movement a real string has

A plucked string is never still. It starts sharp, because the pluck stretches it, and that extra tension decays faster than the note does. It also wanders, because a hand is not a tuning machine. A synth that tracks pitch perfectly loses both and starts to sound like a keyboard.

Two things put it back, both in the TWEAK ZONE under `LIFE`:

- **Bloom.** The strike is captured as the note starts, and its size scales with how hard you hit — then it decays faster than the envelope, so the note settles into tune. `BLOOM_CENTS` sets how sharp the hardest pick goes.
- **Drift.** A slow wander whose width comes from how much the tracker's own estimate is moving on that string. A clean, well-fretted note barely drifts; a bend or a loose grip drifts more. `DRIFT_K` scales it.

Each patch has a `life` column, so ORGAN sits still while STRINGS and PLUCK move. Set `BLOOM_CENTS` and `DRIFT_K` to 0 and the synth tracks dead straight.

## Tracking

- Up to six notes at once, from B1 (61.7 Hz) up, so drop tunings track. Mains hum at 60 Hz is ignored.
- Single notes lock on in about 50 ms and sit within about 1 cent.
- Each pick restarts the tracker's window, so repeated notes and chord changes come through.
- A note that is an exact octave or overtone of a lower note in the same chord isn't given its own voice. The chord still sounds right, because the root and third remain.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is a named `#define` at the top of the `.ino`, grouped by section, with a unit and a safe range on each.
- If full CW on a knob doesn't reach the end of a range, see `KNOB_FULL_SCALE` in the TWEAK ZONE.

`GuitarJuno.txt` is a plain-text copy of the `.ino`, for reading on any device.

## Credits

Guitar conditioning and pitch tracking come from VeePedalDude's Console Guitar Synth, based on an original by John Summers (https://www.youtube.com/@johnsummers7121).
