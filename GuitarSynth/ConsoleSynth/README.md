# ConsoleSynth

A polyphonic NES guitar synth. An FFT tracker finds the notes in what you play and hands them to a 2A03: two pulse channels for the lead, the stepped triangle for a sub octave, the delta channel (DPCM) for percussion that lands on your picking hand, and a 6581-style filter on your foot.

The emulation is in the mechanism rather than the flavour. Pitches run through the chip's 11-bit timer, volumes through its 4-bit steps, the triangle is its 32-step staircase, the noise is its 15-bit LFSR (with the 93-step short mode available), everything moves on the 60 Hz frame, and the channels are summed through the 2A03's own non-linear mixer and output filters. The drums are encoded at boot into a 1-bit delta stream and played back through a 7-bit counter that can only move 2 per step, which is where their softness comes from.

Eight voices on SWITCH_1 change the pulse pair, the duty macro, the guitar lane's tone and the filter together, so each position is a whole pedal sound rather than a different synth timbre.

**Platform:** Daisy Seed on the PedalPCB Terrarium pin layout, Arduino IDE + DaisyDuino, single file with the hardware helper pasted in. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Envelope: plucky and short to held, in the chip's 16 volume steps |
| KNOB_2 | A2 | Guitar: the guitar lane's volume, summed with the synth |
| KNOB_3 | A3 | Sub: the stepped triangle, an octave or two under what you play |
| KNOB_4 | A4 | Drums: the delta channel. Bass drum on low notes, snare on high |
| KNOB_5 | A5 | Rate: vibrato speed, the echo's time and feedback, the arp's speed, the filter sweep |
| KNOB_6 | A6 | Synth: the lead channels' volume |
| SW1 | D10 | Voice: every flip steps to the next of eight. LED_2 counts out the number |
| SW2 | D9 | Vibrato: the chip's stepped vibrato, 60 times a second |
| SW3 | D8 | Echo: repeats a whole number of frames apart, feedback from KNOB_5 |
| SW4 | D7 | Slide: portamento, the timer walking to the new note frame by frame |
| FS1 | D25 | Hold = filter on your picking; tap = filter sweeping on its own |
| FS2 | D26 | Hold = harmony; tap = arp up through the notes you're holding |
| LED_1 | D22 | Solid while either footswitch is held; otherwise a flash per drum hit and arp step |
| LED_2 | D23 | Always pulsing at the KNOB_5 rate. Wide pulses while the filter sweeps. Counts the voice number after a scroll |

## The eight voices

| # | Name | Pulse pair | Duty macro | Filter |
|---|---|---|---|---|
| 1 | FAT | 50/50, +7 cents | still | low pass, nearly open |
| 2 | CLASSIC | 25/25, +12 cents | still | low pass with some ring |
| 3 | THIN | 12.5/12.5, +5 cents | 4 steps / 50 ms | notch |
| 4 | OCTAVE | 25/25, +12 semitones | still | low pass, resonant |
| 5 | FIFTH | 50/25, +7 semitones | still | band pass |
| 6 | HOLLOW | 12.5/50, locked | 2 steps / 33 ms | high pass |
| 7 | WIDE | 25/50, +25 cents | 2 steps / 67 ms | low + band |
| 8 | SOLO | one oscillator, 50% | 4 steps / 33 ms | low pass, most resonant |

## Footswitches

**FS1 — the filter.** The 6581 had one filter for all its voices, two poles, with the low, band and high outputs on separate switches you could set in any combination. Cutoff is an 11-bit register and resonance a 4-bit one, and past about three quarters the real chip would ring and then howl, so there's a cap. Hold FS1 and the cutoff rides your picking, about three octaves from a soft note to a hard one. Tap it and it sweeps on its own at the KNOB_5 rate. Untouched, the filter is out of circuit entirely.

**FS2 — harmony and arp.** Hold it and you get a harmony: on a chord of three or more it sounds your own notes at once, and on one or two notes it adds a fifth. A second mirrored pulse pair handles this, since the real chip only had two and that's exactly why NES music arpeggiates chords instead of holding them. Tap FS2 and it arpeggiates up through the held notes instead, a whole number of frames apart.

## Tracking

- Up to six notes at once, from B1 (61.7 Hz) up, so drop tunings track. Mains hum at 60 Hz is ignored.
- Single notes lock on in about 50 ms and land within about 7 cents of the chip's timer grid.
- Each pick restarts the tracker's window, so repeated notes and chord changes come through.

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Every value worth changing is a named `#define` at the top of the `.ino`, grouped by section, with a unit and a safe range on each. The per-voice tables (`PAIRS`, `DUTY`, `LANE`, `FILT`) sit together so a voice can be re-shaped a row at a time.
- If full CW on a knob doesn't reach the end of a range, see `KNOB_FULL_SCALE` in the TWEAK ZONE.

`ConsoleSynth.txt` is a plain-text copy of the `.ino`, for reading on any device.

## Credits

Guitar conditioning and pitch tracking come from VeePedalDude's Console Guitar Synth, based on an original by John Summers (https://www.youtube.com/@johnsummers7121).
