# Neuron Fuzz

Extreme asymmetric fuzz with stacked wavefolders, run by a small nervous system that listens to how you play. Notes hit hard and change texture as they decay, chords turn into dense intermodulation, and the whole thing tires over a hard passage and recovers when you rest. There's a resonant four-pole ladder filter, a gritty grain octave up and octave down that the network shapes, a feedback voice that speaks while you play, and an EEG ring modulator on a footswitch.

**Platform:** Daisy Seed, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Drive: input into the network |
| KNOB_2 | A2 | Low: low path gain; also the sub amount when SUB is on |
| KNOB_3 | A3 | High: high path gain; also the octave amount when OCTAVE is on |
| KNOB_4 | A4 | Tone: ladder cutoff, the floor the filter opens up from as you dig in |
| KNOB_5 | A5 | Resonance |
| KNOB_6 | A6 | Level |
| SW1 | D7 | Octave up |
| SW2 | D8 | Sub octave down |
| SW3 | D9 | Feedback voice in the filter (speaks while you play; above ~85% of Resonance it keeps going until the gate closes) |
| SW4 | D10 | Corpus callosum: the low and high halves modulate each other |
| FS1 | D25 | Tap for bypass; hold for momentary, restored on release |
| FS2 | D26 | Hold for EEG ring modulation |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Lit while the gate is open (and while the ring mod is held) |

## Notes

- The output gate is keyed by your guitar input and learns your rig's hum and hiss after a few seconds, then mutes fully between notes. If LED_2 stays lit with nothing playing, something on the input is holding it open.
- Level at noon sits close to bypass; roll it back a touch for unity.
- The tuning constants are grouped in the TWEAK ZONE at the top of the sketch, each with a safe range.
- `NeuronFuzz_MAP.txt` lists everything the sketch can read and write live. Set `ENABLE_SERIAL_MAP` to true to poke at it over USB serial.
