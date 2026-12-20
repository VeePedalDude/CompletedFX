# Polymeter Funeral Gate

A tremolo that plays two meters at once. Two meters, say 4 against 3, run on one beat. Each beat opens the gate, their downbeats hit hardest, and when both downbeats land together the phrase comes round and the LEDs flare.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Tempo: 30 to 240 BPM |
| KNOB_2 | A2 | Depth: how far the gate closes between hits. Max = silence between them |
| KNOB_3 | A3 | Feel: smooth pulses (CCW) to a hard chopper (CW) |
| KNOB_4 | A4 | Shape: Smooth, how quickly each pulse dies away. Step, how long the gate stays open |
| KNOB_5 | A5 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_6 | A6 | Mix: dry to gated |
| SW1 | D10 | Phrase: the beat where both meters start together hits harder, and the LEDs strobe |
| SW2 | D9 | Combine: off = both meters add up (busy). On = only where they agree comes through |
| SW3 | D8 | Swap: swaps the two meters (4:3 becomes 3:4) |
| SW4 | D7 | Layer: off = the first meter alone. On = both |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Meters: tap = next pair, hold = back one. The LEDs blink the new pair, first meter then second |
| LED_1 | D22 | The first meter: a flick each beat, longer on its downbeat, a strobe when the phrase comes round |
| LED_2 | D23 | The same for the second meter. Both dark = bypassed |

## Meter pairs

3:2, 4:3, 5:4, 7:4, 5:3 and 7:5. It starts on 4:3. The list is in the TWEAK ZONE at the top of the sketch, and you can put any two numbers from 2 to 16 in it.

## Notes

- Pulse speeds, chopper widths, accent strengths, the phrase hit and the level make-up are all in the TWEAK ZONE too.
