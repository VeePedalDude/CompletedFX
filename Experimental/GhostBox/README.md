# Ghost Box

Something is talking in your guitar's static. It holds on to what you just played and a voice starts to babble inside it, in syllables that almost sound like English. There is no word list in here. Any words you hear are yours.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Contact: only the held static (CCW) to only the voice (CW) |
| KNOB_2 | A2 | Level: silent (CCW), unity at noon, +12 dB at max |
| KNOB_3 | A3 | Linger: how long it holds on to what you played, 0.3-10 s |
| KNOB_4 | A4 | Voice: sung on your notes (CCW) to whispered (CW) |
| KNOB_5 | A5 | Throat: big and deep (CCW), a person at noon, small (CW) |
| KNOB_6 | A6 | Mix: dry (CCW), dry with the voice under it at noon, only the ghost (CW) |
| SW1 | D10 | Radio: puts the ghost on an old AM radio scanning the dial, with hiss, crackle, fading, whistles and drift. Off and on again retunes it |
| SW2 | D9 | Duet: a second, deeper voice answers the first |
| SW3 | D8 | Backwards: words are spoken in reverse |
| SW4 | D7 | Two-way: the ghost comes through a small gritty radio, with a squelch after each phrase |
| FS1 | D25 | Bypass: tap to toggle |
| FS2 | D26 | Tap = Freeze (it keeps talking with the sound it has), hold = Possess (full voice, your dry guitar ducks) |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Flickers with the voice; solid = Freeze |

## Notes

- Experimental. The pedal changes as it warms up: the pre boost gets louder and grittier, and Radio drifts off station. Give it a few minutes.
- The boost is always on, so the pedal is louder than bypass with Level at noon. Set `BOOST_COLD_DB` and `BOOST_HOT_DB` to 0 for no pre boost.
- If it sounds the same cold and warm, move `HEAT_COLD_C` and `HEAT_HOT_C` closer together.
- Low strings come out as more of a murmur than a sung note. The voice sings clearest higher up the neck.
- `TALK_RATE` sets how fast it talks. All tuning constants are in the TWEAK ZONE at the top of the sketch, and the sounds it can make are in THE MOUTH below it.
- There are ideas for taking it further, including a real radio, in the notes at the top of the sketch.
