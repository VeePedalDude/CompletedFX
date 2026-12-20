# Numbers Station

Your guitar, broadcast and caught on an old shortwave receiver. It goes out through a tube transmitter, bounces off the ionosphere and comes back on a tube receiver with a mechanical filter and a small speaker. The sky fades and smears it; you tune it in.

**Platform:** Daisy Seed on the PedalPCB Terrarium, Arduino IDE + DaisyDuino, single file. Nothing else to keep alongside it.

## Controls

| Control | Pin | Job |
|---|---|---|
| KNOB_1 | A1 | Mix: the dry stays full up to noon, then gives way to the radio |
| KNOB_2 | A2 | Tuning: noon is on the station. Either way detunes: AM fades and thins, SSB goes Donald Duck |
| KNOB_3 | A3 | Spread: how far apart the sky's echoes land (much further with SW2 on) |
| KNOB_4 | A4 | Turbulence: how fast and deep the signal fades and wobbles, and how much it crackles |
| KNOB_5 | A5 | Bandwidth: the receiver's filter, 450 Hz to 6.8 kHz |
| KNOB_6 | A6 | Level: silent (CCW), unity at noon, +12 dB at max. Past noon the tubes are pushed harder |
| SW1 | D10 | SSB: off = AM, on = single sideband |
| SW2 | D9 | Long path: the signal takes the long way round the planet, echoes up to 105 ms |
| SW3 | D8 | AGC: the receiver rides its own gain, pumping on loud notes |
| SW4 | D7 | Static: noise, crackles, neighbouring stations, the oscillator leaking and mains hum |
| FS1 | D25 | Bypass: tap = on/off, hold = the opposite until you let go |
| FS2 | D26 | Lose the signal: tap = lost until you tap again, hold = only while held. It fades back in |
| LED_1 | D22 | Effect on |
| LED_2 | D23 | Strong reception (off while the signal's lost) |

## Notes

- No radio signal is transmitted: it's all inside the pedal.
- The transmitter, sky, receiver and speaker are all adjustable in the TWEAK ZONE at the top of the sketch.
