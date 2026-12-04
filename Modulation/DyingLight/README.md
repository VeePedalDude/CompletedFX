# Dying Light

A swarm-synchronised spectral flanger. An FFT splits your sound into 16 zones from bass to treble. Each zone gets its own flange comb, and each comb is swept by its own "firefly": an oscillator pulled toward the others' timing (the Kuramoto model of fireflies flashing in sync).

- **Low Coupling:** every zone sweeps on its own, giving a shimmering, many-layered flange.
- **High Coupling:** the swarm locks and the zones join into one full-range jet.
- **Around noon:** it sits on the edge, catching and losing sync.

The combs are drawn straight into the spectrum, so they move without any pitch wobble, and their echoes only land after a note, never before it. After the combs, a light three-band drive breathes with the flock. Flash mode swaps the smooth pull for real firefly behaviour: each zone swoops when its firefly flashes, and the flashes nudge each other into step.

Built December 2026.

**Platform:** PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino, single file.

## Controls

| Control | Job |
|---|---|
| KNOB_1 | Rate: the swarm's average sweep speed, 0.03-5 Hz |
| KNOB_2 | Coupling: how hard the fireflies pull together. CCW = every zone free, noon = the edge of sync, CW = locked into one sweep |
| KNOB_3 | Spread: how different the fireflies' own speeds are, 0-60% |
| KNOB_4 | Manual. Flange: where the combs sit, 0.3-6 ms of delay. Phase: how many notches, 1-6 |
| KNOB_5 | Resonance: adds copies to the comb. CCW = classic flange (dry + one copy), CW = sharp ringing peaks and wide notches. Never clips |
| KNOB_6 | Depth: dry to full comb, and how much of the flock drive comes in (CCW = clean) |
| SW1 | Mode. Off = Flange (evenly spaced notches). On = Phase (each zone is a phaser, notches spaced by pitch, swept by the same fireflies) |
| SW2 | Wide: the sweep travels 2 octaves (off) or 4 (on) |
| SW3 | Flash: pulse-coupled firefly sync. Each zone swoops when its firefly flashes |
| SW4 | Pitch lock: the sweep centres on the note you play |
| FS1 | Bypass |
| FS2 | Tap = Scatter (throws the fireflies out of step, then you hear them find each other again). Hold = freeze the swarm |
| LED_1 (D22) | Effect on |
| LED_2 (D23) | Flashes when the swarm flashes together (dark when out of sync), solid while frozen |

## Build

- Arduino IDE with DaisyDuino. Board: Daisy Seed.
- Latency is 15.7 ms, dry included. The FFT frame work is spread over four audio blocks so no single block runs long, which keeps it inside the CPU budget.
- Every value worth changing is in the **TWEAK ZONE** at the top of the `.ino`, each with its unit and a safe range. That includes:
  - the zone range and sweep limits (`ZONE_LOW_HZ`, `ZONE_HIGH_HZ`, `COMB_MAX_MS`, `SWEEP_SLEW_OCT_S`);
  - how hard the swarm syncs (`SYNC_MIN_PULL_HZ`, `FLASH_PULL_MAX`);
  - the drive (`DRIVE_DB`, `FLOCK_DRIVE_DB`, the band splits, `DRIVE_WARMTH`);
  - the bass crossover (`BASS_KEEP_HZ`);
  - input and output boost (`PRE_BOOST_DB`, `POST_BOOST_DB`).
- `KNOB_FULL_SCALE` is 1.0 for standard pots. If full clockwise stops short of the end of a range, set it to the raw reading your pots reach (0.75 is common).

`DyingLight.txt` is a plain-text copy of the `.ino`, for reading on any device.

This is meant to be stolen and improved. Fork it, rip modules out of it, port it.
