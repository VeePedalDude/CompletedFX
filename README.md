# CompletedFX

Finished Daisy Seed effects by VeePedalDude. They're free and open source, shared with the DIY pedal community.

**The road to 100 effects:** `████████░░░░░░░░░░░░` **41 / 100**

Effects are grouped by category (`Reverb/`, `Delay/`, `Modulation/`, `Pitch/`, `GuitarSynth/`, `Saturation/`, `Experimental/` and so on), and each effect gets its own folder:

- `Name.ino`: the sketch, for the Arduino IDE + DaisyDuino
- `Name.txt`: a plain-text copy of the sketch
- `README.md`: controls and build notes

Unless a folder says otherwise, the target is the PedalPCB Terrarium.

## Reverb

| Effect | What it is |
|---|---|
| [CemeteryVerb](Reverb/CemeteryVerb/) | A cemetery impulse response rebuilt as an algorithmic reverb, with a grain cloud, Shimmer, Freeze, Infinite and a ouija-board modulation engine |
| [SaturnVerb](Reverb/SaturnVerb/) | A Sega Saturn sound chip (SCSP) DSP emulator running eight reverb programs, from ROOM to ECHO-VERB, with LO-FI, Duck, a feedback loop, Freeze, Infinite and a Saturn-themed boost |
| [Tesseract](Reverb/Tesseract/) | A reverb built from a turning four-dimensional hypercube, with a Rate knob, octave-up and reverse grains, Shimmer, colour and dynamics that move with the shape, Freeze with its own echo, and an Infinite delay |
| [Pseudosphere](Reverb/Pseudosphere/) | A reverb set on the impossible hyperbolic horn, whose circles ring as tuned resonators in octaves or fifths, climb forever and follow your note, with a geometry-steered tone control, colour and dynamics, Freeze with its own echo, and an Infinite delay |
| [Rank48](Reverb/Rank48/) | Two rooms that multiply each other through the new 48-multiplication matrix algorithms, with Product and Ghost knobs, seven scrollable algorithms, Spin, Orbit, a Drift/Ring carrier, colour that follows the math, Freeze with its own echo, and an Infinite delay |
| [Ghost Doppler](Reverb/GhostDoppler/) | A room whose walls move, so every echo bends in pitch, with Breathe/Sway, Push (your playing shoves the walls), five scrollable room shapes, early reflections, colour that follows the room, Freeze with its own echo, and an Infinite delay |
| [HelixVerb](Reverb/HelixVerb/) | A granular reverb read from DNA: two looping strands keep turning, recolouring and regraining the tail, with a grain cloud at unity or +1 octave, Replication back into the reverb and a Recycling loop |
| [PS1 Void Reverb](Reverb/PS1VoidReverb/) | The PlayStation's own reverb fed by two grain delays, with a shimmer, two feedback paths, a driven core tone, dirt on the tail, a pre boost that heats up with the pedal, and something in there that reacts to your playing |
| [Grandfather](Reverb/Grandfather/) | An early-digital rack in a pedal: five rooms from a small room to a cosmic wash, a dark single-repeat delay, freeze, and the whole signal through 12-bit converters, brick-wall filters and analog stages of the time |
| [Tristram](Reverb/Tristram/) | Dark rhythmic echoes walking into a huge stone room, with a mid-90s soundcard switch, a detuned double, freeze, and an infinite mode that keeps stacking what you play |
| [Menger](Reverb/Menger/) | A reverb inside a breathing stone Menger sponge: four levels of tunnels, walls that stretch and ripple, a stone body that rings along, freeze and infinite |
| [Poincare](Reverb/Poincare/) | A reverb with no walls: sound goes all the way around a closed universe and comes back from every direction, with a 3-sphere switch, dispersion, an orbiting listener, a breathing universe, freeze and infinite |

## Delay

| Effect | What it is |
|---|---|
| [CemeteryDelay](Delay/CemeteryDelay/) | Bold delay with the cemetery IR's echo pattern on a Busy knob, plus a grain delay that smears from a clean echo into a cloud, with pitch modes and four routings between the two |
| [Musica Mundana](Delay/MusicaMundana/) | A delay whose repeats bloom into a chorus that widens with every echo, with a golden second line, three grain delays (smooth, scattered, sliced) with pitch and reverse, freeze, a purge footswitch and a layer of sacred numbers underneath |
| [Sierpinski](Delay/Sierpinski/) | A fractal delay: the repeats are sliced and dealt across three taps by a Sierpinski curve, whose turns pitch them, reverse them and fold the sound going in, with semitone quantize, deep grains and a hold footswitch |
| [Dragon Curve](Delay/DragonCurve/) | A fractal delay: a dragon curve walks itself across your repeats, choosing taps, fifths, octaves and backwards grains with every turn, plus a resonant body, a violin swell and a geometry hold |
| [Echolocation](Delay/Echolocation/) | Your guitar as sonar: echoes off a target, the surface and the seabed with real travel times through sea water, a thermocline, a ringing metal seabed, a saturated repeater, an old receiver, and a footswitch that pings out your last notes |

## Modulation

| Effect | What it is |
|---|---|
| [MobiusPhaser](Modulation/MobiusPhaser/) | Barber pole phaser steered by a Möbius strip, with drive inside the stages, a stage-count scroll and a spin-up footswitch |
| [KnotPhaser](Modulation/KnotPhaser/) | Phaser steered by a bead winding a torus knot, with octave down, octave up, stutter, crush and motion freeze all driven by the knot |
| [VoidChoir](Modulation/VoidChoir/) | The Ancient Void Choir of Discarded Gears: a 12-voice stepped-LFO chorus with a grain arpeggiator, sub octave, tight low lane and a feedback swell into self-oscillation |
| [Sepulcher](Modulation/Sepulcher/) | Sepulcher of Returning Stars: a three-body gravity orbit steering a per-band comb, a gravity phaser, a sub and a reversible octave shimmer halo, with a slingshot footswitch |
| [Phosphor](Modulation/Phosphor/) | Waveform-picture flanger: an oscilloscope snapshot's peaks and dips become the comb's taps, tuned to your note, then the time base sweeps them across your harmonics. Octave up and down drawn from the same picture, with Freeze |
| [Jetstream](Modulation/Jetstream/) | Classic flanger with every control put to work: Manual, Width, Rate, Regen, Color and Mix, plus negative regen, through-zero, envelope sweep, seven sweep shapes and tap tempo with hold-to-freeze |
| [Dying Light](Modulation/DyingLight/) | Spectral flanger: 16 FFT zones, each comb swept by its own firefly oscillator. Coupling pulls the swarm from free shimmer into one locked jet, with a pulse-coupled Flash mode, Phase mode, Pitch lock, Scatter and a drive that breathes with the flock |
| [SaturnMod](Modulation/SaturnMod/) | The Sega Saturn sound chip (SCSP) from SaturnVerb running nine modulation programs: chorus, flanger, vibrato, phaser, tremolo, harmonic trem, ring mod, rotary and detune, with seven scrollable LFO shapes, tap tempo, a rate ramp and a Saturn-themed boost |
| [ZETA](Modulation/ZETA/) | Riemann-zeta modulation engine: one engine driving chorus, phaser, tremolo and a coloured resonant filter, from plain sine motion to never-repeating complexity, with a drive that breathes with it and an audio-rate layer on FS2 |
| [Murmuration](Modulation/Murmuration/) | A 128-voice chorus whose voices can flock, from a shimmering crowd to one great turning sweep, with sections, waves, late arrivals, a Freeze and Scatter footswitch and a pre boost that heats up with the pedal |
| [QRS Trem](Modulation/QRSTrem/) | A tremolo that beats like a heart, with a breath underneath, thumps that follow your picking, reversed snippets, a stethoscope tone and a lub-dub drum kit that the guitar ducks under |
| [Polymeter Funeral Gate](Modulation/FuneralGate/) | A tremolo that plays two meters at once on one beat: each beat opens the gate, downbeats hit hardest, and the phrase hits and strobes when both meters land together. Smooth to chopper feel, six meter pairs on a footswitch |

## Saturation

| Effect | What it is |
|---|---|
| [Parasite Distortion](Saturation/ParasiteDistortion/) | Gated square-wave fuzz with octave down/up, a parallel wavefolder and three grain voices that stack free intervals or chord shapes around your note, through a SID-style filter and a 6-bit console DAC, with a five-target LFO |
| [Neuron Fuzz](Saturation/NeuronFuzz/) | Extreme asymmetric fuzz with stacked wavefolders, run by a small nervous system that listens to your playing and tires over a hard passage, with a resonant ladder filter, octave up, tracked sub, a feedback voice and an EEG ring modulator |

## Pitch

| Effect | What it is |
|---|---|
| [Numbers Station](Pitch/NumbersStation/) | Your guitar broadcast and caught on an old shortwave receiver: tune it in on AM or single sideband, with a fading, smearing sky, a long path round the planet, AGC pumping, static and neighbouring stations, and a footswitch that loses the signal |

## Guitar synths

| Effect | What it is |
|---|---|
| [GuitarFM](GuitarSynth/GuitarFM/) | Polyphonic YM2612-style FM guitar synth: an FFT tracker finds up to six notes, each gets a four-operator FM voice in one of the chip's eight algorithms, with pick-driven brightness, six patches, arp/harmony, vibrato, a depth LFO, console delay and a lead/clean guitar lane |
| [GuitarJuno](GuitarSynth/GuitarJuno/) | Polyphonic Juno-style analog synth: an FFT tracker finds up to six notes, each getting a DCO (saw, pulse with PWM, sub), a 24 dB/oct resonant filter, an envelope and the BBD chorus. Pitch is handed over continuously rather than as MIDI notes, so bends and vibrato come through, and a LIFE stage puts back the attack bloom and drift a real string has. Eight patches, arp/harmony, LFO-to-filter and a lead/clean guitar lane |
| [ConsoleSynth](GuitarSynth/ConsoleSynth/) | Polyphonic NES (2A03) guitar synth: two pulse channels through the chip's 11-bit timer and 4-bit volumes, its 32-step triangle as a sub, DPCM percussion that lands on your picking hand, and a 6581-style multimode filter on a footswitch. Eight voices that change the pulse pair, duty macro, guitar lane tone and filter together, plus harmony, arp, stepped vibrato, frame-quantised echo and portamento |

## Experimental

| Effect | What it is |
|---|---|
| [Cochlea](Experimental/Cochlea/) | A halo of resonators poised at the edge of oscillation, like the hair cells in your ear, sustaining only the partials of the note you play, with a tempo-locked bowed swell, a smeared delay, Freeze, Infinite and a FreqOut-style feedback voice |
| [NES Grain Shimmer](Experimental/NESGrainShimmer/) | Three-voice grain shimmer (octave down, fifth, two octaves up) through console-style saturation, with a parallel sub and octave up, a violin-bow swell for string-machine pads and a hold-to-capture Freeze loop |
| [Ghost Box](Experimental/GhostBox/) | A voice that babbles in your guitar's static, sung or whispered, with a second voice that answers, backwards speech, an old AM radio that drifts as the pedal warms up, a two-way radio, Freeze, Possess and a pre boost that heats up with the pedal |
| [Stadium](Experimental/Stadium/) | A crowd that sings your riff back, drunk or sober, and gets louder as it learns the tune, with four chants, claps, cheers, a stadium PA with echoes, crowd and PA feedback, an Encore footswitch and a pre boost that heats up with the pedal |
| [Golers Verb](Experimental/GolersVerb/) | A reverb made of laser speckle with code written in its tail, spelled from what you play, with falling rain, octave shimmer, feedback, a Freeze and Breakthrough footswitch and a pre boost that heats up with the pedal |
| [Calabi](Experimental/Calabi/) | A spectral memory: your playing is written onto five sheets of a winding surface and read back folded, swapped, smeared or upside down, with freeze |

Questions or ideas: veepedaldude@gmail.com
