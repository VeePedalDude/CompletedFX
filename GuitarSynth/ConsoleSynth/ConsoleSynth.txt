// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// CONSOLE SYNTH  -  NES (2A03) GUITAR SYNTH
// =============================================================================
//
// An FFT in loop() finds the notes in what you play and hands them to a 2A03:
// two pulse channels for the lead, the stepped triangle for a sub octave, and
// the delta channel (DPCM) for percussion that lands on your picking hand. Pitches
// go through the chip's own 11-bit timer, the volumes through its 4-bit steps,
// everything moves on the 60 Hz frame, and the four channels are summed through
// the 2A03's non-linear mixer and its output filters.
//
// CONTROLS (every knob: more = more)
//   KNOB_1  ENVELOPE   plucky and short -> held, in the chip's 16 volume steps
//   KNOB_2  GUITAR     the guitar lane's volume, summed with the synth. Its voice follows
//                      SWITCH_1 too, so every position is a whole pedal sound (LANE table)
//   KNOB_3  SUB        the stepped triangle, an octave or two under what you play
//   KNOB_4  DRUMS      the delta channel: bass drum on low notes, snare on high
//   KNOB_5  RATE       vibrato speed, the echo's time and feedback, and the arp's speed
//   KNOB_6  SYNTH      the lead channels' volume
//   SWITCH_1  PAIR     every flip: the next voice - pulse pair, duty macro, guitar lane
//                      tone and filter all change together. LED_2 counts out the number
//                      1 FAT 2 CLASSIC 3 THIN 4 OCTAVE
//                      5 FIFTH 6 HOLLOW 7 WIDE 8 SOLO
//   SWITCH_2  VIBRATO   the chip's stepped vibrato, 60 times a second
//   SWITCH_3  ECHO      repeats a whole number of frames apart, feedback from KNOB_5
//   SWITCH_4  SLIDE     portamento: the timer walks to the new note, frame by frame
//   FOOTSWITCH_1       hold: FILTER on your picking, the harder you hit the further it opens
//                      tap:  FILTER sweeping on its own, speed from KNOB_5
//                      each voice has its own filter mode and resonance (FILT table)
//   FOOTSWITCH_2       hold: HARMONY. On a chord, your own notes sounded at once; on one
//                            or two notes, a fifth over what you play
//                      tap:  ARP, walks up those notes instead, speed from KNOB_5
//   LED_1              solid while either footswitch is held, and a flash on every drum
//                      hit and every arp step otherwise
//   LED_2              always pulsing at the KNOB_5 rate, so you can see where it is set.
//                      Wide pulses while the filter is sweeping. Counts the voice number
//                      after a scroll, then goes back to the rate
//
// SIGNAL FLOW
//   in[0] -> [0 Clean-up] -> [1 Gate + pick detector] -> [2 Tracker feed] (FFT in loop())
//         -> [3 Loudness follower] -> [4 Note assignment, 60 Hz frame]
//   [5 Pulse 1] [5 Pulse 2] + [5 Harmony pair] -> the chip's pulse mixer
//   [6 Triangle sub] [7 Noise drums] [7c Delta channel] -> the chip's tri/noise/DMC mixer
//         -> [8 Echo] -> [9 The NES output filters] -> [9b SID filter] -> [10 Levels]
//   in[0] -> [11 Guitar lane] -> [12 Duck under the synth] -> [13 Mix]
//
// Guitar conditioning and pitch tracking from the Console Guitar Synth,
// based on original by John Summers
// https://www.youtube.com/@johnsummers7121
// =============================================================================
#include "DaisyDuino.h"
#include <math.h>

// =============================================================================
// TerrariumDuino.h (the EARTHLING repo's Terrarium helper), pasted in: one file
// =============================================================================
// TerrariumDuino.h - PedalPCB Terrarium controls for DaisyDuino (Arduino IDE).
// Copy this file into your sketch folder, next to YourEffect.ino.
//
// Pins (Daisy Seed), from PedalPCB's terrarium.h and its Petal pin tables:
//   KNOB_1..6     A1  A2  A3  A4  A5  A6   (D16-D21, header pins 23-28)
//   SWITCH_1..4   D10 D9  D8  D7          (header pins 11, 10, 9, 8)  ON = closed to ground
//   FOOTSWITCH_1  D25 (header pin 32)     FOOTSWITCH_2  D26 (pin 33)  momentary, to ground
//   LED_1         D22 (pin 29, DAC 2)     LED_2         D23 (pin 30, DAC 1)
//   Audio: mono. Input jack -> in[0] (pin 16), out[0] (pin 18) -> output jack.
//
// Use:
//   setup():  hw = DAISY.init(DAISY_SEED, AUDIO_SR_48K); terrarium.Init(); ... DAISY.begin(cb);
//   loop():   terrarium.Poll();           // reads knobs, drives LEDs (slow work lives here)
//   callback: terrarium.Process();        // once per block: debounces switches, smooths knobs
//             out[0][i] = terrarium.Output(dry, wet);   // once per sample: FS1 bypass crossfade

enum TerrariumControl {
  KNOB_1 = 0, KNOB_2, KNOB_3, KNOB_4, KNOB_5, KNOB_6,
  SWITCH_1 = 0, SWITCH_2, SWITCH_3, SWITCH_4,
  FOOTSWITCH_1 = 0, FOOTSWITCH_2,
  LED_1 = 0, LED_2
};

class Terrarium {
public:
  static constexpr uint8_t kKnobPin[6] = {A1, A2, A3, A4, A5, A6};
  static constexpr uint8_t kSwitchPin[4] = {D10, D9, D8, D7};
  static constexpr uint8_t kFootswitchPin[2] = {D25, D26};
  static constexpr uint8_t kLedPin[2] = {D22, D23};

  // Call in setup(), after DAISY.init() and before DAISY.begin().
  void Init() {
    const float sr = DAISY.get_samplerate();
    const float block_rate = sr / (float)DAISY.AudioBlockSize();
    for (int i = 0; i < 4; i++) switch_[i].Init(block_rate, true, kSwitchPin[i], INPUT_PULLUP);
    for (int i = 0; i < 2; i++) foot_[i].Init(block_rate, true, kFootswitchPin[i], INPUT_PULLUP);
    for (int i = 0; i < 2; i++) { pinMode(kLedPin[i], OUTPUT); digitalWrite(kLedPin[i], LOW); }
    for (int i = 0; i < 6; i++) raw_[i] = smooth_[i] = analogRead(kKnobPin[i]) / 1023.0f;
    xfade_step_ = 1.0f / (0.010f * sr);   // 10 ms bypass crossfade
  }

  // Call every pass of loop(). ADC reads and LED writes stay out of the audio callback.
  void Poll() {
    for (int i = 0; i < 6; i++) raw_[i] = analogRead(kKnobPin[i]) / 1023.0f;
    digitalWrite(kLedPin[LED_1], (effect_on_ || led_[LED_1]) ? HIGH : LOW);
    digitalWrite(kLedPin[LED_2], led_[LED_2] ? HIGH : LOW);
  }

  // Call once at the top of the audio callback.
  void Process() {
    for (int i = 0; i < 4; i++) switch_[i].Debounce();
    for (int i = 0; i < 2; i++) foot_[i].Debounce();
    for (int i = 0; i < 6; i++) smooth_[i] += 0.1f * (raw_[i] - smooth_[i]);  // ~10 ms
    if (use_bypass_ && foot_[FOOTSWITCH_1].RisingEdge()) effect_on_ = !effect_on_;
  }

  // Once per sample: crossfades dry <-> wet when FOOTSWITCH_1 toggles the effect.
  float Output(float dry, float wet) {
    const float target = effect_on_ ? 1.0f : 0.0f;
    if (mix_ < target) mix_ = fminf(target, mix_ + xfade_step_);
    else if (mix_ > target) mix_ = fmaxf(target, mix_ - xfade_step_);
    return dry + mix_ * (wet - dry);
  }

  float Knob(int k) const { return smooth_[k]; }                 // 0.0 .. 1.0, smoothed
  bool Switch(int s) { return switch_[s].Pressed(); }            // toggle ON?
  bool FootswitchPressed(int f) { return foot_[f].Pressed(); }    // held down now
  bool FootswitchTapped(int f) { return foot_[f].RisingEdge(); }  // pressed this block
  bool EffectOn() const { return effect_on_; }
  void SetEffectOn(bool on) { effect_on_ = on; }
  void SetLed(int l, bool on) { led_[l] = on; }                   // LED_1 also lights when effect is on
  void UseFootswitch1ForBypass(bool use) { use_bypass_ = use; }   // false: FS1 is yours

private:
  daisy::Switch switch_[4], foot_[2];
  volatile float raw_[6] = {0};
  float smooth_[6] = {0};
  volatile bool led_[2] = {false, false};
  volatile bool effect_on_ = true;
  bool use_bypass_ = true;
  float mix_ = 1.0f, xfade_step_ = 0.002f;
};

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- Knobs -------------------------------------------------------------------
#define KNOB_FULL_SCALE   1.0f    // raw reading (0..1) your pots reach at full CW.
                                  // 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// --- The chip ------------------------------------------------------------------
#define NES_CPU      1789773.0f   // Hz, the NTSC 2A03's clock. 1662607 for PAL
#define NES_FRAME_HZ      60.0f   // Hz, the frame the engine moves on: vibrato, slide, envelopes.
                                  //   50 for PAL. Safe 30..240
#define NES_LEVELS          15    // volume steps per channel, as the chip has. Safe 3..15
#define NES_FILTER_HP1     35.0f  // Hz, the console had this at 90. Lower keeps the sub channel. Safe 20..200
#define NES_FILTER_HP2    120.0f  // Hz, the console had this at 440, which is the thin TV-speaker sound.
                                  //   120 keeps the bass. Put it back to 440 for the real thing. Safe 50..600
#define NES_FILTER_LP   14000.0f  // Hz, its low pass. Safe 4000..18000

// --- 5 The lead pair (SWITCH_1 steps through them) -------------------------------
#define START_PAIR           0    // 0 FAT 1 CLASSIC 2 THIN 3 OCTAVE 4 FIFTH 5 HOLLOW 6 WIDE 7 SOLO
#define NUM_PAIRS            8

// --- 5b The harmony and the arp (FOOTSWITCH_2) ------------------------------------
// The real 2A03 has two pulse channels, which is why chip music arpeggiates a chord
// instead of holding it. Holding it needs a second pair, so there is one here that
// mirrors whichever pair SWITCH_1 is on. All four go through the chip's own pulse
// mixer, which saturates, so the harmony fills out rather than getting louder.
#define FS2_HOLD_MS       250.0f  // ms. Held longer than this is the harmony, let go sooner
                                  //   than this is a tap that turns the arp on or off. Safe 120..600
#define HARMONY_LEVEL       0.85f // the mirrored pair against the lead pair. Safe 0..1.5
#define HARMONY_SEMIS       7.0f  // semitones the harmony sits above the note you are playing,
                                  //   used when you are on one or two notes. Hold three or more
                                  //   and the harmony sounds your own notes instead, so this is
                                  //   left out of it. 7 = a fifth (safe in any key), 4 = a major
                                  //   third (brighter, clashes in minor), -5 = a fourth below,
                                  //   so the melody stays on top. Safe -12..12
#define ARP_FRAMES_MAX       8    // frames between arp notes at KNOB_5 fully CCW. Safe 2..20
#define ARP_FRAMES_MIN       1    // frames at full CW. 1 = a note every frame, as the chip
                                  //   does it. Safe 1..ARP_FRAMES_MAX
#define ARP_RESET_ON_PICK    1    // 1 = every new pick starts the arp at the lowest note

// --- 6 The sub (KNOB_3): the stepped triangle -------------------------------------
#define SUB_OCTAVES          1    // octaves below the lowest note you play. Safe 0..3
#define SUB_LEVEL            1.0f // how loud at full KNOB_3, against one lead. Safe 0..2
#define SUB_OVERSAMPLE       4    // the staircase is run this many times per sample, then
                                  //   filtered, so its 32 steps do not fold back. Safe 1..8

// --- 7 The drums (KNOB_4): the noise channel ---------------------------------------
#define DRUM_SPLIT_HZ     300.0f  // Hz. A pick with more energy under this gets the bass drum,
                                  //   more over it gets the snare. Safe 150..1200
#define DRUM_SPLIT_BIAS     0.75f // the low/high balance that counts as low. Measured on a guitar:
                                  //   the bottom three strings read 0.9..1.4 and the top three
                                  //   0.2..0.65, so 0.75 splits them. Lower = more snares,
                                  //   higher = more bass drums. Safe 0.3..2
#define DRUM_DECIDE_MS      5.0f  // ms the pick is listened to before the drum is chosen. The
                                  //   drum lands this late, so keep it short. Safe 2..15
#define DRUM_TRIG_HP_HZ  2000.0f  // Hz. Hits are looked for above this, because a pick is
                                  //   bright and a ringing string is not. Safe 800..4000
#define DRUM_SENS           0.55f // how sharply the level has to rise to count as a hit, as a
                                  //   fraction over where it was DRUM_SLOPE_MS ago. A pick on a
                                  //   string that is already ringing still rises about 1.2, while
                                  //   the ring itself only wanders about 0.07, so there is a lot
                                  //   of room between them. Lower = more hits, too low =
                                  //   machine-guns on a chord. Safe 0.1..1.5
#define DRUM_SLOPE_MS      10.0f  // ms the rise is measured over. Shorter hears a sharper pick
                                  //   and ignores a swell. Safe 3..25
#define DRUM_FLOOR          0.008f// level a hit has to clear at all. Safe 0.002..0.05
#define KICK_NOISE_PERIOD   14    // 0..15, the chip's noise rate table. Higher = lower pitched. Safe 10..15
#define KICK_DECAY_MS     110.0f  // ms. Safe 30..300
#define KICK_THUMP_HZ      62.0f  // Hz, the pitched thump under it (0 = none). Safe 0..120
#define KICK_THUMP_MS      70.0f  // ms. Safe 20..200
#define KICK_THUMP_LEVEL    0.5f  // 0..1 against the noise. Safe 0..1.5
#define SNARE_NOISE_PERIOD   8    // 0..15. Safe 4..11
#define SNARE_DECAY_MS    150.0f  // ms. Safe 40..400
#define SNARE_TONE_PERIOD    4    // 0..15, a short bright tick on the front of it. Safe 0..8
#define KICK_NOISE_SHORT     0    // 1 = the chip's 93 step noise, metallic and pitched,
                                  //   instead of its 32767 step hiss
#define SNARE_NOISE_SHORT    0    // the same, for the snare's body
#define SNARE_TONE_SHORT     1    // the same for its tick. Short here gives the metallic edge
                                  //   that NES snares had
#define SNARE_TONE_MS      18.0f  // ms. Safe 0..60
// --- 7c The delta channel (DPCM), where NES drums actually came from -----------------
// The 2A03's fifth channel plays one bit per step: each bit nudges a 7 bit counter up or
// down by 2, and that slew limit is the whole character - it cannot move faster than the
// playback rate allows, which is why NES kicks are soft and its snares are grainy. The
// samples here are encoded at boot from the shapes below, so no game data is involved.
#define DMC_ON               1    // 1 = the drums come from the delta channel. 0 = back to
                                  //   the noise channel, for an A/B
#define DMC_RATE_KICK        4    // 0..15 of the chip's rate table. Lower is slower and
                                  //   grainier; 0 is 4181 Hz, 4 is 6258 Hz. Safe 0..8
#define DMC_RATE_SNARE       5    // the same for the snare. 5 is 7046 Hz. Safe 2..12
#define DMC_KICK_HZ        72.0f  // Hz the kick's body is encoded at. Safe 35..90
#define DMC_KICK_MS       130.0f  // ms of it. Safe 40..300
#define DMC_KICK_BEND       0.28f // how far the body drops in pitch over the hit, as a
                                  //   fraction. 0 = none. Safe 0..0.6
#define DMC_KICK_AMP        0.42f // 0..1. The counter can only move 2 per bit, so a loud low
                                  //   note outruns it and comes out an octave or two down,
                                  //   grainy. That is the real chip's behaviour; this is how
                                  //   far you push it. Safe 0.1..1
#define DMC_SNARE_AMP       0.85f // the same for the snare, which is mostly noise and so is
                                  //   far easier for the counter to follow. Safe 0.2..1
#define DMC_SNARE_MS      170.0f  // ms of snare. Safe 60..400
#define DMC_SNARE_TONE_HZ 190.0f  // Hz of pitch under its noise. Safe 100..400
#define DMC_SNARE_NOISE     0.72f // 0..1, noise against that tone. Safe 0..1
#define DMC_LEVEL           1.80f // the delta channel against one lead. Safe 0..2

#define DRUM_LEVEL          0.8f  // how loud at full KNOB_4, against one lead. Safe 0..2
#define DRUM_HOLDOFF_MS    60.0f  // ms before another hit can fire. Safe 20..200

// --- The vibrato (SWITCH_2), stepped on the frame ------------------------------------
#define VIB_RATE_MIN_HZ     3.0f  // Hz at KNOB_5 fully CCW. Safe 0.5..8
#define VIB_RATE_MAX_HZ    12.0f  // Hz at full CW. Safe 6..25
#define VIB_DEPTH_STEPS     7.0f  // chip timer steps each way. Bigger at low notes, as on the chip. Safe 1..24
#define VIB_DELAY_MS       90.0f  // ms after the pick before it starts, as a player would. Safe 0..500

// --- 8 The echo (SWITCH_3) ----------------------------------------------------------
#define ECHO_FRAMES_MAX     14    // frames of delay at KNOB_5 fully CCW (each is 1/60 s). Safe 2..30
#define ECHO_FRAMES_MIN      3    // frames at full CW. Safe 1..ECHO_FRAMES_MAX
#define ECHO_FB_MIN         0.30f // feedback at KNOB_5 fully CCW. Safe 0..0.8
#define ECHO_FB_MAX         0.62f // at full CW. Keep under 0.8
#define ECHO_BITS            4    // the repeats are re-quantised to this many bits. Safe 2..8
#define ECHO_BUF          16384   // samples of delay line (341 ms at 48 kHz). Leave as is
#define ECHO_FADE_MS       12.0f  // ms the repeats fade in and out when you flip the switch. Safe 5..100

// --- 9b The SID filter (FOOTSWITCH_1) ------------------------------------------------
// The MOS 6581 had one filter for all its voices, two poles (12 dB per octave), with the
// low, band and high outputs on separate switches you could set in any combination. Its
// cutoff register was 11 bits and its resonance 4, and past about three quarters it would
// ring and then howl. All of that is here. It sits idle until FOOTSWITCH_1 is used, so
// nothing changes until you ask for it.
#define SID_CUT_MIN_HZ    180.0f  // Hz the cutoff register reaches at 0. The 6581 did not
                                  //   really open below here. Safe 60..500
#define SID_CUT_MAX_HZ   9000.0f  // ...nor above here. Safe 3000..14000
#define SID_CUT_BITS       11     // the chip's cutoff register: 11 bits, 2048 steps. Lower
                                  //   this for an audible stepping as it sweeps. Safe 4..12
#define SID_RES_BITS        4     // its resonance register: 4 bits, 16 steps. Safe 2..6
#define SID_RES_MAX         0.86f // the most resonance allowed, since the chip would howl
                                  //   past about here. Keep it under 0.92. Safe 0.2..0.92
#define SID_ENV_OCT         3.0f  // octaves your picking opens the filter while FS1 is held.
                                  //   Safe 0..5
#define SID_ENV_FULL        0.35f // the playing level that counts as fully open. Lower it if
                                  //   the sweep does not reach the top. Safe 0.1..1
#define SID_ENV_ATT_MS     12.0f  // ms the sweep takes to follow a pick. Safe 2..60
#define SID_ENV_REL_MS    260.0f  // ms it falls back. Safe 60..1200
#define SID_LFO_OCT         2.0f  // octaves the sweep covers once FS1 is tapped. Safe 0..4
#define SID_LFO_MIN_HZ      0.4f  // sweep speed at KNOB_5 fully CCW. Safe 0.05..3
#define SID_LFO_MAX_HZ      7.0f  // and at full CW. Safe 2..20
#define SID_LFO_FRAME       1     // 1 = the sweep steps on the 60 Hz frame, as the chip's
                                  //   own software sweeps did. 0 = smooth
#define SID_FADE_MS        12.0f  // ms the filter fades in and out of circuit. Safe 3..60
#define FS1_HOLD_MS       250.0f  // ms. Held longer than this is the envelope, let go sooner
                                  //   is a tap that turns the sweep on or off. Safe 120..600
#define FILTER_ON_GUITAR    0     // 0 = the filter sits on the chip's voices only, where the
                                  //   SID had it, and the guitar lane stays dry underneath.
                                  //   1 = the guitar lane goes through it too, which turns
                                  //   the whole pedal into a wah

// --- The slide (SWITCH_4): portamento in chip timer steps -----------------------------
#define SLIDE_STEPS_FRAME   18.0f // timer steps per frame. Lower = slower slide. Safe 2..120
#define SLIDE_MAX_OCT        2.0f // octaves. A jump wider than this snaps instead of sliding. Safe 0.5..4
#define SLIDE_FROM_MS      400.0f // ms a finished note is still slid from. Play inside this and
                                  //   the notes glide into each other; leave a longer gap and
                                  //   the next note starts clean. Safe 50..2000

// --- 4 / 10 The envelope (KNOB_1) and levels --------------------------------------------
#define CH_DECAY_MIN_MS   90.0f  // ms to fall to the sustain step, KNOB_1 fully CCW. Safe 20..400
#define CH_DECAY_MAX_MS 1600.0f  // ms at full CW. Safe 300..5000
#define CH_SUS_MIN          0.0f // 0..1 the step a held note settles to, CCW. Safe 0..0.4
#define CH_SUS_MAX          0.9f // at full CW. Safe 0.4..1
#define CH_REL_MS          70.0f  // ms the channel fades when its note goes. Safe 20..400
#define VOICE_ATT_MS        2.0f  // ms a channel fades in. Safe 0.5..20
#define SYNTH_TRIM          2.60f // overall synth level. Safe 0.3..2
#define LEAD_LEVEL          1.0f  // the two pulse channels at full KNOB_6. Safe 0.3..1.5

// --- 1 Gate -------------------------------------------------------------------
#define GATE_ATT_MS      1.0f     // follower attack
#define GATE_REL_MS    120.0f     // follower release
#define GATE_OPEN_THR    0.020f   // level that opens the gate
#define GATE_CLOSE_THR   0.010f   // level that closes it (hysteresis)
#define GATE_MIN_ON_MS  40.0f
#define GATE_GAIN_ATT_MS  5.0f
#define GATE_GAIN_REL_MS 60.0f

// --- 3 Loudness follower --------------------------------------------------------
#define ENV_ATT_MS        1.5f    // follower attack
#define ENV_REL_MS      320.0f    // follower release
#define ENV_REF_REL_MS 1500.0f    // reference (playing-level) release
#define ENV_REF_MIN       0.02f   // quietest reference - stops noise blooming
#define ENV_FLOOR         0.002f  // below this the voice is silent

// --- 1 Pick detector (how hard, and when) ----------------------------------------
#define TOUCH_LO            0.04f   // picking level read as softest
#define TOUCH_HI            0.50f   // ...and as hardest
#define TOUCH_FLOOR         0.06f   // depth left for the softest note at A3 full
#define TOUCH_CAPTURE_MS   20.0f    // how long a new note keeps reading the pick
#define TOUCH_HOLD_MS     150.0f    // peak hold on the pick level
#define PICK_RATIO          1.7f    // jump in level that counts as a new pick
#define PICK_FLOOR          0.01f
#define PICK_HOLDOFF_MS    80.0f

// --- 11 Guitar lane (KNOB_2) ------------------------------------------------------
#define GTR_RMS_MS         18.0f    // leveller detector time
#define GTR_THRESH          0.035f  // leveller threshold
#define GTR_RATIO_STAGES    3       // 1 = 2:1, 2 = 4:1, 3 = 8:1
#define GTR_GAIN_ATT_MS    20.0f    // leveller attack
#define GTR_GAIN_REL_MS   220.0f    // leveller release
#define GTR_MAKEUP         10.0f    // post-leveller gain
#define GTR_EXP_THRESH      0.002f  // expander threshold
#define GTR_EXP_RANGE       3.0f    // expander range
#define GTR_PEAK_THRESH     0.70f   // brick wall after makeup
#define GTR_PEAK_ATT_MS     0.1f    // limiter attack
#define GTR_PEAK_REL_MS    80.0f
#define GTR_PRESENCE_ON     1       // high shelf on/off
#define GTR_PRESENCE        0.25f   // shelf amount
#define GTR_PRESENCE_HZ  2200.0f

#define GTR_DRIVE           0.62f   // 0..1 -> roughly 1x to 30x into the stages
#define GTR_BITE            0.45f   // stage asymmetry, 0 = symmetric
#define GTR_STAGE_LOWCUT  180.0f    // between the stages
#define GTR_STAGE_LP     3800.0f    // between the stages
#define GTR_MID_HZ       2000.0f    // lead peak
#define GTR_MID_GAIN        1.6f    // mid peak amount
#define GTR_CAB_HZ       4600.0f    // speaker roll-off, 2 pole
#define GTR_LOWCUT_HZ     110.0f    // after the cab
#define GTR_OVERSAMPLE      2       // oversampling factor for the clipping
#define GTR_OS_LP_HZ     9000.0f    // decimation filter
#define GTR_HARM            0.0f    // harmonics shaper, was the A1 knob; 0 = off

#define HARM_ORDERS         7
#define HARM_IN_GAIN        1.5f
#define HARM_MIX            0.55f
#define HARM_SAT_MAX        3.5f
#define HARM_SPREAD         3.0f
#define HARM_SRC_HZ      2200.0f

// --- The lights ----------------------------------------------------------------------
#define LED_RATE_DIV        4.0f    // LED_2 pulses at the KNOB_5 rate divided by this, so it
                                    //   is slow enough to read. 1 = the rate itself, which
                                    //   just flickers. Safe 1..16
#define LED_RATE_BLIP       0.10f   // how much of each pulse it is lit, normally. Safe 0.02..0.5
#define LED_RATE_WIDE       0.45f   // ...and while the filter is sweeping, so you can see that
                                    //   it is on. Safe 0.2..0.9
#define LED_EVENT_MS       40u      // ms LED_1 flashes for a drum hit or an arp step. Safe 10..150
#define LED_COUNT_MS      160u      // ms per half of each blink when LED_2 counts out the
                                    //   voice number after a scroll. Safe 80..400

#define DUTY_MACRO_ON       1       // 1 = each voice can step its duty cycle frame by frame,
                                    //   from the DUTY table next to PAIRS. A tracker
                                    //   instrument does this, and the stepping is most of
                                    //   what makes an NES lead sound like one. 0 = every
                                    //   voice holds the duty in its PAIRS row

#define LANE_FOLLOWS_PAIR   1       // 1 = the guitar lane is voiced per lead pair, from the
                                    //   LANE table next to PAIRS below. 0 = one fixed lane
                                    //   voice for everything, exactly the GTR_ values above
#define LANE_MORPH_MS      70.0f    // ms the lane slides to its new voice when you scroll
                                    //   SWITCH_1, so it glides instead of jumping. Safe 10..400

// --- 12 Duck: the lane steps back while the synth speaks ----------------------------
#define DUCK_ON             1
#define DUCK_AMOUNT         2.2f    // 0 = off; higher ducks the lane harder
#define DUCK_ATT_MS         5.0f
#define DUCK_REL_MS       150.0f

// --- 2 Tracker -----------------------------------------------------------------------
#define POLY_VOICES        6
#define POLY_DEC           4        // 48 kHz -> 12 kHz
#define POLY_SR        12000.0f
#define POLY_LOG2N        11        // 2048 points: 171 ms window, 5.9 Hz bins
#define POLY_N           (1 << POLY_LOG2N)
#define POLY_HOP         100        // a new analysis every 8.3 ms
#define POLY_MIN_WIN     480        // samples of note needed before the first look (40 ms)
#define POLY_FMIN         60.5f     // lowest note: B1 (61.7 Hz) tracks, so drop D and 7-string tunings work;
                                    // mains hum at 60 Hz stays out
#define POLY_FMAX       1350.0f     // highest note
#define POLY_TOP_HZ     3500.0f     // highest partial looked at
#define POLY_LP_HZ      3000.0f     // band limit ahead of the decimator
#define POLY_HP_HZ        70.0f     // hum rejection
#define POLY_PEAKS        48
#define POLY_HARMS         8        // partials summed per candidate
#define POLY_PEAK_REL      0.03f    // ignore peaks under this share of the loudest
#define POLY_PEAK_ABS      0.0015f  // ...and under this level outright
#define POLY_NOTE_REL      0.20f    // a note needs this share of the strongest note
#define POLY_KEEP_REL      0.10f    // ...but a sounding voice holds on down to this
#define POLY_HARM_TOL      0.025f   // how far a partial may sit from h * f0
#define POLY_MATCH         1.045f   // a voice follows its note this far per frame
#define POLY_CONFIRM       2        // frames a new note must last before it sounds
#define POLY_RELEASE       4        // frames a voice outlives its note
#define POLY_WEIGHT_MIN    0.5f     // quietest a weak note's voice is set
#define POLY_SETTLE      1024       // samples (85 ms) after a pick before a sounding voice's pitch is updated:
                                    // a short window reads the pitch coarsely, and the voice would wobble

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
Terrarium terrarium;
float sample_rate;

inline float fastTanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

// Exponential knob map
inline float RateMap(float t, float lo, float hi) { return lo * powf(hi / lo, t); }

// 0 Clean-up / 9 the console's output filters
struct OnePole {
    float a, b, y;
    void init() { a = 0.0f; b = 1.0f; y = 0.0f; }
    void set(float fc, float fs) { a = expf(-2.0f * PI_F * fc / fs); b = 1.0f - a; }
    float processLP(float x) { y = b * x + a * y; return y; }
    float processHP(float x) { y = b * x + a * y; return x - y; }
};
OnePole nes_hp1, nes_hp2, nes_lp, sub_lp;

struct SimpleDcBlock {
    float x1, y1, r;
    void Init(float sr, float fc = 15.0f) { x1 = y1 = 0.0f; r = expf(-2.0f * PI_F * fc / sr); }
    float Process(float x) { float y = x - x1 + r * y1; x1 = x; y1 = y; return y; }
};

// 1 Gate
struct GateDetector {
    float env, gain;
    bool  gate;
    int   on_counter, min_on_samples;
    float a_att, a_rel, g_att, g_rel;

    void Init(float sr) {
        env = gain = 0.0f; gate = false; on_counter = 0;
        min_on_samples = (int)(GATE_MIN_ON_MS * 0.001f * sr);
        a_att = 1.0f - expf(-1.0f / (GATE_ATT_MS      * 0.001f * sr));
        a_rel = 1.0f - expf(-1.0f / (GATE_REL_MS      * 0.001f * sr));
        g_att = 1.0f - expf(-1.0f / (GATE_GAIN_ATT_MS * 0.001f * sr));
        g_rel = 1.0f - expf(-1.0f / (GATE_GAIN_REL_MS * 0.001f * sr));
    }

    bool Process(float x) {
        float a = fabsf(x);
        env += (a > env ? a_att : a_rel) * (a - env);

        if (gate) {
            if (on_counter < min_on_samples) on_counter++;
            else if (env < GATE_CLOSE_THR)   gate = false;
        } else if (env > GATE_OPEN_THR) {
            gate = true;
            on_counter = 0;
        }

        gain += (gate ? g_att : g_rel) * ((gate ? 1.0f : 0.0f) - gain);
        return gate;
    }
};

// 1 Pick detector
struct Touch {
    float fast, slow, hold;
    float a_fatt, a_frel, a_slow, a_hold, inv_span;
    int   holdoff, holdoff_len;

    void Init(float sr) {
        fast = slow = hold = 0.0f; holdoff = 0;
        a_fatt = 1.0f - expf(-1.0f / (0.5f  * 0.001f * sr));
        a_frel = 1.0f - expf(-1.0f / (20.0f * 0.001f * sr));
        a_slow = 1.0f - expf(-1.0f / (40.0f * 0.001f * sr));
        a_hold = 1.0f - expf(-1.0f / (TOUCH_HOLD_MS * 0.001f * sr));
        holdoff_len = (int)(PICK_HOLDOFF_MS * 0.001f * sr);
        inv_span = 1.0f / logf(TOUCH_HI / TOUCH_LO);
    }

    // True on the sample a new pick is seen.
    inline bool Process(float x) {
        float a = fabsf(x);
        fast += (a > fast ? a_fatt : a_frel) * (a - fast);
        slow += a_slow * (fast - slow);
        hold  = (fast > hold) ? fast : hold + a_hold * (fast - hold);
        if (holdoff > 0) { holdoff--; return false; }
        if (fast > PICK_RATIO * slow + PICK_FLOOR) { holdoff = holdoff_len; return true; }
        return false;
    }

    // 0..1, logarithmic between TOUCH_LO and TOUCH_HI. Block rate.
    float Velocity() const {
        if (hold <= TOUCH_LO) return 0.0f;
        float v = logf(hold / TOUCH_LO) * inv_span;
        return (v > 1.0f) ? 1.0f : v;
    }
};

// 3 Loudness follower
struct SynthDynamics {
    float env, ref, level;
    float a_att, a_rel, a_ref;

    void Init(float sr) {
        env = ref = level = 0.0f;
        a_att = 1.0f - expf(-1.0f / (ENV_ATT_MS     * 0.001f * sr));
        a_rel = 1.0f - expf(-1.0f / (ENV_REL_MS     * 0.001f * sr));
        a_ref = 1.0f - expf(-1.0f / (ENV_REF_REL_MS * 0.001f * sr));
    }

    inline void Process(float x) {
        float a = fabsf(x);
        env += (a > env ? a_att : a_rel) * (a - env);
        ref = (env > ref) ? env : ref + a_ref * (env - ref);
        float r = (ref < ENV_REF_MIN) ? ENV_REF_MIN : ref;
        float n = env / r;
        if (n > 1.0f) n = 1.0f;
        level = (n < ENV_FLOOR) ? 0.0f : n;
    }
};

// 11 Guitar lane
struct HiFiGuitar {

    float rms2, gain_lvl, peak, gain_pk, shelf;
    float a_rms, a_gatt, a_grel, a_att, a_rel, a_shelf;
    // lead voicing
    Svf   mid, cab;
    float hp1_x, hp1_y, hp2_x, hp2_y, lp_z;
    float a_hp1, a_hp2, a_slp, drive_g;
    float bite_g, mid_g, trim_g, sr_, osr_;   // the voicing, set per block by SetVoice()
    float os_prev, os_d1, os_d2, os_d3, a_oslp;
    float harm, harm_w[HARM_ORDERS + 1], harm_sat, harm_norm;
    float hsrc1, hsrc2, a_hsrc;

    void Init(float sr) {
        rms2 = 0.0f; gain_lvl = 1.0f; peak = 0.0f; gain_pk = 1.0f; shelf = 0.0f;
        a_rms   = 1.0f - expf(-1.0f / (GTR_RMS_MS        * 0.001f * sr));
        a_gatt  = 1.0f - expf(-1.0f / (GTR_GAIN_ATT_MS    * 0.001f * sr));
        a_grel  = 1.0f - expf(-1.0f / (GTR_GAIN_REL_MS    * 0.001f * sr));
        a_att   = 1.0f - expf(-1.0f / (GTR_PEAK_ATT_MS   * 0.001f * sr));
        a_rel   = 1.0f - expf(-1.0f / (GTR_PEAK_REL_MS   * 0.001f * sr));
        a_shelf = expf(-2.0f * PI_F * GTR_PRESENCE_HZ / sr);

        hp1_x = hp1_y = hp2_x = hp2_y = lp_z = 0.0f;
        os_prev = os_d1 = os_d2 = os_d3 = 0.0f;
        harm = 0.0f; harm_sat = 1.0f; harm_norm = 1.0f; hsrc1 = hsrc2 = 0.0f;
        a_hsrc = expf(-2.0f * PI_F * HARM_SRC_HZ / sr);
        for (int k = 0; k <= HARM_ORDERS; k++) harm_w[k] = 0.0f;
        SetHarm(GTR_HARM);
        a_hp2 = expf(-2.0f * PI_F * GTR_LOWCUT_HZ    / sr);
#if GTR_OVERSAMPLE
        a_oslp = expf(-2.0f * PI_F * GTR_OS_LP_HZ / (sr * (float)GTR_OVERSAMPLE));
#else
        a_oslp = 0.0f;
#endif
        sr_  = sr;
        osr_ = GTR_OVERSAMPLE ? sr * (float)GTR_OVERSAMPLE : sr;
        mid.Init(sr); mid.SetDrive(1.0f); mid.SetRes(0.45f);
        cab.Init(sr); cab.SetDrive(1.0f); cab.SetRes(0.10f);
        SetVoice(GTR_DRIVE, GTR_BITE, GTR_STAGE_LOWCUT, GTR_MID_HZ, GTR_MID_GAIN, GTR_CAB_HZ, 1.0f);
    }

    // The lead voicing. Called once a block so it can follow SWITCH_1, which is why none of
    // these are baked in: everything here is cheap enough to redo at block rate.
    void SetVoice(float drive, float bite, float lowcut, float mid_hz, float midg,
                  float cab_hz, float trim) {
        drive_g = 1.0f + drive * 29.0f;
        bite_g  = bite;
        mid_g   = midg;
        trim_g  = trim;
        a_hp1   = expf(-2.0f * PI_F * lowcut       / osr_);
        a_slp   = expf(-2.0f * PI_F * GTR_STAGE_LP / osr_);
        mid.SetFreq(mid_hz);
        cab.SetFreq(cab_hz);
    }

    static inline float Stage(float x, float bias) {
        float v = x + bias;
        if (v >  1.0f) v =  1.0f;
        else if (v < -1.0f) v = -1.0f;
        return v - (v * v * v) * 0.33333333f;
    }

    // Chebyshev shaper, fixed at GTR_HARM now that A1 is the FM depth knob.
    void SetHarm(float t) {
        harm = t;
        float sum = 0.0f;
        float a = (t < 0.5f) ? t * 2.0f : 1.0f;
        for (int k = 2; k <= HARM_ORDERS; k++) {
            float start = (float)(k - 2) / (float)(HARM_ORDERS - 1);
            float w = (a - start) * HARM_SPREAD;
            if (w < 0.0f) w = 0.0f;
            if (w > 1.0f) w = 1.0f;
            harm_w[k] = w / (float)(k - 1);
            sum += harm_w[k];
        }
        harm_norm = 1.0f / (1.0f + sum * HARM_MIX * 0.5f);
        harm_sat = (t > 0.5f) ? 1.0f + (t - 0.5f) * 2.0f * (HARM_SAT_MAX - 1.0f) : 1.0f;
    }

    inline float Shape(float x) {
        if (harm < 0.001f) return x;
        hsrc1 += (1.0f - a_hsrc) * (x     - hsrc1);
        hsrc2 += (1.0f - a_hsrc) * (hsrc1 - hsrc2);
        float src = hsrc2;
        float u = src * HARM_IN_GAIN;
        if (u >  1.0f) u =  1.0f;
        else if (u < -1.0f) u = -1.0f;
        float t0 = 1.0f, t1 = u, acc = 0.0f;
        for (int k = 2; k <= HARM_ORDERS; k++) {
            float t2 = 2.0f * u * t1 - t0;
            t0 = t1; t1 = t2;
            acc += harm_w[k] * t2;
        }
        float y = (x + acc * HARM_MIX) * harm_norm;
        if (harm_sat > 1.0f) y = Stage(y * harm_sat, 0.0f) * (1.0f / harm_sat + 0.55f);
        return y;
    }

    // Clipping stages and the filter between them.
    inline float Drive(float y) {
        y = Stage(y * drive_g * 0.35f, bite_g * drive_g * 0.02f);
        float h1 = a_hp1 * (hp1_y + y - hp1_x); hp1_x = y; hp1_y = h1;
        lp_z += (1.0f - a_slp) * (h1 - lp_z);
        return Stage(lp_z * drive_g * 0.5f, bite_g * drive_g * 0.05f);
    }

    float Process(float x) {

        float in = x;

        // --- leveller ---
        rms2 += a_rms * (in * in - rms2);
        float rms = sqrtf(rms2) + 1.0e-7f;

        float g = 1.0f;
        if (rms > GTR_THRESH) {
            float r = GTR_THRESH / rms;
            g = sqrtf(r);                                  // 2:1
#if GTR_RATIO_STAGES >= 2
            g *= sqrtf(sqrtf(r));                          // 4:1
#endif
#if GTR_RATIO_STAGES >= 3
            g *= sqrtf(sqrtf(sqrtf(r)));                   // 8:1
#endif
        }
        float e = (rms - GTR_EXP_THRESH) / (GTR_EXP_THRESH * GTR_EXP_RANGE);
        if (e < 0.0f) e = 0.0f;
        if (e > 1.0f) e = 1.0f;
        e = e * e * (3.0f - 2.0f * e);          // smoothstep

        gain_lvl += (g < gain_lvl ? a_gatt : a_grel) * (g - gain_lvl);

        float y = in * gain_lvl * GTR_MAKEUP * e;

#if GTR_OVERSAMPLE
        float step = 1.0f / (float)GTR_OVERSAMPLE;
        for (int h = 1; h <= GTR_OVERSAMPLE; h++) {
            float f  = (float)h * step;                          // linear interpolation
            float vi = os_prev + (y - os_prev) * f;
            float v  = Drive(vi);
            os_d1 += (1.0f - a_oslp) * (v     - os_d1);          // three poles of
            os_d2 += (1.0f - a_oslp) * (os_d1 - os_d2);          // decimation filter
            os_d3 += (1.0f - a_oslp) * (os_d2 - os_d3);
        }
        os_prev = y;
        y = os_d3;
#else
        y = Drive(y);
#endif
        // mid peak, then the cabinet
        mid.Process(y);
        y += mid.Band() * mid_g;
        cab.Process(y);
        y = cab.Low() * trim_g;
        float h2 = a_hp2 * (hp2_y + y - hp2_x); hp2_x = y; hp2_y = h2;
        y = Shape(h2 * 0.45f);

        // --- presence ---
#if GTR_PRESENCE_ON
        shelf += (1.0f - a_shelf) * (y - shelf);           // low pass
        y += (y - shelf) * GTR_PRESENCE;                   // + the highs again
#endif

        // --- peak limiter ---
        float a = fabsf(y);
        peak += (a > peak ? a_att : a_rel) * (a - peak);
        float gp = (peak > GTR_PEAK_THRESH) ? GTR_PEAK_THRESH / peak : 1.0f;
        gain_pk = (gp < gain_pk) ? gp : gain_pk + a_rel * (gp - gain_pk);

        y *= gain_pk;
        if      (y >  1.0f) y =  1.0f;   // the limiter has an attack time, so
        else if (y < -1.0f) y = -1.0f;   // fast transients can still poke through
        return y;
    }
};

// =============================================================================
// THE CHIP
// =============================================================================
// The 2A03 does not take a frequency, it takes an 11-bit timer value, so the
// pitches it can play are spaced further apart the higher you go. That is where
// a lot of its character lives, and the leads are held to it here.
inline int PulseTimer(float hz) {
    const int t = (int)(NES_CPU / (16.0f * (hz > 1.0f ? hz : 1.0f)) - 0.5f);
    return (t < 8) ? 8 : (t > 2047 ? 2047 : t);
}
inline float PulseHz(float t) { return NES_CPU / (16.0f * (t + 1.0f)); }
inline int TriTimer(float hz) {
    const int t = (int)(NES_CPU / (32.0f * (hz > 1.0f ? hz : 1.0f)) - 0.5f);
    return (t < 2) ? 2 : (t > 2047 ? 2047 : t);
}
inline float TriHz(float t) { return NES_CPU / (32.0f * (t + 1.0f)); }

// The chip's volume is four bits, so a fade is a staircase of 16 steps.
inline float Quant(float v, int levels) {
    const float n = (float)levels;
    const int s = (int)(v * n + 0.5f);
    return (float)(s < 0 ? 0 : (s > levels ? levels : s)) / n;
}

// polyBLEP: rounds each square edge off by a fraction of a sample, so a lead
// high up the neck does not fold back on itself.
inline float PolyBlep(float t, float dt) {
    if (t < dt)        { const float x = t / dt - 1.0f; return -x * x; }
    if (t > 1.0f - dt) { const float x = (t - 1.0f) / dt + 1.0f; return x * x; }
    return 0.0f;
}
inline float PolySaw(float ph, float dt) { return 2.0f * ph - 1.0f - PolyBlep(ph, dt); }

// Walks a chip timer towards the note it is heading for, by at most `step` whole timer
// values. A jump wider than SLIDE_MAX_OCT snaps, as does sliding being off.
inline float SlideTimer(float t, float target, float step, bool on) {
    if (!on || fabsf(target - t) > t * (powf(2.0f, SLIDE_MAX_OCT) - 1.0f)) return target;
    const float d = target - t;
    return t + ((d > step) ? step : (d < -step ? -step : d));
}

// 5 A pulse channel: four duty cycles, 0..NES_LEVELS out
const float NES_DUTY[4] = { 0.125f, 0.25f, 0.5f, 0.75f };
struct NesPulse {
    float ph, dt;
    float timer, timer_t;             // the chip timer value, and where a slide is heading
    float env, amp;                   // the 4-bit envelope, and the channel's fade
    int   stage;                      // 0 off, 1 sustain, 2 release
    float vib_age, idle;              // idle = seconds since this channel last had a note
    bool  on;

    void Init() { ph = dt = 0.0f; timer = timer_t = 254.0f; env = amp = 0.0f; stage = 0;
                  vib_age = 0.0f; idle = 1.0e3f; on = false; }
    void Strike() { ph = 0.0f; env = 1.0f; stage = 1; vib_age = 0.0f; }
    // 0..1, the band-limited square at this duty
    inline float Tick(float duty) {
        ph += dt; if (ph >= 1.0f) ph -= 1.0f;
        float p2 = ph - duty; if (p2 < 0.0f) p2 += 1.0f;
        const float sq = PolySaw(ph, dt) - PolySaw(p2, dt) - (2.0f * duty - 1.0f);
        return 0.5f + 0.5f * sq;
    }
};

// 6 The triangle: a 32 step staircase of 4-bit values, the one channel with no volume
const float NES_TRI[32] = { 15,14,13,12,11,10,9,8,7,6,5,4,3,2,1,0,
                             0, 1, 2, 3, 4, 5,6,7,8,9,10,11,12,13,14,15 };
struct NesTriangle {
    float ph, dt, timer, timer_t, amp, idle;
    bool  on;
    void Init() { ph = dt = 0.0f; timer = timer_t = 254.0f; amp = 0.0f; idle = 1.0e3f; on = false; }
    // 0..15, run SUB_OVERSAMPLE times a sample so the steps do not alias
    inline float Tick() {
        float acc = 0.0f;
        const float d = dt * (1.0f / (float)SUB_OVERSAMPLE);
        for (int i = 0; i < SUB_OVERSAMPLE; i++) {
            ph += d; if (ph >= 1.0f) ph -= 1.0f;
            acc += NES_TRI[(int)(ph * 32.0f) & 31];
        }
        return acc * (1.0f / (float)SUB_OVERSAMPLE);
    }
};

// 7 The noise channel: the chip's own 15-bit shift register and its rate table
const float NES_NOISE_PERIOD[16] = { 4,8,16,32,64,96,128,160,202,254,380,508,762,1016,2034,4068 };
struct NesNoise {
    uint16_t reg;
    float    acc, step;
    float    out;
    bool     short_mode;          // the chip's bit 7: 93 steps instead of 32767
    void Init() { reg = 1; acc = 0.0f; step = 0.0f; out = 0.0f; short_mode = false; }
    void SetPeriod(int idx, float sr) {
        const int i = (idx < 0) ? 0 : (idx > 15 ? 15 : idx);
        step = (NES_CPU / NES_NOISE_PERIOD[i]) / sr;     // shifts per output sample
    }
    inline float Tick() {
        acc += step;
        while (acc >= 1.0f) {
            acc -= 1.0f;
            // long mode taps bit 1 for 32767 steps of hiss; short mode taps bit 6 and
            // repeats after 93, which is the chip's metallic, pitched buzz
            const uint16_t tap = short_mode ? (uint16_t)(reg >> 6) : (uint16_t)(reg >> 1);
            const uint16_t fb  = (uint16_t)(((reg ^ tap) & 1u) << 14);
            reg = (uint16_t)((reg >> 1) | fb);
            out = (reg & 1u) ? 0.0f : 1.0f;              // the chip mutes on a set bit
        }
        return out;
    }
};

// 7 The drums: one hit at a time on the noise channel, as the chip has only the one
struct NesDrums {
    NesNoise noise, tone;
    float env, env_step, thump_env, thump_step, thump_ph, thump_dt;
    float tone_env, tone_step;
    int   holdoff, holdoff_len;
    bool  kick;
    void Init(float sr) {
        noise.Init(); tone.Init(); noise.SetPeriod(SNARE_NOISE_PERIOD, sr); tone.SetPeriod(SNARE_TONE_PERIOD, sr);
        tone.short_mode = SNARE_TONE_SHORT ? true : false;
        env = thump_env = tone_env = 0.0f; thump_ph = 0.0f;
        thump_dt = KICK_THUMP_HZ / sr;
        env_step = thump_step = tone_step = 0.0f;
        holdoff = 0; holdoff_len = (int)(DRUM_HOLDOFF_MS * 0.001f * sr);
        kick = false;
    }
    void Hit(bool is_kick, float level, float sr) {
        if (holdoff > 0) return;
        holdoff = holdoff_len;
        kick = is_kick;
        noise.SetPeriod(is_kick ? KICK_NOISE_PERIOD : SNARE_NOISE_PERIOD, sr);
        noise.short_mode = (is_kick ? KICK_NOISE_SHORT : SNARE_NOISE_SHORT) ? true : false;
        env = level;
        env_step = 1.0f / ((is_kick ? KICK_DECAY_MS : SNARE_DECAY_MS) * 0.001f * sr);
        if (is_kick) {
            thump_env = level * KICK_THUMP_LEVEL; thump_ph = 0.0f;
            thump_step = 1.0f / (KICK_THUMP_MS * 0.001f * sr);
            tone_env = 0.0f;
        } else {
            thump_env = 0.0f;
            tone_env = level * 0.6f;
            tone_step = (SNARE_TONE_MS > 0.0f) ? 1.0f / (SNARE_TONE_MS * 0.001f * sr) : 1.0f;
        }
    }
    // 0..15, ready for the chip's mixer
    inline float Tick() {
        if (holdoff > 0) holdoff--;
        float v = 0.0f;
        if (env > 0.0f) {
            env -= env_step; if (env < 0.0f) env = 0.0f;
            v += Quant(env, NES_LEVELS) * noise.Tick() * (float)NES_LEVELS;
        }
        if (tone_env > 0.0f) {
            tone_env -= tone_step; if (tone_env < 0.0f) tone_env = 0.0f;
            v += Quant(tone_env, NES_LEVELS) * tone.Tick() * (float)NES_LEVELS * 0.5f;
        }
        if (thump_env > 0.0f) {
            thump_env -= thump_step; if (thump_env < 0.0f) thump_env = 0.0f;
            thump_ph += thump_dt; if (thump_ph >= 1.0f) thump_ph -= 1.0f;
            v += Quant(thump_env, NES_LEVELS) * (thump_ph < 0.5f ? 1.0f : 0.0f) * (float)NES_LEVELS;
        }
        return v;
    }
};

// The filter each voice asks for. mode is the chip's three mode switches: bit 1 low pass,
// bit 2 band pass, bit 4 high pass, in any combination (1|4 = 5 is the notch everyone used).
// base is where the cutoff rests, 0..1 over SID_CUT_MIN_HZ..SID_CUT_MAX_HZ, and res is
// 0..1 of the resonance register.
struct SidVoice { uint8_t mode; float base, res; };
const SidVoice FILT[NUM_PAIRS] = {
    { 1, 0.80f, 0.35f },   // 1 FAT      low pass, nearly open, a gentle lid
    { 1, 0.62f, 0.55f },   // 2 CLASSIC  low pass with some ring to it
    { 5, 0.55f, 0.45f },   // 3 THIN     notch: low + high, scoops the middle out
    { 1, 0.70f, 0.70f },   // 4 OCTAVE   low pass, resonant
    { 2, 0.60f, 0.60f },   // 5 FIFTH    band pass, vocal and narrow
    { 4, 0.30f, 0.50f },   // 6 HOLLOW   high pass, takes the floor away
    { 3, 0.65f, 0.50f },   // 7 WIDE     low + band together
    { 1, 0.50f, 0.80f },   // 8 SOLO     low pass, the most resonant of them
};

// 9b The SID filter: two poles, with the low, band and high outputs mixed in whatever
// combination the voice asks for, as the chip's three mode switches allowed. Idle it is
// out of circuit, so the pedal sounds exactly as it did before FOOTSWITCH_1 is touched.
struct SidFilter {
    Svf   f;
    float env, a_att, a_rel;          // what your picking is doing
    float lfo_ph;
    float cut_sm, res_sm, base_sm, mix;   // the voice's settings glide, the sweep does not
    float gl, gb, gh;                 // how much low, band and high this voice wants
    float span_oct;

    void Init(float sr) {
        f.Init(sr); f.SetDrive(0.0f); f.SetRes(0.0f); f.SetFreq(SID_CUT_MAX_HZ);
        env = lfo_ph = 0.0f;
        cut_sm = 1.0f; res_sm = 0.0f; base_sm = FILT[START_PAIR].base; mix = 0.0f;
        gl = 1.0f; gb = gh = 0.0f;
        a_att    = 1.0f - expf(-1.0f / (SID_ENV_ATT_MS * 0.001f * sr));
        a_rel    = 1.0f - expf(-1.0f / (SID_ENV_REL_MS * 0.001f * sr));
        span_oct = log2f(SID_CUT_MAX_HZ / SID_CUT_MIN_HZ);
    }

    // Every sample: how hard the guitar is being played, for the envelope mode.
    inline void Follow(float x) {
        const float a = fabsf(x);
        env += (a > env ? a_att : a_rel) * (a - env);
    }

    // Once a block. base/res come from the voice's row, the rest from FOOTSWITCH_1.
    void Set(const SidVoice& V, bool env_on, bool lfo_on, float rate, float blk_s) {
        const bool on = env_on || lfo_on;
        float want = V.base;
        if (env_on) {
            float e = env * (1.0f / SID_ENV_FULL); if (e > 1.0f) e = 1.0f;
            want += (SID_ENV_OCT / span_oct) * e;
        }
        if (lfo_on) {
            const float hz = SID_LFO_MIN_HZ + (SID_LFO_MAX_HZ - SID_LFO_MIN_HZ) * rate;
            lfo_ph += hz * blk_s; if (lfo_ph >= 1.0f) lfo_ph -= 1.0f;
#if SID_LFO_FRAME
            const float ph = floorf(lfo_ph * NES_FRAME_HZ / hz) * (hz / NES_FRAME_HZ);
#else
            const float ph = lfo_ph;
#endif
            want += (SID_LFO_OCT / span_oct) * 0.5f * (1.0f + sinf(2.0f * PI_F * ph)) - 0.5f * (SID_LFO_OCT / span_oct);
        }
        if (want < 0.0f) want = 0.0f; else if (want > 1.0f) want = 1.0f;

        // the registers: 11 bits of cutoff and 4 of resonance, as the chip had
        const float qc = (float)((1 << SID_CUT_BITS) - 1);
        const float qr = (float)((1 << SID_RES_BITS) - 1);
        const float res_q = floorf(V.res * qr + 0.5f) / qr * SID_RES_MAX;

        // Only the voice's own settings are slid into place, so scrolling SWITCH_1 glides.
        // The picking and the sweep are not smoothed here, or a fast sweep would be
        // flattened and the envelope would lose its attack; the 11 bit register is fine
        // enough on its own.
        const float k = 1.0f - expf(-blk_s / (LANE_MORPH_MS * 0.001f));
        res_sm += k * (res_q - res_sm);
        gl     += k * (((V.mode & 1) ? 1.0f : 0.0f) - gl);
        gb     += k * (((V.mode & 2) ? 1.0f : 0.0f) - gb);
        gh     += k * (((V.mode & 4) ? 1.0f : 0.0f) - gh);
        base_sm += k * (V.base - base_sm);

        cut_sm = floorf((want - V.base + base_sm) * qc + 0.5f) / qc;
        if (cut_sm < 0.0f) cut_sm = 0.0f; else if (cut_sm > 1.0f) cut_sm = 1.0f;
        f.SetFreq(SID_CUT_MIN_HZ * powf(2.0f, cut_sm * span_oct));
        f.SetRes(res_sm);

        // fade in and out of circuit, so nothing clicks and idle is untouched
        const float target = on ? 1.0f : 0.0f;
        mix += (target - mix) * (1.0f - expf(-blk_s / (SID_FADE_MS * 0.001f)));
        if (mix < 1.0e-4f) mix = 0.0f; else if (mix > 1.0f) mix = 1.0f;
    }

    inline float Process(float x) {
        if (mix <= 0.0001f) return x;                // out of circuit, bit for bit
        f.Process(x);
        const float wet = gl * f.Low() + gb * f.Band() + gh * f.High();
        return x + mix * (wet - x);
    }
};

// 7b What fires the drums: its own transient detector, because the pitch tracker's pick
// detector is tuned to protect the notes and misses quieter repeats. The pick is then
// listened to for DRUM_DECIDE_MS before the drum is picked, since the balance between
// the low and high bands only tells the strings apart once the attack has built up.
struct DrumTrigger {
    OnePole split, bright;
    float fast, lag, lo_pk, hi_pk;
    float a_att, a_rel, a_lag;
    int   hold, hold_len, arm, arm_len;

    void Init(float sr) {
        split.init();  split.set(DRUM_SPLIT_HZ, sr);
        bright.init(); bright.set(DRUM_TRIG_HP_HZ, sr);
        fast = lag = lo_pk = hi_pk = 0.0f;
        a_att = 1.0f - expf(-1.0f / (0.5f  * 0.001f * sr));
        a_rel = 1.0f - expf(-1.0f / (30.0f * 0.001f * sr));
        a_lag = 1.0f - expf(-1.0f / (DRUM_SLOPE_MS * 0.001f * sr));
        hold = arm = 0;
        hold_len = (int)(DRUM_HOLDOFF_MS * 0.001f * sr);
        arm_len  = (int)(DRUM_DECIDE_MS  * 0.001f * sr) + 1;
    }

    // Call every sample. Returns 1 for a bass drum, 2 for a snare, 0 for nothing.
    // force = true when the gate has just opened, so the first note always gets a drum.
    inline int Process(float x, bool force) {
        const float lo = split.processLP(x);
        const float hi = x - lo;
        const float a  = fabsf(bright.processHP(x));      // the pick, not the ring
        fast += (a > fast ? a_att : a_rel) * (a - fast);

        // How sharply the level is rising, as a fraction of where it was a moment ago. A
        // pick is a step, and a note decaying or beating against itself never is, whatever
        // either of them happens to be sounding at.
        const float ref  = (lag > DRUM_FLOOR) ? lag : DRUM_FLOOR;
        const float rise = (fast - lag) / ref;

        int fired = 0;
        if (arm > 0) {                                   // listening to this pick
            const float alo = fabsf(lo), ahi = fabsf(hi);
            if (alo > lo_pk) lo_pk = alo;
            if (ahi > hi_pk) hi_pk = ahi;
            if (--arm == 0) fired = (lo_pk > DRUM_SPLIT_BIAS * hi_pk) ? 1 : 2;
        } else {
            if (hold > 0) hold--;
            if (force || (hold == 0 && rise > DRUM_SENS && fast > DRUM_FLOOR)) {
                hold = hold_len; arm = arm_len; lo_pk = hi_pk = 0.0f;
            }
        }
        lag += a_lag * (fast - lag);
        return fired;
    }
};

// 7c The delta channel. One bit per step, each nudging a 7 bit counter by 2, which is
// exactly how the chip played samples. The bits are encoded at boot from the shapes in the
// TWEAK ZONE, so the slew limit does the work and nothing is lifted from any game.
const float DMC_RATE_CYC[16] = { 428, 380, 340, 320, 286, 254, 226, 214,
                                 190, 160, 142, 128, 106,  84,  72,  54 };

// sized from the chip's fastest rate, so any rate index fits whatever shape you ask for
#define DMC_KICK_BITS   (int)(DMC_KICK_MS  * 0.001f * (NES_CPU / 54.0f) + 8)
#define DMC_SNARE_BITS  (int)(DMC_SNARE_MS * 0.001f * (NES_CPU / 54.0f) + 8)

struct DmcDrum {
    uint8_t kick[(DMC_KICK_BITS + 7) / 8];
    uint8_t snare[(DMC_SNARE_BITS + 7) / 8];
    int     kick_n, snare_n;              // bits actually encoded
    float   kick_hz, snare_hz;

    const uint8_t* src;                   // what is playing
    int     bit, len;
    float   acc, step, ped, a_ped;        // ped = the counter's resting level, faded in
    int     dac;                          // the chip's 7 bit counter, 0..127
    bool    on;

    // The chip's own encoder: walk the target, and each step move by 2 towards it.
    static void Encode(uint8_t* out, int& nbits, int cap, float rate_hz, bool is_kick) {
        int dac = 64;
        uint32_t rng = is_kick ? 0x1234567u : 0x89abcdefu;     // fixed, so every boot matches
        const float ms  = is_kick ? DMC_KICK_MS : DMC_SNARE_MS;
        const int   want = (int)(ms * 0.001f * rate_hz);
        nbits = (want > cap) ? cap : want;
        float ph = 0.0f;
        for (int i = 0; i < nbits; i++) {
            const float u = (float)i / (float)nbits;           // 0..1 through the hit
            const float env = (1.0f - u) * (1.0f - u);
            float target;
            if (is_kick) {
                const float f = DMC_KICK_HZ * (1.0f - DMC_KICK_BEND * u);
                ph += f / rate_hz; if (ph >= 1.0f) ph -= 1.0f;
                target = sinf(2.0f * PI_F * ph) * env;
            } else {
                rng = rng * 1664525u + 1013904223u;
                const float n = (float)((int)((rng >> 9) & 0xffffu) - 32768) * (1.0f / 32768.0f);
                ph += DMC_SNARE_TONE_HZ / rate_hz; if (ph >= 1.0f) ph -= 1.0f;
                const float tone = sinf(2.0f * PI_F * ph);
                target = (DMC_SNARE_NOISE * n + (1.0f - DMC_SNARE_NOISE) * tone) * env;
            }
            const float amp = is_kick ? DMC_KICK_AMP : DMC_SNARE_AMP;
            const int tgt = 64 + (int)(target * amp * 63.0f);
            const bool up = (tgt > dac);
            if (up) { if (dac <= 125) dac += 2; } else { if (dac >= 2) dac -= 2; }
            if (up) out[i >> 3] = (uint8_t)(out[i >> 3] | (1u << (i & 7)));
            else    out[i >> 3] = (uint8_t)(out[i >> 3] & ~(1u << (i & 7)));
        }
    }

    void Init(float sr) {
        for (unsigned i = 0; i < sizeof(kick);  i++) kick[i]  = 0;
        for (unsigned i = 0; i < sizeof(snare); i++) snare[i] = 0;
        kick_hz  = NES_CPU / DMC_RATE_CYC[DMC_RATE_KICK  & 15];
        snare_hz = NES_CPU / DMC_RATE_CYC[DMC_RATE_SNARE & 15];
        Encode(kick,  kick_n,  (int)sizeof(kick)  * 8, kick_hz,  true);
        Encode(snare, snare_n, (int)sizeof(snare) * 8, snare_hz, false);
        src = kick; bit = 0; len = 0; acc = 0.0f; step = 0.0f; dac = 64; on = false;
        // The counter's 64 resting level is a DC pedestal, and the chip's output capacitors
        // took it out. Here it is faded in and out with the hit instead, so an idle channel
        // adds nothing at all to the mixer and no step lands at either end of a sample.
        ped = 0.0f;
        a_ped = 1.0f - expf(-1.0f / (0.008f * sr));
    }

    void Hit(bool is_kick, float sr) {
        src  = is_kick ? kick : snare;
        len  = is_kick ? kick_n : snare_n;
        step = (is_kick ? kick_hz : snare_hz) / sr;
        bit = 0; acc = 0.0f; dac = 64; on = true;
    }

    // 0..127 while a sample is playing, 0 when the channel is idle
    inline float Tick(float level) {
        if (on) {
            acc += step;
            while (acc >= 1.0f) {
                acc -= 1.0f;
                if (bit >= len) { on = false; dac = 64; break; }
                const bool up = (src[bit >> 3] >> (bit & 7)) & 1u;
                bit++;
                if (up) { if (dac <= 125) dac += 2; } else { if (dac >= 2) dac -= 2; }
            }
        }
        ped += a_ped * ((on ? 64.0f : 0.0f) - ped);
        if (ped < 1.0e-4f) return 0.0f;
        return ped + (float)(dac - 64) * level;
    }
};

// The 2A03's mixer is not a simple sum: the channels pull each other down.
// Both halves are the hardware's own curves.
inline float NesMix(float p1, float p2, float tri, float noi, float dmc) {
    const float ps = p1 + p2;
    const float pulse = (ps > 0.0f) ? 95.88f / (8128.0f / ps + 100.0f) : 0.0f;
    const float tnd_in = tri / 8227.0f + noi / 12241.0f + dmc / 22638.0f;
    const float tnd = (tnd_in > 0.0f) ? 159.79f / (1.0f / tnd_in + 100.0f) : 0.0f;
    return pulse + tnd;
}

// 8 The echo: repeats a whole number of frames apart, re-quantised on the way round
struct NesEcho {
    float buf[ECHO_BUF];
    int   wp, delay;
    float fb, mix, mix_target, fade;
    void Init(float sr) {
        for (int i = 0; i < ECHO_BUF; i++) buf[i] = 0.0f;
        wp = 0; delay = (int)(sr / NES_FRAME_HZ) * ECHO_FRAMES_MAX;
        if (delay > ECHO_BUF - 1) delay = ECHO_BUF - 1;
        fb = ECHO_FB_MIN; mix = mix_target = 0.0f;
        fade = 1.0f / (ECHO_FADE_MS * 0.001f * sr);
    }
    void Set(bool on, int frames, float feedback, float sr) {       // once per block
        mix_target = on ? 1.0f : 0.0f;
        int d = (int)(sr / NES_FRAME_HZ) * frames;
        if (d < 1) d = 1;
        if (d > ECHO_BUF - 1) d = ECHO_BUF - 1;
        delay = d;
        fb = feedback;
    }
    inline float Process(float x) {
        if (mix < mix_target)      { mix += fade; if (mix > mix_target) mix = mix_target; }
        else if (mix > mix_target) { mix -= fade; if (mix < mix_target) mix = mix_target; }
        int r = wp - delay; if (r < 0) r += ECHO_BUF;
        const float wet = buf[r];
        // the repeat goes round again at the chip's resolution, which is what makes it crunch
        const float q = (float)(1 << ECHO_BITS);
        float back = x + wet * fb * mix;
        back = (float)((int)(back * q + (back >= 0.0f ? 0.5f : -0.5f))) / q;
        if (back > 1.5f) back = 1.5f; else if (back < -1.5f) back = -1.5f;
        buf[wp] = back;
        wp = (wp + 1 == ECHO_BUF) ? 0 : wp + 1;
        return x + wet * mix;
    }
};

// =============================================================================
// THE LEAD PAIRS
// =============================================================================
// duty1/duty2   0 = 12.5%, 1 = 25%, 2 = 50%, 3 = 75% (the chip's four)
// detune        cents on the second pulse
// semis         semitones on the second pulse, when you are playing one note
// level2        0 turns the second pulse off
struct LeadPair { uint8_t duty1, duty2; float detune, semis, level2; };
const LeadPair PAIRS[NUM_PAIRS] = {
    { 2, 2,   7.0f,  0.0f, 1.00f },   // 1 FAT      two 50% squares, barely apart
    { 1, 1,  12.0f,  0.0f, 1.00f },   // 2 CLASSIC  two 25% squares
    { 0, 0,   5.0f,  0.0f, 1.00f },   // 3 THIN     two 12.5% squares
    { 1, 1,   0.0f, 12.0f, 0.70f },   // 4 OCTAVE   25%, the second an octave up
    { 2, 1,   0.0f,  7.0f, 0.80f },   // 5 FIFTH    50% + 25% a fifth up
    { 0, 2,   0.0f,  0.0f, 0.90f },   // 6 HOLLOW   12.5% + 50%, locked together
    { 1, 2,  25.0f,  0.0f, 1.00f },   // 7 WIDE     25% + 50%, well apart
    { 2, 2,   0.0f,  0.0f, 0.00f },   // 8 SOLO     one 50% square on its own
};

// The duty each voice steps through, one entry every `frames` frames of the 60 Hz engine,
// wrapping at `len`. Values are the chip's four: 0 = 12.5%, 1 = 25%, 2 = 50%, 3 = 75%.
// It drives the pair's first oscillator only, so the second keeps the pair's own duty and
// the pair still sounds like itself. len 1 holds still, which is exactly how it was before.
struct DutyMacro { uint8_t len, frames, seq[6]; };
const DutyMacro DUTY[NUM_PAIRS] = {
    { 1, 1, { 2, 0, 0, 0, 0, 0 } },   // 1 FAT      still, 50%
    { 1, 1, { 1, 0, 0, 0, 0, 0 } },   // 2 CLASSIC  still, 25% - the reference voice
    { 4, 3, { 0, 1, 0, 2, 0, 0 } },   // 3 THIN     papery, opening up and back
    { 1, 1, { 1, 0, 0, 0, 0, 0 } },   // 4 OCTAVE   still
    { 1, 1, { 2, 0, 0, 0, 0, 0 } },   // 5 FIFTH    still, so the interval stays clean
    { 2, 2, { 0, 2, 0, 0, 0, 0 } },   // 6 HOLLOW   thin and square alternating, very NES
    { 2, 4, { 1, 2, 0, 0, 0, 0 } },   // 7 WIDE     a slow two step
    { 4, 2, { 2, 1, 0, 1, 0, 0 } },   // 8 SOLO     the classic lead wobble
};

// The guitar lane's own voice for each pair, so every position is a whole pedal sound
// and not just a different synth. Row 2 is the GTR_ values above, unchanged, so CLASSIC is
// the reference; the others are voiced against what the synth is doing in that position.
// Set LANE_FOLLOWS_PAIR to 0 to ignore this table and use the GTR_ values everywhere.
//   drive    0..1, how hard the clipping stages are pushed (GTR_DRIVE)
//   bite     stage asymmetry, 0 = symmetric (GTR_BITE)
//   lowcut   Hz into the clipping: higher = tighter, lower = fatter (GTR_STAGE_LOWCUT)
//   mid_hz   Hz of the lead peak, and mid_g how much of it (GTR_MID_HZ / GTR_MID_GAIN)
//   cab_hz   Hz the speaker rolls off at (GTR_CAB_HZ)
//   trim     level match, so scrolling does not jump in volume. Only boosts do much: the
//            lane's own peak limiter absorbs cuts, so a darker voice reads a little louder
//            in RMS at the same peak and that is the tone, not an error
struct LaneVoice { float drive, bite, lowcut, mid_hz, mid_g, cab_hz, trim; };
const LaneVoice LANE[NUM_PAIRS] = {
    { 0.55f, 0.30f, 420.0f, 3000.0f, 1.2f, 6000.0f, 1.096f },  // 1 FAT     tight and bright, the synth owns the low mids
    { 0.62f, 0.45f, 180.0f, 2000.0f, 1.6f, 4600.0f, 1.000f },  // 2 CLASSIC the reference, today's lane
    { 0.78f, 0.60f,  90.0f, 1200.0f, 2.2f, 3400.0f, 1.000f },  // 3 THIN    fat and dark, the synth has no body
    { 0.58f, 0.40f, 300.0f, 2300.0f, 2.6f, 4200.0f, 1.081f },  // 4 OCTAVE  honky and mid forward under a wide synth
    { 0.35f, 0.20f, 220.0f, 1800.0f, 0.5f, 5000.0f, 1.041f },  // 5 FIFTH   clean and flat, so the interval reads
    { 0.70f, 0.65f, 110.0f, 1500.0f, 2.0f, 3600.0f, 1.000f },  // 6 HOLLOW  weight and bite, filling a nasal synth
    { 0.45f, 0.30f, 320.0f, 2600.0f, 0.7f, 5400.0f, 1.084f },  // 7 WIDE    dry and scooped, so the detune stays audible
    { 0.85f, 0.55f,  90.0f, 1100.0f, 2.4f, 3200.0f, 1.000f },  // 8 SOLO    fullest and darkest, the synth is thinnest
};

NesPulse     lead[4];        // 0,1 the lead pair; 2,3 the harmony pair mirroring it
NesTriangle  sub;
NesDrums     drums;
DmcDrum      dmc;
DrumTrigger  drum_trig;
SidFilter    sid;
NesEcho      echo;
GateDetector gate_det;
SimpleDcBlock dc_guitar, dc_out;
HiFiGuitar   guitar_lane_comp;
SynthDynamics synth_env;
Touch        touch;
float        duck_env = 0.0f, a_duck_att = 0.0f, a_duck_rel = 0.0f;

float hp_x1 = 0, hp_y1 = 0, lp_y1 = 0;
float hp_a  = 0, lp_a  = 0, lp_b  = 1.0f;
const float gain = 2.0f;

float vib_phase = 0.0f;
int   lead_slot[4] = { -1, -1, -1, -1 };  // which tracker slot each pulse is following
int   arp_step     = 0;                   // which held note the arp is on
float arp_acc      = 0.0f;                // frames counted towards the next arp note

volatile int  lead_pair    = START_PAIR;
volatile bool filt_env     = false;   // FOOTSWITCH_1 held: the filter rides your picking
volatile bool filt_lfo     = false;   // FOOTSWITCH_1 tapped: it sweeps on its own
volatile bool arp_on       = false;
volatile bool harmony_on   = false;
volatile bool led1_state   = false;
volatile bool led_rate_on   = false;   // the rate light, pulsed from the audio callback
float         led_phase     = 0.0f;
volatile int  blink_count  = 0;
volatile bool blink_request = false;

// =============================================================================
// 2 THE TRACKER  -  analysis runs in loop(), never in the audio callback
// =============================================================================
float             poly_ring[POLY_N];
volatile int      poly_wpos  = 0;
volatile uint32_t poly_count = 0;      // decimated samples written so far
volatile uint32_t poly_onset = 0;      // poly_count when the gate last opened
volatile bool     poly_gate  = false;
float    poly_re[POLY_N], poly_im[POLY_N];
float    poly_cos[POLY_N / 2], poly_sin[POLY_N / 2];
uint16_t poly_rev[POLY_N];
float    poly_a_hp = 0.0f, poly_b_lp = 1.0f;

// Published to the audio callback.
volatile float poly_freq[POLY_VOICES];
volatile float poly_weight[POLY_VOICES];
volatile bool  poly_on[POLY_VOICES];

float poly_amp[POLY_VOICES];   // how loud each tracker slot is sounding, so a new note takes the quietest
int   poly_miss[POLY_VOICES];
float poly_pend_f[POLY_VOICES];
int   poly_pend_n[POLY_VOICES];
bool  poly_pend_seen[POLY_VOICES];

void PolyClear() {
    for (int v = 0; v < POLY_VOICES; v++) {
        poly_on[v] = false; poly_freq[v] = 110.0f; poly_weight[v] = 1.0f;
        poly_miss[v] = 0; poly_pend_n[v] = 0; poly_pend_f[v] = 0.0f; poly_amp[v] = 0.0f;
    }
}

void PolyInit(float sr) {
    for (int i = 0; i < POLY_N; i++) {
        poly_ring[i] = 0.0f;
        int r = 0;
        for (int b = 0; b < POLY_LOG2N; b++) if (i & (1 << b)) r |= 1 << (POLY_LOG2N - 1 - b);
        poly_rev[i] = (uint16_t)r;
    }
    for (int i = 0; i < POLY_N / 2; i++) {
        poly_cos[i] = cosf(2.0f * PI_F * (float)i / (float)POLY_N);
        poly_sin[i] = sinf(2.0f * PI_F * (float)i / (float)POLY_N);
    }
    poly_a_hp = expf(-2.0f * PI_F * POLY_HP_HZ / sr);
    poly_b_lp = 1.0f - expf(-2.0f * PI_F * POLY_LP_HZ / sr);
    PolyClear();
}

// In place, input already in bit-reversed order.
static void PolyFFT() {
    for (int len = 2, step = POLY_N / 2; len <= POLY_N; len <<= 1, step >>= 1) {
        int half = len >> 1;
        for (int i = 0; i < POLY_N; i += len) {
            for (int j = 0, k = 0; j < half; j++, k += step) {
                float wr = poly_cos[k], wi = -poly_sin[k];
                int a = i + j, b = a + half;
                float vr = poly_re[b] * wr - poly_im[b] * wi;
                float vi = poly_re[b] * wi + poly_im[b] * wr;
                poly_re[b] = poly_re[a] - vr; poly_im[b] = poly_im[a] - vi;
                poly_re[a] += vr;             poly_im[a] += vi;
            }
        }
    }
}

// Nearest peak to f, or -1. Peaks are in ascending order.
static int PolyFind(const float* pf, int np, float f) {
    float tol = f * POLY_HARM_TOL;
    const float bin = POLY_SR / (float)POLY_N;
    if (tol < bin) tol = bin;
    int best = -1; float bd = tol;
    for (int i = 0; i < np; i++) {
        if (pf[i] < f - tol) continue;
        if (pf[i] > f + tol) break;
        float d = fabsf(pf[i] - f);
        if (d <= bd) { bd = d; best = i; }
    }
    return best;
}

void PolyAnalyse() {
    static uint32_t last = 0;
    uint32_t c = poly_count;
    if ((uint32_t)(c - last) < POLY_HOP) return;
    last = c;

    if (!poly_gate) { PolyClear(); return; }

    // Only look at what has been played since the gate opened, so the tail
    // of the last chord cannot be read as part of this one.
    uint32_t since = c - poly_onset;
    if (since < POLY_MIN_WIN) return;
    int valid = (since > (uint32_t)POLY_N) ? POLY_N : (int)since;

    // Hann over the valid stretch, generated by rotation.
    int   start = poly_wpos;
    int   skip  = POLY_N - valid;
    float ang = 2.0f * PI_F / (float)valid;
    float cd = cosf(ang), sd = sinf(ang), cr = 1.0f, sr_ = 0.0f;
    for (int i = 0; i < POLY_N; i++) {
        float v = 0.0f;
        if (i >= skip) {
            v = poly_ring[(start + i) & (POLY_N - 1)] * (0.5f - 0.5f * cr);
            float t = cr * cd - sr_ * sd; sr_ = sr_ * cd + cr * sd; cr = t;
        }
        poly_re[poly_rev[i]] = v;
        poly_im[i] = 0.0f;
    }
    PolyFFT();

    const float bin  = POLY_SR / (float)POLY_N;
    const int   k_lo = (int)(0.9f * POLY_FMIN / bin);     // look for peaks from just under the lowest note
    const int   k_hi = (int)(POLY_TOP_HZ / bin);
    const float norm = 4.0f / (float)valid;
    float mx = 0.0f;
    for (int k = 0; k <= k_hi + 1; k++) {
        float m = sqrtf(poly_re[k] * poly_re[k] + poly_im[k] * poly_im[k]) * norm;
        poly_re[k] = m;
        if (k >= k_lo && m > mx) mx = m;
    }
    float thr = mx * POLY_PEAK_REL;
    if (thr < POLY_PEAK_ABS) thr = POLY_PEAK_ABS;

    // Peaks, interpolated on the log magnitude.
    float pf[POLY_PEAKS], ps[POLY_PEAKS];
    int   np = 0;
    for (int k = (k_lo < 1 ? 1 : k_lo); k <= k_hi && np < POLY_PEAKS; k++) {
        float m = poly_re[k];
        if (m < thr || m <= poly_re[k - 1] || m < poly_re[k + 1]) continue;
        float al = logf(poly_re[k - 1] + 1e-12f), be = logf(m), ga = logf(poly_re[k + 1] + 1e-12f);
        float den = al - 2.0f * be + ga;
        float p = (den != 0.0f) ? 0.5f * (al - ga) / den : 0.0f;
        if (p >  0.5f) p =  0.5f;
        if (p < -0.5f) p = -0.5f;
        pf[np] = ((float)k + p) * bin;
        ps[np] = sqrtf(m);            // compressed, so weak strings still count
        np++;
    }

    // Take the candidate whose partials add up to the most, strike its
    // partials out, and go again. A flat sum means the lower of two octave
    // candidates always wins.
    float nf[POLY_VOICES] = { 0 }, ns[POLY_VOICES] = { 0 };
    int   nn = 0;
    while (nn < POLY_VOICES) {
        int best = -1; float bs = 0.0f;
        for (int cnd = 0; cnd < np; cnd++) {
            if (ps[cnd] <= 0.0f || pf[cnd] < POLY_FMIN) continue;
            if (pf[cnd] > POLY_FMAX) break;
            float sum = 0.0f;
            for (int h = 1; h <= POLY_HARMS; h++) {
                float fh = pf[cnd] * (float)h;
                if (fh > POLY_TOP_HZ) break;
                int ix = PolyFind(pf, np, fh);
                if (ix >= 0) sum += ps[ix];
            }
            if (sum > bs) { bs = sum; best = cnd; }
        }
        if (best < 0) break;
        if (nn > 0 && bs < POLY_KEEP_REL * ns[0]) break;
        if (nn > 0 && bs < POLY_NOTE_REL * ns[0]) {
            // Too weak to start a voice, but enough to keep one that is
            // already sounding. Stops a quiet string flickering in and out.
            bool held = false;
            for (int v = 0; v < POLY_VOICES && !held; v++) {
                if (!poly_on[v]) continue;
                float fv = poly_freq[v];
                float r  = pf[best] > fv ? pf[best] / fv : fv / pf[best];
                if (r < POLY_MATCH) held = true;
            }
            if (!held) { ps[best] = 0.0f; continue; }
        }

        // Pitch from the first three partials; the fundamental alone is coarse
        // down low.
        float f0 = pf[best], fw = 0.0f, fa = 0.0f;
        for (int h = 1; h <= 3; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0 && ps[ix] > 0.0f) { fa += ps[ix] * pf[ix] / (float)h; fw += ps[ix]; }
        }
        nf[nn] = (fw > 0.0f) ? fa / fw : f0;
        ns[nn] = bs;
        nn++;
        for (int h = 1; f0 * (float)h <= POLY_TOP_HZ; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0) ps[ix] = 0.0f;
        }
    }

    // Hand the notes to the voices.
    bool used[POLY_VOICES];
    for (int n = 0; n < POLY_VOICES; n++) { used[n] = false; poly_pend_seen[n] = false; }

    for (int v = 0; v < POLY_VOICES; v++) {
        if (!poly_on[v]) continue;
        float fv = poly_freq[v];
        int hit = -1; float bd = POLY_MATCH;
        for (int n = 0; n < nn; n++) {
            if (used[n]) continue;
            float r = nf[n] > fv ? nf[n] / fv : fv / nf[n];
            if (r < bd) { bd = r; hit = n; }
        }
        if (hit >= 0) {
            used[hit] = true;
            float w = ns[hit] / ns[0];
            if (valid >= POLY_SETTLE) poly_freq[v] = nf[hit];
            poly_weight[v] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
            poly_miss[v]   = 0;
        } else {
            // A voice sitting on a partial of a note that has just resolved
            // underneath it was never a note: drop it now, not after the hold.
            bool partial = false;
            for (int n = 0; n < nn && !partial; n++) {
                float r = fv / nf[n];
                int   h = (int)(r + 0.5f);
                if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < POLY_HARM_TOL * (float)h) partial = true;
            }
            if (partial || ++poly_miss[v] > POLY_RELEASE) poly_on[v] = false;
        }
    }

    for (int n = 0; n < nn; n++) {
        if (used[n]) continue;
        // A partial of a lower note found this frame (often the 2nd or 3rd,
        // read a little off in a short window) is not a new note.
        bool partial = false;
        for (int m = 0; m < nn && !partial; m++) {
            if (m == n || nf[m] >= nf[n]) continue;
            float r = nf[n] / nf[m];
            int   h = (int)(r + 0.5f);
            float tol = POLY_HARM_TOL * (float)h + 0.5f * POLY_SR / (float)valid / nf[m];
            if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < tol) partial = true;
        }
        if (partial) continue;
        int slot = -1, empty = -1;
        for (int q = 0; q < POLY_VOICES; q++) {
            if (poly_pend_n[q] == 0) { if (empty < 0) empty = q; continue; }
            float r = nf[n] > poly_pend_f[q] ? nf[n] / poly_pend_f[q] : poly_pend_f[q] / nf[n];
            if (r < POLY_MATCH && !poly_pend_seen[q]) { slot = q; break; }
        }
        if (slot < 0) {
            if (empty < 0) continue;
            slot = empty; poly_pend_n[slot] = 0;
        }
        poly_pend_f[slot] = nf[n];
        poly_pend_seen[slot] = true;
        if (++poly_pend_n[slot] >= POLY_CONFIRM) {
            // The free voice that has faded furthest, so a new note
            // rarely has to cut off one still ringing out.
            int pick = -1; float quiet = 1e9f;
            for (int q = 0; q < POLY_VOICES; q++)
                if (!poly_on[q] && poly_amp[q] < quiet) { quiet = poly_amp[q]; pick = q; }
            if (pick >= 0) {
                float w = ns[n] / ns[0];
                poly_freq[pick]   = nf[n];
                poly_weight[pick] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
                poly_miss[pick]   = 0;
                poly_on[pick]     = true;
            }
            poly_pend_n[slot] = 0;
        }
    }
    for (int q = 0; q < POLY_VOICES; q++)
        if (!poly_pend_seen[q]) poly_pend_n[q] = 0;
}

// =============================================================================
// CONTROLS
// =============================================================================
inline float Pot(int k) {
    const float v = terrarium.Knob(k) * (1.0f / KNOB_FULL_SCALE);
    return (v > 1.0f) ? 1.0f : v;
}

// SWITCH_1 scroll: every flip steps to the next pair, either way, and the list
// wraps. Where the toggle sits at power-up means nothing.
void Scrolls() {
    static bool last1 = false, started = false;
    const bool s1 = terrarium.Switch(SWITCH_1);
    if (!started) { last1 = s1; started = true; return; }
    if (s1 != last1) { last1 = s1; lead_pair = (lead_pair + 1) % NUM_PAIRS; blink_count = lead_pair + 1; blink_request = true; }
}

// FOOTSWITCH_1: held puts the filter on your picking, a quick tap sets it sweeping.
// FOOTSWITCH_2: held is the harmony, a quick tap turns the arp on or off.
void Footswitches(float blk_s) {
    static bool  f1_was = false, f2_was = false;
    static float f1_down = 0.0f, f2_down = 0.0f;
    const bool f1 = terrarium.FootswitchPressed(FOOTSWITCH_1);
    const bool f2 = terrarium.FootswitchPressed(FOOTSWITCH_2);
    if (f1) {
        f1_down += blk_s;
        filt_env = (f1_down >= FS1_HOLD_MS * 0.001f);
    } else {
        if (f1_was && f1_down < FS1_HOLD_MS * 0.001f) filt_lfo = !filt_lfo;   // a tap
        filt_env = false; f1_down = 0.0f;
    }
    if (f2) {
        f2_down += blk_s;
        harmony_on = (f2_down >= FS2_HOLD_MS * 0.001f);
    } else {
        if (f2_was && f2_down < FS2_HOLD_MS * 0.001f) arp_on = !arp_on;   // a tap
        harmony_on = false; f2_down = 0.0f;
    }
    f1_was = f1; f2_was = f2;
}

// =============================================================================
// AUDIO
// =============================================================================
void AudioCallback(float** in, float** out, size_t size) {
    terrarium.Process();
    const float blk_s = (float)size / sample_rate;
    Scrolls();
    Footswitches(blk_s);

    static float envk_sm = 0.5f, guitar_mix_sm = 0.0f, sub_sm = 0.0f, drum_sm = 0.0f;
    static float rate_sm = 0.5f, synth_sm = 0.5f;
    envk_sm       += 0.05f * (Pot(KNOB_1) - envk_sm);
    guitar_mix_sm += 0.05f * (Pot(KNOB_2) - guitar_mix_sm);
    sub_sm        += 0.05f * (Pot(KNOB_3) - sub_sm);
    drum_sm       += 0.05f * (Pot(KNOB_4) - drum_sm);
    rate_sm       += 0.05f * (Pot(KNOB_5) - rate_sm);
    synth_sm      += 0.05f * (Pot(KNOB_6) - synth_sm);

    const LeadPair& P = PAIRS[lead_pair];
    const bool vib_on   = terrarium.Switch(SWITCH_2);
    const bool echo_on  = terrarium.Switch(SWITCH_3);
    const bool slide_on = terrarium.Switch(SWITCH_4);

    echo.Set(echo_on, ECHO_FRAMES_MAX - (int)((ECHO_FRAMES_MAX - ECHO_FRAMES_MIN) * rate_sm + 0.5f),
             ECHO_FB_MIN + (ECHO_FB_MAX - ECHO_FB_MIN) * rate_sm, sample_rate);

    sid.Set(FILT[lead_pair], filt_env, filt_lfo, rate_sm, blk_s);

#if LANE_FOLLOWS_PAIR
    // the lane's own voice for this pair, slid into place so scrolling does not jump
    {
        const LaneVoice& L = LANE[lead_pair];
        static float v[7] = { LANE[START_PAIR].drive,  LANE[START_PAIR].bite,
                              LANE[START_PAIR].lowcut, LANE[START_PAIR].mid_hz,
                              LANE[START_PAIR].mid_g,  LANE[START_PAIR].cab_hz,
                              LANE[START_PAIR].trim };
        const float t[7] = { L.drive, L.bite, L.lowcut, L.mid_hz, L.mid_g, L.cab_hz, L.trim };
        const float k = 1.0f - expf(-blk_s / (LANE_MORPH_MS * 0.001f));
        for (int i = 0; i < 7; i++) v[i] += k * (t[i] - v[i]);
        guitar_lane_comp.SetVoice(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    }
#endif

    static bool repick = false;

    // ---- 4 the notes, lowest first ------------------------------------------
    float tf[POLY_VOICES];
    int   order[POLY_VOICES];
    int   na = 0;
    for (int v = 0; v < POLY_VOICES; v++) { tf[v] = poly_freq[v]; order[v] = 0; }
    for (int v = 0; v < POLY_VOICES; v++) {
        if (!poly_on[v]) continue;
        int k = na++;
        while (k > 0 && tf[order[k - 1]] > tf[v]) { order[k] = order[k - 1]; k--; }
        order[k] = v;
    }

    // ---- the arp: walks up the held notes, a whole number of frames apart -------
    const int arp_frames = ARP_FRAMES_MAX - (int)((ARP_FRAMES_MAX - ARP_FRAMES_MIN) * rate_sm + 0.5f);
    bool arp_stepped = false;
    if (arp_on && na > 0) {
#if ARP_RESET_ON_PICK
        if (repick) { arp_step = 0; arp_acc = 0.0f; }
#endif
        arp_acc += blk_s * NES_FRAME_HZ;
        while (arp_acc >= (float)arp_frames) { arp_acc -= (float)arp_frames; arp_step++; arp_stepped = true; }
        if (arp_step >= na) arp_step %= na;
    } else { arp_acc = 0.0f; arp_step = 0; }

    // ---- the vibrato, stepped on the frame ------------------------------------
    const float vib_hz = RateMap(rate_sm, VIB_RATE_MIN_HZ, VIB_RATE_MAX_HZ);
    vib_phase += vib_hz * blk_s; if (vib_phase >= 1.0f) vib_phase -= 1.0f;
    const float frame_q = NES_FRAME_HZ;                       // the engine only moves 60 times a second
    const float vib_stepped = floorf(vib_phase * frame_q / vib_hz) * (vib_hz / frame_q);
    const float vib = sinf(2.0f * PI_F * vib_stepped);

    // the rate light: always alive, so KNOB_5 can be read at a glance. Wide while the
    // filter is sweeping, a blip otherwise.
    led_phase += (vib_hz / LED_RATE_DIV) * blk_s;
    if (led_phase >= 1.0f) led_phase -= 1.0f;
    led_rate_on = (led_phase < (filt_lfo ? LED_RATE_WIDE : LED_RATE_BLIP));

    // ---- the envelope, in the chip's steps -------------------------------------
    const float d_ms  = RateMap(envk_sm, CH_DECAY_MIN_MS, CH_DECAY_MAX_MS);
    const float d_rate = 1.0f - expf(-1.0f / (d_ms * 0.001f * sample_rate));
    const float sus    = CH_SUS_MIN + (CH_SUS_MAX - CH_SUS_MIN) * envk_sm;
    const float r_rate = 1.0f - expf(-1.0f / (CH_REL_MS * 0.001f * sample_rate));
    const float a_att  = 1.0f - expf(-1.0f / (VOICE_ATT_MS * 0.001f * sample_rate));
    const float slide_per_block = SLIDE_STEPS_FRAME * NES_FRAME_HZ * blk_s;

    // ---- the duty macro: a tracker instrument steps its duty every few frames ----
    static int   duty_step = 0;
    static float duty_acc  = 0.0f;
    int duty_now = P.duty1;
#if DUTY_MACRO_ON
    {
        const DutyMacro& D = DUTY[lead_pair];
        if (D.len > 1) {
            duty_acc += blk_s * NES_FRAME_HZ;
            const float need = (float)(D.frames < 1 ? 1 : D.frames);
            while (duty_acc >= need) { duty_acc -= need; duty_step++; }
            if (duty_step >= (int)D.len) duty_step %= (int)D.len;
            duty_now = (int)D.seq[duty_step] & 3;
        } else { duty_step = 0; duty_acc = 0.0f; }
    }
#endif

    // ---- which note each of the four pulses takes -------------------------------
    //   lead pair    (0,1): the lowest note, or the arp's note while the arp is running
    //   harmony pair (2,3): the notes above it, only while FOOTSWITCH_2 is held. Where
    //                       there are not enough notes they double an octave up.
    int   pslot[4] = { -1, -1, -1, -1 };
    float psemi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };      // semitones added to this one's note
    float pmul [4] = { 1.0f, 1.0f, 1.0f, 1.0f };      // and octaves
    if (na > 0) {
        pslot[0] = arp_on ? order[arp_step] : order[0];
        pslot[1] = (!arp_on && na > 1) ? order[1] : pslot[0];
        if (arp_on || na < 2) psemi[1] = P.semis;      // one note: the pair's own interval
        if (harmony_on) {
            // three notes or more and the harmony is your own chord. One or two and there is
            // nothing left to borrow, so it harmonises at HARMONY_SEMIS instead.
            if (na > 3)      { pslot[2] = order[2];
                               pslot[3] = order[3]; }
            else if (na > 2) { pslot[2] = order[2];
                               pslot[3] = order[0]; pmul[3] = 2.0f; }
            else if (na > 1) { pslot[2] = order[0]; psemi[2] = HARMONY_SEMIS;
                               pslot[3] = order[1]; psemi[3] = HARMONY_SEMIS; }
            else             { pslot[2] = order[0]; psemi[2] = HARMONY_SEMIS;
                               pslot[3] = order[0]; psemi[3] = HARMONY_SEMIS + P.semis; }
        }
    }

    // ---- hand the notes to the pulses ------------------------------------------
    for (int c = 0; c < 4; c++) {
        NesPulse& V = lead[c];
        const int slot = pslot[c];
        float hz = 0.0f;
        if (slot >= 0) {
            hz = poly_freq[slot] * pmul[c] * powf(2.0f, psemi[c] / 12.0f);
            if (c & 1) hz *= powf(2.0f, P.detune / 1200.0f);       // the pair's detune
        }
        const bool want = (slot >= 0) && ((c & 1) == 0 || P.level2 > 0.0f);
        if (want) {
            // a note this channel played less than SLIDE_FROM_MS ago is still worth sliding from
            const bool from_last = slide_on && V.idle < SLIDE_FROM_MS * 0.001f;
            if (!V.on || slot != lead_slot[c]) {
                V.Strike();
                if (!from_last) V.timer = (float)PulseTimer(hz);
            } else if (repick) V.Strike();
            V.on = true; V.idle = 0.0f;
            lead_slot[c] = slot;
            V.timer_t = (float)PulseTimer(hz);
            // SWITCH_4: the timer walks to the new note instead of jumping
            V.timer = SlideTimer(V.timer, V.timer_t, slide_per_block, slide_on && !arp_on);
            float t = V.timer;
            if (vib_on && V.vib_age > VIB_DELAY_MS * 0.001f) t += VIB_DEPTH_STEPS * vib;
            if (t < 8.0f) t = 8.0f; else if (t > 2047.0f) t = 2047.0f;
            V.dt = PulseHz(floorf(t + 0.5f)) / sample_rate;     // the chip only has whole timer values
            V.vib_age += blk_s;
        } else { V.idle += blk_s; if (V.on) { V.on = false; V.stage = 2; } }
        if (c < 2) poly_amp[slot >= 0 ? slot : 0] = V.amp;
    }
    repick = false;

    // ---- and the sub -------------------------------------------------------------
    if (na > 0) {
        const float shz = poly_freq[order[0]] / (float)(1 << SUB_OCTAVES);
        sub.timer_t = (float)TriTimer(shz);
        if (!sub.on && sub.idle >= SLIDE_FROM_MS * 0.001f) sub.timer = sub.timer_t;
        sub.timer = SlideTimer(sub.timer, sub.timer_t, slide_per_block, slide_on);
        sub.dt = TriHz(floorf(sub.timer + 0.5f)) / sample_rate;
        sub.on = true; sub.idle = 0.0f;
    } else { sub.on = false; sub.idle += blk_s; }

    const float lead_g = LEAD_LEVEL * synth_sm;
    const float sub_g  = SUB_LEVEL * sub_sm;
    const float drum_g = DRUM_LEVEL * drum_sm;
    bool hit_flash = arp_stepped;          // LED_1 pulses with the arp as well as the drums

    for (size_t i = 0; i < size; i++) {

        // ---- 0 clean-up ---------------------------------------------------------
        const float x    = in[0][i] * gain;
        const float y_hp = hp_a * (hp_y1 + x - hp_x1);
        hp_x1 = x; hp_y1 = y_hp;
        const float y_lp = lp_b * y_hp + lp_a * lp_y1;
        lp_y1 = y_lp;

        // ---- 1 gate ---------------------------------------------------------------
        const bool gate = gate_det.Process(y_lp);

        // ---- 2 tracker feed ------------------------------------------------------
        static float p_hx1 = 0, p_hy1 = 0, p_hx2 = 0, p_hy2 = 0, p_l1 = 0, p_l2 = 0;
        static int   p_dec = 0;
        static bool  last_gate = false;
        const float h1 = poly_a_hp * (p_hy1 + y_lp - p_hx1); p_hx1 = y_lp; p_hy1 = h1;
        const float h2 = poly_a_hp * (p_hy2 + h1   - p_hx2); p_hx2 = h1;   p_hy2 = h2;
        p_l1 += poly_b_lp * (h2   - p_l1);
        p_l2 += poly_b_lp * (p_l1 - p_l2);
        const bool onset = gate && !last_gate;
        last_gate = gate;
        if (onset) poly_onset = poly_count;
        if (++p_dec >= POLY_DEC) {
            p_dec = 0;
            const int w = poly_wpos;
            poly_ring[w] = p_l2;
            poly_wpos  = (w + 1) & (POLY_N - 1);
            poly_count = poly_count + 1;
        }
        poly_gate = gate;

        // ---- 3 loudness, and the drum hit ----------------------------------------
        synth_env.Process(y_lp);
        const bool pick = touch.Process(y_lp) && gate;
        if (pick) { repick = true; poly_onset = poly_count; }
        // 7 a drum on every note it hears, decided DRUM_DECIDE_MS after the pick
        const int drum_hit = drum_trig.Process(y_lp, onset);
        if (drum_hit && gate && drum_g > 0.0f) {
#if DMC_ON
            dmc.Hit(drum_hit == 1, sample_rate);
#else
            drums.Hit(drum_hit == 1, 1.0f, sample_rate);
#endif
            hit_flash = true;
        }
        const float lvl = synth_env.level;

        // ---- 5 the pulses: the lead pair, and the harmony pair mirroring it --------
        float p[4];
        for (int c = 0; c < 4; c++) {
            NesPulse& V = lead[c];
            if (V.stage == 1)      { V.env += d_rate * (sus - V.env); }
            else if (V.stage == 2) { V.env -= r_rate * V.env; if (V.env < 0.001f) { V.env = 0.0f; V.stage = 0; } }
            const float tgt = V.on ? lvl * Quant(V.env, NES_LEVELS) : 0.0f;
            V.amp += (tgt > V.amp ? a_att : r_rate) * (tgt - V.amp);
            float vol = Quant(V.amp, NES_LEVELS) * (float)NES_LEVELS * ((c & 1) ? P.level2 : 1.0f);
            if (c >= 2) vol *= HARMONY_LEVEL;
            p[c] = (vol > 0.0f) ? vol * V.Tick(NES_DUTY[(c & 1) ? P.duty2 : duty_now]) : 0.0f;
        }

        // ---- 6 the sub, 7 the drums ------------------------------------------------
        const float stgt = sub.on ? lvl : 0.0f;
        sub.amp += (stgt > sub.amp ? a_att : r_rate) * (stgt - sub.amp);
        const float tri = (sub.amp > 0.001f && sub_g > 0.0f) ? sub.Tick() * Quant(sub.amp, NES_LEVELS) : 0.0f;
#if DMC_ON
        const float noi = 0.0f;
        const float dmc_out = (drum_g > 0.0f) ? dmc.Tick(DMC_LEVEL) : 0.0f;
#else
        const float noi = (drum_g > 0.0f) ? drums.Tick() : 0.0f;
        const float dmc_out = 0.0f;
#endif

        // ---- the chip's mixer, then 8 the echo and 9 its filters ---------------------
        float s = NesMix((p[0] + p[2]) * lead_g, (p[1] + p[3]) * lead_g, tri * sub_g,
                         noi * drum_g, dmc_out * drum_g);
        s = echo.Process(s);
        s = nes_hp1.processHP(s);
        s = nes_hp2.processHP(s);
        s = nes_lp.processLP(s);
        sid.Follow(y_lp);
#if !FILTER_ON_GUITAR
        s = sid.Process(s);                      // where the SID had it: on the chip's voices
#endif
        const float synth_out = s * SYNTH_TRIM;

        // ---- 11 guitar lane, 12 duck ------------------------------------------------
        float guitar_lane = 0.0f;
        if (guitar_mix_sm > 0.001f) {
            guitar_lane = guitar_lane_comp.Process(y_lp);
            guitar_lane = dc_guitar.Process(guitar_lane);
#if DUCK_ON
            const float sc = fabsf(synth_out);
            duck_env += (sc > duck_env ? a_duck_att : a_duck_rel) * (sc - duck_env);
            guitar_lane *= 1.0f / (1.0f + DUCK_AMOUNT * duck_env);
#endif
        }

        // ---- 13 mix -------------------------------------------------------------------
        float final_mix = synth_out + guitar_lane * guitar_mix_sm;
#if FILTER_ON_GUITAR
        final_mix = sid.Process(final_mix);      // everything through it, wah style
#endif
        final_mix = dc_out.Process(final_mix);
        final_mix = fastTanh(final_mix);
        out[0][i] = final_mix;
        out[1][i] = final_mix;
    }
    if (hit_flash) led1_state = true;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
    DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sample_rate = DAISY.get_samplerate();

    hp_a = expf(-2.0f * PI_F * 20.0f    / sample_rate);
    lp_a = expf(-2.0f * PI_F * 18000.0f / sample_rate);
    lp_b = 1.0f - lp_a;

    terrarium.Init();
    terrarium.UseFootswitch1ForBypass(false);     // FOOTSWITCH_1 is the filter
    terrarium.SetEffectOn(false);                 // LED_1 is ours, not the bypass's

    gate_det.Init(sample_rate);
    PolyInit(sample_rate);
    for (int c = 0; c < 4; c++) lead[c].Init();
    sub.Init();
    drums.Init(sample_rate);
    echo.Init(sample_rate);
    dc_guitar.Init(sample_rate);
    dc_out.Init(sample_rate);
    a_duck_att = 1.0f - expf(-1.0f / (DUCK_ATT_MS * 0.001f * sample_rate));
    a_duck_rel = 1.0f - expf(-1.0f / (DUCK_REL_MS * 0.001f * sample_rate));

    guitar_lane_comp.Init(sample_rate);
    synth_env.Init(sample_rate);
    touch.Init(sample_rate);

    nes_hp1.init(); nes_hp1.set(NES_FILTER_HP1, sample_rate);
    nes_hp2.init(); nes_hp2.set(NES_FILTER_HP2, sample_rate);
    nes_lp.init();  nes_lp.set(NES_FILTER_LP,  sample_rate);
    sub_lp.init();  sub_lp.set(NES_FILTER_LP,  sample_rate);
    drum_trig.Init(sample_rate);
    dmc.Init(sample_rate);
    sid.Init(sample_rate);

    DAISY.begin(AudioCallback);
}

void loop() {
    PolyAnalyse();        // returns at once unless a hop of new samples is waiting
    terrarium.Poll();

    static uint32_t blink_start = 0, flash_until = 0;
    static int blinks = 0;
    const uint32_t now = millis();
    if (blink_request) { blink_request = false; blink_start = now; blinks = blink_count; }
    if (led1_state) { led1_state = false; flash_until = now + LED_EVENT_MS; }
    // LED_2 is the rate, always pulsing. A scroll interrupts it to count out the voice
    // number, then it comes back.
    const uint32_t t = now - blink_start, span = (uint32_t)blinks * 2u * LED_COUNT_MS;
    const bool counting = (blinks > 0 && t < span);
    terrarium.SetLed(LED_2, counting ? ((t / LED_COUNT_MS) % 2u == 0u) : led_rate_on);

    // LED_1 is what your feet are doing: solid while either footswitch is held, and a
    // flash on every drum hit and arp step otherwise.
    terrarium.SetLed(LED_1, (filt_env || harmony_on) ? true : (now < flash_until));
}
