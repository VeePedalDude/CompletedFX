// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// THE WOO - every sacred, numerological and ritual idea in this pedal
// All of it reaches the audio (except the LED signs), mostly far below hearing.
// -----------------------------------------------------------------------------
// THE PRAYER
//   Lord's Prayer       Matthew 6:9-13 plus the doxology, in Koine Greek, stored as
//                       the isopsephy value of each letter (313 letters, sum 33826).
//                       One letter is said every 28 ms, and each one moves a random key.
//   Rosary              at power-up the whole prayer is said 6 times to seed the key.
//   Prayer jitter       the section being said decides what the key nudges:
//                         Address -> repeat time   Petitions 1-3 -> Fish tap
//                         Petition 4 -> feedback   Petition 5 -> Delta depth
//                         Petitions 6-7 -> drift phase   Doxology -> ghost level
//   Grain chance        every choice a grain delay makes comes from the prayer stream
//                       (888, Iesous, if the stream ever lands on zero).
//   Words               LED2 flickers at the end of each word.
// NUMBERS OF CREATION AND SCRIPTURE
//   Seven days          seven stages in the delay ring.
//   Sabbath             the seventh stage rests, every seventh grain rests, and LED1
//                       goes dark on every seventh repeat.
//   Days of the week    stages and grains weighted by the digital root of 888 x day
//                       (root 3: -0.1 dB, 6: 0 dB, 9: +0.1 dB).
//   The Fish            a centre voice at T x 265/153: 153 fish (John 21:11), and
//                       Archimedes' bound for sqrt 3. Cloud grains scatter from T to it.
//   Trinity             three voices (the A read, the B read, the Fish); three Choir
//                       voices; Cloud keeps about three grains sounding.
//   The Twelve          twelve grain voices.
//   The week            Delta centres on 7 ms; Halo sits at 7 ms.
//   Kyrie               holding FS1 freezes the ring.
//   Jubilee             FS2 empties every line and returns the drift to its origin;
//                       it also comes on its own after 49 x T (7 x 7) of silence.
//   Augustine           perfect numbers set the pace: the drift moves every 6 blocks,
//                       the prayer every 28. Cloud grains start on the 6-block grid.
// MUSIC OF THE SPHERES
//   Monochord           each stage's Delta is a string length of the Pythagorean scale
//                       (1, 8/9, 64/81, 3/4, 2/3, 16/27, 128/243).
//   Pythagorean comma   the drift reaches one comma of pitch by repeat 7; Cloud grains
//                       are detuned within a comma.
//   Whole tone          Cloud grains play at 8/9 level.
//   Kepler              the two drift LFOs run at Earth's ratio, 16/15.
//   Golden ratio        the Golden line at T / phi; grain feedback 1/phi; the bloom
//                       all-pass at 1/phi^2; Cloud grain lengths from size/phi to size;
//                       Halo's second voice at phi x the first.
// HIDDEN SIGNS
//   Amicable pair       the input at 220 and 284 samples back, each shaped by the
//                       other's envelope, at -72 dB. Litany slices fade in over 220
//                       samples and out over 284.
//   Chi-Rho sigil       a Chi-Rho drawn in the spectrogram at 18-22 kHz, -81 dBFS,
//                       3 s long, every 33 s.
//   Session             every power-up is counted in flash; its digital root turns
//                       the drift by root x 40 degrees and sets which day the grains'
//                       week starts on.
//   Primes              every delay buffer is a prime number of samples long.
//   Fibonacci, primes   free tuning numbers sit on Fibonacci numbers and primes
//                       (13, 21, 34, 41, 53, 55, 79, 89, 101, 144, 377 ...).
// =============================================================================
// =============================================================================
// MUSICA MUNDANA v2 - chorus-from-delay pedal for the PedalPCB Terrarium (Daisy Seed)
// Arduino IDE + DaisyDuino. Single file: no extra headers needed.
//
// A seven-stage delay ring. Each stage reads its own history twice, at T and at
// T + a slowly drifting Delta, and passes on an all-pass blend of the two reads,
// so every repeat smears a little wider than the last: a chorus made of the
// difference between two delays. Around it: a Golden line, three grain delays,
// an ensemble, and a layer of sacred numbers you feel more than hear.
//
// CONTROLS
//   K1 Time      repeat time 60 ms .. 1.2 s (log). Tap tempo overrides until moved.
//   K2 Feedback  0 .. 0.97 (long tails live in the top half). Down = one repeat.
//   K3 Mix       equal-power dry / wet; ends = dry only / wet only
//   K4 Depth     Choir + Halo depth, 0 .. noon (normal) .. 2x. Bottom eighth fades them out.
//   K5 Motion    one knob, two jobs, both getting busier as it turns up:
//                  Choir + Halo rate 0.077 .. 0.618 Hz at noon .. 4.9 Hz
//                  grain size 377 ms (smooth) .. 89 ms at noon .. 21 ms (grainy);
//                  Litany: 7 / 14 / 21 / 28 slices across the range
//   K6 Level     output level: off .. noon (about the bypassed guitar) .. +12 dB
//   SW1 + SW2    grain delay: off / Cantor (SW1) / Cloud (SW2) / Litany (both)
//   SW3 Pitch    Cantor octave up, Cloud 1/2-1-3/2-2, Litany octave down
//   SW4 Reverse  Cantor and Litany backwards, Cloud every other grain
//   FS1          tap = tap tempo, hold = Kyrie (freeze)
//   FS2          Jubilee (empties every line; also automatic after 49 x T of silence)
//   LED1         blinks at T; dark on the seventh repeat (the Sabbath)
//   LED2         flickers on each prayer word, solid while frozen
//   Level mode   hold FS2 while powering up: K1 = input gain 0..+21 dB (drive into
//                the lines), LED1 = clip meter, tap FS2 to save.
//   Bypass is true bypass in hardware.
//
// SIGNAL FLOW
//   in -> [1 input gain + 41 Hz low-cut] -+-> [2 Halo] ---------------------------> dry -+
//                                         +-> [3 RING: 7 stages, all-pass bloom]         |
//                                         |      + [4 Fish tap]                          |
//                                         +-> [5 Golden line] ----+                      |
//                                         +-> [6 grain delay] ----+-> [7 Choir] -> [8 Wow]
//                                                 -> [9 89 Hz low-cut] -> [10 Tone] -> wet
//   dry + wet + [11 amicable ghosts] -> [12 Glue] -> [13 Level] -> [14 limiter]
//        + [15 Chi-Rho sigil] -> [16 safety clip] -> out
//
// THE SACRED LAYER: listed in THE WOO at the top of this file.
//
// HOW TO TWEAK
//   VOICING is safe to change by ear (units and safe ranges given).
//   SACRED NUMBERS change the meaning more than the sound; change them with intent.
//   The code below the two zones uses only these names.
//
// The audio callback only plays: loop() computes every parameter per 1 ms block
// and the callback interpolates between blocks.
// =============================================================================
#include "DaisyDuino.h"
#include <math.h>
#include <string.h>
#include <stdint.h>

// =============================================================================
// VOICING  (tweak by ear)
// =============================================================================
static const float    KNOB_FULL_SCALE = 1.0f;    // raw pot reading at full CW. 1.0 = standard pots;
                                                 //   if yours stop short, try 0.75. Safe 0.5 .. 1
static const float    kSR          = 48000.0f;
static const size_t   kBlock       = 48;         // 1 ms control blocks; don't change

// --- Repeat time and feedback
static const float    kTMinSec     = 0.060f;     // K1 low end, s   (0.03 .. 0.2)
static const float    kTMaxSec     = 1.200f;     // K1 top end, s   (buffers sized for 1.2 max)
static const float    kGMax        = 0.97f;      // K2 top feedback (0.8 .. 0.97; 1.0 never ends)
static const int      kTFadeBlocks = 101;        // time change crossfade, ms (50 .. 200)
static const float    kTRetarget   = 0.23f;      // ignore time moves smaller than this, samples
static const float    kK1HystLsb   = 5.0f;       // K1 hysteresis, ADC steps (3 .. 10)
static const float    kHoldSec     = 0.401f;     // FS1 held longer than this = freeze, s
static const int      kFreezeRampBlocks = 79;    // freeze in/out ramp, ms

// --- The ring
static const float    kApC         = 0.381966f;  // all-pass bloom coefficient (0.2 .. 0.6)
static const float    kDelta0Sec   = 0.007f;     // centre of Delta, s (0.003 .. 0.010)
static const float    kDriftHz     = 0.1f;       // drift LFO 1, Hz (partner at x 16/15)
static const float    kSpread      = 1.0f;       // drift depth: 1 = a comma of pitch on repeat 7
static const float    kFishDb      = -13.0f;     // Fish (centre voice) level, dB (-30 .. -6)
static const float    kLpA         = 0.6000f;    // tail darkening in the loop wrap: 1 - exp(-2 pi 7000 / 48000)

// --- Low-end clean-up
static const float    kHpInHz      = 41.0f;      // input low-cut (all paths), Hz
static const float    kHpLoopHz    = 34.0f;      // loop wrap low-cut, Hz: tails can't pile up lows
static const float    kStageHpHz   = 55.0f;      // low-cut at every stage hand-over, Hz
static const float    kHpWetHz     = 89.0f;      // repeats bus low-cut, Hz
static const float    kBloomHz     = 377.0f;     // below this the bass leaves from the T read only
static const float    kFxHpHz      = 377.0f;     // Choir / Halo add their copies above this, Hz

// --- Golden line (T / phi)
static const float    kGoldFb      = 0.55f;      // its feedback at full K2 (0 .. 0.7)
static const float    kGoldOut     = 0.7071f;    // its level into the repeats (-3 dB)
static const float    kGoldLpA     = 0.48090f;   // its damping: 1 - exp(-2 pi 5000 / 48000)

// --- Grain delays
static const int      kGrVoices    = 12;         // grains sounding at once
static const float    kGrMaxMs     = 377.0f, kGrMinMs = 21.0f;   // K5 grain size range, ms
static const float    kGrFb        = 0.618034f;  // feedback into the grain line, x K2
static const float    kGrOut       = 0.7071f;    // level into the repeats (-3 dB)
static const float    kCloudOverlap = 3.0f;      // Cloud: mean grains at once
static const float    kCloudAmp    = 8.0f / 9.0f;   // Cloud level (matches Cantor within 1 dB)

// --- Choir (3 voices on the repeats), Halo (2 voices on the dry), Wow
static const float    kChoirBaseMs = 13.0f, kChoirDepthMs = 3.0f, kChoirHz = 0.618034f;
static const float    kHaloBaseMs  = 7.0f,  kHaloDepthMs  = 2.0f;
static const float    kHaloRateRatio = 0.8f / 0.618034f;   // Halo voice 1 rate vs Choir
static const float    kChorusRateSpan = 8.0f;    // K5 spans rate / 8 .. rate x 8
static const float    kFxDepthFade = 0.25f;      // depth below which Choir / Halo fade out
static const float    kWowBaseMs   = 5.0f, kWowDepthMs = 1.3f, kWowHz = 0.5f;
static const float    kFlutDepthMs = 0.08f, kFlutHz = 5.8f;

// --- Tone, levels, Glue, limiter
static const float    kToneDb      = 9.6f;       // treble shelf on the repeats, dB (0 .. 12)
static const float    kToneA       = 0.15648f;   //   its corner: 1 - exp(-2 pi 1300 / 48000)
static const float    kInGainDefDb = 5.0f;       // input boost until set in level mode, dB
static const float    kInGainMaxDb = 21.0f;      // level mode K1 range 0 .. this, dB
static const float    kMixDead     = 0.02f;      // K3 end zones: exact dry only / wet only (0 .. 0.05)
static const float    kGlueDriveDb = 5.0f;       // fixed gain into the Glue, dB (sets how hard it works)
static const float    kLevelNoonDb = -12.0f;     // K6 at noon, dB (-12: noon ~ the bypassed guitar)
static const float    kLevelTopDb  = 12.0f;      // K6 full up, dB above noon (12: the old v1 loudness)
static const float    kGlueThrDb   = -17.8f;     // bus compressor threshold, dBFS (-30 .. -6)
static const float    kGlueRatio   = 2.72f;      //   ratio (1.5 .. 4)
static const float    kGlueAtkSec  = 0.013f, kGlueRelSec = 0.144f;
static const float    kGlueKneeDb  = 6.0f;
static const float    kGlueMakeRefDb = -12.0f, kGlueMakeShare = 0.75f;   // auto make-up
static const float    kLimThresh   = 0.8414f;    // limiter ceiling (-1.5 dBFS)
static const int      kLimLook     = 48;         // limiter lookahead, samples (1 ms)
static const float    kLimRelSec   = 0.150f;
static const float    kLimKnee     = 0.8913f;    // safety clipper knee (-1 dBFS)
static const float    kLimLedG     = 0.9441f;    // level mode: LED1 lights at 0.5 dB of limiting
static const float    kOnsetQuiet  = 0.005f, kOnsetLoud = 0.02f;   // LED1 beat restart levels

// =============================================================================
// SACRED NUMBERS  (change with intent)
// =============================================================================
static const int      kStages      = 7;                          // the days of creation
static const float    kCommaRatio  = 531441.0f / 524288.0f;      // Pythagorean comma
static const float    kFishNum     = 265.0f, kFishDen = 153.0f;  // Archimedes' sqrt 3; John 21:11
static const float    kPhi         = 1.6180339887f;              // divine proportion
static const float    kKepler      = 16.0f / 15.0f;              // Earth, Harmonices Mundi
static const uint32_t kAmicableA   = 220, kAmicableB = 284;      // amicable pair (samples)
static const int      kDriftEvery  = 6;                          // Augustine: first perfect number
static const int      kPrayerEvery = 28;                         //   and the second
static const int      kRosary      = 6;                          // boot recitations of the prayer
static const float    kGhostDb     = -72.0f;                     // amicable ghosts re the guitar
// Monochord: Delta of stage s = Delta x the s-th string length of the Pythagorean scale
static const float kStageRatio[kStages] = {1.0f, 8.0f / 9.0f, 64.0f / 81.0f, 3.0f / 4.0f,
                                           2.0f / 3.0f, 16.0f / 27.0f, 128.0f / 243.0f};
// Prayer jitter per section of the prayer (the section being said picks the target)
static const float    kJitT_ms     = 0.1f;    // Address:       repeat time, ms
static const float    kJitFish_ms  = 0.2f;    // Petitions 1-3: Fish tap, ms
static const float    kJitG_dB     = 0.05f;   // Petition 4:    feedback, dB
static const float    kJitD_frac   = 0.10f;   // Petition 5:    Delta depth, fraction
static const float    kJitPhase_deg = 3.0f;   // Petitions 6-7: drift phase, degrees
static const float    kJitGhost_dB = 1.0f;    // Doxology:      ghost level, dB
static const float    kJitTauSec   = 0.041f;  // jitter glide time constant, s
// Chi-Rho sigil: drawn every 33 s for 3 s at 18.3-21.7 kHz, -81.8 dBFS worst case
static const float    kSigilCycle  = 33.0f, kSigilDur = 3.0f;
static const float    kSigilAmpLine = 1.1e-5f, kSigilAmpStem = 3.4e-6f;

// =============================================================================
// THE PRAYER  (generated by gen_prayer.py: Matthew 6:9-13 + doxology, Koine Greek,
// isopsephy value of each letter, 0 = word boundary. 313 letters, sum 33826.)
// =============================================================================
static const uint16_t kPrayerSteps = 385;  // 313 letters + 72 word boundaries
static const uint16_t kPrayer[kPrayerSteps] = {
  80, 1, 300, 5, 100, 0, 8, 40, 800, 50, 0, 70, 0, 5, 50, 0,
  300, 70, 10, 200, 0, 70, 400, 100, 1, 50, 70, 10, 200, 0, 1, 3,
  10, 1, 200, 9, 8, 300, 800, 0, 300, 70, 0, 70, 50, 70, 40, 1,
  0, 200, 70, 400, 0, 5, 30, 9, 5, 300, 800, 0, 8, 0, 2, 1,
  200, 10, 30, 5, 10, 1, 0, 200, 70, 400, 0, 3, 5, 50, 8, 9,
  8, 300, 800, 0, 300, 70, 0, 9, 5, 30, 8, 40, 1, 0, 200, 70,
  400, 0, 800, 200, 0, 5, 50, 0, 70, 400, 100, 1, 50, 800, 0, 20,
  1, 10, 0, 5, 80, 10, 0, 3, 8, 200, 0, 300, 70, 50, 0, 1,
  100, 300, 70, 50, 0, 8, 40, 800, 50, 0, 300, 70, 50, 0, 5, 80,
  10, 70, 400, 200, 10, 70, 50, 0, 4, 70, 200, 0, 8, 40, 10, 50,
  0, 200, 8, 40, 5, 100, 70, 50, 0, 20, 1, 10, 0, 1, 500, 5,
  200, 0, 8, 40, 10, 50, 0, 300, 1, 0, 70, 500, 5, 10, 30, 8,
  40, 1, 300, 1, 0, 8, 40, 800, 50, 0, 800, 200, 0, 20, 1, 10,
  0, 8, 40, 5, 10, 200, 0, 1, 500, 8, 20, 1, 40, 5, 50, 0,
  300, 70, 10, 200, 0, 70, 500, 5, 10, 30, 5, 300, 1, 10, 200, 0,
  8, 40, 800, 50, 0, 20, 1, 10, 0, 40, 8, 0, 5, 10, 200, 5,
  50, 5, 3, 20, 8, 200, 0, 8, 40, 1, 200, 0, 5, 10, 200, 0,
  80, 5, 10, 100, 1, 200, 40, 70, 50, 0, 1, 30, 30, 1, 0, 100,
  400, 200, 1, 10, 0, 8, 40, 1, 200, 0, 1, 80, 70, 0, 300, 70,
  400, 0, 80, 70, 50, 8, 100, 70, 400, 0, 70, 300, 10, 0, 200, 70,
  400, 0, 5, 200, 300, 10, 50, 0, 8, 0, 2, 1, 200, 10, 30, 5,
  10, 1, 0, 20, 1, 10, 0, 8, 0, 4, 400, 50, 1, 40, 10, 200,
  0, 20, 1, 10, 0, 8, 0, 4, 70, 60, 1, 0, 5, 10, 200, 0,
  300, 70, 400, 200, 0, 1, 10, 800, 50, 1, 200, 0, 1, 40, 8, 50,
  0,
};
// Section starts (step index): Address, Petitions 1-3, Petition 4, Petition 5, Petitions 6-7, Doxology
static const uint16_t kSectionStart[6] = {0, 30, 123, 169, 245, 314};

// =============================================================================
// PINS (PedalPCB Terrarium): TerrariumDuino.h, pasted in
// =============================================================================
// BEGIN EMBEDDED TERRARIUM HARDWARE SUPPORT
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
// END EMBEDDED TERRARIUM HARDWARE SUPPORT
static Terrarium terrarium;

// =============================================================================
// BUFFERS  (prime lengths, sized at compile time)
// =============================================================================
constexpr bool mmIsPrime(uint32_t n) {
  if (n < 2) return false;
  for (uint32_t d = 2; d * d <= n; ++d) if (n % d == 0) return false;
  return true;
}
constexpr uint32_t mmNextPrime(uint32_t n) { while (!mmIsPrime(n)) ++n; return n; }
// Worst-case drift depth: f1 = 0.05 Hz, Kepler ratio, +10 % prayer jitter.
constexpr double kDMaxSec   = ((1.0 - 524288.0 / 531441.0) / 7.0)
                              / (3.14159265358979 * 0.05 * (1.0 + 16.0 / 15.0)) * 1.10;
constexpr uint32_t kGuard   = 8;   // Hermite neighbours + rounding margin
constexpr uint32_t kLenMinN = (uint32_t)(1.2 * 48000.0 + 0.0001 * 48000.0
                              + (0.007 + kDMaxSec) * 48000.0) + 1 + kGuard;
constexpr uint32_t kLenMin1 = (uint32_t)(1.2 * 48000.0 * 265.0 / 153.0 + 0.0002 * 48000.0) + 1 + kGuard;
constexpr uint32_t kLenN    = mmNextPrime(kLenMinN);                                  // stages 2..7
constexpr uint32_t kLen1    = mmNextPrime(kLenMin1 > kLenMinN ? kLenMin1 : kLenMinN); // stage 1 + Fish
constexpr uint32_t kLenG    = mmNextPrime((uint32_t)(1.2 * 48000.0 / 1.6180339887) + 1 + kGuard + 96);
constexpr uint32_t kLenGr   = mmNextPrime((uint32_t)(1.2 * 48000.0 * 265.0 / 153.0 + 3.0 * 0.378 * 48000.0) + 600 + kGuard);
static_assert(mmIsPrime(kLenN) && mmIsPrime(kLen1) && mmIsPrime(kLenG) && mmIsPrime(kLenGr), "buffers must be prime");

static float DSY_SDRAM_BSS gBuf1[kLen1];                // stage 1 (also read by the Fish tap)
static float DSY_SDRAM_BSS gBufN[kStages - 1][kLenN];   // stages 2..7
static float DSY_SDRAM_BSS gBufG[kLenG];                // Golden line
static float DSY_SDRAM_BSS gBufGr[kLenGr];              // grain line

static const uint32_t kApRing    = 1024;   // all-pass history per stage (Delta max 10.3 ms)
static const uint32_t kFxRing    = 2048;   // Choir / Wow / Halo rings
static const uint32_t kXRing     = 4096;   // input history (ghosts, silence detector)
static const uint32_t kGhostRing = 4096;   // precomputed sigil samples
static const int      kGrQueue   = 16;     // grain starts waiting for the callback

// =============================================================================
// SHARED STATE: loop() publishes one BlockParams per block, the callback plays it
// =============================================================================
static const float kPi = 3.14159265358979f, kTwoPi = 6.28318530717959f;

struct BlockParams {
  float T0, T1;        // repeat time of read heads 0 and 1, samples (B read = T + D)
  float xf;            // weight of head 1 (0 or 1 when settled; time changes crossfade)
  float D;             // Delta, samples
  float Tf0, Tf1;      // Fish read on stage 1, per head, samples
  float g;             // feedback
  float wB;            // bloom weight (0.5 normal, 0 frozen)
  float inGain;        // input into the lines (1 normal, 0 frozen)
  float lpByp;         // loop filters bypassed (1 frozen)
  float J;             // Jubilee gain
  float m[kStages];    // stage output weights (days, Sabbath)
  float fish;          // Fish level
  float dry, wet;      // mix
  float inG, level;    // input gain, K6 output level
  float choirW, haloW; // Choir / Halo weights (K4 fade)
  float chD[3];        // Choir voice delays, samples
  float haD[2];        // Halo voice delays, samples
  float woD;           // Wow delay, samples
  float gT0, gT1;      // Golden delay per head, samples
  float goFb, grFb;    // Golden and grain line feedback
  float gA, gB;        // amicable ghost gains
};
static BlockParams gPub[2];
static volatile int gPubIdx = 0;
static BlockParams gPrev;                 // callback-owned: last block's endpoint

// grain starts: loop() decides when and what, the callback only plays
struct GrainCmd   { float d0, rate, amp; uint32_t len, fi, fo; uint8_t type; };   // type 0 Hann, 1 slice
struct GrainVoice { float d, rate, amp, ph, phInc; uint32_t n, len, fi, fo; uint8_t type; bool on; };
static GrainCmd   gGrQ[kGrQueue];
static volatile uint32_t gGrQw = 0, gGrQr = 0;   // starts queued / taken (monotonic)

static float    gX[kXRing];               // raw input history
static volatile uint32_t gXw = 0;         // samples written (monotonic)
static float    gGhost[kGhostRing];       // sigil samples, filled ahead by loop()
static volatile uint32_t gGhostR = 0, gGhostW = 0;
static volatile uint32_t gBlocks = 0;     // audio blocks completed
static volatile float gInPeak = 0.0f;     // level mode input meter (loop() resets)
static volatile float gWetPeak = 0.0f;    // repeats peak (automatic Jubilee waits for it)
static volatile float gLimMinG = 1.0f;    // deepest limiting (level mode LED)

// =============================================================================
// DSP HELPERS
// =============================================================================
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline float dbToLin(float db) { return powf(10.0f, db * 0.05f); }
static inline float coefHz(float hz) { return 1.0f - expf(-kTwoPi * hz / kSR); }   // one-pole

// 4-point Hermite read of u(t - d), d >= 2 samples
static inline float readHermite(const float* buf, uint32_t len, uint32_t w, float d) {
  uint32_t n = (uint32_t)d;
  float f = d - (float)n;
  uint32_t i0 = (w >= n) ? (w - n) : (w + len - n);
  uint32_t im1 = (i0 + 1 < len) ? i0 + 1 : i0 + 1 - len;
  uint32_t i1 = (i0 >= 1) ? i0 - 1 : i0 + len - 1;
  uint32_t i2 = (i1 >= 1) ? i1 - 1 : i1 + len - 1;
  float xm1 = buf[im1], x0 = buf[i0], x1 = buf[i1], x2 = buf[i2];
  float c1 = 0.5f * (x1 - xm1);
  float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
  float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
  return ((c3 * f + c2) * f + c1) * f + x0;
}

// identity below -1 dBFS, tanh knee above, ceiling 0 dBFS
static inline float softLimit(float v) {
  const float a = fabsf(v);
  if (a <= kLimKnee) return v;
  return copysignf(kLimKnee + (1.0f - kLimKnee) * tanhf((a - kLimKnee) / (1.0f - kLimKnee)), v);
}

// trapezoidal one-pole low-pass (crossover building block)
static inline float tptLp(float x, float& s, float G) { const float v = (x - s) * G, y = v + s; s = y + v; return y; }

// 2nd-order Butterworth high-pass
struct HP2 {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  void design(float hz) {
    const float w = kTwoPi * hz / kSR, c = cosf(w), al = sinf(w) * 0.70710678f, a0 = 1.0f + al;
    b0 = (1.0f + c) * 0.5f / a0; b1 = -(1.0f + c) / a0; b2 = b0; a1 = -2.0f * c / a0; a2 = (1.0f - al) / a0;
    z1 = z2 = 0.0f;
  }
  inline float tick(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// =============================================================================
// MODULES  (callback-owned state, in signal-flow order)
// =============================================================================
// [1] input low-cut
static HP2 gHpIn;

// [3] the ring: write positions, all-pass histories, hand-over low-cuts, loop wrap filters
static uint32_t gW1 = 0, gWN = 0;
static float    gApRing[kStages][kApRing];
static uint32_t gApW = 0;
static float    gStA = 0.0f, gStLp[kStages];       // stage low-cut (one-pole low part, subtracted)
static float    gLp = 0.0f;                        // wrap darkening
static float    gHpLoopA = 0.0f, gHpLoopS = 0.0f;  // wrap low-cut
static float    gXoG = 0.0f, gXoA[2], gXoB[2];     // bass-from-A crossover

// [5] Golden line
static uint32_t gGw = 0;
static float    gGoldLp = 0.0f;

// [6] grain delays
static GrainVoice gGrV[kGrVoices];
static uint32_t   gGrW = 0;
static float      gGrLp = 0.0f, gGrHp = 0.0f, gGrHpA = 0.0f;
static float      gHann[1025];

// [2] Halo, [7] Choir, [8] Wow: short modulated rings
static float    gChRing[kFxRing], gWoRing[kFxRing], gHaRing[kFxRing];
static uint32_t gFxW = 0;
static float    gFxA = 0.0f, gChLp = 0.0f, gHaLp = 0.0f;   // low part of what Choir / Halo add

// [9] repeats low-cut, [10] Tone
static HP2   gHpWet;
static float gTone = 0.0f;
static float gToneG = 1.0f;

// [13] Glue: feed-forward bus compressor
static float gGlueDrive = 1.0f, gGlueThr = 0.0f, gGlueSlope = 0.0f, gGlueMake = 0.0f;   // set in setup()
static float gGlueEnv = 0.0f, gGlueA = 0.0f, gGlueR = 0.0f, gGlueG = 1.0f, gGlueInc = 0.0f;
static inline float glueGr(float lvl, float thr, float slope) {   // gain change, dB (<= 0), soft knee
  const float d = lvl - thr, h = 0.5f * kGlueKneeDb;
  if (d <= -h) return 0.0f;
  if (d >= h) return slope * d;
  return slope * (d + h) * (d + h) / (2.0f * kGlueKneeDb);
}
static inline float glueTick(float v, int i) {
  gGlueEnv += ((fabsf(v) > gGlueEnv) ? gGlueA : gGlueR) * (fabsf(v) - gGlueEnv);
  if ((i & 15) == 0) {                             // the curve every 16 samples, ramped between
    const float grd = glueGr(20.0f * log10f(gGlueEnv + 1e-9f), gGlueThr, gGlueSlope);
    gGlueInc = (powf(10.0f, 0.05f * (grd + gGlueMake)) - gGlueG) * (1.0f / 16.0f);
  }
  gGlueG += gGlueInc;
  return v * (1.0f + (gGlueG - 1.0f));
}

// [14] 1 ms lookahead peak limiter (sliding-minimum gain)
static float    gLimD[64];
static float    gLimQv[64]; static uint32_t gLimQi[64];
static uint32_t gLimHead = 0, gLimTail = 0, gLimN = 0;
static float    gLimG = 1.0f, gLimAtk = 0.0f, gLimRel = 0.0f;
static inline float limiterTick(float v) {
  const uint32_t n = gLimN++;
  const float pk = fmaxf(fabsf(v), fabsf(v));
  const float tg = (pk > kLimThresh) ? kLimThresh / pk : 1.0f;
  while (gLimTail != gLimHead && gLimQv[(gLimTail - 1) & 63] >= tg) --gLimTail;
  gLimQv[gLimTail & 63] = tg; gLimQi[gLimTail & 63] = n; ++gLimTail;
  while (n - gLimQi[gLimHead & 63] > (uint32_t)kLimLook) ++gLimHead;
  const float gmin = gLimQv[gLimHead & 63];
  gLimG += ((gmin < gLimG) ? gLimAtk : gLimRel) * (gmin - gLimG);
  if (gLimG < gLimMinG) gLimMinG = gLimG;
  gLimD[n & 63] = v;
  return gLimD[(n - (uint32_t)kLimLook) & 63] * gLimG;
}

// =============================================================================
// AUDIO: reads taps, interpolates, mixes, writes. Nothing else.
// =============================================================================
void AudioCallback(float** in, float** out, size_t size) {
  terrarium.Process();                           // debounce switches, smooth knobs
  const BlockParams& P = gPub[gPubIdx];
  const BlockParams Q = gPrev;
  const float inv = 1.0f / (float)size;
  // settled (one head at weight 1): one read per tap; crossfading: both heads
  const bool settled = (Q.xf == P.xf) && (P.xf == 0.0f || P.xf == 1.0f);
  const int  hs = (P.xf == 1.0f) ? 1 : 0;
  const float QT = hs ? Q.T1 : Q.T0, PT = hs ? P.T1 : P.T0;
  const float QF = hs ? Q.Tf1 : Q.Tf0, PF = hs ? P.Tf1 : P.Tf0;
  // grain starts queued by loop() take a free voice (none free: skipped)
  while (gGrQr != gGrQw) {
    const GrainCmd& c = gGrQ[gGrQr & (kGrQueue - 1)];
    for (int k = 0; k < kGrVoices; ++k) if (!gGrV[k].on) {
      GrainVoice& v = gGrV[k];
      v.d = c.d0; v.rate = c.rate; v.amp = c.amp; v.n = 0; v.len = c.len; v.fi = c.fi; v.fo = c.fo;
      v.type = c.type; v.ph = 0.0f; v.phInc = 1024.0f / (float)c.len; v.on = true;
      break;
    }
    gGrQr = gGrQr + 1;
  }
  const bool  hold  = (P.inGain == 0.0f && Q.inGain == 0.0f);   // Kyrie: the grain line stands still
  const float grAdv = hold ? 0.0f : 1.0f;

  for (size_t i = 0; i < size; ++i) {
    const float t = (float)(i + 1) * inv;
    const float D  = lerpf(Q.D, P.D, t);
    const float g  = lerpf(Q.g, P.g, t);
    const float wB = lerpf(Q.wB, P.wB, t);
    const float J  = lerpf(Q.J, P.J, t);
    const float inGain = lerpf(Q.inGain, P.inGain, t);
    const float lpByp  = lerpf(Q.lpByp, P.lpByp, t);
    const float inG = lerpf(Q.inG, P.inG, t);

    // [1] input: raw history for the ghosts and silence detector; boosted and low-cut for the rest
    const float xr = in[0][i];
    const float x  = inG * gHpIn.tick(xr);
    const uint32_t xw = gXw;
    gX[xw & (kXRing - 1)] = xr;
    if (fabsf(x) > gInPeak) gInPeak = fabsf(x);

    // [3] the ring: every stage reads A at T and B at T + Delta x its monochord length
    float A[kStages], B[kStages], y[kStages], Ds[kStages];
    for (int s = 0; s < kStages; ++s) Ds[s] = D * kStageRatio[s];
    float fish;
    if (settled) {
      const float T = lerpf(QT, PT, t);
      A[0] = readHermite(gBuf1, kLen1, gW1, T);
      B[0] = readHermite(gBuf1, kLen1, gW1, T + Ds[0]);
      for (int s = 1; s < kStages; ++s) {
        A[s] = readHermite(gBufN[s - 1], kLenN, gWN, T);
        B[s] = readHermite(gBufN[s - 1], kLenN, gWN, T + Ds[s]);
      }
      fish = readHermite(gBuf1, kLen1, gW1, lerpf(QF, PF, t));
    } else {                                       // time change: crossfade the two heads
      const float w = lerpf(Q.xf, P.xf, t);
      const float T0 = lerpf(Q.T0, P.T0, t), T1 = lerpf(Q.T1, P.T1, t);
      const float a0 = readHermite(gBuf1, kLen1, gW1, T0), a1 = readHermite(gBuf1, kLen1, gW1, T1);
      const float b0 = readHermite(gBuf1, kLen1, gW1, T0 + Ds[0]), b1 = readHermite(gBuf1, kLen1, gW1, T1 + Ds[0]);
      A[0] = a0 + w * (a1 - a0); B[0] = b0 + w * (b1 - b0);
      for (int s = 1; s < kStages; ++s) {
        const float c0 = readHermite(gBufN[s - 1], kLenN, gWN, T0), c1 = readHermite(gBufN[s - 1], kLenN, gWN, T1);
        const float d0 = readHermite(gBufN[s - 1], kLenN, gWN, T0 + Ds[s]), d1 = readHermite(gBufN[s - 1], kLenN, gWN, T1 + Ds[s]);
        A[s] = c0 + w * (c1 - c0); B[s] = d0 + w * (d1 - d0);
      }
      const float f0 = readHermite(gBuf1, kLen1, gW1, lerpf(Q.Tf0, P.Tf0, t));
      const float f1 = readHermite(gBuf1, kLen1, gW1, lerpf(Q.Tf1, P.Tf1, t));
      fish = f0 + w * (f1 - f0);
    }
    //     all-pass bloom y = -c A + B + c y(t - Delta): copies at kT + j Delta, every frequency at full level
    float sumA = 0.0f, sumB = 0.0f;
    for (int s = 0; s < kStages; ++s) {
      const float ap = B[s] - kApC * A[s] + kApC * J * readHermite(gApRing[s], kApRing, gApW, Ds[s]);
      gApRing[s][gApW] = ap;
      y[s] = A[s] + 2.0f * wB * (ap - A[s]);       // frozen (wB = 0): y = A exactly
      const float m = lerpf(Q.m[s], P.m[s], t);
      sumA += m * A[s];
      sumB += m * B[s];
    }
    gApW = (gApW + 1) & (kApRing - 1);
    //     every hand-over loses a little bottom (bypassed while frozen)
    for (int s = 0; s < kStages; ++s) { gStLp[s] += gStA * (y[s] - gStLp[s]); y[s] -= (1.0f - lpByp) * gStLp[s]; }
    //     loop wrap: darken, low-cut, feed stage 1; each stage feeds the next
    gLp += kLpA * (y[kStages - 1] - gLp);
    gHpLoopS += gHpLoopA * (gLp - gHpLoopS);
    const float wrap = y[kStages - 1] + (1.0f - lpByp) * ((gLp - gHpLoopS) - y[kStages - 1]);
    gBuf1[gW1] = (inGain * x + g * wrap) * J;
    for (int s = 1; s < kStages; ++s) gBufN[s - 1][gWN] = g * y[s - 1] * J;
    gW1 = (gW1 + 1 < kLen1) ? gW1 + 1 : 0;
    gWN = (gWN + 1 < kLenN) ? gWN + 1 : 0;
    gXw = xw + 1;
    //     repeats = the A and B sums; below kBloomHz both carry A only, so the bass never combs
    float L = sumA * J, R = sumB * J;
    {
      const float a1 = tptLp(L, gXoA[0], gXoG), a2 = tptLp(a1, gXoA[1], gXoG);
      const float b1 = tptLp(R, gXoB[0], gXoG), b2 = tptLp(b1, gXoB[1], gXoG);
      R = a2 - (R - 2.0f * b1 + b2);
      L = a2 - (L - 2.0f * a1 + a2);
    }
    // [4] Fish: the centre voice at T x 265/153 (never enters the loop)
    float wet = 0.5f * (L + R) + lerpf(Q.fish, P.fish, t) * fish * J;

    // [5] Golden line at T / phi: same two heads, so a time change never bends its pitch
    {
      float gy;
      if (settled) gy = readHermite(gBufG, kLenG, gGw, hs ? lerpf(Q.gT1, P.gT1, t) : lerpf(Q.gT0, P.gT0, t));
      else {
        const float g0 = readHermite(gBufG, kLenG, gGw, lerpf(Q.gT0, P.gT0, t)), g1 = readHermite(gBufG, kLenG, gGw, lerpf(Q.gT1, P.gT1, t));
        gy = g0 + lerpf(Q.xf, P.xf, t) * (g1 - g0);
      }
      gGoldLp += kGoldLpA * (gy - gGoldLp);
      gBufG[gGw] = (inGain * x + lerpf(Q.goFb, P.goFb, t) * gGoldLp) * J;
      gGw = (gGw + 1 < kLenG) ? gGw + 1 : 0;
      wet += kGoldOut * gy;
    }

    // [6] grain delay: play the sounding grains, feed the grain line
    {
      float gs = 0.0f;
      for (int k = 0; k < kGrVoices; ++k) {
        GrainVoice& v = gGrV[k];
        if (!v.on) continue;
        float env;
        if (v.type == 0) {                         // Hann, from the table
          uint32_t hi = (uint32_t)v.ph; if (hi > 1023) hi = 1023;
          env = gHann[hi] + (v.ph - (float)hi) * (gHann[hi + 1] - gHann[hi]);
          v.ph += v.phInc;
        } else {                                   // slice: flat with faded edges
          env = 1.0f;
          if (v.n < v.fi) env = (float)v.n / (float)v.fi;
          const uint32_t rem = v.len - v.n;
          if (rem < v.fo) env = fminf(env, (float)rem / (float)v.fo);
        }
        gs += v.amp * env * readHermite(gBufGr, kLenGr, gGrW, v.d);
        v.d += grAdv - v.rate;                     // rate > 0 forward, < 0 backwards
        if (v.d < 4.0f) v.d += (float)(kLenGr - 8); else if (v.d > (float)(kLenGr - 4)) v.d -= (float)(kLenGr - 8);
        if (++v.n >= v.len) v.on = false;
      }
      if (!hold) {
        gGrLp += kGoldLpA * (gs - gGrLp);
        gGrHp += gGrHpA * (gGrLp - gGrHp);
        gBufGr[gGrW] = (inGain * x + softLimit(lerpf(Q.grFb, P.grFb, t) * (gGrLp - gGrHp))) * J;
        gGrW = (gGrW + 1 < kLenGr) ? gGrW + 1 : 0;
      }
      wet += kGrOut * gs * J;
    }

    const uint32_t fw = gFxW;
    // [7] Choir: three modulated copies around 13 ms, added above kFxHpHz only
    {
      const float cw = lerpf(Q.choirW, P.choirW, t);
      gChRing[fw] = wet;
      if (cw > 0.0f) {
        float v = wet;
        for (int k = 0; k < 3; ++k) v += readHermite(gChRing, kFxRing, fw, lerpf(Q.chD[k], P.chD[k], t));
        float dv = 0.5f * v - wet;
        gChLp += gFxA * (dv - gChLp); dv -= gChLp;
        wet += cw * dv;
      }
    }
    // [8] Wow: one read swaying 5 ms +/- wow and flutter
    gWoRing[fw] = wet;
    wet = readHermite(gWoRing, kFxRing, fw, lerpf(Q.woD, P.woD, t));
    // [2] Halo: two-voice chorus on the dry signal, added above kFxHpHz only
    float dry = x;
    {
      const float hw = lerpf(Q.haloW, P.haloW, t);
      gHaRing[fw] = x;
      if (hw > 0.0f) {
        const float v = x + readHermite(gHaRing, kFxRing, fw, lerpf(Q.haD[0], P.haD[0], t))
                          + readHermite(gHaRing, kFxRing, fw, lerpf(Q.haD[1], P.haD[1], t));
        float dv = 0.57735f * v - x;
        gHaLp += gFxA * (dv - gHaLp); dv -= gHaLp;
        dry += hw * dv;
      }
    }
    gFxW = (fw + 1) & (kFxRing - 1);
    // [9] repeats low-cut, [10] Tone (treble shelf)
    wet = gHpWet.tick(wet);
    if (fabsf(wet) > gWetPeak) gWetPeak = fabsf(wet);
    gTone += kToneA * (wet - gTone);
    wet = gTone + gToneG * (wet - gTone);

    // [11] amicable ghosts: the input 220 and 284 samples back, each shaped by the other
    const float ga = gX[(xw - kAmicableA) & (kXRing - 1)];
    const float gb = gX[(xw - kAmicableB) & (kXRing - 1)];
    const float amic = (lerpf(Q.gA, P.gA, t) * ga + lerpf(Q.gB, P.gB, t) * gb) * inG;
    // [12] mix into the Glue
    float o = glueTick(gGlueDrive * (lerpf(Q.dry, P.dry, t) * dry + lerpf(Q.wet, P.wet, t) * wet + amic), (int)i);
    // [13] Level, [14] limiter
    o = limiterTick(o * lerpf(Q.level, P.level, t));
    // [15] Chi-Rho sigil (absolute level, after every gain)
    float sigil = 0.0f;
    const uint32_t gr = gGhostR;
    if (gr != gGhostW) { sigil = gGhost[gr & (kGhostRing - 1)]; gGhostR = gr + 1; }
    // [16] safety clip; the Terrarium is mono
    out[0][i] = softLimit(o + sigil);
    out[1][i] = out[0][i];
  }
  gPrev = P;
  gBlocks = gBlocks + 1;
}

// =============================================================================
// CONTROL: everything below runs in loop(), one control block per audio block
// =============================================================================
struct Edge {                       // press / release of a (debounced) footswitch
  bool state = false;
  bool update(bool now) { const bool changed = now != state; state = now; return changed; }
};
struct Ramp {                      // fixed-length glide (linear, or smoothstep)
  float cur = 0.0f, start = 0.0f, target = 0.0f; int n = 0, i = 0; bool smooth = false;
  void set(float tgt, int blocks) { start = cur; target = tgt; n = blocks; i = 0; if (blocks <= 0) cur = tgt; }
  void tick() {
    if (i < n) {
      ++i; float u = (float)i / (float)n; if (smooth) u = u * u * (3.0f - 2.0f * u);
      cur = (i >= n) ? target : start + (target - start) * u;
    }
  }
};
struct Glide2 {                    // critically damped 2-pole glide, lands exactly
  float cur = 0.0f, mid = 0.0f, target = 0.0f;
  void set(float tgt) { target = tgt; }
  void tick(float a) {
    mid += a * (target - mid); cur += a * (mid - cur);
    if (fabsf(cur - target) < 1e-7f && fabsf(mid - target) < 1e-7f) cur = mid = target;
  }
};
enum JubState { JUB_IDLE, JUB_FADE, JUB_CLEAR, JUB_HOLD, JUB_RESTORE };

struct Control {
  // controls
  float knob[6] = {0, 0, 0, 0, 0, 0};
  bool  sw[4] = {false, false, false, false};
  Edge  fsA, fsB;
  // repeat time: two read heads; a change of T crossfades to the other head
  float Th[2] = {14400.0f, 14400.0f};
  int   act = 0;
  Ramp  xf;
  int   xfState = 0;                    // 0 settled, 1 silent head moved, 2 fading
  bool  tapActive = false; float tapT = 0.3f, tapKnobRef = 0.0f;
  float k1Held = 0.0f;
  uint32_t lastTapBlock = 0; bool haveTap = false;
  uint32_t pressBlock = 0; bool pressing = false;
  // Kyrie freeze
  bool  frozen = false; Ramp freezeW; float Tfreeze = 0.0f;
  // Delta drift
  double ph1 = 0.0, ph2 = 0.0;
  float ph1Boot = 0.0f, ph2Boot = 0.0f;
  float knotPrev = 0.0f, knotNext = 0.0f;
  float D = 0.0f;
  // prayer
  uint32_t key = 0; uint16_t step = 0; float jitter = 0.0f;
  Glide2 jit[6];                        // T, Fish, g, Delta, phase, ghosts
  int   section = 0;
  uint32_t wordLedUntil = 0;
  // Sabbath and days
  Ramp  sabbath;
  float dayW[kStages];
  // Jubilee
  JubState jub = JUB_IDLE; Ramp jubG; uint32_t clearPos = 0; int jubHold = 0;
  uint32_t silentSamples = 0; bool silentFired = false;
  // ghosts
  float envA = 0.0f, envB = 0.0f;
  uint64_t ghostN = 0;
  double sigPh[16];
  // LEDs
  double beatPhase = 0.0; uint32_t beatCount = 0, quietBlocks = 0;
  uint32_t blocksDone = 0;
  uint32_t sessionCount = 0, sessionRoot = 0;
  // level staging
  float inDb = kInGainDefDb;
  bool  levelMode = false, levelArmed = false;
  float levelK1 = 0.0f;
  uint32_t clipUntil = 0;
  // effect LFOs
  double chPh = 0.0, haPh1 = 0.0, haPh2 = 0.0, woPh = 0.0, flPh = 0.0;
  // grain delays
  int      grEng = 0;                   // 0 none, 1 Cantor, 2 Cloud, 3 Litany
  uint32_t grKey = 1, grCount = 0;
  uint32_t grNext = 0;
  double   grAcc = 0.0;
};
static Control C;
static inline float Tnow() { return C.Th[C.act] / kSR; }
static inline float fbTaper(float k) { const float u = 1.0f - k; return kGMax * (1.0f - u * u); }
static uint32_t digitalRoot(uint32_t n) { return n == 0 ? 0 : 1 + (n - 1) % 9; }
static inline double wrapPhase(double ph) { return (ph > 6.28318530717959) ? ph - 6.28318530717959 : ph; }

// ---- Lord's Prayer key schedule -------------------------------------------------
static inline uint32_t keyStep(uint32_t state, uint16_t letterValue) {
  state ^= (uint32_t)letterValue * 0x9E3779B9u;              // fold the letter in
  state ^= state << 13; state ^= state >> 17; state ^= state << 5;   // xorshift32
  return state;
}
static inline float keyJitter(uint32_t state) {
  return ((float)(state >> 8) * (1.0f / 16777216.0f)) * 2.0f - 1.0f;   // -1..+1
}
static int sectionOf(uint16_t step) {
  int s = 0;
  for (int i = 0; i < 6; ++i) if (step >= kSectionStart[i]) s = i;
  return s;
}

// ---- Session counter and level settings in QSPI flash ---------------------------
struct BootRecord { uint32_t magic; uint32_t count; int32_t inDb10, spare; };   // input gain in 0.1 dB
static const uint32_t kBootMagicV1 = 0x4D4D3333u;   // "MM33": count only (earlier builds)
static const uint32_t kBootMagic   = 0x4D4D3334u;   // "MM34": count + input gain
static const uint32_t kBootOffset  = 0x007F0000u;   // last 64 KB of the 8 MB chip
static daisy::QSPIHandle gQspi;
static BootRecord gRec;
static void recordWrite() {
  gQspi.Erase(kBootOffset, kBootOffset + sizeof(gRec));
  gQspi.Write(kBootOffset, sizeof(gRec), (uint8_t*)&gRec);
}
static uint32_t bootCounterIncrement() {
  daisy::QSPIHandle::Config cfg;
  cfg.device = daisy::QSPIHandle::Config::Device::IS25LP064A;
  cfg.mode   = daisy::QSPIHandle::Config::Mode::MEMORY_MAPPED;
  cfg.pin_config.io0 = {DSY_GPIOF, 8};
  cfg.pin_config.io1 = {DSY_GPIOF, 9};
  cfg.pin_config.io2 = {DSY_GPIOF, 7};
  cfg.pin_config.io3 = {DSY_GPIOF, 6};
  cfg.pin_config.clk = {DSY_GPIOF, 10};
  cfg.pin_config.ncs = {DSY_GPIOG, 6};
  gRec.magic = kBootMagic; gRec.count = 0;
  gRec.inDb10 = (int32_t)lrintf(kInGainDefDb * 10.0f); gRec.spare = 0;
  if (gQspi.Init(cfg) != daisy::QSPIHandle::OK) return 1;
  BootRecord r;
  memcpy(&r, gQspi.GetData(kBootOffset), sizeof(r));
  if (r.magic == kBootMagic) {
    gRec = r;
    if (gRec.inDb10 < 0 || gRec.inDb10 > (int32_t)(kInGainMaxDb * 10.0f)) gRec.inDb10 = (int32_t)lrintf(kInGainDefDb * 10.0f);
  } else if (r.magic == kBootMagicV1) gRec.count = r.count;
  gRec.magic = kBootMagic; gRec.count += 1;
  recordWrite();
  return gRec.count;
}

// ---- Chi-Rho sigil, computed ahead into a ring -----------------------------------
static inline float smoothEdge(float t, float t0, float t1, float edge) {
  if (t <= t0 || t >= t1) return 0.0f;
  float e = 1.0f;
  if (t < t0 + edge) e = 0.5f - 0.5f * cosf(kPi * (t - t0) / edge);
  else if (t > t1 - edge) e = 0.5f - 0.5f * cosf(kPi * (t1 - t) / edge);
  return e;
}
// frequency (Hz) and amplitude of sigil oscillator o at t seconds into the drawing
static void sigilOsc(int o, float t, float& f, float& a) {
  f = 20000.0f; a = 0.0f;
  if (o < 2) {                                   // Chi: two crossing diagonals
    const float t0 = 0.20f, t1 = 2.80f, u = (t - t0) / (t1 - t0);
    f = (o == 0) ? 18300.0f + 3400.0f * u : 21700.0f - 3400.0f * u;
    a = kSigilAmpLine * smoothEdge(t, t0, t1, 0.13f);
  } else if (o < 4) {                            // Rho bowl: upper and lower half-ellipse
    const float t0 = 1.50f, b = 0.444f, fc = 21100.0f, ax = 610.0f;
    float v = (t - t0) / b; if (v < 0.0f) v = 0.0f; if (v > 1.0f) v = 1.0f;
    const float h = ax * sqrtf(fmaxf(0.0f, 1.0f - v * v));
    f = (o == 2) ? fc + h : fc - h;
    a = kSigilAmpLine * smoothEdge(t, t0 - 0.021f, t0 + b + 0.021f, 0.041f);
  } else {                                       // Rho stem: 11 partials, 317 Hz apart, 100 ms
    f = 20000.0f + 317.0f * (float)(o - 9);
    const float tc = 1.50f;
    if (fabsf(t - tc) < 0.05f) a = kSigilAmpStem * (0.5f + 0.5f * cosf(kPi * (t - tc) / 0.05f));
  }
}
static void sigilFill(float ghostGain) {
  const uint32_t cycle = (uint32_t)(kSigilCycle * kSR);
  const uint32_t draw = (uint32_t)(kSigilDur * kSR);
  while (gGhostW - gGhostR < kGhostRing / 2) {
    const uint64_t n = C.ghostN;
    float s = 0.0f;
    const uint32_t nc = (uint32_t)(n % cycle);
    if (nc < draw) {
      const float t = (float)nc / kSR;
      for (int o = 0; o < 15; ++o) {
        float f, a; sigilOsc(o, t, f, a);
        if (a <= 0.0f) continue;
        C.sigPh[o] += (double)f / (double)kSR;
        if (C.sigPh[o] >= 1.0) C.sigPh[o] -= 1.0;
        s += a * sinf(kTwoPi * (float)C.sigPh[o]);
      }
    }
    gGhost[gGhostW & (kGhostRing - 1)] = s * ghostGain;
    gGhostW = gGhostW + 1;
    C.ghostN = n + 1;
  }
}

// ---- Jubilee: fade out, empty every line, return the drift to its origin, fade in --
static void jubileeTrigger() {
  if (C.jub != JUB_IDLE || C.frozen) return;
  const int fadeBlocks = (int)fmaxf(21.0f, Tnow() * 830.0f - 31.0f);   // fade + clear within one T
  C.jub = JUB_FADE; C.jubG.set(0.0f, fadeBlocks); C.clearPos = 0;
}
static void jubileeTick() {
  const uint32_t kChunk = 16381;                 // floats cleared per pass
  const uint32_t nN = (kStages - 1) * kLenN, total = kLen1 + nN + kLenG + kLenGr;
  switch (C.jub) {
    case JUB_IDLE: break;
    case JUB_FADE: C.jubG.tick(); if (C.jubG.i >= C.jubG.n) C.jub = JUB_CLEAR; break;
    case JUB_CLEAR: {
      uint32_t end = C.clearPos + kChunk; if (end > total) end = total;
      for (uint32_t i = C.clearPos; i < end; ++i) {
        if (i < kLen1) gBuf1[i] = 0.0f;
        else if (i < kLen1 + nN) { const uint32_t k = i - kLen1; gBufN[k / kLenN][k % kLenN] = 0.0f; }
        else if (i < kLen1 + nN + kLenG) gBufG[i - kLen1 - nN] = 0.0f;
        else gBufGr[i - kLen1 - nN - kLenG] = 0.0f;
      }
      C.clearPos = end;
      if (end >= total) {
        C.ph1 = C.ph1Boot; C.ph2 = C.ph2Boot;
        C.jub = JUB_HOLD; C.jubHold = 13;        // let the all-pass histories run empty
        C.beatPhase = 0.0; C.beatCount = 0;
      }
    } break;
    case JUB_HOLD:
      if (--C.jubHold <= 0) {
        memset(gStLp, 0, sizeof(gStLp));
        C.jub = JUB_RESTORE; C.jubG.set(1.0f, 53);
      }
      break;
    case JUB_RESTORE: C.jubG.tick(); if (C.jubG.i >= C.jubG.n) C.jub = JUB_IDLE; break;
  }
}

// ---- Delta drift: two LFOs at f1 and f1 x 16/15 ----------------------------------
static float driftDelta() {
  const float p1 = C.jit[4].cur * kJitPhase_deg * (kPi / 180.0f);
  const float D = C.D * (1.0f + C.jit[3].cur * kJitD_frac);
  return kDelta0Sec + D * 0.5f * (sinf((float)C.ph1 + p1) + sinf((float)C.ph2 - p1));
}

// ---- Grain delays: when and what -------------------------------------------------
static inline float grainChance() {             // 0..1 from the prayer-keyed stream
  C.grKey = keyStep(C.grKey, kPrayer[C.step]);
  if (C.grKey == 0) C.grKey = 888u;
  return (float)(C.grKey >> 8) * (1.0f / 16777216.0f);
}
// queue one grain: base = the delay it reaches at its nearest point, rate < 0 = backwards
static void grainPush(float base, float rate, uint32_t len, float amp, uint8_t type, uint32_t fi, uint32_t fo, float adv) {
  if (len < 16 || (uint32_t)(gGrQw - gGrQr) >= (uint32_t)kGrQueue) return;
  const float slope = adv - rate;
  float d0 = fmaxf(base, 8.0f);
  if (slope < 0.0f) d0 -= slope * (float)len;
  const float far = d0 + fmaxf(slope, 0.0f) * (float)len;
  if (far > (float)(kLenGr - 8)) d0 -= far - (float)(kLenGr - 8);
  GrainCmd& c = gGrQ[gGrQw & (kGrQueue - 1)];
  c.d0 = d0; c.rate = rate; c.amp = amp; c.len = len; c.fi = fi; c.fo = fo; c.type = type;
  gGrQw = gGrQw + 1;
}
static void grainSchedule(uint32_t b, float Tsamp, float Tj, float Tfj, float Dsamp, bool hold) {
  const int eng = (C.sw[0] ? 1 : 0) | (C.sw[1] ? 2 : 0);
  const bool pitch = C.sw[2], rev = C.sw[3];
  if (eng != C.grEng) { C.grEng = eng; C.grNext = b; C.grAcc = 0.0; }   // sounding grains play out
  if (eng == 0) return;
  const float gk = C.knob[4], adv = hold ? 0.0f : 1.0f;   // K5 Motion also sets grain size
  const float sizeMs = kGrMaxMs * powf(kGrMinMs / kGrMaxMs, gk);
  if (eng == 1) {                                // Cantor: Hann grains on the B line, two overlapping
    if (b < C.grNext) return;
    const uint32_t hop = (uint32_t)fmaxf(1.0f, floorf(0.5f * sizeMs + 0.5f));
    C.grNext = b + hop;
    const uint32_t idx = C.grCount++;
    const bool rest = idx % 7 == 6;              // the seventh grain rests: plain, forward, still sounding
    const float rate = (pitch && !rest) ? 2.0f : 1.0f;
    grainPush(Tsamp + Tj + Dsamp, (rev && !rest) ? -rate : rate, 2 * hop * (uint32_t)kBlock,
              C.dayW[idx % 7], 0, 0, 0, adv);
  } else if (eng == 2) {                         // Cloud: chance on the 6-block grid, T .. the Fish tap
    if (b % kDriftEvery != 0) return;
    if (grainChance() >= (float)kDriftEvery * kCloudOverlap / (sizeMs * (0.5f + 0.5f / kPhi))) return;
    const uint32_t idx = C.grCount++;
    if (idx % 7 == 6) return;                    // the seventh grain rests in silence
    const float lenMs = sizeMs * (1.0f / kPhi + (1.0f - 1.0f / kPhi) * grainChance());
    float base = Tsamp + grainChance() * (Tsamp * (kFishNum / kFishDen - 1.0f) + Tfj) + Tj;
    const uint32_t bits = C.grKey >> 3;
    if (bits & 1) base += Dsamp;
    static const float kCloudPitch[4] = {0.5f, 1.0f, 1.5f, 2.0f};
    float rate = pitch ? kCloudPitch[(bits >> 1) & 3] : 1.0f;
    rate *= powf(kCommaRatio, 2.0f * grainChance() - 1.0f);   // detuned within a comma
    grainPush(base, (rev && (bits & 8)) ? -rate : rate, (uint32_t)(lenMs * 0.001f * kSR),
              kCloudAmp * C.dayW[idx % 7], 0, 0, 0, adv);
  } else {                                       // Litany: T in 7 x (1..4) slices, replayed by the key
    C.grAcc -= (double)kBlock;
    if (C.grAcc > 0.0) return;
    int mult = 1 + (int)(gk * 4.0f); if (mult > 4) mult = 4;
    const uint32_t nSl = (uint32_t)(kStages * mult);
    const float S = Tsamp / (float)nSl;
    C.grAcc += (double)S;
    const uint32_t idx = C.grCount++;
    const float back = (float)(1 + (uint32_t)(grainChance() * (float)nSl) % nSl) * S;
    if (idx % 7 == 6) return;
    uint32_t fi = kAmicableA, fo = kAmicableB;   // edges fade over the amicable pair
    if (S < (float)(3 * fo)) { const float k = S / (float)(3 * fo); fi = (uint32_t)(k * (float)fi) + 1; fo = (uint32_t)(k * (float)fo) + 1; }
    const float rate = pitch ? 0.5f : 1.0f;
    grainPush(back + Tj + ((idx & 1) ? Dsamp : 0.0f), rev ? -rate : rate, (uint32_t)S + fo,
              C.dayW[idx % 7], 1, fi, fo, adv);
  }
}

// ---- Controls ------------------------------------------------------------------------
static void readControls() {
  for (int i = 0; i < 6; ++i) C.knob[i] = fminf(1.0f, terrarium.Knob(i) / KNOB_FULL_SCALE);   // smoothed ~10 ms
  for (int i = 0; i < 4; ++i) C.sw[i] = terrarium.Switch(i);
}

// ---- One control block -----------------------------------------------------------
static void controlBlock() {
  const uint32_t b = C.blocksDone;
  const float blockSec = (float)kBlock / kSR;
  readControls();

  // FS1: tap (< 401 ms) or hold (Kyrie freeze)
  if (C.fsA.update(terrarium.FootswitchPressed(FOOTSWITCH_1))) {
    if (C.fsA.state) { C.pressing = true; C.pressBlock = b; }
    else {
      C.pressing = false;
      if (C.frozen) { C.frozen = false; C.freezeW.set(0.0f, kFreezeRampBlocks); }
      else {
        if (C.haveTap) {
          const float iv = (float)(C.pressBlock - C.lastTapBlock) * blockSec;
          if (iv >= kTMinSec * 0.89f && iv <= kTMaxSec * 1.03f) {
            C.tapT = fminf(fmaxf(iv, kTMinSec), kTMaxSec);
            C.tapActive = true; C.tapKnobRef = C.knob[0];
          }
        }
        C.lastTapBlock = C.pressBlock; C.haveTap = true;
      }
    }
  }
  if (C.pressing && !C.frozen && (b - C.pressBlock) * blockSec >= kHoldSec && C.jub == JUB_IDLE) {
    C.frozen = true; C.freezeW.set(1.0f, kFreezeRampBlocks);
    C.Tfreeze = floorf(C.Th[C.act] + 0.5f);      // integer period: the frozen loop is exact
    C.jit[0].set(0.0f);
    C.haveTap = false;
  }
  // FS2: Jubilee, or in level mode: save and leave
  if (C.fsB.update(terrarium.FootswitchPressed(FOOTSWITCH_2))) {
    if (!C.levelMode) { if (C.fsB.state) jubileeTrigger(); }
    else if (!C.fsB.state) C.levelArmed = true;  // boot hold released
    else if (C.levelArmed) {
      gRec.inDb10 = (int32_t)lrintf(C.inDb * 10.0f);
      recordWrite();
      C.levelMode = false;
    }
  }
  if (C.levelMode) C.inDb = roundf(2.0f * kInGainMaxDb * C.knob[0]) * 0.5f;   // K1 = input gain, 0.5 dB steps
  const float k1 = C.levelMode ? C.levelK1 : C.knob[0];   // time holds still in level mode
  if (C.haveTap && (b - C.lastTapBlock) * blockSec > 2.0f) C.haveTap = false;
  if (C.tapActive && fabsf(k1 - C.tapKnobRef) > 0.03f) C.tapActive = false;

  // repeat time: K1 (with hysteresis) or tap; a change crossfades the two heads
  {
    const float h = kK1HystLsb / 1023.0f;
    if (fabsf(k1 - C.k1Held) > h) C.k1Held = k1;
    else if (k1 < 0.5f * h) C.k1Held = 0.0f;
    else if (k1 > 1.0f - 0.5f * h) C.k1Held = 1.0f;
  }
  const float Tknob = kTMinSec * powf(kTMaxSec / kTMinSec, C.k1Held);
  {
    const float Tt = C.frozen ? C.Tfreeze : (C.tapActive ? C.tapT : Tknob) * kSR;
    if (C.xfState == 2) {
      C.xf.tick();
      if (C.xf.i >= C.xf.n) C.xfState = 0;
    } else if (C.xfState == 1) {
      C.xf.set((float)C.act, kTFadeBlocks); C.xf.tick(); C.xfState = 2;
    } else if (fabsf(Tt - C.Th[C.act]) > (C.frozen ? 0.0f : kTRetarget)) {
      C.act = 1 - C.act; C.Th[C.act] = Tt; C.xfState = 1;   // move the silent head, fade next block
    }
  }
  C.freezeW.tick();
  const float fw = C.freezeW.cur;

  // prayer: one letter every 28 blocks; the section being said picks what jitters
  if (b % kPrayerEvery == 0) {
    const uint16_t v = kPrayer[C.step];
    C.key = keyStep(C.key, v);
    C.jitter = keyJitter(C.key);
    C.section = sectionOf(C.step);
    if (v == 0) C.wordLedUntil = b + 61;
    C.step = (uint16_t)((C.step + 1) % kPrayerSteps);
    for (int k = 0; k < 6; ++k) {
      float tgt = (k == C.section) ? C.jitter : 0.0f;
      if (k == 0 && C.frozen) tgt = 0.0f;       // freeze keeps T exact
      C.jit[k].set(tgt);
    }
  }
  {
    static const float a = 1.0f - expf(-((float)kBlock / kSR) / kJitTauSec);
    for (int k = 0; k < 6; ++k) C.jit[k].tick(a);
  }

  // drift: knots every 6 blocks, interpolated between
  if (b % kDriftEvery == 0) {
    const double dt = (double)(kDriftEvery * kBlock) / (double)kSR;
    C.ph1 = wrapPhase(C.ph1 + 2.0 * 3.14159265358979 * (double)kDriftHz * dt);
    C.ph2 = wrapPhase(C.ph2 + 2.0 * 3.14159265358979 * (double)kDriftHz * (double)kKepler * dt);
    C.knotPrev = C.knotNext;
    C.knotNext = driftDelta();
  }
  const float kf = (float)(b % kDriftEvery + 1) / (float)kDriftEvery;
  const float deltaSec = C.knotPrev + (C.knotNext - C.knotPrev) * kf;

  // Sabbath: the seventh stage rests (20 ms), except while frozen
  const float sabTarget = C.frozen ? 1.0f : 0.0f;
  if (C.sabbath.target != sabTarget) C.sabbath.set(sabTarget, 20);
  C.sabbath.tick();

  // input watch: automatic Jubilee, LED1 beat restart, amicable envelopes
  {
    const uint32_t xw = gXw; float pk = 0.0f;
    for (uint32_t i = 1; i <= kBlock; ++i) pk = fmaxf(pk, fabsf(gX[(xw - i) & (kXRing - 1)]));
    const float wetPk = gWetPeak; gWetPeak = 0.0f;
    if (pk >= 0.001f) { C.silentSamples = 0; C.silentFired = false; }
    else if (wetPk < 0.001f) C.silentSamples += kBlock;
    else C.silentSamples = 0;                    // repeats still sounding: keep waiting
    if (pk < kOnsetQuiet) { if (C.quietBlocks < 60000u) C.quietBlocks++; }
    else if (pk > kOnsetLoud) {                  // a note after half a beat of quiet restarts the count
      if ((float)C.quietBlocks * (float)kBlock >= 0.5f * Tnow() * kSR) { C.beatPhase = 0.0; C.beatCount = 0; }
      C.quietBlocks = 0;
    }
    if (!C.silentFired && !C.frozen && (float)C.silentSamples >= 49.0f * Tnow() * kSR) {
      C.silentFired = true; jubileeTrigger();
    }
    float eA = 0.0f, eB = 0.0f;
    for (uint32_t i = 1; i <= kBlock; ++i) {
      const float a = gX[(xw - i - kAmicableA) & (kXRing - 1)], c = gX[(xw - i - kAmicableB) & (kXRing - 1)];
      eA += a * a; eB += c * c;
    }
    C.envA += 0.1f * (sqrtf(eA / kBlock) - C.envA);
    C.envB += 0.1f * (sqrtf(eB / kBlock) - C.envB);
  }
  jubileeTick();

  // ---- publish this block's parameters
  BlockParams& P = gPub[1 - gPubIdx];
  const float Tj  = C.jit[0].cur * kJitT_ms * 0.001f * kSR;
  const float Tfj = C.jit[1].cur * kJitFish_ms * 0.001f * kSR;
  P.T0 = C.Th[0] + Tj; P.T1 = C.Th[1] + Tj;
  P.xf = C.xf.cur;
  P.D  = deltaSec * kSR;
  P.Tf0 = C.Th[0] * (kFishNum / kFishDen) + Tfj;
  P.Tf1 = C.Th[1] * (kFishNum / kFishDen) + Tfj;
  const float Tsamp = C.Th[C.act];
  const float gKnob = fbTaper(C.knob[1]) * dbToLin(C.jit[2].cur * kJitG_dB);
  P.g = (fw >= 1.0f) ? 1.0f : gKnob + (1.0f - gKnob) * fw;   // frozen: the loop holds at 1
  P.wB = 0.5f * (1.0f - fw);
  P.inGain = 1.0f - fw;
  P.lpByp = fw;
  P.J = C.jubG.cur;
  for (int s = 0; s < kStages; ++s) P.m[s] = C.dayW[s];
  P.m[kStages - 1] *= C.sabbath.cur;
  P.fish = dbToLin(kFishDb);
  {                                              // K3 Mix: equal-power, exact ends
    float m = (C.knob[2] - kMixDead) / (1.0f - 2.0f * kMixDead);
    m = fminf(1.0f, fmaxf(0.0f, m));
    P.dry = (m <= 0.0f) ? 1.0f : (m >= 1.0f ? 0.0f : cosf(0.5f * kPi * m));
    P.wet = (m <= 0.0f) ? 0.0f : (m >= 1.0f ? 1.0f : sinf(0.5f * kPi * m));
  }
  {                                              // K4 Depth, K5 Motion (rate): Choir and Halo
    const double bs = (double)blockSec;
    const float kd = C.knob[3], kr = C.knob[4];
    const float depth = 2.0f * kd;
    const float depthW = fminf(1.0f, depth / kFxDepthFade);
    P.choirW = depthW; P.haloW = depthW;
    const float rate = kChoirHz * powf(kChorusRateSpan, 2.0f * kr - 1.0f);
    C.chPh  = wrapPhase(C.chPh  + 2.0 * 3.14159265358979 * (double)rate * bs);
    C.haPh1 = wrapPhase(C.haPh1 + 2.0 * 3.14159265358979 * (double)rate * (double)kHaloRateRatio * bs);
    C.haPh2 = wrapPhase(C.haPh2 + 2.0 * 3.14159265358979 * (double)rate * (double)kHaloRateRatio * (double)kPhi * bs);
    C.woPh  = wrapPhase(C.woPh  + 2.0 * 3.14159265358979 * (double)kWowHz * bs);
    C.flPh  = wrapPhase(C.flPh  + 2.0 * 3.14159265358979 * (double)kFlutHz * bs);
    const float ms = 0.001f * kSR;
    for (int k = 0; k < 3; ++k)
      P.chD[k] = (kChoirBaseMs + depth * kChoirDepthMs * sinf((float)C.chPh + (float)k * (kTwoPi / 3.0f))) * ms;
    P.haD[0] = (kHaloBaseMs + depth * kHaloDepthMs * sinf((float)C.haPh1)) * ms;
    P.haD[1] = (kHaloBaseMs + depth * kHaloDepthMs * sinf((float)C.haPh2)) * ms;
    P.woD = (kWowBaseMs + kWowDepthMs * sinf((float)C.woPh) + kFlutDepthMs * sinf((float)C.flPh)) * ms;
  }
  P.gT0 = C.Th[0] / kPhi; P.gT1 = C.Th[1] / kPhi;
  P.goFb = kGoldFb * gKnob / kGMax;
  P.grFb = kGrFb * gKnob;
  grainSchedule(b, Tsamp, Tj, Tfj, P.D, fw >= 1.0f);
  P.inG  = dbToLin(C.inDb);
  // K6 Level: silent at 0, kLevelNoonDb at noon, + kLevelTopDb at full (audio taper)
  P.level = dbToLin(kLevelNoonDb) * powf(2.0f * C.knob[5], kLevelTopDb / 6.0206f);
  // amicable ghosts: 220 shaped by 284's envelope and back (-62..-20 dB -> -1..+1 dB)
  const float ghostGain = dbToLin(C.jit[5].cur * kJitGhost_dB);
  auto cross = [](float e) { return fminf(1.0f, fmaxf(-1.0f, (20.0f * log10f(e + 1e-9f) + 41.0f) / 21.0f)); };
  const float base = dbToLin(kGhostDb) * ghostGain;
  P.gA = base * dbToLin(cross(C.envB));
  P.gB = base * dbToLin(cross(C.envA));
  gPubIdx = 1 - gPubIdx;

  sigilFill(ghostGain);

  // LEDs
  C.beatPhase += (double)blockSec / (double)(Tsamp / kSR);
  if (C.beatPhase >= 1.0) { C.beatPhase -= 1.0; C.beatCount++; }
  const bool sabbathBeat = C.beatCount != 0 && (C.beatCount % 7 == 0);
  if (C.levelMode) {                             // level mode: LED2 solid, LED1 = clip meter
    if (gInPeak > kLimKnee || gLimMinG < kLimLedG) C.clipUntil = b + 89;
    gInPeak = 0.0f; gLimMinG = 1.0f;
    terrarium.SetLed(LED_1, b < C.clipUntil);
    terrarium.SetLed(LED_2, true);
  } else {
    terrarium.SetLed(LED_1, C.beatPhase < 0.2 && !sabbathBeat);
    terrarium.SetLed(LED_2, C.frozen || b < C.wordLedUntil);
  }
  C.blocksDone = b + 1;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  C = Control();
  memset(gX, 0, sizeof(gX));
  memset(gGhost, 0, sizeof(gGhost));
  // filters
  gHpIn.design(kHpInHz); gHpWet.design(kHpWetHz);
  gHpLoopA = coefHz(kHpLoopHz);
  { const float tg = tanf(kPi * kBloomHz / kSR); gXoG = tg / (1.0f + tg); }
  gStA = coefHz(kStageHpHz);
  gFxA = coefHz(kFxHpHz);
  gGrHpA = coefHz(kHpWetHz);
  gToneG = dbToLin(kToneDb);
  for (int i = 0; i <= 1024; ++i) gHann[i] = 0.5f - 0.5f * cosf(kTwoPi * (float)i / 1024.0f);
  // Glue and limiter
  gGlueDrive = dbToLin(kGlueDriveDb); gGlueThr = kGlueThrDb; gGlueSlope = 1.0f / kGlueRatio - 1.0f;
  gGlueMake = -kGlueMakeShare * glueGr(kGlueMakeRefDb, gGlueThr, gGlueSlope);
  gGlueA = 1.0f - expf(-1.0f / (kGlueAtkSec * kSR));
  gGlueR = 1.0f - expf(-1.0f / (kGlueRelSec * kSR));
  gLimAtk = 1.0f - expf(-5.0f / (float)kLimLook);   // reaches the target within the lookahead
  gLimRel = 1.0f - expf(-1.0f / (kLimRelSec * kSR));
#if defined(__arm__)
  { uint32_t fpscr; __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));   // flush denormals
    fpscr |= (1u << 24); __asm__ volatile("vmsr fpscr, %0" : : "r"(fpscr)); }
#endif
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);   // brings up the SDRAM: touch nothing in SDRAM before this
  DAISY.SetAudioBlockSize(kBlock);
  memset(gBuf1, 0, sizeof(gBuf1));        // SDRAM is not zeroed at boot
  memset(gBufN, 0, sizeof(gBufN));
  memset(gBufG, 0, sizeof(gBufG));
  memset(gBufGr, 0, sizeof(gBufGr));
  terrarium.Init();
  // SHORTCUT: bypass is true bypass in hardware, so FS1 is tap / freeze and Output() is not
  // used; the effect flag stays off so LED_1 shows only the beat - revisit if soft bypass is wanted
  terrarium.UseFootswitch1ForBypass(false);
  terrarium.SetEffectOn(false);

  // the rosary: the full prayer said six times seeds the key (and the grains' chances)
  uint32_t key = 0;
  for (int r = 0; r < kRosary; ++r)
    for (uint16_t s = 0; s < kPrayerSteps; ++s) key = keyStep(key, kPrayer[s]);
  C.key = key; C.step = 0;
  C.grKey = key | 1u;
  // the session: its digital root turns the drift by root x 40 degrees and starts the grains' week
  C.sessionCount = bootCounterIncrement();
  C.inDb = 0.1f * (float)gRec.inDb10;
  C.sessionRoot = digitalRoot(C.sessionCount);
  C.ph1Boot = C.ph2Boot = (float)C.sessionRoot * 40.0f * (kPi / 180.0f);
  C.ph1 = C.ph1Boot; C.ph2 = C.ph2Boot;
  C.grCount = C.sessionRoot;
  // the days: digital root of 888 x day -> 3: -0.1 dB, 6: 0 dB, 9: +0.1 dB
  for (int s = 0; s < kStages; ++s) {
    const uint32_t r = digitalRoot(888u * (uint32_t)(s + 1));
    C.dayW[s] = dbToLin(r == 3 ? -0.1f : (r == 9 ? 0.1f : 0.0f));
  }
  C.sabbath.cur = C.sabbath.target = 1.0f;
  C.freezeW.smooth = C.jubG.smooth = C.xf.smooth = true;
  C.jubG.cur = C.jubG.target = 1.0f;

  // start knobs and time where they are (no boot glide)
  readControls();
  C.k1Held = C.knob[0];
  if (digitalRead(Terrarium::kFootswitchPin[FOOTSWITCH_2]) == LOW) {   // level mode: FS2 held at power-up
    C.levelMode = true; C.levelArmed = false;
    C.levelK1 = C.knob[0];
    C.fsB.state = true;                          // the hold itself is not a press
  }
  C.Th[0] = C.Th[1] = kTMinSec * powf(kTMaxSec / kTMinSec, C.k1Held) * kSR;
  C.act = 0; C.xf.cur = C.xf.target = 0.0f; C.xf.n = C.xf.i = 0; C.xfState = 0;
  for (int i = 0; i < 4; ++i) C.sw[i] = (digitalRead(Terrarium::kSwitchPin[i]) == LOW);
  C.D = kSpread * ((1.0f - 1.0f / kCommaRatio) / (float)kStages) / (kPi * kDriftHz * (1.0f + kKepler));
  C.knotPrev = C.knotNext = driftDelta();
  for (int i = 0; i < 16; ++i) C.sigPh[i] = 0.0;

  controlBlock();                                // fills the first block and flips
  gPrev = gPub[gPubIdx];
  gPub[1 - gPubIdx] = gPub[gPubIdx];
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();                                 // knobs in, LEDs out
  while (C.blocksDone <= gBlocks) controlBlock();   // one control block per audio block
}
