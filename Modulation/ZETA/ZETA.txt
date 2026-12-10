// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// ZETA - Mathematical Modulation Engine
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono.
// Single file: the Terrarium hardware support is pasted in below, no extra
// headers to keep next to it.
//
// CONTROLS
//   A1 KNOB_1  Rate       speed of the whole engine (first zero 0.05..5 Hz)
//   A2 KNOB_2  Depth      how far every process is pushed
//   A3 KNOB_3  Order      how many zeta oscillators contribute (1..8, fades in)
//   A4 KNOB_4  Decay      how quickly higher zeros fade out (weight exponent 0..3)
//   A5 KNOB_5  Drive      zeta boost drive before AND after the processes,
//                         and louder as it turns up (about +9 dB at max)
//   A6 KNOB_6  Mix        dry/wet
//   D7  SWITCH_4  Chorus on/off       D8  SWITCH_3  Phaser on/off
//   D9  SWITCH_2  Tremolo on/off      D10 SWITCH_1  Resonant filter on/off
//   D25 FOOTSWITCH_1  bypass (10 ms crossfade)
//   D26 FOOTSWITCH_2  tap = AUDIO layer on/off (zeros 9-16 at audio rate)
//   D22 LED_1  effect on              D23 LED_2  follows the modulation
//
// SIGNAL FLOW
//   in -> [1 pre-conditioning] -> [1b zeta boost] -> [2 chorus] -> [3 phaser]
//      -> [4 filter] -> [5 tremolo] -> [5b post zeta boost]
//      -> [6 drive level] -> [7 mix] -> [8 post boost + limiter] -> bypass -> out
//   PRE_BOOST_DB goes into the pedal (dry and effect); true bypass is untouched.
//   One ZETA engine drives stages 1b-5, each from its own phase position.
//   The boost's drive and level ride the tremolo's readout of the engine
//   (scaled by A2): crests arrive hotter and denser, troughs softer, so the
//   whole modulation reads deeper while the average level stays put.
//   The post boost (same A5) drives the processed sound again, riding the
//   filter's readout; DRIVE_MAKEUP_DB holds the level as the drive squashes
//   peaks, and DRIVE_RISE_DB makes A5 louder on top of that.
//   Filter colour: beside the low-pass, narrow resonant peaks sit at the
//   cutoff x g_2/g_1, g_3/g_1, g_4/g_1 (x1.49, x1.77, x2.15), inharmonic
//   overtones that ride every sweep. A4 weights them (g_1/g_k)^s like the
//   oscillators, A3 fades them in, so order 1 is the plain filter.
//   Phaser: each all-pass stage k sits at its own zero ratio g_k / g_1 around
//   the sweep, so the notches fall at non-harmonic spacings.
//   AUDIO layer: zeros 9-16 run as a second bank at audio rate, locked to
//   A1 (same zeta ratios, x AUDIO_MULT), weighted by A4 and faded in by A3.
//   It rides on top of the slow motion in every process, scaled by A2:
//   FM on the chorus, growl on the phaser and filter, ring-style AM on the
//   tremolo.
//
// THE MATHS
//   The Riemann zeta function's nontrivial zeros sit at 1/2 + i*g, with
//   g = 14.134725, 21.022040, 25.010858, 30.424876, 32.935062, 37.586178,
//   40.918719, 43.327073 for the first eight (the audio layer uses 9-16:
//   48.005151, 49.773832, 52.970321, 56.446248, 59.347044, 60.831779,
//   65.112544, 67.079811). Oscillator j runs at
//       f_j = g_j * rate          (rate = A1 frequency / g_1)
//   so every oscillator keeps the exact frequency ratio of its zero to the
//   first one. The ratios are irrational, so the sum never repeats exactly:
//   deterministic, but never looping. Weights:
//       w_j = order_fade_j * (g_1 / g_j) ^ s,   s = A4 (0..3)
//   s = 1 is the 1/|rho| weighting the zeros carry in Riemann's explicit
//   formula for the primes; s = 0 is equal weight; s = 3 is nearly pure g_1.
//   The engine output is the normalized weighted sum
//       Z(t) = sum w_j sin(2 pi f_j t) / sum w_j,
//   with a partial loudness restore (DENSITY_COMP) so more zeros don't make
//   the modulation shallower, and a soft ceiling. One zero = a plain sine.
//   Process p reads the same Z delayed in time: Z(t + p * SPREAD / f_1).
//   A time shift (not a per-oscillator phase offset) keeps the four
//   processes the same curve, so their mathematical relationship holds.
//   Phases are accumulators in cycles (0..1); knobs only change the step size,
//   so turning a knob never jumps the waveform.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//   This is music, not a proof of the Riemann hypothesis.
//
// TEST (EARTHLING): ./daisyrig test effects/ZETA --board terrarium --hw
// =============================================================================
#include "DaisyDuino.h"

// BEGIN EMBEDDED TERRARIUM HARDWARE SUPPORT
// TerrariumDuino.h - PedalPCB Terrarium controls for DaisyDuino (Arduino IDE).
// Embedded hardware support; no separate header needed.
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

Terrarium terrarium;

// END EMBEDDED TERRARIUM HARDWARE SUPPORT

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- ZETA engine ---------------------------------------------------------------
const float RATE_MIN_HZ      = 0.05f;   // Hz, first zero at A1 = 0. Safe 0.01..0.5
const float RATE_MAX_HZ      = 5.0f;    // Hz, first zero at A1 = max. Safe 1..8
const float RATE_GLIDE_MS    = 150.0f;  // ms, how fast the rate follows A1. Safe 30..500
const float DECAY_EXP_MAX    = 3.0f;    // weight exponent at A4 = max. Safe 1..4
const float SPREAD           = 0.25f;   // cycles of zero 1 between the four processes. Safe 0..1
const float DENSITY_COMP     = 0.7f;    // 0 = plain average, 1 = full loudness restore. Safe 0..0.8
const float Z_CEILING        = 1.25f;   // soft ceiling of the engine (sine peak = 1). Safe 1.1..1.5
const int   ZETA_TICK        = 16;      // samples between engine updates (interpolated). Safe 8..48, divides 48

// --- AUDIO layer (FS2): zeros 9-16 at audio rate -----------------------------
const float AUDIO_MULT       = 180.0f;  // audio bank speed vs the slow bank (zero 9: ~30 Hz..3 kHz). Safe 50..300
const float AUDIO_FADE_MS    = 30.0f;   // ms, fade when FS2 toggles the layer. Safe 10..200
const float AUDIO_CHORUS_MS  = 0.08f;   // ms of delay FM at full A2. Safe 0..0.3
const float AUDIO_PHASER_OCT = 0.6f;    // octaves of phaser growl at full A2. Safe 0..1.5
const float AUDIO_FILTER_OCT = 1.0f;    // octaves of filter growl at full A2. Safe 0..2
const float AUDIO_TREM_DEPTH = 0.6f;    // fraction of ring-style AM at full A2. Safe 0..1

// --- 1 Pre-conditioning --------------------------------------------------------
const float PRE_BOOST_DB     = 0.0f;    // dB, gain into the pedal (dry and effect). Safe -12..+18
const float DC_TRACK_HZ      = 5.0f;    // Hz, removes DC only (guitar lows untouched). Safe 2..15

// --- 1b Zeta boost (A5 sets the drive) ---------------------------------------
const float DRIVE_MIN_DB     = 0.0f;    // dB drive at A5 = 0 (clean). Safe 0..6
const float DRIVE_MAX_DB     = 18.0f;   // dB drive at A5 = max. Safe 6..24
const float BOOST_SWING_DB   = 6.0f;    // dB the drive swings with the engine at full A2. Safe 0..12
const float BOOST_LEVEL_FOLLOW = 1.0f;  // 0 = only the grit moves, 1 = the volume swings with it. Safe 0..1

// --- 5b Post zeta boost (A5 sets the drive too) --------------------------------
const float POST_DRIVE_MIN_DB  = 0.0f;  // dB post drive at A5 = 0. Safe 0..6
const float POST_DRIVE_MAX_DB  = 12.0f; // dB post drive at A5 = max. Safe 0..18
const float POST_SWING_DB      = 4.0f;  // dB the post drive swings with the engine at full A2. Safe 0..12
const float POST_LEVEL_FOLLOW  = 0.0f;  // 0 = only the grit moves, 1 = the volume swings too. Safe 0..1
const float DRIVE_MAKEUP_DB    = 3.5f;  // dB at A5 = max that cancels the drive's squash (set by test). Safe 0..8
const float DRIVE_RISE_DB      = 9.0f;  // dB louder at A5 = max than at A5 = 0. Safe 0..12

// --- 2 Chorus (fractional delay) ----------------------------------------------
const float CHORUS_CENTER_MS = 10.0f;   // ms. Must exceed CHORUS_DEPTH_MS * Z_CEILING + 1. Safe 8..20
const float CHORUS_DEPTH_MS  = 5.0f;    // ms swing at full depth. Safe 0.5..5
const float CHORUS_MAX_CENTS = 25.0f;   // pitch wobble ceiling, any rate/order. Safe 5..60
const float CHORUS_WET       = 0.707f;  // level of dry and delayed copies. Safe 0.5..0.75

// --- 3 Phaser (6 all-pass stages) ----------------------------------------------
const int   PHASER_STAGES    = 6;       // all-pass stages, even. Safe 2..8
const float PHASER_LOW_HZ    = 150.0f;  // Hz, bottom of the sweep range. Safe 50..500
const float PHASER_HIGH_HZ   = 4000.0f; // Hz, top of the sweep range. Safe 1500..8000
const float PHASER_FEEDBACK  = 0.35f;   // resonance. Safe 0..0.6
const float PHASER_MAX_OCT_S = 80.0f;   // octaves/s sweep-speed ceiling (fast + complex). Safe 40..150
const float PHASER_LEVEL_DB  = 3.0f;    // dB, makes up what the notches remove. Safe 0..6
const float PHASER_ZETA_SPACING = 1.0f; // 0 = classic (all stages together), 1 = stages at zero ratios. Safe 0..1.5

// --- 4 Resonant filter (low-pass) ----------------------------------------------
const float FILTER_CENTER_HZ = 2200.0f; // Hz, cutoff with the engine at zero. Safe 800..4000
const float FILTER_OCTAVES   = 2.0f;    // octaves either side at full depth. Safe 0.5..2.5
const float FILTER_RES       = 0.3f;    // resonance 0..1. Safe 0..0.55
const float FILTER_LEVEL_DB  = -2.0f;   // dB, evens out the resonant bump. Safe -6..0
const float FILTER_COLOR     = 0.5f;    // level of the zeta resonance peaks. Safe 0..1
const float FILTER_COLOR_RES = 0.6f;    // resonance of the peaks (narrower = more ring). Safe 0.3..0.8
const float FILTER_MAX_OCT_S = 80.0f;   // octaves/s sweep-speed ceiling (fast + complex). Safe 40..150
const float FILTER_MIN_HZ    = 300.0f;  // Hz, hard floor. Safe 150..600
const float FILTER_MAX_HZ    = 12000.0f;// Hz, hard ceiling. Safe 6000..15000

// --- 5 Tremolo -----------------------------------------------------------------
const float TREM_DEPTH_MAX   = 0.9f;    // fraction of volume removed at full depth. Safe 0..1
const float TREM_MAKEUP      = 0.5f;    // 0 = none, 1 = average loudness fully restored. Safe 0..1

// --- 8 Post boost + limiter (after the mix) ------------------------------------
const float POST_BOOST_DB    = 0.0f;    // dB, gain at the output, before the limiter. Safe -12..+12
const float LIMIT_KNEE       = 0.8f;    // output level where soft limiting starts. Safe 0.5..0.9
const float LIMIT_CEIL       = 0.95f;   // output never exceeds this. Safe 0.8..0.99

// --- Feel ----------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;   // ms, depth/order/decay/spread/mix smoothing. Safe 10..200
const float SWITCH_FADE_MS   = 25.0f;   // ms fade when a process is switched. Safe 5..100
const float DEPTH_CURVE      = 1.5f;    // A2 taper, >1 = finer at low depth. Safe 1..3
const float KNOB_FULL_SCALE  = 1.0f;    // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches,
//   D22/D23 LEDs. Process index below -> switch:
// =============================================================================
const int SW_CHORUS = SWITCH_4;   // D7
const int SW_PHASER = SWITCH_3;   // D8
const int SW_TREM   = SWITCH_2;   // D9
const int SW_FILTER = SWITCH_1;   // D10

// =============================================================================
// MODULES
// =============================================================================
float sample_rate = 48000.0f;
const float ZETA_TAU = 6.28318531f;          // not TWO_PI: that's an Arduino macro
float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }

// --- Lookup tables (built once in setup) -------------------------------------
const int ZETA_N        = 8;      // per bank
const float ZETA_GAMMA[ZETA_N] = {14.134725f, 21.022040f, 25.010858f, 30.424876f,
                                  32.935062f, 37.586178f, 40.918719f, 43.327073f};
const float ZETA_GAMMA_HI[ZETA_N] = {48.005151f, 49.773832f, 52.970321f, 56.446248f,
                                     59.347044f, 60.831779f, 65.112544f, 67.079811f};
const int FILTER_LUT_N  = 256;    // filter cutoff steps across FILTER_MIN..MAX (interpolated)
const int SINE_LUT_N    = 1024;   // points per cycle
const int WEIGHT_STEPS  = 64;     // decay-knob steps (interpolated)
const int ALLPASS_LUT_N = 256;    // phaser sweep steps (interpolated)
float sine_lut[SINE_LUT_N + 1];
float weight_lut[WEIGHT_STEPS + 1][ZETA_N];
float weight_hi_lut[WEIGHT_STEPS + 1][ZETA_N];
float allpass_lut[ALLPASS_LUT_N + 1];
float svf_lut[FILTER_LUT_N + 1];

void InitTables() {
  for (int i = 0; i <= SINE_LUT_N; i++) sine_lut[i] = sinf(ZETA_TAU * (float)i / (float)SINE_LUT_N);
  for (int s = 0; s <= WEIGHT_STEPS; s++) {
    const float e = DECAY_EXP_MAX * (float)s / (float)WEIGHT_STEPS;
    for (int j = 0; j < ZETA_N; j++) weight_lut[s][j] = powf(ZETA_GAMMA[0] / ZETA_GAMMA[j], e);
    for (int j = 0; j < ZETA_N; j++) weight_hi_lut[s][j] = powf(ZETA_GAMMA[0] / ZETA_GAMMA_HI[j], e);
  }
  // Chamberlin SVF frequency coefficient (double-sampled) across a log sweep FILTER_MIN..MAX
  for (int i = 0; i <= FILTER_LUT_N; i++) {
    const float hz = FILTER_MIN_HZ * powf(FILTER_MAX_HZ / FILTER_MIN_HZ, (float)i / (float)FILTER_LUT_N);
    svf_lut[i] = 2.0f * sinf(PI_F * fminf(0.25f, hz / (sample_rate * 2.0f)));
  }
  // first-order all-pass coefficient across a log sweep PHASER_LOW..HIGH
  for (int i = 0; i <= ALLPASS_LUT_N; i++) {
    const float hz = PHASER_LOW_HZ * powf(PHASER_HIGH_HZ / PHASER_LOW_HZ, (float)i / (float)ALLPASS_LUT_N);
    const float t = tanf(PI_F * hz / sample_rate);
    allpass_lut[i] = (t - 1.0f) / (t + 1.0f);
  }
}

float LutRead(const float* lut, int n, float pos) {   // pos 0..1, linear interpolation
  pos = fclamp(pos, 0.0f, 1.0f) * (float)n;
  int i = (int)pos;
  if (i > n - 1) i = n - 1;
  const float f = pos - (float)i;
  return lut[i] + f * (lut[i + 1] - lut[i]);
}

float SineCycles(float ph) {                            // sin(2*pi*ph), ph in cycles
  ph -= floorf(ph);
  return LutRead(sine_lut, SINE_LUT_N, ph);
}

// --- ZETA engine: 8 zero-oscillators, four time-shifted readouts --------------
struct ZetaEngine {
  float phase[ZETA_N] = {0};
  float z[4] = {0}, z_prev[4] = {0};
  float slope_bound = 0.0f;   // max |dZ/dt| per second, for the sweep/pitch ceilings
  bool primed = false;

  static float SoftCeiling(float x) {    // identity to 1, then soft to Z_CEILING
    const float a = fabsf(x);
    if (a <= 1.0f) return x;
    const float room = Z_CEILING - 1.0f, t = (a - 1.0f) / room;
    const float y = 1.0f + room * t / (1.0f + t);
    return x < 0.0f ? -y : y;
  }

  // rate_hz = zero-1 frequency; order 1..8; decay 0..1; spread in cycles
  void Tick(float rate_hz, float order, float decay, float spread) {
    float w[ZETA_N];
    const float wpos = fclamp(decay, 0.0f, 1.0f) * (float)WEIGHT_STEPS;
    int wi = (int)wpos;
    if (wi > WEIGHT_STEPS - 1) wi = WEIGHT_STEPS - 1;
    const float wf = wpos - (float)wi;
    float l1 = 0.0f, l2 = 0.0f, lg = 0.0f;
    for (int j = 0; j < ZETA_N; j++) {
      const float fade = fclamp(order - (float)j, 0.0f, 1.0f);
      w[j] = fade * (weight_lut[wi][j] + wf * (weight_lut[wi + 1][j] - weight_lut[wi][j]));
      l1 += w[j];
      l2 += w[j] * w[j];
      lg += w[j] * ZETA_GAMMA[j];
    }
    const float norm = powf(l1 / sqrtf(l2), DENSITY_COMP) / l1;
    slope_bound = ZETA_TAU * rate_hz * (lg / ZETA_GAMMA[0]) * norm;
    for (int p = 0; p < 4; p++) {
      float sum = 0.0f;
      const float shift = (float)p * spread / ZETA_GAMMA[0];
      for (int j = 0; j < ZETA_N; j++) sum += w[j] * SineCycles(phase[j] + shift * ZETA_GAMMA[j]);
      z_prev[p] = z[p];
      z[p] = SoftCeiling(sum * norm);
      if (!primed) z_prev[p] = z[p];          // first tick: no ramp up from zero
    }
    primed = true;
    const float step = rate_hz / ZETA_GAMMA[0] * (float)ZETA_TICK / sample_rate;
    for (int j = 0; j < ZETA_N; j++) {
      phase[j] += step * ZETA_GAMMA[j];
      phase[j] -= floorf(phase[j]);
    }
  }
  // per-sample linear interpolation inside a tick; frac 0..1
  float Read(int p, float frac) const { return z_prev[p] + frac * (z[p] - z_prev[p]); }
};

// --- AUDIO layer: zeros 9-16 at audio rate, four time-shifted readouts --------
//   Same maths as the slow engine, computed every sample. The time shift
//   between processes is the slow bank's (SPREAD / f_1), so in audio-bank
//   cycles it is SPREAD * AUDIO_MULT * g_j / g_1.
struct AudioZeta {
  float phase[ZETA_N] = {0}, inc[ZETA_N] = {0}, w[ZETA_N] = {0};
  float offset[4][ZETA_N] = {{0}};
  float norm = 0.0f, amt = 0.0f, fade = 0.001f;
  float za[4] = {0};
  void Init() {
    fade = CoefFromMs(AUDIO_FADE_MS, sample_rate);
    for (int p = 0; p < 4; p++)
      for (int j = 0; j < ZETA_N; j++) {
        const float o = (float)p * SPREAD * AUDIO_MULT * ZETA_GAMMA_HI[j] / ZETA_GAMMA[0];
        offset[p][j] = o - floorf(o);
      }
  }
  // once per engine tick: same rate, order and decay as the slow bank
  void Tick(float rate_hz, float order, float decay) {
    const float wpos = fclamp(decay, 0.0f, 1.0f) * (float)WEIGHT_STEPS;
    int wi = (int)wpos;
    if (wi > WEIGHT_STEPS - 1) wi = WEIGHT_STEPS - 1;
    const float wf = wpos - (float)wi;
    float l1 = 0.0f, l2 = 0.0f;
    for (int j = 0; j < ZETA_N; j++) {
      const float fade_j = fclamp(order - (float)j, 0.0f, 1.0f);
      w[j] = fade_j * (weight_hi_lut[wi][j] + wf * (weight_hi_lut[wi + 1][j] - weight_hi_lut[wi][j]));
      l1 += w[j];
      l2 += w[j] * w[j];
      inc[j] = rate_hz * AUDIO_MULT * ZETA_GAMMA_HI[j] / ZETA_GAMMA[0] / sample_rate;
    }
    norm = powf(l1 / sqrtf(l2), DENSITY_COMP) / l1;
  }
  // once per sample: fills za[0..3]; returns the layer amount (0..1, faded)
  float Process(bool on) {
    fonepole(amt, on ? 1.0f : 0.0f, fade);
    for (int j = 0; j < ZETA_N; j++) { phase[j] += inc[j]; phase[j] -= floorf(phase[j]); }
    if (amt < 1e-4f) { za[0] = za[1] = za[2] = za[3] = 0.0f; return 0.0f; }
    for (int p = 0; p < 4; p++) {
      float sum = 0.0f;
      for (int j = 0; j < ZETA_N; j++) sum += w[j] * SineCycles(phase[j] + offset[p][j]);
      za[p] = ZetaEngine::SoftCeiling(sum * norm);
    }
    return amt;
  }
};

// --- Process on/off crossfade (shared by stages 2-5) -------------------------
struct Enable {
  float amt = 0.0f, coef = 0.001f;
  void Init() { coef = CoefFromMs(SWITCH_FADE_MS, sample_rate); }
  float Mix(float dry, float wet, bool on) { fonepole(amt, on ? 1.0f : 0.0f, coef); return dry + amt * (wet - dry); }
};

// 1 Pre-conditioning: slow DC tracker (PRE_BOOST_DB is applied before it, to dry and effect)
struct PreCondition {
  float dc = 0.0f, coef = 0.0001f;
  void Init() { coef = 2.0f * PI_F * DC_TRACK_HZ / sample_rate; }
  float Process(float x) { fonepole(dc, x, coef); return x - dc; }
};

// 1b Zeta boost: drive into a smooth saturator, gain-matched back down.
//   drive_dB = A5 drive + swing * depth * Z, set once per engine tick
//   (used twice: 1b before the processes, 5b after them)
//   and interpolated per sample. Small signals come out at unity (times the
//   level-follow swing); peaks are rounded more as the engine crests.
struct ZetaBoost {
  float g_prev = 1.0f, g = 1.0f, comp_prev = 1.0f, comp = 1.0f;
  float swing_db = 0.0f, follow = 0.0f;
  bool primed = false;
  void Init(float swing, float level_follow) { swing_db = swing; follow = level_follow; }
  void SetMod(float z, float depth, float drive_db) {   // once per engine tick
    const float rest = DbToGain(drive_db);
    const float gain = DbToGain(drive_db + swing_db * depth * z);
    g_prev = g;
    comp_prev = comp;
    g = gain;
    comp = powf(gain / rest, follow) / gain;     // undo the drive, keep part of the swing
    if (!primed) { g_prev = g; comp_prev = comp; primed = true; }
  }
  static float Saturate(float x) {               // tanh-shaped, rational (no tanhf per sample)
    x = fclamp(x, -3.0f, 3.0f);
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
  }
  float Process(float x, float frac) const {
    const float gi = g_prev + frac * (g - g_prev);
    const float ci = comp_prev + frac * (comp - comp_prev);
    return Saturate(x * gi) * ci;
  }
};

// 2 Chorus: one fractional-delay voice against the dry, pitch wobble capped
const size_t CHORUS_BUF = 2048;   // 42 ms at 48 kHz
struct ZChorus {
  DelayLine<float, CHORUS_BUF> line;
  float depth_ms = 0.0f, coef = 0.001f, max_slope = 0.01f;
  Enable en;
  void Init() {
    line.Init();
    coef = CoefFromMs(PARAM_GLIDE_MS, sample_rate);
    max_slope = powf(2.0f, CHORUS_MAX_CENTS / 1200.0f) - 1.0f;   // pitch ratio deviation
    en.Init();
  }
  // depth 0..1, slope = engine |dZ/dt| bound (per second)
  // fm_ms = audio-layer delay FM (ms), not pitch-capped: it is FM by design
  float Process(float x, float z, float depth, float slope, float fm_ms, bool on) {
    float target = CHORUS_DEPTH_MS * depth;
    const float pitch_cap_ms = 1000.0f * max_slope / fmaxf(slope, 1e-3f);
    if (target > pitch_cap_ms) target = pitch_cap_ms;
    fonepole(depth_ms, target, coef);
    line.Write(x);
    const float d = (CHORUS_CENTER_MS + depth_ms * z + fm_ms) * 0.001f * sample_rate;
    const float wet = CHORUS_WET * (x + line.ReadHermite(d));
    return en.Mix(x, wet, on);
  }
};

// 3 Phaser: first-order all-passes, coefficient from the interpolated table
//   (DaisySP's Phaser has its own LFO and can't follow an outside modulator)
struct Phaser6 {
  float s[PHASER_STAGES] = {0};
  float fb = 0.0f, level = 1.0f, oct_span = 1.0f;
  float offset[PHASER_STAGES] = {0};   // per-stage sweep offset (table units) from the zero ratios
  Enable en;
  void Init() {
    en.Init();
    level = DbToGain(PHASER_LEVEL_DB);
    oct_span = log2f(PHASER_HIGH_HZ / PHASER_LOW_HZ);
    float mean = 0.0f;
    for (int k = 0; k < PHASER_STAGES; k++) { offset[k] = log2f(ZETA_GAMMA[k] / ZETA_GAMMA[0]); mean += offset[k]; }
    mean /= (float)PHASER_STAGES;
    for (int k = 0; k < PHASER_STAGES; k++) offset[k] = PHASER_ZETA_SPACING * (offset[k] - mean) / oct_span;
  }
  // sweep depth after the speed ceiling; slope = engine |dZ/dt| bound (per second)
  float CapDepth(float depth, float slope) const {
    const float oct_per_s = 0.5f * depth * slope / Z_CEILING * oct_span;
    return oct_per_s > PHASER_MAX_OCT_S ? depth * PHASER_MAX_OCT_S / oct_per_s : depth;
  }
  // growl_oct = audio-layer sweep in octaves
  float Process(float x, float z, float depth, float growl_oct, bool on) {
    const float pos = 0.5f + 0.5f * depth * z / Z_CEILING + growl_oct / oct_span;
    float y = x + PHASER_FEEDBACK * fb;
    for (int i = 0; i < PHASER_STAGES; i++) {   // y = a*x + s; s = x - a*y
      const float a = LutRead(allpass_lut, ALLPASS_LUT_N, pos + offset[i]);
      const float out = a * y + s[i];
      s[i] = y - a * out;
      y = out;
    }
    fb = SoftClip(y);
    return en.Mix(x, 0.5f * level * (x + y), on);
  }
};

// 4 Resonant low-pass filter: DaisySP Svf's double-sampled Chamberlin maths,
//   with the cutoff coefficient read from a table every sample. Svf::SetFreq
//   costs a sinf + powf per call, too much at audio rate (measured reason).
static const int COLOR_PEAKS = 3;   // zeros 2..4
struct ResFilter {
  float low = 0.0f, band = 0.0f, damp_res = 1.0f, level = 1.0f;
  float center_oct = 0.0f, span_oct = 1.0f;   // log2 positions vs FILTER_MIN_HZ
  float pk_low[COLOR_PEAKS] = {0}, pk_band[COLOR_PEAKS] = {0};
  float pk_pos[COLOR_PEAKS] = {0};            // table offset of each peak (log2 g_k/g_1)
  float pk_gain[COLOR_PEAKS] = {0};           // set per tick from A3/A4
  float damp_pk = 1.0f;
  Enable en;
  void Init() {
    damp_res = 2.0f * (1.0f - powf(FILTER_RES, 0.25f));
    damp_pk = 2.0f * (1.0f - powf(FILTER_COLOR_RES, 0.25f));
    for (int k = 0; k < COLOR_PEAKS; k++) pk_pos[k] = log2f(ZETA_GAMMA[k + 1] / ZETA_GAMMA[0]);
    center_oct = log2f(FILTER_CENTER_HZ / FILTER_MIN_HZ);
    span_oct = log2f(FILTER_MAX_HZ / FILTER_MIN_HZ);
    for (int k = 0; k < COLOR_PEAKS; k++) pk_pos[k] /= span_oct;
    level = DbToGain(FILTER_LEVEL_DB);
    en.Init();
  }
  // once per engine tick: peak k weighted like oscillator k+1, faded in by order
  void SetColor(float order, float decay) {
    const float wpos = fclamp(decay, 0.0f, 1.0f) * (float)WEIGHT_STEPS;
    int wi = (int)wpos;
    if (wi > WEIGHT_STEPS - 1) wi = WEIGHT_STEPS - 1;
    const float wf = wpos - (float)wi;
    for (int k = 0; k < COLOR_PEAKS; k++) {
      const int j = k + 1;
      const float w = weight_lut[wi][j] + wf * (weight_lut[wi + 1][j] - weight_lut[wi][j]);
      pk_gain[k] = FILTER_COLOR * fclamp(order - (float)j, 0.0f, 1.0f) * w * damp_pk;   // damp_pk: unity peak
    }
  }
  // depth after the sweep-speed ceiling; slope = engine |dZ/dt| bound (per second)
  float CapDepth(float depth, float slope) const {
    const float oct_per_s = depth * FILTER_OCTAVES * slope;
    return oct_per_s > FILTER_MAX_OCT_S ? depth * FILTER_MAX_OCT_S / oct_per_s : depth;
  }
  // oct = cutoff offset from FILTER_CENTER_HZ in octaves (slow + audio layer)
  float Process(float x, float oct, bool on) {
    const float pos = (center_oct + oct) / span_oct;
    const float f = LutRead(svf_lut, FILTER_LUT_N, pos);
    const float damp = fminf(damp_res, fminf(2.0f, 2.0f / f - f * 0.5f));
    float out_low = 0.0f;
    for (int k = 0; k < 2; k++) {                // two passes, as Svf does
      const float notch = x - damp * band;
      low += f * band;
      const float high = notch - low;
      band += f * high;
      out_low += 0.5f * low;
    }
    float color = 0.0f;                          // zeta resonance peaks (band-pass, parallel)
    for (int k = 0; k < COLOR_PEAKS; k++) {
      if (pk_gain[k] <= 0.0f) continue;
      const float fk = LutRead(svf_lut, FILTER_LUT_N, pos + pk_pos[k]);
      const float dk = fminf(damp_pk, fminf(2.0f, 2.0f / fk - fk * 0.5f));
      float out_band = 0.0f;
      for (int n = 0; n < 2; n++) {
        const float notch = x - dk * pk_band[k];
        pk_low[k] += fk * pk_band[k];
        const float high = notch - pk_low[k];
        pk_band[k] += fk * high;
        out_band += 0.5f * pk_band[k];
      }
      color += pk_gain[k] * out_band;
    }
    // peaks sit above the cutoff, where the low-pass is ~180 deg behind:
    // subtracting them makes them add to it instead of notching it out
    return en.Mix(x, level * (out_low - color), on);
  }
};

// 5 Tremolo: gain dips below unity as the engine falls
struct ZTremolo {
  float d = 0.0f, makeup = 1.0f;
  Enable en;
  void Init() { en.Init(); }
  void SetDepth(float depth) {                 // once per engine tick
    d = TREM_DEPTH_MAX * depth;
    makeup = powf(1.0f - 0.5f * d, -0.5f * TREM_MAKEUP);
  }
  // ring = audio-layer AM amount (0..1), za = audio readout
  float Process(float x, float z, float ring, float za, bool on) {
    const float g = fclamp(1.0f - d * (0.5f - 0.5f * z), 0.0f, 1.0f);
    const float am = (1.0f - ring * (0.5f - 0.5f * fclamp(za, -1.0f, 1.0f)))
                     / (1.0f - 0.5f * TREM_MAKEUP * ring);   // AM average restored like the slow trem
    return en.Mix(x, x * g * am * makeup, on);
  }
};

// 6 Drive level: holds the level against the drive's squash, then rises with A5
struct DriveLevel {
  float target = 1.0f, gain = 1.0f, coef = 0.001f;
  void Init() { coef = CoefFromMs(PARAM_GLIDE_MS, sample_rate); }
  void SetDrive(float k) { target = DbToGain((DRIVE_MAKEUP_DB + DRIVE_RISE_DB) * k); }   // once per engine tick
  float Process(float x) { fonepole(gain, target, coef); return x * gain; }            // glides per sample
};

// 8 Post boost + soft limiter, after the mix
struct OutputStage {
  float boost = 1.0f;
  void Init() { boost = DbToGain(POST_BOOST_DB); }
  float Process(float x) const {
    x *= boost;
    const float a = fabsf(x);
    if (a <= LIMIT_KNEE) return x;
    const float room = LIMIT_CEIL - LIMIT_KNEE, t = (a - LIMIT_KNEE) / room;
    const float y = LIMIT_KNEE + room * t / (1.0f + t);
    return x < 0.0f ? -y : y;
  }
};

// 7 Mix
struct DryWet {
  float mix = 0.5f, coef = 0.001f;
  void Init() { coef = CoefFromMs(PARAM_GLIDE_MS, sample_rate); }
  float Process(float dry, float wet, float target) { fonepole(mix, target, coef); return dry + mix * (wet - dry); }
};

ZetaEngine engine;
AudioZeta audio_layer;
PreCondition pre;
ZetaBoost boost;
ZetaBoost post_boost;
ZChorus chorus;
Phaser6 phaser;
ResFilter filter_lp;
ZTremolo trem;
DriveLevel drive_level;
OutputStage output_stage;
DryWet drywet;

// =============================================================================
// CONTROLS: knob -> parameter
// =============================================================================
float RateTarget(float k)   { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float DepthTarget(float k)  { return powf(k, DEPTH_CURVE); }
float OrderTarget(float k)  { return 1.0f + 7.0f * k; }
float DriveTarget(float k)  { return DRIVE_MIN_DB + (DRIVE_MAX_DB - DRIVE_MIN_DB) * k; }
float PostDriveTarget(float k) { return POST_DRIVE_MIN_DB + (POST_DRIVE_MAX_DB - POST_DRIVE_MIN_DB) * k; }

// knob 0..1 after the pots' real travel (KNOB_FULL_SCALE)
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }

// smoothed engine parameters (tick rate)
float rate_s = 0.5f, depth_s = 0.5f, order_s = 1.0f, decay_s = 0.0f, drive_s = 0.0f;
float drive_k = 0.0f;        // A5 0..1, smoothed
float phaser_depth = 0.5f;   // depth_s after the phaser speed ceiling
float filter_depth = 0.5f;   // depth_s after the filter speed ceiling
float rate_coef = 0.01f, param_coef = 0.01f;
int tick_pos = ZETA_TICK;   // forces an engine tick on the first sample
bool audio_on = false;      // FS2 tap toggles the audio layer
float pre_boost = 1.0f;     // PRE_BOOST_DB as a gain

// =============================================================================
// AUDIO (48-sample blocks; engine ticks every ZETA_TICK samples)
// =============================================================================
void AudioCallback(float** in, float** out, size_t size) {
  terrarium.Process();
  const bool on_ch = terrarium.Switch(SW_CHORUS), on_ph = terrarium.Switch(SW_PHASER);
  const bool on_tr = terrarium.Switch(SW_TREM),   on_fi = terrarium.Switch(SW_FILTER);
  const float mix_target = KnobScaled(KNOB_6);
  if (terrarium.FootswitchTapped(FOOTSWITCH_2)) audio_on = !audio_on;

  for (size_t i = 0; i < size; i++) {
    if (tick_pos >= ZETA_TICK) {                     // engine update
      tick_pos = 0;
      fonepole(rate_s, RateTarget(KnobScaled(KNOB_1)), rate_coef);
      fonepole(depth_s, DepthTarget(KnobScaled(KNOB_2)), param_coef);
      fonepole(order_s, OrderTarget(KnobScaled(KNOB_3)), param_coef);
      fonepole(decay_s, KnobScaled(KNOB_4), param_coef);
      fonepole(drive_k, KnobScaled(KNOB_5), param_coef);
      drive_s = DriveTarget(drive_k);
      engine.Tick(rate_s, order_s, decay_s, SPREAD);
      audio_layer.Tick(rate_s, order_s, decay_s);
      phaser_depth = phaser.CapDepth(depth_s, engine.slope_bound);
      filter_depth = filter_lp.CapDepth(depth_s, engine.slope_bound);
      filter_lp.SetColor(order_s, decay_s);
      trem.SetDepth(depth_s);
      boost.SetMod(engine.z[2], depth_s, drive_s);  // in step with the tremolo readout
      post_boost.SetMod(engine.z[3], depth_s, PostDriveTarget(drive_k));   // rides the filter readout
      drive_level.SetDrive(drive_k);
      terrarium.SetLed(LED_2, terrarium.EffectOn() && engine.z[0] > 0.0f);
    }
    const float frac = (float)tick_pos / (float)ZETA_TICK;
    tick_pos++;

    const float dry = in[0][i] * pre_boost;                                       // PRE_BOOST_DB
    float x = pre.Process(dry);                                                   // 1
    x = boost.Process(x, frac);                                                   // 1b
    const float layer = audio_layer.Process(audio_on) * depth_s;                  // audio layer
    const float* za = audio_layer.za;
    x = chorus.Process(x, engine.Read(0, frac), depth_s, engine.slope_bound,
                       layer * AUDIO_CHORUS_MS * za[0], on_ch);                   // 2
    x = phaser.Process(x, engine.Read(1, frac), phaser_depth,
                       layer * AUDIO_PHASER_OCT * za[1], on_ph);                  // 3
    x = filter_lp.Process(x, FILTER_OCTAVES * filter_depth * engine.Read(3, frac)
                             + layer * AUDIO_FILTER_OCT * za[3], on_fi);          // 4
    x = trem.Process(x, engine.Read(2, frac), layer * AUDIO_TREM_DEPTH, za[2], on_tr); // 5
    x = post_boost.Process(x, frac);                                              // 5b
    x = drive_level.Process(x);                                                   // 6
    x = drywet.Process(dry, x, mix_target);                                       // 7
    x = output_stage.Process(x);                                                  // 8
    out[0][i] = terrarium.Output(in[0][i], x);                                    // bypass (untouched dry)
    out[1][i] = out[0][i];
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float tick_rate = sample_rate / (float)ZETA_TICK;
  terrarium.Init();

  InitTables();
  rate_coef = CoefFromMs(RATE_GLIDE_MS, tick_rate);
  param_coef = CoefFromMs(PARAM_GLIDE_MS, tick_rate);
  rate_s = RateTarget(KnobScaled(KNOB_1));
  depth_s = DepthTarget(KnobScaled(KNOB_2));
  order_s = OrderTarget(KnobScaled(KNOB_3));
  decay_s = KnobScaled(KNOB_4);
  drive_k = KnobScaled(KNOB_5);
  drive_s = DriveTarget(drive_k);
  audio_layer.Init();
  pre.Init();
  boost.Init(BOOST_SWING_DB, BOOST_LEVEL_FOLLOW);
  post_boost.Init(POST_SWING_DB, POST_LEVEL_FOLLOW);
  chorus.Init();
  phaser.Init();
  filter_lp.Init();
  trem.Init();
  drive_level.Init();
  output_stage.Init();
  pre_boost = DbToGain(PRE_BOOST_DB);
  drywet.Init();

  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
