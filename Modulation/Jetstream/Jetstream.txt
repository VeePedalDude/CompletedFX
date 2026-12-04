// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// JETSTREAM - a classic flanger with every control put to work
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// A copy of your signal is delayed by a fraction of a millisecond to ~20 ms and mixed
// back in. Where the two cancel you get notches; sweeping the delay sweeps the notches:
// the jet. Manual says where the sweep sits, Width how far it travels, Rate how fast.
//
// CONTROLS
//   KNOB_1 Manual      where the sweep is centred, 0.2-10 ms (Width at 0 = a parked flange)
//   KNOB_2 Width       how far the sweep travels around Manual, 0-4 octaves
//   KNOB_3 Rate        sweep speed, 0.03-8 Hz. In Envelope mode: how fast it falls back
//   KNOB_4 Regen       feedback: rings, screams near the top, never clips
//   KNOB_5 Color       tone of the flanged copy: dark and woolly CCW, glassy CW. Each
//                      feedback pass gets darker, like an old bucket-brigade flanger
//   KNOB_6 Mix         dry to wet. Noon = classic 50/50 (deepest notches), CW = pitch vibrato.
//                      The deep bass stays clean at every setting
//   SWITCH_1 (D10)     Regen polarity: off = positive (metallic), on = negative (hollow)
//   SWITCH_2 (D9)      Through-zero: the dry is delayed too, so the sweep passes through
//                      zero: the tape-flange whoosh with a full cancel in the middle
//   SWITCH_3 (D8)      Envelope: your picking drives the sweep instead of the LFO
//   SWITCH_4 (D7)      Shape: every flip (either way) steps to the next sweep shape:
//                      1 Triangle  2 Sine  3 Rise  4 Fall  5 Square glide  6 Drift  7 Steps
//                      LED_2 blinks the shape's number. Power-up = Triangle
//   FOOTSWITCH_1       bypass (LED_1)
//   FOOTSWITCH_2       tap = tap tempo (one sweep per tap; turn Rate to take over again),
//                      hold = freeze the sweep where it is
//   LED_2              blinks once per sweep, solid while frozen
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 Sweep (LFO or envelope) > 2 Flange line (Color + Regen loop)
//      > 3 Through-zero dry > 4 Mix (deep bass kept clean) + level keeper
//      > 5 Conditioning + limiter > 6 Bypass > out
//
// Tweak values in the TWEAK ZONE only. Each shows its unit and a safe range.
// =============================================================================
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- 0 Conditioning (in and out) and soft gate ------------------------------------------
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz, rumble and DC cut. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz, ultrasonic cut. Safe 10000..20000
const float PRE_BOOST_DB      = 0.0f;     // dB, gain into the pedal (dry and effect). Safe -12..+18
const float POST_BOOST_DB     = 0.0f;     // dB, gain at the output, before the limiter. Safe -12..+12
const float GATE_THRESHOLD_DB = -65.0f;   // dBFS, hiss below this is turned down. Safe -90..-50
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 0.1f;     // ms, opens on the first loud sample. Safe 0.05..2
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- 1 Sweep ------------------------------------------------------------------------------
const float MANUAL_MIN_MS     = 0.2f;     // ms, sweep centre at Manual CCW. Safe 0.1..1
const float MANUAL_MAX_MS     = 10.0f;    // ms, at Manual CW. Safe 4..15
const float WIDTH_MAX_OCT     = 4.0f;     // octaves the sweep travels at Width CW. Safe 1..6
const float DELAY_FLOOR_MS    = 0.05f;    // ms, shortest delay; a wide sweep slides up to fit. Safe 0.03..0.3
const float DELAY_CEIL_MS     = 20.0f;    // ms, longest delay; a wide sweep slides down to fit (line holds 21 ms). Safe 10..20
const float RATE_MIN_HZ       = 0.03f;    // Hz, sweep at Rate CCW (33 s per sweep). Safe 0.01..0.2
const float RATE_MAX_HZ       = 8.0f;     // Hz, at Rate CW. Safe 2..12
const float SHAPE_FADE_MS     = 60.0f;    // ms, a new shape crossfades in (no jump). Safe 20..200
const float RAMP_RETURN       = 0.15f;    // share of a Rise/Fall cycle spent gliding back. Safe 0.05..0.5
const float SQUARE_EDGE       = 0.25f;    // Square glide: lower = harder jumps between the ends. Safe 0.1..1
const float STEP_GLIDE        = 0.12f;    // share of a Steps cycle spent gliding to the next spot. Safe 0.03..0.5
const float SWEEP_MAX_BEND    = 0.12f;    // most the sweep may bend pitch (0.12 = 12%): a wide, long sweep at a fast
                                          // Rate slows down to stay a flange, not a seasick vibrato. Safe 0.03..0.5
const float CORNER_ROUND      = 12.0f;    // rounds every shape's corners (smoothing at this many x the Rate), so the
                                          // sweep never jumps pitch at a turnaround. Lower = rounder. Safe 6..40

// --- 2 Envelope (SWITCH_3) ----------------------------------------------------------------
const float ENV_ATTACK_MS      = 5.0f;     // ms, how fast a pick pushes the sweep up. Safe 1..30
const float ENV_RELEASE_MIN_MS = 40.0f;    // ms, fall-back time at Rate CW. Safe 10..200
const float ENV_RELEASE_MAX_MS = 2000.0f;  // ms, fall-back time at Rate CCW. Safe 500..5000
const float ENV_FLOOR_DB       = -50.0f;   // dBFS, playing this quiet = bottom of the sweep. Safe -70..-30
const float ENV_TOP_DB         = -12.0f;   // dBFS, this loud = top of the sweep. Safe -30..0
const float MODE_FADE_MS       = 50.0f;    // ms, LFO <-> envelope crossfade. Safe 10..200

// --- 3 Regen, Color, Through-zero -----------------------------------------------------------
const float REGEN_MAX         = 0.95f;    // feedback at Regen CW. Safe 0..0.98
const float LOOP_CEILING      = 0.7f;     // level where the loop starts to round off (no clipping). Safe 0.3..0.9
const float LOOP_LOWCUT_HZ    = 120.0f;   // Hz, the bass doesn't regenerate (no boom building up). Safe 40..250
const float COLOR_DARK_HZ     = 1200.0f;  // Hz, flanged copy's tone at Color CCW. Safe 500..3000
const float COLOR_BRIGHT_HZ   = 16000.0f; // Hz, at Color CW. Safe 6000..18000
const float NOTCH_KEEP_MAX    = 0.6f;     // the copy is lifted by (1 + Regen) so Regen doesn't fill the notches in,
                                          // up to this much Regen. Safe 0..0.95
const float POLARITY_FADE_MS  = 20.0f;    // ms, Regen polarity flips through zero, no pop. Safe 5..100
const float TZ_FADE_MS        = 30.0f;    // ms, the dry crossfades into/out of through-zero. Safe 10..100

// --- 4 Mix and level ----------------------------------------------------------------------
const float BASS_KEEP_HZ      = 150.0f;   // Hz, below this the output stays clean at every Mix. Safe 60..250
const float KEEPER_MAX_DB     = 6.0f;     // dB, most the level keeper lifts a mix that cancels itself. Safe 0..12
const float KEEPER_CUT_DB     = 18.0f;    // dB, most it trims ringing Regen peaks. Safe 0..24
const float KEEPER_MS         = 300.0f;   // ms, how slowly it adjusts (slow = no pumping). Safe 100..2000

// --- 5 Output -----------------------------------------------------------------------------
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------
const float PARAM_GLIDE_MS    = 40.0f;    // ms knob smoothing. Safe 5..200
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter press = tap, longer = hold (freeze). Safe 150..600
const float TAP_MAX_MS        = 3000.0f;  // ms, taps further apart than this start a new count. Safe 1000..5000
const float TAP_RELEASE_KNOB  = 0.05f;    // Rate knob moved this far (0..1) takes over from tap tempo. Safe 0.02..0.2
const float SWEEP_BLINK_MS    = 30.0f;    // ms LED_2 lights once per sweep. Safe 10..80
const float SHAPE_BLINK_MS    = 150.0f;   // ms per blink when LED_2 counts out the shape. Safe 80..300
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// =============================================================================
// PINS + HARDWARE (Terrarium helper, no need to edit)
//   Knobs A1-A6, switches D10 D9 D8 D7, footswitches D25 D26, LEDs D22 D23. Mono.
// =============================================================================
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

// control jobs
const int K_MANUAL = KNOB_1, K_WIDTH = KNOB_2, K_RATE = KNOB_3, K_REGEN = KNOB_4, K_COLOR = KNOB_5, K_MIX = KNOB_6;
const int S_NEGATIVE = SWITCH_1, S_THROUGH_ZERO = SWITCH_2, S_ENVELOPE = SWITCH_3, S_SHAPE = SWITCH_4;
const int F_TAP = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int LINE_SIZE = 1024;                // samples per delay line (21 ms)
const float TWO_PI_F = 2.0f * PI_F;
const float HALF_PI_F = 0.5f * PI_F;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;
float samples_per_ms = 48.0f;

float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float OnePoleCoef(float hz) { return 1.0f - expf(-TWO_PI_F * hz / sample_rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// block-rate value, ramped per sample
struct Ramp {
  float v = 0.0f, step = 0.0f;
  void To(float target) { step = (target - v) / block_size; }
  void Jump(float target) { v = target; step = 0.0f; }
  float Next() { v += step; return v; }
};

// 12 dB/oct low cut (high = true) or high cut
struct Pass2 {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Init(bool high, float hz) {
    const float w0 = TWO_PI_F * hz / sample_rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    const float k = high ? (1.0f + c) * 0.5f : (1.0f - c) * 0.5f;
    b0 = k / na0; b1 = (high ? -2.0f * k : 2.0f * k) / na0; b2 = k / na0;
    a1 = -2.0f * c / na0; a2 = (1.0f - al) / na0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 0 / 5 Conditioning
struct Conditioner {
  Pass2 low_cut, high_cut; float gain = 1.0f;
  void Init(float boost_db) { gain = DbToGain(boost_db); low_cut.Init(true, INPUT_LOWCUT_HZ); high_cut.Init(false, INPUT_HICUT_HZ); }
  float Process(float x) { return high_cut.Process(low_cut.Process(x * gain)); }
};

// 0 Soft gate: opens on the first loud sample, closes gently, never a hard mute
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.2f, close_c = 0.0001f;
  float open_level = 0.001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
    open_level = DbToGain(GATE_THRESHOLD_DB);
  }
  void Update() {
    const float under = GATE_THRESHOLD_DB - 20.0f * log10f(env + 1e-9f);
    target = DbToGain(under > 0.0f ? -fminf(GATE_RANGE_DB, under * (GATE_RATIO - 1.0f)) : 0.0f);
  }
  float Process(float x) {
    const float ax = fabsf(x);
    env += (ax > env ? env_att : env_rel) * (ax - env);
    if (env > open_level) target = 1.0f;
    gain += (target > gain ? open_c : close_c) * (target - gain);
    return x * gain;
  }
};

// 1 Sweep LFO: 0 = bottom of the sweep, 1 = top. Seven shapes; a new shape crossfades in.
enum SweepShape { TRIANGLE = 0, SINE, RISE, FALL, SQUARE, DRIFT, STEPS, SHAPE_COUNT };
struct SweepLfo {
  float phase = 0.25f, from = 0.5f, to = 0.5f, fade = 1.0f, fade_step = 0.001f, round1 = 0.5f, round2 = 0.5f;
  int shape = TRIANGLE, old_shape = TRIANGLE;
  uint32_t seed = 22222u;
  bool wrapped = false;                                             // true for the sample a new sweep starts
  void Init() { fade_step = 1.0f / (SHAPE_FADE_MS * 0.001f * sample_rate); }
  float Random() { seed = seed * 1664525u + 1013904223u; return (float)(seed >> 8) * (1.0f / 16777216.0f); }
  void SetShape(int s) { old_shape = shape; shape = s; fade = 0.0f; }
  float Steepness() const {                                        // fastest the shape moves, per cycle
    switch (shape) {
      case SINE:   return PI_F;
      case RISE: case FALL: return HALF_PI_F / RAMP_RETURN;
      case SQUARE: return PI_F / (SQUARE_EDGE * tanhf(1.0f / SQUARE_EDGE));
      case DRIFT:  return HALF_PI_F;
      case STEPS:  return HALF_PI_F / STEP_GLIDE;
      default:     return 2.0f;
    }
  }
  static float Ease(float t) { return 0.5f - 0.5f * cosf(PI_F * t); }   // 0..1 with no corners
  float Value(int s, float p) const {
    switch (s) {
      case SINE:   return 0.5f - 0.5f * cosf(TWO_PI_F * p);
      case RISE:   return p < 1.0f - RAMP_RETURN ? p / (1.0f - RAMP_RETURN) : 1.0f - Ease((p - (1.0f - RAMP_RETURN)) / RAMP_RETURN);
      case FALL:   return 1.0f - Value(RISE, p);
      case SQUARE: return 0.5f + 0.5f * tanhf(sinf(TWO_PI_F * p) / SQUARE_EDGE) / tanhf(1.0f / SQUARE_EDGE);
      case DRIFT:  return Lerp(from, to, Ease(p));                    // a new random spot each cycle, smoothly
      case STEPS:  return Lerp(from, to, Ease(fminf(1.0f, p / STEP_GLIDE)));   // jump (gliding) and hold
      default:     return p < 0.5f ? 2.0f * p : 2.0f - 2.0f * p;      // TRIANGLE
    }
  }
  float Next(float inc, float round_c) {                            // inc = sweeps per sample (0 = frozen)
    phase += inc; wrapped = false;
    if (phase >= 1.0f) { phase -= 1.0f; from = to; to = Random(); wrapped = true; }
    float v = Value(shape, phase);
    if (fade < 1.0f) { v = Lerp(Value(old_shape, phase), v, fade); fade += fade_step; }
    round1 += round_c * (v - round1); round2 += round_c * (round1 - round2);   // round the corners
    return round2;
  }
};

// 1 Envelope: picking level mapped onto the sweep (quiet = bottom, loud = top)
struct EnvelopeSweep {
  float env = 0.0f, att = 0.01f, rel = 0.0001f;
  void Init() { att = 1.0f - expf(-1.0f / (ENV_ATTACK_MS * 0.001f * sample_rate)); }
  void SetRelease(float ms) { rel = 1.0f - expf(-1.0f / (ms * 0.001f * sample_rate)); }
  void Process(float x) { const float a = fabsf(x); env += (a > env ? att : rel) * (a - env); }
  float Position() const { return Clamp((20.0f * log10f(env + 1e-9f) - ENV_FLOOR_DB) / (ENV_TOP_DB - ENV_FLOOR_DB), 0.0f, 1.0f); }
};

// 2 Flange line: the copy is read at the swept delay; Color darkens what goes in, so the
//   copy is darker and each Regen pass darker still. The loop rounds off, never clips.
float SoftBound(float x) {
  const float a = fabsf(x);
  if (a <= LOOP_CEILING) return x;
  const float r = 1.0f - LOOP_CEILING;
  return copysignf(LOOP_CEILING + r * tanhf((a - LOOP_CEILING) / r), x);
}
DelayLine<float, LINE_SIZE> flange_line, dry_line;
struct FlangeLoop {
  float color = 0.0f, color_c = 0.5f;
  Pass2 low_cut;
  void Init() { low_cut.Init(true, LOOP_LOWCUT_HZ); }
  float Process(float x, float delay, float regen) {                 // delay in samples
    const float wet = flange_line.ReadHermite(delay);
    color += color_c * (x + regen * low_cut.Process(wet) - color);   // Color, on the way in (no bass regen)
    flange_line.Write(SoftBound(color));
    return wet;
  }
};

// 4 Level keeper: Regen peaks pile up, notches cancel. It compares the mixed output with what
//   goes in and slowly evens it out with one gain on dry and wet together (notches keep their
//   depth), and holds still when you stop playing so the tails ring out untouched.
struct LevelKeeper {
  float in_env = 0.0f, out_env = 0.0f, gain_db = 0.0f, env_c = 0.001f, gate = 0.003f;
  Ramp gain;
  void Init() { env_c = 1.0f - expf(-1.0f / (0.1f * sample_rate)); gain.Jump(1.0f); gate = DbToGain(-75.0f); }
  void Update(float c) {                                           // once per block
    if (in_env > gate && out_env > 1e-6f) {
      const float want = Clamp(20.0f * log10f(in_env / out_env), -KEEPER_CUT_DB, KEEPER_MAX_DB);
      gain_db += c * (want - gain_db);
    }
    gain.To(DbToGain(gain_db));
  }
  float Process(float in, float mixed) {
    in_env += env_c * (fabsf(in) - in_env); out_env += env_c * (fabsf(mixed) - out_env);
    return mixed * gain.Next();
  }
};

// 5 Output limiter (gain riding, no clipping)
struct OutputLimiter {
  float look[64] = {0}; int w = 0, delay = 48;
  float ceiling = 1.0f, env = 0.0f, gain = 1.0f, rel = 0.0001f, att = 0.1f;
  void Init() {
    ceiling = DbToGain(LIMIT_DBFS);
    delay = (int)(LIMIT_LOOKAHEAD_MS * 0.001f * sample_rate);
    if (delay > 63) delay = 63;
    if (delay < 1) delay = 1;
    rel = 1.0f - expf(-1.0f / (LIMIT_RELEASE_MS * 0.001f * sample_rate));
    att = 1.0f - expf(-5.0f / (float)delay);
  }
  float Process(float x) {
    look[w] = x;
    const float delayed = look[(w - delay) & 63];
    w = (w + 1) & 63;
    const float ax = fabsf(x);
    env = ax > env ? ax : env + rel * (ax - env);
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);
    return fmaxf(-1.0f, fminf(1.0f, delayed * gain));
  }
};

// FOOTSWITCH_2: tap (short press, counted on release) or hold; a change must stay put FOOT_DEBOUNCE_MS
struct TapHold {
  bool stable = false, holding = false, tapped = false; float change_ms = 0.0f, held_ms = 0.0f;
  void Update(bool raw) {
    tapped = false;
    if (raw != stable) {
      change_ms += block_ms;
      if (change_ms >= FOOT_DEBOUNCE_MS) {
        stable = raw; change_ms = 0.0f;
        if (stable) held_ms = 0.0f;
        else { if (!holding) tapped = true; holding = false; }
      }
    } else change_ms = 0.0f;
    if (stable) { held_ms += block_ms; if (held_ms >= FOOT_HOLD_MS) holding = true; }
  }
};

// tap tempo: one sweep per tap interval, until the Rate knob moves
struct TapTempo {
  float since_ms = 1e9f, hz = 1.0f, knob_at_tap = 0.0f; bool active = false;
  void Update(bool tapped, float rate_knob) {
    since_ms += block_ms;
    if (tapped) {
      if (since_ms <= TAP_MAX_MS) { hz = Clamp(1000.0f / since_ms, RATE_MIN_HZ, RATE_MAX_HZ); active = true; knob_at_tap = rate_knob; }
      since_ms = 0.0f;
    }
    if (active && fabsf(rate_knob - knob_at_tap) > TAP_RELEASE_KNOB) active = false;
  }
};

// LED_2: counts out the shape after a flip, solid while frozen, else one blink per sweep
struct SweepLed {
  float blink_ms = 0.0f, count_ms = 0.0f; int count = 0;
  void ShowShape(int shape) { count = shape + 1; count_ms = 2.0f * SHAPE_BLINK_MS * (float)count; }
  void Sweep() { blink_ms = SWEEP_BLINK_MS; }
  bool Update(bool frozen) {                                       // once per block, returns LED on/off
    blink_ms -= block_ms;
    if (count_ms > 0.0f) { count_ms -= block_ms; return fmodf(count_ms, 2.0f * SHAPE_BLINK_MS) > SHAPE_BLINK_MS; }
    return frozen || blink_ms > 0.0f;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
SweepLfo lfo;
EnvelopeSweep envelope;
FlangeLoop flange;
LevelKeeper keeper;
OutputLimiter limiter;
TapHold fs_tap;
TapTempo tap_tempo;
SweepLed sweep_led;
Pass2 wet_lowcut;
float bass_clean = 0.0f, bass_c = 0.01f;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float ManualMs(float k)   { return MANUAL_MIN_MS * powf(MANUAL_MAX_MS / MANUAL_MIN_MS, k); }
float WidthOct(float k)   { return WIDTH_MAX_OCT * k; }
float CentreMs(float manual_ms, float width_oct) {               // slides the centre so the whole sweep fits
  const float half = exp2f(0.5f * width_oct);                    // the line (a hard stop would jump pitch)
  return Clamp(manual_ms, DELAY_FLOOR_MS * half, DELAY_CEIL_MS / half);
}
float RateHz(float k)     { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float ReleaseMs(float k)  { return ENV_RELEASE_MAX_MS * powf(ENV_RELEASE_MIN_MS / ENV_RELEASE_MAX_MS, k); }
float RegenTarget(float k){ return REGEN_MAX * k; }
float ColorHz(float k)    { return COLOR_DARK_HZ * powf(COLOR_BRIGHT_HZ / COLOR_DARK_HZ, k); }

float manual_k = 0.5f, width_k = 0.5f, rate_k = 0.5f, regen_k = 0.0f, color_k = 0.5f, mix_k = 0.5f;
float param_coef = 0.1f, keeper_c = 0.003f, polarity_coef = 0.1f, tz_coef = 0.1f, env_mode_coef = 0.1f;
float polarity_t = 1.0f, tz_t = 0.0f, env_mode_t = 0.0f;
bool shape_switch = false;
int shape = TRIANGLE;
Ramp manual_r, width_r, regen_r, mix_r, tz_r, env_mode_r, env_pos_r;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();
  // knobs
  fonepole(manual_k, Knob(K_MANUAL), param_coef);
  fonepole(width_k, Knob(K_WIDTH), param_coef);
  fonepole(rate_k, Knob(K_RATE), param_coef);
  fonepole(regen_k, Knob(K_REGEN), param_coef);
  fonepole(color_k, Knob(K_COLOR), param_coef);
  fonepole(mix_k, Knob(K_MIX), param_coef);
  // footswitch 2: tap tempo / hold to freeze
  fs_tap.Update(terrarium.FootswitchPressed(F_TAP));
  tap_tempo.Update(fs_tap.tapped, rate_k);
  const bool frozen = fs_tap.holding;
  // switch 4 steps the shape on every flip
  const bool sw_shape = terrarium.Switch(S_SHAPE);
  if (sw_shape != shape_switch) { shape_switch = sw_shape; shape = (shape + 1) % SHAPE_COUNT; lfo.SetShape(shape); sweep_led.ShowShape(shape); }
  // targets for this block
  const float width_oct = WidthOct(width_k), centre_ms = CentreMs(ManualMs(manual_k), width_oct);
  const float bend_per_hz = centre_ms * 0.001f * exp2f(0.5f * width_oct) * 0.6931f * width_oct * lfo.Steepness();
  const float rate_hz = fminf(tap_tempo.active ? tap_tempo.hz : RateHz(rate_k), SWEEP_MAX_BEND / fmaxf(bend_per_hz, 1e-6f));
  const float lfo_inc = frozen ? 0.0f : rate_hz / sample_rate;
  const float round_c = frozen ? 0.0f : OnePoleCoef(CORNER_ROUND * rate_hz);
  envelope.SetRelease(ReleaseMs(rate_k));
  env_pos_r.To(envelope.Position());
  fonepole(polarity_t, terrarium.Switch(S_NEGATIVE) ? -1.0f : 1.0f, polarity_coef);
  fonepole(tz_t, terrarium.Switch(S_THROUGH_ZERO) ? 1.0f : 0.0f, tz_coef);
  fonepole(env_mode_t, terrarium.Switch(S_ENVELOPE) ? 1.0f : 0.0f, env_mode_coef);
  manual_r.To(centre_ms); width_r.To(width_oct);
  regen_r.To(RegenTarget(regen_k) * polarity_t); mix_r.To(mix_k);
  tz_r.To(tz_t); env_mode_r.To(env_mode_t);
  flange.color_c = OnePoleCoef(ColorHz(color_k));
  keeper.Update(keeper_c);

  bool new_sweep = false;
  for (size_t n = 0; n < size; n++) {
    const float dry = in[0][n];
    const float x = gate.Process(in_cond.Process(dry));                         // 0
    if (!frozen) envelope.Process(x);
    const float lfo_pos = lfo.Next(lfo_inc, round_c);                           // 1 sweep position 0..1
    new_sweep |= lfo.wrapped;
    const float pos = Lerp(lfo_pos, env_pos_r.Next(), env_mode_r.Next());
    const float manual_ms = manual_r.Next();
    const float delay_ms = Clamp(manual_ms * exp2f(width_r.Next() * (pos - 0.5f)), DELAY_FLOOR_MS, DELAY_CEIL_MS);
    const float regen = regen_r.Next();
    const float wet = (1.0f + Clamp(regen, -NOTCH_KEEP_MAX, NOTCH_KEEP_MAX)) * flange.Process(x, delay_ms * samples_per_ms, regen);   // 2
    const float late = dry_line.ReadHermite(manual_ms * samples_per_ms);        // 3 through-zero: the dry
    dry_line.Write(x);                                                          //   sits at the sweep's centre
    const float s = Lerp(x, late, tz_r.Next());
    bass_clean += bass_c * (s - bass_clean);                                    // 4 equal-power mix above
    const float top = s - bass_clean;                                           //   the bass (no dip at noon),
    const float m = mix_r.Next();                                               //   one level gain on both
    float y = keeper.Process(top, cosf(m * HALF_PI_F) * top + sinf(m * HALF_PI_F) * wet_lowcut.Process(wet));
    y += bass_clean;                                                            //   the deep bass stays clean
    y = limiter.Process(out_cond.Process(y));                                   // 5
    out[0][n] = terrarium.Output(dry, y);                                       // 6
    out[1][n] = out[0][n];
  }
  if (new_sweep) sweep_led.Sweep();
  terrarium.SetLed(LED_2, sweep_led.Update(frozen));
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  samples_per_ms = sample_rate * 0.001f;
  block_size = (float)DAISY.AudioBlockSize();
  const float block_rate = sample_rate / block_size;
  block_ms = 1000.0f / block_rate;
  terrarium.Init();
  param_coef = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  keeper_c = CoefFromMs(KEEPER_MS, block_rate);
  polarity_coef = CoefFromMs(POLARITY_FADE_MS, block_rate);
  tz_coef = CoefFromMs(TZ_FADE_MS, block_rate);
  env_mode_coef = CoefFromMs(MODE_FADE_MS, block_rate);
  in_cond.Init(PRE_BOOST_DB); out_cond.Init(POST_BOOST_DB); gate.Init(); limiter.Init();
  lfo.Init(); envelope.Init(); flange.Init(); keeper.Init();
  flange_line.Init(); dry_line.Init();
  wet_lowcut.Init(true, BASS_KEEP_HZ); bass_c = OnePoleCoef(BASS_KEEP_HZ);
  manual_k = Knob(K_MANUAL); width_k = Knob(K_WIDTH); rate_k = Knob(K_RATE);
  regen_k = Knob(K_REGEN); color_k = Knob(K_COLOR); mix_k = Knob(K_MIX);
  shape_switch = terrarium.Switch(S_SHAPE);                         // the position at power-up isn't a flip
  polarity_t = terrarium.Switch(S_NEGATIVE) ? -1.0f : 1.0f;
  manual_r.Jump(CentreMs(ManualMs(manual_k), WidthOct(width_k))); width_r.Jump(WidthOct(width_k));
  regen_r.Jump(RegenTarget(regen_k) * polarity_t); mix_r.Jump(mix_k);
  flange.color_c = OnePoleCoef(ColorHz(color_k));
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
