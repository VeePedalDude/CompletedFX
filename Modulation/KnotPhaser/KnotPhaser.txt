// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// KnotPhaser - phaser steered by a bead winding a torus knot
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
// Rebuild of Mobius Phaser V2 with a torus-knot modulation engine.
//
// HOW IT WORKS
//   A bead winds a (KNOT_P, KNOT_Q) torus knot: Q times round the tube for every P times
//   round the ring (default 2,3 = trefoil). Its position drives everything:
//   - Round the tube:  the sweep. Notches rise over the top of the tube, fall underneath.
//   - Round the ring:  the stage spread breathes, wider on one side of the ring.
//   - Outer / inner rim: the bead runs faster on the outer rim (octave up louder, crush
//     lighter) and slower on the inner rim (octave down louder, crush heavier).
//   - Ribs on the tube: the stutter chops once per rib, open longer over the top.
//
// CONTROLS
//   KNOB_1 Rate        sweep speed (tube windings per second)
//   KNOB_2 Depth       how far the notches sweep
//   KNOB_3 Spread      stage spread; with an octave switch on, also the octave level
//   KNOB_4 Drive       CCW clean, CW saturated
//   KNOB_5 Resonance   feedback (notches stay deep at any setting)
//   KNOB_6 Level       output, noon = unity
//   SWITCH_1 (D10)     Crush
//   SWITCH_2 (D9)      Stutter
//   SWITCH_3 (D8)      Octave up
//   SWITCH_4 (D7)      Octave down
//   FOOTSWITCH_1       tap = bypass on/off, hold = flip it while held (LED_1 = effect on)
//   FOOTSWITCH_2       tap = freeze the motion on/off, hold = freeze while held
//                      (LED_2 solid = frozen, flashing = held)
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 Octaves > 2 Drive > 4 Phaser (3 Knot engine moves it)
//      > 5 Stutter > 6 Crush > 7 Level > 8 Conditioning + limiter > 9 Bypass > out
//
// Tweak values in the TWEAK ZONE only. Each shows its unit and a safe range.
// =============================================================================
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- Conditioning (in and out) and soft gate -------------------------------------
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz, rumble and DC cut. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz, ultrasonic cut. Safe 10000..20000
const float GATE_THRESHOLD_DB = -65.0f;   // dBFS, hiss below this is turned down. Safe -90..-50
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 0.1f;     // ms, opens on the first loud sample. Safe 0.05..2
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- Knot engine -----------------------------------------------------------------
const int   KNOT_P           = 2;        // times round the ring per knot (2,3 trefoil; try 2,5 3,4 3,5 2,7)
const int   KNOT_Q           = 3;        // times round the tube per knot. Keep P and Q with no common factor
const float RATE_MIN_HZ      = 0.05f;    // tube windings per second at Rate CCW. Safe 0.01..0.5
const float RATE_MAX_HZ      = 8.0f;     // at Rate CW. Safe 2..12
const float RATE_GLIDE_MS    = 200.0f;   // ms for speed to follow Rate. Safe 20..2000
const float FREEZE_GLIDE_MS  = 60.0f;    // ms to stop / restart on freeze. Safe 10..500
const float RING_SPREAD      = 0.5f;     // how much the spread breathes round the ring, 0 = steady. Safe 0..1
const float RIM_DEPTH        = 0.5f;     // octave and crush lean between outer and inner rim, 0 = steady. Safe 0..1

// --- Phaser ----------------------------------------------------------------------
const float SWEEP_CENTER_HZ  = 700.0f;   // Hz, middle of the sweep. Safe 300..1500
const float DEPTH_MAX_OCT    = 5.0f;     // octaves swept at Depth CW. Safe 1..6
const float SPREAD_MAX_OCT   = 2.0f;     // octaves between lowest and highest stage at Spread CW. Safe 0..3
const float STAGE_LOW_HZ     = 30.0f;    // Hz, lowest stage. Safe 20..80
const float STAGE_HIGH_HZ    = 12000.0f; // Hz, highest stage. Safe 6000..16000
const float FEEDBACK_MAX     = 0.9f;     // at Resonance CW. Safe 0..0.95
const float FEEDBACK_CURVE   = 2.0f;     // 2 = more resonance by noon. Safe 1..3
const float FEEDBACK_LOWCUT_HZ = 200.0f; // Hz, bass kept out of the feedback. Safe 80..400
const float PHASER_LEVEL     = 0.71f;    // phaser output level (0.71 = about as loud as bypass). Safe 0.5..1

// --- Drive -----------------------------------------------------------------------
const float DRIVE_MAX        = 20.0f;    // saturation at Drive CW (Drive CCW is fully clean). Safe 1..30
const float DRIVE_CURVE      = 2.0f;     // 2 = finer control near clean. Safe 1..3
const float DRIVE_MAKEUP_DB  = 14.0f;    // dB makeup at Drive CW. Safe 0..24

// --- Octaves (SWITCH_3 up, SWITCH_4 down; level on Spread) -------------------------
const float OCT_LEVEL_MAX    = 1.0f;     // octave level at Spread CW (1 = as loud as the guitar). Safe 0.2..2
const float OCT_DOWN_TRACK_HZ = 400.0f;  // Hz, the sub follows notes below this. Safe 150..500
const float OCT_DOWN_TONE_HZ = 600.0f;   // Hz, rounds the sub's square edges. Safe 150..1000
const float OCT_DOWN_HYST    = 0.15f;    // tracking hysteresis (share of the note level): less chatter. Safe 0.05..0.4
const float OCT_UP_TONE_HZ   = 5000.0f;  // Hz, high cut on the octave up. Safe 2000..10000

// --- Stutter (SWITCH_2) ----------------------------------------------------------
const int   STUTTER_RIBS     = 8;        // chops per tube winding (stutter rate = Rate x this). Safe 1..16
const float STUTTER_DUTY     = 0.5f;     // share of each rib that is open. Safe 0.2..0.8
const float STUTTER_DUTY_SWING = 0.2f;   // open longer over the top of the tube, shorter underneath. Safe 0..0.3
const float STUTTER_EDGE_MS  = 2.0f;     // ms, softens each chop (no clicks). Safe 0.5..10

// --- Crush (SWITCH_1) ------------------------------------------------------------
const int   CRUSH_HOLD_MAX   = 16;       // most samples held (sample-rate crush) on the inner rim. Safe 2..32
const float CRUSH_BITS_MIN   = 5.0f;     // fewest bits on the inner rim. Safe 3..10
const float CRUSH_BITS_MAX   = 10.0f;    // bits on the outer rim. Safe 6..14
const float CRUSH_MIX        = 0.6f;     // crushed share of the signal. Safe 0.1..1
const float CRUSH_FADE_MS    = 20.0f;    // ms, switching crush on/off. Safe 5..200

// --- Level and output --------------------------------------------------------------
const float LEVEL_RANGE_DB   = 12.0f;    // Level CCW = -this, CW = +this, noon = unity. Safe 6..18
const float LIMIT_DBFS       = -0.5f;    // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;   // ms (adds this latency). Safe 0.5..1.3

// --- Feel ------------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;    // ms knob smoothing. Safe 5..200
const float SWITCH_FADE_MS   = 15.0f;    // ms, octave / stutter switches fade in and out. Safe 5..100
const float FOOT_DEBOUNCE_MS = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS     = 220.0f;   // ms: shorter press = tap, longer = hold. Safe 120..600
const float FLASH_MS         = 120.0f;   // ms, LED_2 flash while freeze is held. Safe 50..300
const float KNOB_FULL_SCALE  = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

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
const int K_RATE = KNOB_1, K_DEPTH = KNOB_2, K_SPREAD = KNOB_3, K_DRIVE = KNOB_4, K_RES = KNOB_5, K_LEVEL = KNOB_6;
const int S_CRUSH = SWITCH_1, S_STUTTER = SWITCH_2, S_OCT_UP = SWITCH_3, S_OCT_DOWN = SWITCH_4;
const int F_BYPASS = FOOTSWITCH_1, F_FREEZE = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int STAGES = 6;
const float TWO_PI_F = 2.0f * PI_F;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;

float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float OnePoleCoef(float hz) { return 1.0f - expf(-TWO_PI_F * hz / sample_rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }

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

// 0 / 8 Conditioning
struct Conditioner {
  Pass2 low_cut, high_cut;
  void Init() { low_cut.Init(true, INPUT_LOWCUT_HZ); high_cut.Init(false, INPUT_HICUT_HZ); }
  float Process(float x) { return high_cut.Process(low_cut.Process(x)); }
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

// 1 Octave down: classic divide-by-two, tracked on the low notes with hysteresis (no chatter)
struct OctaveDown {
  float lp1 = 0.0f, lp2 = 0.0f, env = 0.0f, state = 1.0f, tone = 0.0f;
  float track_c = 0.03f, tone_c = 0.05f, rel_c = 0.001f; bool armed = false;
  void Init() {
    track_c = OnePoleCoef(OCT_DOWN_TRACK_HZ); tone_c = OnePoleCoef(OCT_DOWN_TONE_HZ);
    rel_c = 1.0f - expf(-1.0f / (0.05f * sample_rate));
  }
  float Process(float x) {
    lp1 += track_c * (x - lp1); lp2 += track_c * (lp1 - lp2);
    const float a = fabsf(lp2);
    env = a > env ? a : env + rel_c * (a - env);
    const float h = OCT_DOWN_HYST * env;
    if (lp2 < -h) armed = true;
    else if (armed && lp2 > h) { armed = false; state = -state; }   // flips once per note cycle: half the pitch
    tone += tone_c * (state * env - tone);
    return tone;
  }
};

// 1 Octave up: full-wave rectifier, body removed, highs tamed
struct OctaveUp {
  float pre = 0.0f, body = 0.0f, tone = 0.0f, pre_c = 0.3f, body_c = 0.01f, tone_c = 0.3f;
  void Init() { pre_c = OnePoleCoef(4000.0f); body_c = OnePoleCoef(20.0f); tone_c = OnePoleCoef(OCT_UP_TONE_HZ); }
  float Process(float x) {
    pre += pre_c * (x - pre);
    const float r = fabsf(pre);
    body += body_c * (r - body);
    tone += tone_c * (r - body - tone);
    return 2.0f * tone;
  }
};

// 2 Drive: clean at 0, smooth knee (low aliasing)
const float SAT_SCALE = 0.471f;
const float SAT_FLAT  = 8.0f / 15.0f / SAT_SCALE;
float Saturate(float x, float g, float inv_g) {
  const float u = SAT_SCALE * g * x;
  if (u > 1.0f) return SAT_FLAT * inv_g;
  if (u < -1.0f) return -SAT_FLAT * inv_g;
  const float u2 = u * u;
  return x * (1.0f - u2 * (2.0f / 3.0f) + u2 * u2 * 0.2f);
}

// 3 Knot engine: t runs 0..2pi once per knot; the tube angle is Q t, the ring angle P t
struct Knot {
  float speed = 0.0f, t = 0.0f, tube = 0.0f, tube_step = 0.0f;
  static float Wrap(float x) { while (x >= TWO_PI_F) x -= TWO_PI_F; while (x < 0.0f) x += TWO_PI_F; return x; }
  void Advance(float target_hz, float coef) {                       // once per block
    speed += coef * (target_hz - speed);                            // tube windings per second
    tube = Wrap((float)KNOT_Q * t);
    tube_step = TWO_PI_F * speed / sample_rate;
    t = Wrap(t + tube_step * block_size / (float)KNOT_Q);
  }
  float Height() const { return sinf(tube); }                       // +1 over the top of the tube, -1 underneath
  float Rim() const { return cosf(tube); }                          // +1 outer rim, -1 inner rim
  float Ring() const { return cosf((float)KNOT_P * t); }            // which side of the ring
};

// 4 Phaser: 6 allpass stages; the dry adds back after the feedback point, so notches stay deep
struct PhaseStages {
  float x1[STAGES] = {0}, y1[STAGES] = {0}, last = 0.0f, low = 0.0f;
  Ramp coef[STAGES];
  void Place(float log2_center, float spread_oct) {                 // once per block
    for (int i = 0; i < STAGES; i++) {
      const float u = -1.0f + 2.0f * (float)i / (float)(STAGES - 1);
      const float hz = fminf(STAGE_HIGH_HZ, fmaxf(STAGE_LOW_HZ, exp2f(log2_center + 0.5f * spread_oct * u)));
      const float k = tanf(PI_F * hz / sample_rate);
      coef[i].To((k - 1.0f) / (k + 1.0f));
    }
  }
  // x_low: x below FEEDBACK_LOWCUT_HZ. sqrt(1 - fb) keeps loudness level as Resonance rises.
  float Process(float x, float x_low, float fb, float lowcut) {
    low += lowcut * (last - low);
    const float in = x_low + sqrtf(1.0f - fb) * (x - x_low) + fb * (last - low);
    float s = in;
    for (int i = 0; i < STAGES; i++) {
      const float c = coef[i].Next();
      const float y = c * s + x1[i] - c * y1[i];
      x1[i] = s; y1[i] = y; s = y;
    }
    last = s;
    return PHASER_LEVEL * (in + s);
  }
};

// 5 Stutter: chops once per rib on the tube, soft edges
struct Stutter {
  float gate1 = 1.0f, gate = 1.0f, edge_c = 0.01f;                 // two smoothing stages: rounded edges
  void Init() { edge_c = 1.0f - expf(-2.0f / (STUTTER_EDGE_MS * 0.001f * sample_rate)); }
  float Process(float x, float tube, bool frozen, float amount) {
    float rib = tube * (float)STUTTER_RIBS / TWO_PI_F;
    rib -= floorf(rib);
    const float duty = STUTTER_DUTY + STUTTER_DUTY_SWING * sinf(tube);
    const float target = (frozen || rib < duty) ? 1.0f : 0.0f;
    gate1 += edge_c * (target - gate1);
    gate += edge_c * (gate1 - gate);
    return x * (1.0f - amount + amount * gate);
  }
};

// 6 Crush: sample hold + bit reduction (no dither: silence stays silent)
struct Crush {
  float held = 0.0f; int count = 0;
  float Process(float x, int hold, float step, float amount) {
    if (--count <= 0) {
      count = hold;
      held = floorf(x / step + 0.5f) * step;
    }
    return x + amount * (held - x);
  }
};

// 8 Output limiter (gain riding, no clipping)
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

// footswitch: tap (short press, acts on release) or hold; a change must stay put FOOT_DEBOUNCE_MS
struct TapHold {
  bool stable = false, latched = false, holding = false; float change_ms = 0.0f, held_ms = 0.0f;
  void Update(bool raw) {
    if (raw != stable) {
      change_ms += block_ms;
      if (change_ms >= FOOT_DEBOUNCE_MS) {
        stable = raw; change_ms = 0.0f;
        if (stable) held_ms = 0.0f;
        else { if (!holding) latched = !latched; holding = false; }
      }
    } else change_ms = 0.0f;
    if (stable) { held_ms += block_ms; if (held_ms >= FOOT_HOLD_MS) holding = true; }
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OctaveDown oct_down;
OctaveUp oct_up;
Knot knot;
PhaseStages phaser;
Stutter stutter;
Crush crush;
OutputLimiter limiter;
TapHold fs_bypass, fs_freeze;
Ramp drive_g, drive_ig, makeup, fb, level, up_g, down_g, stut_amt, crush_amt;
float x_low = 0.0f, flash_ms = 0.0f;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float RateTarget(float k)     { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float FeedbackTarget(float k) { return FEEDBACK_MAX * (1.0f - powf(1.0f - k, FEEDBACK_CURVE)); }
float DriveTarget(float k)    { return DRIVE_MAX * powf(k, DRIVE_CURVE); }
float MakeupTarget(float k)   { return DbToGain(DRIVE_MAKEUP_DB * powf(k, DRIVE_CURVE)); }
float LevelTarget(float k)    { return DbToGain(LEVEL_RANGE_DB * (2.0f * k - 1.0f)); }

float depth = 0.5f, spread = 0.5f, fb_t = 0.0f, drive_k = 0.0f, level_k = 0.5f;
float up_t = 0.0f, down_t = 0.0f, stut_t = 0.0f, crush_t = 0.0f;
float rate_coef, freeze_coef, param_coef, switch_coef, crush_coef, lowcut_coef;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();

  // footswitches
  fs_bypass.Update(terrarium.FootswitchPressed(F_BYPASS));
  fs_freeze.Update(terrarium.FootswitchPressed(F_FREEZE));
  terrarium.SetEffectOn(!fs_bypass.latched != fs_bypass.holding);
  const bool frozen = fs_freeze.latched || fs_freeze.holding;
  flash_ms = fs_freeze.holding && !fs_freeze.latched ? flash_ms + block_ms : 0.0f;
  terrarium.SetLed(LED_2, fs_freeze.latched || (fs_freeze.holding && fmodf(flash_ms, 2.0f * FLASH_MS) < FLASH_MS));

  // knobs and switches
  fonepole(depth, Knob(K_DEPTH), param_coef);
  fonepole(spread, Knob(K_SPREAD), param_coef);
  fonepole(fb_t, FeedbackTarget(Knob(K_RES)), param_coef);
  fonepole(drive_k, Knob(K_DRIVE), param_coef);
  fonepole(level_k, Knob(K_LEVEL), param_coef);
  fonepole(up_t, terrarium.Switch(S_OCT_UP) ? 1.0f : 0.0f, switch_coef);
  fonepole(down_t, terrarium.Switch(S_OCT_DOWN) ? 1.0f : 0.0f, switch_coef);
  fonepole(stut_t, terrarium.Switch(S_STUTTER) ? 1.0f : 0.0f, switch_coef);
  fonepole(crush_t, terrarium.Switch(S_CRUSH) ? 1.0f : 0.0f, crush_coef);

  // 3 Knot engine -> everything it steers
  knot.Advance(frozen ? 0.0f : RateTarget(Knob(K_RATE)), frozen ? freeze_coef : rate_coef);
  const float height = knot.Height(), rim = knot.Rim(), ring = knot.Ring();
  const float spread_oct = fmaxf(0.0f, spread * SPREAD_MAX_OCT * (1.0f + RING_SPREAD * ring));
  phaser.Place(log2f(SWEEP_CENTER_HZ) + 0.5f * depth * DEPTH_MAX_OCT * height, spread_oct);
  const float oct = OCT_LEVEL_MAX * spread;
  up_g.To(oct * up_t * (1.0f + RIM_DEPTH * rim));
  down_g.To(oct * down_t * (1.0f - RIM_DEPTH * rim));
  const float heavy = 0.5f - 0.5f * RIM_DEPTH * rim;               // inner rim crushes harder
  const int hold = 1 + (int)((float)(CRUSH_HOLD_MAX - 1) * heavy);
  const float step = 2.0f / powf(2.0f, CRUSH_BITS_MAX - (CRUSH_BITS_MAX - CRUSH_BITS_MIN) * heavy);
  const float g = DriveTarget(drive_k);
  drive_g.To(g); drive_ig.To(g > 1e-4f ? 1.0f / g : 0.0f); makeup.To(MakeupTarget(drive_k));
  fb.To(fb_t); level.To(LevelTarget(level_k)); stut_amt.To(stut_t); crush_amt.To(crush_t * CRUSH_MIX);

  float tube = knot.tube;
  for (size_t i = 0; i < size; i++) {
    const float dry = in[0][i];
    const float x0 = gate.Process(in_cond.Process(dry));                       // 0
    float x = x0 + up_g.Next() * oct_up.Process(x0) + down_g.Next() * oct_down.Process(x0);   // 1
    x = makeup.Next() * Saturate(x, drive_g.Next(), drive_ig.Next());          // 2
    x_low += lowcut_coef * (x - x_low);
    float y = phaser.Process(x, x_low, fb.Next(), lowcut_coef);                // 4
    y = stutter.Process(y, tube, frozen, stut_amt.Next());                     // 5
    tube += knot.tube_step; if (tube >= TWO_PI_F) tube -= TWO_PI_F;
    y = crush.Process(y, hold, step, crush_amt.Next());                        // 6
    y *= level.Next();                                                         // 7
    y = limiter.Process(out_cond.Process(y));                                  // 8
    out[0][i] = terrarium.Output(dry, y);                                      // 9
    out[1][i] = out[0][i];
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  block_size = (float)DAISY.AudioBlockSize();
  const float block_rate = sample_rate / block_size;
  block_ms = 1000.0f / block_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);      // FOOTSWITCH_1 tap/hold is handled above

  rate_coef   = CoefFromMs(RATE_GLIDE_MS, block_rate);
  freeze_coef = CoefFromMs(FREEZE_GLIDE_MS, block_rate);
  param_coef  = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  switch_coef = CoefFromMs(SWITCH_FADE_MS, block_rate);
  crush_coef  = CoefFromMs(CRUSH_FADE_MS, block_rate);
  lowcut_coef = OnePoleCoef(FEEDBACK_LOWCUT_HZ);

  in_cond.Init(); out_cond.Init(); gate.Init();
  oct_down.Init(); oct_up.Init(); stutter.Init(); limiter.Init();

  knot.speed = RateTarget(Knob(K_RATE));
  depth = Knob(K_DEPTH); spread = Knob(K_SPREAD); drive_k = Knob(K_DRIVE); level_k = Knob(K_LEVEL);
  level.Jump(LevelTarget(level_k)); makeup.Jump(MakeupTarget(drive_k));
  drive_g.Jump(DriveTarget(drive_k)); drive_ig.Jump(drive_g.v > 1e-4f ? 1.0f / drive_g.v : 0.0f);

#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
