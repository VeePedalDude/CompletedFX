// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// SEPULCHER OF RETURNING STARS - v2
// Gravitational comb / phaser / shimmer halo, steered by a three-body orbit
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
// Finished on Valentine's Day 2026, rebuilt December 2026.
//
// Three bodies orbit each other (Velocity-Verlet gravity) and each one is a band voice:
//   - its left/right position is its comb delay time (short flange to wide chorus),
//   - its height is its brightness,
//   - how close the bodies are sets the gravity phaser and the sub,
//   - their energy, spin and collisions set grit, feedback tone and the shimmer's motion.
// Tight formations sound tighter, wide orbits sound wider, collisions add grit.
// Meant to be stolen and improved. (Big DSP companies lifting the concept: you suck,
// and I hope my buffer indexing drags you into a black abyss of eternal scabies itching.)
//
// CONTROLS
//   KNOB_1 Gravity     orbit pull; also how deep the gravity phaser cuts
//   KNOB_2 Sim rate    how fast the orbits evolve
//   KNOB_3 Wet         dry to full comb in each band (also brings in the sub and ringer)
//   KNOB_4 Shimmer     halo level (an octave up, moved by the orbits)
//   KNOB_5 Feedback    comb regeneration (howls near the top, never clips)
//   KNOB_6 Eccentric   stretches the orbits into ellipses
//   SWITCH_1 (D10)     Collision: close passes repel and spit grit
//   SWITCH_2 (D9)      Gravity well: a wandering centre mass pulls the bodies
//   SWITCH_3 (D8)      Reverse: the halo plays backwards and its motion mirrors
//   SWITCH_4 (D7)      Chaos lock: stronger centre pull, more damping, tighter pocket
//   FOOTSWITCH_1       tap = next orbit preset (figure-8, triangle, chaos)
//                      hold = slingshot: the bodies fling apart; let go and they fall back in
//   FOOTSWITCH_2       tap = bypass on/off; while bypassed, hold = on while held
//   LED_1 (D22)        effect on
//   LED_2 (D23)        preset: double blink, triple blink, chaotic flicker
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 Gravity phaser > 2 Band split (3 bodies)
//      > 3 Comb voice per band (+ feedback, tone, grit) > 4 Sub > 5 Ringer > 6 Shimmer halo
//      > 7 Conditioning + limiter > 8 Bypass > out        (the Orbit engine moves 1-6)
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

// --- Orbit engine ------------------------------------------------------------------
const float ORBIT_TICK_HZ    = 15.625f;  // orbit speed reference (v1's tick rate): higher = faster orbits. Safe 5..40
const float TIME_SCALE       = 0.5f;     // physics step per tick. Safe 0.1..1
const float SIM_RATE_MIN     = 0.1f;     // step multiplier at Sim rate CCW. Safe 0.02..0.5
const float SIM_RATE_MAX     = 2.1f;     // at Sim rate CW. Safe 1..3
const float G_BASE           = 0.00001f; // gravity at Gravity CCW. Safe 0.000005..0.00005
const float GRAVITY_RANGE    = 100.0f;   // gravity at CW = G_BASE x (1 + this). Safe 20..200
const float SOFTENING        = 0.01f;    // keeps close passes finite. Safe 0.002..0.05
const float DAMPING          = 0.9995f;  // velocity kept per tick. Safe 0.99..1
const float CHAOS_LOCK_DAMP  = 0.997f;   // extra damping with Chaos lock. Safe 0.98..1
const float CENTER_PULL      = 0.00001f; // spring toward the middle. Safe 0..0.0001
const float CHAOS_LOCK_PULL  = 0.000045f;// extra spring with Chaos lock. Safe 0..0.0002
const float ECCENTRIC_MAX    = 0.00006f; // ellipse field at Eccentric CW. Safe 0..0.0002
const float MASS_SWING       = 1.8f;     // how much playing harder adds mass to a body. Safe 0..4
const float COLLISION_DIST   = 0.10f;    // collision range (space is 0..1). Safe 0.03..0.2
const float SLINGSHOT_KICK   = 0.004f;   // outward push per tick while FOOTSWITCH_1 is held. Safe 0.001..0.008
const float SLINGSHOT_SETTLE_MS = 2000.0f; // ms the bodies take to fall back in after release. Safe 300..6000
const float SETTLE_PULL      = 0.004f;   // centre pull while settling. Safe 0.001..0.01
const float WELL_MASS_MIN    = 2.0f;     // gravity well mass at Feedback CCW (well rides the Feedback knob). Safe 0.5..5
const float WELL_MASS_SPAN   = 8.0f;     // added at Feedback CW. Safe 0..20

// --- 1 Gravity phaser (KNOB_1 sets depth) ------------------------------------------------
const float PHASER_LOW_HZ    = 200.0f;   // Hz, notch centre with the bodies spread wide. Safe 80..600
const float PHASER_HIGH_HZ   = 2500.0f;  // Hz, notch centre with the bodies packed tight. Safe 1000..6000
const float PHASER_FEEDBACK  = 0.6f;     // resonance at Gravity CW (notches stay deep). Safe 0..0.9
const float PHASER_DEPTH_CURVE = 2.0f;   // 2 = deep notches by noon, 1 = even. Safe 1..3
const float PHASER_LOWCUT_HZ = 200.0f;   // Hz, bass kept out of the phaser feedback. Safe 80..400

// --- 3 Comb voices (one per body) ----------------------------------------------------------
const float DELAY_SHORT_MS   = 0.5f;     // ms, a body on the far left (flange reach; v1 was 2.5). Safe 0.2..5
const float DELAY_LONG_MS    = 25.0f;    // ms, a body on the far right. Safe 10..40
const float DELAY_GLIDE_MS   = 20.0f;    // ms, comb times glide this fast. Safe 5..100
const float FEEDBACK_MAX     = 0.98f;    // regeneration at Feedback CW. Safe 0..1
const float LOOP_CEILING     = 0.7f;     // level where the feedback loop starts to round off (no clipping). Safe 0.3..0.9
const float COLLISION_GRIT   = 0.2f;     // noise burst size on a collision. Safe 0..0.5
const float VELOCITY_LIFT    = 2.0f;     // faster bodies get louder by this x speed. Safe 0..4
const float VELOCITY_LIFT_MAX = 1.5f;    // most lift (x). Safe 1..2

// --- 4 Sub (flip-flop octave down, deeper when the bodies are near the centre) ---------------
const float SUB_LEVEL        = 0.7f;     // sub level at full depth (v1 used 0.35). Safe 0..1.5
const float SUB_TRACK_HZ     = 300.0f;   // Hz, the sub follows notes below this. Safe 150..500
const float SUB_TONE_HZ      = 600.0f;   // Hz, rounds the sub's square edges. Safe 150..1000
const float SUB_HYST         = 0.15f;    // tracking hysteresis (share of the note level). Safe 0.05..0.4

// --- 5 Ringer -------------------------------------------------------------------------------
const float RING_LEVEL       = 0.12f;    // rectified ring grit, rises with orbit energy. Safe 0..0.5

// --- 6 Shimmer halo (KNOB_4 level) -----------------------------------------------------------
const float HALO_PITCH       = 2.0f;     // pitch ratio: 2 = octave up, 1.5 = fifth, 3 = octave + fifth. Safe 0.5..3
const float HALO_LEVEL       = 0.8f;     // halo level at Shimmer CW. Safe 0.2..1.5
const float HALO_GRAIN_MS    = 80.0f;    // ms per grain (the orbits stretch and squeeze it). Safe 30..120
const float HALO_DISTANCE_MS = 21.0f;    // ms behind the input the halo reads from. Safe 5..60
const float HALO_HICUT_HZ    = 7000.0f;  // Hz, softens the halo. Safe 3000..12000

// --- Output ----------------------------------------------------------------------------------
const float LIMIT_DBFS       = -0.5f;    // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;   // ms (adds this latency). Safe 0.5..1.3

// --- Feel -------------------------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;    // ms knob smoothing. Safe 5..200
const float FOOT_DEBOUNCE_MS = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float PRESET_HOLD_MS   = 300.0f;   // ms on FOOTSWITCH_1 before a press becomes the slingshot. Safe 150..800
const float BYPASS_HOLD_MS   = 450.0f;   // ms on FOOTSWITCH_2 before a press from bypass becomes momentary. Safe 200..800
const float BLINK_MS         = 60.0f;    // ms per preset LED blink. Safe 30..150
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
const int K_GRAVITY = KNOB_1, K_RATE = KNOB_2, K_WET = KNOB_3, K_SHIMMER = KNOB_4, K_FEEDBACK = KNOB_5, K_ECCENTRIC = KNOB_6;
const int S_COLLISION = SWITCH_1, S_WELL = SWITCH_2, S_REVERSE = SWITCH_3, S_CHAOS_LOCK = SWITCH_4;
const int F_PRESET = FOOTSWITCH_1, F_BYPASS = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int BODIES = 3;
const int COMB_SIZE = 2048;                // samples per comb buffer (42 ms)
const int HALO_SIZE = 32768;               // samples in the halo buffer (0.68 s)
const float TWO_PI_F = 2.0f * PI_F;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;
float samples_per_ms = 48.0f;
float tick = 0.0625f;                      // orbit ticks per audio block

float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float OnePoleCoef(float hz) { return 1.0f - expf(-TWO_PI_F * fminf(hz, 20000.0f) / sample_rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }
float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float PerBlock(float per_tick_coef) { return 1.0f - powf(1.0f - per_tick_coef, tick); }  // v1 smoothing at block rate
uint32_t rng = 0x6C8E9CFBu;
float Noise() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (float)(rng & 0xFFFFFF) / 8388607.5f - 1.0f; }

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

// 0 / 7 Conditioning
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

// ---------------------------------------------------------------------------------
// ORBIT ENGINE: three bodies, Velocity-Verlet, soft centre / edges, ellipse field,
// playing adds mass. Steps once per audio block; v1 stepped 15.6 times a second, so
// every per-tick rate below is scaled to keep the same orbit speeds and smoothing.
// ---------------------------------------------------------------------------------
struct OrbitPreset { float x[3], y[3], vx[3], vy[3]; };
const OrbitPreset PRESETS[3] = {
  {{0.97000436f, -0.97000436f, 0.0f}, {-0.24308753f, -0.24308753f, 0.48617506f},      // figure-8
   {0.4662036850f, 0.4662036850f, -0.93240737f}, {0.4323657300f, 0.4323657300f, -0.86473146f}},
  {{-0.6f, 0.6f, 0.0f}, {-0.35f, -0.35f, 0.70f}, {0.18f, 0.18f, -0.36f}, {-0.30f, 0.30f, 0.0f}},  // triangle
  {{-0.25f, 0.80f, -0.55f}, {0.60f, -0.10f, -0.35f}, {0.20f, -0.15f, 0.10f}, {-0.05f, 0.18f, -0.22f}}  // chaos
};

struct Body {
  float x, y, vx, vy, mass, base_mass, mass_drive, envelope, collision, attraction_to[BODIES];
};

struct Inputs { float gravity, rate, feedback, eccentric, settle; bool chaos_lock, well, collision, sling; };

struct Orbits {
  Body b[BODIES];
  int preset = 0;
  float energy = 0.0f, clock = 0.0f, well_x = 0.5f, well_y = 0.5f, well_mass = 0.0f;
  // geometry, smoothed
  float centroid_x = 0.5f, centroid_y = 0.5f, ang_mom = 0.0f, avg_dist = 0.3f, dist_var = 0.0f, spread = 0.5f;
  float window_skew = 0.5f, window_shape = 1.0f, ring_drive = 0.0f, ring_symmetry = 0.5f, ring_tone = 0.3f;
  float phase_breath = 0.0f, delay_breath = 0.0f, sub_depth = 0.0f, filter_breath[BODIES] = {0, 0, 0};

  void Init(int p) {
    preset = p;
    const OrbitPreset& o = PRESETS[p];
    const float span = 0.35f, v_scale = 0.01f * span;              // physical -1..1 into 0..1 around the middle
    for (int i = 0; i < BODIES; i++) {
      Body& q = b[i];
      q.x = 0.5f + o.x[i] * span; q.y = 0.5f + o.y[i] * span;
      q.vx = o.vx[i] * v_scale; q.vy = o.vy[i] * v_scale;
      q.base_mass = 0.3f + 0.1f * (float)i; q.mass = q.base_mass; q.mass_drive = 0.0f;
      q.envelope = 0.0f; q.collision = 0.0f;
      for (int j = 0; j < BODIES; j++) q.attraction_to[j] = 0.0f;
    }
  }

  void Forces(const Inputs& in, float fx[BODIES], float fy[BODIES], bool record) {
    const float G = G_BASE * (1.0f + in.gravity * GRAVITY_RANGE);
    const float lo = 0.06f, hi = 0.94f, edge_k = 0.0008f;
    const float theta = preset == 0 ? 0.10f : preset == 1 ? 1.00f : clock * TWO_PI_F * 0.15f;   // ellipse axis
    const float cth = cosf(theta), sth = sinf(theta), ecc = in.eccentric * ECCENTRIC_MAX;
    const float pull = CENTER_PULL + (in.chaos_lock ? CHAOS_LOCK_PULL : 0.0f) + SETTLE_PULL * in.settle;
    for (int i = 0; i < BODIES; i++) {
      const float x = b[i].x, y = b[i].y;
      fx[i] = (0.5f - x) * pull; fy[i] = (0.5f - y) * pull;
      if (x < lo) fx[i] += (lo - x) * edge_k;
      if (x > hi) fx[i] -= (x - hi) * edge_k;
      if (y < lo) fy[i] += (lo - y) * edge_k;
      if (y > hi) fy[i] -= (y - hi) * edge_k;
      const float dx = x - 0.5f, dy = y - 0.5f;
      const float u = cth * dx + sth * dy, v = -sth * dx + cth * dy;
      const float fu = -ecc * u, fv = ecc * v;                    // stretch one axis, squeeze the other
      fx[i] += cth * fu - sth * fv; fy[i] += sth * fu + cth * fv;
    }
    for (int i = 0; i < BODIES; i++) {
      for (int j = i + 1; j < BODIES; j++) {
        const float dx = b[j].x - b[i].x, dy = b[j].y - b[i].y;
        const float d2 = dx * dx + dy * dy + SOFTENING, d = sqrtf(d2), inv = 1.0f / d;
        if (record) { b[i].attraction_to[j] = inv; b[j].attraction_to[i] = inv; }
        float pair = G * b[i].mass * b[j].mass * inv / d2;
        if (in.collision && d < COLLISION_DIST) {
          if (record) {
            const float c = (COLLISION_DIST - d) * 10.0f;
            b[i].collision = fmaxf(b[i].collision, c); b[j].collision = fmaxf(b[j].collision, c);
          }
          if (d < 0.5f * COLLISION_DIST) pair *= -2.0f;            // repel when very close
        }
        fx[i] += pair * dx; fy[i] += pair * dy; fx[j] -= pair * dx; fy[j] -= pair * dy;
      }
    }
    if (in.well && well_mass > 0.0f) {
      for (int i = 0; i < BODIES; i++) {
        const float dx = well_x - b[i].x, dy = well_y - b[i].y, d2 = dx * dx + dy * dy + SOFTENING;
        const float pair = G * b[i].mass * well_mass * 5.0f / (sqrtf(d2) * d2);
        fx[i] += pair * dx; fy[i] += pair * dy;
      }
    }
  }

  void Tick(const Inputs& in) {
    // gravity well wanders on the orbit clock; its mass rides the Feedback knob (as in v1)
    well_mass = in.well ? WELL_MASS_MIN + in.feedback * WELL_MASS_SPAN : 0.0f;
    well_x = 0.5f + 0.2f * sinf(clock * 0.5f); well_y = 0.5f + 0.2f * cosf(clock * 0.3f);

    float dt = TIME_SCALE * (SIM_RATE_MIN + in.rate * (SIM_RATE_MAX - SIM_RATE_MIN)) * tick;
    const float coll_decay = powf(0.95f, tick), atk = PerBlock(0.22f), rel = PerBlock(0.05f);
    for (int i = 0; i < BODIES; i++) {
      Body& q = b[i];
      q.collision *= coll_decay;
      const float target = Clamp(q.envelope, 0.0f, 1.0f);
      q.mass_drive += (target > q.mass_drive ? atk : rel) * (target - q.mass_drive);
      q.mass = fmaxf(0.05f, q.base_mass + q.mass_drive * MASS_SWING);
    }
    float fx0[BODIES], fy0[BODIES], fx1[BODIES], fy1[BODIES];
    Forces(in, fx0, fy0, true);
    float max_acc = 0.0f;                                            // shorter steps when forces spike
    for (int i = 0; i < BODIES; i++) max_acc = fmaxf(max_acc, sqrtf(fx0[i] * fx0[i] + fy0[i] * fy0[i]) / b[i].mass);
    if (max_acc > 0.18f) dt = fmaxf(dt * 0.18f / max_acc, dt * 0.2f);
    for (int i = 0; i < BODIES; i++) {                               // kick half + drift
      Body& q = b[i];
      q.vx += 0.5f * fx0[i] / q.mass * dt; q.vy += 0.5f * fy0[i] / q.mass * dt;
      q.x = Clamp(q.x + q.vx * dt, 0.02f, 0.98f); q.y = Clamp(q.y + q.vy * dt, 0.02f, 0.98f);
    }
    Forces(in, fx1, fy1, false);
    const float damp = in.sling ? 1.0f : powf(DAMPING * (in.chaos_lock ? CHAOS_LOCK_DAMP : 1.0f) * (1.0f - 0.03f * in.settle), tick);
    const float cx = (b[0].x + b[1].x + b[2].x) / 3.0f, cy = (b[0].y + b[1].y + b[2].y) / 3.0f;
    energy = 0.0f;
    for (int i = 0; i < BODIES; i++) {                               // kick half + damping (+ slingshot)
      Body& q = b[i];
      q.vx = (q.vx + 0.5f * fx1[i] / q.mass * dt) * damp;
      q.vy = (q.vy + 0.5f * fy1[i] / q.mass * dt) * damp;
      if (in.sling) {
        const float dx = q.x - cx, dy = q.y - cy, d = sqrtf(dx * dx + dy * dy) + 1e-4f;
        q.vx += SLINGSHOT_KICK * tick * dx / d; q.vy += SLINGSHOT_KICK * tick * dy / d;
      }
      energy += 0.5f * q.mass * (q.vx * q.vx + q.vy * q.vy);
    }
    clock += 0.003f * (1.0f + energy * 10.0f) * tick;
    if (clock > 1.0f) clock -= 1.0f;
    Geometry();
  }

  void Geometry() {
    const float c05 = PerBlock(0.05f), c06 = PerBlock(0.06f);
    centroid_x = (b[0].x + b[1].x + b[2].x) / 3.0f;
    centroid_y = (b[0].y + b[1].y + b[2].y) / 3.0f;
    ang_mom = 0.0f;
    for (int i = 0; i < BODIES; i++) ang_mom += (b[i].x - centroid_x) * b[i].vy - (b[i].y - centroid_y) * b[i].vx;
    float d[3];
    for (int i = 0; i < 3; i++) {
      const Body &p = b[i], &q = b[(i + 1) % 3];
      d[i] = sqrtf((p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y));
    }
    avg_dist = (d[0] + d[1] + d[2]) / 3.0f;
    spread = avg_dist;
    dist_var = (fabsf(d[0] - avg_dist) + fabsf(d[1] - avg_dist) + fabsf(d[2] - avg_dist)) / 3.0f;
    float to_center = 0.0f;
    for (int i = 0; i < BODIES; i++) {
      const float dx = b[i].x - centroid_x, dy = b[i].y - centroid_y;
      filter_breath[i] += c05 * (sqrtf(dx * dx + dy * dy) * 0.015f - filter_breath[i]);
      to_center += sqrtf((b[i].x - 0.5f) * (b[i].x - 0.5f) + (b[i].y - 0.5f) * (b[i].y - 0.5f)) / (float)BODIES;
    }
    const float coll = b[0].collision + b[1].collision + b[2].collision;
    window_skew += c05 * (Clamp(0.5f + ang_mom * 4.0f, 0.42f, 0.58f) - window_skew);
    window_shape += c05 * (1.0f + (0.3f - fminf(avg_dist, 0.3f)) * 0.5f - window_shape);
    window_shape = fminf(window_shape + coll * 0.15f * tick, 1.3f);
    ring_drive += c05 * (fminf(energy * 0.08f, 0.08f) - ring_drive);
    ring_drive = fminf(ring_drive + coll * 0.06f * tick, 0.15f);
    ring_symmetry += c05 * (centroid_x - ring_symmetry);
    ring_tone += c05 * (0.25f + dist_var * 0.3f - ring_tone);
    phase_breath += c05 * ((centroid_y - 0.5f) * 0.025f - phase_breath);
    delay_breath += c05 * (Clamp(ang_mom * 0.003f, -0.0008f, 0.0008f) - delay_breath);
    sub_depth += c06 * (Clamp(1.0f - to_center / 0.35f, 0.0f, 1.0f) - sub_depth);
  }

  float EnergyN() const { return Clamp(energy * 18.0f, 0.0f, 1.0f); }
  float ChaosN() const { return Clamp(dist_var * 3.0f, 0.0f, 1.0f); }
  float CollisionN() const { return Clamp((b[0].collision + b[1].collision + b[2].collision) * 0.08f, 0.0f, 1.0f); }
};

// 1 Gravity phaser: 4 allpass stages, notch centre from how tightly the bodies are packed.
//   The dry adds back after the feedback point, so notches stay deep at any resonance.
struct GravityPhaser {
  float x1[4] = {0}, y1[4] = {0}, last = 0.0f, low = 0.0f, x_low = 0.0f, lowcut = 0.03f;
  Ramp coef;
  void Init() { lowcut = OnePoleCoef(PHASER_LOWCUT_HZ); }
  void Place(float spread, float breath) {                         // once per block
    const float t = Clamp(spread / 0.6f + breath * 20.0f, 0.0f, 1.0f);   // 0 packed tight .. 1 spread wide
    const float hz = PHASER_HIGH_HZ * powf(PHASER_LOW_HZ / PHASER_HIGH_HZ, t);
    const float k = tanf(PI_F * hz / sample_rate);
    coef.To((k - 1.0f) / (k + 1.0f));
  }
  float Process(float x, float amount, float fb) {
    x_low += lowcut * (x - x_low);
    low += lowcut * (last - low);
    const float in = x_low + sqrtf(1.0f - fb) * (x - x_low) + fb * (last - low);
    const float c = coef.Next();
    float s = in;
    for (int i = 0; i < 4; i++) { const float y = c * s + x1[i] - c * y1[i]; x1[i] = s; y1[i] = y; s = y; }
    last = s;
    return x + amount * (0.5f * (in + s) - x);
  }
};

// 2 Band split: three bodies, three bands, crossovers ride the orbit; the bands add back exactly
struct BandSplit {
  float lp1 = 0.0f, lp2 = 0.0f, c1 = 0.02f, c2 = 0.2f;
  void Place(const Orbits& o) {                                    // once per block
    c1 = OnePoleCoef(150.0f + o.centroid_y * 100.0f);
    c2 = OnePoleCoef(1500.0f + fabsf(o.b[0].y - o.b[2].y) * 1000.0f);
  }
  void Process(float x, float band[BODIES]) {
    lp1 += c1 * (x - lp1);
    const float hp1 = x - lp1;
    lp2 += c2 * (hp1 - lp2);
    band[0] = lp1; band[1] = lp2; band[2] = hp1 - lp2;
  }
};

// per-band tone, set from the orbit once per block (v1's tonal physics pass)
struct BandTone { float fb_hp, fb_lp, out_hp, out_lp, tilt, sat_amt, sat_drive, sat_bias; };

// (a struct member, not a free function: the Arduino IDE writes prototypes for free functions
//  above the types they use, which fails to compile)
struct ToneMap {
  static void Targets(const Orbits& o, BandTone t[BODIES]) {
    const float energy = o.EnergyN(), chaos = o.ChaosN(), coll = o.CollisionN();
    const float tight = Clamp((0.30f - o.avg_dist) / 0.30f, 0.0f, 1.0f);
    const float cent_x = (o.centroid_x - 0.5f) * 2.0f, cent_y = (o.centroid_y - 0.5f) * 2.0f;
    const float FB_HP_BASE[3] = {22.0f, 70.0f, 160.0f},     FB_HP_SPAN[3] = {130.0f, 240.0f, 520.0f};    // Hz
    const float FB_LP_BASE[3] = {12000.0f, 9000.0f, 7000.0f}, FB_LP_DROP[3] = {7000.0f, 6500.0f, 5200.0f};
    const float OUT_HP_BASE[3] = {18.0f, 60.0f, 140.0f},     OUT_HP_SPAN[3] = {90.0f, 220.0f, 520.0f};
    const float OUT_LP_MIN[3] = {250.0f, 500.0f, 1200.0f},   OUT_LP_MAX[3] = {2400.0f, 5200.0f, 11000.0f};
    const float TILT_BASE[3] = {0.06f, 0.10f, 0.14f},        TILT_MAX[3] = {0.28f, 0.42f, 0.55f};
    const float BIAS_SCALE[3] = {0.65f, 1.0f, 1.10f};
    for (int i = 0; i < BODIES; i++) {
      t[i].fb_hp = OnePoleCoef(FB_HP_BASE[i] + FB_HP_SPAN[i] * (0.55f * tight + 0.35f * energy + 0.25f * chaos));
      t[i].fb_lp = OnePoleCoef(fmaxf(900.0f, FB_LP_BASE[i] - FB_LP_DROP[i] * (0.65f * chaos + 0.35f * energy)));
      const float bright = Clamp(o.b[i].y + o.filter_breath[i] * 2.0f, 0.0f, 1.0f);
      t[i].out_lp = OnePoleCoef(Clamp(Lerp(OUT_LP_MIN[i], OUT_LP_MAX[i], bright) * (0.85f + 0.25f * energy), OUT_LP_MIN[i], OUT_LP_MAX[i]));
      t[i].out_hp = OnePoleCoef(OUT_HP_BASE[i] + OUT_HP_SPAN[i] * (0.50f * tight + 0.25f * energy + 0.25f * chaos));
      t[i].tilt = Clamp(TILT_BASE[i] + 0.22f * energy + 0.18f * chaos + 0.10f * Clamp(cent_y * 0.5f + 0.5f, 0.0f, 1.0f), 0.0f, TILT_MAX[i]);
      t[i].sat_amt = Clamp(0.04f + 0.26f * energy + 0.40f * coll, 0.0f, 0.75f);
      t[i].sat_drive = 1.15f + 3.2f * t[i].sat_amt;
      t[i].sat_bias = Clamp(0.06f * cent_x * BIAS_SCALE[i] + coll * 0.02f * (i == 2 ? 1.0f : -0.5f), -0.10f, 0.10f);
    }
  }
};

// feedback stays clean below LOOP_CEILING, then rounds off toward 1 (howls, never clips)
float SoftBound(float x) {
  const float a = fabsf(x);
  if (a <= LOOP_CEILING) return x;
  const float r = 1.0f - LOOP_CEILING;
  return copysignf(LOOP_CEILING + r * tanhf((a - LOOP_CEILING) / r), x);
}

// 3 Comb voice: a body's band, delayed by its orbit position, fed back through HP > LP
struct CombVoice {
  float buf[COMB_SIZE] = {0}; int w = 0;
  float delay = 480.0f, attraction = 0.0f, vel_lift = 1.0f, grit = 0.0f;
  float fb_hp = 0.0f, fb_lp = 0.0f, out_hp = 0.0f, out_lp = 0.0f;
  BandTone tone = {0.01f, 0.5f, 0.01f, 0.3f, 0.12f, 0.0f, 1.2f, 0.0f};
  Ramp target;
  void Place(const Body& q, float breath, float tone_c, const BandTone& t, float velocity) {   // once per block
    const float ms = DELAY_SHORT_MS + (q.x - 0.02f) / 0.96f * (DELAY_LONG_MS - DELAY_SHORT_MS) + breath * 500.0f;
    float attract = 0.0f;
    for (int j = 0; j < BODIES; j++) attract += q.attraction_to[j] * 0.1f;   // own entry is 0
    const float c = 1.0f - powf(0.99f, block_size);                // v1 smoothed these 1% per sample
    attraction += c * (fminf(attract, 0.5f) - attraction);
    target.To(fmaxf(2.0f, ms * samples_per_ms * (1.0f + attraction * 0.2f)));
    tone.fb_hp += tone_c * (t.fb_hp - tone.fb_hp);     tone.fb_lp += tone_c * (t.fb_lp - tone.fb_lp);
    tone.out_hp += tone_c * (t.out_hp - tone.out_hp);  tone.out_lp += tone_c * (t.out_lp - tone.out_lp);
    tone.tilt += tone_c * (t.tilt - tone.tilt);        tone.sat_amt += tone_c * (t.sat_amt - tone.sat_amt);
    tone.sat_drive += tone_c * (t.sat_drive - tone.sat_drive); tone.sat_bias += tone_c * (t.sat_bias - tone.sat_bias);
    vel_lift += c * (fminf(1.0f + velocity * VELOCITY_LIFT, VELOCITY_LIFT_MAX) - vel_lift);
  }
  float Process(float in, float wet, float fb, float glide, float collision, Body& q) {
    const float a = fabsf(in);
    q.envelope = a > q.envelope ? a : q.envelope * 0.9997f;        // playing harder adds mass
    delay += glide * (target.Next() - delay);
    float pos = (float)w - delay; if (pos < 0.0f) pos += (float)COMB_SIZE;
    const int i = (int)pos; const float f = pos - (float)i;
    const int i0 = i & (COMB_SIZE - 1);                              // pos can round up to exactly COMB_SIZE
    const float d = buf[i0] + (buf[(i0 + 1) & (COMB_SIZE - 1)] - buf[i0]) * f;
    fb_hp += tone.fb_hp * (d - fb_hp);
    fb_lp += tone.fb_lp * ((d - fb_hp) - fb_lp);
    float noise = 0.0f;
    if (collision > 0.01f) { grit += 0.1f * (collision - grit); noise = Noise() * grit * COLLISION_GRIT; }
    buf[w] = SoftBound(in + fb * fb_lp + noise);
    w = (w + 1) & (COMB_SIZE - 1);
    out_hp += tone.out_hp * (d - out_hp);
    out_lp += tone.out_lp * (d - out_lp);
    float y = out_lp + (d - out_hp) * tone.tilt;
    if (tone.sat_amt > 0.001f) {                                     // grit on the comb only: the dry stays clean
      const float s = tanhf((y + tone.sat_bias) * tone.sat_drive) - tanhf(tone.sat_bias * tone.sat_drive);
      y += tone.sat_amt * (s - y);
    }
    return Lerp(in, y * vel_lift, wet);
  }
};

// 4 Sub: flip-flop divide-by-two, tracked with hysteresis (no chatter)
struct SubOctave {
  float lp1 = 0.0f, lp2 = 0.0f, env = 0.0f, state = 1.0f, tone = 0.0f, tone2 = 0.0f;
  float track_c = 0.03f, tone_c = 0.05f, rel_c = 0.001f; bool armed = false;
  void Init() {
    track_c = OnePoleCoef(SUB_TRACK_HZ); tone_c = OnePoleCoef(SUB_TONE_HZ);
    rel_c = 1.0f - expf(-1.0f / (0.05f * sample_rate));
  }
  float Process(float x) {
    lp1 += track_c * (x - lp1); lp2 += track_c * (lp1 - lp2);
    const float a = fabsf(lp2);
    env = a > env ? a : env + rel_c * (a - env);
    const float h = SUB_HYST * env;
    if (lp2 < -h) armed = true;
    else if (armed && lp2 > h) { armed = false; state = -state; }   // flips once per note cycle: half the pitch
    tone += tone_c * (state * env - tone);
    tone2 += tone_c * (tone - tone2);                               // two poles: rounder edges
    return tone2;
  }
};

// 5 Ringer: rectified ring grit, louder as the orbit gets energetic (v1's green ringer)
struct Ringer {
  float pre = 0.0f, rect = 0.0f, post = 0.0f;
  float Process(float x, const Orbits& o) {
    if (o.ring_drive < 0.003f) return 0.0f;
    pre += (x - pre) * o.ring_tone;
    rect += (fabsf(pre + (o.ring_symmetry - 0.5f) * 0.15f) - rect) * (0.25f + o.ring_drive * 0.5f);
    post += (pre * rect - post) * (0.15f + o.ring_tone * 0.2f);
    return post * o.ring_drive;
  }
};

// 6 Shimmer halo: two overlapping grains at HALO_PITCH. The orbits stretch the grains,
//   push the read head around and skew the windows; Reverse plays every grain backwards
//   and mirrors that motion. Each grain locks its settings as it starts, so nothing jumps.
float DSY_SDRAM_BSS halo_buf[HALO_SIZE];
struct Halo {
  int w = 0; float phase = 0.0f, inc = 0.0003f, lp = 0.0f, lp_c = 0.5f;
  float len[2] = {3840.0f, 3840.0f}, dist[2] = {1000.0f, 1000.0f}, ratio[2] = {2.0f, 2.0f};
  bool rev[2] = {false, false};
  float grain_ms = 80.0f, wander = 0.0f, jitter = 0.0f, jit_noise = 0.0f, detune = 0.0f, skew = 0.5f, shape = 1.0f;
  void Init() { for (int i = 0; i < HALO_SIZE; i++) halo_buf[i] = 0.0f; lp_c = OnePoleCoef(HALO_HICUT_HZ); }
  void Steer(const Orbits& o, bool reverse) {                      // once per block (v1's shimmer mirror pass)
    const float s = PerBlock(0.10f), orient = reverse ? -1.0f : 1.0f;
    const float energy = o.EnergyN(), chaos = o.ChaosN(), coll = o.CollisionN();
    const float cx = orient * (o.centroid_x - 0.5f) * 2.0f, cy = orient * (o.centroid_y - 0.5f) * 2.0f;
    const float rot = orient * Clamp(o.ang_mom * 10.0f, -1.0f, 1.0f);
    const float squeeze = Clamp(1.0f - 0.35f * energy - 0.2f * chaos - 0.15f * cy - 0.1f * rot, 0.5f, 1.5f);
    grain_ms += s * (HALO_GRAIN_MS * squeeze - grain_ms);
    wander += s * (Clamp(70.0f * cx + 45.0f * rot + o.delay_breath * orient * 60000.0f, -180.0f, 180.0f) - wander);
    jitter += s * (Clamp(2.0f + 10.0f * chaos + 18.0f * coll, 0.0f, 28.0f) - jitter);
    detune += s * (Clamp(0.0022f * rot, -0.003f, 0.003f) - detune);
    skew += s * (Clamp(0.5f + orient * (o.window_skew - 0.5f), 0.35f, 0.65f) - skew);
    shape += s * (Clamp(o.window_shape, 0.75f, 1.35f) - shape);
  }
  static float Window(float ph, float sk, float sh) {
    const float u = ph < sk ? 0.5f * ph / sk : 0.5f + 0.5f * (ph - sk) / (1.0f - sk);
    return powf(0.5f - 0.5f * cosf(TWO_PI_F * u), sh);
  }
  float Read(int g, float ph) const {
    const float L = len[g], r = ratio[g];
    float d;
    if (rev[g]) d = dist[g] + (1.0f + r) * L * ph;                 // moves backwards at r
    else d = dist[g] + (r >= 1.0f ? (r - 1.0f) * L * (1.0f - ph) : (1.0f - r) * L * ph);
    float pos = (float)w - d;
    while (pos < 0.0f) pos += (float)HALO_SIZE;
    const int i = (int)pos; const float f = pos - (float)i;
    const int i0 = i & (HALO_SIZE - 1);
    return halo_buf[i0] + (halo_buf[(i0 + 1) & (HALO_SIZE - 1)] - halo_buf[i0]) * f;
  }
  void Start(int g, bool reverse) {
    len[g] = grain_ms * samples_per_ms; ratio[g] = HALO_PITCH * (1.0f + detune); rev[g] = reverse;
    jit_noise = 0.7f * jit_noise + 0.3f * Noise();
    dist[g] = fmaxf(2.0f, HALO_DISTANCE_MS * samples_per_ms + wander + jit_noise * jitter);
    inc = 1.0f / len[g];
  }
  float Process(float x, bool reverse) {
    halo_buf[w] = x;
    const float p0 = phase;
    phase += inc;
    if (phase >= 1.0f) { phase -= 1.0f; Start(0, reverse); }
    if (p0 < 0.5f && phase >= 0.5f) Start(1, reverse);
    const float ph1 = phase >= 0.5f ? phase - 0.5f : phase + 0.5f;
    const float w0 = Window(phase, skew, shape), w1 = Window(ph1, skew, shape);
    const float y = (Read(0, phase) * w0 + Read(1, ph1) * w1) / fmaxf(w0 + w1, 0.25f);
    w = (w + 1) & (HALO_SIZE - 1);
    lp += lp_c * (y - lp);
    return lp;
  }
};

// 7 Output limiter (gain riding, no clipping)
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

// footswitch with a symmetric debounce: tapped (short press, on release) or holding
struct FootSwitch {
  bool stable = false, holding = false, released = false, tapped = false;
  float change_ms = 0.0f, held_ms = 0.0f;
  void Update(bool raw, float hold_ms) {
    released = tapped = false;
    if (raw != stable) {
      change_ms += block_ms;
      if (change_ms >= FOOT_DEBOUNCE_MS) {
        stable = raw; change_ms = 0.0f;
        if (stable) held_ms = 0.0f;
        else { released = true; tapped = !holding; holding = false; }
      }
    } else change_ms = 0.0f;
    if (stable) { held_ms += block_ms; if (held_ms >= hold_ms) holding = true; }
  }
};

// preset LED: double blink, triple blink, chaotic flicker
struct PresetLed {
  float t_ms = 0.0f; uint32_t flicker = 0xA5C3F19Du; bool on = false; int last = -1;
  bool Update(int preset) {
    if (preset != last) { last = preset; t_ms = 0.0f; }
    t_ms += block_ms;
    if (preset == 2) {
      if (t_ms >= 0.0f) {
        flicker ^= flicker << 13; flicker ^= flicker >> 17; flicker ^= flicker << 5;
        on = flicker & 1u; t_ms = -(18.0f + (float)(flicker % 140u));
      }
      return on;
    }
    const int blinks = preset == 0 ? 2 : 3;
    const float cycle = BLINK_MS * (float)(2 * blinks) + 7.0f * BLINK_MS;
    if (t_ms >= cycle) t_ms -= cycle;
    const int slot = (int)(t_ms / BLINK_MS);
    return slot < 2 * blinks && (slot & 1) == 0;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
Orbits orbits;
GravityPhaser phaser;
BandSplit split;
BandTone tone_target[BODIES];
CombVoice comb[BODIES];
SubOctave sub;
Ringer ringer;
Halo halo;
OutputLimiter limiter;
FootSwitch fs_preset, fs_bypass;
PresetLed preset_led;
Ramp ph_amount, ph_fb, wet_r, fb_r, halo_r, sub_r;
bool bypassed = false;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float PhaserDepthTarget(float k)    { return 1.0f - powf(1.0f - k, PHASER_DEPTH_CURVE); }
float PhaserFeedbackTarget(float k) { return PHASER_FEEDBACK * k; }
float FeedbackTarget(float k)       { return FEEDBACK_MAX * k; }
float HaloTarget(float k)           { return HALO_LEVEL * k; }

Inputs ctl = {0.0f, 0.5f, 0.0f, 0.0f, 0.0f, false, false, false, false};
float wet_k = 0.5f, shimmer_k = 0.0f;
float param_coef, glide_c, tone_c;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();

  // footswitches: FS1 tap = next preset, hold = slingshot; FS2 tap = bypass, hold from bypass = on while held
  fs_preset.Update(terrarium.FootswitchPressed(F_PRESET), PRESET_HOLD_MS);
  fs_bypass.Update(terrarium.FootswitchPressed(F_BYPASS), BYPASS_HOLD_MS);
  if (fs_preset.tapped) orbits.Init((orbits.preset + 1) % 3);
  if (fs_bypass.released && (!bypassed || fs_bypass.tapped)) bypassed = !bypassed;
  terrarium.SetEffectOn(!bypassed || fs_bypass.holding);
  terrarium.SetLed(LED_2, preset_led.Update(orbits.preset));

  // knobs and switches
  fonepole(ctl.gravity, Knob(K_GRAVITY), param_coef);
  fonepole(ctl.rate, Knob(K_RATE), param_coef);
  fonepole(wet_k, Knob(K_WET), param_coef);
  fonepole(shimmer_k, Knob(K_SHIMMER), param_coef);
  fonepole(ctl.feedback, Knob(K_FEEDBACK), param_coef);
  fonepole(ctl.eccentric, Knob(K_ECCENTRIC), param_coef);
  ctl.collision = terrarium.Switch(S_COLLISION);
  ctl.well = terrarium.Switch(S_WELL);
  ctl.chaos_lock = terrarium.Switch(S_CHAOS_LOCK);
  if (fs_preset.released && !fs_preset.tapped) ctl.settle = 1.0f;  // slingshot let go: fall back in
  else ctl.settle = fmaxf(0.0f, ctl.settle - block_ms / SLINGSHOT_SETTLE_MS);
  ctl.sling = fs_preset.holding;
  const bool reverse = terrarium.Switch(S_REVERSE);

  // the orbit steps, then everything it steers
  orbits.Tick(ctl);
  phaser.Place(orbits.spread, orbits.phase_breath);
  split.Place(orbits);
  ToneMap::Targets(orbits, tone_target);
  for (int i = 0; i < BODIES; i++) {
    const Body& q = orbits.b[i];
    comb[i].Place(q, orbits.delay_breath, tone_c, tone_target[i], sqrtf(q.vx * q.vx + q.vy * q.vy));
  }
  halo.Steer(orbits, reverse);
  ph_amount.To(PhaserDepthTarget(ctl.gravity)); ph_fb.To(PhaserFeedbackTarget(ctl.gravity));
  wet_r.To(wet_k); fb_r.To(FeedbackTarget(ctl.feedback)); halo_r.To(HaloTarget(shimmer_k));
  sub_r.To(SUB_LEVEL * orbits.sub_depth);

  for (size_t n = 0; n < size; n++) {
    const float dry = in[0][n];
    const float x = gate.Process(in_cond.Process(dry));                          // 0
    const float s = phaser.Process(x, ph_amount.Next(), ph_fb.Next());           // 1
    float band[BODIES];
    split.Process(s, band);                                                      // 2
    const float wet = wet_r.Next(), fb = fb_r.Next();
    float y = 0.0f;
    for (int i = 0; i < BODIES; i++)                                             // 3
      y += comb[i].Process(band[i], wet, fb, glide_c, orbits.b[i].collision, orbits.b[i]);
    y += wet * sub_r.Next() * sub.Process(band[0]);                              // 4
    y += wet * RING_LEVEL * ringer.Process(s, orbits);                           // 5
    y += halo_r.Next() * halo.Process(s, reverse);                               // 6
    y = limiter.Process(out_cond.Process(y));                                    // 7
    out[0][n] = terrarium.Output(dry, y);                                        // 8
    out[1][n] = out[0][n];
  }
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
  tick = ORBIT_TICK_HZ / block_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);      // FOOTSWITCH_2 is bypass here, handled above

  param_coef = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  glide_c    = 1.0f - expf(-1.0f / (DELAY_GLIDE_MS * 0.001f * sample_rate));
  tone_c     = PerBlock(0.10f);

  in_cond.Init(); out_cond.Init(); gate.Init();
  phaser.Init(); sub.Init(); halo.Init(); limiter.Init();
  orbits.Init(0);

  ctl.gravity = Knob(K_GRAVITY); ctl.rate = Knob(K_RATE); ctl.feedback = Knob(K_FEEDBACK);
  ctl.eccentric = Knob(K_ECCENTRIC); wet_k = Knob(K_WET); shimmer_k = Knob(K_SHIMMER);
  wet_r.Jump(wet_k); fb_r.Jump(FeedbackTarget(ctl.feedback)); halo_r.Jump(HaloTarget(shimmer_k));
  ph_amount.Jump(PhaserDepthTarget(ctl.gravity)); ph_fb.Jump(PhaserFeedbackTarget(ctl.gravity));

#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
