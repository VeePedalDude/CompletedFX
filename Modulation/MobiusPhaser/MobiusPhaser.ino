// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// MobiusPhaser - barber pole phaser steered by a Mobius strip
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// HOW IT WORKS
//   Two phaser voices ride a turning Mobius strip, half a lap apart.
//   - Each lap sweeps a voice's notches up (or down) forever: the barber pole.
//   - A voice fades out where the strip lies flat (its seam), so the jumps are never heard.
//   - After one lap a voice is on the back of the strip: feedback flips, drive gets harder,
//     tone darkens. Two laps to get home (Mobius setting only).
//   - The stages fan out across the strip's width, wider and sharper as it stands up mid-lap.
//
// CONTROLS
//   KNOB_1 Rate       laps per second
//   KNOB_2 Span       how far the notches climb per lap
//   KNOB_3 Width      CCW classic notches - CW fanned out and sharper
//   KNOB_4 Feedback   resonance (notches stay deep at any setting)
//   KNOB_5 Mix        CCW dry - noon full phaser - CW vibrato only
//   KNOB_6 Drive      CCW..noon clean boost - noon..CW saturation inside the stages
//   SWITCH_1          ON Mobius strip (flips every lap) / OFF plain band
//   SWITCH_2          ON Cut: adds a second band at half speed
//   SWITCH_3          ON Fall / OFF Rise
//   SWITCH_4          Stages scroll, every flip: 2 > 4 > 6 > 8 > 12. LED_2 flashes 1-5.
//   FOOTSWITCH_1      bypass (LED_1)
//   FOOTSWITCH_2      hold to spin up, let go to wind down
//   LED_2             strip side (blinks once every two laps)
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 Boost > 3 Contour in > 4 Voices (strip position from 2 Travel)
//      > 5 Contour out > 6 Mix > 7 Motion expander > 8 Tilt > 9 Conditioning + limiter > 10 Bypass > out
//
// Tweak values in the TWEAK ZONE only. Each shows its unit and a safe range.
// =============================================================================
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- Conditioning (in and out) and soft gate -------------------------------------
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz, rumble cut. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz, ultrasonic cut. Safe 10000..20000
const float GATE_THRESHOLD_DB = -60.0f;   // dBFS, hiss below this is turned down. Safe -90..-45
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down. Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 1.0f;     // ms. Safe 0.5..5
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- Boost (Drive CCW..noon) -----------------------------------------------------
const float DRIVE_BOOST_DB   = 6.0f;     // dB at Drive noon. Safe 0..12

// --- Travel ----------------------------------------------------------------------
const float LAP_RATE_MIN_HZ  = 0.03f;    // laps/s at Rate CCW. Safe 0.005..0.2
const float LAP_RATE_MAX_HZ  = 5.0f;     // laps/s at Rate CW. Safe 0.5..10
const float RATE_GLIDE_MS    = 300.0f;   // ms to follow Rate / SWITCH_3. Safe 50..2000
const float RAMP_FAST_HZ     = 8.0f;     // laps/s with FOOTSWITCH_2 held. Safe 1..12
const float RAMP_UP_MS       = 1200.0f;  // ms to spin up. Safe 100..5000
const float RAMP_DOWN_MS     = 2500.0f;  // ms to wind down. Safe 100..8000
const float GRAVITY          = 0.3f;     // speed surge per lap, 0 = steady. Safe 0..0.8
const float FLING            = 0.8f;     // how far speed opens Width, 0 = off. Safe 0..1

// --- Sweep -----------------------------------------------------------------------
const float SWEEP_CENTER_HZ  = 650.0f;   // Hz, middle of the climb. Safe 300..1500
const float SPAN_MIN_OCT     = 1.5f;     // octaves per lap at Span CCW. Safe 0.5..3
const float SPAN_MAX_OCT     = 6.0f;     // octaves per lap at Span CW. Safe 3..7
const float STAGE_LOW_HZ     = 20.0f;    // Hz, lowest stage. Safe 10..60
const float STAGE_HIGH_HZ    = 16000.0f; // Hz, highest stage. Safe 8000..18000
const float SIDE_FADE_MS     = 40.0f;    // ms, SWITCH_1 change mid-lap. Safe 10..200

// --- Width and stages ------------------------------------------------------------
const float WIDTH_MAX_OCT    = 1.5f;     // octaves the fan opens at Width CW. Safe 0..2.5
const float EDGE_Q           = 2.5f;     // sharpness at the strip's edge (0.5 = plain). Safe 0.5..5
const float PAIR_POS[6] = {              // each stage pair's place across the strip, 0 centre .. 1 edge
  0.5f, 0.0f, 1.0f, 0.25f, 0.75f, 0.6f};
const int   STAGE_COUNTS[5]  = {2, 4, 6, 8, 12};  // the SWITCH_4 scroll, even numbers 2..12
const int   STAGE_START      = 1;        // boot count (index): 1 = 4 stages
const float STAGE_FADE_MS    = 30.0f;    // ms. Safe 5..200

// --- Feedback --------------------------------------------------------------------
const float FEEDBACK_MAX     = 0.9f;     // at Feedback CW. Safe 0..0.95
const float FEEDBACK_CURVE   = 2.0f;     // 2 = more by noon. Safe 1..3
const float FEEDBACK_LOWCUT_HZ = 200.0f; // Hz, bass kept out of feedback. Safe 80..400

// --- Drive (noon..CW) ------------------------------------------------------------
const float DRIVE_MAX        = 20.0f;    // saturation at Drive CW. Safe 1..30
const float DRIVE_CURVE      = 2.0f;     // 2 = finer near clean. Safe 1..3
const float CONTOUR_HZ       = 300.0f;   // Hz, lows below this are driven less
const float CONTOUR_CUT_DB   = 9.0f;     // dB less. Safe 0..18
const float FIZZ_CUT_HZ      = 6000.0f;  // Hz, high cut faded in with Drive. Safe 3000..12000
const float DRIVE_MAKEUP_DB  = 10.0f;    // dB makeup at Drive CW. Safe 0..18
const float DRIVE_TWIST_DEPTH = 0.5f;    // grit follows the twist, 0 = steady. Safe 0..1
const float DRIVE_SIDE_DEPTH = 0.4f;     // Mobius: back side harder, front softer. Safe 0..0.9

// --- Cut band (SWITCH_2) ---------------------------------------------------------
const float CUT_SPEED_RATIO  = 0.5f;     // band speed vs strip. Safe 0.25..2
const float CUT_FADE_MS      = 300.0f;   // ms. Safe 20..2000

// --- Tilt (Mobius only) ----------------------------------------------------------
const float TILT_MAX_DB      = 3.0f;     // dB brighter front / darker back, 0 = off. Safe 0..6
const float TILT_PIVOT_HZ    = 900.0f;   // Hz. Safe 300..3000

// --- Mix -------------------------------------------------------------------------
const float PHASER_LEVEL     = 0.71f;    // full phaser level at Mix noon. Safe 0.5..1

// --- Motion expander (deepens the sweep's swells and dips) -----------------------
const float MOTION_EXPAND    = 0.75f;    // 0 = off, 1 = swings twice as deep. Safe 0..1.5
const float MOTION_RANGE_DB  = 9.0f;     // dB, most it pushes. Safe 3..15
const float MOTION_DETECT_MS = 15.0f;    // ms. Safe 5..50
const float MOTION_CENTER_MS = 1000.0f;  // ms, average it swings around. Safe 300..3000
const float MOTION_FLOOR_DB  = -70.0f;   // dBFS, idle below this. Safe -90..-50

// --- Output limiter --------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ------------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;    // ms knob smoothing. Safe 5..200
const float SCROLL_DEBOUNCE_MS = 20.0f;  // ms a SWITCH_4 flip must hold. Safe 5..60
const float FLASH_MS         = 90.0f;    // ms per LED_2 flash. Safe 50..300
const float FLASH_LEAD_MS    = 250.0f;   // ms dark before/after flashes. Safe 100..600
const float BOOT_SETTLE_MS   = 100.0f;   // ms at power-up before flips count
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
const int K_RATE = KNOB_1, K_SPAN = KNOB_2, K_WIDTH = KNOB_3, K_FEEDBACK = KNOB_4, K_MIX = KNOB_5, K_DRIVE = KNOB_6;
const int S_MOBIUS = SWITCH_1, S_CUT = SWITCH_2, S_FALL = SWITCH_3, S_STAGES = SWITCH_4;
const int F_RAMP = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int PAIRS = 6;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;

// time in ms -> one-pole smoothing coefficient per update, at `rate` updates per second
float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }

// 12 dB/oct low cut (high = true) or high cut
struct Pass2 {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Init(bool high, float hz) {
    const float w0 = 2.0f * PI_F * hz / sample_rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    const float k = high ? (1.0f + c) * 0.5f : (1.0f - c) * 0.5f;
    b0 = k / na0; b1 = (high ? -2.0f * k : 2.0f * k) / na0; b2 = k / na0;
    a1 = -2.0f * c / na0; a2 = (1.0f - al) / na0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 0 / 9 Conditioning
struct Conditioner {
  Pass2 low_cut, high_cut;
  void Init() { low_cut.Init(true, INPUT_LOWCUT_HZ); high_cut.Init(false, INPUT_HICUT_HZ); }
  float Process(float x) { return high_cut.Process(low_cut.Process(x)); }
};

// 0 Soft gate
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.02f, close_c = 0.0001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
  }
  void Update() {                                                     // once per block: level -> gain target
    const float level_db = 20.0f * log10f(env + 1e-9f);
    const float under = GATE_THRESHOLD_DB - level_db;
    const float cut_db = under > 0.0f ? fminf(GATE_RANGE_DB, under * (GATE_RATIO - 1.0f)) : 0.0f;
    target = DbToGain(-cut_db);
  }
  float Process(float x) {
    const float ax = fabsf(x);
    env += (ax > env ? env_att : env_rel) * (ax - env);
    gain += (target > gain ? open_c : close_c) * (target - gain);
    return x * gain;
  }
};

// block-rate value, ramped per sample
struct Ramp {
  float v = 0.0f, step = 0.0f;
  void To(float target) { step = (target - v) / block_size; }
  void Jump(float target) { v = target; step = 0.0f; }
  float Next() { v += step; return v; }
};

// 3 / 5 Contour shelf: in and out are exact inverses
struct Shelf {
  float b0 = 1.0f, b1 = 0.0f, a1 = 0.0f, x1 = 0.0f, y1 = 0.0f;
  void Init(float hz, float p, float q) {
    const float k = 1.0f / tanf(PI_F * hz / sample_rate);
    b0 = (k + p) / (k + q); b1 = (p - k) / (k + q); a1 = (q - k) / (k + q);
  }
  float Process(float x) { const float y = b0 * x + b1 * x1 - a1 * y1; x1 = x; y1 = y; return y; }
};

// 2 Travel: q runs 0..2 (front lap, back lap)
struct Travel {
  float speed = 0.0f;                       // laps per second, + = rise, - = fall
  float q = 0.0f, q_band = 0.0f;            // strip position and linked-band position, 0..2
  static float Wrap(float x) { while (x >= 2.0f) x -= 2.0f; while (x < 0.0f) x += 2.0f; return x; }
  void Advance(float target, float coef) {
    speed += coef * (target - speed);
    const float lean = 1.0f + GRAVITY * sinf(2.0f * PI_F * q);
    const float step = speed * lean * block_size / sample_rate;
    q = Wrap(q + step);
    q_band = Wrap(q_band + CUT_SPEED_RATIO * step);
  }
};

// Saturation: clean at g = 0, smooth knee (low aliasing)
const float SAT_SCALE = 0.471f;
const float SAT_FLAT  = 8.0f / 15.0f / SAT_SCALE;
float Saturate(float x, float g, float inv_g) {
  const float u = SAT_SCALE * g * x;
  if (u > 1.0f) return SAT_FLAT * inv_g;
  if (u < -1.0f) return -SAT_FLAT * inv_g;
  const float u2 = u * u;
  return x * (1.0f - u2 * (2.0f / 3.0f) + u2 * u2 * 0.2f);
}

// 4 Voice: one phaser on the strip. Place() per block, Process() per sample.
struct Voice {
  float x1[PAIRS] = {0}, x2[PAIRS] = {0}, y1[PAIRS] = {0}, y2[PAIRS] = {0};
  float last = 0.0f, low = 0.0f, frac_prev = 0.0f, twist = 0.0f;
  Ramp c1[PAIRS], c2[PAIRS], loud, side, drive, inv_drive;

  void Clear() {
    for (int i = 0; i < PAIRS; i++) x1[i] = x2[i] = y1[i] = y2[i] = 0.0f;
    last = low = 0.0f;
  }

  void Place(float q, float log2_center, float span_oct, float width_oct, bool one_sided,
             float side_coef, float drive_amt) {
    const bool back = q >= 1.0f;
    const float frac = back ? q - 1.0f : q;
    const bool seam = fabsf(frac - frac_prev) > 0.5f;         // sweep wrapped
    frac_prev = frac;
    twist = sinf(PI_F * frac);                                // 0 flat at the seam, 1 upright
    const float side_target = (one_sided && back) ? -1.0f : 1.0f;
    if (seam) side.Jump(side_target);
    else side.To(side.v + side_coef * (side_target - side.v));
    loud.To(twist * twist);

    float g = drive_amt * (1.0f - DRIVE_TWIST_DEPTH * (1.0f - twist));
    if (one_sided) g *= 1.0f - DRIVE_SIDE_DEPTH * side.v;
    drive.To(g); inv_drive.To(g > 1e-4f ? 1.0f / g : 0.0f);

    const float height = twist * side.v;                       // fan up (front) / down (back)
    const float log2_f = log2_center + span_oct * (frac - 0.5f);
    const float spread = width_oct / WIDTH_MAX_OCT;
    for (int i = 0; i < PAIRS; i++) {
      const float hz = fminf(STAGE_HIGH_HZ, fmaxf(STAGE_LOW_HZ, exp2f(log2_f + width_oct * PAIR_POS[i] * height)));
      const float qf = 0.5f * powf(EDGE_Q / 0.5f, PAIR_POS[i] * spread);
      const float w = 2.0f * PI_F * hz / sample_rate;
      const float alpha = sinf(w) / (2.0f * qf);
      const float a1 = -2.0f * cosf(w) / (1.0f + alpha), a2 = (1.0f - alpha) / (1.0f + alpha);
      if (seam) { c1[i].Jump(a1); c2[i].Jump(a2); } else { c1[i].To(a1); c2[i].To(a2); }
    }
  }

  // Returns the full phaser; `allpass` gets the vibrato part alone.
  float Process(float x, float x_low, float feedback, float lowcut, const float *tap, float &allpass) {
    low += lowcut * (last - low);
    const float fb = feedback * side.Next();
    const float g = drive.Next(), ig = inv_drive.Next();
    // sqrt(1 - fb) keeps loudness level as Feedback rises
    const float in = Saturate(x_low + sqrtf(1.0f - fb) * (x - x_low) + fb * (last - low), g, ig);
    float s = in, out = 0.0f;
    for (int i = 0; i < PAIRS; i++) {
      const float a1 = c1[i].Next(), a2 = c2[i].Next();
      if (i > 0) s = Saturate(s, g, ig);
      const float y = a2 * s + a1 * x1[i] + x2[i] - a1 * y1[i] - a2 * y2[i];  // 2nd-order allpass
      x2[i] = x1[i]; x1[i] = s; y2[i] = y1[i]; y1[i] = y; s = y;
      out += tap[i] * y;
    }
    last = out;
    const float l = loud.Next();
    allpass = l * out;
    return l * (in + out);
  }
};

// 5 Fizz cut
struct FizzCut {
  float lp = 0.0f, coef = 0.5f;
  void Init() { coef = 1.0f - expf(-2.0f * PI_F * FIZZ_CUT_HZ / sample_rate); }
  float Process(float x, float amount) { lp += coef * (x - lp); return x + amount * (lp - x); }
};

// 8 Tilt
struct Tilt {
  float lp = 0.0f, coef = 0.1f;
  Ramp lo, hi;
  void Init() { coef = 1.0f - expf(-2.0f * PI_F * TILT_PIVOT_HZ / sample_rate); lo.Jump(1.0f); hi.Jump(1.0f); }
  void Set(float db) { lo.To(DbToGain(-0.5f * db)); hi.To(DbToGain(0.5f * db)); }
  float Process(float x) { lp += coef * (x - lp); return lo.Next() * lp + hi.Next() * (x - lp); }
};

// 7 Motion expander: deepens the effect's level swings vs the dry, leaves dynamics alone
struct MotionExpander {
  float pre_dry = 0.0f, pre_out = 0.0f, env_dry = 0.0f, env_out = 0.0f;
  float coef = 0.001f, floor_pow = 1e-7f, center_db = 0.0f, center_coef = 0.001f;
  Ramp gain;
  void Init() {
    coef = 1.0f - expf(-2.0f / (MOTION_DETECT_MS * 0.001f * sample_rate));
    center_coef = CoefFromMs(MOTION_CENTER_MS, sample_rate / block_size);
    floor_pow = powf(10.0f, MOTION_FLOOR_DB / 10.0f); gain.Jump(1.0f);
  }
  void Update() {
    float g = 1.0f;
    if (env_dry > floor_pow && env_out > floor_pow) {
      const float ratio_db = 10.0f * log10f(env_out / env_dry);
      center_db += center_coef * (ratio_db - center_db);
      const float db = (ratio_db - center_db) * MOTION_EXPAND;
      g = DbToGain(fmaxf(-MOTION_RANGE_DB, fminf(MOTION_RANGE_DB, db)));
    }
    gain.To(g);
  }
  float Process(float dry, float y) {
    pre_dry += coef * (dry * dry - pre_dry); env_dry += coef * (pre_dry - env_dry);
    pre_out += coef * (y * y - pre_out);     env_out += coef * (pre_out - env_out);
    return y * gain.Next();
  }
};

// 9 Output limiter (gain riding, no clipping)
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

// SWITCH_4 scroll: one step per flip
struct Scroll {
  bool stable = false; float held = 0.0f;
  bool Step(bool raw, bool settling) {
    if (settling) { stable = raw; held = 0.0f; return false; }
    if (raw == stable) { held = 0.0f; return false; }
    held += block_ms;
    if (held < SCROLL_DEBOUNCE_MS) return false;
    stable = raw; held = 0.0f; return true;
  }
};

// LED_2 flash code
struct Flasher {
  float t = 0.0f; int n = 0;
  void Start(int count) { n = count; t = 0.0f; }
  bool Active() const { return n > 0; }
  bool Led() {
    t += block_ms;
    const float on_t = t - FLASH_LEAD_MS;
    if (on_t < 0.0f) return false;
    const int slot = (int)(on_t / FLASH_MS);
    if (slot >= 2 * n) {
      if (on_t >= 2 * n * FLASH_MS + FLASH_LEAD_MS) n = 0;
      return false;
    }
    return (slot & 1) == 0;
  }
};

Travel travel;
Shelf contour_in, contour_out_p, contour_out_a;
Voice strip_a, strip_b, band_a, band_b;
FizzCut fizz_p, fizz_a;
Tilt tilt;
Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
MotionExpander motion;
Scroll stage_scroll;
Flasher flasher;
Ramp boost, band_mix, fb, mix_x, mix_p, mix_a, fizz_amt, makeup, tap_w[PAIRS];
bool band_running = false;
float xc_low = 0.0f;
int stage_index = STAGE_START;
float settle_ms = 0.0f;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float RateTarget(float k)     { return LAP_RATE_MIN_HZ * powf(LAP_RATE_MAX_HZ / LAP_RATE_MIN_HZ, k); }
float SpanTarget(float k)     { return SPAN_MIN_OCT + (SPAN_MAX_OCT - SPAN_MIN_OCT) * k; }
float WidthTarget(float k)    { return WIDTH_MAX_OCT * k; }
float FeedbackTarget(float k) { return FEEDBACK_MAX * (1.0f - powf(1.0f - k, FEEDBACK_CURVE)); }
float BoostTarget(float k)    { return DbToGain(DRIVE_BOOST_DB * fminf(1.0f, 2.0f * k)); }
float SatTarget(float k)      { return k <= 0.5f ? 0.0f : powf(2.0f * k - 1.0f, DRIVE_CURVE); }
float MixDry(float k)     { return k < 0.5f ? 1.0f - 2.0f * k : 0.0f; }
float MixPhaser(float k)  { return PHASER_LEVEL * (k < 0.5f ? 2.0f * k : 2.0f - 2.0f * k); }
float MixAllpass(float k) { return k < 0.5f ? 0.0f : 2.0f * k - 1.0f; }
float FlungWidth(float width_oct, float speed) {
  const float s = fminf(1.0f, fabsf(speed) / RAMP_FAST_HZ);
  return width_oct + (WIDTH_MAX_OCT - width_oct) * FLING * s * s;
}

float span = SPAN_MIN_OCT, width = 0.0f, fb_target = 0.0f, mix_k = 0.5f, drive_k = 0.0f;
float band_target = 0.0f, tap_target[PAIRS] = {0};
float rate_coef, ramp_up_coef, ramp_down_coef, side_coef, param_coef, stage_coef, cut_coef, lowcut_coef;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();
  motion.Update();

  // controls, once per block
  const bool settling = settle_ms < BOOT_SETTLE_MS;
  if (settling) settle_ms += block_ms;
  if (stage_scroll.Step(terrarium.Switch(S_STAGES), settling)) {
    stage_index = (stage_index + 1) % 5;
    flasher.Start(stage_index + 1);
  }
  const bool ramping = terrarium.FootswitchPressed(F_RAMP);
  const float dir = terrarium.Switch(S_FALL) ? -1.0f : 1.0f;
  const float knob_rate = RateTarget(Knob(K_RATE));
  const float rate_target = ramping ? fmaxf(RAMP_FAST_HZ, knob_rate) : knob_rate;
  const float coef = ramping ? ramp_up_coef : (fabsf(travel.speed) > rate_target * 1.05f ? ramp_down_coef : rate_coef);
  fonepole(span, SpanTarget(Knob(K_SPAN)), param_coef);
  fonepole(width, WidthTarget(Knob(K_WIDTH)), param_coef);
  fonepole(fb_target, FeedbackTarget(Knob(K_FEEDBACK)), param_coef);
  fonepole(mix_k, Knob(K_MIX), param_coef);
  fonepole(drive_k, Knob(K_DRIVE), param_coef);
  fonepole(band_target, terrarium.Switch(S_CUT) ? 1.0f : 0.0f, cut_coef);
  if (!terrarium.Switch(S_CUT) && band_target < 0.001f) band_target = 0.0f;
  const int pairs_on = STAGE_COUNTS[stage_index] / 2;
  for (int i = 0; i < PAIRS; i++) {
    fonepole(tap_target[i], i == pairs_on - 1 ? 1.0f : 0.0f, stage_coef);
    tap_w[i].To(tap_target[i]);
  }
  const float sat = SatTarget(drive_k);
  boost.To(BoostTarget(drive_k)); fizz_amt.To(sat); makeup.To(DbToGain(DRIVE_MAKEUP_DB * sat));
  fb.To(fb_target); mix_x.To(MixDry(mix_k)); mix_p.To(MixPhaser(mix_k)); mix_a.To(MixAllpass(mix_k));
  band_mix.To(band_target);

  // 2 Travel, place the voices
  travel.Advance(dir * rate_target, coef);
  const bool one_sided = terrarium.Switch(S_MOBIUS);
  const float log2_center = log2f(SWEEP_CENTER_HZ);
  const float w = FlungWidth(width, travel.speed);
  const float g = DRIVE_MAX * sat;
  strip_a.Place(travel.q, log2_center, span, w, one_sided, side_coef, g);
  strip_b.Place(Travel::Wrap(travel.q + 0.5f), log2_center, span, w, one_sided, side_coef, g);
  const bool band_on = band_target > 0.0f || band_mix.v > 0.0f;
  if (band_on && !band_running) { band_a.Clear(); band_b.Clear(); }
  band_running = band_on;
  if (band_on) {
    band_a.Place(travel.q_band, log2_center, span, w, false, side_coef, g);
    band_b.Place(Travel::Wrap(travel.q_band + 0.5f), log2_center, span, w, false, side_coef, g);
  }
  // 8 Tilt follows which way the loud voices face
  const float facing = strip_a.loud.v * strip_a.twist * strip_a.side.v + strip_b.loud.v * strip_b.twist * strip_b.side.v;
  tilt.Set(one_sided ? TILT_MAX_DB * facing : 0.0f);

  const bool flashing = flasher.Active();
  const bool flash_led = flashing && flasher.Led();
  terrarium.SetLed(LED_2, flashing ? flash_led : travel.q < 1.0f);

  float tap[PAIRS];
  for (size_t i = 0; i < size; i++) {
    const float dry = in[0][i];
    const float x = boost.Next() * gate.Process(in_cond.Process(dry));       // 0, 1
    const float xc = contour_in.Process(x);                                   // 3
    const float f = fb.Next(), b = band_mix.Next();
    for (int k = 0; k < PAIRS; k++) tap[k] = tap_w[k].Next();
    float a1, a2;
    xc_low += lowcut_coef * (xc - xc_low);
    float ph = strip_a.Process(xc, xc_low, f, lowcut_coef, tap, a1) + strip_b.Process(xc, xc_low, f, lowcut_coef, tap, a2);  // 4
    float ap = a1 + a2;
    if (band_on) {                                                            // Cut band
      const float band = band_a.Process(xc, xc_low, f, lowcut_coef, tap, a1) + band_b.Process(xc, xc_low, f, lowcut_coef, tap, a2);
      ph += 0.5f * b * (band - ph);
      ap += 0.5f * b * (a1 + a2 - ap);
    }
    const float mk = makeup.Next(), fz = fizz_amt.Next();                     // 5
    ph = mk * fizz_p.Process(contour_out_p.Process(ph), fz);
    ap = mk * fizz_a.Process(contour_out_a.Process(ap), fz);
    float y = mix_x.Next() * x + mix_p.Next() * ph + mix_a.Next() * ap;      // 6
    y = motion.Process(x, y);                                                 // 7
    y = tilt.Process(y);                                                      // 8
    y = limiter.Process(out_cond.Process(y));                                 // 9
    out[0][i] = terrarium.Output(dry, y);                                     // 10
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

  rate_coef      = CoefFromMs(RATE_GLIDE_MS, block_rate);
  ramp_up_coef   = CoefFromMs(RAMP_UP_MS, block_rate);
  ramp_down_coef = CoefFromMs(RAMP_DOWN_MS, block_rate);
  side_coef      = CoefFromMs(SIDE_FADE_MS, block_rate);
  param_coef     = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  stage_coef     = CoefFromMs(STAGE_FADE_MS, block_rate);
  cut_coef       = CoefFromMs(CUT_FADE_MS, block_rate);
  lowcut_coef    = 2.0f * PI_F * FEEDBACK_LOWCUT_HZ / sample_rate;

  const float cut = DbToGain(-CONTOUR_CUT_DB);
  contour_in.Init(CONTOUR_HZ, cut, 1.0f);
  contour_out_p.Init(CONTOUR_HZ, 1.0f, cut);
  contour_out_a.Init(CONTOUR_HZ, 1.0f, cut);
  fizz_p.Init(); fizz_a.Init();
  tilt.Init();
  in_cond.Init(); out_cond.Init(); gate.Init(); limiter.Init(); motion.Init();
  strip_a.Clear(); strip_b.Clear(); band_a.Clear(); band_b.Clear();

  travel.speed = RateTarget(Knob(K_RATE));
  span = SpanTarget(Knob(K_SPAN)); width = WidthTarget(Knob(K_WIDTH));
  mix_k = Knob(K_MIX); drive_k = Knob(K_DRIVE);
  mix_x.Jump(MixDry(mix_k)); mix_p.Jump(MixPhaser(mix_k)); mix_a.Jump(MixAllpass(mix_k));
  boost.Jump(BoostTarget(drive_k));
  tap_target[STAGE_COUNTS[stage_index] / 2 - 1] = 1.0f;
  for (int i = 0; i < PAIRS; i++) tap_w[i].Jump(tap_target[i]);

#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
