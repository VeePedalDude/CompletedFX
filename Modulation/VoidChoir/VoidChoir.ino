// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// THE ANCIENT VOID CHOIR OF DISCARDED GEARS - v2
// Mechanical chorus / grain arpeggiator / clock-driven modulation engine
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// 12 chorus voices locked to corroded gear teeth: every LFO divides down from one
// master clock, the triangles are stepped like the NES bass channel, and the grain
// windows are stepped the same way. Built chasing an old rack unit's 12-voice
// super-saturated chorus. Meant to be stolen and improved: fork it, rip modules,
// port it. (If you're a big DSP company lifting the concept: you suck.)
//
// CONTROLS
//   KNOB_1 Base        centre delay, tight metallic to wide (8-26 ms)
//   KNOB_2 Depth       modulation depth (0-4 ms)
//   KNOB_3 Mix         dry to full wet
//   KNOB_4 Rate        master clock, glacial drift to frantic
//   KNOB_5 Drive       CCW clean, CW saturated (wet only, loudness held).
//                      With Crush on it also sets how hard it crushes.
//   KNOB_6 Duty        PWM gate width (narrow to wide)
//   SWITCH_1 (D10)     Crush
//   SWITCH_2 (D9)      Sub: flip-flop octave down under the choir
//   SWITCH_3 (D8)      Link B: PWM B locked to the rotor clock
//   SWITCH_4 (D7)      Link A: PWM A locked to the rotor clock
//   FOOTSWITCH_1       tap = bypass, hold = feedback swell into self-oscillation
//                      (works from bypass too: rings out, then bypasses; LED_1 = effect on)
//   FOOTSWITCH_2       hold = rotor: 6-step grain arpeggiator (LED_2 ticks the clock)
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 Sub > 2 Drive (+ feedback) > 3 Low lane split
//      > 4 Grains > 5 12-voice choir (LFO bank + rotor move it) > 6 Crush
//      > 7 Character > 8 Mix > 9 Conditioning + limiter > 10 Bypass > out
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

// --- Master clock and LFO bank -----------------------------------------------------
const float RATE_MIN_HZ      = 0.03f;    // master clock at Rate CCW. Safe 0.01..0.2
const float RATE_MAX_HZ      = 5.0f;     // at Rate CW. Safe 2..8
const float PWM_A_SPEED      = 1.37f;    // PWM A speed vs master (about a minor third up). Safe 0.5..2
const float PWM_B_SPEED      = 0.787f;   // PWM B speed vs master (about a major third down). Safe 0.5..2
const float DRIFT_SPEED      = 0.23f;    // slow drift LFO vs master (also drives the rotor). Safe 0.1..0.5
const int   TRI_STEPS_DRIFT  = 15;       // steps in the drift triangle. Safe 3..31

// --- Choir (12 voices) ---------------------------------------------------------------
const float BASE_MIN_MS      = 8.0f;     // ms centre delay at Base CCW. Safe 5..15
const float BASE_MAX_MS      = 26.0f;    // ms at Base CW. Safe 15..28
const float DEPTH_MAX_MS     = 4.0f;     // ms modulation at Depth CW. Safe 1..6
const float DELAY_MIN_MS     = 5.0f;     // ms, no voice reads closer than this. Safe 2..8
const float DELAY_MAX_MS     = 35.0f;    // ms, no voice reads further than this. Safe 28..80
const float VOICE_SPREAD_MS  = 0.33f;    // ms between neighbouring voices. Safe 0..0.6
const float DRIFT_MS         = 0.2f;     // ms of slow drift on every voice. Safe 0..1
const float DUTY_MIN         = 0.08f;    // PWM width at Duty CCW. Safe 0.02..0.3
const float DUTY_MAX         = 0.92f;    // at Duty CW. Safe 0.7..0.98
const float PWM_EDGE_MS      = 5.0f;     // ms, rounds each PWM jump (lower = steppier). Safe 1..20
const float DELAY_GLIDE_MS   = 10.0f;    // ms, each voice's delay glides this fast. Safe 2..40
const float CHOIR_LEVEL_DB   = 10.0f;    // dB, choir makeup so full wet is about as loud as dry. Safe 4..14

// --- Grains (two lanes, pitched up, gated by PWM A / B) --------------------------------
const float GRAIN_MS         = 10.7f;    // ms per grain. Safe 5..20
const int   GRAIN_WIN_STEPS  = 16;       // steps in the grain window (fewer = grittier). Safe 4..64
const float GRAIN_MIX        = 0.3f;     // grains fed into the PWM voices. Safe 0..0.8
const float GRAIN_HICUT_HZ   = 8500.0f;  // Hz, smooths the grain output. Safe 4000..12000
const float GRAIN_GATE_MS    = 4.6f;     // ms, rounds the grain gates. Safe 1..20
// Grain lane speeds. Heard pitch = 1 + speed: 2.0 = octave + fifth (3x), 1.5 = 2.5x, 1.0 = octave up.
const float LANE_A_SPEED     = 2.0f;     // Safe 0.85..2.6
const float LANE_B_SPEED     = 1.5f;     // Safe 0.85..2.6

// --- Rotor (FOOTSWITCH_2 hold): hard 6-step arpeggiator --------------------------------
const float ROTOR_STEPS_PER_DRIFT = 12.0f; // rotor steps per drift-LFO cycle. Safe 4..24
const float ROTOR_FADE_MS    = 5.0f;     // ms, rotor engage / release. Safe 1..50
const float ROTOR_BASE_GLIDE_MS = 8.0f;  // ms, the base-delay step glides this fast. Safe 1..50
const int   ROTOR_STEPS      = 6;
const float ROTOR_LANE_A[ROTOR_STEPS]  = {2.0f, 1.0f, 1.5f, 2.0f, 1.0f, 1.5f};  // lane speeds per step. Safe 0.85..2.6
const float ROTOR_LANE_B[ROTOR_STEPS]  = {1.5f, 2.0f, 1.0f, 1.0f, 1.5f, 2.0f};
const float ROTOR_BASE_MS[ROTOR_STEPS] = {0.0f, 2.0f, 4.0f, 2.0f, 0.0f, -2.0f}; // ms added to Base per step. Safe -4..6

// --- Feedback swell (FOOTSWITCH_1 hold) ----------------------------------------------
const float FEEDBACK_REST    = 0.0f;     // feedback when not swelling. Safe 0..0.5
const float FEEDBACK_SWELL   = 1.3f;     // feedback at full swell (over 1 = self-oscillates). Safe 0.5..1.6
const float SWELL_RISE_MS    = 1200.0f;  // ms to swell all the way up while held. Safe 100..5000
const float SWELL_FALL_MS    = 600.0f;   // ms for the swell to drop back after release. Safe 50..5000
const float FEEDBACK_TAP_MS  = 20.0f;    // ms, feedback taken from here. Safe 5..35
const float FEEDBACK_LOWCUT_HZ = 80.0f;  // Hz, bass kept out of the feedback. Safe 40..300
const float FEEDBACK_HICUT_HZ  = 6000.0f;// Hz, tames the howl. Safe 2000..12000

// --- Drive (wet only) ----------------------------------------------------------------
const float DRIVE_MAX        = 18.0f;    // saturation at Drive CW (CCW is fully clean). Safe 1..30
const float DRIVE_CURVE      = 2.0f;     // 2 = finer control near clean. Safe 1..3
const float DRIVE_MAKEUP_DB  = 5.0f;     // dB makeup at Drive CW. Safe 0..18

// --- Sub (SWITCH_2) --------------------------------------------------------------------
const float SUB_LEVEL        = 0.8f;     // sub level (1 = as loud as the guitar). Safe 0.2..2
const float SUB_TRACK_HZ     = 400.0f;   // Hz, the sub follows notes below this. Safe 150..500
const float SUB_TONE_HZ      = 600.0f;   // Hz, rounds the sub's square edges. Safe 150..1000
const float SUB_HYST         = 0.15f;    // tracking hysteresis (share of the note level). Safe 0.05..0.4

// --- Low lane (7/8-string clarity) -------------------------------------------------------
const float LOW_LANE_HZ      = 120.0f;   // Hz, below this skips the choir and stays tight. Safe 60..250
const float LOW_LANE_LEVEL   = 1.0f;     // low lane level in the wet. Safe 0..1.5

// --- Crush (SWITCH_1; how hard follows Drive) -----------------------------------------
const float CRUSH_BITS_LIGHT = 12.0f;    // bits at Drive CCW. Safe 6..16
const float CRUSH_BITS_HEAVY = 6.0f;     // bits at Drive CW. Safe 3..10
const int   CRUSH_HOLD_MAX   = 3;        // samples held at Drive CW (rate crush). Safe 1..16
const float CRUSH_MIX        = 0.7f;     // crushed share of the choir. Safe 0.1..1
const float CRUSH_FADE_MS    = 7.0f;     // ms, switching crush on/off. Safe 2..200

// --- Character (on the choir) ----------------------------------------------------------
const float HARM_SOFT        = 0.084f;   // x|x| grit. Safe 0..0.3
const float HARM_CUBE        = 0.042f;   // x^3 grit. Safe 0..0.2
const float MUD_LOW_HZ       = 150.0f;   // Hz, bottom of the mud band. Safe 80..250
const float MUD_HIGH_HZ      = 300.0f;   // Hz, top of the mud band. Safe 200..600
const float MUD_SWAY         = 0.25f;    // mud band sways with the drift LFO (share). Safe 0..0.5
const float MUD_CUT          = 0.245f;   // share of the mud band removed. Safe 0..0.6

// --- Output ----------------------------------------------------------------------------
const float LIMIT_DBFS       = -0.5f;    // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;   // ms (adds this latency). Safe 0.5..1.3

// --- Feel --------------------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;    // ms knob smoothing. Safe 5..200
const float SWITCH_FADE_MS   = 15.0f;    // ms, sub switch fades in and out. Safe 5..100
const float LINK_FADE_MS     = 14.0f;    // ms, Link A / B crossfade. Safe 2..100
const float FOOT_DEBOUNCE_MS = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS     = 220.0f;   // ms: shorter press = tap, longer = hold. Safe 120..600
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
const int K_BASE = KNOB_1, K_DEPTH = KNOB_2, K_MIX = KNOB_3, K_RATE = KNOB_4, K_DRIVE = KNOB_5, K_DUTY = KNOB_6;
const int S_CRUSH = SWITCH_1, S_SUB = SWITCH_2, S_LINK_B = SWITCH_3, S_LINK_A = SWITCH_4;
const int F_BYPASS = FOOTSWITCH_1, F_ROTOR = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int VOICES = 12;
const int BUF_SIZE = 4096;                 // samples per delay / grain buffer (85 ms)
const int BUF_MASK = BUF_SIZE - 1;
const float TWO_PI_F = 2.0f * PI_F;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;
float samples_per_ms = 48.0f;

float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float OnePoleCoef(float hz) { return 1.0f - expf(-TWO_PI_F * hz / sample_rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }
float Frac(float x) { return x - (float)(int)x; }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float Square(float phase, float duty) { return phase < duty ? 1.0f : -1.0f; }

// stepped triangle, -1..+1, snapped to 'steps' levels each side (the NES bass channel trick)
float SteppedTri(float phase, int steps) {
  const int i = (int)(phase * 256.0f) & 0xFF;
  const float t = (float)(i < 128 ? i : 255 - i) * (2.0f / 127.0f) - 1.0f;
  const float q = t * (float)steps;
  return (float)(int)(q + (q >= 0.0f ? 0.5f : -0.5f)) / (float)steps;
}

// stepped triangle window, 0..1
float SteppedWindow(float phase, int steps) {
  const int i = (int)(phase * 256.0f) & 0xFF;
  const float t = (float)(i < 128 ? i : 255 - i) * (1.0f / 127.0f);
  return (float)(int)(t * (float)steps + 0.5f) / (float)steps;
}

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
  void InitAllpass(float hz) {                                      // flat level, same phase turn as a Linkwitz-Riley split
    const float w0 = TWO_PI_F * hz / sample_rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    b0 = (1.0f - al) / na0; b1 = -2.0f * c / na0; b2 = 1.0f; a1 = b1; a2 = b0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// circular buffer with fractional read
struct Buffer {
  float data[BUF_SIZE] = {0}; int w = 0;
  void Write(float x) { data[w] = x; w = (w + 1) & BUF_MASK; }
  float At(float idx) const {                                       // absolute index
    const int i0 = (int)floorf(idx); const float f = idx - (float)i0;
    const float a = data[i0 & BUF_MASK];
    return a + (data[(i0 + 1) & BUF_MASK] - a) * f;
  }
  float Delayed(float samples) const { return At((float)w - samples); }
};

// 0 / 9 Conditioning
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

// 1 Sub: flip-flop divide-by-two, tracked on the low notes with hysteresis (no chatter)
struct SubOctave {
  float lp1 = 0.0f, lp2 = 0.0f, env = 0.0f, state = 1.0f, tone = 0.0f;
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
    return tone;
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

// 2 Feedback: fixed tap off the main buffer, bass and fizz trimmed, soft-bounded (self-oscillation stays tame)
struct Feedback {
  float low = 0.0f, high = 0.0f, low_c = 0.01f, high_c = 0.5f, tap = 960.0f;
  void Init() { low_c = OnePoleCoef(FEEDBACK_LOWCUT_HZ); high_c = OnePoleCoef(FEEDBACK_HICUT_HZ); tap = FEEDBACK_TAP_MS * samples_per_ms; }
  float Process(const Buffer& main, float amount) {
    high += high_c * (main.Delayed(tap) - high);
    low += low_c * (high - low);
    return Saturate(amount * (high - low), 1.0f, 1.0f);
  }
};

// 3 Low lane: Linkwitz-Riley split (the two halves add back flat); only the highs get choired.
//   The dry gets the same phase turn, so dry and low lane stay in step when Mix blends them.
struct LowLane {
  Pass2 lp1, lp2, hp1, hp2, dry_align;
  void Init() {
    lp1.Init(false, LOW_LANE_HZ); lp2.Init(false, LOW_LANE_HZ); hp1.Init(true, LOW_LANE_HZ); hp2.Init(true, LOW_LANE_HZ);
    dry_align.InitAllpass(LOW_LANE_HZ);
  }
  float Dry(float x) { return dry_align.Process(x); }
  float Low(float x) { return lp2.Process(lp1.Process(x)); }
  float High(float x) { return hp2.Process(hp1.Process(x)); }
};

// LFO bank: every phase divides down from one master clock
struct LfoBank {
  float tri = 0.0f, pwm_a = 0.0f, pwm_b = 0.0f, drift = 0.0f, inc = 0.0f;
  void Advance() {
    tri = Frac(tri + inc);
    pwm_a = Frac(pwm_a + inc * PWM_A_SPEED);
    pwm_b = Frac(pwm_b + inc * PWM_B_SPEED);
    drift = Frac(drift + inc * DRIFT_SPEED);
  }
};

// Rotor clock: ticks ROTOR_STEPS_PER_DRIFT times per drift cycle, runs all the time
struct Rotor {
  float phase = 0.0f; int step = 0;
  void Advance(float inc) {
    phase += inc * DRIFT_SPEED * ROTOR_STEPS_PER_DRIFT;
    while (phase >= 1.0f) { phase -= 1.0f; if (++step >= ROTOR_STEPS) step = 0; }
  }
};

// 4 Grain lane: two overlapping grains under stepped windows. Each grain picks up a new
// speed only as it starts (window at zero), so rotor steps land hard but never click.
struct GrainLane {
  float phase = 0.0f, inc = 0.001f, len = 512.0f, span[2] = {1024.0f, 1024.0f}, lp = 0.0f, lp_c = 0.5f, gate = 0.0f;
  void Init(float start_phase, float speed) {
    phase = start_phase; len = GRAIN_MS * samples_per_ms; inc = 1.0f / len;
    span[0] = span[1] = speed * len; lp_c = OnePoleCoef(GRAIN_HICUT_HZ);
  }
  float Process(const Buffer& buf, float speed, float gate_target, float gate_c) {
    phase += inc; if (phase >= 1.0f) phase -= 1.0f;
    const float ph0 = phase, ph1 = Frac(phase + 0.5f);
    if (ph0 < inc) span[0] = speed * len;
    if (ph1 < inc) span[1] = speed * len;
    const float w0 = SteppedWindow(ph0, GRAIN_WIN_STEPS), w1 = SteppedWindow(ph1, GRAIN_WIN_STEPS);
    const float now = (float)buf.w;
    const float s0 = buf.At(now - span[0] - 2.0f + ph0 * span[0]);
    const float s1 = buf.At(now - span[1] - 2.0f - 0.5f * len + ph1 * span[1]);
    lp += lp_c * ((s0 * w0 + s1 * w1) / fmaxf(w0 + w1, 0.0005f) - lp);
    gate += gate_c * (gate_target - gate);
    return lp * (0.5f + 0.5f * gate);
  }
};

// 5 Choir: 12 voices, each with its own spread, depth, speed, phase and mod source
//   (stepped triangle on the main buffer, PWM A or PWM B on the grain-fed PWM buffer)
struct Choir {
  float off[VOICES], depth[VOICES], speed[VOICES], phase[VOICES], duty_bias[VOICES], pwm[VOICES], delay[VOICES];
  int src[VOICES], steps[VOICES];
  float pwm_c = 0.004f, delay_c = 0.002f;
  void Init() {
    uint32_t seed = 0xC0A1BEEF;                                     // fixed seed: same choir every boot
    const float mid = 0.5f * (float)(VOICES - 1);
    for (int v = 0; v < VOICES; v++) {
      float u[4];
      for (int k = 0; k < 4; k++) { seed = seed * 1664525u + 1013904223u; u[k] = (float)((seed >> 8) & 0xFFFF) / 65535.0f; }
      src[v] = v % 3;
      off[v] = (((float)v - mid) * VOICE_SPREAD_MS + (u[0] - 0.5f) * 0.25f) * samples_per_ms;
      depth[v] = 0.70f + 0.55f * u[1];
      speed[v] = 0.82f + 0.40f * u[2];
      phase[v] = u[3];
      const int pick = (int)(u[0] * 3.0f);
      steps[v] = pick == 0 ? 15 : pick == 1 ? 11 : 7;
      duty_bias[v] = (u[2] - 0.5f) * 0.08f;
      pwm[v] = 0.0f; delay[v] = 18.0f * samples_per_ms;
    }
    pwm_c = 1.0f - expf(-1.0f / (PWM_EDGE_MS * 0.001f * sample_rate));
    delay_c = 1.0f - expf(-1.0f / (DELAY_GLIDE_MS * 0.001f * sample_rate));
  }
  float Process(const Buffer& main, const Buffer& pwm_buf, const LfoBank& lfo, float rotor_phase,
                float base, float depth_s, float duty_a, float duty_b, float link_a, float link_b) {
    const float lo = DELAY_MIN_MS * samples_per_ms, hi = DELAY_MAX_MS * samples_per_ms;
    float sum = 0.0f;
    for (int v = 0; v < VOICES; v++) {
      float mod;
      if (src[v] == 0) mod = SteppedTri(Frac(lfo.tri * speed[v] + phase[v]), steps[v]);
      else {
        const bool a = src[v] == 1;
        const float duty = fminf(DUTY_MAX, fmaxf(DUTY_MIN, (a ? duty_a : duty_b) + duty_bias[v]));
        const float free_sq = Square(Frac((a ? lfo.pwm_a : lfo.pwm_b) * speed[v] + phase[v]), duty);
        const float link_sq = Square(Frac(rotor_phase * speed[v] + phase[v]), duty);
        pwm[v] += pwm_c * (Lerp(free_sq, link_sq, a ? link_a : link_b) - pwm[v]);
        mod = pwm[v];
      }
      const float target = fminf(hi, fmaxf(lo, base + off[v] + depth_s * depth[v] * mod));
      delay[v] += delay_c * (target - delay[v]);
      sum += (src[v] == 0 ? main : pwm_buf).Delayed(delay[v]);
    }
    return sum * (1.0f / (float)VOICES);
  }
};

// 6 Crush: sample hold + bit reduction, centred on zero (silence stays silent)
struct Crush {
  float held = 0.0f; int count = 0;
  float Process(float x, int hold, float step, float amount) {
    if (--count <= 0) { count = hold; held = floorf(x / step + 0.5f) * step; }
    return x + amount * (held - x);
  }
};

// 7 Character: a little odd-harmonic grit and a swaying mud cut
struct Character {
  float lp = 0.0f, hp = 0.0f;
  float Process(float x, float lp_c, float hp_c) {
    const float y = x + HARM_SOFT * x * fabsf(x) + HARM_CUBE * x * x * x;
    lp += lp_c * (y - lp);
    hp += hp_c * (lp - hp);
    return y - MUD_CUT * (lp - hp);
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
SubOctave sub;
Feedback feedback;
LowLane low_lane;
Buffer main_buf, pwm_buf, grain_buf;
LfoBank lfo;
Rotor rotor;
GrainLane lane_a, lane_b;
Choir choir;
Crush crush;
Character character;
OutputLimiter limiter;
TapHold fs_bypass, fs_rotor;
Ramp drive_g, drive_ig, makeup, fb_amt, sub_g, crush_amt, mix_r, base_r, depth_r;
float rotor_base_ms = 0.0f;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float BaseTarget(float k)   { return BASE_MIN_MS + k * (BASE_MAX_MS - BASE_MIN_MS); }
float RateTarget(float k)   { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float DutyTarget(float k)   { return DUTY_MIN + k * (DUTY_MAX - DUTY_MIN); }
float DriveTarget(float k)  { return DRIVE_MAX * powf(k, DRIVE_CURVE); }
float MakeupTarget(float k) { return DbToGain(DRIVE_MAKEUP_DB * powf(k, DRIVE_CURVE)); }

float base_k = 0.5f, depth_k = 0.5f, mix_k = 0.5f, rate_k = 0.5f, drive_k = 0.0f, duty_k = 0.5f;
float link_a = 0.0f, link_b = 0.0f, rotor_on = 0.0f, swell = 0.0f, sub_t = 0.0f, crush_t = 0.0f;
float param_coef, switch_coef, link_coef, crush_coef, rise_step, fall_step;
float rotor_coef, rotor_base_coef, gate_coef, mud_lo_c, mud_hi_c, choir_gain;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();

  // footswitches: FS1 tap = bypass, hold = swell (heard even from bypass); FS2 hold = rotor
  fs_bypass.Update(terrarium.FootswitchPressed(F_BYPASS));
  fs_rotor.Update(terrarium.FootswitchPressed(F_ROTOR));
  swell = fs_bypass.holding ? fminf(1.0f, swell + rise_step) : fmaxf(0.0f, swell - fall_step);
  terrarium.SetEffectOn(!fs_bypass.latched || fs_bypass.holding || swell > 0.0f);   // swell rings out, then back to bypass
  fonepole(rotor_on, fs_rotor.stable ? 1.0f : 0.0f, rotor_coef);
  terrarium.SetLed(LED_2, fs_rotor.stable && rotor.phase < 0.5f);

  // knobs and switches
  fonepole(base_k, Knob(K_BASE), param_coef);
  fonepole(depth_k, Knob(K_DEPTH), param_coef);
  fonepole(mix_k, Knob(K_MIX), param_coef);
  fonepole(rate_k, Knob(K_RATE), param_coef);
  fonepole(drive_k, Knob(K_DRIVE), param_coef);
  fonepole(duty_k, Knob(K_DUTY), param_coef);
  fonepole(link_a, terrarium.Switch(S_LINK_A) ? 1.0f : 0.0f, link_coef);
  fonepole(link_b, terrarium.Switch(S_LINK_B) ? 1.0f : 0.0f, link_coef);
  fonepole(sub_t, terrarium.Switch(S_SUB) ? 1.0f : 0.0f, switch_coef);
  fonepole(crush_t, terrarium.Switch(S_CRUSH) ? 1.0f : 0.0f, crush_coef);

  // block-rate targets
  lfo.inc = RateTarget(rate_k) / sample_rate;
  fonepole(rotor_base_ms, ROTOR_BASE_MS[rotor.step] * rotor_on, rotor_base_coef);
  base_r.To(fminf(DELAY_MAX_MS, fmaxf(DELAY_MIN_MS, BaseTarget(base_k) + rotor_base_ms)) * samples_per_ms);
  depth_r.To(depth_k * DEPTH_MAX_MS * samples_per_ms);
  mix_r.To(mix_k);
  const float g = DriveTarget(drive_k);
  drive_g.To(g); drive_ig.To(g > 1e-4f ? 1.0f / g : 0.0f); makeup.To(MakeupTarget(drive_k));
  fb_amt.To(FEEDBACK_REST + (FEEDBACK_SWELL - FEEDBACK_REST) * swell);
  sub_g.To(SUB_LEVEL * sub_t);
  crush_amt.To(CRUSH_MIX * crush_t);
  const int hold = 1 + (int)((float)(CRUSH_HOLD_MAX - 1) * drive_k + 0.5f);
  const float step = 2.0f / powf(2.0f, CRUSH_BITS_LIGHT - (CRUSH_BITS_LIGHT - CRUSH_BITS_HEAVY) * drive_k);
  const float duty_a = DutyTarget(duty_k), duty_b = fminf(DUTY_MAX, fmaxf(DUTY_MIN, 1.0f - duty_a));
  const float sway = 1.0f + MUD_SWAY * SteppedTri(lfo.drift, TRI_STEPS_DRIFT);
  const float mud_lp = fminf(0.5f, mud_hi_c * sway), mud_hp = fminf(0.5f, mud_lo_c * sway);

  for (size_t i = 0; i < size; i++) {
    lfo.Advance();
    rotor.Advance(lfo.inc);
    const float dry = in[0][i];
    const float x = gate.Process(in_cond.Process(dry));                           // 0
    float w = x + sub_g.Next() * sub.Process(x);                                  // 1
    w += feedback.Process(main_buf, fb_amt.Next());                               // 2
    w = makeup.Next() * Saturate(w, drive_g.Next(), drive_ig.Next());
    const float low = low_lane.Low(w), high = low_lane.High(w);                        // 3
    grain_buf.Write(high);                                                        // 4
    const float speed_a = Lerp(LANE_A_SPEED, ROTOR_LANE_A[rotor.step], rotor_on);
    const float speed_b = Lerp(LANE_B_SPEED, ROTOR_LANE_B[rotor.step], rotor_on);
    const float gate_a = Lerp(Square(lfo.pwm_a, duty_a), Square(rotor.phase, duty_a), link_a);
    const float gate_b = Lerp(Square(lfo.pwm_b, duty_b), Square(rotor.phase, duty_b), link_b);
    const float grains = lane_a.Process(grain_buf, speed_a, gate_a, gate_coef)
                       + lane_b.Process(grain_buf, speed_b, gate_b, gate_coef);
    main_buf.Write(high);
    pwm_buf.Write(high + GRAIN_MIX * grains);
    const float drift = DRIFT_MS * samples_per_ms * SteppedTri(lfo.drift, TRI_STEPS_DRIFT);
    float c = choir.Process(main_buf, pwm_buf, lfo, rotor.phase, base_r.Next() + drift,   // 5
                            depth_r.Next(), duty_a, duty_b, link_a, link_b);
    c = crush.Process(c, hold, step, crush_amt.Next());                           // 6
    c = character.Process(c, mud_lp, mud_hp);                                     // 7
    const float wet = LOW_LANE_LEVEL * low + choir_gain * c;
    float y = Lerp(low_lane.Dry(x), wet, mix_r.Next());                           // 8
    y = limiter.Process(out_cond.Process(y));                                     // 9
    out[0][i] = terrarium.Output(dry, y);                                         // 10
    out[1][i] = out[0][i];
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
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);      // FOOTSWITCH_1 tap/hold is handled above

  param_coef  = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  switch_coef = CoefFromMs(SWITCH_FADE_MS, block_rate);
  link_coef   = CoefFromMs(LINK_FADE_MS, block_rate);
  crush_coef  = CoefFromMs(CRUSH_FADE_MS, block_rate);
  rise_step   = block_ms / SWELL_RISE_MS;
  fall_step   = block_ms / SWELL_FALL_MS;
  rotor_coef  = CoefFromMs(ROTOR_FADE_MS, block_rate);
  rotor_base_coef = CoefFromMs(ROTOR_BASE_GLIDE_MS, block_rate);
  gate_coef   = 1.0f - expf(-1.0f / (GRAIN_GATE_MS * 0.001f * sample_rate));
  mud_lo_c    = TWO_PI_F * MUD_LOW_HZ / sample_rate;
  mud_hi_c    = TWO_PI_F * MUD_HIGH_HZ / sample_rate;
  choir_gain  = DbToGain(CHOIR_LEVEL_DB);

  in_cond.Init(); out_cond.Init(); gate.Init();
  sub.Init(); feedback.Init(); low_lane.Init();
  lane_a.Init(0.0f, LANE_A_SPEED); lane_b.Init(0.25f, LANE_B_SPEED);
  choir.Init(); limiter.Init();

  base_k = Knob(K_BASE); depth_k = Knob(K_DEPTH); mix_k = Knob(K_MIX);
  rate_k = Knob(K_RATE); drive_k = Knob(K_DRIVE); duty_k = Knob(K_DUTY);
  base_r.Jump(BaseTarget(base_k) * samples_per_ms); depth_r.Jump(depth_k * DEPTH_MAX_MS * samples_per_ms);
  mix_r.Jump(mix_k); makeup.Jump(MakeupTarget(drive_k));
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
