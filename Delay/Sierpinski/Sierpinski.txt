// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// SIERPINSKI - a fractal delay
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// The repeats are cut into slices and dealt out across three taps by a fractal that traces the edge of a
// Sierpinski triangle. Its turns pitch the slices up or down, flip them backwards, and fold the sound going in.
//
// CONTROLS
//   KNOB_1 (A1) Time      60-900 ms
//   KNOB_2 (A2) Feedback  how long the repeats last. Near CW they hold at a steady level instead of dying
//   KNOB_3 (A3) Mix       the dry stays at full up to about 60%, then gives way to the repeats
//   KNOB_4 (A4) Depth     four steps: how many times the fractal folds in on itself, so how finely it slices
//   KNOB_5 (A5) Macro     up to about 60%: how far the turns shift pitch. From 40%: which taps feed back.
//                          All the way: how hard the sound going into the repeats is folded
//   KNOB_6 (A6) Level     output volume: CCW silent, noon unity, CW +12 dB
//   SWITCH_1 (D10) Quantize  turn pitches snap to the nearest semitone
//   SWITCH_2 (D9)  Reflect   slices on the turns play backwards
//   SWITCH_3 (D8)  Deep      slow, long grains from twice as far back, on the later turns
//   SWITCH_4 (D7)  Fractal   on = the fractal deals the slices. Off = the taps take turns, no pitch, no folding
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Hold: tap = on/off, hold = only while held. The fractal stops where it is
//   LED_1          on = effect on
//   LED_2          blinks each time the fractal starts over. While held, a short blink every quarter second
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] ------------------------------------------------> [4 Mix]
//   wet: [0] > [1 Folder] > [2 Delay line] > [3 Fractal: slices, grains] -----------> [4 Mix]
//              feedback: [3] > tone, low cut, loop limiter > back into [2]
//   [4 Mix] > [5 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The fractal. A short string of letters is rewritten a few times by two rules, and grows into the path around a
//   Sierpinski triangle. Each slice of the delay time plays the next letter: one of the two straight moves picks the
//   first or second tap, a turn picks the third and pitches it.
//   The slices. Each slice is a short grain read from the delay line, faded in and out, overlapping its neighbours,
//   so the taps hand over to each other without clicks.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 115,000 instructions per 1 ms block, steady across settings (most of it is the 2x folder)
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
//   Memory: the 3-second delay line lives in the Seed's SDRAM.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
struct Step;                  // the Arduino IDE writes its prototypes above everything: these let it name them
struct Grain;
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

// --- 0 Conditioning and soft gate -----------------------------------------------------------
const float INPUT_TRIM_DB     = 0.0f;     // dB, trim before anything else. Safe -12..+6
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz, rumble and DC cut. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz, ultrasonic cut. Safe 10000..20000
const float GATE_THRESHOLD_DB = -65.0f;   // dBFS, hiss below this is turned down. Safe -90..-50
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 1.0f;     // ms. Safe 0.1..5
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- 1 Folder (KNOB_5) ----------------------------------------------------------------------------
const float FOLD_DRIVE_MAX    = 2.0f;     // x, extra gain into the folder at KNOB_5 CW. Safe 1..4
const float FOLD_EXTRA_DRIVE  = 0.0f;     // 0..1, a fixed push on top, for a dirtier pedal. Safe 0..1
const float FOLD_LEVEL_COMP   = 0.7f;     // how much the repeats are turned down as Macro folds harder (0.7 = -4.6 dB at CW). Safe 0..1.5
const float FOLD_SMOOTH_MS    = 15.0f;    // ms, how fast the folder follows the fractal. Safe 2..60

// --- 2 Delay and feedback ------------------------------------------------------------------------
const float TIME_MIN_MS       = 60.0f;    // ms, KNOB_1 CCW. Safe 20..300
const float TIME_MAX_MS       = 900.0f;   // ms, KNOB_1 CW. Safe 300..1300 (the line holds 3 s, Deep reads 2.2x Time)
const float TAP_B_RATIO       = 0.6667f;  // second tap, as a share of Time. Safe 0.3..1
const float TAP_C_RATIO       = 1.3333f;  // third tap. Safe 1..1.5
const float DEEP_RATIO        = 2.2f;     // Deep grains, as a share of Time. Safe 1.5..2.5
const float FB_MAX            = 2.2f;    // loop gain at KNOB_2 CW with Fractal on: the slices leave gaps, so it takes
                                          // more than 1 to hold. The loop limiter keeps it from running away. Safe 1..3
const float FB_PLAIN_SCALE    = 0.70f;   // share of that with Fractal off, where nothing is lost each time round. Safe 0.4..1
const float FB_TONE_HZ        = 3500.0f;  // Hz, the repeats darken above this each time round. Safe 1000..12000
const float FB_LOWCUT_HZ      = 60.0f;    // Hz, and lose this much low end. Safe 20..200
const float FB_GLIDE_MS       = 4.0f;     // ms, how fast the loop hands over from tap to tap. Safe 1..20
const float FB_CEILING        = 0.5f;     // the most a held repeat comes back at. Lower = quieter holds. Safe 0.2..0.8

// --- 3 Fractal (KNOB_4, SW1..SW4) ----------------------------------------------------------------
const int   GEN_MIN           = 1;        // rewrites at KNOB_4 CCW. Safe 1..3
const int   GEN_MAX           = 4;        // rewrites at KNOB_4 CW. Safe 2..5
const float SLICE_MIN_MS      = 3.0f;     // ms, the shortest slice. Shorter = buzzier. Safe 2..20
const float SLICE_MAX_MS      = 80.0f;    // ms, the longest slice. Safe 20..200
const float PITCH_UP          = 1.5f;     // ratio a + turn reaches at full pitch (1.5 = a fifth up). Safe 1..2
const float PITCH_DOWN        = 0.6667f;  // ratio a - turn reaches (0.667 = a fifth down). Safe 0.5..1
const float DOWNBEAT_ACCENT   = 1.6f;     // x, how much louder the fractal's first slice is. Safe 1..3
const float DEEP_LEVEL        = 0.35f;    // Deep grains' level. Safe 0..1

// --- 4 Mix ---------------------------------------------------------------------------------------
const float MIX_DRY_HOLD      = 0.60f;    // KNOB_3 position where the dry starts to fade. Safe 0.3..1
const float WET_MAKEUP_DB     = 1.5f;    // dB on the repeats, so Mix CW sits near the dry. Safe -6..+6

// --- 5 Output (KNOB_6) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 0.0f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 25.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 8000..20000
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------------
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap, longer = hold (both footswitches). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_TIME = KNOB_1, K_FEEDBACK = KNOB_2, K_MIX = KNOB_3, K_DEPTH = KNOB_4, K_MACRO = KNOB_5, K_LEVEL = KNOB_6;
const int SW_QUANT = SWITCH_1, SW_REFLECT = SWITCH_2, SW_DEEP = SWITCH_3, SW_FRACTAL = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float CoefFromHz(float hz, float rate) { return 1.0f - expf(-TWO_PI_F * hz / rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float Saturate(float x) { return x / (1.0f + fabsf(x)); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }

// RBJ biquads: 2nd-order Butterworth cuts, transposed direct form II.
struct Biquad2 {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Pass(bool high, float hz) {                  // high = true: low cut; false: high cut
    const float w0 = 2.0f * PI_F * hz / sample_rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    const float k = high ? (1.0f + c) * 0.5f : (1.0f - c) * 0.5f;
    b0 = k / na0; b1 = (high ? -2.0f * k : 2.0f * k) / na0; b2 = k / na0;
    a1 = -2.0f * c / na0; a2 = (1.0f - al) / na0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 0 / 5 Conditioning: boost, then ultra-low and ultra-high roll-off
struct Conditioner {
  Biquad2 low_cut, high_cut; float gain = 1.0f;
  void Init(float boost_db, float low_hz, float high_hz) {
    gain = DbToGain(boost_db); low_cut.Pass(true, low_hz); high_cut.Pass(false, high_hz);
  }
  float Process(float x) { return high_cut.Process(low_cut.Process(x * gain)); }
};

// 0 Soft gate: downward expander, never a hard mute
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.02f, close_c = 0.0001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
  }
  void Update() {                                   // once per block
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

// Halfband filter for the 2x oversampled folder (23 taps, every other one is zero)
struct HalfBand {
  float z[23] = {0};
  float Run(float x) {
    static const float c[6] = {-0.000171618f, 0.002421813f, -0.010517505f, 0.031470201f, -0.083021369f, 0.309848418f};
    for (int k = 22; k > 0; k--) z[k] = z[k - 1];
    z[0] = x;
    float y = 0.5f * z[11];
    for (int j = 0; j < 6; j++) y += c[j] * (z[2 * j] + z[22 - 2 * j]);
    return y;
  }
};

// ---- 1 Folder: shapes only what goes into the delay line. The fractal moves its settings each slice; they glide
//      there sample by sample. Folds are smooth (a sine), the old hard corners sprayed non-harmonic junk.
struct Folder {
  float drive = 1.0f, asym = 0.0f, fold = 0.0f, bias = 0.0f, mod_depth = 0.0f, harm = 0.0f, bite = 0.0f, makeup = 1.0f, t_makeup = 1.0f;
  float t_drive = 1.0f, t_asym = 0.0f, t_fold = 0.0f, t_bias = 0.0f, t_mod = 0.0f, t_harm = 0.0f, t_bite = 0.0f;
  HalfBand up, down;
  float phase = 0.0f, phase_inc = 0.0f, glide = 0.001f, presence = 0.0f, dc_x = 0.0f, dc_y = 0.0f, dc_r = 0.999f;
  void Init(float sr) { glide = CoefFromMs(FOLD_SMOOTH_MS, sr); dc_r = expf(-TWO_PI_F * 15.0f / sr); }
  void Target(char symbol, int pos, float amt, bool active, float sr) {
    const float user = fclamp(FOLD_EXTRA_DRIVE, 0.0f, 1.0f);
    t_makeup = 1.0f / (1.0f + FOLD_LEVEL_COMP * (active ? amt : 0.0f));   // folding thickens the sound: keep it level
    if (!active || (amt < 0.001f && user < 0.001f)) {
      t_drive = 1.0f + 1.6f * user; t_asym = t_fold = t_bias = t_mod = 0.0f;
      t_harm = 0.10f * user; t_bite = 0.08f * user; t_fold = 0.10f * user; phase_inc = 0.0f; return;
    }
    const uint8_t code = (uint8_t)((pos * 7 + (int)symbol) & 7);       // where the fractal is picks the colour
    const bool turn = symbol == '+' || symbol == '-';
    t_drive = (1.0f + amt * (0.85f + 0.18f * (float)code)) * (1.0f + (FOLD_DRIVE_MAX - 1.0f) * amt * amt) * (1.0f + 1.6f * user);
    t_asym  = fclamp(amt * ((code & 1) ? 0.50f : 0.12f), 0.0f, 0.85f);
    t_fold  = fclamp(amt * ((code & 2) ? 0.85f : 0.30f) + 0.10f * user, 0.0f, 0.98f);
    t_bias  = amt * (code == 7 ? 0.07f : 0.02f);
    t_mod   = amt * (0.06f + 0.035f * (float)(code & 3));
    t_harm  = fclamp(amt * ((code & 4) ? 0.32f : 0.18f) + 0.10f * user, 0.0f, 0.45f);
    t_bite  = fclamp(amt * (turn ? 0.28f : 0.12f) + 0.08f * user, 0.0f, 0.40f);
    float rate = 0.25f + amt * (0.35f + 0.75f * (float)(code & 3));
    if (symbol == '+') rate *= 1.5f;
    if (symbol == '-') rate *= 0.75f;
    phase_inc = rate / sr;
  }
  float Shape(float x, float ax_gate, float lfo, float d, float a, float thr, float h) const {
    x = x * d + bias * ax_gate;
    x = x > 0.0f ? x * (1.0f + a) : x * (1.0f - a);
    x = thr * sinf(x / thr);                                             // smooth fold: folds back past thr*pi/2
    const float x2 = x * x, x3 = x2 * x;
    x = x + h * (0.85f * (x3 - x) + 0.15f * (x3 * x2 - x3));
    return Saturate(x);
  }
  float Process(float x) {
    drive += glide * (t_drive - drive); asym += glide * (t_asym - asym); fold += glide * (t_fold - fold);
    bias += glide * (t_bias - bias); mod_depth += glide * (t_mod - mod_depth); harm += glide * (t_harm - harm); bite += glide * (t_bite - bite);
    makeup += glide * (t_makeup - makeup);
    phase += phase_inc; if (phase >= 1.0f) phase -= 1.0f;
    const float lfo = (phase < 0.5f ? 4.0f * phase : 4.0f - 4.0f * phase) - 1.0f;
    // The offset only rides on a note: on its own it sat in the loop as a constant hum after you stopped
    const float ax = fabsf(x);
    presence += (ax > presence ? 0.01f : 0.0002f) * (ax - presence);
    const float gate_b = fclamp(presence * 80.0f, 0.0f, 1.0f);
    const float d = drive * (1.0f + mod_depth * lfo), a = fclamp(asym + 0.35f * mod_depth * lfo, 0.0f, 0.85f);
    const float thr = fclamp((0.65f - 0.45f * fold) * (1.0f - bite * 0.25f * lfo), 0.12f, 0.85f);
    // folded at twice the sample rate, so the folds' highest overtones don't wrap back down as junk
    const float u0 = up.Run(2.0f * x), u1 = up.Run(0.0f);
    down.Run(Shape(u0, gate_b, lfo, d, a, thr, harm));
    const float y = down.Run(Shape(u1, gate_b, lfo, d, a, thr, harm));
    const float o = dc_r * (dc_y + y - dc_x); dc_x = y; dc_y = o;      // no DC into the loop
    return o * makeup;
  }
};

// ---- 2 Delay line (SDRAM)
const int DELAY_LEN = 144000;                                          // 3 s
float DSY_SDRAM_BSS delay_buf[DELAY_LEN];
int write_pos = 0;
float ReadDelay(float pos) {
  while (pos < 0.0f) pos += (float)DELAY_LEN;
  while (pos >= (float)DELAY_LEN) pos -= (float)DELAY_LEN;
  const int i0 = (int)pos, i1 = i0 + 1 >= DELAY_LEN ? 0 : i0 + 1;
  const float fr = pos - (float)i0;
  return delay_buf[i0] + fr * (delay_buf[i1] - delay_buf[i0]);
}

// Feedback: tone, low cut and a limiter so a held repeat sits at the ceiling instead of dying or running away
struct LoopTone {
  float lp = 0.0f, hp = 0.0f, a_lp = 0.3f, a_hp = 0.01f, env = 0.0f, gain = 1.0f, att = 0.1f, rel = 0.001f;
  void Init(float sr) { a_lp = CoefFromHz(FB_TONE_HZ, sr); a_hp = CoefFromHz(FB_LOWCUT_HZ, sr); att = CoefFromMs(1.5f, sr); rel = CoefFromMs(180.0f, sr); }
  float Process(float x) {
    lp += a_lp * (x - lp); hp += a_hp * (lp - hp);
    const float y = lp - hp, ay = fabsf(y);
    env += (ay > env ? att : rel) * (ay - env);
    const float target = env > FB_CEILING ? FB_CEILING / (env + 1e-9f) : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);
    return Saturate(y * gain);
  }
};

// ---- 3 The fractal: Sierpinski arrowhead curve. Start "A", rewrite A -> B-A-B and B -> A+B+A
const int LSYS_LEN = 512;
char lsys_a[LSYS_LEN], lsys_b[LSYS_LEN];
char *lsys = lsys_a;
int lsys_len = 0, lsys_pos = 0;
void Grow(int generations) {
  char *cur = lsys_a, *nxt = lsys_b;
  cur[0] = 'A'; cur[1] = '\0';
  for (int g = 0; g < generations; g++) {
    int r = 0, w = 0;
    while (cur[r] != '\0' && w < LSYS_LEN - 10) {
      const char c = cur[r++];
      if (c == 'A')      { nxt[w++] = 'B'; nxt[w++] = '-'; nxt[w++] = 'A'; nxt[w++] = '-'; nxt[w++] = 'B'; }
      else if (c == 'B') { nxt[w++] = 'A'; nxt[w++] = '+'; nxt[w++] = 'B'; nxt[w++] = '+'; nxt[w++] = 'A'; }
      else nxt[w++] = c;
    }
    nxt[w] = '\0';
    char *t = cur; cur = nxt; nxt = t;
  }
  lsys = cur; lsys_len = (int)strlen(lsys); lsys_pos = 0;
}

struct Step { bool downbeat; uint8_t tap; float pitch; int8_t dir; char symbol; };
float Quantize(float ratio) { return powf(2.0f, roundf(12.0f * log2f(ratio)) / 12.0f); }
Step NextStep(bool fractal, bool reflect, bool quant, float pitch_amt) {
  Step s = {false, 0, 1.0f, 1, 'A'};
  if (!fractal) {                                                     // taps take turns
    s.tap = (uint8_t)(lsys_pos % 3); s.symbol = 'A';
    lsys_pos = (lsys_pos + 1) % 12; s.downbeat = lsys_pos == 0; return s;
  }
  const char c = lsys[lsys_pos];
  s.symbol = c;
  if (++lsys_pos >= lsys_len) { lsys_pos = 0; s.downbeat = true; }
  if (c == 'B') s.tap = 1;
  else if (c == '+' || c == '-') {
    s.tap = 2;
    s.pitch = Lerp(1.0f, c == '+' ? PITCH_UP : PITCH_DOWN, pitch_amt);
    if (quant) s.pitch = Quantize(s.pitch);
    s.dir = reflect ? -1 : 1;
  }
  return s;
}

// Grains: a slice of the delay line read at a pitch, forwards or backwards, under a triangle fade.
// Each is two slices long, so neighbours overlap and add back to a steady level.
struct Grain { bool on; float pos, inc; int age, len; float amp; };
const int GRAINS_PER_TAP = 8, DEEP_GRAINS = 10;
Grain grains[3][GRAINS_PER_TAP], deep[DEEP_GRAINS];
void Spawn(Grain *pool, int n, float anchor, float rate, int len, float amp) {
  for (int i = 0; i < n; i++) if (!pool[i].on) {
    Grain &g = pool[i];
    g.on = true; g.age = 0; g.len = len; g.amp = amp; g.inc = rate;
    g.pos = rate >= 0.0f ? anchor - (float)len * rate : anchor;      // a forward grain ends where the tap is
    return;
  }
}
float RunGrains(Grain *pool, int n) {
  float sum = 0.0f;
  for (int i = 0; i < n; i++) {
    Grain &g = pool[i];
    if (!g.on) continue;
    const float ph = (float)g.age / (float)(g.len - 1);
    sum += ReadDelay(g.pos) * (1.0f - fabsf(2.0f * ph - 1.0f)) * g.amp;
    g.pos += g.inc;
    if (++g.age >= g.len) g.on = false;
  }
  return sum;
}

// 5 Output limiter: lookahead gain riding, then a last-resort clamp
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

// The footswitches: the state flips the moment you press. Let go quickly and it stays, hold and it flips back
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
struct LatchSwitch {
  TapHold sw; bool latched = true;
  bool Update(bool raw) { sw.Update(raw); if (sw.tapped) latched = !latched; return sw.stable ? !latched : latched; }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
LatchSwitch bypass_fs, hold_fs;
Folder folder;
LoopTone loop_tone;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float k_time = 0.35f, k_fb = 0.35f, k_mix = 0.5f, k_depth = 0.5f, k_macro = 0.5f, k_level = 0.5f, knob_a = 0.05f;
float level_s = 1.0f;
float fb_w[3] = {1.0f, 0.0f, 0.0f}, fb_glide = 0.01f;
float pitch_amt = 0.0f, geometry = 0.0f, fold_amt = 0.0f, wet_makeup = 1.0f;
bool sw_quant = false, sw_reflect = false, sw_deep = false, sw_fractal = false, held = false;
int slice_len = 2400, slice_count = 0, gen_now = 3, gen_want = 3, led2_left = 0;
Step step = {true, 0, 1.0f, 1, 'A'};

void ReadControls() {
  k_time += knob_a * (KnobScaled(K_TIME) - k_time);       k_fb += knob_a * (KnobScaled(K_FEEDBACK) - k_fb);
  k_mix += knob_a * (KnobScaled(K_MIX) - k_mix);          k_depth += knob_a * (KnobScaled(K_DEPTH) - k_depth);
  k_macro += knob_a * (KnobScaled(K_MACRO) - k_macro);    k_level += knob_a * (KnobScaled(K_LEVEL) - k_level);
  pitch_amt = Smoothstep(0.0f, 0.6f, k_macro);           // Macro: pitch first,
  geometry  = Smoothstep(0.4f, 1.0f, k_macro);           // which taps feed back from 40%,
  fold_amt  = k_macro;                                    // and the folder across the whole turn
  gen_want = GEN_MIN + (int)(fclamp(k_depth, 0.0f, 1.0f) * ((float)(GEN_MAX - GEN_MIN) + 0.99f));
  sw_quant = terrarium.Switch(SW_QUANT); sw_reflect = terrarium.Switch(SW_REFLECT);
  sw_deep = terrarium.Switch(SW_DEEP);   sw_fractal = terrarium.Switch(SW_FRACTAL);
}

// CPU meter (CPU_PRINT): the chip's cycle counter around the callback
volatile uint32_t cpu_sum = 0, cpu_peak = 0, cpu_blocks = 0;
uint32_t CpuNow() {
#ifdef DWT
  return DWT->CYCCNT;
#else
  return 0;
#endif
}

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  held = hold_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));          // starts off
  ReadControls();
  gate.Update();

  const float time_ms = Lerp(TIME_MIN_MS, TIME_MAX_MS, fclamp(k_time, 0.0f, 1.0f));
  const float lo = (float)(DELAY_LEN / 64), hi = (float)(DELAY_LEN - 9000);
  const int d_a = (int)fclamp(time_ms * 0.001f * sample_rate, lo, hi);
  const int d_b = (int)fclamp((float)d_a * TAP_B_RATIO, lo, hi), d_c = (int)fclamp((float)d_a * TAP_C_RATIO, lo, hi);
  const int d_deep = (int)fclamp((float)d_a * DEEP_RATIO, lo, hi);
  // one pass of the fractal spans the delay time
  slice_len = (int)fclamp((float)d_a / (float)(sw_fractal && lsys_len > 0 ? lsys_len : 12),
                          SLICE_MIN_MS * 0.001f * sample_rate, SLICE_MAX_MS * 0.001f * sample_rate);
  const float fb_gain = fclamp(k_fb, 0.0f, 1.0f) * FB_MAX * (sw_fractal ? 1.0f : FB_PLAIN_SCALE);
  const float mix = fclamp(k_mix, 0.0f, 1.0f), dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix), wet_g = mix * wet_makeup;
  const float level = LevelTarget(fclamp(k_level, 0.0f, 1.0f));

  for (size_t i = 0; i < size; i++) {
    const float x = gate.Process(in_cond.Process(in[0][i]));                    // 0

    // 3 the fractal deals a slice
    if (++slice_count >= slice_len) {
      slice_count = 0;
      if (!held) {
        // a new depth waits for the end of the pass, where the fractal starts over anyway
        if (gen_want != gen_now && (lsys_pos == 0 || !sw_fractal)) { Grow(gen_want); gen_now = gen_want; }
        step = NextStep(sw_fractal, sw_reflect, sw_quant, pitch_amt);
        folder.Target(step.symbol, lsys_pos, fold_amt, sw_fractal, sample_rate);
      }
      const float wp = (float)write_pos, anchor[3] = {wp - (float)d_a, wp - (float)d_b, wp - (float)d_c};
      const int len = 2 * slice_len;
      if (step.downbeat) {
        for (int t = 0; t < 3; t++) Spawn(grains[t], GRAINS_PER_TAP, anchor[t], 1.0f, len, DOWNBEAT_ACCENT / 3.0f);
        led2_left = 60;
      } else Spawn(grains[step.tap], GRAINS_PER_TAP, anchor[step.tap], step.pitch * (float)step.dir, len, 1.0f);
      if (sw_deep && sw_fractal && lsys_pos > lsys_len / 2 && (step.symbol == '+' || step.symbol == '-')) {
        const float r = (sw_reflect && step.symbol == '-') ? -step.pitch : step.pitch;
        Spawn(deep, DEEP_GRAINS, wp - (float)d_deep, r, (int)fclamp(6.0f * (float)slice_len, 800.0f, 8000.0f), DEEP_LEVEL);
      }
    }
    const float tap0 = RunGrains(grains[0], GRAINS_PER_TAP), tap1 = RunGrains(grains[1], GRAINS_PER_TAP);
    const float tap2 = RunGrains(grains[2], GRAINS_PER_TAP), deep_out = RunGrains(deep, DEEP_GRAINS);
    const float taps[3] = {tap0, tap1, tap2};

    // 2 feedback: the tap in play, crossfaded toward the other two by Macro. Each tap's share glides over a few
    //    ms, a hard switch every slice wrote a step into the line. (Crossfading to just the next tap fed the loop
    //    from a tap that was often silent, and the repeats died.)
    const int focus = step.tap % 3;
    float fb_bus = sw_deep ? 0.25f * deep_out : 0.0f;
    for (int t = 0; t < 3; t++) {
      fb_w[t] += fb_glide * ((t == focus ? 1.0f - geometry : geometry) - fb_w[t]);
      fb_bus += fb_w[t] * taps[t];
    }
    fb_bus *= fb_gain;
    const float fb_in = loop_tone.Process(fb_bus);
    delay_buf[write_pos] = folder.Process(x) + fb_in;                             // 1
    if (++write_pos >= DELAY_LEN) write_pos = 0;

    // 4 mix, 5 output
    const float wet = tap0 + tap1 + tap2 + deep_out;
    level_s += 0.002f * (level - level_s);                                     // glides between blocks
    const float safe = limiter.Process(level_s * out_cond.Process(dry_g * x + wet_g * wet));
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
  }
  terrarium.SetLed(LED_2, led2_left > 0 || (held && (cpu_blocks & 255u) < 32u));
  if (led2_left > 0) led2_left--;
  const uint32_t cpu_used = CpuNow() - cpu_t0;                                 // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  block_ms = 1000.0f * (float)DAISY.AudioBlockSize() / sample_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);          // LatchSwitch runs it: tap or hold
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  hold_fs.latched = false;
  folder.Init(sample_rate); loop_tone.Init(sample_rate);
  knob_a = 1.0f - expf(-block_ms / 20.0f);
  fb_glide = CoefFromMs(FB_GLIDE_MS, sample_rate);           // 20 ms knob glide
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  memset(delay_buf, 0, sizeof(delay_buf));
  memset(grains, 0, sizeof(grains)); memset(deep, 0, sizeof(deep));
  terrarium.Process();
  k_time = KnobScaled(K_TIME); k_fb = KnobScaled(K_FEEDBACK); k_mix = KnobScaled(K_MIX);
  k_depth = KnobScaled(K_DEPTH); k_macro = KnobScaled(K_MACRO); k_level = KnobScaled(K_LEVEL);
  ReadControls();
  level_s = LevelTarget(k_level);
  Grow(gen_want); gen_now = gen_want;
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
#ifdef DWT                                          // CPU meter: needs the chip's cycle counter
  static uint32_t last_cpu = 0;
  if (CPU_PRINT && millis() - last_cpu > 250 && cpu_blocks > 0) {
    last_cpu = millis();
    const float budget = (float)SystemCoreClock * (float)DAISY.AudioBlockSize() / sample_rate;   // cycles per block
    const float avg = 100.0f * (float)cpu_sum / (float)cpu_blocks / budget, peak = 100.0f * (float)cpu_peak / budget;
    cpu_sum = 0; cpu_blocks = 0; cpu_peak = 0;
    Serial.print("CPU avg % "); Serial.print(avg, 1); Serial.print("  peak % "); Serial.print(peak, 1); Serial.print("\n");
  }
#endif
}
