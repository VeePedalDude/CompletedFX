// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// PHOSPHOR - waveform-picture flanger
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// Like an oscilloscope, Phosphor keeps taking a "picture" of the last few ms of your
// playing. Every peak in the picture becomes an in-phase tap of a multi-tap comb, and
// every dip becomes an inverted tap, placed at that peak's age (its distance back in
// time). A pitched note repeats its peaks once per cycle, so the taps land one period
// apart and the comb's teeth line up with the note's own harmonics: a flanger that
// tunes itself to whatever you play. Chords and noise make messier pictures and
// stranger combs. New pictures glide the taps to their new places, and the scope's time
// base sweeps (zooms the picture in and out), so the comb's teeth slide across the
// harmonics instead of sitting on them: that slide is the flange.
//
// CONTROLS
//   KNOB_1 Window      picture length, 8-40 ms (long enough for a low E: 12 ms)
//   KNOB_2 Refresh     pictures per second, 2-40
//   KNOB_3 Taps        how many peaks/dips become taps, 1-12 (strongest first; fewer = cleaner flange)
//   KNOB_4 Feedback    comb regeneration (rings in key near the top, never clips)
//   KNOB_5 Sweep       how fast the time base zooms, 0.05-2 Hz. Full CCW = still (the comb
//                      stays tuned to the note, no flange)
//   KNOB_6 Mix         dry to full comb (full wet = all comb above the bass, which stays clean)
//   SWITCH_1 (D10)     Octave up: made from the positive half of the wave, swelling with
//                      each peak (it runs through the comb, landing on its teeth)
//   SWITCH_2 (D9)      Octave down: flips on each dip, swelling with the negative half
//                      (it goes around the comb so the bass stays whole)
//   SWITCH_3 (D8)      Inverse: the octaves trade halves and fill the wave's valleys
//   SWITCH_4 (D7)      Roam: off, the taps snap onto the note's period (anchored), so the
//                      sweep is smooth and at the top of each sweep the comb and its
//                      feedback ring on the note's harmonics. On, the taps sit wherever
//                      each picture caught them and the comb jumps around with your playing
//   FOOTSWITCH_1       bypass (LED_1)
//   FOOTSWITCH_2       Freeze: tap = latch, hold = while held. LED_2 blinks with each
//                      new picture, solid while frozen
//
// SIGNAL FLOW
//   in > 0 Conditioning (pre boost, rumble + ultrasonic cut) + gate > 1 Picture (scope trace > peaks/dips > taps)
//      > 2 Octaves (from the scope trace) > 3 Tap glide + sweep > 4 Multi-tap comb (+ feedback)
//      > 5 Mix (bass below 150 Hz kept clean, + octave down)
//      > 6 Conditioning (post boost, same cuts) + limiter > 7 Bypass > out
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
const float PRE_BOOST_DB      = 0.0f;     // dB, gain into the pedal (dry and effect). Safe -12..+18
const float POST_BOOST_DB     = 0.0f;     // dB, gain at the output, before the limiter. Safe -12..+12
const float GATE_THRESHOLD_DB = -65.0f;   // dBFS, hiss below this is turned down. Safe -90..-50
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 0.1f;     // ms, opens on the first loud sample. Safe 0.05..2
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- 1 Picture ------------------------------------------------------------------------
const float WINDOW_MIN_MS    = 8.0f;     // picture length at Window CCW. Safe 4..15
const float WINDOW_MAX_MS    = 40.0f;    // at Window CW (40 = 2 cycles of a 7-string low B). Safe 20..40
const float REFRESH_MIN_HZ   = 2.0f;     // pictures per second at Refresh CCW. Safe 0.5..5
const float REFRESH_MAX_HZ   = 40.0f;    // at Refresh CW. Safe 10..60
const int   TAPS_MIN         = 1;        // taps at Taps CCW (1 = a classic single-tap flanger). Safe 1..4
const int   TAPS_MAX         = 12;       // taps at Taps CW. Safe 4..12
const float PICTURE_LP_HZ    = 2000.0f;  // Hz, the picture sees the shape, not the fizz. Safe 800..5000
const float PEAK_THRESHOLD   = 0.2f;     // a peak must reach this share of the loudest point. Safe 0.05..0.6
const float ANCHOR_PEAK_SHARE = 0.6f;   // peaks this share of the strongest set the note's period when anchoring. Safe 0.3..0.9
const float PEAK_SPACING_MS  = 0.3f;     // ms, wiggles closer than this count as one peak. Safe 0.1..1
const float PICTURE_GATE_DB  = -50.0f;   // dBFS, quieter pictures are ignored (the last one holds). Safe -70..-30
const float ONSET_PICTURE_MS = 12.0f;    // ms after a pick attack, an extra picture is taken (0 = off). Safe 0..40
const float PERSISTENCE      = 0.0f;     // share of the last picture kept: a phosphor trail (0 = off). Safe 0..0.9

// --- 2 Octaves (SWITCH_1 up, SWITCH_2 down, SWITCH_3 inverse) ------------------------------
const float OCT_UP_LEVEL     = 2.4f;     // octave up level. Safe 0..4
const float OCT_DOWN_LEVEL   = 0.8f;     // octave down level. Safe 0..1.5
const float OCT_SHAPE_MS     = 0.7f;     // ms, how closely the swells follow each half cycle (lower = grittier). Safe 0.2..5
const float OCT_LEVEL_HZ     = 12.0f;    // Hz, how fast the octaves follow your playing level. Safe 4..30
const float OCT_DOWN_HYST    = 0.15f;    // dips must reach this share of the note level to flip the sub. Safe 0.05..0.4
const float OCT_DOWN_TONE_HZ = 600.0f;   // Hz, rounds the sub's square edges. Safe 150..1000
const float OCT_HICUT_HZ     = 5000.0f;  // Hz, smooths the octave up. Safe 2000..10000
const float SWITCH_FADE_MS   = 15.0f;    // ms, octave switches fade in and out. Safe 5..100

// --- 2 Taps -----------------------------------------------------------------------------
const float DELAY_MIN_MS     = 0.25f;    // ms, shortest tap: where the sweep bottoms out (shorter = more jet). Safe 0.1..3
const float GLIDE_MIN_MS     = 120.0f;   // taps slide (in two gentle stages) over about one picture's time, at least this. Safe 60..200
const float GLIDE_MAX_MS     = 300.0f;   // and at most this. Safe 100..1000
const float MATCH_MS         = 2.0f;     // ms, a new tap glides from an old one this close; farther ones fade in. Safe 0.5..5
const float TAP_FADE_MS      = 40.0f;    // ms, taps fade in and out this fast (the glide only moves them). Safe 5..100

// --- 3 Sweep (the scope's time base) ------------------------------------------------------
const float SWEEP_MIN_HZ     = 0.05f;    // Hz, sweep just past Sweep CCW. Safe 0.02..0.2
const float SWEEP_MAX_HZ     = 2.0f;     // Hz, at Sweep CW (fast + long Window = deep vibrato). Safe 1..4
const float SWEEP_MAX_BEND   = 0.08f;    // most the sweep may bend pitch (0.08 = 8%): long pictures sweep slower
                                         // so it stays a flange, not a vibrato. Safe 0.02..0.3
const float SWEEP_DEPTH_OCT  = 5.0f;     // octaves the picture zooms: sweep width (5 = taps shrink to 1/32 of their age). Safe 1..6
const float SWEEP_OFF_KNOB   = 0.03f;    // Sweep knob below this = no sweep. Safe 0.01..0.1

// --- 3 Comb -------------------------------------------------------------------------------
const float FEEDBACK_MAX     = 0.95f;    // regeneration at Feedback CW. Safe 0..0.99
const float FEEDBACK_CURVE   = 0.6f;     // knob curve (below 1 = more ring early in the turn; 0.6 puts noon at 0.63). Safe 0.4..1
const float LEAD_SHARE       = 0.5f;     // share of the comb always given to the strongest tap: deeper cuts (0 = all taps equal). Safe 0..0.8
const float LOOP_CEILING     = 0.7f;     // level where the loop starts to round off (no clipping). Safe 0.3..0.9
const float WET_HICUT_HZ     = 14000.0f; // Hz, smooths the comb. Safe 4000..16000
const float WET_LEVEL_DB     = 0.0f;     // dB, comb makeup so full wet is about as loud as dry. Safe 0..12
const float BASS_KEEP_HZ     = 150.0f;   // Hz, below this the output stays clean at every Mix setting, so sweeping
                                         // short taps can't thin the bass (clean bass 6 dB/oct, comb cut 12 dB/oct). Safe 60..300
const float WET_PRESENCE_DB  = 3.0f;     // dB, gives back the highs the moving taps blur (output only). Safe 0..6
const float WET_PRESENCE_HZ  = 2500.0f;  // Hz, where that lift starts. Safe 1000..5000
const float KEEPER_MAX_DB    = 9.0f;     // dB, most the level keeper lifts an output that cancels itself (0 = off). Safe 0..12
const float KEEPER_CUT_DB    = 6.0f;     // dB, most it trims a comb that piles up on a clean note (0 = boost only). Safe 0..12
const float KEEPER_MS        = 300.0f;   // ms, how slowly it adjusts (slow = no pumping). Safe 100..2000
const float TAPS_MAKEUP      = 0.4f;     // more taps get this much makeup (taps^this) on the output only. Safe 0..0.5

// --- Output -------------------------------------------------------------------------------
const float LIMIT_DBFS       = -0.5f;    // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;   // ms (adds this latency). Safe 0.5..1.3

// --- Feel ----------------------------------------------------------------------------------
const float PARAM_GLIDE_MS   = 40.0f;    // ms knob smoothing. Safe 5..200
const float FOOT_DEBOUNCE_MS = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS     = 220.0f;   // ms: shorter press = tap, longer = hold. Safe 120..600
const float FRAME_BLINK_MS   = 25.0f;    // ms LED_2 lights for each new picture. Safe 10..80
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
const int K_WINDOW = KNOB_1, K_REFRESH = KNOB_2, K_TAPS = KNOB_3, K_FEEDBACK = KNOB_4, K_SWEEP = KNOB_5, K_MIX = KNOB_6;
const int S_OCT_UP = SWITCH_1, S_OCT_DOWN = SWITCH_2, S_INVERSE = SWITCH_3, S_ROAM = SWITCH_4;
const int F_FREEZE = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int LINE_SIZE = 4096;                // samples per history buffer (85 ms)
const int MAX_WINDOW = 2048;               // samples in the biggest picture (42 ms)
const int MAX_TAPS = 12;
const int MAX_CANDIDATES = 64;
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

// circular history with fractional read (age in samples: 1 = the newest sample)
struct History {
  float data[LINE_SIZE] = {0}; int w = 0;
  void Write(float x) { data[w] = x; w = (w + 1) & (LINE_SIZE - 1); }
  float Age(float age) const {
    float pos = (float)w - age; if (pos < 0.0f) pos += (float)LINE_SIZE;
    const int i = (int)pos; const float f = pos - (float)i;
    const int i0 = i & (LINE_SIZE - 1);                              // pos can round up to exactly LINE_SIZE
    return data[i0] + (data[(i0 + 1) & (LINE_SIZE - 1)] - data[i0]) * f;
  }
  float AgeInt(int age) const { return data[(w - age) & (LINE_SIZE - 1)]; }
};

// 0 / 6 Conditioning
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

// 1 Picture: a scope trace of the last Window ms. Peaks and dips become taps:
//   delay = how long ago the peak happened, gain = its height (dips come out inverted).
struct Tap { float delay, gain; };
struct Picture {
  float img[MAX_WINDOW] = {0};
  int len = 0;
  Tap taps[MAX_TAPS]; int count = 0;
  // returns false (keep the old taps) when the picture is too quiet to read
  bool Take(const History& trace, int window, int want, bool anchor) {
    const float keep = window == len ? PERSISTENCE : 0.0f;       // trail only when the frame size holds
    len = window;
    float loud = 0.0f;
    for (int i = 0; i < len; i++) {                               // i = 0 is the oldest point
      img[i] = keep * img[i] + (1.0f - keep) * trace.AgeInt(len - i);
      loud = fmaxf(loud, fabsf(img[i]));
    }
    if (loud < DbToGain(PICTURE_GATE_DB)) return false;
    const int spacing = (int)(PEAK_SPACING_MS * samples_per_ms) + 1;
    const float min_age = DELAY_MIN_MS * samples_per_ms, level_floor = PEAK_THRESHOLD * loud;
    Tap cand[MAX_CANDIDATES]; int n = 0;
    for (int i = 1; i < len - 1 && n < MAX_CANDIDATES; i++) {
      const float v = img[i];
      const bool is_peak = v > level_floor && v > img[i - 1] && v >= img[i + 1];
      const bool is_dip = v < -level_floor && v < img[i - 1] && v <= img[i + 1];
      if (!is_peak && !is_dip) continue;
      bool biggest = true;                                         // wiggles near a bigger peak don't count
      for (int j = i - spacing; j <= i + spacing && biggest; j++)
        if (j >= 0 && j < len && j != i && (is_peak ? img[j] > v : img[j] < v)) biggest = false;
      const float age = (float)(len - i);
      if (biggest && age >= min_age) cand[n++] = {age, v};
    }
    if (n == 0) return false;
    count = 0;                                                     // strongest first
    for (int k = 0; k < want && k < n; k++) {
      int best = k;
      for (int j = k + 1; j < n; j++) if (fabsf(cand[j].gain) > fabsf(cand[best].gain)) best = j;
      const Tap t = cand[best]; cand[best] = cand[k]; cand[k] = t;
      taps[count++] = t;
    }
    float sum = 0.0f;
    for (int k = 0; k < count; k++) sum += fabsf(taps[k].gain);
    for (int k = 0; k < count; k++) taps[k].gain *= (1.0f - LEAD_SHARE) / sum;   // taps add up to unity at most,
    taps[0].gain += copysignf(LEAD_SHARE, taps[0].gain);                       // the strongest leads
    if (anchor) Snap(cand, n, min_age);
    return true;
  }
  // Anchoring (Roam off): a note's peaks repeat once per cycle. The period is read from the
  // strongest peaks of the whole picture (not just the chosen taps, so even one tap gets it),
  // then the taps slide so the peaks sit on whole cycles (1x, 2x, 3x the period): the comb
  // lines up with the note's harmonics and stays put from picture to picture. No repeat
  // found (a chord, noise): the taps stay where the picture caught them.
  void Snap(const Tap* cand, int n, float min_age) {
    bool lead_peak = false;                                        // peaks set the family (dips only if there are no peaks),
    for (int k = 0; k < n; k++) if (cand[k].gain > 0.0f) lead_peak = true;  // so it can't flip between pictures
    float strongest = 0.0f;
    for (int k = 0; k < n; k++) if ((cand[k].gain > 0.0f) == lead_peak) strongest = fmaxf(strongest, fabsf(cand[k].gain));
    const float strong = ANCHOR_PEAK_SHARE * strongest, min_gap = PEAK_SPACING_MS * samples_per_ms;
    float period = 1e9f, lead_age = 1e9f, youngest = 1e9f;
    for (int a = 0; a < n; a++) {
      if ((cand[a].gain > 0.0f) != lead_peak || fabsf(cand[a].gain) < strong) continue;
      lead_age = fminf(lead_age, cand[a].delay);
      for (int b = 0; b < n; b++) {
        const float gap = cand[b].delay - cand[a].delay;
        if ((cand[b].gain > 0.0f) == lead_peak && fabsf(cand[b].gain) >= strong && gap > min_gap) period = fminf(period, gap);
      }
    }
    if (period > 1e8f) return;
    for (int k = 0; k < count; k++) youngest = fminf(youngest, taps[k].delay);
    float shift = period - lead_age;
    while (youngest + shift < min_age) shift += period;
    for (int k = 0; k < count; k++) taps[k].delay += shift;
  }
};

// 2 Octaves, from the scope trace (the same waveform the pictures are taken of).
//   Up: the wave squared (twice the pitch, no corners), swelling as the wave rises into
//       each peak, so some of the note's own pitch rides along with the octave (the oddity).
//   Down: a flip-flop that flips on each dip (half the pitch), swelling with each dip.
//   Inverse: up swells into the dips and down into the peaks, filling the valleys.
struct Octaves {
  float pos1 = 0.0f, pos2 = 0.0f, neg1 = 0.0f, neg2 = 0.0f;         // smooth level of each half of the wave
  float w_pos = 0.0f, w_neg = 0.0f, w_pos2 = 0.0f, w_neg2 = 0.0f, avg = 0.0f;
  float state = 1.0f, tone1 = 0.0f, tone2 = 0.0f; bool armed = false;
  float shape_c = 0.03f, level_c = 0.002f, avg_c = 0.003f, tone_c = 0.08f;
  Pass2 up_lp;
  void Init() {
    shape_c = 1.0f - expf(-1.0f / (OCT_SHAPE_MS * 0.001f * sample_rate));
    level_c = OnePoleCoef(OCT_LEVEL_HZ);
    avg_c = OnePoleCoef(20.0f); tone_c = OnePoleCoef(OCT_DOWN_TONE_HZ);
    up_lp.Init(false, OCT_HICUT_HZ);
  }
  static float Swell(float u) { const float u2 = u * u; return u2 / (1.0f + u2); }  // 0 at zero, rounds off near the peak: no corners
  void Process(float t, float inverse, float& up, float& down) {     // inverse: 0..1, crossfaded
    // peak height and dip depth from smooth averages (a half-wave averages 1/pi of its peak):
    // a tracker that jumps on every new peak puts corners in the octaves, these don't
    pos1 += level_c * (fmaxf(t, 0.0f) - pos1); pos2 += level_c * (pos1 - pos2);
    neg1 += level_c * (fmaxf(-t, 0.0f) - neg1); neg2 += level_c * (neg1 - neg2);
    const float pn = PI_F * pos2 + 1e-4f, nn = PI_F * neg2 + 1e-4f;
    w_pos2 += shape_c * (2.0f * Swell(fmaxf(0.0f, t) / pn) - w_pos2); w_pos += shape_c * (w_pos2 - w_pos);   // swell into each peak
    w_neg2 += shape_c * (2.0f * Swell(fmaxf(0.0f, -t) / nn) - w_neg2); w_neg += shape_c * (w_neg2 - w_neg); // swell into each dip
    const float sq = t * t / (fmaxf(pn, nn) + 0.5f * fabsf(t));      // squared: an octave with no corners
                                                                     // (the |t| part caps it while the level catches up on a new note)
    avg += avg_c * (sq - avg);
    up = up_lp.Process(2.0f * (sq - avg) * Lerp(w_pos, w_neg, inverse));
    const float h = OCT_DOWN_HYST * nn, w_down = Lerp(w_neg, w_pos, inverse);
    if (t > h) armed = true;
    else if (armed && t < -h && w_down < 0.05f) { armed = false; state = -state; }   // one flip per dip (half the pitch),
    tone1 += tone_c * (state * nn - tone1);                          // only while its swell is near silent
    tone2 += tone_c * (tone1 - tone2);
    down = tone2 * w_down;
  }
};

// 3 Tap glide + sweep: each new tap takes over the nearest old tap and glides there; one with no
//   neighbour starts silent at its spot and fades in; left-over taps fade out.
struct TapBank {
  float delay[MAX_TAPS], delay1[MAX_TAPS], gain[MAX_TAPS], gain1[MAX_TAPS], delay_to[MAX_TAPS], gain_to[MAX_TAPS], makeup = 1.0f, makeup_to = 1.0f;
  Ramp delay_r[MAX_TAPS], gain_r[MAX_TAPS], makeup_r;
  void Init() {
    for (int k = 0; k < MAX_TAPS; k++) {
      delay[k] = delay1[k] = delay_to[k] = DELAY_MIN_MS * samples_per_ms; gain[k] = gain1[k] = gain_to[k] = 0.0f;
      delay_r[k].Jump(delay[k]); gain_r[k].Jump(0.0f);
    }
    makeup_r.Jump(1.0f);
  }
  void Assign(const Picture& p) {
    bool claimed[MAX_TAPS] = {false};
    const float match = MATCH_MS * samples_per_ms;
    for (int t = 0; t < p.count; t++) {
      const float d = p.taps[t].delay;
      int pick = -1; float best = match;
      for (int k = 0; k < MAX_TAPS; k++)                            // nearest sounding tap
        if (!claimed[k] && gain_to[k] != 0.0f && fabsf(delay[k] - d) < best) { best = fabsf(delay[k] - d); pick = k; }
      if (pick < 0) {                                              // else the quietest free one
        float quiet = 1e9f;
        for (int k = 0; k < MAX_TAPS; k++)
          if (!claimed[k] && fabsf(gain[k]) + fabsf(gain1[k]) + fabsf(gain_to[k]) < quiet) { quiet = fabsf(gain[k]) + fabsf(gain1[k]) + fabsf(gain_to[k]); pick = k; }
        if (fabsf(gain[pick]) + fabsf(gain1[pick]) < 0.0001f) { delay[pick] = delay1[pick] = d; delay_r[pick].Jump(d); }  // silent: move it straight there
      }
      claimed[pick] = true; delay_to[pick] = d; gain_to[pick] = p.taps[t].gain;
    }
    for (int k = 0; k < MAX_TAPS; k++) if (!claimed[k]) gain_to[k] = 0.0f;
    makeup_to = powf((float)p.count, TAPS_MAKEUP);              // taps split the level: give it back
  }
  void Glide(float c, float fade_c) {                              // once per block
    for (int k = 0; k < MAX_TAPS; k++) {
      delay1[k] += c * (delay_to[k] - delay1[k]); delay[k] += c * (delay1[k] - delay[k]);   // two stages: no pitch steps
      gain1[k] += fade_c * (gain_to[k] - gain1[k]); gain[k] += fade_c * (gain1[k] - gain[k]);   // two stages: fades start gently
      delay_r[k].To(delay[k]); gain_r[k].To(gain[k]);
    }
    makeup += fade_c * (makeup_to - makeup); makeup_r.To(makeup);
  }
  float Span(float shortest) const {                               // longest sounding tap past the shortest, samples
    float span = 0.0f;
    for (int k = 0; k < MAX_TAPS; k++) if (gain_to[k] != 0.0f) span = fmaxf(span, delay_to[k] - shortest);
    return span;
  }
  float Read(const History& line, float zoom, float shortest) {   // zoom 0..1 squeezes the taps toward the shortest delay
    float y = 0.0f;
    for (int k = 0; k < MAX_TAPS; k++) {
      const float d = shortest + zoom * (delay_r[k].Next() - shortest), g = gain_r[k].Next();
      if (g != 0.0f) y += g * line.Age(d);
    }
    return y;
  }
};

// 4 Comb loop: feedback stays clean below LOOP_CEILING, then rounds off toward 1
float SoftBound(float x) {
  const float a = fabsf(x);
  if (a <= LOOP_CEILING) return x;
  const float r = 1.0f - LOOP_CEILING;
  return copysignf(LOOP_CEILING + r * tanhf((a - LOOP_CEILING) / r), x);
}

// 6 Output limiter (gain riding, no clipping)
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
Pass2 trace_lp1, trace_lp2;
Octaves octaves;
History trace, line;
Picture picture;
TapBank bank;
Pass2 wet_lp;
float presence_lp = 0.0f, presence_c = 0.3f, presence_k = 0.4f;
float bass_clean = 0.0f, bass_c = 0.02f;
Pass2 comb_lowcut;

// level keeper: the comb's taps can cancel each other (many taps, fast Refresh, Roam on) or pile
// up on its resonant peaks. It compares the mixed output's level with what goes in and slowly
// evens it out with one gain on dry and comb together (so the cuts keep their depth),
// and holds still when you stop playing so feedback tails ring out untouched.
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
  float Process(float in, float comb) {
    in_env += env_c * (fabsf(in) - in_env); out_env += env_c * (fabsf(comb) - out_env);
    return comb * gain.Next();
  }
};
LevelKeeper keeper;
float keeper_c = 0.003f;
OutputLimiter limiter;
TapHold fs_freeze;
Ramp fb_r, mix_r, up_r, down_r;
float up_t = 0.0f, down_t = 0.0f, inverse_t = 0.0f, switch_coef = 0.1f;
Ramp inverse_r;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
int   WindowTarget(float k)  { return (int)((WINDOW_MIN_MS + k * (WINDOW_MAX_MS - WINDOW_MIN_MS)) * samples_per_ms); }
float RefreshTarget(float k) { return REFRESH_MIN_HZ * powf(REFRESH_MAX_HZ / REFRESH_MIN_HZ, k); }
int   TapsTarget(float k)    { return TAPS_MIN + (int)(k * k * (float)(TAPS_MAX - TAPS_MIN) + 0.5f); }  // squared: noon = 4 taps, the flangiest part gets the most knob
float GlideMs(float refresh_hz) { return Clamp(1000.0f / refresh_hz, GLIDE_MIN_MS, GLIDE_MAX_MS); }
bool  SweepOn(float k)       { return k >= SWEEP_OFF_KNOB; }
float SweepHz(float k)       { return SWEEP_MIN_HZ * powf(SWEEP_MAX_HZ / SWEEP_MIN_HZ, (k - SWEEP_OFF_KNOB) / (1.0f - SWEEP_OFF_KNOB)); }
float ZoomAt(float phase)    { return exp2f(-SWEEP_DEPTH_OCT * (0.5f + 0.5f * cosf(TWO_PI_F * phase))); }  // 1 at mid-phase; a sine in octaves (no corners, no pitch jumps)
float FeedbackTarget(float k){ return FEEDBACK_MAX * powf(k, FEEDBACK_CURVE); }

float window_k = 0.5f, refresh_k = 0.5f, taps_k = 0.5f, fb_k = 0.0f, sweep_k = 0.5f, mix_k = 0.5f;
float sweep_phase = 0.5f, zoom_t = 1.0f, shortest_tap = 24.0f;
Ramp zoom_r;
float onset_fast = 0.0f, onset_slow = 0.0f, onset_fast_c = 0.02f, onset_slow_c = 0.0002f, onset_wait_ms = -1.0f, onset_hold_ms = 0.0f;
float param_coef, fade_coef, wet_gain, frame_clock = 0.0f, blink_ms = 0.0f;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  gate.Update();

  // knobs, switches, freeze footswitch
  fonepole(window_k, Knob(K_WINDOW), param_coef);
  fonepole(refresh_k, Knob(K_REFRESH), param_coef);
  fonepole(taps_k, Knob(K_TAPS), param_coef);
  fonepole(fb_k, Knob(K_FEEDBACK), param_coef);
  fonepole(sweep_k, Knob(K_SWEEP), param_coef);
  fonepole(mix_k, Knob(K_MIX), param_coef);
  fs_freeze.Update(terrarium.FootswitchPressed(F_FREEZE));
  const bool frozen = fs_freeze.latched || fs_freeze.holding;

  // 1 a new picture every 1/Refresh seconds (none while frozen)
  // a new note gets its own picture right away instead of playing through the old one
  onset_hold_ms -= block_ms;
  if (ONSET_PICTURE_MS > 0.0f && onset_hold_ms <= 0.0f && onset_fast > 2.0f * onset_slow && onset_fast > DbToGain(PICTURE_GATE_DB)) {
    onset_wait_ms = ONSET_PICTURE_MS; onset_hold_ms = 80.0f;
  }
  bool onset_frame = false;
  if (onset_wait_ms >= 0.0f) { onset_wait_ms -= block_ms; if (onset_wait_ms < 0.0f) onset_frame = true; }
  frame_clock += RefreshTarget(refresh_k) * block_ms * 0.001f;
  if (frame_clock >= 1.0f || onset_frame) {
    if (frame_clock >= 1.0f) frame_clock -= 1.0f;
    if (!frozen && picture.Take(trace, WindowTarget(window_k), TapsTarget(taps_k), !terrarium.Switch(S_ROAM))) {
      bank.Assign(picture);
      blink_ms = FRAME_BLINK_MS;
    }
  }
  blink_ms -= block_ms;
  terrarium.SetLed(LED_2, frozen || blink_ms > 0.0f);

  // 3 taps glide toward the latest picture; the time base sweeps (zooms) the whole comb
  bank.Glide(CoefFromMs(GlideMs(RefreshTarget(refresh_k)), sample_rate / block_size), fade_coef);
  if (SweepOn(sweep_k)) {
    const float bend_cap = SWEEP_MAX_BEND / (SWEEP_DEPTH_OCT * 0.6931f * PI_F * fmaxf(bank.Span(shortest_tap), 1.0f) / sample_rate);
    sweep_phase += fminf(SweepHz(sweep_k), bend_cap) * block_ms * 0.001f;
    if (sweep_phase >= 1.0f) sweep_phase -= 1.0f;
    zoom_t = ZoomAt(sweep_phase);
  } else {
    sweep_phase = 0.5f;                                              // restarts from the full picture
    fonepole(zoom_t, 1.0f, param_coef);
  }
  zoom_r.To(zoom_t);
  fb_r.To(FeedbackTarget(fb_k)); mix_r.To(mix_k);
  fonepole(up_t, terrarium.Switch(S_OCT_UP) ? OCT_UP_LEVEL : 0.0f, switch_coef);
  fonepole(down_t, terrarium.Switch(S_OCT_DOWN) ? OCT_DOWN_LEVEL : 0.0f, switch_coef);
  up_r.To(up_t); down_r.To(down_t);
  fonepole(inverse_t, terrarium.Switch(S_INVERSE) ? 1.0f : 0.0f, switch_coef);
  inverse_r.To(inverse_t);
  keeper.Update(keeper_c);

  for (size_t n = 0; n < size; n++) {
    const float dry = in[0][n];
    const float x = gate.Process(in_cond.Process(dry));                         // 0
    onset_fast += onset_fast_c * (fabsf(x) - onset_fast); onset_slow += onset_slow_c * (fabsf(x) - onset_slow);
    const float t = trace_lp2.Process(trace_lp1.Process(x));
    trace.Write(t);                                                             // 1 the scope trace
    float up, down;
    octaves.Process(t, inverse_r.Next(), up, down);                                      // 2
    const float s = x + up_r.Next() * up;
    const float wet = wet_lp.Process(bank.Read(line, zoom_r.Next(), shortest_tap)); // 3-4 taps read the comb line
    const float fb = fb_r.Next();
    line.Write(SoftBound(s + fb * wet));
    presence_lp += presence_c * (wet - presence_lp);
    const float bright = wet + presence_k * (wet - presence_lp);              // presence lift, outside the loop
    const float m = mix_r.Next();                                               // 5 equal-power mix:
    const float raw = wet_gain * bank.makeup_r.Next() * bright;
    bass_clean += bass_c * (s - bass_clean);
    const float comb = comb_lowcut.Process(raw);                                // the comb above the bass
    const float c = cosf(m * HALF_PI_F);
    const float top = s - bass_clean;                                           // equal-power mix above the bass (no dip at noon);
    float y = keeper.Process(top, c * top + sinf(m * HALF_PI_F) * comb);        // one gain on dry + comb, so the cuts keep their depth
    y += bass_clean;                                                            // the bass stays whole
    y += down_r.Next() * down;
    y = limiter.Process(out_cond.Process(y));                                   // 6
    out[0][n] = terrarium.Output(dry, y);                                       // 7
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
  terrarium.Init();

  param_coef = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  fade_coef = CoefFromMs(0.5f * TAP_FADE_MS, block_rate);         // two stages of half the time each
  wet_gain = DbToGain(WET_LEVEL_DB);
  presence_c = OnePoleCoef(WET_PRESENCE_HZ); presence_k = DbToGain(WET_PRESENCE_DB) - 1.0f;
  bass_c = OnePoleCoef(BASS_KEEP_HZ); comb_lowcut.Init(true, BASS_KEEP_HZ);
  in_cond.Init(PRE_BOOST_DB); out_cond.Init(POST_BOOST_DB); gate.Init(); limiter.Init();
  trace_lp1.Init(false, PICTURE_LP_HZ); trace_lp2.Init(false, PICTURE_LP_HZ);
  wet_lp.Init(false, WET_HICUT_HZ);
  bank.Init(); octaves.Init(); keeper.Init();
  keeper_c = CoefFromMs(KEEPER_MS, block_rate);
  onset_fast_c = 1.0f - expf(-1.0f / (0.002f * sample_rate)); onset_slow_c = 1.0f - expf(-1.0f / (0.15f * sample_rate));
  switch_coef = CoefFromMs(SWITCH_FADE_MS, block_rate);

  window_k = Knob(K_WINDOW); refresh_k = Knob(K_REFRESH); taps_k = Knob(K_TAPS);
  fb_k = Knob(K_FEEDBACK); sweep_k = Knob(K_SWEEP); mix_k = Knob(K_MIX);
  shortest_tap = DELAY_MIN_MS * samples_per_ms; zoom_r.Jump(1.0f);
  fb_r.Jump(FeedbackTarget(fb_k)); mix_r.Jump(mix_k);

#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
