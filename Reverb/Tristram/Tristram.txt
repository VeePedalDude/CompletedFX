// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// TRISTRAM - dark rhythmic echo and a stone chamber
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// A cluster of dark, rhythmic echoes walks down into a huge stone room. Flip SW1 and the wet side goes through a
// mid-90s soundcard: a 22 kHz, 16-bit converter and a small analog amp, voiced toward a certain town's theme.
//
// CONTROLS
//   KNOB_1 (A1) Mix        dry to wet. The dry stays full up to noon, then gives way
//   KNOB_2 (A2) Spacing    how far apart the echoes fall, 85-285 ms. Turning it crossfades, no pitch warble
//   KNOB_3 (A3) Feedback   how many times the echoes come back
//   KNOB_4 (A4) Room       how long the chamber rings, 2-12 s
//   KNOB_5 (A5) Damping    CCW = the stone stays bright, CW = the highs die off fast
//   KNOB_6 (A6) Level      output volume: CCW silent, noon unity, CW +12 dB. With SW1 on it also drives the old amp
//   SWITCH_1 (D10) Soundcard  the wet side through the period EQ, converter and amp
//   SWITCH_2 (D9)  Diffuse    smears the echoes into each other
//   SWITCH_3 (D8)  Return     a little of the chamber feeds back into the echoes
//   SWITCH_4 (D7)  Double     a detuned double on the wet side, and a wider drift on the echoes
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Freeze: tap = on/off, hold = only while held. The room holds and stops listening
//   BOTH           Infinite: the room holds forever and keeps listening, so what you play stacks on top. Tap
//                  FOOTSWITCH_2 (or both again) to let go
//   LED_1          on = effect on
//   LED_2          a slow blink with the echoes' drift. On = frozen or infinite
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] -----------------------------------------------------------------> [5 Mix]
//   wet: [0] > [1 Wet feed filters] > [2 Echoes, reflections] > [3 Chamber] > [4 Double, soundcard] > [5 Mix]
//        SW3 sends a little of [3] back into [2]
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The echoes. Four taps at uneven multiples of the spacing, quieter as they go, fed back through a dark filter.
//   They drift very slowly, and the even and odd taps drift opposite ways.
//   The chamber. Eight delay lines whose lengths are room distances (in metres) turned into prime numbers of
//   samples, mixed back into each other by a matrix that keeps energy exactly, and losing it only through damping,
//   so the ring time is what the knob says. Frozen, nothing is lost.
//   The soundcard. A fixed EQ moves the wet toward a period recording, then a 22 kHz, 16-bit converter and a small
//   analog output amp with a soft overload. Only the wet goes through it; your dry attack stays clean.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 94,000 instructions per 1 ms block, steady across settings
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
//   Memory: the echo line and the chamber live in the Seed's SDRAM.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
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

// --- 1 Wet feed --------------------------------------------------------------------------------
const float FEED_LOWCUT_HZ    = 60.0f;    // Hz, the lows kept out of the echoes and room. Safe 35..100
const float FEED_HICUT_HZ     = 9200.0f;  // Hz, the highs kept out. Safe 4000..14000

// --- 2 Echoes (KNOB_2, KNOB_3, SWITCH_2, SWITCH_4) ---------------------------------------------
const float ECHO_MIN_MS       = 85.0f;    // ms, KNOB_2 CCW. Safe 50..100
const float ECHO_MAX_MS       = 285.0f;   // ms, KNOB_2 CW. Safe 150..300
const float ECHO_FB_MAX       = 0.68f;    // feedback at KNOB_3 CW. Safe 0..0.75
const float ECHO_TAP_RATIO[4] = {1.0f, 2.06f, 3.17f, 4.39f};   // when each tap falls, in spacings
const float ECHO_TAP_GAIN[4]  = {0.53f, 0.25f, 0.14f, 0.08f};  // how loud each is (adds up to 1)
const float ECHO_TONE_HZ      = 3200.0f;  // Hz, the repeats darken above this each time round. Safe 1500..8000
const float ECHO_FADE_MS      = 95.0f;    // ms, a new spacing crossfades in over this. Safe 50..200
const float EARLY_MS[8]       = {29.0f, 37.0f, 43.0f, 53.0f, 61.0f, 71.0f, 83.0f, 97.0f};   // first reflections
const float EARLY_GAIN[8]     = {0.18f, -0.12f, 0.11f, 0.09f, -0.08f, 0.06f, -0.05f, 0.04f};
const float DIFFUSE_MIX       = 0.82f;    // how much SW2 smears the echoes. Safe 0..1
const float AP_GAIN           = 0.60f;    // the smear's strength. Safe 0..0.75
const float DRIFT_RATE        = 0.19f;    // Hz, the echoes' slow drift. Safe 0.05..0.5
const float DRIFT_MS          = 0.75f;    // ms of drift. Safe 0..1.5
const float DRIFT_DUAL_MS     = 1.50f;    // ms of drift with SW4 on. Safe 0..3

// --- 3 Chamber (KNOB_4, KNOB_5, SWITCH_3, footswitches) -----------------------------------------
const float RT60_MIN          = 2.0f;     // s, KNOB_4 CCW. Safe 1..3
const float RT60_MAX          = 12.0f;    // s, KNOB_4 CW. Safe 6..15
const float DAMP_MIN          = 0.22f;    // the highs' ring time as a share of the lows', KNOB_5 CW. Safe 0.1..0.5
const float DAMP_MAX          = 0.85f;    // at KNOB_5 CCW. Safe 0.5..1
const float DAMP_HZ           = 1900.0f;  // Hz, where "the highs" start. Safe 800..4000
const float TANK_IN           = 0.32f;    // how hard the room is fed. Safe 0.1..0.5
const float CROSS_RETURN      = 0.045f;   // how much SW3 sends back to the echoes. Safe 0..0.05
const float FREEZE_MS         = 150.0f;   // ms, Freeze and Infinite fade in and out. Safe 100..300
const float FREEZE_GAIN       = 0.99999f; // how much a frozen room keeps each time round. Under 1. Safe 0.9999..0.99999
const float INFINITE_INPUT    = 0.5f;     // how much of your playing stacks into an infinite room. Safe 0.1..1
const float TANK_RAIL         = 0.6f;     // the most each room line can hold; Infinite rides up against it. Safe 0.3..1

// --- 4 Double and soundcard (SWITCH_1, SWITCH_4, KNOB_6) ----------------------------------------
const float DOUBLE_MS         = 18.0f;    // ms, the double's delay. Safe 12..30
const float DOUBLE_LEVEL      = 0.24f;    // how loud the double is. Safe 0..0.4
const float VINTAGE_SR        = 22050.0f; // Hz, the soundcard's rate. Safe 18000..24000
const float VINTAGE_LP        = 5200.0f;  // Hz, its filters. Safe 3500..9000
const float VINTAGE_GAIN      = 1.20f;    // its mixer gain. Safe 1..2
const float VINTAGE_HP        = 105.0f;   // Hz, its output coupling. Safe 60..180
const float VINTAGE_AMP_DRIVE = 1.20f;    // its amp at Level noon. Safe 1..2
const float VINTAGE_AMP_EXTRA = 3.0f;     // extra amp drive at Level CW. Safe 0..4
const float VINTAGE_AMP_KNEE  = 0.20f;    // how soon the amp rounds off. Safe 0.1..0.5
const float VINTAGE_ALIAS_HZ  = 10000.0f; // Hz, the steep cut before the card samples. Keep under its rate / 2. Safe 8000..10500
// The period EQ: low shelf 560 Hz +5.5 dB, bell 2020 Hz -5.4 dB Q 0.66, high shelf 3530 Hz +3.0 dB, at 48 kHz.
// Coefficients: b0, b1, b2, a1, a2.
const int   MATCH_SECTIONS = 3;
const float MATCH_SOS[MATCH_SECTIONS][5] = {
  {1.01660139f, -1.90989741f, 0.90035797f, -1.91155385f, 0.91530293f},
  {0.90152376f, -1.51986257f, 0.67306370f, -1.51986257f, 0.57458746f},
  {1.33666150f, -1.88563964f, 0.73314534f, -1.30803723f, 0.49220443f},
};

// --- 5 Mix (KNOB_1) ------------------------------------------------------------------------------
const float MIX_DRY_HOLD      = 0.50f;    // KNOB_1 position where the dry starts to fade. Safe 0.3..1
const float WET_MAKEUP_DB     = 4.0f;    // dB on the wet, so Mix CW sits near the dry. Safe -6..+8
const float ECHO_LEVEL        = 0.74f;    // the echoes in the wet. Safe 0..1
const float ROOM_LEVEL        = 1.0f;     // the chamber in the wet. Safe 0..1

// --- 6 Output (KNOB_6) -----------------------------------------------------------------------------------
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
const int K_MIX = KNOB_1, K_SPACING = KNOB_2, K_FEEDBACK = KNOB_3, K_ROOM = KNOB_4, K_DAMPING = KNOB_5, K_LEVEL = KNOB_6;
const int SW_SOUNDCARD = SWITCH_1, SW_DIFFUSE = SWITCH_2, SW_RETURN = SWITCH_3, SW_DOUBLE = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float Knee(float x) {                                 // straight to 0.7, then rounds off toward 1
  const float a = fabsf(x), k = 0.7f;
  if (a <= k) return x;
  const float o = a - k;
  return copysignf(k + o / (1.0f + o / (1.0f - k)), x);
}
float glide_coef = 0.001f;
template <class F> void SetHz(F &f, float hz) { f.SetFreq(hz); }   // DaisySP wants a variable, not a constant
template <class F> float Run(F &f, float x) { return f.Process(x); }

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

const size_t ECHO_BUFFER = 65536, EARLY_BUFFER = 4800, DOUBLE_BUFFER = 2048;
const size_t AP1_DELAY = 347, AP2_DELAY = 613;         // the smear's two allpasses, 7.2 and 12.8 ms
const int TANK_LINES = 8, LINE_PAD = 37, TANK_MAX = 4217 + LINE_PAD;
const int ROOM_LEN[8] = {1447, 1777, 2113, 2521, 2843, 3347, 3767, 4217};   // samples, all prime
DSY_SDRAM_BSS DelayLine<float, ECHO_BUFFER> echo_memory;
DSY_SDRAM_BSS float tank_memory[TANK_LINES][TANK_MAX];

// ---- 1 Wet feed: the lows and highs kept out of the echoes and the room (the dry stays whole)
struct WetFeed {
  ATone hp; Tone lp;
  void Init() { hp.Init(sample_rate); SetHz(hp, FEED_LOWCUT_HZ); lp.Init(sample_rate); SetHz(lp, FEED_HICUT_HZ); }
  float Process(float x) { return Run(lp, Run(hp, x)); }
};

// ---- 2 Echoes and first reflections
struct EchoStage {
  DelayLine<float, EARLY_BUFFER> early;
  DelayLine<float, 512> ap1;
  DelayLine<float, 1024> ap2;
  Tone feedback_lp;
  float old_ms = 180.0f, next_ms = 180.0f, fade = 1.0f;
  float fb = 0.0f, diffuse = 0.0f, cross = 0.0f;
  float reflect = 0.0f, for_room = 0.0f, phase = 0.0f;
  float drift = 0.0f, last_room = 0.0f, motion_ms = 0.0f;
  void Init(float space) {
    echo_memory.Init(); early.Init(); ap1.Init(); ap2.Init();
    feedback_lp.Init(sample_rate); SetHz(feedback_lp, ECHO_TONE_HZ);
    old_ms = next_ms = space;
  }
  void SetSpace(float ms) {                             // a new spacing crossfades in; no pitch warble
    if (fade >= 1.0f && fabsf(ms - next_ms) > 2.0f) { old_ms = next_ms; next_ms = ms; fade = 0.0f; }
  }
  float ReadTap(float ratio, float drift_samples) {
    const float a = echo_memory.ReadHermite(old_ms * ratio * 48.0f + drift_samples);
    if (fade >= 1.0f) return a;
    const float b = echo_memory.ReadHermite(next_ms * ratio * 48.0f + drift_samples);
    return a + fade * (b - a);
  }
  float Process(float x, float target_fb, float target_diff, float target_cross, float target_drift, float freeze) {
    fonepole(fb, target_fb, glide_coef); fonepole(diffuse, target_diff, glide_coef);
    fonepole(cross, target_cross, glide_coef); fonepole(drift, target_drift, glide_coef);
    phase += DRIFT_RATE / sample_rate; if (phase >= 1.0f) phase -= 1.0f;
    motion_ms = drift * sinf(TWO_PI_F * phase);
    const float motion = 48.0f * motion_ms;
    float taps = 0.0f;
    for (int j = 0; j < 4; ++j) taps += ECHO_TAP_GAIN[j] * ReadTap(ECHO_TAP_RATIO[j], motion * (j & 1 ? -1.0f : 1.0f));
    float repeat = echo_memory.Read(old_ms * 48.0f);
    if (fade < 1.0f) repeat += fade * (echo_memory.Read(next_ms * 48.0f) - repeat);
    repeat = feedback_lp.Process(repeat);
    const float returned = CROSS_RETURN * cross * last_room / (1.0f + fabsf(last_room));
    echo_memory.Write(x + fb * repeat + (1.0f - freeze) * returned);
    fade = fminf(1.0f, fade + 1000.0f / (ECHO_FADE_MS * sample_rate));
    if (fade >= 1.0f) old_ms = next_ms;
    reflect = 0.0f;
    for (int j = 0; j < 8; ++j) reflect += EARLY_GAIN[j] * early.Read(EARLY_MS[j] * 48.0f);
    early.Write(x);
    const float diff = ap2.Allpass(ap1.Allpass(taps, AP1_DELAY, AP_GAIN), AP2_DELAY, AP_GAIN);
    const float delayed = taps + DIFFUSE_MIX * diffuse * (diff - taps);
    for_room = x * 0.32f + reflect + delayed * 0.72f;
    return delayed;
  }
};

// ---- 3 The chamber: eight prime-length lines mixed by H = I - 2*11'/8, which keeps energy exactly. Losses come
//      only from the damping shelf, so the ring time follows the knob. Frozen, each line keeps FREEZE_GAIN.
//      Infinite also holds, but keeps taking in your playing; each line's soft rail keeps that from running away.
struct Chamber {
  int pos[TANK_LINES] = {};
  float low[TANK_LINES] = {}, glo[TANK_LINES] = {}, ghi[TANK_LINES] = {};
  float tgt_lo[TANK_LINES] = {}, tgt_hi[TANK_LINES] = {};
  float shelf = 0.0f;
  void Init() {
    for (int j = 0; j < TANK_LINES; ++j) {
      pos[j] = 0; low[j] = 0.0f;
      for (int i = 0; i < TANK_MAX; ++i) tank_memory[j][i] = 0.0f;
      glo[j] = ghi[j] = tgt_lo[j] = tgt_hi[j] = 0.0f;
    }
    shelf = 1.0f - expf(-TWO_PI_F * DAMP_HZ / sample_rate);
  }
  void SetDecay(float rt, float ratio) {
    for (int j = 0; j < TANK_LINES; ++j) {
      const float t = -6.90775527898f * float(ROOM_LEN[j]) / sample_rate;
      tgt_lo[j] = expf(t / rt); tgt_hi[j] = expf(t / (rt * ratio));
    }
  }
  float Process(float x, float hold, float listen) {
    float v[TANK_LINES], sum = 0.0f, wet = 0.0f;
    for (int j = 0; j < TANK_LINES; ++j) {
      const float a = tank_memory[j][pos[j]];
      fonepole(glo[j], tgt_lo[j], glide_coef); fonepole(ghi[j], tgt_hi[j], glide_coef);
      fonepole(low[j], a, shelf);
      const float normal = ghi[j] * a + (glo[j] - ghi[j]) * low[j];
      v[j] = normal + hold * (FREEZE_GAIN * a - normal);
      sum += v[j];
      wet += (j & 1 ? -a : a);
    }
    const float shared = 0.25f * sum;
    const float injection = TANK_IN * x * listen;
    for (int j = 0; j < TANK_LINES; ++j) {
      const float w = v[j] - shared + (j & 2 ? -injection : injection);
      tank_memory[j][pos[j]] = TANK_RAIL * Knee(w / TANK_RAIL);
      if (++pos[j] >= ROOM_LEN[j]) pos[j] = 0;
    }
    return wet * 0.353553390593f;
  }
};

// ---- 4 The period EQ (fixed sections)
struct ReferenceEq {
  float z1[MATCH_SECTIONS] = {}, z2[MATCH_SECTIONS] = {};
  float Process(float x) {
    for (int j = 0; j < MATCH_SECTIONS; ++j) {
      const float *c = MATCH_SOS[j];
      const float y = c[0] * x + z1[j];
      z1[j] = c[1] * x - c[3] * y + z2[j]; z2[j] = c[2] * x - c[4] * y; x = y;
    }
    return x;
  }
};

// ---- 4 The soundcard's converter. Both ways through it use windowed-sinc filters: sampling reads the 48 kHz
//      signal at each 22 kHz moment with a cut at 10.8 kHz built in, and playback turns the 22 kHz samples back into
//      a smooth 48 kHz signal with a cut at 9.5 kHz.
//      (The old straight-line steps let the converter's 44 kHz mirror images fold down into the band: a 5 kHz note
//      came back with a 1.1 kHz ghost at -28 dB. A real card's images stay up where nobody hears them.)
const int SINC_TAPS = 16, SINC_PHASES = 64;
// Windowed-sinc filters at 65 fractional positions each (kept in a struct so the Arduino IDE's prototypes can't
// trip over the table sizes).
struct SincTable {
  float c[SINC_PHASES + 1][SINC_TAPS];
  void Build(float cutoff) {                           // cutoff: a share of the source rate's Nyquist
    for (int p = 0; p <= SINC_PHASES; p++) {
      const float frac = (float)p / (float)SINC_PHASES;
      float sum = 0.0f;
      for (int k = 0; k < SINC_TAPS; k++) {
        const float tt = (float)(k - SINC_TAPS / 2 + 1) - frac;        // distance from this tap, in samples
        const float s = fabsf(tt) < 1e-6f ? cutoff : sinf(PI_F * cutoff * tt) / (PI_F * tt);
        const float u = PI_F * tt / ((float)SINC_TAPS * 0.5f);
        const float w = fabsf(tt) >= (float)SINC_TAPS * 0.5f ? 0.0f : 0.42f + 0.5f * cosf(u) + 0.08f * cosf(2.0f * u);   // Blackman
        c[p][k] = s * w; sum += s * w;
      }
      for (int k = 0; k < SINC_TAPS; k++) c[p][k] /= sum;  // unity gain at every position
    }
  }
  float Read(const float *hist, float frac) const {    // hist: newest first
    const float pos = frac * (float)SINC_PHASES;
    const int p = (int)pos; const float pf = pos - (float)p;
    float y = 0.0f;
    for (int k = 0; k < SINC_TAPS; k++) y += hist[SINC_TAPS - 1 - k] * (c[p][k] + pf * (c[p + 1][k] - c[p][k]));
    return y;
  }
};
SincTable sinc_out, sinc_in;                         // playback 22 -> 48 kHz, sampling 48 -> 22 kHz

// ---- 4 The double and the soundcard. Both run all the time; the switches crossfade them.
struct WetColour {
  DelayLine<float, DOUBLE_BUFFER> doubling;
  ReferenceEq reference_eq;
  Tone pre, post, post2;
  ATone hp, vintage_hp;
  Biquad2 alias1, alias2;                              // before sampling: nothing above the card's limit
  float hist[SINC_TAPS] = {};                          // the last few 22 kHz samples
  float amp_drive = VINTAGE_AMP_DRIVE;
  float sample_phase = 0.0f, in_hist[SINC_TAPS] = {};
  float vintage = 0.0f, dual = 0.0f;
  void Init() {
    doubling.Init(); pre.Init(sample_rate); post.Init(sample_rate); post2.Init(sample_rate);
    hp.Init(sample_rate); vintage_hp.Init(sample_rate);
    SetHz(pre, VINTAGE_LP); SetHz(post, VINTAGE_LP); SetHz(post2, VINTAGE_LP);
    SetHz(hp, FEED_LOWCUT_HZ); SetHz(vintage_hp, VINTAGE_HP);
    alias1.Pass(false, VINTAGE_ALIAS_HZ); alias2.Pass(false, VINTAGE_ALIAS_HZ);
    sinc_out.Build(0.86f); sinc_in.Build(0.45f);
  }
  float Process(float x, float vintage_target, float dual_target, float motion, float amp_target) {
    fonepole(vintage, vintage_target, glide_coef); fonepole(dual, dual_target, glide_coef);
    fonepole(amp_drive, amp_target, glide_coef);
    const float d = doubling.ReadHermite((DOUBLE_MS + motion) * 48.0f);
    doubling.Write(x); x += DOUBLE_LEVEL * dual * (d - x);
    const float filtered = alias2.Process(alias1.Process(Run(pre, reference_eq.Process(x))));
    for (int k = SINC_TAPS - 1; k > 0; k--) in_hist[k] = in_hist[k - 1];
    in_hist[0] = filtered;
    sample_phase += VINTAGE_SR / sample_rate;
    if (sample_phase >= 1.0f) {                           // a new 22 kHz sample
      sample_phase -= 1.0f;
      const float fraction = sample_phase * (sample_rate / VINTAGE_SR);       // how far back from now, 0..1
      const float a = sinc_in.Read(in_hist, 1.0f - fraction) * VINTAGE_GAIN;
      const float pcm = Knee(a);                         // 16 bits: a digital mixer is straight until near full scale
      for (int k = SINC_TAPS - 1; k > 0; k--) hist[k] = hist[k - 1];
      hist[0] = roundf(32767.0f * pcm) / 32767.0f;
    }
    float colored = sinc_out.Read(hist, sample_phase);   // play it back at 48 kHz
    colored = Run(post2, Run(post, colored));
    colored = Run(vintage_hp, colored);                   // the amp: AC coupled, rounds off harder as Level goes up
    colored = colored / (1.0f + VINTAGE_AMP_KNEE * fabsf(colored * amp_drive));
    x += vintage * (colored - x);
    return Run(hp, x);
  }
};

// 6 Output limiter: lookahead gain riding, then a last-resort clamp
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

// The footswitches. A tap flips the state when you let go, a hold flips it only while held. Pressing both together
// is a third switch (Infinite), so a tap only counts once you let go.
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
struct FootLatch {
  TapHold sw; bool latched = false, tap = false, muted = false;
  bool Update(bool raw) {
    const bool was = sw.stable;
    sw.Update(raw); tap = false;
    if (was && !sw.stable) { if (!muted && sw.tapped) { latched = !latched; tap = true; } muted = false; }
    if (muted) return latched;
    return (sw.stable && sw.holding) ? !latched : latched;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
FootLatch bypass_fs, freeze_fs;
WetFeed wet_feed;
EchoStage echoes;
Chamber chamber;
WetColour wet_colour;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float SpaceTarget(float k) { return ECHO_MIN_MS + (ECHO_MAX_MS - ECHO_MIN_MS) * k; }
float DecayTarget(float k) { return RT60_MIN * powf(RT60_MAX / RT60_MIN, k); }
float DampingTarget(float k) { return DAMP_MAX + (DAMP_MIN - DAMP_MAX) * k; }
bool frozen = false, infinite = false, combo = false;
float hold_s = 0.0f, listen_s = 1.0f, freeze_coef = 0.001f, mix_s = 0.35f, level_s = 1.0f, wet_makeup = 1.0f;

void UpdateFootswitches() {
  const bool a = terrarium.FootswitchPressed(FOOTSWITCH_1), b = terrarium.FootswitchPressed(FOOTSWITCH_2);
  if (a && b && !combo) {                               // both: Infinite on or off
    combo = true; infinite = !infinite; freeze_fs.latched = false;
    bypass_fs.muted = freeze_fs.muted = true;
  }
  if (!a && !b) combo = false;
  terrarium.SetEffectOn(!bypass_fs.Update(a));          // bypass_fs.latched = true means bypassed
  const bool f = freeze_fs.Update(b);
  if (freeze_fs.tap && infinite) { infinite = false; freeze_fs.latched = false; }   // a tap lets go of Infinite
  frozen = f && !infinite;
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
  UpdateFootswitches();
  gate.Update();
  const float mix = KnobScaled(K_MIX);
  echoes.SetSpace(SpaceTarget(KnobScaled(K_SPACING)));
  const float fb = ECHO_FB_MAX * KnobScaled(K_FEEDBACK);
  chamber.SetDecay(DecayTarget(KnobScaled(K_ROOM)), DampingTarget(KnobScaled(K_DAMPING)));
  const float level_k = KnobScaled(K_LEVEL), level = LevelTarget(level_k);
  const float amp = VINTAGE_AMP_DRIVE + VINTAGE_AMP_EXTRA * fmaxf(0.0f, 2.0f * level_k - 1.0f);
  const float vintage = terrarium.Switch(SW_SOUNDCARD) ? 1.0f : 0.0f;
  const float diffusion = terrarium.Switch(SW_DIFFUSE) ? 1.0f : 0.0f;
  const float cross = terrarium.Switch(SW_RETURN) ? 1.0f : 0.0f;
  const float dual = terrarium.Switch(SW_DOUBLE) ? 1.0f : 0.0f;
  const float drift = DRIFT_MS + dual * (DRIFT_DUAL_MS - DRIFT_MS);
  const float hold_t = (frozen || infinite) ? 1.0f : 0.0f, listen_t = frozen ? 0.0f : (infinite ? INFINITE_INPUT : 1.0f);

  for (size_t i = 0; i < size; ++i) {
    const float x = gate.Process(in_cond.Process(in[0][i]));                    // 0
    fonepole(hold_s, hold_t, freeze_coef); fonepole(listen_s, listen_t, freeze_coef);
    const float feed = wet_feed.Process(x);                                     // 1
    const float echo = echoes.Process(feed, fb, diffusion, cross, drift, hold_s);   // 2
    const float room = chamber.Process(echoes.for_room, hold_s, listen_s);      // 3
    echoes.last_room = room;
    const float wet = wet_colour.Process(ECHO_LEVEL * echo + ROOM_LEVEL * room + echoes.reflect,
                                         vintage, dual, echoes.motion_ms, amp);  // 4
    fonepole(mix_s, mix, glide_coef); fonepole(level_s, level, glide_coef);
    const float dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix_s);           // 5
    const float safe = limiter.Process(level_s * out_cond.Process(dry_g * x + mix_s * wet_makeup * wet));   // 6
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
  }
  terrarium.SetLed(LED_2, frozen || infinite || echoes.phase < 0.08f);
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
  terrarium.UseFootswitch1ForBypass(false);          // FootLatch runs it: tap, hold, or both for Infinite
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  glide_coef = CoefFromMs(45.0f, sample_rate);
  freeze_coef = CoefFromMs(FREEZE_MS, sample_rate);
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  bypass_fs.latched = false; freeze_fs.latched = false;
  terrarium.Process();
  wet_feed.Init(); echoes.Init(SpaceTarget(KnobScaled(K_SPACING)));
  chamber.Init(); wet_colour.Init();
  chamber.SetDecay(DecayTarget(KnobScaled(K_ROOM)), DampingTarget(KnobScaled(K_DAMPING)));
  mix_s = KnobScaled(K_MIX); level_s = LevelTarget(KnobScaled(K_LEVEL));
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
