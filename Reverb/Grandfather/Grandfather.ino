// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// GRANDFATHER - an early-digital reverb and delay
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz in and out, mono, copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// A late-70s / early-80s rack in a pedal: the whole signal goes in through an analog front end,
// is sampled at 24 kHz with 12 bits, run through a comb-and-allpass reverb and a dark single-repeat delay, and comes
// back out through the matching expander and output stage. Five rooms, from a small room to a cosmic wash.
//
// CONTROLS
//   KNOB_1 (A1) Decay      how long the reverb rings, within the room you're in
//   KNOB_2 (A2) Delay      the delay's time, 20-400 ms. Turning it glides the repeat in pitch, like tape
//   KNOB_3 (A3) Tone       dark (CCW) to bright (CW), on the reverb and the repeat
//   KNOB_4 (A4) Diffusion  CCW = you hear the separate echoes, CW = a smooth wash
//   KNOB_5 (A5) Level      output volume: CCW silent, noon unity, CW +12 dB
//   KNOB_6 (A6) Mix        the dry stays full up to noon, then gives way to the reverb
//   SWITCH_1 (D10) Presence  off = a dark, quiet repeat. On = brighter and louder, so the delay speaks
//   SWITCH_2 (D9)  Routing   off = the reverb feeds the delay. On = they each get the input
//   SWITCH_3 (D8)  Room      flip it either way to step to the next room: Room, Plate, Hall, Cathedral, Cosmos
//   SWITCH_4 (D7)  Delay     the delay on or off
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Freeze: tap = on/off, hold = only while held. The reverb stops taking in new sound and rings on
//   LED_1          on = effect on
//   LED_2          blinks the room number after a change (1-5). On = frozen, fast blink = held frozen.
//                  A flicker = you're hitting the converter hard, like an old rack's peak light
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Input stage] > [2 Pre-emphasis] > [3 (compressor, if on)] > [4 Anti-alias filter]
//      > [5 12-bit gain-ranged converter, 24 kHz] > [6 Reverb, delay, mix] > [7 12-bit gain-ranged converter]
//      > [8 Reconstruction filter] > [9 (expander, if on)] > [10 De-emphasis] > [11 Output stage]
//      > [12 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The era. Converters of the time had few bits. The highs were lifted before sampling and lowered after, which
//   pushes the hiss down, and the converter switched its gain up in 6 dB steps on quiet passages and back down
//   after, so the 12 bits stretch further. You hear the hiss step with your playing and a faint grain on decays.
//   Steep filters around the converters take everything above about 10 kHz: that's the dull, smooth top of the
//   period. They're built like the analog ones: their parts are a little off, so every unit's top end is its own,
//   and their op-amps run out of room inside on hot, bright notes and crunch. Analog op-amp stages either side add
//   a little weight and round off hot peaks.
//   The reverb. A burst of early reflections, then a bank of 4 to 12 feedback combs (more for bigger rooms),
//   smoothed by four allpass filters. The delay is one dark repeat, after the reverb or alongside it.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The ERA section sets how much of
//   the period sound you get: bits, compander, emphasis, filters, input and output stages.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 51,000 instructions per 1 ms block in Room, a little more in the bigger rooms
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry about 2 ms (the converter filters and the output limiter).
//   Memory: the reverb and delay lines live in the Seed's SDRAM, stored as 16-bit words like the old units.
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

// --- ERA: the period front and back end ---------------------------------------------------------
const float INPUT_STAGE_DRIVE = 1.3f;     // x, how hard the input op-amp is pushed. 1 = barely. Safe 1..4
const float INPUT_STAGE_ASYM  = 0.08f;    // a little lopsidedness, for the even harmonics of the time. Safe 0..0.3
const float EMPHASIS_DB       = 6.0f;     // dB the highs are lifted before the converter, and lowered after. Safe 0..12
const float EMPHASIS_HZ       = 2500.0f;  // Hz, where the lift starts. Safe 1000..5000
const int   GAIN_RANGE_STEPS  = 3;        // the converter's gain-ranging: up to this many 6 dB steps of extra gain on quiet
                                          // passages, taken back off after (the Lexicon / AMS way). 0 = plain 12 bits. Safe 0..4
const float GAIN_RANGE_RELEASE_MS = 150.0f; // ms before it steps the gain back up as you get quieter. Safe 30..500
const bool  COMPANDER_ON      = false;    // instead: the 2:1 compress / 1:2 expand of the early pedal delays. It breathes
                                          // and smears transients, but it also halves how long tails seem to ring
const float COMPANDER_REF     = 0.1f;     // the level the compander pivots on (0.1 = -20 dBFS). Safe 0.03..0.3
const float COMPANDER_RMS_MS  = 30.0f;    // ms, how fast it follows. Shorter = more smear. Safe 10..60
const float FILTER_OVERLOAD_DB = -10.0f;  // dBFS near 10 kHz where the converter filters' op-amps hit their rails inside.
                                          // At -10, clean and normal playing are untouched and a hot, bright signal
                                          // (a treble booster, a hard pick) crunches a little. Lower = sooner. 20 = never.
                                          // Safe -18..20
const int   FILTER_UNIT       = 224;      // which "unit": picks the filters' part tolerances. Any number 1..9999
const float FILTER_TOLERANCE_PCT = 2.0f;  // % the filter sections are off (5% caps, 1% resistors). 0 = perfect. Safe 0..4
const int   CONVERTER_BITS    = 12;       // bits. 8 = gritty, 16 = clean. Safe 8..16
const float OUTPUT_STAGE_WARM_DB = 1.5f;  // dB of low-end bump from the output stage, around 90 Hz. Safe 0..4
const float OUTPUT_STAGE_DRIVE = 1.3f;    // x, the output op-amp. 1 = barely. Safe 1..3
const float CLIP_LED_LEVEL    = 0.85f;    // converter level that flickers LED_2. Safe 0.5..1

// --- 6 Reverb (KNOB_1, KNOB_3, KNOB_4, SWITCH_3, FOOTSWITCH_2) --------------------------------------
const float TONE_MIN_HZ       = 2500.0f;  // Hz, the reverb's top end at KNOB_3 CCW. Safe 1500..5000
const float TONE_MAX_HZ       = 7000.0f;  // Hz, at KNOB_3 CW (the converter stops above ~10 kHz anyway). Safe 5000..10000
const float DIFFUSE_MIN       = 0.45f;    // allpass amount at KNOB_4 CCW. Safe 0.2..0.6
const float DIFFUSE_MAX       = 0.72f;    // at KNOB_4 CW. Above 0.75 rings. Safe 0.6..0.75
const float FREEZE_FADE_MS    = 30.0f;    // ms, how fast Freeze closes the input and lets go. Safe 5..200
const float ROOM_FADE_MS      = 25.0f;    // ms, the reverb fades out for a room change. Safe 5..100
const float ROOM_RISE_MS      = 300.0f;   // ms, the new room fades in. Under 250 its echoes start with a click. Safe 250..1000
// Room-by-room settings are in ROOMS below the tweak zone: decay range, combs, early reflections, level.

// --- Delay (KNOB_2, SWITCH_1, SWITCH_2, SWITCH_4) ----------------------------------------------
const float DELAY_MIN_MS      = 20.0f;    // ms, KNOB_2 CCW. Safe 5..100
const float DELAY_MAX_MS      = 400.0f;   // ms, KNOB_2 CW (the line holds 400 ms). Safe 100..400
const float DELAY_GLIDE_MS    = 100.0f;   // ms, how long the repeat takes to glide to a new time. Safe 20..500
const float DELAY_LEVEL_DARK  = 0.62f;    // the repeat's level with SWITCH_1 off. Safe 0..1
const float DELAY_LEVEL_PRESENT = 0.88f;  // with SWITCH_1 on. Safe 0..1.2
const float SWITCH_FADE_MS    = 20.0f;    // ms, switches fade instead of jumping. Safe 5..100

// --- Mix (KNOB_6) ---------------------------------------------------------------------------------
const float MIX_DRY_HOLD      = 0.50f;    // KNOB_6 position where the dry starts to fade. Safe 0.3..1

// --- 12 Output (KNOB_5) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 0.8f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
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
const int K_DECAY = KNOB_1, K_DELAY = KNOB_2, K_TONE = KNOB_3, K_DIFFUSE = KNOB_4, K_LEVEL = KNOB_5, K_MIX = KNOB_6;
const int SW_PRESENCE = SWITCH_1, SW_ROUTING = SWITCH_2, SW_ROOM = SWITCH_3, SW_DELAY = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f, int_rate = 24000.0f;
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

// =============================================================================
// ROOMS (from the original voicing). Times in ms, decay in seconds.
// =============================================================================
struct Room {
  const char *name; int combs; int early_taps; float predelay_ms, decay_min_s, decay_max_s, damp, tone_offset_hz, level;
  float early_ms[8], early_gain[8], comb_ms[12], allpass_ms[4];
};
const Room ROOMS[5] = {
  {"Room", 4, 6, 17.0f, 0.45f, 2.3f, 0.28f, 500.0f, 1.0f,
   {3, 6, 9, 14, 19, 24, 0, 0}, {0.50f, 0.42f, 0.35f, 0.28f, 0.22f, 0.18f, 0, 0},
   {29.7f, 37.1f, 41.1f, 43.7f}, {3.5f, 4.7f, 6.1f, 8.3f}},
  {"Plate", 8, 5, 0.0f, 0.60f, 3.2f, 0.24f, 700.0f, 1.0f,
   {2, 4, 7, 11, 17, 0, 0, 0}, {0.32f, 0.28f, 0.24f, 0.20f, 0.17f, 0, 0, 0},
   {25.3f, 26.9f, 28.7f, 30.1f, 31.7f, 33.3f, 35.3f, 36.7f}, {3.1f, 4.1f, 5.7f, 7.9f}},
  {"Hall", 10, 7, 25.0f, 1.10f, 5.2f, 0.30f, 0.0f, 1.0f,
   {8, 14, 20, 29, 38, 46, 53, 0}, {0.36f, 0.31f, 0.26f, 0.22f, 0.19f, 0.16f, 0.13f, 0},
   {31.1f, 34.7f, 38.9f, 43.1f, 47.9f, 53.3f, 58.7f, 64.1f, 69.7f, 75.1f}, {4.1f, 5.9f, 8.3f, 11.7f}},
  {"Cathedral", 10, 8, 37.0f, 2.20f, 8.8f, 0.36f, -400.0f, 1.0f,
   {12, 18, 27, 39, 52, 64, 72, 79}, {0.34f, 0.30f, 0.26f, 0.23f, 0.20f, 0.17f, 0.14f, 0.12f},
   {41.3f, 47.1f, 53.9f, 61.7f, 70.1f, 79.3f, 89.7f, 101.1f, 114.7f, 129.1f}, {5.1f, 7.3f, 10.9f, 15.1f}},
  {"Cosmos", 12, 6, 65.0f, 3.80f, 13.0f, 0.44f, -700.0f, 1.0f,
   {15, 26, 41, 57, 74, 92, 0, 0}, {0.30f, 0.25f, 0.21f, 0.18f, 0.15f, 0.12f, 0, 0},
   {53.3f, 61.1f, 70.1f, 80.3f, 91.9f, 104.9f, 119.3f, 135.1f, 152.9f, 172.7f, 194.9f, 219.7f}, {6.3f, 9.1f, 13.1f, 18.7f}},
};
const int NUM_ROOMS = 5;

// Filters for the period front and back end: a general biquad (low-pass with any Q, and shelves)
struct EraBiquad {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Set(float nb0, float nb1, float nb2, float na0, float na1, float na2) {
    b0 = nb0 / na0; b1 = nb1 / na0; b2 = nb2 / na0; a1 = na1 / na0; a2 = na2 / na0;
  }
  void LowPass(float hz, float q, float rate) {
    const float w = TWO_PI_F * hz / rate, c = cosf(w), al = sinf(w) / (2.0f * q);
    Set((1.0f - c) * 0.5f, 1.0f - c, (1.0f - c) * 0.5f, 1.0f + al, -2.0f * c, 1.0f - al);
  }
  void Shelf(bool high, float hz, float db, float rate) {          // RBJ shelf, slope 1
    const float A = powf(10.0f, db / 40.0f), w = TWO_PI_F * hz / rate, c = cosf(w), s = sinf(w);
    const float al = s * 0.5f * sqrtf(2.0f), sa = 2.0f * sqrtf(A) * al, sg = high ? 1.0f : -1.0f;
    Set(A * ((A + 1.0f) + sg * (A - 1.0f) * c + sa), -2.0f * sg * A * ((A - 1.0f) + sg * (A + 1.0f) * c),
        A * ((A + 1.0f) + sg * (A - 1.0f) * c - sa), (A + 1.0f) - sg * (A - 1.0f) * c + sa,
        2.0f * sg * ((A - 1.0f) - sg * (A + 1.0f) * c), (A + 1.0f) - sg * (A - 1.0f) * c - sa);
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 4 / 8 The converter filters: 8th-order elliptic at 10 kHz, steep like the brick-wall filters of the time
//        (0.5 dB ripple below 10 kHz, 70+ dB down from 12 kHz up). Designed for 48 kHz, which the Seed runs at.
//        The old one-pole filters let everything above 12 kHz fold back down as junk louder than the note.
//        Built like the analog originals in two ways:
//        Tolerances: each section's frequency, Q and notch are off by up to FILTER_TOLERANCE_PCT, the same every
//          time for a given FILTER_UNIT, and the input and output filters are off differently.
//        Overload: inside the sharpest section the op-amps swing far harder than the output does, so they reach
//          their rails first, on hot notes near the cutoff. Its two internal nodes are soft-limited at rails set
//          so that happens at FILTER_OVERLOAD_DB.
float Knee(float x);
struct ConverterFilter {
  EraBiquad s[4];
  float rail1 = 1e9f, rail2 = 1e9f;
  float Tol(uint32_t &seed) {                         // -1..1, a fixed sequence per unit
    seed = 1664525u * seed + 1013904223u; return (float)(seed >> 8) * (1.0f / 8388608.0f) - 1.0f;
  }
  void Init(uint32_t unit_seed) {
    static const float c[4][5] = {          // b0 b1 b2 a1 a2
      {8.0939099720e-03f, 1.3936080565e-02f, 8.0939099720e-03f, -1.1977991188e+00f, 4.3329393606e-01f},
      {1.0f, 6.3912528062e-01f, 1.0f, -8.8087933002e-01f, 6.4861707491e-01f},
      {1.0f, 6.1895646920e-02f, 1.0f, -6.1285736836e-01f, 8.4148923950e-01f},
      {1.0f, -1.3599463235e-01f, 1.0f, -4.9942487131e-01f, 9.5645666486e-01f},
    };
    const float tol = fclamp(FILTER_TOLERANCE_PCT, 0.0f, 10.0f) * 0.01f;
    uint32_t seed = unit_seed;
    for (int i = 0; i < 4; i++) {
      const float b0 = c[i][0], b1 = c[i][1], b2 = c[i][2], a1 = c[i][3], a2 = c[i][4];
      const float df = Tol(seed) * tol, dq = Tol(seed) * tol, dz = Tol(seed) * tol;
      // poles: move the frequency and Q; zeros (the notches): move the frequency
      const float r = sqrtf(a2), th = acosf(fclamp(-a1 / (2.0f * r), -1.0f, 1.0f));
      const float th2 = fminf(th * (1.0f + df), 0.98f * PI_F), r2 = fminf(1.0f - (1.0f - r) * (1.0f + df) / (1.0f + dq), 0.995f);
      const float pa1 = -2.0f * r2 * cosf(th2), pa2 = r2 * r2;
      const float ph = acosf(fclamp(-b1 / (2.0f * b0), -1.0f, 1.0f)), ph2 = fminf(ph * (1.0f + dz), PI_F);
      const float zb1 = -2.0f * cosf(ph2);
      const float k = ((b0 + b1 + b2) / (1.0f + a1 + a2)) / ((2.0f + zb1) / (1.0f + pa1 + pa2));   // same level at low end
      s[i].Set(k, k * zb1, k, 1.0f, pa1, pa2);
    }
    // find how hard the sharp section's insides swing for a full-scale sine near the cutoff, then set its rails
    float p1 = 1e-6f, p2 = 1e-6f;
    for (int f = 0; f < 24; f++) {
      const float hz = 4000.0f + 7000.0f * (float)f / 23.0f, w = TWO_PI_F * hz / 48000.0f;
      EraBiquad t[4] = {s[0], s[1], s[2], s[3]};
      for (int n = 0; n < 2400; n++) {
        const float y = t[3].Process(t[2].Process(t[1].Process(t[0].Process(sinf(w * (float)n)))));
        (void)y;
        if (n > 1200) { p1 = fmaxf(p1, fabsf(t[3].z1)); p2 = fmaxf(p2, fabsf(t[3].z2)); }
      }
    }
    const float at = DbToGain(FILTER_OVERLOAD_DB);
    rail1 = p1 * at / 0.85f; rail2 = p2 * at / 0.85f;   // the soft limit starts bending at 0.7 of the rail
    for (int i = 0; i < 4; i++) s[i].z1 = s[i].z2 = 0.0f;
  }
  float Process(float x) {
    x = s[2].Process(s[1].Process(s[0].Process(x)));
    EraBiquad &q = s[3];                                 // the sharp section, with op-amp rails inside
    const float y = q.b0 * x + q.z1;
    q.z1 = rail1 * Knee((q.b1 * x - q.a1 * y + q.z2) / rail1);
    q.z2 = rail2 * Knee((q.b2 * x - q.a2 * y) / rail2);
    return y;
  }
};

// 1 / 11 Op-amp stages: clean until near the rails, then they round off, a touch lopsided
float Knee(float x) {
  const float a = fabsf(x), k = 0.7f;
  if (a <= k) return x;
  const float o = a - k;
  return copysignf(k + o / (1.0f + o / (1.0f - k)), x);
}
struct AnalogStage {
  float drive = 1.0f, asym = 0.0f;
  void Init(float d, float a) { drive = d; asym = a; }
  float Process(float x) { return (Knee(x * drive + asym) - Knee(asym)) / drive; }
};

// 3 / 9 The compander: 2:1 compressor before the converter, 1:2 expander after. Both follow an RMS level.
struct Compander {
  float e1 = 0.0f, e2 = 0.0f, a = 0.001f;          // two smoothing stages: a single one rippled with every cycle
  void Init(float rate) { a = CoefFromMs(COMPANDER_RMS_MS * 0.5f, rate); }
  float Level(float x) { e1 += a * (x * x - e1); e2 += a * (e1 - e2); return sqrtf(e2) + 1e-6f; }
  float Compress(float x) { return x * fclamp(sqrtf(COMPANDER_REF / Level(x)), 0.1f, 10.0f); }   // -20..+20 dB
  float Expand(float x)   { return x * fclamp(Level(x) / COMPANDER_REF, 0.01f, 10.0f); }
};

// 5 / 7 The 12-bit converter, with the faint noise (dither) real ones had, and gain-ranging: quiet passages get
//       up to GAIN_RANGE_STEPS x 6 dB more gain before the converter, taken off after, so only the hiss steps
uint32_t rng = 0x12345678u;
float Rand() { rng = 1664525u * rng + 1013904223u; return (float)(rng >> 8) * (1.0f / 8388608.0f) - 1.0f; }
float Quantize(float x, float step) {
  x = fclamp(x + (Rand() - Rand()) * 0.5f * step, -1.0f, 1.0f);
  return roundf(x / step) * step;
}
struct Converter {
  float env = 0.0f, rel = 0.001f, gain = 1.0f;
  void Init(float rate) { rel = CoefFromMs(GAIN_RANGE_RELEASE_MS, rate); }
  float Process(float x, float step) {
    const float a = fabsf(x);
    env = a > env ? a : env + rel * (a - env);                   // instant up, slow down
    float g = 1.0f;
    for (int k = 0; k < GAIN_RANGE_STEPS && env * g * 2.0f < 0.7f; k++) g *= 2.0f;
    gain = g;
    return Quantize(x * g, step) / g;
  }
};

// ---- 6 The reverb, at 24 kHz, with 16-bit memory
inline int16_t ToS16(float x) { return (int16_t)lrintf(fclamp(x, -1.0f, 1.0f) * 32767.0f); }
inline float FromS16(int16_t x) { return (float)x * (1.0f / 32767.0f); }
const int PREDELAY_LEN = 2400, EARLY_LEN = 2304, COMB_LEN = 5400, AP_LEN = 640, DELAY_LEN = 9600;
DSY_SDRAM_BSS int16_t predelay_buf[PREDELAY_LEN];
DSY_SDRAM_BSS int16_t early_buf[EARLY_LEN];
DSY_SDRAM_BSS int16_t comb_buf[12][COMB_LEN];
DSY_SDRAM_BSS int16_t ap_buf[4][AP_LEN];
DSY_SDRAM_BSS int16_t delay_buf[DELAY_LEN];
const float TANK_HEADROOM = 0.5f;          // the tank runs 6 dB down so its 16-bit memory doesn't clip

struct Line16 {                              // a circular 16-bit delay line
  int16_t *buf; int len; int w = 0;
  float Read(int d) const { int r = w - d; if (r < 0) r += len; return FromS16(buf[r]); }
  float ReadF(float d) const {
    float r = (float)w - d; if (r < 0.0f) r += (float)len;
    const int i0 = (int)r, i1 = i0 + 1 >= len ? 0 : i0 + 1; const float f = r - (float)i0;
    return FromS16(buf[i0]) + f * (FromS16(buf[i1]) - FromS16(buf[i0]));
  }
  void Write(float x) { buf[w] = ToS16(x); if (++w >= len) w = 0; }
};

struct Reverb {
  Line16 pre{predelay_buf, PREDELAY_LEN}, early{early_buf, EARLY_LEN}, comb[12], ap[4];
  int combs = 4, taps = 6, pre_d = 0, early_d[8], comb_d[12], ap_d[4];
  float early_g[8], comb_fb[12], comb_lp[12], level = 1.0f, norm = 0.5f;
  float damp = 0.3f, ap_g = 0.6f, early_amt = 0.2f, tone_a = 0.5f, tone_lp = 0.0f, hp_x = 0.0f, hp_y = 0.0f, hp_r = 0.99f;
  void Init() {
    for (int i = 0; i < 12; i++) { comb[i].buf = comb_buf[i]; comb[i].len = COMB_LEN; comb_lp[i] = 0.0f; comb_fb[i] = 0.7f; }
    for (int i = 0; i < 4; i++) { ap[i].buf = ap_buf[i]; ap[i].len = AP_LEN; }
    hp_r = expf(-TWO_PI_F * 80.0f / int_rate);
  }
  void Configure(const Room &r) {
    const float ms = 0.001f * int_rate;
    combs = r.combs; taps = r.early_taps; level = r.level; norm = 1.0f / sqrtf((float)combs);
    pre_d = (int)fclamp(r.predelay_ms * ms, 1.0f, (float)(PREDELAY_LEN - 1));
    for (int i = 0; i < 8; i++) { early_d[i] = (int)fclamp(r.early_ms[i] * ms, 1.0f, (float)(EARLY_LEN - 1)); early_g[i] = r.early_gain[i]; }
    for (int i = 0; i < 12; i++) comb_d[i] = (int)fclamp(r.comb_ms[i] * ms, 4.0f, (float)(COMB_LEN - 1));
    for (int i = 0; i < 4; i++) ap_d[i] = (int)fclamp(r.allpass_ms[i] * ms, 3.0f, (float)(AP_LEN - 1));
  }
  // decay_s: target ring time after the expander; the expander doubles how fast a tail falls, so the tank rings 2x
  void Update(const Room &r, float decay_k, float tone_k, float diffuse_k, float freeze) {
    const float decay_s = Lerp(r.decay_min_s, r.decay_max_s, decay_k) * (COMPANDER_ON ? 2.0f : 1.0f);
    damp = Lerp(fclamp(r.damp + (1.0f - tone_k) * 0.52f, 0.08f, 0.92f), 0.0f, freeze);   // frozen: no darkening
    ap_g = Lerp(DIFFUSE_MIN, DIFFUSE_MAX, diffuse_k);
    early_amt = Lerp(0.14f, 0.36f, diffuse_k);
    tone_a = CoefFromHz(fclamp(Lerp(TONE_MIN_HZ, TONE_MAX_HZ, tone_k) + r.tone_offset_hz, 1500.0f, 10000.0f), int_rate);
    for (int i = 0; i < combs; i++) {
      const float fb = fclamp(powf(10.0f, -3.0f * (float)comb_d[i] / (decay_s * int_rate)), 0.2f, 0.9885f);
      comb_fb[i] = Lerp(fb, 0.9995f, freeze);
    }
  }
  float Process(float x) {
    const float p = pre.Read(pre_d); pre.Write(x * TANK_HEADROOM);
    float er = 0.0f;
    for (int i = 0; i < taps; i++) er += early.Read(early_d[i]) * early_g[i];
    early.Write(p);
    const float feed = p + er * early_amt;
    float late = 0.0f;
    for (int i = 0; i < combs; i++) {
      const float y = comb[i].Read(comb_d[i]);
      comb_lp[i] = y * (1.0f - damp) + comb_lp[i] * damp;
      comb[i].Write(feed + comb_lp[i] * comb_fb[i]);
      late += y;
    }
    late *= norm;
    for (int i = 0; i < 4; i++) {          // a true allpass: the old one passed -x instead of -g*x and coloured it
      const float d = ap[i].Read(ap_d[i]), y = d - ap_g * late;
      ap[i].Write(late + ap_g * y);
      late = y;
    }
    float wet = (er * 0.55f + late * 0.95f) / TANK_HEADROOM;
    tone_lp += tone_a * (wet - tone_lp);
    const float hp = hp_r * (hp_y + tone_lp - hp_x); hp_x = tone_lp; hp_y = hp;
    return hp * level;
  }
  // a room change clears the old room a slice at a time while it's faded out (the old version wiped it all at
  // once inside the audio interrupt, a gap in the sound)
  int clear_pos = -1;
  bool ClearStep(int n) {
    static int16_t *const bufs[] = {predelay_buf, early_buf, &comb_buf[0][0], &ap_buf[0][0], delay_buf};
    static const int lens[] = {PREDELAY_LEN, EARLY_LEN, 12 * COMB_LEN, 4 * AP_LEN, DELAY_LEN};
    static int which = 0;
    if (clear_pos < 0) { clear_pos = 0; which = 0; }
    while (n > 0 && which < 5) {
      const int k = fminf(n, lens[which] - clear_pos);
      memset(bufs[which] + clear_pos, 0, (size_t)k * sizeof(int16_t));
      clear_pos += k; n -= k;
      if (clear_pos >= lens[which]) { which++; clear_pos = 0; }
    }
    if (which >= 5) { clear_pos = -1; for (int i = 0; i < 12; i++) comb_lp[i] = 0.0f; return true; }
    return false;
  }
};

// The delay: one dark repeat, at 24 kHz
struct Delay {
  Line16 line{delay_buf, DELAY_LEN};
  float time_s = 480.0f, glide = 0.001f, lp = 0.0f, lp_a = 0.5f, hp_x = 0.0f, hp_y = 0.0f, hp_r = 0.99f;
  void Init() { glide = CoefFromMs(DELAY_GLIDE_MS, int_rate); hp_r = expf(-TWO_PI_F * 80.0f / int_rate); }
  float Process(float x, float target_s) {
    time_s += glide * (target_s - time_s);
    const float y = line.ReadF(time_s);
    line.Write(x);
    const float hp = hp_r * (hp_y + y - hp_x); hp_x = y; hp_y = hp;
    lp += lp_a * (hp - lp);
    return lp;
  }
};

// 12 Output limiter: lookahead gain riding, then a last-resort clamp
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
LatchSwitch bypass_fs, freeze_fs;
AnalogStage in_stage, out_stage;
EraBiquad pre_emph, de_emph, warmth;
Compander encoder, decoder;
Converter adc, dac;
ConverterFilter aa, recon;
Reverb reverb;
Delay delay_;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float k_decay = 0.4f, k_delay = 0.5f, k_tone = 0.55f, k_diffuse = 0.55f, k_level = 0.5f, k_mix = 0.35f, knob_a = 0.05f;
float room_rise = 0.0001f;
float level_s = 1.0f, freeze_s = 0.0f, freeze_a = 0.001f, room_fade = 1.0f, room_step = 0.001f, sw_a = 0.002f;
float delay_on_s = 0.0f, parallel_s = 0.0f, presence_s = 0.0f, quant_step = 1.0f / 2048.0f;
bool frozen = false, last_room_sw = false, phase = false;
int room = 0, room_next = 0, update_count = 0;
float held = 0.0f;                       // the converter's output, held between its 24 kHz samples
volatile int room_blink = 0;             // rooms to blink out on LED_2
volatile bool clip_flag = false;

void ReadControls() {
  k_decay += knob_a * (KnobScaled(K_DECAY) - k_decay);       k_delay += knob_a * (KnobScaled(K_DELAY) - k_delay);
  k_tone += knob_a * (KnobScaled(K_TONE) - k_tone);          k_diffuse += knob_a * (KnobScaled(K_DIFFUSE) - k_diffuse);
  k_level += knob_a * (KnobScaled(K_LEVEL) - k_level);       k_mix += knob_a * (KnobScaled(K_MIX) - k_mix);
  const bool room_sw = terrarium.Switch(SW_ROOM);
  if (room_sw != last_room_sw) {                             // either flip steps to the next room
    last_room_sw = room_sw;
    room_next = (room_next + 1) % NUM_ROOMS;
    room_blink = room_next + 1;
  }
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

// 6 One sample of the period unit, at 24 kHz: reverb, delay, mix
float Engine(float a) {
  if (room_next != room) {                                   // fade out, clear, change rooms, fade back in
    room_fade -= room_step;
    if (room_fade <= 0.0f) {
      room_fade = 0.0f;
      if (reverb.ClearStep(256)) { room = room_next; reverb.Configure(ROOMS[room]); update_count = 0; }
    }
  } else if (room_fade < 1.0f) room_fade = fminf(1.0f, room_fade + room_rise);

  if ((update_count++ & 15) == 0) {
    reverb.Update(ROOMS[room], k_decay, k_tone, k_diffuse, freeze_s);
    delay_.lp_a = CoefFromHz(Lerp(Lerp(6000.0f, 9000.0f, k_tone), Lerp(9000.0f, 11200.0f, k_tone), presence_s), int_rate);
  }
  freeze_s += freeze_a * ((frozen ? 1.0f : 0.0f) - freeze_s);
  const float rev = reverb.Process(a * (1.0f - freeze_s)) * room_fade;

  // the repeat: after the reverb (serial) or straight from the input (parallel)
  const float d_target = DELAY_MIN_MS * powf(DELAY_MAX_MS / DELAY_MIN_MS, k_delay) * 0.001f * int_rate;
  const float rep = delay_.Process(Lerp(rev, a, parallel_s), fclamp(d_target, 2.0f, (float)(DELAY_LEN - 2))) * room_fade;
  float rep_g = Lerp(DELAY_LEVEL_DARK, DELAY_LEVEL_PRESENT, presence_s) * delay_on_s;
  if (COMPANDER_ON) rep_g = sqrtf(rep_g);                    // the expander doubles a lone repeat's drop in level

  const float mix = fclamp(k_mix, 0.0f, 1.0f);
  const float dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix);
  return a * dry_g + (rev * 0.92f + rep * rep_g) * mix;
}

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  frozen = freeze_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));       // starts off
  ReadControls();
  gate.Update();
  const float level = LevelTarget(fclamp(k_level, 0.0f, 1.0f));
  const float delay_on = terrarium.Switch(SW_DELAY) ? 1.0f : 0.0f, parallel = terrarium.Switch(SW_ROUTING) ? 1.0f : 0.0f;
  const float presence = terrarium.Switch(SW_PRESENCE) ? 1.0f : 0.0f;

  for (size_t i = 0; i < size; i++) {
    float x = gate.Process(in_cond.Process(in[0][i]));                         // 0
    x = in_stage.Process(x);                                                    // 1
    x = pre_emph.Process(x);                                                    // 2
    if (COMPANDER_ON) x = encoder.Compress(x);                                  // 3
    x = aa.Process(x);                                                          // 4
    phase = !phase;
    if (phase) {                                                                // every other sample: 24 kHz
      if (fabsf(x) > CLIP_LED_LEVEL) clip_flag = true;
      delay_on_s += sw_a * (delay_on - delay_on_s); parallel_s += sw_a * (parallel - parallel_s);
      presence_s += sw_a * (presence - presence_s);
      const float a = adc.Process(x, quant_step);                               // 5
      held = dac.Process(Engine(a), quant_step);                                // 6, 7
    }
    float y = recon.Process(held);                                              // 8
    if (COMPANDER_ON) y = decoder.Expand(y);                                    // 9
    y = de_emph.Process(y);                                                     // 10
    y = out_stage.Process(warmth.Process(y));                                   // 11
    level_s += 0.002f * (level - level_s);
    const float safe = limiter.Process(level_s * out_cond.Process(y));          // 12
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
  }
  const uint32_t cpu_used = CpuNow() - cpu_t0;                                 // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  int_rate = sample_rate * 0.5f;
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
  freeze_fs.latched = false;
  in_stage.Init(INPUT_STAGE_DRIVE, INPUT_STAGE_ASYM); out_stage.Init(OUTPUT_STAGE_DRIVE, INPUT_STAGE_ASYM * 0.5f);
  pre_emph.Shelf(true, EMPHASIS_HZ, EMPHASIS_DB, sample_rate); de_emph.Shelf(true, EMPHASIS_HZ, -EMPHASIS_DB, sample_rate);
  warmth.Shelf(false, 90.0f, OUTPUT_STAGE_WARM_DB, sample_rate);
  encoder.Init(sample_rate); decoder.Init(sample_rate);
  adc.Init(int_rate); dac.Init(int_rate);
  aa.Init(2u * (uint32_t)FILTER_UNIT + 1u); recon.Init(2u * (uint32_t)FILTER_UNIT + 2u);   // matched by type, not by part
  quant_step = 2.0f / (float)(1 << (CONVERTER_BITS < 8 ? 8 : (CONVERTER_BITS > 16 ? 16 : CONVERTER_BITS)));
  knob_a = 1.0f - expf(-block_ms / 20.0f);           // 20 ms knob glide
  sw_a = CoefFromMs(SWITCH_FADE_MS, int_rate);
  freeze_a = CoefFromMs(FREEZE_FADE_MS, int_rate);
  room_step = 1.0f / (ROOM_FADE_MS * 0.001f * int_rate);
  room_rise = 1.0f / (ROOM_RISE_MS * 0.001f * int_rate);
  memset(predelay_buf, 0, sizeof(predelay_buf)); memset(early_buf, 0, sizeof(early_buf));
  memset(comb_buf, 0, sizeof(comb_buf)); memset(ap_buf, 0, sizeof(ap_buf)); memset(delay_buf, 0, sizeof(delay_buf));
  reverb.Init(); delay_.Init();
  reverb.Configure(ROOMS[0]);
  terrarium.Process();
  k_decay = KnobScaled(K_DECAY); k_delay = KnobScaled(K_DELAY); k_tone = KnobScaled(K_TONE);
  k_diffuse = KnobScaled(K_DIFFUSE); k_level = KnobScaled(K_LEVEL); k_mix = KnobScaled(K_MIX);
  level_s = LevelTarget(k_level);
  last_room_sw = terrarium.Switch(SW_ROOM);
  delay_.time_s = DELAY_MIN_MS * powf(DELAY_MAX_MS / DELAY_MIN_MS, k_delay) * 0.001f * int_rate;
  room_blink = 1;
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  const uint32_t now = millis();
  // LED_2: frozen (steady, or a fast blink while held), else the room number after a change, else the peak flicker
  static int blinks_left = 0; static uint32_t blink_next = 0, clip_until = 0; static bool blink_on = false;
  if (room_blink) { blinks_left = room_blink; room_blink = 0; blink_next = now + 150; blink_on = false; }
  if (clip_flag) { clip_flag = false; clip_until = now + 35; }
  bool led2 = false;
  if (frozen) led2 = freeze_fs.sw.holding ? ((now / 90u) & 1u) : true;
  else if (blinks_left > 0) {
    if (now >= blink_next) { blink_on = !blink_on; if (!blink_on) blinks_left--; blink_next = now + (blink_on ? 110u : (blinks_left ? 150u : 550u)); }
    led2 = blink_on;
  } else led2 = (int32_t)(clip_until - now) > 0;
  digitalWrite(D23, led2 ? HIGH : LOW);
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
