// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// PS1 VOID REVERB - an old game console's reverb, with something living in it
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// The PlayStation's own reverb, two grain delays to feed it and tear it up, and a small creature from the same era that
// listens to you and fidgets with the controls when it thinks you aren't looking.
//
// CONTROLS
//   KNOB_1 (A1) Predelay   0-300 ms, most of the fine control in the first half
//   KNOB_2 (A2) Loud       thicker, dirtier core tone, and how hard the color hits the reverb
//   KNOB_3 (A3) Time       grain delay time, both voices, 30-600 ms
//   KNOB_4 (A4) Feedback   CCW = off, first the grains repeat, then the whole wet goes back round. Past ~85% it never dies
//   KNOB_5 (A5) Level      output volume: CCW silent, noon unity, CW +12 dB of boost
//   KNOB_6 (A6) Mix        CCW = core tone (your guitar, driven), CW = only the wet
//   SWITCH_1 (D10) Grain B   shimmer grains after the reverb
//   SWITCH_2 (D9)  Fifth     on = the shimmer is a fifth up, off = an octave up
//   SWITCH_3 (D8)  Series    on = grain A feeds the reverb, off = they run side by side
//   SWITCH_4 (D7)  Grain A   grain delay at your own pitch
//   FOOTSWITCH_1   bypass (LED_1): tap = on/off, hold = the opposite until you let go. It powers up bypassed
//   FOOTSWITCH_2   main feedback: tap = on/off, hold = only while held. It builds until its limiter holds it
//   LED_2          what the creature is doing. Slow blip = asleep, solid = you hit a note, steady pulse = listening,
//                  slow blink = fading, fast rattle = frenzy
//
// SIGNAL FLOW
//   in > Conditioning + gate > Heat boost > Loud: hi-fi rail + lo-fi rail (core tone) > Mix > Level > limiter > bypass > out
//          > half rate, clean > Predelay > Grain A > SPU reverb > Grain B > Post color > back into Mix
//                                            ^ both feedback paths, taken before the color
//
// HOW IT WORKS
//   SPU reverb. A black box: the console's own "Space" preset, its constants and memory offsets, 16-bit, at half rate.
//   Everything else is here to feed it something interesting and to texture what comes back.
//   Grains. They don't make the reverb longer, they change what it hears. In series, grain A's scatter goes through the
//   whole chain. Side by side, the reverb always hears clean guitar.
//   The creature (GOOL). Borrowed from how that console's game characters are said to have been run: a fixed tick, a state
//   (asleep, attack, sustain, decay, frenzy), and its own pace in each. It listens to you and nudges grain scatter, clock
//   jitter, predelay, clipper shape and feedback timing. You shouldn't hear it as modulation, only as less of a machine.
//   Post color. The clipper and memory grit go on the finished wet, outside every loop, so nothing is crushed twice and
//   the tail cleans up as it fades.
//   Heat boost. The pre boost is run by the chip's own temperature: a clean lift when cold, louder, warmer and grittier
//   as the pedal heats up. The reverb never hears it.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 70,000 instructions per 1 ms block, switches
//     off or everything on (Stadium averages about 116,000).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead), plus under 1 ms to line the two rails up.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
//
// The SPU reverb came to me through other builds. If you did the original port, email me and I'll credit you or take it down.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
#include "DaisyDuino.h"
#include <cstdint>
#include <cstddef>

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

// --- 0 Heat boost (pre boost, run by the chip's temperature) ----------------------------------
const float BOOST_COLD_DB     = 3.0f;     // dB, pre boost with a cold chip. Safe 0..12
const float BOOST_HOT_DB      = 9.0f;     // dB, and with a hot one. Safe 0..15 (both at 0 = no pre boost)
const float HEAT_COLD_C       = 30.0f;    // C, the chip counts as cold here (it runs hotter than the room). Safe 10..45
const float HEAT_HOT_C        = 60.0f;    // C, and as hot here. Closer together = quicker to change. Safe 45..90
const float HEAT_COLOUR       = 1.0f;     // how much the heat colours the tone. 0 = clean boost at any heat. Safe 0..1
const float HEAT_LEAN         = 0.30f;    // how lopsided it gets hot: even harmonics, warmth. Safe 0..0.6
const float HEAT_TOP_HZ       = 7000.0f;  // Hz, where the top end softens when hot. Safe 3000..16000

// --- LOUD (KNOB_2): core tone ---------------------------------------------------------------
static constexpr float LOUD_PRE_MAX    = 2.0f;    // x, into the clippers at CW, on top of the heat boost. Safe 1..4
static constexpr float LOUD_POST_MAX   = 0.72f;   // x, after them: evens out the volume as it thickens. Safe 0.4..1.5
static constexpr float HIFI_DRIVE_MAX  = 0.55f;   // Safe 0..1.5
static constexpr float LOFI_DRIVE_MAX  = 0.95f;   // Safe 0..1.5
static constexpr float CORE_LOFI_MIN   = 0.10f;   // share of lo-fi body, LOUD CCW. Safe 0..1
static constexpr float CORE_LOFI_MAX   = 0.58f;   // and CW. Safe 0..1

// --- POST COLOR (KNOB_2 again): what used to be in front of the reverb ----------------------------
static constexpr float COLOR_PRE_MAX   = 2.4f;    // x, how hard the wet hits its clipper at CW. Safe 1..4
static constexpr float COLOR_DRIVE_MAX = 0.95f;   // the clipper's own drive at CW. Safe 0..1.5
static constexpr float COLOR_GRIT_MAX  = 0.50f;   // PS1 memory crush at CW. Safe 0..1.5
static constexpr float COLOR_DUST_MAX  = 0.004f;  // crackle that rides on the wet and is gone when it is. Safe 0..0.05
static constexpr float COLOR_TOP_HZ    = 8500.0f; // Hz, keeps the color as dark as the old half-rate one. Safe 3000..16000
static constexpr float WET_TRIM        = 0.85f;  // evens the wet up with the core tone. Safe 0.3..2
static constexpr float WET_MAKEUP      = 0.30f;   // how much of the color's extra volume is taken back. 0 = none, 1 = all. Safe 0..1

// --- PREDELAY, GRAINS, FEEDBACK -------------------------------------------------------------------
static constexpr float MAX_PRE_MS      = 300.0f;  // Safe 50..330
static constexpr float GR_TIME_MIN_MS  = 30.0f;
static constexpr float GR_TIME_MAX_MS  = 600.0f;  // Safe 100..600
static constexpr float GA_SIZE_MS      = 60.0f;   // Safe 20..160
static constexpr float GB_SIZE_MS      = 80.0f;   // Safe 20..160
static constexpr float GA_OVERLAP      = 3.0f;
static constexpr float GB_OVERLAP      = 3.0f;
static constexpr float GA_PITCH        = 1.0f;
static constexpr float GRAIN_FB_MAX    = 0.85f;   // Safe 0..0.95
static constexpr float LOOP_FB_MAX     = 0.45f;   // past about 0.4 it never dies. Safe 0..0.9
static constexpr float LOOP_TONE_HZ    = 1100.0f; // Hz, the loop gets darker each time round, so it blooms instead of squealing. Safe 500..8000
static constexpr float FB_AMOUNT       = 1.15f;   // main feedback (FS2). Over 1 it builds until its limiter holds it. Safe 0.5..1.3
static constexpr float FB_DELAY        = 4000;    // samples at half rate
static constexpr float FB_TONE         = 0.35f;   // Safe 0..1
static constexpr float LIM_THRESHOLD   = 0.6f;    // the feedback limiters
static constexpr float LIM_RELEASE     = 0.9995f;

// --- GOOL ------------------------------------------------------------------------------------------------
static constexpr int   GOOL_TICK_SAMPS = 64;
static constexpr float GOOL_CLIP_SLEW  = 0.00007f; // how fast it may move the clippers: about 0.6 s. Faster = hiss. Safe 0.00002..0.0002
static constexpr float LED_TICK_MS     = 8.0f;     // GOOL LED pattern tick

// --- Output (KNOB_5) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 0.0f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 25.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 8000..20000
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------------
const float PARAM_GLIDE_MS    = 30.0f;    // ms knob smoothing. Safe 5..200
const float SWITCH_FADE_MS    = 40.0f;    // ms, switches crossfade. Safe 10..200
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap, longer = hold (both footswitches). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS: handled by the hardware support above
// =============================================================================
static constexpr int K_PREDELAY = KNOB_1, K_LOUD = KNOB_2, K_TIME = KNOB_3, K_FEEDBACK = KNOB_4, K_LEVEL = KNOB_5, K_MIX = KNOB_6;
static constexpr int SW_GRAIN_B = SWITCH_1, SW_FIFTH = SWITCH_2, SW_SERIES = SWITCH_3, SW_GRAIN_A = SWITCH_4;
static constexpr int HIFI_ALIGN = 38;       // samples (measured): matches lo-fi rail latency
static constexpr int MAX_BLOCK  = 64;

// =============================================================================
// HELPERS
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
static constexpr float TWO_PI_F = 2.0f * PI_F;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
static inline int16_t sat16(int32_t x) {
    return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x);
}
static inline int32_t mul_q15(int32_t a, int32_t b) {
    return (int32_t)(((int64_t)a * b + (1<<14)) >> 15);
}
static inline uint32_t wrap_idx(int32_t idx, uint32_t sz) {
    while(idx < 0) idx += sz;
    while(idx >= (int32_t)sz) idx -= sz;
    return (uint32_t)idx;
}
static inline float fabsf_fast(float x) { return x < 0 ? -x : x; }
static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static inline float lerpf(float a, float b, float t) { return a + t*(b-a); }

static uint32_t gRand = 12345;
static inline float randBi() {
    gRand = gRand * 1664525u + 1013904223u;
    return ((float)(gRand >> 16) / 32768.0f) - 1.0f;
}
static inline float rand01() { return randBi() * 0.5f + 0.5f; }

static constexpr int HANN_N = 512;
static float gHannLut[HANN_N + 1];
static void initHannLut() {
    for(int i=0;i<=HANN_N;i++){ float s = sinf((float)i/HANN_N*3.14159265f); gHannLut[i]=s*s; }
}
static inline float hannWin(float p) {
    float fi = p * HANN_N; int i = (int)fi; if(i >= HANN_N) return 0.0f;
    float f = fi - (float)i;
    return gHannLut[i] + f*(gHannLut[i+1]-gHannLut[i]);
}

// =============================================================================
// CONDITIONING AND HEAT BOOST
// =============================================================================
uint32_t rng_state = 0x6B057B0Cu;
// Chance: a fast scrambler, stirred with a fresh word of electrical noise whenever the chip has one ready.
//   It never waits for one, so it can't hold up the audio.
uint32_t RandomBits() {
#ifdef RNG
  if ((RNG->SR & (RNG_SR_DRDY | RNG_SR_SEIS | RNG_SR_CEIS)) == RNG_SR_DRDY) rng_state ^= RNG->DR;
#endif
  if (rng_state == 0u) rng_state = 0x6B057B0Cu;      // the scrambler would stick at zero
  rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
  return rng_state;
}
void StartHardwareRandom() {
#ifdef RNG
  RCC->CR |= RCC_CR_HSI48ON;                         // its clock (DaisyDuino already runs it; harmless twice)
  RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN; (void)RCC->AHB2ENR;
  RNG->CR |= RNG_CR_RNGEN;
#endif
}
void CheckHardwareRandom() {                         // if the generator reports a fault, restart it
#ifdef RNG
  if (RNG->SR & (RNG_SR_SEIS | RNG_SR_CEIS)) { RNG->CR &= ~RNG_CR_RNGEN; RNG->SR = 0; RNG->CR |= RNG_CR_RNGEN; }
#endif
}
float Random01() { return (float)(RandomBits() >> 8) * (1.0f / 16777216.0f); }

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

// Chip heat: the processor's built-in temperature sensor. chip_c = the temperature (drives the heat boost).
struct ChipHeat {
  volatile float chip_c = 0.5f * (HEAT_COLD_C + HEAT_HOT_C);   // halfway until the first reading
  float smooth_c = 0.0f; bool started = false; uint32_t last = 0;
  void Poll() {                                      // from loop(), 4 times a second
#if defined(ATEMP) && defined(TEMPSENSOR_CAL1_ADDR)
    if (millis() - last < 250) return;
    last = millis();
    analogReadResolution(16);                        // the sensor moves 2 mV per degree: 10 bits can't see that
    const float raw = (float)analogRead(ATEMP);
    analogReadResolution(10);                        // what the knobs expect
    const float cal1 = (float)*TEMPSENSOR_CAL1_ADDR, cal2 = (float)*TEMPSENSOR_CAL2_ADDR;
    if (raw < 1.0f || cal2 <= cal1) return;
    const float c = (float)TEMPSENSOR_CAL1_TEMP + (raw - cal1) * (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1);
    if (!started) { started = true; smooth_c = c; }
    smooth_c += 0.1f * (c - smooth_c);
    chip_c = smooth_c;
#endif
  }
};
ChipHeat heat;

// 0 Heat boost: a clean lift that turns into a lopsided, softer one as the chip warms.
struct HeatBoost {
  float warmth = 0.5f, gain = 1.4f, colour = 0.0f, lean = 0.0f, lean_out = 0.0f, slope = 1.0f, top_c = 0.5f, top = 0.0f, glide = 0.01f, top_hot = 0.6f;
  float Target() const { return fclamp((heat.chip_c - HEAT_COLD_C) / (HEAT_HOT_C - HEAT_COLD_C), 0.0f, 1.0f); }
  void Init() { glide = CoefFromMs(500.0f, 1000.0f / block_ms); top_hot = 1.0f - expf(-TWO_PI_F * HEAT_TOP_HZ / sample_rate); warmth = Target(); Update(); }
  void Update() {                                    // once a block; the chip changes over minutes, so this only glides
    fonepole(warmth, Target(), glide);
    gain = DbToGain(Lerp(BOOST_COLD_DB, BOOST_HOT_DB, warmth));
    colour = warmth * HEAT_COLOUR; lean = HEAT_LEAN * colour;
    lean_out = SoftClip(lean); slope = 1.0f / (1.0f - lean_out * lean_out);      // keeps quiet notes at the full boost
  }
  float Process(float x) {
    const float clean = x * gain, warm = (SoftClip(clean + lean) - lean_out) * slope;
    const float y = clean + colour * (warm - clean);
    top += top_hot * (y - top);
    return y + colour * 0.7f * (top - y);
  }
};

// =============================================================================
// COLOR
// =============================================================================
static inline float asymClip(float x, float drive, float posKnee, float negKnee, float bias, float hard)
{
    float g = x * (1.0f + drive * 2.2f) + bias;
    float h = clampf(hard, 0.05f, 0.95f);
    if(g >= 0.0f) {
        float k = clampf(posKnee - drive * 0.22f, 0.12f, 0.92f);
        float a = g;
        if(a <= k) return g;
        float t = (a - k) / (1.0f - k + 0.01f);
        float bend = t / (1.0f + t * (0.35f + h * 1.65f));
        return k + bend * (1.0f - k);
    } else {
        float k = clampf(negKnee - drive * 0.22f, 0.12f, 0.92f);
        float a = -g;
        if(a <= k) return g;
        float t = (a - k) / (1.0f - k + 0.01f);
        float bend = t / (1.0f + t * (0.35f + h * 1.65f));
        return -(k + bend * (1.0f - k));
    }
}

struct SimpleDcBlock {
    float x1 = 0.0f, y1 = 0.0f;
    void clear() { x1 = 0.0f; y1 = 0.0f; }
    float process(float x) {
        float y = x - x1 + 0.995f * y1;
        x1 = x;
        y1 = y;
        return y;
    }
};

static inline int16_t f2q15(float x) {
    return sat16((int32_t)(clampf(x, -1.5f, 1.5f) * 32767.0f));
}
static inline float q152f(int16_t x) { return (float)x / 32768.0f; }

struct PkLimiter {
    float env = 0, gain = 1, thr = LIM_THRESHOLD;
    void clear() { env = 0; gain = 1; }
    float process(float x, float relVar = 0.0f) {
        float a   = fabsf_fast(x);
        float rel = clampf(LIM_RELEASE + relVar, 0.998f, 0.9999f);
        env  = a > env ? a : a + rel*(env-a);          // instant attack: no overshoot
        float tg  = env > thr ? thr/env : 1.0f;
        gain = tg < gain ? tg : tg + rel*(gain-tg);
        return x * gain;
    }
};

// =============================================================================
// RATE CHANGE: halfband up and down
// =============================================================================
static constexpr int FIR_N = 39;
static const int16_t FIR_C[FIR_N] = {
    -1,0,2,0,-10,0,35,0,-103,0,266,0,-616,0,1332,0,-2960,0,10246,16384,
    10246,0,-2960,0,1332,0,-616,0,266,0,-103,0,35,0,-10,0,2,0,-1
};

// Halfband: odd offsets from the centre are zero and taps are symmetric,
// so only 10 pair-multiplies + the centre tap are needed. Bit-exact with the
// full 39-tap convolution. Worst-case accumulator ~1.56e9, fits int32.
struct Decim2x {
    int16_t h[FIR_N] = {0}; uint32_t w = 0; uint8_t ph = 0;
    void clear() { for(int i=0;i<FIR_N;i++) h[i]=0; w=0; ph=0; }
    inline int16_t at(int back) const { int i=(int)w-1-back; if(i<0) i+=FIR_N; return h[i]; }
    bool push(int16_t x, int16_t &y) {
        h[w]=x; if(++w>=FIR_N) w=0;
        ph^=1;
        if(ph) return false;
        int32_t acc = (int32_t)at(19) * FIR_C[19];
        for(int k=0;k<19;k+=2) acc += ((int32_t)at(k) + at(38-k)) * FIR_C[k];
        y = sat16((acc + (1<<14)) >> 15);
        return true;
    }
};

// Zero-stuffed interpolator done polyphase: history holds only real samples.
// even(): output after pushing x   -> 20 even taps (10 pair-multiplies)
// odd():  output after pushing 0   -> centre tap only (a pure delay)
struct Interp2x {
    static constexpr int H = 20;
    int16_t h[H] = {0}; uint32_t w = 0;
    void clear() { for(int i=0;i<H;i++) h[i]=0; w=0; }
    inline int16_t at(int back) const { int i=(int)w-1-back; if(i<0) i+=H; return h[i]; }
    int16_t even(int16_t x) {
        h[w]=x; if(++w>=H) w=0;
        int32_t acc = 0;
        for(int j=0;j<10;j++) acc += ((int32_t)at(j) + at(19-j)) * FIR_C[2*j];
        return sat16(((acc + (1<<14)) >> 15) * 2);
    }
    int16_t odd() const {
        int32_t acc = (int32_t)at(9) * FIR_C[19];
        return sat16(((acc + (1<<14)) >> 15) * 2);
    }
};

// Short fixed delay so the full-rate hi-fi rail lines up with the lo-fi rail.
struct AlignDelay {
    float buf[64] = {0}; uint32_t w = 0;
    void clear() { for(int i=0;i<64;i++) buf[i]=0; w=0; }
    float tick(float x) { buf[w]=x; float y = buf[(w + 64 - HIFI_ALIGN) & 63]; w=(w+1)&63; return y; }
};

// =============================================================================
// DELAYS AND GRAINS
// =============================================================================
struct Predelay {
    static constexpr uint32_t MAX = 8000;
    int16_t buf[MAX] = {0}; uint32_t w = 0;
    void clear() { for(uint32_t i=0;i<MAX;i++) buf[i]=0; w=0; }
    int16_t tick(int16_t x, float d, float microJitter = 0.0f) {
        d = clampf(d + microJitter, 0, MAX-2);
        buf[w] = x;
        float rp = (float)w - d;
        while(rp < 0) rp += MAX;
        uint32_t i0=(uint32_t)rp, i1=(i0+1)%MAX;
        float f = rp-(float)i0;
        int32_t y = (int32_t)((1-f)*buf[i0] + f*buf[i1]);
        if(++w >= MAX) w=0;
        return (int16_t)y;
    }
};

struct Grain {
    float phase, readPos, pitch, phaseInc;
    bool active;
    void start(float pos, float sz, float p) {
        phase=0; readPos=pos; phaseInc=1.0f/sz; pitch=p; active=true;
    }
    float tick(const int16_t* buf, uint32_t bufSz) {
        if(!active) return 0;
        float win = hannWin(phase);
        float rp = readPos;
        while(rp < 0) rp += bufSz;
        while(rp >= bufSz) rp -= bufSz;
        uint32_t i0=(uint32_t)rp, i1=(i0+1)%bufSz;
        float frac = rp-(float)i0;
        float samp = ((float)buf[i0]*(1-frac)+(float)buf[i1]*frac)/32768.0f*win;
        readPos += pitch;
        phase += phaseInc;
        if(phase >= 1.0f) active=false;
        return samp;
    }
};

struct TradGrainDelay {
    static constexpr uint32_t BUFSZ = 15000;
    static constexpr int NGRAINS = 4;
    int16_t  buf[BUFSZ] = {0};
    uint32_t writeHead = 0;
    Grain    grains[NGRAINS];
    int      nextGrain = 0;
    float    grainClock = 0;
    float    lastOut = 0;

    void clear() {
        for(uint32_t i=0;i<BUFSZ;i++) buf[i]=0;
        writeHead=0;
        for(int i=0;i<NGRAINS;i++) grains[i].active=false;
        nextGrain=0; grainClock=0; lastOut=0;
    }

    float process(float input, float delayTimeSamps, float grainSizeSamps,
                  float pitch, float feedback, float overlap,
                  float scatter=0.0f, float clockJitter=0.0f, float sizeWobble=0.0f)
    {
        delayTimeSamps = clampf(delayTimeSamps, 200, BUFSZ-200);
        grainSizeSamps = clampf(grainSizeSamps, 300, 4000);
        float toWrite = clampf(input + lastOut*feedback, -1, 1);
        buf[writeHead] = (int16_t)(toWrite * 32767.0f);
        float interval = grainSizeSamps / overlap;
        if(interval < 30) interval = 30;
        grainClock += 1.0f + clockJitter;
        if(grainClock >= interval) {
            grainClock -= interval;
            float totalScatter = 3.0f + scatter;
            float thisSz   = clampf(grainSizeSamps + randBi()*sizeWobble, 300, 4000);
            // A grain at pitch p gains (p-1)*size samples on the write head over its
            // life. Start it far enough back that it never crosses the write head
            // (which would read ~BUFSZ-old audio: ghost echoes and clicks).
            float need = (pitch > 1.0f ? thisSz*(pitch-1.0f) : 0.0f) + totalScatter + 4.0f;
            float d    = delayTimeSamps > need ? delayTimeSamps : need;
            float startPos = (float)writeHead - d + randBi()*totalScatter;
            grains[nextGrain].start(startPos, thisSz, pitch);
            nextGrain = (nextGrain+1) % NGRAINS;
        }
        if(++writeHead >= BUFSZ) writeHead=0;
        float out=0;
        for(int i=0;i<NGRAINS;i++) out += grains[i].tick(buf, BUFSZ);
        out = clampf(out/(overlap*0.5f), -1, 1);
        lastOut = out;
        return out;
    }
};

struct FbDly {
    static constexpr uint32_t MAX = 5000;
    int16_t buf[MAX] = {0}; uint32_t wh=0;
    void clear() { for(uint32_t i=0;i<MAX;i++) buf[i]=0; wh=0; }
    void write(int16_t x) { buf[wh]=x; if(++wh>=MAX) wh=0; }
    float read(float d, float readJitter=0.0f) const {
        d = clampf(d+readJitter, 1, MAX-1);
        float rp=(float)wh-d;
        if(rp<0) rp+=MAX;
        uint32_t i0=(uint32_t)rp, i1=(i0+1)%MAX;
        float f=rp-(float)i0;
        return q152f(buf[i0])*(1-f)+q152f(buf[i1])*f;
    }
};

struct ToneFilt {
    float lp=0, hp=0;
    void clear() { lp=hp=0; }
    float proc(float x, float t) {
        float c = 0.15f+0.8f*t;
        lp = x*(1-c)+lp*c;
        hp = hp*0.995f+(lp-hp)*0.005f;
        return t>0.5f ? lp*(1-(t-0.5f)*2)+(lp-hp)*(t-0.5f)*2 : lp;
    }
};

// =============================================================================
// SPU REVERB: the black box
// =============================================================================
struct SpuReverb {
    static constexpr uint32_t RSZ = 31584;
    int16_t  ram[RSZ] = {0};
    uint32_t bAddr=0;
    float    combE=0, bufPos=0;

    void clear() { for(uint32_t i=0;i<RSZ;i++) ram[i]=0; bAddr=0; combE=0; bufPos=0; }

    int16_t rd(int32_t r) const { return ram[wrap_idx(bAddr+r,RSZ)]; }
    void    wr(int32_t r, int32_t v) { ram[wrap_idx(bAddr+r,RSZ)]=sat16(v); }

    static constexpr int16_t vIIR=0x7E00,vC1=0x5000,vC2=(int16_t)0xB400;
    static constexpr int16_t vC3=(int16_t)0xB000,vC4=0x4C00,vW=(int16_t)0xB000;
    static constexpr int16_t vA1=0x6000,vA2=0x5400;

    int16_t proc(int16_t in) {
        int32_t L=mul_q15(in,0x7FFF), R=L;
        auto refl=[&](uint32_t m,uint32_t d,int32_t inp){
            int32_t prev=rd(m-1),tail=rd(d);
            wr(m,mul_q15(inp+mul_q15(tail,vW)-prev,vIIR)+prev);
        };
        refl(0x1ED6*4,0x1A32*4,L); refl(0x1A31*4,0x15EF*4,R);
        int32_t pL=rd(0x15EE*4-1),tR=rd(0x0AE1*4);
        wr(0x15EE*4,mul_q15(L+mul_q15(tR,vW)-pL,vIIR)+pL);
        int32_t pR=rd(0x1055*4-1),tL=rd(0x1056*4);
        wr(0x1055*4,mul_q15(R+mul_q15(tL,vW)-pR,vIIR)+pR);
        auto comb=[&](uint32_t m1,uint32_t m2,uint32_t m3,uint32_t m4){
            int32_t s=mul_q15(rd(m1),vC1)+mul_q15(rd(m2),vC2)
                     +mul_q15(rd(m3),vC3)+mul_q15(rd(m4),vC4);
            float e=fabsf_fast((float)s/32768.0f);
            combE=e>combE?e:combE*0.998f+e*0.002f;
            return s;
        };
        int32_t Lo=comb(0x1D14*4,0x1BC2*4,0x1334*4,0x11F6*4);
        int32_t Ro=comb(0x183B*4,0x16B2*4,0x0F2D*4,0x0C5D*4);
        auto ap=[&](uint32_t m,uint32_t d,int16_t v,int32_t inp){
            int32_t tap=rd(m-d),b=inp-mul_q15(tap,v);
            wr(m,b); return mul_q15(b,v)+tap;
        };
        Lo=ap(0x0AE0*4,0x033D*4,vA1,Lo); Ro=ap(0x07A2*4,0x033D*4,vA1,Ro);
        Lo=ap(0x0464*4,0x0231*4,vA2,Lo); Ro=ap(0x0232*4,0x0231*4,vA2,Ro);
        bufPos=(float)bAddr/(float)RSZ;
        if(++bAddr>=RSZ) bAddr=0;
        return sat16((Lo+Ro)>>1);
    }
};

// =============================================================================
// GOOL LIFE ENGINE
// =============================================================================
enum GoolState : uint8_t {
    GOOL_DORMANT=0, GOOL_ATTACK, GOOL_SUSTAIN, GOOL_DECAY, GOOL_FRENZY
};

struct GoolLife {
    float grScatterA=0, grScatterB=0;
    float grClockJitA=0, grClockJitB=0;
    float grSizeWobA=0, grSizeWobB=0;
    float preMicroJit=0;
    float preMicroJitHeld=0;
    float clipPosKnee=0.76f;
    float clipNegKnee=0.76f;
    float clipBias=0.0f;
    float clipHard=0.14f;
    float limRelVar=0;
    float fbDlyJit=0;
    float fbDlyJitHeld=0;
    float loopNudge=0;
    float preJitS=0, fbJitS=0;   // per-sample smoothed versions of the held jitter

    void clear() {
        grScatterA=grScatterB=grClockJitA=grClockJitB=0;
        grSizeWobA=grSizeWobB=preMicroJit=preMicroJitHeld=0;
        clipPosKnee=0.76f; clipNegKnee=0.76f; clipBias=0.0f; clipHard=0.14f;
        limRelVar=fbDlyJit=fbDlyJitHeld=loopNudge=0;
        preJitS=fbJitS=0;
    }
    void slewToward(const GoolLife& t, float rate) {
        const float clipRate = fminf(rate, GOOL_CLIP_SLEW);   // the clippers move slower than the rest
        grScatterA    =lerpf(grScatterA,    t.grScatterA,    rate);
        grScatterB    =lerpf(grScatterB,    t.grScatterB,    rate);
        grClockJitA   =lerpf(grClockJitA,   t.grClockJitA,   rate);
        grClockJitB   =lerpf(grClockJitB,   t.grClockJitB,   rate);
        grSizeWobA    =lerpf(grSizeWobA,    t.grSizeWobA,    rate);
        grSizeWobB    =lerpf(grSizeWobB,    t.grSizeWobB,    rate);
        preMicroJit   =lerpf(preMicroJit,   t.preMicroJit,   rate);
        clipPosKnee   =lerpf(clipPosKnee,   t.clipPosKnee,   clipRate);
        clipNegKnee   =lerpf(clipNegKnee,   t.clipNegKnee,   clipRate);
        clipBias      =lerpf(clipBias,      t.clipBias,      clipRate);
        clipHard      =lerpf(clipHard,      t.clipHard,      clipRate);
        limRelVar     =lerpf(limRelVar,     t.limRelVar,     rate);
        fbDlyJit      =lerpf(fbDlyJit,      t.fbDlyJit,      rate);
        loopNudge     =lerpf(loopNudge,     t.loopNudge,     rate);
    }
};

struct GoolEngine {
    float     envFast=0, envSlow=0, frenzyTimer=0;
    float     brightLp=0, brightEnv=0;
    float     tickPeak=0, tickMean=0, tickFb=0;
    float     prevEnvSlowTick=0;
    GoolState state=GOOL_DORMANT;
    int       tickCount=0;
    float     stateTime=0;
    GoolLife  current, target;
    float     sampleRate_=0.0009f;   // per-sample slew equivalent of the state's per-tick rate

    static constexpr float ONSET_RATIO    = 2.4f;
    static constexpr float SUSTAIN_FLOOR  = 0.025f;
    static constexpr float FRENZY_FLOOR   = 0.12f;
    static constexpr float FRENZY_TIME_T  = 128.0f;
    static constexpr float DORMANT_FLOOR  = 0.006f;
    static constexpr float BRIGHT_FLOOR   = 0.45f;
    static constexpr float FEEDBACK_FLOOR = 0.16f;
    static constexpr float CREST_FLOOR    = 1.65f;
    static constexpr float DECAY_SLOPE_T  = -0.0035f;  // relative drop per tick (max possible ~ -0.0067)

    float kFastA=0,kFastR=0,kSlowA=0,kSlowR=0;
    float kBrightLp=0,kBrightEnv=0,kFbSense=0;

    void init(float halfRate) {
        kFastA    = 1.0f-expf(-1.0f/(0.005f*halfRate));
        kFastR    = 1.0f-expf(-1.0f/(0.050f*halfRate));
        kSlowA    = 1.0f-expf(-1.0f/(0.080f*halfRate));
        kSlowR    = 1.0f-expf(-1.0f/(0.400f*halfRate));
        kBrightLp = 1.0f-expf(-1.0f/(0.0001f*halfRate));   // ~1.6 kHz split
        kBrightEnv= 1.0f-expf(-1.0f/(0.025f*halfRate));
        kFbSense  = 1.0f-expf(-1.0f/(0.080f*halfRate));
        clear();
    }

    void clear() {
        envFast=envSlow=frenzyTimer=0;
        brightLp=brightEnv=0;
        tickPeak=tickMean=tickFb=0;
        prevEnvSlowTick=0;
        tickCount=0; state=GOOL_DORMANT; stateTime=0;
        current.clear(); target.clear();
    }

    void push(float x, float fbIn) {
        float a = fabsf_fast(x);
        envFast = a > envFast ? envFast + kFastA*(a-envFast)
                              : envFast + kFastR*(a-envFast);
        envSlow = a > envSlow ? envSlow + kSlowA*(a-envSlow)
                              : envSlow + kSlowR*(a-envSlow);
        brightLp  += kBrightLp * (x - brightLp);
        float hf   = fabsf_fast(x - brightLp);
        brightEnv += kBrightEnv * (hf - brightEnv);
        float fbSense = clampf(fbIn, 0.0f, 1.5f);
        tickFb += kFbSense * (fbSense - tickFb);
        if(a > tickPeak) tickPeak = a;
        tickMean += a;
        // Smooth the held jitter so read heads glide instead of stepping each tick.
        current.preJitS += 0.01f * (current.preMicroJitHeld - current.preJitS);
        current.fbJitS  += 0.01f * (current.fbDlyJitHeld    - current.fbJitS);
        if(++tickCount < GOOL_TICK_SAMPS) {
            current.slewToward(target, sampleRate_);
            return;
        }
        tickCount = 0;
        float meanAbs    = tickMean * (1.0f / GOOL_TICK_SAMPS);
        float crest      = clampf(tickPeak / (meanAbs + 0.001f), 1.0f, 6.0f);
        float brightness = clampf(brightEnv / (envSlow + 0.003f), 0.0f, 2.5f);
        float fbMetric   = clampf(tickFb, 0.0f, 1.5f);
        float envSlope   = envSlow - prevEnvSlowTick;
        float relSlope   = envSlope / (prevEnvSlowTick + 0.002f);  // level-independent
        tickPeak        = 0;
        tickMean        = 0;
        prevEnvSlowTick = envSlow;
        float ratio      = (envSlow > 0.001f) ? envFast / (envSlow + 0.001f) : 0.0f;
        bool  highCrest  = (crest > CREST_FLOOR);
        bool  brightHot  = (brightness > BRIGHT_FLOOR);
        bool  feedbackHot= (fbMetric > FEEDBACK_FLOOR);
        bool  falling    = (relSlope < DECAY_SLOPE_T);
        bool  isOnset    = (ratio > ONSET_RATIO) || (highCrest && envFast > envSlow * 1.1f);
        bool  isSustain  = (envSlow > SUSTAIN_FLOOR);
        bool  isDormant  = (envSlow < DORMANT_FLOOR);
        if(envSlow > FRENZY_FLOOR) {
            frenzyTimer += (brightHot || feedbackHot) ? 1.25f : 0.50f;
            if(frenzyTimer > 2.0f*FRENZY_TIME_T) frenzyTimer = 2.0f*FRENZY_TIME_T;
        } else {
            frenzyTimer *= 0.92f;
        }
        bool isFrenzy = (envSlow > FRENZY_FLOOR && frenzyTimer > FRENZY_TIME_T);
        GoolState next = state;
        switch(state) {
            case GOOL_DORMANT:
                if(isOnset)        next = GOOL_ATTACK;
                else if(isSustain) next = GOOL_SUSTAIN;
                break;
            case GOOL_ATTACK:
                if(stateTime > 4) {
                    if(isFrenzy)       next = GOOL_FRENZY;
                    else if(isSustain) next = GOOL_SUSTAIN;
                    else               next = GOOL_DECAY;
                }
                break;
            case GOOL_SUSTAIN:
                if(isOnset && highCrest)     next = GOOL_ATTACK;
                else if(isFrenzy)            next = GOOL_FRENZY;
                else if(!isSustain || falling) next = GOOL_DECAY;
                break;
            case GOOL_DECAY:
                if(isOnset)                 next = GOOL_ATTACK;
                else if(isSustain && !falling) next = GOOL_SUSTAIN;
                else if(isDormant)          next = GOOL_DORMANT;
                break;
            case GOOL_FRENZY:
                if(isOnset && highCrest)          next = GOOL_ATTACK;
                else if(!isFrenzy && !feedbackHot) next = GOOL_SUSTAIN;
                else if(isDormant)               next = GOOL_DORMANT;
                break;
        }
        float crestN = clampf((crest - 1.0f) * 0.45f, 0.0f, 1.0f);
        float brightN= clampf(brightness * 0.75f,       0.0f, 1.0f);
        float fbN    = clampf(fbMetric * 1.8f,          0.0f, 1.0f);
        float fallN  = clampf((-relSlope) * 150.0f,     0.0f, 1.0f);
        if(next != state) {
            state = next; stateTime = 0;
            target.clear();
            switch(state) {
                case GOOL_DORMANT:
                    target.preMicroJit   = rand01() * 0.5f;
                    target.clipPosKnee   = 0.78f + randBi() * 0.02f;
                    target.clipNegKnee   = 0.78f + randBi() * 0.02f;
                    target.clipBias      = randBi() * 0.003f;
                    target.clipHard      = 0.10f + brightN * 0.06f;
                    target.limRelVar     = randBi() * 0.00008f;
                    break;
                case GOOL_ATTACK:
                    target.grScatterA    = 2.0f  + crestN*8.0f  + rand01()*4.0f;
                    target.grScatterB    = 3.0f  + crestN*9.0f  + brightN*4.0f + rand01()*4.0f;
                    target.grClockJitA   = randBi() * (0.03f + crestN*0.06f);
                    target.grClockJitB   = randBi() * (0.02f + brightN*0.05f);
                    target.clipPosKnee   = clampf(0.62f - crestN * 0.08f + randBi() * 0.03f, 0.44f, 0.84f);
                    target.clipNegKnee   = clampf(0.74f + randBi() * 0.03f, 0.50f, 0.88f);
                    target.clipBias      = randBi() * (0.012f + crestN * 0.016f);
                    target.clipHard      = 0.24f + crestN * 0.20f;
                    target.limRelVar     = randBi() * (0.00012f + brightN*0.00018f);
                    break;
                case GOOL_SUSTAIN:
                    target.preMicroJit   = randBi() * (1.0f + brightN*3.0f);
                    target.grClockJitA   = randBi() * (0.02f + brightN*0.03f);
                    target.grClockJitB   = randBi() * (0.015f + brightN*0.025f);
                    target.grSizeWobA    = rand01() * (3.0f + brightN*8.0f);
                    target.grSizeWobB    = rand01() * (4.0f + brightN*10.0f);
                    target.fbDlyJit      = randBi() * (0.4f + fbN*2.0f);
                    target.loopNudge     = randBi() * (0.004f + fbN*0.010f);
                    target.clipPosKnee   = clampf(0.68f + randBi() * 0.04f, 0.48f, 0.86f);
                    target.clipNegKnee   = clampf(0.72f + randBi() * 0.05f, 0.50f, 0.88f);
                    target.clipBias      = randBi() * (0.009f + brightN * 0.010f);
                    target.clipHard      = 0.20f + brightN * 0.12f;
                    target.limRelVar     = randBi() * (0.00010f + fbN*0.00018f);
                    break;
                case GOOL_DECAY:
                    target.grScatterA    = rand01() * (1.0f + fallN*3.0f);
                    target.grScatterB    = rand01() * (1.5f + fallN*4.0f);
                    target.grSizeWobA    = rand01() * (1.5f + fallN*3.5f);
                    target.grSizeWobB    = rand01() * (2.0f + fallN*4.0f);
                    target.preMicroJit   = randBi() * (0.5f + brightN*1.5f);
                    target.fbDlyJit      = randBi() * (0.25f + fbN*1.5f);
                    target.clipPosKnee   = 0.76f + randBi() * 0.03f;
                    target.clipNegKnee   = 0.76f + randBi() * 0.03f;
                    target.clipBias      = randBi() * 0.005f;
                    target.clipHard      = 0.12f + fallN * 0.06f;
                    break;
                case GOOL_FRENZY:
                    target.grScatterA    = 6.0f  + brightN*8.0f + fbN*8.0f + rand01()*8.0f;
                    target.grScatterB    = 8.0f  + brightN*10.0f + fbN*10.0f + rand01()*10.0f;
                    target.grClockJitA   = randBi() * (0.05f + brightN*0.08f);
                    target.grClockJitB   = randBi() * (0.04f + brightN*0.07f);
                    target.grSizeWobA    = rand01() * (8.0f + brightN*12.0f);
                    target.grSizeWobB    = rand01() * (10.0f + brightN*14.0f);
                    target.preMicroJit   = randBi() * (2.0f + brightN*4.0f);
                    target.clipPosKnee   = clampf(0.56f + randBi() * 0.05f, 0.40f, 0.82f);
                    target.clipNegKnee   = clampf(0.70f + randBi() * 0.06f, 0.46f, 0.88f);
                    target.clipBias      = randBi() * (0.015f + fbN * 0.020f);
                    target.clipHard      = 0.34f + brightN * 0.18f + fbN * 0.12f;
                    target.limRelVar     = randBi() * (0.00016f + fbN*0.00024f);
                    target.fbDlyJit      = randBi() * (0.8f + fbN*2.2f);
                    target.loopNudge     = randBi() * (0.006f + fbN*0.014f);
                    break;
            }
        }
        float rate;
        switch(state) {
            case GOOL_DORMANT: rate = 0.015f; break;
            case GOOL_ATTACK:  rate = 0.40f;  break;
            case GOOL_SUSTAIN: rate = 0.06f;  break;
            case GOOL_DECAY:   rate = 0.025f; break;
            case GOOL_FRENZY:  rate = 0.10f;  break;
            default:           rate = 0.03f;  break;
        }
        // Spread the state's per-tick slew across every sample of the tick:
        // same time constant as the design intends, but no stair-steps.
        sampleRate_ = 1.0f - powf(1.0f - rate, 1.0f / GOOL_TICK_SAMPS);
        current.slewToward(target, sampleRate_);
        current.preMicroJitHeld = current.preMicroJit * randBi();
        current.fbDlyJitHeld    = current.fbDlyJit    * randBi();
        stateTime += 1.0f;
    }

    const GoolLife& life()       const { return current; }
    GoolState       getState()   const { return state; }
    float           getEnvSlow() const { return envSlow; }
};

// =============================================================================
// OUTPUT AND FOOTSWITCHES
// =============================================================================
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

// Tap = toggle latch, Hold = momentary opposite of latch state. The state flips the moment you press.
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
    TapHold sw; bool latched = false;
    bool Update(bool raw) { sw.Update(raw); if(sw.tapped) latched = !latched; return sw.stable ? !latched : latched; }
};

struct GoolLed {
    float ms = 0; uint32_t tick = 0;
    bool update(uint8_t state) {                 // once a block
        static const uint32_t onT[5] = {1,99,10,4,2}, offT[5] = {25,0,5,14,2};
        ms += block_ms; if(ms >= LED_TICK_MS) { ms -= LED_TICK_MS; tick++; }
        return (tick % (onT[state] + offT[state])) < onT[state];
    }
};

static Conditioner    gInCond, gOutCond;
static SoftGate       gGate;
static HeatBoost      gHeat;
static Decim2x        gCoreDec;   // the driven core tone, for the lo-fi rail
static Decim2x        gSendDec;   // the clean guitar, for the reverb
static Interp2x       gWetInt, gLoFiInt;
static Predelay       gPre;
static SpuReverb      gRev;
static FbDly          gFbDly;
static ToneFilt       gFbTone;
static PkLimiter      gFbLim;     // limits the returning feedback signal
static PkLimiter      gSumLim;    // limits reverb input after the feedback sum
static TradGrainDelay gGrainA, gGrainB;
static GoolEngine     gGool;
static GoolLed        gGoolLed;
static SimpleDcBlock  gHiFiDc, gLoFiDc, gWetDc, gColorDc;
static AlignDelay     gHiFiAlign;
static OutputLimiter  gOutLim;
static LatchSwitch    gBypass, gFeedback;

static bool    gPrevGrainA=false, gPrevGrainB=false;
static int16_t gWetOddW=0, gLoFiOddW=0;
static float   gPreK=0, gLoudK=0, gTimeK=0.3f, gFbK=0, gLevelK=0.5f, gMixK=0.5f, gParamC=0.1f;
static float   gPreS=0, gLevelS=1.0f, gMixS=0.5f, gFbS=0;
static float   gHalfHz=24000.0f, gGaSizeSmp=1440, gGbSizeSmp=1920;
static float   gLoopSample=0, gFbSenseHold=0;

static float LevelTarget(float k) { return k < 0.5f ? 4.0f*k*k : DbToGain(LEVEL_BOOST_DB * (2.0f*k - 1.0f)); }   // noon = unity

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
// THE HALF-RATE MACHINE: predelay > grain A > reverb > grain B, all clean
// =============================================================================
struct Machine {
  bool grainA = false, grainB = false, series = false; float shimPitch = 2.0f, timeSmp = 4800, grainFb = 0, loopFb = 0, loopTone = 0.2f, env = 0;
  float run(float send) {
    const GoolLife& L = gGool.life();
    const float dlyF = q152f(gPre.tick(f2q15(clampf(send, -1.0f, 1.0f)), gPreS, L.preJitS));
    float grAOut = 0.0f, fbSenseTap = 0.0f;
    if(grainA) grAOut = gGrainA.process(dlyF, timeSmp, gGaSizeSmp, GA_PITCH, grainFb, GA_OVERLAP,
                                          L.grScatterA, L.grClockJitA, L.grSizeWobA);
    float revIn = (series && grainA) ? grAOut : dlyF;
    if(loopFb > 0.001f) revIn = clampf(revIn + SoftClip(gLoopSample) * loopFb, -1.0f, 1.0f);
    if(gFbS > 0.001f) {
        float fb = gFbDly.read(FB_DELAY, L.fbJitS);
        fbSenseTap = fabsf_fast(fb) * gFbS;
        fb = gFbTone.proc(fb, FB_TONE);
        fb = gFbLim.process(fb * FB_AMOUNT, L.limRelVar);
        revIn = lerpf(revIn, gSumLim.process(revIn + fb * 0.7f, L.limRelVar), gFbS);
    }
    const float revOut = q152f(gRev.proc(f2q15(revIn)));
    const float wetBase = (!series && grainA) ? grAOut * 0.5f + revOut * 0.7f : revOut;
    float wet = wetBase;
    if(grainB) wet += 0.5f * gGrainB.process(wetBase, timeSmp, gGbSizeSmp, shimPitch, grainFb, GB_OVERLAP,
                                               L.grScatterB, L.grClockJitB, L.grSizeWobB);
    wet = clampf(gWetDc.process(wet), -1.0f, 1.0f);
    // The SPU's 16-bit maths never quite settles: fade its last few bits once the tail is gone.
    const float a = fabsf_fast(wet); env = a > env ? a : env + 0.0003f * (a - env);
    wet *= clampf((env - 0.00025f) * 2500.0f, 0.0f, 1.0f);
    gLoopSample += loopTone * (wet - gLoopSample);
    // Only count wet energy that is actually recirculating.
    gFbSenseHold = clampf(fabsf_fast(wet) * 0.70f * loopFb + fbSenseTap * 0.60f, 0.0f, 1.5f);
    gFbDly.write(f2q15(wet));
    return wet;
}
};

// =============================================================================
// POST COLOR: one coat, on the finished wet
// =============================================================================
struct PostColor {
  float pre = 1, makeup = 1; Biquad2 top;
  float process(float wet) {
    const GoolLife& L = gGool.life();
    float x = wet * pre;
    x = asymClip(x, lerpf(0.10f, COLOR_DRIVE_MAX, gLoudK), clampf(L.clipPosKnee - 0.06f, 0.16f, 0.90f), clampf(L.clipNegKnee - 0.02f, 0.16f, 0.90f),
                 L.clipBias * 0.90f, clampf(L.clipHard + 0.12f, 0.08f, 0.95f));
    x = gColorDc.process(x);
    const float a = fabsf_fast(x);
    x = x / (1.0f + COLOR_GRIT_MAX * gLoudK * a) + randBi() * COLOR_DUST_MAX * gLoudK * a;
    return top.Process(x * makeup);
  }
};

static Machine   gMachine;
static PostColor gColor;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
    const uint32_t cpu_t0 = CpuNow();
    terrarium.Process();
    terrarium.SetEffectOn(gBypass.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
    const bool fbOn = gFeedback.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));
    gGate.Update();
    gHeat.Update();

    fonepole(gPreK,   KnobScaled(K_PREDELAY), gParamC);
    fonepole(gLoudK,  KnobScaled(K_LOUD),     gParamC);
    fonepole(gTimeK,  KnobScaled(K_TIME),     gParamC);
    fonepole(gFbK,    KnobScaled(K_FEEDBACK), gParamC);
    fonepole(gLevelK, KnobScaled(K_LEVEL),    gParamC);
    fonepole(gMixK,   KnobScaled(K_MIX),      gParamC);
    fonepole(gFbS,    fbOn ? 1.0f : 0.0f,     gParamC);
    fonepole(gPreS,   MAX_PRE_MS * gPreK * gPreK * gHalfHz * 0.001f, 0.01f);      // glides, so it bends instead of clicking

    Machine& m = gMachine;
    m.grainA = terrarium.Switch(SW_GRAIN_A); m.grainB = terrarium.Switch(SW_GRAIN_B); m.series = terrarium.Switch(SW_SERIES);
    m.shimPitch = terrarium.Switch(SW_FIFTH) ? 1.5f : 2.0f;
    m.timeSmp   = lerpf(GR_TIME_MIN_MS, GR_TIME_MAX_MS, gTimeK) * gHalfHz * 0.001f;
    m.grainFb   = gFbK * GRAIN_FB_MAX;
    m.loopFb    = gFbK * gFbK * LOOP_FB_MAX;                                       // comes in over the second half of the knob
    // A grain voice that was off holds stale audio; start it clean.
    if(m.grainA && !gPrevGrainA) gGrainA.clear();
    if(m.grainB && !gPrevGrainB) gGrainB.clear();
    gPrevGrainA = m.grainA; gPrevGrainB = m.grainB;

    const float loudPre     = lerpf(1.0f, LOUD_PRE_MAX,  gLoudK), loudPost = lerpf(1.0f, LOUD_POST_MAX, gLoudK);
    const float hiFiDrive   = lerpf(0.04f, HIFI_DRIVE_MAX, gLoudK), loFiDrive = lerpf(0.10f, LOFI_DRIVE_MAX, gLoudK);
    const float coreLoFiMix = lerpf(CORE_LOFI_MIN, CORE_LOFI_MAX, gLoudK), loFiPush = lerpf(1.0f, 1.35f, gLoudK);
    const float colorLoud   = lerpf(1.0f, COLOR_PRE_MAX, gLoudK);
    gColor.pre    = gHeat.gain * colorLoud;                                          // the wet's share of the heat boost
    gColor.makeup = WET_TRIM * powf(colorLoud * (1.0f + 2.2f * lerpf(0.10f, COLOR_DRIVE_MAX, gLoudK)), -WET_MAKEUP);
    const float levelStep = (LevelTarget(gLevelK) - gLevelS) / (float)size, mixStep = (gMixK - gMixS) / (float)size;

    for(size_t i = 0; i < size; i++) {
        const float clean  = gGate.Process(gInCond.Process(in[0][i]));
        const float driven = gHeat.Process(clean) * loudPre;

        const GoolLife& G = gGool.life();
        float hiFi = asymClip(driven, hiFiDrive, clampf(G.clipPosKnee + 0.04f, 0.16f, 0.92f), clampf(G.clipNegKnee + 0.04f, 0.16f, 0.92f),
                              G.clipBias * 0.45f, clampf(0.10f + G.clipHard * 0.75f, 0.05f, 0.95f));
        hiFi = gHiFiAlign.tick(gHiFiDc.process(hiFi));                             // lined up with the lo-fi rail: no comb filtering

        float loFi, wet; int16_t coreHalf = 0, sendHalf = 0;
        const bool ready = gCoreDec.push(f2q15(driven), coreHalf);
        gSendDec.push(f2q15(clean), sendHalf);
        if(ready) {                                                                // every other sample: the half-rate machine
            const float send = q152f(sendHalf);
            gGool.push(send, gFbSenseHold);
            const GoolLife& L = gGool.life();
            float loFiBody = asymClip(q152f(coreHalf) * loFiPush, loFiDrive, clampf(L.clipPosKnee - 0.06f, 0.16f, 0.90f), clampf(L.clipNegKnee - 0.02f, 0.16f, 0.90f),
                                      L.clipBias * 0.90f, clampf(L.clipHard + 0.12f, 0.08f, 0.95f));
            loFiBody = gLoFiDc.process(loFiBody);
            const float wetHalf = m.run(send);
            loFi = q152f(gLoFiInt.even(f2q15(loFiBody))); gLoFiOddW = gLoFiInt.odd();
            wet  = q152f(gWetInt.even(f2q15(wetHalf)));   gWetOddW  = gWetInt.odd();
        } else { loFi = q152f(gLoFiOddW); wet = q152f(gWetOddW); }

        const float core = lerpf(hiFi, loFi, coreLoFiMix) * loudPost;
        gMixS += mixStep; gLevelS += levelStep;
        const float y = gOutLim.Process(gLevelS * gOutCond.Process(lerpf(core, gColor.process(wet), gMixS)));
        out[0][i] = terrarium.Output(in[0][i], y);                                  // bypass = untouched input
        out[1][i] = out[0][i];
    }
    terrarium.SetLed(LED_2, terrarium.EffectOn() && gGoolLed.update((uint8_t)gGool.getState()));
    const uint32_t cpu_used = CpuNow() - cpu_t0;                                    // CPU meter
    cpu_sum += cpu_used; cpu_blocks++; if(cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
    DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sample_rate = DAISY.get_samplerate();
    const float blockRate = sample_rate / (float)DAISY.AudioBlockSize();
    block_ms = 1000.0f / blockRate; gHalfHz = sample_rate * 0.5f;
    terrarium.Init();
    terrarium.UseFootswitch1ForBypass(false);                                       // LatchSwitch runs it: tap or hold
    terrarium.SetEffectOn(false);
    StartHardwareRandom();
    delay(2);
    gRand = RandomBits();                                                           // GOOL wakes up in a different mood every time
#ifdef FPU_FPDSCR_FZ_Msk
    FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                                               // flush tiny numbers to zero in the audio interrupt
    __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
    gParamC = CoefFromMs(PARAM_GLIDE_MS, blockRate);
    initHannLut();
    gGaSizeSmp = GA_SIZE_MS * gHalfHz * 0.001f; gGbSizeSmp = GB_SIZE_MS * gHalfHz * 0.001f;
    gInCond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
    gOutCond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
    gGate.Init(); gHeat.Init(); gOutLim.Init();
    gRev.clear(); gPre.clear(); gFbDly.clear(); gGrainA.clear(); gGrainB.clear();
    gGool.init(gHalfHz);
    gColor.top.Pass(false, COLOR_TOP_HZ);
    gMachine.loopTone = 1.0f - expf(-TWO_PI_F * LOOP_TONE_HZ / gHalfHz);
    gPreK = KnobScaled(K_PREDELAY); gLoudK = KnobScaled(K_LOUD); gTimeK = KnobScaled(K_TIME);
    gFbK = KnobScaled(K_FEEDBACK); gLevelK = KnobScaled(K_LEVEL); gMixK = gMixS = KnobScaled(K_MIX);
    gLevelS = LevelTarget(gLevelK); gPreS = MAX_PRE_MS * gPreK * gPreK * gHalfHz * 0.001f;
    if(CPU_PRINT) Serial.begin(115200);
#ifdef DWT
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
    DAISY.begin(AudioCallback);
}

void loop() {
    terrarium.Poll();
    heat.Poll();
    CheckHardwareRandom();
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
