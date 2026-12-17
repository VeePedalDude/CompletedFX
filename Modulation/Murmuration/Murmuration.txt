// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// MURMURATION - a flock of 128 voices
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// A chorus has two or three voices. This one has 128, and they can see each other. Left alone, every voice wanders on its
// own and you get a huge shimmering crowd. Turn up Sync and they start to follow their neighbours, until the whole sky
// turns at once.
//
// CONTROLS
//   KNOB_1 (A1) Voices     CCW = 1, noon = a quarter of them, CW = all 128. They join one at a time
//   KNOB_2 (A2) Level      output volume: CCW silent, noon unity, CW +12 dB of boost
//   KNOB_3 (A3) Sync       how strongly they follow each other. CCW = not at all; past noon the flock forms
//   KNOB_4 (A4) Spread     how far apart they fly, in time and speed: CCW tight and flangey, CW wide and deep
//   KNOB_5 (A5) Rate       how fast they wheel, 0.02 to 4 Hz
//   KNOB_6 (A6) Mix        CCW dry, noon = half and half, CW = only the flock
//   SWITCH_1 (D10) Sections  the flock splits into 8 parts, each singing its own band
//   SWITCH_2 (D9)  Startle   a hard pick scatters them; they find each other again while the note rings
//   SWITCH_3 (D8)  Waves     every voice swells and fades as it turns, so a formed flock breathes
//   SWITCH_4 (D7)  Arrival   they don't all join at once: the last one comes in a second after you play
//   FOOTSWITCH_1   bypass (LED_1)
//   FOOTSWITCH_2   tap = Freeze: the last second you played keeps feeding the flock, play over it. Tap again to let go
//                  hold = Scatter: they fly apart until you let go, then form up again
//   LED_2          lit when the flock has formed, blinks while frozen
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Heat boost] > dry > [7 Mix] > [8 Output, Level, limiter] > bypass > out
//          > [2 Freeze] > [3 Half rate] > [4 The flock: 128 moving delays] > [5 Sections] > [6 Evened out, full rate] > back into [7 Mix]
//
// HOW IT WORKS
//   Voices. Each is a delay of its own, 7 to 60 ms, wobbling at its own speed. They're dealt at power-up from the chip's
//   electrical noise, so it's never quite the same flock twice.
//   Sync. Every voice is nudged toward where the flock as a whole is in its wobble, the way fireflies fall into step.
//   Nothing tells them to line up. Past a certain pull, they do.
//   Evened out. A formed flock piles up louder than a scattered one, so the sketch measures how much the voices agree at
//   the pitches you're playing, and turns them down by that much.
//   Half rate. The flock flies at 24 kHz so they all fit. Your dry signal stays at 48 kHz.
//   Heat boost. The pre boost is run by the chip's own temperature: a clean lift when cold, louder, warmer and grittier
//   as the pedal heats up.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 112,000 instructions per 1 ms block with
//     every voice flying, 115,000 in the busiest block (Stadium averages about 116,000 and peaks at 174,000).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor. If you hear dropouts, lower VOICES.
//   Latency: dry 1 ms (the output limiter looks ahead).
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

// --- 0 Heat boost (pre boost, run by the chip's temperature) ----------------------------------
const float BOOST_COLD_DB     = 3.0f;     // dB, pre boost with a cold chip. Safe 0..12
const float BOOST_HOT_DB      = 9.0f;     // dB, and with a hot one. Safe 0..15 (both at 0 = no pre boost)
const float HEAT_COLD_C       = 30.0f;    // C, the chip counts as cold here (it runs hotter than the room). Safe 10..45
const float HEAT_HOT_C        = 60.0f;    // C, and as hot here. Closer together = quicker to change. Safe 45..90
const float HEAT_COLOUR       = 1.0f;     // how much the heat colours the tone. 0 = clean boost at any heat. Safe 0..1
const float HEAT_LEAN         = 0.30f;    // how lopsided it gets hot: even harmonics, warmth. Safe 0..0.6
const float HEAT_TOP_HZ       = 7000.0f;  // Hz, where the top end softens when hot. Safe 3000..16000

// --- 2 Freeze (FS2 tap) ---------------------------------------------------------------------------
const float FREEZE_LOOP_MS    = 1000.0f;  // ms of guitar that keeps feeding the flock. Safe 200..1000
const float FREEZE_FADE_MS    = 40.0f;    // ms, into and out of it. Safe 10..200

// --- 4 Voices (KNOB_1 Voices, KNOB_4 Spread) --------------------------------------------------------
const int   VOICES            = 128;      // the whole flock. Fewer = less CPU. Safe 8..128
const float NEAREST_MS        = 7.0f;     // ms, the closest voice. Safe 6..15
const float SPREAD_MS         = 53.0f;    // ms, the farthest is this much later, Spread CW. Safe 10..80
const float WOBBLE_MIN_MS     = 0.25f;    // ms each voice wobbles by, Spread CCW. Safe 0.1..1
const float WOBBLE_MAX_MS     = 3.0f;     // ms, Spread CW. Safe 1..4
const float SPEED_OCTAVES     = 1.0f;     // the quickest and slowest are this far from Rate, Spread CW. Safe 0.25..2
const float ARRIVAL_S         = 1.0f;     // s, the last voice joins this late (SW4). Safe 0.1..2

// --- 4 Flock (KNOB_3 Sync, KNOB_5 Rate, SW2, SW3, FS2 hold) -------------------------------------------
const float RATE_MIN_HZ       = 0.02f;    // Hz, Rate CCW. Safe 0.005..0.2
const float RATE_MAX_HZ       = 4.0f;     // Hz, Rate CW. Safe 1..8
const float SYNC_REACH        = 3.0f;     // Sync CW pulls this many times harder than it takes to form a flock. Safe 1.5..6
const float SCATTER_PUSH      = 1.0f;     // how hard they fly apart, against the strongest pull. Safe 0.3..3
const float STARTLE_S         = 0.6f;     // s, how long a pick startles them for. Safe 0.1..2
const float STARTLE_PICK_DB   = 9.0f;     // dB, how sharp a jump in level counts as a pick. Safe 4..20
const float WAVE_DEPTH        = 0.8f;     // how far each voice fades as it turns. Safe 0..0.95
const float FORMED_AT         = 0.8f;     // LED_2 lights when they agree this much. Safe 0.5..0.95

// --- 5 Sections (SW1) ------------------------------------------------------------------------------------
const float SECTION_LOW_HZ    = 220.0f;   // Hz, the lowest part's band. Safe 100..400
const float SECTION_OCTAVES   = 0.65f;    // octaves from each part to the next. Safe 0.3..0.7
const float SECTION_Q         = 5.0f;     // how narrow each part is. Safe 1..8

// --- 7 Mix (KNOB_6) -----------------------------------------------------------------------------------------
const float FLOCK_DB          = 0.0f;     // dB, the flock against your dry level. Safe -6..+6

// --- 9 Output (KNOB_2) -----------------------------------------------------------------------------------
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
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap (Freeze), longer = hold (Scatter). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_VOICES = KNOB_1, K_LEVEL = KNOB_2, K_SYNC = KNOB_3, K_SPREAD = KNOB_4, K_RATE = KNOB_5, K_MIX = KNOB_6;
const int SW_SECTIONS = SWITCH_1, SW_STARTLE = SWITCH_2, SW_WAVES = SWITCH_3, SW_ARRIVAL = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int MAX_BLOCK = 64, HALF_BLOCK = MAX_BLOCK / 2;   // the audio block is 48, so the flock gets 24 samples at half rate
const int SECTIONS = 8;
const int BANK = 65536;                     // the flock's guitar: 2.7 s at 24 kHz, in the chip's fast memory
const int FREEZE_RING = 48000;              // 1 s, in the big memory
const int EARS = 11;                        // pitches the flock's loudness is checked at: 100 Hz and up in half octaves
float sample_rate = 48000.0f, flock_rate = 24000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;

float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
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

// 2 Freeze: the last second is always being recorded. Frozen, two read heads half a loop apart play it round and round,
//   fading over each other so there's no seam.
float DSY_SDRAM_BSS freeze_ring[FREEZE_RING];
struct Freeze {
  int write = 0, len = 48000, play = 0; float mix = 0.0f, mid = 0.0f, glide = 0.001f; bool was_on = false;
  void Init() {
    memset(freeze_ring, 0, sizeof(freeze_ring)); len = (int)fclamp(FREEZE_LOOP_MS * 0.001f * sample_rate, 64.0f, (float)FREEZE_RING);
    glide = CoefFromMs(FREEZE_FADE_MS, sample_rate);
  }
  float Process(float x, bool on) {
    if (on && !was_on) play = 0;
    was_on = on;
    if (!on) { freeze_ring[write] = x; if (++write == FREEZE_RING) write = 0; }
    mid += glide * ((on ? 1.0f : 0.0f) - mid); mix += glide * (mid - mix);
    if (mix < 1e-4f) return x;
    const int half = len / 2, p1 = play, p2 = p1 + half < len ? p1 + half : p1 + half - len, start = write + FREEZE_RING - len;
    const float w = 0.5f - 0.5f * cosf(TWO_PI_F * (float)p1 / (float)len);
    const float held = w * freeze_ring[(start + p1) % FREEZE_RING] + (1.0f - w) * freeze_ring[(start + p2) % FREEZE_RING];
    if (++play == len) play = 0;
    return x + mix * (held - x);
  }
};

// 3 / 6 Half rate and back: 8th-order Butterworth low-passes at 8 kHz either side of the flock
struct Steep {
  Biquad2 s[4];
  void Init(float hz) {
    const float q[4] = {0.5098f, 0.6013f, 0.9000f, 2.5629f}, w = TWO_PI_F * hz / sample_rate, c = cosf(w);
    for (int k = 0; k < 4; k++) {
      const float al = sinf(w) / (2.0f * q[k]), a0 = 1.0f + al; Biquad2 &b = s[k];
      b.b0 = b.b2 = (1.0f - c) * 0.5f / a0; b.b1 = (1.0f - c) / a0; b.a1 = -2.0f * c / a0; b.a2 = (1.0f - al) / a0;
    }
  }
  float Process(float x) { for (int k = 0; k < 4; k++) x = s[k].Process(x); return x; }
};

struct BandPass {                                            // state-variable, 0 dB at its centre, runs at the flock's rate
  float a1 = 1.0f, a2 = 0.0f, a3 = 0.0f, k = 1.0f, s1 = 0.0f, s2 = 0.0f;
  void Set(float hz, float q) { const float g = tanf(PI_F * fminf(hz, 0.45f * flock_rate) / flock_rate); k = 1.0f / q; a1 = 1.0f / (1.0f + g * (g + k)); a2 = g * a1; a3 = g * a2; }
  float Process(float x) {
    const float v3 = x - s2, v1 = a1 * s1 + a2 * v3, v2 = s2 + a2 * s1 + a3 * v3;
    s1 = 2.0f * v1 - s1; s2 = 2.0f * v2 - s2;
    return k * v1;
  }
};

// 4 Sine and cosine together, from a table: the chip's own are too slow to call for every voice in every block
float sine_table[1281];
void SineInit() { for (int i = 0; i <= 1280; i++) sine_table[i] = sinf(TWO_PI_F * (float)i / 1024.0f); }
inline void SinCos(float radians, float &s, float &c) {       // radians must not be negative
  const float p = radians * (1024.0f / TWO_PI_F); const int whole = (int)p, i = whole & 1023; const float f = p - (float)whole, *t = sine_table + i;
  s = t[0] + f * (t[1] - t[0]); c = t[256] + f * (t[257] - t[256]);
}

// 4 Startled by: a fast level jumping STARTLE_PICK_DB over a slow one
struct Picks {
  float fast = 0.0f, slow = 0.0f, startle = 0.0f, fa = 0.01f, sa = 0.0001f, fade = 0.999f, jump = 2.8f; bool armed = true;
  void Init() { fa = CoefFromMs(2.0f, sample_rate); sa = CoefFromMs(150.0f, sample_rate); fade = expf(-0.001f * block_ms / STARTLE_S); jump = DbToGain(STARTLE_PICK_DB); }
  void Push(float x) {
    const float a = fabsf(x); fast += fa * (a - fast); slow += sa * (a - slow);
    const bool pick = fast > slow * jump && fast > 0.01f;
    if (pick && armed) startle = 1.0f;
    armed = !pick;
  }
  void Fade() { startle *= fade; }                           // once a block
};

// 4 The flock
float flock_gain = 1.0f;
float bank[BANK];
struct Flock {
  float speed[VOICES], place[VOICES], size[VOICES], speed_mul[VOICES];                       // what each voice is like, 0-1
  float turn[VOICES], delay[VOICES], step[VOICES], gain[VOICES], gain_step[VOICES], old_delay[VOICES], fade[VOICES];
  float together = 0.0f, even = 1.0f, even_step = 0.0f, pile = 1.0f, last_spread = -1.0f, fade_step = 0.001f, flown = 1.0f;
  BandPass ear[EARS]; float heard[EARS], ear_w[EARS], ear_c = 0.001f, sum_pile = 0.0f, sum_heard = 0.0f; int ear_at = 0, ear_wait = 0;
  uint32_t w = 0;
  void Init() {                                              // deal a flock
    memset(bank, 0, sizeof(bank));
    for (int v = 0; v < VOICES; v++) {
      speed[v] = Random01(); place[v] = Random01(); size[v] = Random01(); turn[v] = TWO_PI_F * Random01();
      delay[v] = old_delay[v] = NEAREST_MS * 0.001f * flock_rate; fade[v] = 1.0f; step[v] = gain[v] = gain_step[v] = 0.0f; speed_mul[v] = 1.0f;
    }
    fade_step = 1.0f / (0.040f * flock_rate); ear_c = CoefFromMs(300.0f, flock_rate);
    for (int e = 0; e < EARS; e++) { const float hz = 100.0f * exp2f(0.5f * (float)e); ear[e].Set(hz, 2.8f); ear_w[e] = TWO_PI_F * hz / flock_rate; heard[e] = 0.0f; }
  }
  // Once a block: turn every voice a little, pulled toward the flock (or pushed away from it), and aim its delay.
  void Fly(int n, float voices, float sync, float spread, float rate_hz, float arrival_s, float scatter, float waves, bool jump) {
    float cs[VOICES], sn[VOICES], zr = 0.0f, zi = 0.0f, gs = 1e-9f; const int count = voices < (float)VOICES ? (int)ceilf(voices) : VOICES;
    for (int v = 0; v < count; v++) { SinCos(turn[v], sn[v], cs[v]); zr += gain[v] * cs[v]; zi += gain[v] * sn[v]; gs += gain[v]; }
    for (int v = count; v < VOICES; v++) SinCos(turn[v], sn[v], cs[v]);
    together = sqrtf(zr * zr + zi * zi) / gs;
    if (fabsf(spread - last_spread) > 0.0005f) { last_spread = spread; for (int v = 0; v < VOICES; v++) speed_mul[v] = exp2f(SPEED_OCTAVES * spread * (2.0f * speed[v] - 1.0f)); }
    const float dt = (float)n / flock_rate, w0 = TWO_PI_F * rate_hz, hi = exp2f(SPEED_OCTAVES * spread);
    const float strongest = SYNC_REACH * (2.0f * w0 * (hi - 1.0f / hi) / PI_F + 0.3f * w0);              // in multiples of the pull that just forms a flock
    const float pull = (sync * sync * (1.0f - scatter) - SCATTER_PUSH * scatter) * strongest, pr = pull * zr / gs, pi_ = pull * zi / gs;
    const float ms = 0.001f * flock_rate, inv = 1.0f / (float)n, far_ms = SPREAD_MS * spread, deep = Lerp(WOBBLE_MIN_MS, WOBBLE_MAX_MS, spread);
    float power = 0.0f;
    for (int v = 0; v < VOICES; v++) {
      const float move = dt * (w0 * speed_mul[v] + pi_ * cs[v] - pr * sn[v]), wob = sn[v] + move * cs[v];
      turn[v] += move; if (turn[v] > TWO_PI_F) turn[v] -= TWO_PI_F; else if (turn[v] < 0.0f) turn[v] += TWO_PI_F;
      const float aim = fclamp((NEAREST_MS + far_ms * place[v] + deep * (0.6f + 0.8f * size[v]) * wob) * ms + arrival_s * flock_rate * (float)v / (float)(VOICES - 1), 40.0f, (float)BANK - 100.0f);
      const float there = fclamp(voices - (float)v, 0.0f, 1.0f), g = there * (1.0f + WAVE_DEPTH * waves * wob);
      power += there * there;
      if (jump) { delay[v] = aim; gain[v] = g; continue; }
      if (fabsf(aim - delay[v]) > 8.0f * ms && fade[v] >= 1.0f) { old_delay[v] = delay[v]; delay[v] = aim; fade[v] = 0.0f; step[v] = 0.0f; }   // a big move: fade across
      else step[v] = fclamp(step[v] + 0.5f * ((aim - delay[v]) / (8.0f * (float)n) - step[v]), -0.25f, 0.25f);                               // a small one: glide
      gain_step[v] = (g - gain[v]) * inv;
    }
    flown = fmaxf(power, 1e-6f);
    if (jump) { pile = 1.0f; even = 1.0f / sqrtf(flown); return; }
    if (++ear_wait >= 3) { ear_wait = 0; Listen(count); }
    even_step = (1.0f / sqrtf(flown * pile) - even) * inv;
  }
  void Listen(int count) {                                   // 6 one pitch at a time: do the voices add up there, or cancel?
    float re = 0.0f, im = 0.0f, each = 1e-6f; const float wf = ear_w[ear_at], weight = heard[ear_at] + 1e-12f;
    for (int v = 0; v < count; v++) { float si, co; SinCos(wf * delay[v], si, co); re += gain[v] * co; im += gain[v] * si; each += gain[v] * gain[v]; }
    sum_pile += weight * (re * re + im * im) / each; sum_heard += weight;
    if (++ear_at < EARS) return;
    pile += 0.25f * (fclamp(sum_pile / sum_heard, 0.5f, (float)VOICES) - pile); sum_pile = sum_heard = 0.0f; ear_at = 0;
  }
  // n samples at half rate: every voice reads the bank at its own moving delay, into its section
  void Sing(const float *in, float part[SECTIONS][HALF_BLOCK], int n) {
    const uint32_t mask = (uint32_t)(BANK - 1), w0 = w;
    for (int i = 0; i < n; i++) bank[(w0 + (uint32_t)i) & mask] = in[i];
    w = (w0 + (uint32_t)n) & mask;
    for (int e = 0; e < EARS; e++) for (int i = 0; i < n; i++) { const float b = ear[e].Process(in[i]); heard[e] += ear_c * (b * b - heard[e]); }
    for (int v = 0; v < VOICES; v++) {
      float d = delay[v], g = gain[v]; const float ds = step[v], gs = gain_step[v];
      if (g > 1e-6f || gs > 0.0f) {
        float *out = part[v & (SECTIONS - 1)];
        if (fade[v] >= 1.0f) for (int i = 0; i < n; i++) {
          const int whole = (int)d; const float fr = d - (float)whole; const uint32_t a = w0 + (uint32_t)(i - whole);
          const float x = bank[a & mask], y = bank[(a - 1u) & mask];
          out[i] += g * (x + fr * (y - x)); d += ds; g += gs;
        } else for (int i = 0; i < n; i++) {                 // crossing from its old spot to the new one
          const int whole = (int)d, was = (int)old_delay[v]; const float fr = d - (float)whole, fo = old_delay[v] - (float)was;
          const uint32_t a = w0 + (uint32_t)(i - whole), b = w0 + (uint32_t)(i - was);
          const float x = bank[a & mask], y = bank[(a - 1u) & mask], p = bank[b & mask], q = bank[(b - 1u) & mask], f = fade[v] * fade[v] * (3.0f - 2.0f * fade[v]);
          out[i] += g * (f * (x + fr * (y - x)) + (1.0f - f) * (p + fo * (q - p))); d += ds; g += gs;
          fade[v] = fminf(1.0f, fade[v] + fade_step); old_delay[v] += ds;
        }
      } else { d += ds * (float)n; g += gs * (float)n; fade[v] = 1.0f; }
      delay[v] = d; gain[v] = fclamp(g, 0.0f, 2.0f);
    }
  }
};

// 5 Sections: each part narrows to its own band. The makeup keeps the level.
struct Parts {
  BandPass band[SECTIONS]; float amount = 0.0f;
  void Init() { for (int s = 0; s < SECTIONS; s++) band[s].Set(SECTION_LOW_HZ * exp2f(SECTION_OCTAVES * (float)s), SECTION_Q); }
  void Process(float part[SECTIONS][HALF_BLOCK], float *out, int n) {
    const float a = amount, b = 1.0f - a, makeup = 1.0f / sqrtf(b * b + 0.246f * a * b + 0.269f * a * a);
    memset(out, 0, sizeof(float) * (size_t)n);
    for (int s = 0; s < SECTIONS; s++) for (int i = 0; i < n; i++) out[i] += makeup * (b * part[s][i] + 2.0f * a * band[s].Process(part[s][i]));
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

Conditioner in_cond, out_cond;
SoftGate gate;
HeatBoost heat_boost;
Freeze freeze;
Steep half_down, half_up;
Picks picks;
Flock flock;
Parts parts;
OutputLimiter limiter;
TapHold fs_flock;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k)  { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float VoicesTarget(float k) { return 1.0f + (float)(VOICES - 1) * k * k; }
float RateTarget(float k)   { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }                         // Hz
float DryTarget(float k)    { return k > 0.999f ? 0.0f : cosf(0.5f * PI_F * k); }                                // equal power
float WetTarget(float k)    { return k < 0.001f ? 0.0f : flock_gain * sinf(0.5f * PI_F * k); }

float voices_k = 0.5f, level_k = 0.5f, sync_k = 0.5f, spread_k = 0.5f, rate_k = 0.5f, mix_k = 0.5f, arrival_k = 0.0f, waves_k = 0.0f, scatter_k = 0.0f;
float param_c = 0.1f, scatter_c = 0.1f, dry_g = 1.0f, wet_g = 0.0f, level_g = 1.0f, blink = 0.0f;
bool frozen = false, first = true;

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
  const int n = size > (size_t)MAX_BLOCK ? MAX_BLOCK : (int)size, half = n / 2; const float step = 1.0f / (float)n;
  static float dry_in[MAX_BLOCK], low[HALF_BLOCK], part[SECTIONS][HALF_BLOCK], sung[HALF_BLOCK];
  terrarium.Process();
  gate.Update();
  heat_boost.Update();
  fonepole(voices_k, KnobScaled(K_VOICES), param_c);
  fonepole(level_k, KnobScaled(K_LEVEL), param_c);
  fonepole(sync_k, KnobScaled(K_SYNC), param_c);
  fonepole(spread_k, KnobScaled(K_SPREAD), param_c);
  fonepole(rate_k, KnobScaled(K_RATE), param_c);
  fonepole(mix_k, KnobScaled(K_MIX), param_c);
  fonepole(waves_k, terrarium.Switch(SW_WAVES) ? 1.0f : 0.0f, param_c);
  fonepole(parts.amount, terrarium.Switch(SW_SECTIONS) ? 1.0f : 0.0f, param_c);
  arrival_k = terrarium.Switch(SW_ARRIVAL) ? ARRIVAL_S : 0.0f;              // the voices fade across by themselves
  fs_flock.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));               // tap = freeze, hold = scatter
  if (fs_flock.tapped) frozen = !frozen;
  fonepole(scatter_k, fs_flock.holding ? 1.0f : terrarium.Switch(SW_STARTLE) ? picks.startle : 0.0f, scatter_c);
  picks.Fade();

  // 0-3 the guitar
  for (int i = 0; i < n; i++) {
    const float x = gate.Process(in_cond.Process(in[0][i]));
    picks.Push(x);
    dry_in[i] = heat_boost.Process(x);
    const float y = half_down.Process(freeze.Process(dry_in[i], frozen));
    if (!(i & 1)) low[i >> 1] = y;
  }

  // 4-6 the flock
  flock.Fly(half, VoicesTarget(voices_k), sync_k, spread_k, RateTarget(rate_k), arrival_k, scatter_k, waves_k, first); first = false;
  memset(part, 0, sizeof(part));
  flock.Sing(low, part, half);
  parts.Process(part, sung, half);

  // 7-8 mix and out
  const float dry_step = (DryTarget(mix_k) - dry_g) * step, wet_step = (WetTarget(mix_k) - wet_g) * step, level_step = (LevelTarget(level_k) - level_g) * step;
  for (int i = 0; i < n; i++) {
    float z = 0.0f;
    if (!(i & 1)) { flock.even += flock.even_step; z = 2.0f * flock.even * sung[i >> 1]; }
    const float wet = half_up.Process(z);                                    // 6 back to full rate
    dry_g += dry_step; wet_g += wet_step; level_g += level_step;
    const float mixed = dry_g * dry_in[i] + wet_g * wet;                     // 7
    const float safe = limiter.Process(level_g * out_cond.Process(mixed));   // 8
    out[0][i] = terrarium.Output(in[0][i], safe);                            // bypass = untouched input
    out[1][i] = out[0][i];                                                   // mirrored
  }
  blink += 0.002f * block_ms; if (blink >= 1.0f) blink -= 1.0f;
  terrarium.SetLed(LED_2, frozen ? blink < 0.5f : flock.together > FORMED_AT && flock.flown > 2.0f);
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate(); flock_rate = 0.5f * sample_rate;
  const float block_rate = sample_rate / (float)DAISY.AudioBlockSize();
  block_ms = 1000.0f / block_rate;
  terrarium.Init();
  StartHardwareRandom();
  delay(2);                                          // let it gather a little noise before the flock is dealt
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  param_c = CoefFromMs(PARAM_GLIDE_MS, block_rate); scatter_c = CoefFromMs(40.0f, block_rate); flock_gain = DbToGain(FLOCK_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  voices_k = KnobScaled(K_VOICES); level_k = KnobScaled(K_LEVEL); sync_k = KnobScaled(K_SYNC);
  spread_k = KnobScaled(K_SPREAD); rate_k = KnobScaled(K_RATE); mix_k = KnobScaled(K_MIX);
  level_g = LevelTarget(level_k); dry_g = DryTarget(mix_k); wet_g = WetTarget(mix_k);
  SineInit(); gate.Init(); heat_boost.Init(); freeze.Init(); half_down.Init(8000.0f); half_up.Init(8000.0f); picks.Init(); flock.Init(); parts.Init(); limiter.Init();
  if (CPU_PRINT) Serial.begin(115200);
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
