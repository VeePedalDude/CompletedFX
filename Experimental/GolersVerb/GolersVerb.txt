// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// GOLERS VERB - a reverb that sees code
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Shine a laser on a wall and it breaks into speckle. Look at it long enough and some people swear there's writing in
// it. This is a reverb made of that speckle, and there is writing in it. It's what you played.
//
// CONTROLS
//   KNOB_1 (A1) Decay      0.3 s to 30 s, about 3 s at noon
//   KNOB_2 (A2) Level      output volume: CCW silent, noon unity, CW +12 dB of boost
//   KNOB_3 (A3) Surface    the wall: CCW glossy (fine sparkle), CW matte (big slow patches)
//   KNOB_4 (A4) Coherence  how much the wall breaks up the reverb: CCW smooth, CW full speckle
//   KNOB_5 (A5) Beam       where the code sits, 200 Hz to 6 kHz: CCW low and droning, CW high and glassy
//   KNOB_6 (A6) Mix        CCW dry, noon = dry with the reverb under it, CW = only the reverb
//   SWITCH_1 (D10) Rain      every flip: the next one, LED_2 blinks its number. 1 falling, 2 still, 3 rising, 4 downpour
//   SWITCH_2 (D9)  Shimmer   as the tail dies away it climbs an octave, then another
//   SWITCH_3 (D8)  Feedback  the code goes back into the reverb, and between notes it reads its own writing
//   SWITCH_4 (D7)  Sober     no code, just the reverb
//   FOOTSWITCH_1   bypass (LED_1)
//   FOOTSWITCH_2   tap = Freeze: the tail is held, the code keeps running, play over it. Tap again to let go
//                  hold = Breakthrough: code everywhere, all of it, until you let go
//   LED_2          flickers with the code as it's written; lit while frozen
//
//   Dig in and the code comes forward. Play softly and it stays down in the tail.
//   There's no control for which alphabet it writes in. The chip's own temperature decides.
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Heat boost] > dry > [7 Mix] > [8 Output, Level, limiter] > bypass > out
//          > [2 Note tracker, in loop()] > [5 The code: words, glyphs, rain] > [6 Tones] > back into [7 Mix]
//          > [3 Beam: spectral reverb, shimmer, freeze] > [4 Wall: speckle]              > back into [7 Mix]
//          [6 Tones] > [3 Beam] with Feedback on
//
// HOW IT WORKS
//   Beam. A long FFT holds the strength of every frequency, lets it fade, and plays it back with a new random phase
//   each time. Random phases adding up are what laser speckle is.
//   Wall. A simulated speckle pattern, smoothed random noise, brightens and darkens the tail.
//   Code. Each note you play is spelled in glyphs 5 columns wide and 7 rows high. Every lit pixel is a tone on a
//   harmonic of that note, so the writing is in tune with you. A glyph is only written where the speckle ahead already
//   looks something like it.
//   Alphabets. 1 katakana (note names), 2 hex and 3 binary (the note's number), 4 runes, 5 one nobody knows, dealt
//   fresh at each power-up. Look at the output in a spectrogram and you can read it.
//   Heat. The sensor's wobble picks the alphabet, and the chip's temperature runs the pre boost: a clean lift when
//   cold, louder, warmer and grittier as the pedal heats up.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 51,000 instructions per 1 ms block on
//     average, 90,000 in the busiest block (Stadium averages about 116,000). The note tracker runs in the time left over.
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead). The reverb comes in about 60 ms later, like a pre-delay.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
//
// Pitch tracking from the Console Guitar Synth, based on original by John Summers
// https://www.youtube.com/@johnsummers7121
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

// --- 2 Playing ----------------------------------------------------------------------------------
const float PICK_RATIO        = 1.4f;     // a peak this many times the last ones is a new pick. Safe 1.2..3
const float PICK_HOLDOFF_MS   = 70.0f;    // ms, the soonest the next pick can be. Safe 40..200

// --- 3 Beam (KNOB_1 Decay, SW2 Shimmer) ------------------------------------------------------------
const float DECAY_MIN_S       = 0.3f;     // s, Decay CCW. Safe 0.2..2
const float DECAY_MAX_S       = 30.0f;    // s, Decay CW. Safe 5..60
const float TOP_DECAY         = 3.0f;     // the very top dies this many times faster. Safe 1..6
const float SHIMMER           = 0.45f;    // share of what fades that comes back an octave up. Safe 0..0.8

// --- 4 Wall (KNOB_3 Surface) -------------------------------------------------------------------------
const float GRAIN_MIN_HZ      = 14.0f;    // Hz, the width of a speckle on a glossy wall. Safe 12..100
const float GRAIN_MAX_HZ      = 850.0f;   // Hz, and on a matte one. Safe 200..2000
const float GRAIN_MIN_MS      = 3.0f;     // ms, how long a speckle lasts, glossy. Safe 2..50
const float GRAIN_MAX_MS      = 260.0f;   // ms, and matte. Safe 60..1000

// --- 5 The code ------------------------------------------------------------------------------------------
const float DOSE              = 0.90f;    // share of the code that gets seen: 0.9 = nine glyphs in ten. Safe 0..1
const float COLUMN_MS         = 32.0f;    // ms a column of a glyph takes; a glyph is 5 and a space. Safe 10..100
const float LANE_HZ           = 1500.0f;  // Hz between the first, second and third note's writing. Safe 500..3000
const float BEAM_MIN_HZ       = 200.0f;   // Hz, Beam CCW. Safe 100..1000
const float BEAM_MAX_HZ       = 6000.0f;  // Hz, Beam CW. Safe 2000..7000
const float ALPHABET_S        = 9.0f;     // s, about how long it keeps an alphabet. The chip decides exactly. Safe 2..120

// --- 6 Tones -----------------------------------------------------------------------------------------------
const float CODE_DB           = -2.0f;    // dB, the code against the tail, at your usual picking strength. Safe -18..+6
const float CODE_DYNAMICS     = 1.5f;     // dB of code per dB you pick harder or softer than usual. Safe 0..3
const float CODE_MIN_DB       = -18.0f;   // dB, the furthest soft picking pushes it down. Safe -40..0
const float CODE_MAX_DB       = 9.0f;     // dB, the furthest hard picking brings it up. Safe 0..12
const float CODE_SOFTEN       = 0.5f;     // how much the high rows are turned down (0 = not at all). Safe 0..1.5
const float CELL_DIM_DB       = -7.0f;    // dB, the reverb steps back behind the writing. Safe -20..0
const float FEEDBACK          = 0.60f;    // SW3: how much code goes back into the reverb. Safe 0..1

// --- 7 Mix (KNOB_6) -----------------------------------------------------------------------------------
const float VERB_AT_NOON_DB   = -5.0f;    // dB, the reverb under your dry signal at noon. Safe -15..+3
const float VERB_FULL_DB      = 0.0f;     // dB, the reverb alone at CW. Safe -6..+6
const float WET_LOWCUT_HZ     = 90.0f;    // Hz, keeps the tail out of your low strings. Safe 40..300
const float DUCK_DB           = 3.0f;     // dB, the reverb steps back this far while you play. Safe 0..12
const float DUCK_ATTACK_MS    = 15.0f;    // ms. Safe 5..60
const float DUCK_RELEASE_MS   = 250.0f;   // ms. Safe 60..800

// --- FS2 Breakthrough -----------------------------------------------------------------------------------
const float BREAK_BOOST_DB    = 5.0f;     // dB, the code comes up this much. Safe 0..12
const float BREAK_SPEED       = 2.0f;     // and is written this many times faster. Safe 1..3
const float BREAK_IN_MS       = 150.0f;   // ms, swell in. Safe 20..1000
const float BREAK_OUT_MS      = 600.0f;   // ms, let go. Safe 50..3000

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
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap (Freeze), longer = hold (Breakthrough). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// --- 2 Tracker (leave these alone unless you know why) ---------------------------------------------------
#define POLY_VOICES        6
#define POLY_DEC           4        // 48 kHz -> 12 kHz
#define POLY_SR        12000.0f
#define POLY_LOG2N        11        // 2048 points: 171 ms window, 5.9 Hz bins
#define POLY_N           (1 << POLY_LOG2N)
#define POLY_HOP         100        // a new analysis every 8.3 ms
#define POLY_MIN_WIN     480        // samples of note needed before the first look (40 ms)
#define POLY_FMIN         60.5f     // lowest note: B1 (61.7 Hz) tracks, so drop D and 7-string tunings work;
                                    // mains hum at 60 Hz stays out
#define POLY_FMAX       1350.0f     // highest note
#define POLY_TOP_HZ     3500.0f     // highest partial looked at
#define POLY_LP_HZ      3000.0f     // band limit ahead of the decimator
#define POLY_HP_HZ        70.0f     // hum rejection
#define POLY_PEAKS        48
#define POLY_HARMS         8        // partials summed per candidate
#define POLY_PEAK_REL      0.03f    // ignore peaks under this share of the loudest
#define POLY_PEAK_ABS      0.0015f  // ...and under this level outright
#define POLY_NOTE_REL      0.20f    // a note needs this share of the strongest note
#define POLY_KEEP_REL      0.10f    // ...but a sounding voice holds on down to this
#define POLY_HARM_TOL      0.025f   // how far a partial may sit from h * f0
#define POLY_MATCH         1.045f   // a voice follows its note this far per frame
#define POLY_CONFIRM       2        // frames a new note must last before it sounds
#define POLY_RELEASE       4        // frames a voice outlives its note
#define POLY_WEIGHT_MIN    0.5f     // quietest a weak note's voice is set
#define POLY_SETTLE      1024       // samples (85 ms) after a pick before a sounding voice's pitch is updated:
                                    // a short window reads the pitch coarsely, and the voice would wobble
#define POLY_WOB_SLOW       0.008f
#define POLY_WOB_AVG        0.020f

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_DECAY = KNOB_1, K_LEVEL = KNOB_2, K_SURFACE = KNOB_3, K_COHERENCE = KNOB_4, K_BEAM = KNOB_5, K_MIX = KNOB_6;
const int SW_RAIN = SWITCH_1, SW_SHIMMER = SWITCH_2, SW_FEEDBACK = SWITCH_3, SW_SOBER = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int FFT_SIZE = 4096, HALF = FFT_SIZE / 2, BINS = HALF + 1;   // 85 ms frames, 11.7 Hz bins
const int FFT_PASSES = 11;                  // HALF = 2^11
const int HOP = 1024;                       // a new frame every 21 ms
const int FRAME_STAGES = 16;                // a frame's work is spread over this many blocks (must fit inside one HOP)
const int TOP_BIN = 1024;                   // the reverb lives below this (12 kHz)
const int RING = 8192;                      // in and out, 171 ms
const int FIELD_FRAMES = 12;                // the speckle is made this many frames ahead, so the code can read it first
const int MAX_BLOCK = 64;                   // the audio block is 48
const int GLYPH_W = 5, GLYPH_H = 7;         // columns (time), rows (pitch)
const int LANES = 6, NOTE_LANES = 3;        // all six only write in a Breakthrough
float sample_rate = 48000.0f, block_ms = 1.0f, hop_ms = 21.333f, bin_hz = 11.71875f;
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

// Chip heat: the processor's built-in temperature sensor. chip_c = the temperature (drives the heat boost),
//   raw_c and raw_bits = the last reading, wobble and all (pick the alphabet).
struct ChipHeat {
  volatile float raw_c = 0.0f, chip_c = 0.5f * (HEAT_COLD_C + HEAT_HOT_C);   // halfway until the first reading
  volatile uint32_t readings = 0, raw_bits = 0; float smooth_c = 0.0f; bool started = false; uint32_t last = 0;
  void Poll() {                                      // from loop(), 10 times a second
    if (millis() - last < 100) return;
    last = millis();
    readings = readings + 1;
#if defined(ATEMP) && defined(TEMPSENSOR_CAL1_ADDR)
    analogReadResolution(16);                        // the sensor moves 2 mV per degree: 10 bits can't see that
    const float raw = (float)analogRead(ATEMP);
    analogReadResolution(10);                        // what the knobs expect
    const float cal1 = (float)*TEMPSENSOR_CAL1_ADDR, cal2 = (float)*TEMPSENSOR_CAL2_ADDR;
    if (raw < 1.0f || cal2 <= cal1) return;
    const float c = (float)TEMPSENSOR_CAL1_TEMP + (raw - cal1) * (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1);
    if (!started) { started = true; smooth_c = c; }
    raw_c = c; raw_bits = (uint32_t)raw;
    smooth_c += 0.04f * (c - smooth_c);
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

// 2 THE TRACKER: the analysis runs in loop(), never in the audio callback
float             poly_ring[POLY_N];
volatile int      poly_wpos  = 0;
volatile uint32_t poly_count = 0;      // decimated samples written so far
volatile uint32_t poly_onset = 0;      // poly_count when the gate last opened
volatile bool     poly_gate  = false;
float    poly_re[POLY_N], poly_im[POLY_N];
float    poly_cos[POLY_N / 2], poly_sin[POLY_N / 2];
uint16_t poly_rev[POLY_N];
float    poly_a_hp = 0.0f, poly_b_lp = 1.0f;

// Published to the audio callback.
volatile float poly_freq[POLY_VOICES];
volatile float poly_weight[POLY_VOICES];
volatile bool  poly_on[POLY_VOICES];

volatile float poly_wob[POLY_VOICES];      // cents the tracker's own estimate is moving by, per voice
float    poly_fslow[POLY_VOICES];          // its slow average, to measure that against
int   poly_miss[POLY_VOICES];
float poly_pend_f[POLY_VOICES];
int   poly_pend_n[POLY_VOICES];
bool  poly_pend_seen[POLY_VOICES];

void PolyClear() {
    for (int v = 0; v < POLY_VOICES; v++) {
        poly_on[v] = false; poly_freq[v] = 110.0f; poly_weight[v] = 1.0f;
        poly_miss[v] = 0; poly_pend_n[v] = 0; poly_pend_f[v] = 0.0f;
        poly_wob[v] = 0.0f; poly_fslow[v] = 0.0f;
    }
}

void PolyInit(float sr) {
    for (int i = 0; i < POLY_N; i++) {
        poly_ring[i] = 0.0f;
        int r = 0;
        for (int b = 0; b < POLY_LOG2N; b++) if (i & (1 << b)) r |= 1 << (POLY_LOG2N - 1 - b);
        poly_rev[i] = (uint16_t)r;
    }
    for (int i = 0; i < POLY_N / 2; i++) {
        poly_cos[i] = cosf(2.0f * PI_F * (float)i / (float)POLY_N);
        poly_sin[i] = sinf(2.0f * PI_F * (float)i / (float)POLY_N);
    }
    poly_a_hp = expf(-2.0f * PI_F * POLY_HP_HZ / sr);
    poly_b_lp = 1.0f - expf(-2.0f * PI_F * POLY_LP_HZ / sr);
    PolyClear();
}

// In place, input already in bit-reversed order.
static void PolyFFT() {
    for (int len = 2, step = POLY_N / 2; len <= POLY_N; len <<= 1, step >>= 1) {
        int half = len >> 1;
        for (int i = 0; i < POLY_N; i += len) {
            for (int j = 0, k = 0; j < half; j++, k += step) {
                float wr = poly_cos[k], wi = -poly_sin[k];
                int a = i + j, b = a + half;
                float vr = poly_re[b] * wr - poly_im[b] * wi;
                float vi = poly_re[b] * wi + poly_im[b] * wr;
                poly_re[b] = poly_re[a] - vr; poly_im[b] = poly_im[a] - vi;
                poly_re[a] += vr;             poly_im[a] += vi;
            }
        }
    }
}

// Nearest peak to f, or -1. Peaks are in ascending order.
static int PolyFind(const float* pf, int np, float f) {
    float tol = f * POLY_HARM_TOL;
    const float bin = POLY_SR / (float)POLY_N;
    if (tol < bin) tol = bin;
    int best = -1; float bd = tol;
    for (int i = 0; i < np; i++) {
        if (pf[i] < f - tol) continue;
        if (pf[i] > f + tol) break;
        float d = fabsf(pf[i] - f);
        if (d <= bd) { bd = d; best = i; }
    }
    return best;
}

void PolyAnalyse() {
    static uint32_t last = 0;
    uint32_t c = poly_count;
    if ((uint32_t)(c - last) < POLY_HOP) return;
    last = c;

    if (!poly_gate) { PolyClear(); return; }

    // Only look at what has been played since the gate opened, so the tail
    // of the last chord cannot be read as part of this one.
    uint32_t since = c - poly_onset;
    if (since < POLY_MIN_WIN) return;
    int valid = (since > (uint32_t)POLY_N) ? POLY_N : (int)since;

    // Hann over the valid stretch, generated by rotation.
    int   start = poly_wpos;
    int   skip  = POLY_N - valid;
    float ang = 2.0f * PI_F / (float)valid;
    float cd = cosf(ang), sd = sinf(ang), cr = 1.0f, sr_ = 0.0f;
    for (int i = 0; i < POLY_N; i++) {
        float v = 0.0f;
        if (i >= skip) {
            v = poly_ring[(start + i) & (POLY_N - 1)] * (0.5f - 0.5f * cr);
            float t = cr * cd - sr_ * sd; sr_ = sr_ * cd + cr * sd; cr = t;
        }
        poly_re[poly_rev[i]] = v;
        poly_im[i] = 0.0f;
    }
    PolyFFT();

    const float bin  = POLY_SR / (float)POLY_N;
    const int   k_lo = (int)(0.9f * POLY_FMIN / bin);     // look for peaks from just under the lowest note
    const int   k_hi = (int)(POLY_TOP_HZ / bin);
    const float norm = 4.0f / (float)valid;
    float mx = 0.0f;
    for (int k = 0; k <= k_hi + 1; k++) {
        float m = sqrtf(poly_re[k] * poly_re[k] + poly_im[k] * poly_im[k]) * norm;
        poly_re[k] = m;
        if (k >= k_lo && m > mx) mx = m;
    }
    float thr = mx * POLY_PEAK_REL;
    if (thr < POLY_PEAK_ABS) thr = POLY_PEAK_ABS;

    // Peaks, interpolated on the log magnitude.
    float pf[POLY_PEAKS], ps[POLY_PEAKS];
    int   np = 0;
    for (int k = (k_lo < 1 ? 1 : k_lo); k <= k_hi && np < POLY_PEAKS; k++) {
        float m = poly_re[k];
        if (m < thr || m <= poly_re[k - 1] || m < poly_re[k + 1]) continue;
        float al = logf(poly_re[k - 1] + 1e-12f), be = logf(m), ga = logf(poly_re[k + 1] + 1e-12f);
        float den = al - 2.0f * be + ga;
        float p = (den != 0.0f) ? 0.5f * (al - ga) / den : 0.0f;
        if (p >  0.5f) p =  0.5f;
        if (p < -0.5f) p = -0.5f;
        pf[np] = ((float)k + p) * bin;
        ps[np] = sqrtf(m);            // compressed, so weak strings still count
        np++;
    }

    // Take the candidate whose partials add up to the most, strike its
    // partials out, and go again. A flat sum means the lower of two octave
    // candidates always wins.
    float nf[POLY_VOICES] = { 0 }, ns[POLY_VOICES] = { 0 };
    int   nn = 0;
    while (nn < POLY_VOICES) {
        int best = -1; float bs = 0.0f;
        for (int cnd = 0; cnd < np; cnd++) {
            if (ps[cnd] <= 0.0f || pf[cnd] < POLY_FMIN) continue;
            if (pf[cnd] > POLY_FMAX) break;
            float sum = 0.0f;
            for (int h = 1; h <= POLY_HARMS; h++) {
                float fh = pf[cnd] * (float)h;
                if (fh > POLY_TOP_HZ) break;
                int ix = PolyFind(pf, np, fh);
                if (ix >= 0) sum += ps[ix];
            }
            if (sum > bs) { bs = sum; best = cnd; }
        }
        if (best < 0) break;
        if (nn > 0 && bs < POLY_KEEP_REL * ns[0]) break;
        if (nn > 0 && bs < POLY_NOTE_REL * ns[0]) {
            // Too weak to start a voice, but enough to keep one that is
            // already sounding. Stops a quiet string flickering in and out.
            bool held = false;
            for (int v = 0; v < POLY_VOICES && !held; v++) {
                if (!poly_on[v]) continue;
                float fv = poly_freq[v];
                float r  = pf[best] > fv ? pf[best] / fv : fv / pf[best];
                if (r < POLY_MATCH) held = true;
            }
            if (!held) { ps[best] = 0.0f; continue; }
        }

        // Pitch from the first three partials; the fundamental alone is coarse
        // down low.
        float f0 = pf[best], fw = 0.0f, fa = 0.0f;
        for (int h = 1; h <= 3; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0 && ps[ix] > 0.0f) { fa += ps[ix] * pf[ix] / (float)h; fw += ps[ix]; }
        }
        nf[nn] = (fw > 0.0f) ? fa / fw : f0;
        ns[nn] = bs;
        nn++;
        for (int h = 1; f0 * (float)h <= POLY_TOP_HZ; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0) ps[ix] = 0.0f;
        }
    }

    // Hand the notes to the voices.
    bool used[POLY_VOICES];
    for (int n = 0; n < POLY_VOICES; n++) { used[n] = false; poly_pend_seen[n] = false; }

    for (int v = 0; v < POLY_VOICES; v++) {
        if (!poly_on[v]) continue;
        float fv = poly_freq[v];
        int hit = -1; float bd = POLY_MATCH;
        for (int n = 0; n < nn; n++) {
            if (used[n]) continue;
            float r = nf[n] > fv ? nf[n] / fv : fv / nf[n];
            if (r < bd) { bd = r; hit = n; }
        }
        if (hit >= 0) {
            used[hit] = true;
            float w = ns[hit] / ns[0];
            if (valid >= POLY_SETTLE) poly_freq[v] = nf[hit];
            // How far this frame's estimate sits from its own slow average: the wobble
            // the voice has to live with. Read in the callback to size its movement.
            const float lf = logf(nf[hit]) * 1.442695f;
            poly_fslow[v] += POLY_WOB_SLOW * (lf - poly_fslow[v]);
            const float dev = fabsf(1200.0f * (lf - poly_fslow[v]));
            poly_wob[v] += POLY_WOB_AVG * (dev - poly_wob[v]);
            poly_weight[v] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
            poly_miss[v]   = 0;
        } else {
            // A voice sitting on a partial of a note that has just resolved
            // underneath it was never a note: drop it now, not after the hold.
            bool partial = false;
            for (int n = 0; n < nn && !partial; n++) {
                float r = fv / nf[n];
                int   h = (int)(r + 0.5f);
                if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < POLY_HARM_TOL * (float)h) partial = true;
            }
            if (partial || ++poly_miss[v] > POLY_RELEASE) poly_on[v] = false;
        }
    }

    for (int n = 0; n < nn; n++) {
        if (used[n]) continue;
        // A partial of a lower note found this frame (often the 2nd or 3rd,
        // read a little off in a short window) is not a new note.
        bool partial = false;
        for (int m = 0; m < nn && !partial; m++) {
            if (m == n || nf[m] >= nf[n]) continue;
            float r = nf[n] / nf[m];
            int   h = (int)(r + 0.5f);
            float tol = POLY_HARM_TOL * (float)h + 0.5f * POLY_SR / (float)valid / nf[m];
            if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < tol) partial = true;
        }
        if (partial) continue;
        int slot = -1, empty = -1;
        for (int q = 0; q < POLY_VOICES; q++) {
            if (poly_pend_n[q] == 0) { if (empty < 0) empty = q; continue; }
            float r = nf[n] > poly_pend_f[q] ? nf[n] / poly_pend_f[q] : poly_pend_f[q] / nf[n];
            if (r < POLY_MATCH && !poly_pend_seen[q]) { slot = q; break; }
        }
        if (slot < 0) {
            if (empty < 0) continue;
            slot = empty; poly_pend_n[slot] = 0;
        }
        poly_pend_f[slot] = nf[n];
        poly_pend_seen[slot] = true;
        if (++poly_pend_n[slot] >= POLY_CONFIRM) {
            int pick = -1;
            for (int q = 0; q < POLY_VOICES && pick < 0; q++) if (!poly_on[q]) pick = q;
            if (pick >= 0) {
                float w = ns[n] / ns[0];
                poly_freq[pick]   = nf[n];
                poly_wob[pick]    = 0.0f;
                poly_fslow[pick]  = logf(nf[n]) * 1.442695f;
                poly_weight[pick] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
                poly_miss[pick]   = 0;
                poly_on[pick]     = true;
            }
            poly_pend_n[slot] = 0;
        }
    }
    for (int q = 0; q < POLY_VOICES; q++)
        if (!poly_pend_seen[q]) poly_pend_n[q] = 0;
}

// 2 Tracker feed: hum cut, band limit, every 4th sample. Also the gate, the pick detector, and how hard you pick.
struct Listener {
  float env = 0.0f, top = 0.0f, older = 0.0f, recent_tops[12] = {0}, hx1 = 0.0f, hy1 = 0.0f, hx2 = 0.0f, hy2 = 0.0f, l1 = 0.0f, l2 = 0.0f;
  float att = 0.02f, rel = 0.0002f, older_keep = 0.98f;
  int holdoff = 0, holdoff_len = 70, dec = 0, at = 0; bool open = false;
  float pick_top = 0.0f, usual_db = 0.0f, effort_db = 0.0f, tops[64] = {0}; int pick_left = 0, top_at = 0, quiet = 0; bool know_usual = false;   // dB over your usual pick
  void Init() {
    att = CoefFromMs(1.0f, sample_rate); rel = CoefFromMs(120.0f, sample_rate);
    older_keep = 1.0f - CoefFromMs(80.0f, 1000.0f / block_ms); holdoff_len = (int)(PICK_HOLDOFF_MS / block_ms);
  }
  void Push(float x) {
    const float a = fabsf(x);
    env += (a > env ? att : rel) * (a - env);
    const bool was = open;
    open = open ? env > 0.010f : env > 0.020f;
    const float h1 = poly_a_hp * (hy1 + x - hx1); hx1 = x; hy1 = h1;
    const float h2 = poly_a_hp * (hy2 + h1 - hx2); hx2 = h1; hy2 = h2;
    l1 += poly_b_lp * (h2 - l1); l2 += poly_b_lp * (l1 - l2);
    if (open && !was) poly_onset = poly_count;
    if (++dec >= POLY_DEC) {
      dec = 0; const int w = poly_wpos; poly_ring[w] = l2; poly_wpos = (w + 1) & (POLY_N - 1); poly_count = poly_count + 1;
    }
    poly_gate = open;
    top = fmaxf(top, a);
  }
  void FindPick() {                                          // once a block: are the last 12 ms louder than everything before them?
    if (pick_left > 0) {                                     // the 30 ms after a pick: how hard was it?
      pick_top = fmaxf(pick_top, top);
      if (--pick_left == 0) {
        const float db = 20.0f * log10f(pick_top + 1e-6f);
        if (!know_usual) { know_usual = true; usual_db = db; }
        effort_db = db - usual_db;
        usual_db += 0.12f * effort_db;                       // "usual" is about your last 8 picks
      }
    }
    older = fmaxf(older * older_keep, recent_tops[at]);
    recent_tops[at] = top; at = (at + 1) % 12; top = 0.0f;
    float now_top = 0.0f; for (int i = 0; i < 12; i++) now_top = fmaxf(now_top, recent_tops[i]);
    float dip = now_top; for (int i = 0; i < 64; i++) dip = fminf(dip, tops[i]);              // a soft pick after a loud one only shows as a
    tops[top_at] = now_top; top_at = (top_at + 1) & 63;                                          // rise out of the last 60 ms's lowest point
    if (quiet > 0) quiet--;
    else if (now_top > PICK_RATIO * dip + 0.004f) { quiet = holdoff_len; pick_top = now_top; pick_left = (int)(30.0f / block_ms); }
    if (holdoff > 0) holdoff--;
    else if (now_top > PICK_RATIO * older + 0.015f) { holdoff = holdoff_len; poly_onset = poly_count; }
  }
};

// 3 FFT: a real-input FFT built on a half-size complex radix-2, cut into steps so no block has to do a whole one.
struct RealFft {
  float c_m[HALF / 2], s_m[HALF / 2], c_n[HALF + 1], s_n[HALF + 1], zr[HALF], zi[HALF];
  uint16_t rev[HALF];
  void Init() {
    for (int k = 0; k < HALF / 2; k++) { c_m[k] = cosf(TWO_PI_F * k / HALF); s_m[k] = sinf(TWO_PI_F * k / HALF); }
    for (int k = 0; k <= HALF; k++) { c_n[k] = cosf(TWO_PI_F * k / FFT_SIZE); s_n[k] = sinf(TWO_PI_F * k / FFT_SIZE); }
    for (int i = 0; i < HALF; i++) {
      int r = 0;
      for (int b = 1, v = i; b < HALF; b <<= 1, v >>= 1) r = (r << 1) | (v & 1);
      rev[i] = (uint16_t)r;
    }
  }
  void Passes(int from, int to) {                            // in place on zr/zi, which are loaded in bit-reversed order
    for (int p = from; p < to; p++) {
      const int half = 1 << p, len = half << 1, step = HALF / len;
      if (p == 0) {                                          // first pass: the twiddle is 1
        for (int i = 0; i < HALF; i += 2) {
          const float ar = zr[i], ai = zi[i], br = zr[i + 1], bi = zi[i + 1];
          zr[i] = ar + br; zi[i] = ai + bi; zr[i + 1] = ar - br; zi[i + 1] = ai - bi;
        }
        continue;
      }
      for (int a0 = 0; a0 < HALF; a0 += len) {
        float *ar = zr + a0, *ai = zi + a0, *br = ar + half, *bi = ai + half;
        for (int k = 0, t = 0; k < half; k++, t += step) {
          const float wr = c_m[t], wi = -s_m[t], xr = br[k], xi = bi[k], yr = ar[k], yi = ai[k];
          const float tr = xr * wr - xi * wi, ti = xr * wi + xi * wr;
          ar[k] = yr + tr; ai[k] = yi + ti; br[k] = yr - tr; bi[k] = yi - ti;
        }
      }
    }
  }
  float Power(int k) const {                                 // after a forward transform: bin k's strength
    const int a = k & (HALF - 1), b = (HALF - k) & (HALF - 1);
    const float er = 0.5f * (zr[a] + zr[b]), ei = 0.5f * (zi[a] - zi[b]), dr = 0.5f * (zr[a] - zr[b]), di = 0.5f * (zi[a] + zi[b]);
    const float re = er + c_n[k] * di - s_n[k] * dr, im = ei - c_n[k] * dr - s_n[k] * di;
    return re * re + im * im;
  }
  void LoadInverse(const float *re, const float *im, int top) {   // bins 0..top (the rest are 0)
    for (int k = 0; k < HALF; k++) {
      const int b = HALF - k;
      const float kr = k <= top ? re[k] : 0.0f, ki = k <= top ? im[k] : 0.0f, mr = b <= top ? re[b] : 0.0f, mi = b <= top ? im[b] : 0.0f;
      const float er = 0.5f * (kr + mr), ei = 0.5f * (ki - mi), dr = 0.5f * (kr - mr), di = 0.5f * (ki + mi);
      const float orr = dr * c_n[k] - di * s_n[k], oi = dr * s_n[k] + di * c_n[k];
      const int r = rev[k]; zr[r] = er - oi; zi[r] = -(ei + orr);
    }
  }
};

// 3 / 4 Grain noise: a quick random source of its own, reseeded from the chip's electrical noise for every frame
struct GrainNoise {
  uint32_t s = 1u;
  void Seed() { s = RandomBits() | 1u; }
  uint32_t Next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  float Gauss() {                                            // four bytes added up: near enough to a bell curve, spread 1
    const uint32_t u = Next();
    return ((float)((u & 255u) + ((u >> 8) & 255u) + ((u >> 16) & 255u) + (u >> 24)) - 510.0f) * (1.0f / 147.8f);
  }
};

// 4 The wall: a speckle pattern made a few frames ahead of the reverb. Its brightness averages 1.
struct Wall {
  float real_part[TOP_BIN + 1], imag_part[TOP_BIN + 1], made[TOP_BIN + 1], light[FIELD_FRAMES][TOP_BIN + 1];
  int now = 0; float a = 0.5f, stay = 0.0f, norm = 1.0f;
  void Aim(float surface) {                                  // glossy to matte: the grain gets wider and lasts longer
    const float width = GRAIN_MIN_HZ * powf(GRAIN_MAX_HZ / GRAIN_MIN_HZ, surface) / bin_hz;
    a = expf(-1.0f / width); stay = expf(-hop_ms / (GRAIN_MIN_MS * powf(GRAIN_MAX_MS / GRAIN_MIN_MS, surface)));
    const float q = (1.0f - a) / (1.0f + a); norm = sqrtf(1.0f - stay * stay) / sqrtf(q * q * (1.0f + a * a) / (1.0f - a * a));
  }
  void Make(float *part, GrainNoise &g) {                    // noise, smoothed across pitch both ways, and over time
    const float b = 1.0f - a; float y = 0.0f;
    for (int k = 0; k <= TOP_BIN; k++) made[k] = g.Gauss();
    for (int k = TOP_BIN - 1; k > TOP_BIN - 400; k--) y = a * y + b * made[k];                  // run in, so the edges aren't dark
    for (int k = 0; k <= TOP_BIN; k++) { y = a * y + b * made[k]; made[k] = y; }
    for (int k = 0; k < 400; k++) y = a * y + b * made[k];
    for (int k = TOP_BIN; k >= 0; k--) { y = a * y + b * made[k]; part[k] = stay * part[k] + norm * y; }
  }
  void Finish(int slot) { for (int k = 0; k <= TOP_BIN; k++) light[slot][k] = 0.5f * (real_part[k] * real_part[k] + imag_part[k] * imag_part[k]); }
  int Ahead(int frames) const { return (now + frames) % FIELD_FRAMES; }
  void Init(GrainNoise &g) {
    memset(real_part, 0, sizeof(real_part)); memset(imag_part, 0, sizeof(imag_part)); Aim(0.5f);
    for (int f = 0; f < 3 * FIELD_FRAMES; f++) { Make(real_part, g); Make(imag_part, g); Finish(f % FIELD_FRAMES); }
  }
};

// 3 The beam: the spectral reverb. One share of a frame's work per audio block.
struct Beam {
  float in_ring[RING], out_ring[RING], window[FFT_SIZE], held[TOP_BIN + 1], keep[TOP_BIN + 1], take[TOP_BIN + 1], dim[TOP_BIN + 1], re[TOP_BIN + 1], im[TOP_BIN + 1], sine[1024];
  uint32_t now = 0, frame_end = 0, write_at = 0; int hop_count = 0, stage = 0, ahead = 768; bool due = false, awake = false;
  float last_decay = -1.0f, decay_s = 3.0f, surface = 0.5f, coherence = 0.5f; bool frozen = false, shimmer = false;
  RealFft fft; GrainNoise grain;
  void Init(int block) {
    ahead = FRAME_STAGES * block; fft.Init();
    memset(in_ring, 0, sizeof(in_ring)); memset(out_ring, 0, sizeof(out_ring)); memset(held, 0, sizeof(held));
    for (int i = 0; i < FFT_SIZE; i++) window[i] = 0.5f - 0.5f * cosf(TWO_PI_F * (float)i / (float)FFT_SIZE);
    for (int i = 0; i < 1024; i++) sine[i] = sinf(TWO_PI_F * (float)i / 1024.0f);
    for (int k = 0; k <= TOP_BIN; k++) { dim[k] = 1.0f; re[k] = im[k] = 0.0f; }
  }
  float Push(float x) {                                      // one sample in, one sample of reverb out
    const uint32_t i = now & (uint32_t)(RING - 1);
    in_ring[i] = x; const float y = out_ring[i]; out_ring[i] = 0.0f; now++;
    if (++hop_count == HOP) { hop_count = 0; frame_end = now; write_at = now + (uint32_t)ahead; due = true; }
    return y;
  }
  void Hold() {
    if (fabsf(decay_s - last_decay) > 0.005f * decay_s) {    // how much of each bin is left after one frame
      last_decay = decay_s; const float per_hop = -13.8155f * hop_ms * 0.001f / decay_s;
      float g = expf(per_hop); const float step = expf(per_hop * (TOP_DECAY - 1.0f) * bin_hz / 20000.0f);
      for (int k = 0; k <= TOP_BIN; k++) { keep[k] = g; take[k] = powf(1.0f - g, 0.6f); g *= step; }
    }
    float sum = 0.0f;
    if (!frozen) {
      if (shimmer) for (int k = TOP_BIN; k > 10; k--) {      // what fades comes back an octave up (two bins for every one)
        const int lo = k >> 1, hi = (k + 1) >> 1;
        held[k] += 0.25f * SHIMMER * (held[lo] * (1.0f - keep[lo]) + held[hi] * (1.0f - keep[hi]));
      }
      for (int k = 1; k <= TOP_BIN; k++) held[k] = keep[k] * held[k] + take[k] * fft.Power(k) + 1e-20f;
    }
    for (int k = 1; k <= TOP_BIN; k++) sum += held[k];
    awake = sum > 1e-6f;
  }
  void Replay(const float *light) {                          // the tail, through the wall, with fresh random phase
    re[0] = im[0] = 0.0f;
    for (int k = 1; k <= TOP_BIN; k++) {
      const float a = awake ? sqrtf(held[k] * dim[k] * (1.0f + coherence * (light[k] - 1.0f))) : 0.0f; const uint32_t p = grain.Next() >> 22;
      re[k] = a * sine[(p + 256u) & 1023u]; im[k] = a * sine[p];
    }
  }
  void Work(Wall &wall) {                                    // once a block
    if (due) { due = false; stage = 1; }
    switch (stage) {
      case 0: return;
      case 1: for (int i = 0; i < HALF; i++) {               // the last 85 ms, windowed
                const uint32_t p = frame_end - (uint32_t)FFT_SIZE + 2u * (uint32_t)i; const int r = fft.rev[i];
                fft.zr[r] = in_ring[p & (RING - 1)] * window[2 * i]; fft.zi[r] = in_ring[(p + 1u) & (RING - 1)] * window[2 * i + 1];
              } break;
      case 2: fft.Passes(0, 3); break;
      case 3: fft.Passes(3, 6); break;
      case 4: fft.Passes(6, 9); break;
      case 5: fft.Passes(9, FFT_PASSES); break;
      case 6: Hold(); break;
      case 7: grain.Seed(); wall.Aim(surface); wall.Make(wall.real_part, grain); break;
      case 8: wall.Make(wall.imag_part, grain); break;
      case 9: wall.Finish(wall.now); wall.now = wall.Ahead(1); break;      // the oldest frame makes room for the newest
      case 10: Replay(wall.light[wall.now]); break;
      case 11: fft.LoadInverse(re, im, TOP_BIN); break;
      case 12: fft.Passes(0, 3); break;
      case 13: fft.Passes(3, 6); break;
      case 14: fft.Passes(6, 9); break;
      case 15: fft.Passes(9, FFT_PASSES); break;
      case 16: { const float scale = 1.0f / (float)HALF;
                 for (int i = 0; i < HALF; i++) {
                   const uint32_t p = write_at + 2u * (uint32_t)i;
                   out_ring[p & (RING - 1)] += fft.zr[i] * window[2 * i] * scale; out_ring[(p + 1u) & (RING - 1)] -= fft.zi[i] * window[2 * i + 1] * scale;
                 } } break;
    }
    stage = stage < FRAME_STAGES ? stage + 1 : 0;
  }
};

// 5 The alphabets. Rows top to bottom; in each, bit 4 is the first column.
const uint8_t GLYPH_DIGIT[16][GLYPH_H] = {                   // 0-9, A-F
  {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}, {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}, {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F},
  {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E}, {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}, {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},
  {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}, {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}, {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E},
  {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}, {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}, {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E},
  {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}, {0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C}, {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F},
  {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}};
const uint8_t GLYPH_KATA[12][GLYPH_H] = {                    // C to B: ha, e, ni, ko, ho, he, yo, to, yu, i, hi, ro (the naturals are the note names)
  {0x00, 0x0A, 0x0A, 0x09, 0x11, 0x11, 0x11}, {0x00, 0x1F, 0x04, 0x04, 0x04, 0x1F, 0x00}, {0x00, 0x0E, 0x00, 0x00, 0x00, 0x1F, 0x00},
  {0x00, 0x1F, 0x01, 0x01, 0x01, 0x1F, 0x00}, {0x04, 0x1F, 0x04, 0x15, 0x15, 0x04, 0x0C}, {0x00, 0x08, 0x14, 0x02, 0x01, 0x00, 0x00},
  {0x1F, 0x01, 0x1F, 0x01, 0x01, 0x1F, 0x00}, {0x08, 0x08, 0x0C, 0x0A, 0x08, 0x08, 0x08}, {0x00, 0x1E, 0x02, 0x02, 0x02, 0x1F, 0x00},
  {0x01, 0x02, 0x04, 0x0C, 0x14, 0x04, 0x04}, {0x10, 0x12, 0x1C, 0x10, 0x10, 0x10, 0x0F}, {0x00, 0x1F, 0x11, 0x11, 0x11, 0x1F, 0x00}};
const uint8_t GLYPH_RUNE[12][GLYPH_H] = {                    // C to B: fehu, uruz, thurisaz, ansuz, raido, kaunan, gebo, hagalaz, naudiz, isaz, tiwaz, othala
  {0x12, 0x15, 0x1A, 0x14, 0x18, 0x10, 0x10}, {0x10, 0x18, 0x14, 0x12, 0x11, 0x11, 0x11}, {0x10, 0x10, 0x1C, 0x12, 0x1C, 0x10, 0x10},
  {0x10, 0x18, 0x14, 0x1A, 0x14, 0x12, 0x10}, {0x1C, 0x12, 0x1C, 0x18, 0x14, 0x12, 0x11}, {0x00, 0x02, 0x04, 0x08, 0x04, 0x02, 0x00},
  {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}, {0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11}, {0x04, 0x04, 0x14, 0x0C, 0x06, 0x05, 0x04},
  {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}, {0x04, 0x0E, 0x15, 0x04, 0x04, 0x04, 0x04}, {0x04, 0x0A, 0x11, 0x0A, 0x04, 0x0A, 0x11}};
uint8_t glyph_unknown[12][GLYPH_H];                          // dealt at power-up
enum { KATA, HEXA, BINARY, RUNE, UNKNOWN, ALPHABETS };
void DealUnknown() {                                         // 12 mirrored shapes nobody has seen before
  for (int g = 0; g < 12; g++) {
    int lit = 0;
    for (int r = 0; r < GLYPH_H; r++) {
      const uint32_t b = RandomBits() >> 8; uint32_t left = (b & 7u) & ~((b >> 4) & (b >> 8) & 7u); if (((b >> 12) & 3u) == 0u) left = 0u;
      glyph_unknown[g][r] = (uint8_t)((left << 2) | ((left & 2u) >> 0) | ((left & 4u) >> 2)); if (left) lit++;
    }
    if (lit < 4) g--;                                        // too empty to be a letter, deal again
  }
}
const uint8_t *Glyph(int alphabet, int g) {
  switch (alphabet) {
    case HEXA: return GLYPH_DIGIT[g & 15];
    case BINARY: return GLYPH_DIGIT[g & 1];
    case RUNE: return GLYPH_RUNE[g % 12];
    case UNKNOWN: return glyph_unknown[g % 12];
    default: return GLYPH_KATA[g % 12];
  }
}
bool Pixel(const uint8_t *g, int row_up, int col) { return (g[GLYPH_H - 1 - row_up] >> (GLYPH_W - 1 - col)) & 1; }   // row 0 = the bottom

// 5 Chance by heat: the temperature reading never sits still. Its wobble decides when the alphabet changes, and to what.
struct HeatOracle {
  uint32_t seen = 0; float restless = 0.0f, usual = 0.0f, last = 0.0f; volatile int alphabet = KATA; float due = 90.0f;
  void Init() { due = ALPHABET_S * 10.0f; alphabet = (int)(RandomBits() % (uint32_t)ALPHABETS); }
  void Listen() {                                            // from loop(): a new reading, 10 times a second
    if (heat.readings == seen) return;
    seen = heat.readings;
    const float moved = fabsf(heat.raw_c - last); last = heat.raw_c;
    usual += 0.05f * (moved - usual);
    restless += usual > 1e-6f ? fminf(moved / usual, 6.0f) : 1.0f;       // a still reading counts too, so it always gets there
    if (restless < due) return;
    restless = 0.0f;
    uint32_t h = (heat.raw_bits * 2654435761u) ^ RandomBits(); h ^= h >> 15;
    alphabet = (alphabet + 1 + (int)(h % (uint32_t)(ALPHABETS - 1))) % ALPHABETS;   // any but the one it's on
  }
};
HeatOracle oracle;

// 5 / 6 The code: up to three notes, each spelled in a lane of its own. Every lit pixel is a tone on the note's harmonics.
struct Lane {
  bool have, spaced, seen, on; float hz, row_hz, word_hz, effort_db; int alphabet, word[4], len, pos, glyph, low, age;
  float x[GLYPH_H], y[GLYPH_H], c[GLYPH_H], s[GLYPH_H], amp[GLYPH_H], want[GLYPH_H], tilt[GLYPH_H]; bool mute[GLYPH_H];
};
struct Scribe {
  Lane lane[LANES]; float rain_row = 0.0f, column_left = 0.0f, smooth = 0.005f; int column = GLYPH_W, notes = 0, written = 0, offered = 0; bool led = false, was_note = false;
  void Init() {
    memset(lane, 0, sizeof(lane)); smooth = CoefFromMs(4.0f, sample_rate);
    for (int i = 0; i < LANES; i++) for (int j = 0; j < GLYPH_H; j++) lane[i].x[j] = lane[i].c[j] = 1.0f;
  }
  // How much does the speckle ahead already look like this glyph? 0-1; a coin toss is 0.5.
  float Alike(const Lane &l, const uint8_t *g, const Wall &wall, float column_ms) const {
    float px[GLYPH_H][GLYPH_W], mean = 0.0f;
    for (int j = 0; j < GLYPH_H; j++) {
      const int k0 = (int)fclamp(((float)(l.low + j) - 0.5f) * l.row_hz / bin_hz, 1.0f, (float)TOP_BIN), k1 = (int)fclamp(((float)(l.low + j) + 0.5f) * l.row_hz / bin_hz, 1.0f, (float)TOP_BIN);
      for (int col = 0; col < GLYPH_W; col++) {
        const float *light = wall.light[wall.Ahead(1 + (int)(((float)col + 0.5f) * column_ms / hop_ms))]; float s = 0.0f;
        for (int k = k0; k <= k1; k++) s += light[k];
        px[j][col] = s; mean += s;
      }
    }
    mean /= (float)(GLYPH_W * GLYPH_H); int same = 0;
    for (int j = 0; j < GLYPH_H; j++) for (int col = 0; col < GLYPH_W; col++) same += (px[j][col] > mean) == Pixel(g, j, col);
    return (float)same / (float)(GLYPH_W * GLYPH_H);
  }
  void TakeNotes(float effort_db, bool reread) {             // the strongest notes now, one per lane; none: the last ones stay
    float f[POLY_VOICES], w[POLY_VOICES]; int n = 0;
    for (int v = 0; v < POLY_VOICES; v++) if (poly_on[v]) {
      const float fv = poly_freq[v], wv = poly_weight[v]; int k = n++;
      while (k > 0 && w[k - 1] < wv) { f[k] = f[k - 1]; w[k] = w[k - 1]; k--; }
      f[k] = fv; w[k] = wv;
    }
    if (n > 0) {
      notes = n < NOTE_LANES ? n : NOTE_LANES;
      for (int i = 0; i < NOTE_LANES; i++) { lane[i].have = i < notes; if (i < notes) { lane[i].hz = f[i]; lane[i].effort_db = effort_db; lane[i].age = 0; } }
    } else if (reread) for (int i = 0; i < notes; i++) {     // feedback: the next word is about a tone in the last one
      Lane &l = lane[i]; if (l.len > 0 && l.pos < l.len) continue;
      if (++l.age > 4) { l.age = 0; continue; }              // ...and every so often it remembers the note itself
      const int h = l.low + (int)(RandomBits() % (uint32_t)GLYPH_H); float hz = l.hz * (float)h;
      while (hz > 440.0f) hz *= 0.5f;
      l.row_hz = hz;
    }
  }
  void StartGlyph(const Wall &wall, float beam_hz, float rain, float dose, float effort_db, bool reread, bool flood, float column_ms) {
    rain_row += rain; rain_row -= 8.0f * floorf(rain_row / 8.0f);                                // 8 rows, then from the top again
    TakeNotes(effort_db, reread);
    for (int i = 0; i < LANES; i++) {
      Lane &l = lane[i]; l.on = false;
      if (flood && notes > 0 && i >= notes) { const Lane &from = lane[i % notes]; l.hz = from.hz; l.effort_db = from.effort_db; l.row_hz = 0.0f; l.age = 0; }
      else if (i >= NOTE_LANES || !l.have) { l.len = l.pos = 0; l.spaced = false; continue; }
      if (l.len > 0 && l.age == 0 && (l.hz > 1.04f * l.word_hz || l.hz < 0.96f * l.word_hz)) { l.pos = l.len; l.spaced = true; }   // a new note: drop the old word
      const bool fresh = l.pos >= l.len;
      if (fresh && l.len > 1 && !l.spaced && !flood) { l.spaced = true; continue; }              // a space after a word
      if (fresh) {                                           // the note's word in this alphabet
        const float hz = reread && l.age > 0 && l.row_hz > 0.0f ? l.row_hz : l.hz;
        const int midi = (int)fclamp(roundf(69.0f + 12.0f * log2f(hz / 440.0f)), 0.0f, 127.0f), name = midi % 12;
        l.alphabet = flood ? (int)(RandomBits() % (uint32_t)ALPHABETS) : oracle.alphabet; l.pos = 0; l.spaced = false;
        if (l.alphabet == HEXA) { l.len = 2; l.word[0] = midi >> 4; l.word[1] = midi & 15; }
        else if (l.alphabet == BINARY) { l.len = 4; for (int b = 0; b < 4; b++) l.word[b] = (name >> (3 - b)) & 1; }
        else { l.len = 1; l.word[0] = name; }
        float d = hz; while (d < 110.0f) d *= 2.0f;
        while (d >= 220.0f) d *= 0.5f;                       // rows 110-220 Hz apart
        l.row_hz = d; l.word_hz = l.hz;
      }
      l.low = (int)fmaxf(1.0f, roundf((beam_hz + (float)i * LANE_HZ) / l.row_hz)) + (int)rain_row;
      l.glyph = l.word[l.pos++]; offered++;
      l.seen = dose >= 0.999f || (dose > 0.0f && Alike(l, Glyph(l.alphabet, l.glyph), wall, column_ms) >= 0.53f - 0.05f * logf(dose / (1.0f - dose)));
      if (!l.seen) continue;
      l.on = true; written++;
      for (int j = 0; j < GLYPH_H; j++) {
        const float hz = (float)(l.low + j) * l.row_hz, n = 1.0f / sqrtf(l.x[j] * l.x[j] + l.y[j] * l.y[j]);
        l.x[j] *= n; l.y[j] *= n; l.mute[j] = hz > 11000.0f; l.c[j] = cosf(TWO_PI_F * hz / sample_rate); l.s[j] = sinf(TWO_PI_F * hz / sample_rate);
        l.tilt[j] = powf(fmaxf(1.0f, hz / 1200.0f), -CODE_SOFTEN);
      }
    }
  }
  // Once a block. level: the tail's loudness; returns nothing, sets what Tone() plays.
  void Update(const Wall &wall, float *dim, float beam_hz, float rain, float dose, float effort_db, bool reread, bool flood, float level) {
    const float column_ms = flood ? COLUMN_MS / BREAK_SPEED : COLUMN_MS;
    column_left -= block_ms;
    if (column_left <= 0.0f) {
      column_left += column_ms; column++;
      if (column >= GLYPH_W + 1) { column = 0; StartGlyph(wall, beam_hz, rain, dose, effort_db, reread, flood, column_ms); SetDim(dim); }
      if (column == GLYPH_W) SetDim(dim);
    }
    led = false;
    for (int i = 0; i < LANES; i++) {
      Lane &l = lane[i]; const bool on = l.on && column < GLYPH_W; const uint8_t *g = Glyph(l.alphabet, l.glyph);
      const float loud = on ? level * DbToGain(fclamp(CODE_DB + CODE_DYNAMICS * l.effort_db, CODE_MIN_DB, CODE_MAX_DB)) : 0.0f;
      for (int j = 0; j < GLYPH_H; j++) { const bool lit = on && !l.mute[j] && Pixel(g, j, column); l.want[j] = lit ? loud * l.tilt[j] : 0.0f; if (i == 0 && j == 3 && lit) led = true; }
    }
  }
  void SetDim(float *dim) const {                            // the reverb steps back behind a glyph
    for (int k = 0; k <= TOP_BIN; k++) dim[k] = 1.0f;
    if (column >= GLYPH_W) return;
    static const float down = DbToGain(2.0f * CELL_DIM_DB);
    for (int i = 0; i < LANES; i++) if (lane[i].on) {
      const Lane &l = lane[i]; const int k1 = (int)fminf(((float)(l.low + GLYPH_H) - 0.5f) * l.row_hz / bin_hz, (float)TOP_BIN);
      for (int k = (int)(((float)l.low - 0.5f) * l.row_hz / bin_hz); k <= k1; k++) dim[k] = down;
    }
  }
  void Tones(float *out, int n) {
    for (int i = 0; i < LANES; i++) for (int j = 0; j < GLYPH_H; j++) {
      Lane &l = lane[i]; const float want = l.want[j]; float a = l.amp[j];
      if (want <= 0.0f && a < 1e-6f) { l.amp[j] = 0.0f; continue; }
      float x = l.x[j], y = l.y[j]; const float c = l.c[j], s = l.s[j];
      for (int k = 0; k < n; k++) { const float nx = x * c - y * s; y = x * s + y * c; x = nx; a += smooth * (want - a); out[k] += a * y; }
      l.x[j] = x; l.y[j] = y; l.amp[j] = a;
    }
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
Listener listener;
Wall wall;
Beam beam;
Scribe scribe;
Biquad2 wet_lowcut;
OutputLimiter limiter;
TapHold fs_code;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k)  { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float DecayTarget(float k)  { return DECAY_MIN_S * powf(DECAY_MAX_S / DECAY_MIN_S, k); }                         // s
float BeamTarget(float k)   { return BEAM_MIN_HZ * powf(BEAM_MAX_HZ / BEAM_MIN_HZ, k); }                         // Hz
float DryTarget(float k)    { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float noon_gain = 0.6f, full_gain = 1.0f;
float WetTarget(float k)    { return k < 0.5f ? noon_gain * 2.0f * k : Lerp(noon_gain, full_gain, 2.0f * k - 1.0f); }

// A scroll switch: every flip, either way, steps to the next option. Where it sits at power-up means nothing.
struct Scroll {
  bool last = false, started = false; int at = 0;
  bool Update(bool s, int count) {
    if (!started) { last = s; started = true; return false; }
    if (s == last) return false;
    last = s; at = (at + 1) % count; return true;
  }
};
const float RAIN_ROWS[4] = {-1.0f, 0.0f, 1.0f, -3.0f};       // rows each glyph sits from the one before
Scroll rain;
struct Blinker {                                             // LED_2: n short blinks
  float left = 0.0f;
  void Show(int n) { left = 260.0f * (float)n; }
  bool Busy() const { return left > 0.0f; }
  bool Lit() { left -= block_ms; return fmodf(left > 0.0f ? left : 0.0f, 260.0f) > 130.0f; }
};
Blinker blinker;

const float CODE_TRIM = 0.55f;                               // each lit pixel against the whole tail
const float VERB_TRIM = 0.75f;                             // makes "0 dB" mean a held chord's reverb is as loud as the chord, Decay at noon
float decay_k = 0.5f, level_k = 0.5f, surface_k = 0.5f, coherence_k = 0.5f, beam_k = 0.5f, mix_k = 0.5f;
float param_c = 0.1f, break_in_c = 0.01f, break_out_c = 0.01f, duck_att = 0.1f, duck_rel = 0.01f, loud_att = 0.02f, loud_rel = 0.001f;
float flood = 0.0f, duck_floor = 0.7f, duck_env = 0.0f, break_boost = 1.0f;
float live = 0.0f, loudness = 0.0f, recent = 0.0f, tail_power = 0.0f;   // mean squares: the dry now, as we follow it, lately; the tail
float dry_g = 1.0f, wet_g = 0.0f, level_g = 1.0f, feedback_g = 0.0f;
bool frozen = false;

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
  const int n = size > (size_t)MAX_BLOCK ? MAX_BLOCK : (int)size; const float step = 1.0f / (float)n;
  static float dry_in[MAX_BLOCK], code[MAX_BLOCK];
  terrarium.Process();
  gate.Update();
  heat_boost.Update();
  fonepole(decay_k, KnobScaled(K_DECAY), param_c);
  fonepole(level_k, KnobScaled(K_LEVEL), param_c);
  fonepole(surface_k, KnobScaled(K_SURFACE), param_c);
  fonepole(coherence_k, KnobScaled(K_COHERENCE), param_c);
  fonepole(beam_k, KnobScaled(K_BEAM), param_c);
  fonepole(mix_k, KnobScaled(K_MIX), param_c);
  if (rain.Update(terrarium.Switch(SW_RAIN), 4)) blinker.Show(rain.at + 1);
  const bool reread = terrarium.Switch(SW_FEEDBACK);
  fs_code.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));               // tap = freeze, hold = breakthrough
  if (fs_code.tapped) frozen = !frozen;
  const bool breaking = fs_code.holding;
  fonepole(flood, breaking ? 1.0f : 0.0f, breaking ? break_in_c : break_out_c);

  // 0-2 the guitar
  float sum = 0.0f;
  for (int i = 0; i < n; i++) {
    const float x = gate.Process(in_cond.Process(in[0][i]));
    listener.Push(x);
    dry_in[i] = heat_boost.Process(x);
    sum += dry_in[i] * dry_in[i];
  }
  listener.FindPick();
  fonepole(live, sum * step, 0.05f);                                        // 20 ms
  loudness += (live > loudness ? loud_att : loud_rel) * (live - loudness);
  recent = loudness > recent ? loudness : recent + 0.0002f * (loudness - recent);   // 5 s

  // 3-4 the reverb's share of work for this block
  beam.decay_s = DecayTarget(decay_k); beam.surface = surface_k; beam.coherence = coherence_k; beam.frozen = frozen; beam.shimmer = terrarium.Switch(SW_SHIMMER);
  beam.Work(wall);

  // 5-6 the code, as loud as the tail it's written in
  const float dose = breaking ? 1.0f : terrarium.Switch(SW_SOBER) ? 0.0f : DOSE;
  scribe.Update(wall, beam.dim, BeamTarget(beam_k), RAIN_ROWS[rain.at], dose, listener.effort_db, reread, breaking,
                CODE_TRIM * sqrtf(tail_power) * Lerp(1.0f, break_boost, flood));
  memset(code, 0, sizeof(code));
  scribe.Tones(code, n);

  // targets for this block
  const float now_ratio = fminf(1.0f, sqrtf(live) / (sqrtf(loudness) + 1e-5f)) * (loudness > 1e-6f ? 1.0f : 0.0f);
  fonepole(duck_env, now_ratio, now_ratio > duck_env ? duck_att : duck_rel);
  const float duck = Lerp(1.0f, duck_floor, duck_env * (1.0f - flood) * fclamp(2.0f * (1.0f - mix_k), 0.0f, 1.0f));   // no ducking with the dry gone
  const float dry_step = (DryTarget(mix_k) - dry_g) * step, wet_step = (WetTarget(mix_k) * duck - wet_g) * step, level_step = (LevelTarget(level_k) - level_g) * step;
  fonepole(feedback_g, reread ? FEEDBACK : 0.0f, 0.02f);
  const float peak = 1.5f * sqrtf(recent) + 1e-5f, inv_peak = 1.0f / peak;  // what goes round again is never louder than you were
  float tail_sum = 0.0f;

  for (int i = 0; i < n; i++) {
    const float back = feedback_g > 0.001f ? peak * SoftClip(feedback_g * code[i] * inv_peak) : 0.0f;
    const float tail = VERB_TRIM * beam.Push(dry_in[i] + back);
    tail_sum += tail * tail;
    dry_g += dry_step; wet_g += wet_step; level_g += level_step;
    const float mixed = dry_g * dry_in[i] + wet_g * wet_lowcut.Process(tail + code[i]);      // 7
    const float safe = limiter.Process(level_g * out_cond.Process(mixed));                   // 8
    out[0][i] = terrarium.Output(in[0][i], safe);                                            // bypass = untouched input
    out[1][i] = out[0][i];                                                                   // mirrored
  }
  fonepole(tail_power, tail_sum * step, 0.033f);                            // 30 ms
  terrarium.SetLed(LED_2, blinker.Busy() ? blinker.Lit() : frozen ? true : scribe.led && tail_power > 1e-7f);
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float block = (float)DAISY.AudioBlockSize(), block_rate = sample_rate / block;
  block_ms = 1000.0f / block_rate; hop_ms = 1000.0f * (float)HOP / sample_rate; bin_hz = sample_rate / (float)FFT_SIZE;
  terrarium.Init();
  StartHardwareRandom();
  delay(2);                                          // let it gather a little noise before the first speckle
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  param_c = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  break_in_c = CoefFromMs(BREAK_IN_MS, block_rate); break_out_c = CoefFromMs(BREAK_OUT_MS, block_rate); break_boost = DbToGain(BREAK_BOOST_DB);
  duck_att = CoefFromMs(DUCK_ATTACK_MS, block_rate); duck_rel = CoefFromMs(DUCK_RELEASE_MS, block_rate); duck_floor = DbToGain(-DUCK_DB);
  loud_att = CoefFromMs(40.0f, block_rate); loud_rel = CoefFromMs(750.0f, block_rate);
  noon_gain = DbToGain(VERB_AT_NOON_DB); full_gain = DbToGain(VERB_FULL_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  decay_k = KnobScaled(K_DECAY); level_k = KnobScaled(K_LEVEL); surface_k = KnobScaled(K_SURFACE);
  coherence_k = KnobScaled(K_COHERENCE); beam_k = KnobScaled(K_BEAM); mix_k = KnobScaled(K_MIX);
  level_g = LevelTarget(level_k); dry_g = DryTarget(mix_k); wet_g = WetTarget(mix_k);
  PolyInit(sample_rate);
  DealUnknown(); oracle.Init();
  gate.Init(); heat_boost.Init(); listener.Init(); beam.Init((int)block); beam.grain.Seed(); wall.Init(beam.grain); scribe.Init(); limiter.Init();
  wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  PolyAnalyse();                                     // returns at once unless new samples are waiting
  heat.Poll(); oracle.Listen();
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
