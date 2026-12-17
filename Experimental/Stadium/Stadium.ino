// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// STADIUM - the crowd sings your riff back
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Play something. A stadium full of people sings it back, late and a bit flat, in whatever octave they can manage.
// Play it again and they start to know it: more of them join in, sooner and louder. Stop, and they cheer.
//
// CONTROLS
//   KNOB_1 (A1) Crowd      CCW = ten people, noon = a few hundred, CW = ten thousand
//   KNOB_2 (A2) Level      output volume: CCW silent, noon unity, CW +12 dB of boost
//   KNOB_3 (A3) Sobriety   CCW = drunk (late, flat, all over the place), CW = sober and in tune
//   KNOB_4 (A4) Distance   how far away they are, 30-600 ms. Farther is later, duller and rings longer
//   KNOB_5 (A5) Roar       the murmur while you play and the cheer when you stop
//   KNOB_6 (A6) Mix        CCW dry, noon = dry with the crowd under it, CW = only the crowd
//   SWITCH_1 (D10) Chant     every flip: the next one, LED_2 blinks its number. 1 OH, 2 LA, 3 NA, 4 OLE
//   SWITCH_2 (D9)  Claps     they clap along: on the beat when sober, late and rushing when drunk
//   SWITCH_3 (D8)  PA        your guitar comes through the stadium's speakers, echoes and all
//   SWITCH_4 (D7)  Feedback  every flip: the next path, LED_2 blinks its number (long blink = off)
//                            1 Crowd: the singing goes round the stands and builds
//                            2 Howl: the PA starts to feed back on your note
//                            3 both
//   FOOTSWITCH_1   bypass (LED_1)
//   FOOTSWITCH_2   tap = Cheer
//                  hold = Encore: everyone sings, full volume, and holds your last notes; your guitar drops back
//   LED_2          lit once the crowd knows the tune
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Heat boost] > dry > [7 PA + howl] > [8 Mix] > [9 Output, Level, limiter] > bypass > out
//          > [2 Note tracker, in loop()] > [3 The crowd's ear: picks, tune, beat]
//          > [4 Singers: 48 voices in 4 stands] > [5 Mouths] > [6 Stands: distance, crowd feedback] > back into [8 Mix]
//          > [6 The far crowd: thousands more]  > [6 Claps, murmur, cheer]                          > back into [8 Mix]
//
// HOW IT WORKS
//   Notes. An FFT in loop() finds what you play. The crowd sings the newest notes; a chord is shared out between them.
//   Singers. Each has a range, a tuning error, a lateness and a wander of their own, dealt at power-up by the chip's
//   hardware random generator, so it's never quite the same crowd twice. Drink makes all of it worse.
//   Learning. If your last two notes have come up before, and this one is what followed them last time, the crowd
//   knows the tune a little better.
//   Far crowd. The near singers' spectrum, held and replayed with random phase: people too far off to pick out.
//   Heat boost. The pre boost is run by the chip's own temperature: a clean lift when cold, louder, warmer and grittier
//   as the pedal heats up.
//   Level match. The crowd's loudness is measured from your dry signal, steps back while you play and comes forward
//   in the gaps.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): up to ~116,000 instructions per 1 ms block on
//     average, 174,000 in the busiest block (CemeteryVerb averages about 168,000). The note tracker runs in the time left over.
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead). The crowd is late on purpose.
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

// --- 2 / 3 Playing ------------------------------------------------------------------------------
const float PICK_RATIO        = 1.4f;     // a peak this many times the last ones is a new pick. Safe 1.2..3
const float PICK_HOLDOFF_MS   = 70.0f;    // ms, the soonest the next pick can be. Safe 40..200
const float LEARN_STEP        = 0.15f;    // how fast they learn a tune that repeats. Safe 0.03..0.5
const float FORGET_S          = 30.0f;    // s, how fast they forget it when you stop. Safe 5..300

// --- 4 Singers (KNOB_1 Crowd, KNOB_3 Sobriety) ----------------------------------------------------
const float START_SHARE       = 0.60f;    // how much of the crowd sings before they know the tune. Safe 0.1..1
const float START_DB          = -3.0f;    // dB, how loud they are before they know it (0 = no growth). Safe -18..0
const float RANGE_LOW_HZ      = 110.0f;   // Hz, the lowest singer's home note. Safe 70..200
const float RANGE_OCTAVES     = 1.6f;     // octaves from the lowest to the highest singer. Safe 0.5..3
const float SOBER_SPREAD      = 6.0f;     // cents the sober crowd is out of tune by. Safe 0..20
const float DRUNK_SPREAD      = 56.0f;    // cents, the drunk one. Safe 10..120
const float DRUNK_FLAT        = 30.0f;    // cents flat when drunk. Safe 0..80
const float SOBER_LATE_MS     = 50.0f;    // ms late when sober. Safe 10..150
const float DRUNK_LATE_MS     = 420.0f;   // ms late, the worst of them drunk. Safe 100..900

// --- 6 Stands and far crowd (KNOB_4 Distance) -------------------------------------------------------
const float DIST_MIN_MS       = 30.0f;    // ms to the far stand, Distance CCW. Safe 10..100
const float DIST_MAX_MS       = 600.0f;   // ms, at CW. Safe 200..650
const float FAR_LEVEL         = 0.9f;     // the far crowd, at ten thousand. Safe 0..1.5
const float FAR_RING_S        = 1.2f;     // s it rings for up close (3 s more at 1000 ms away). Safe 0.4..4

// --- 6 Claps, murmur, cheer (SW2, KNOB_5 Roar, FS2 tap) -----------------------------------------------
const float CLAP_DB           = 0.0f;     // dB, claps. Safe -24..+9
const float MURMUR_DB         = -10.0f;   // dB, the murmur while you play, Roar CW. Safe -30..0
const float CHEER_DB          = 0.0f;     // dB, the cheer, Roar CW. Safe -24..+6
const float CHEER_S           = 2.2f;     // s, how long a cheer takes to die down. Safe 0.5..6
const float CHEER_AFTER_S     = 0.9f;     // s of silence before they cheer on their own. Safe 0.4..3
const float CHEER_FLOOR_DB    = -18.0f;   // dBFS, a tapped cheer is at least this loud, even in silence. Safe -60..-15

// --- SW4 Feedback ------------------------------------------------------------------------------------
const float CROWD_FEEDBACK    = 0.80f;    // how much of each stand the next one picks up. Safe 0..0.9
const float HOWL_DB           = -9.0f;    // dB, the howl at its loudest, against your dry level. Safe -30..0
const float HOWL_HZ           = 1100.0f;  // Hz, where this PA likes to squeal: it takes your note's nearest harmonic. Safe 400..3000
const float HOWL_RISE_S       = 0.45f;    // s, how fast it takes off (about 5 of these to full). Safe 0.1..2
const float HOWL_FALL_S       = 0.15f;    // s, how fast it dies when you mute. Safe 0.05..1

// --- 7 PA (SW3) ---------------------------------------------------------------------------------------
const float PA_LOW_HZ         = 140.0f;   // Hz, the horns' low end. Safe 80..400
const float PA_HIGH_HZ        = 5200.0f;  // Hz, and top. Safe 2500..9000
const float PA_ECHO           = 0.55f;    // the echoes off the stands. Safe 0..1
const float PA_REPEAT         = 0.35f;    // how much they bounce again. Safe 0..0.7
const float PA_DIRECT         = 0.45f;    // how much of your straight guitar stays, for attack. Safe 0..1

// --- 8 Mix (KNOB_6) -----------------------------------------------------------------------------------
const float CROWD_AT_NOON_DB  = -4.0f;    // dB, the crowd under your dry signal at noon, once they know it. Safe -15..+3
const float CROWD_FULL_DB     = 0.0f;     // dB, the crowd alone at CW, against your dry level. Safe -6..+6
const float WET_LOWCUT_HZ     = 110.0f;   // Hz, keeps the crowd out of your low strings. Safe 60..300
const float DUCK_DB           = 3.0f;     // dB, they step back this far while you play. Safe 0..12
const float DUCK_ATTACK_MS    = 15.0f;    // ms. Safe 5..60
const float DUCK_RELEASE_MS   = 250.0f;   // ms. Safe 60..800
const float LEVEL_ATTACK_MS   = 40.0f;    // ms, how fast their level follows louder playing. Safe 15..150
const float LEVEL_RELEASE_S   = 1.5f;     // s, and softer playing. Safe 0.3..5

// --- FS2 Encore ----------------------------------------------------------------------------------------
const float ENCORE_BOOST_DB   = 4.0f;     // dB, the crowd comes up this much. Safe 0..9
const float ENCORE_DRY_DB     = -18.0f;   // dB, your guitar drops to this. Safe -60..0
const float ENCORE_IN_MS      = 150.0f;   // ms, swell in. Safe 20..1000
const float ENCORE_OUT_MS     = 400.0f;   // ms, let go. Safe 50..2000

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
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap (Cheer), longer = hold (Encore). Safe 150..600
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
const int K_CROWD = KNOB_1, K_LEVEL = KNOB_2, K_SOBER = KNOB_3, K_DIST = KNOB_4, K_ROAR = KNOB_5, K_MIX = KNOB_6;
const int SW_CHANT = SWITCH_1, SW_CLAPS = SWITCH_2, SW_PA = SWITCH_3, SW_FEEDBACK = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int FFT_SIZE = 1024, HALF = FFT_SIZE / 2, BINS = HALF + 1;   // the far crowd: 21 ms frames, 47 Hz bins
const int HOP = 256;                        // a new frame every 5.3 ms
const int FRAME_STAGES = 5;                 // a frame's work is spread over this many blocks (must fit inside one HOP)
const int TOP_BIN = 170;                    // the far crowd lives below this (8 kHz)
const int OUT_RING = 2048;
const int MAX_BLOCK = 64;                   // the audio block is 48
const int STANDS = 4, SINGERS = 48;         // SINGERS must divide by STANDS
const int STAND_RING = 32768;               // 0.68 s
float sample_rate = 48000.0f, block_ms = 1.0f, hop_ms = 5.333f, bin_hz = 46.875f;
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
float RandomPm() { return 2.0f * Random01() - 1.0f; }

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

// Chip heat: the processor's built-in temperature sensor. now_c = degrees warmed since power-up (drives the radio's
//   drift), chip_c = the temperature itself (drives the heat boost).
struct ChipHeat {
  volatile float now_c = 0.0f, chip_c = 0.5f * (HEAT_COLD_C + HEAT_HOT_C);   // halfway until the first reading
  float start_c = 0.0f, smooth_c = 0.0f; bool started = false; uint32_t last = 0;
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
    if (!started) { started = true; start_c = smooth_c = c; }
    smooth_c += 0.1f * (c - smooth_c);
    chip_c = smooth_c;
    now_c = fclamp(smooth_c - start_c, -60.0f, 60.0f);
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

// 2 Tracker feed: hum cut, band limit, every 4th sample. Also the gate and the pick detector it needs.
struct Listener {
  float env = 0.0f, top = 0.0f, older = 0.0f, recent_tops[12] = {0}, hx1 = 0.0f, hy1 = 0.0f, hx2 = 0.0f, hy2 = 0.0f, l1 = 0.0f, l2 = 0.0f;
  float att = 0.02f, rel = 0.0002f, older_keep = 0.98f;
  int holdoff = 0, holdoff_len = 70, dec = 0, at = 0; bool open = false, picked = false;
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
    older = fmaxf(older * older_keep, recent_tops[at]);
    recent_tops[at] = top; at = (at + 1) % 12; top = 0.0f;
    float now_top = 0.0f; for (int i = 0; i < 12; i++) now_top = fmaxf(now_top, recent_tops[i]);
    if (holdoff > 0) holdoff--;
    else if (now_top > PICK_RATIO * older + 0.015f) { holdoff = holdoff_len; picked = true; poly_onset = poly_count; }
  }
};

// 3 The crowd's ear: which notes are the tune now, do they know it, and where is the beat? Once a block.
struct Ear {
  float now = 0.0f, pick_at = -1.0f, learn_at = -1.0f, since_pick = 100.0f, last_f[POLY_VOICES] = {0}, born[POLY_VOICES] = {0};
  bool was_on[POLY_VOICES] = {false};
  float list[POLY_VOICES] = {0}; int notes = 0;              // what they should be singing
  float last_list[POLY_VOICES] = {0}; int last_notes = 0; bool was_held = false;
  float knows = 0.0f, excited = 0.0f, beat = 0.5f;           // 0-1, 0-1, s
  int history[32] = {0}, heard = 0, gaps = 0, picks_since_cheer = 0; float gap[5] = {0};
  bool new_pick = false, cheer_now = false;
  static int PitchClass(float hz) { return ((int)lrintf(69.0f + 12.0f * log2f(hz / 440.0f)) % 12 + 12) % 12; }
  void Pick() {
    if (since_pick > 0.15f && since_pick < 2.0f) {           // the beat: the median gap between picks, folded to 0.33-0.8 s
      if (gaps == 5) { for (int i = 1; i < 5; i++) gap[i - 1] = gap[i]; gaps--; }
      gap[gaps++] = since_pick;
      float s[5]; for (int i = 0; i < gaps; i++) { int k = i; while (k > 0 && s[k - 1] > gap[i]) { s[k] = s[k - 1]; k--; } s[k] = gap[i]; }
      float t = s[gaps / 2];
      while (t < 0.33f) t *= 2.0f;
      while (t > 0.8f) t *= 0.5f;
      beat = t;
    }
    pick_at = now; learn_at = now + 0.11f; since_pick = 0.0f; picks_since_cheer++; excited += 0.2f * (1.0f - excited);
  }
  void Learn(float hz) {                                     // have the last two been played before, and is this what came next?
    const int pc = PitchClass(hz);
    if (heard >= 2) {
      int found = -1;
      for (int j = heard - 2; j >= 1 && found < 0; j--) if (history[j - 1] == history[heard - 2] && history[j] == history[heard - 1]) found = j;
      if (found < 0) knows -= 0.03f * knows;
      else if (history[found + 1] == pc) knows += LEARN_STEP * (1.0f - knows);
      else knows -= 0.1f * knows;
    }
    if (heard == 32) { for (int i = 1; i < 32; i++) history[i - 1] = history[i]; heard--; }
    history[heard++] = pc;
  }
  void Update(bool picked, bool hold_notes) {
    const float dt = block_ms * 0.001f;
    now += dt; since_pick += dt; new_pick = picked; cheer_now = false;
    excited *= 1.0f - dt / 3.0f; if (!hold_notes) knows *= 1.0f - dt / FORGET_S;
    if (picked) Pick();
    float f[POLY_VOICES], w[POLY_VOICES], top = 0.0f; bool on[POLY_VOICES];
    for (int v = 0; v < POLY_VOICES; v++) {                  // one look at what the tracker last said
      on[v] = poly_on[v]; f[v] = poly_freq[v]; w[v] = poly_weight[v];
      if (on[v] && (!was_on[v] || f[v] > last_f[v] * 1.04f || f[v] < last_f[v] * 0.96f)) born[v] = now;
      was_on[v] = on[v]; last_f[v] = f[v];
      if (on[v]) top = fmaxf(top, w[v]);
    }
    if (learn_at >= 0.0f && now >= learn_at) {               // the pick's own note: the lowest that began with it, or the strongest
      learn_at = -1.0f; float fresh = 0.0f, strong = 0.0f;
      for (int v = 0; v < POLY_VOICES; v++) if (on[v]) {
        if (born[v] >= pick_at && (fresh == 0.0f || f[v] < fresh)) fresh = f[v];
        if (w[v] >= top) strong = f[v];
      }
      if (fresh > 0.0f) Learn(fresh); else if (strong > 0.0f) Learn(strong);
    }
    float fresh_list[POLY_VOICES], all_list[POLY_VOICES]; int nf = 0, na = 0;
    for (int v = 0; v < POLY_VOICES; v++) if (on[v]) { all_list[na++] = f[v]; if (born[v] >= pick_at) fresh_list[nf++] = f[v]; }
    const float *from = nf > 0 ? fresh_list : all_list; const int n = nf > 0 ? nf : na;
    if (n > 0 || !hold_notes) {                              // lowest first, so each singer keeps its part of a chord
      notes = n;
      for (int i = 0; i < n; i++) { int k = i; while (k > 0 && list[k - 1] > from[i]) { list[k] = list[k - 1]; k--; } list[k] = from[i]; }
    }
    if (n > 0) { last_notes = n; for (int i = 0; i < n; i++) last_list[i] = list[i]; }
    if (hold_notes && !was_held && notes == 0) { notes = last_notes; for (int i = 0; i < last_notes; i++) list[i] = last_list[i]; }   // encore: from the top
    was_held = hold_notes;
    if (picks_since_cheer >= 4 && since_pick > CHEER_AFTER_S && na == 0) { picks_since_cheer = 0; cheer_now = true; }
  }
};

// 4 Singers: band-limited sawtooths, each with a mind of its own. A quarter of them are updated each block.
struct Singer { float home, err, late, slow, wander, wander_inc, want, target, hz, timer; bool singing; };
struct Choir {
  Singer s[SINGERS];
  float ph[SINGERS], inc[SINGERS], amp[SINGERS], amp_step[SINGERS];
  int turn = 0, active = 0, size = 24;
  void Init() {
    for (int i = 0; i < SINGERS; i++) {                      // deal a crowd
      Singer &v = s[i];
      v.home = RANGE_LOW_HZ * exp2f(RANGE_OCTAVES * Random01()); v.err = (Random01() + Random01() + Random01() - 1.5f) * 2.0f;
      v.late = Random01(); v.slow = Random01(); v.wander = TWO_PI_F * Random01(); v.wander_inc = TWO_PI_F * (0.2f + 0.6f * Random01());
      v.want = v.target = v.hz = v.timer = 0.0f; v.singing = false;
      ph[i] = Random01(); inc[i] = 0.0f; amp[i] = amp_step[i] = 0.0f;
    }
  }
  // crowd 0-1 (ten people to ten thousand), drunk 0-1
  void Update(const Ear &ear, float crowd, float drunk, float encore, float block) {
    const float dt = 4.0f * block_ms * 0.001f, knows = Lerp(ear.knows, 1.0f, encore);
    size = (int)fclamp(roundf(6.0f + 42.0f * crowd), 6.0f, (float)SINGERS);
    active = (int)ceilf((float)size * Lerp(START_SHARE, 1.0f, knows));
    const float spread = Lerp(SOBER_SPREAD, DRUNK_SPREAD, drunk), wander = 4.0f + 14.0f * drunk, soon = 1.0f - 0.4f * knows;
    const float up = 1.0f - expf(-dt / 0.06f), down = 1.0f - expf(-dt / 0.25f), inv = 1.0f / (4.0f * block);
    for (int i = turn; i < SINGERS; i += 4) {
      Singer &v = s[i]; float d = 0.0f;
      if (ear.notes > 0) {                                   // my note, in the octave I can reach
        d = ear.list[(i >> 2) % ear.notes];
        while (d > v.home * 1.4142f) d *= 0.5f;
        while (d < v.home * 0.7071f) d *= 2.0f;
      }
      const bool changed = (d > 0.0f) != (v.want > 0.0f) || (d > 0.0f && (d > v.want * 1.0175f || d < v.want * 0.9828f));
      if (changed) {                                         // heard it... and some time later, sings it
        v.want = d;
        v.timer = 0.001f * (SOBER_LATE_MS + drunk * (DRUNK_LATE_MS - SOBER_LATE_MS) * (0.32f + 0.68f * v.late)) * soon + (d > 0.0f ? 0.0f : 0.25f + 0.5f * drunk);
      }
      if (v.timer > 0.0f) { v.timer -= dt; if (v.timer <= 0.0f) { v.singing = v.want > 0.0f; if (v.singing) v.target = v.want; } }
      if (v.target > 0.0f) {
        v.wander += v.wander_inc * dt; if (v.wander > TWO_PI_F) v.wander -= TWO_PI_F;
        const float cents = v.err * spread - DRUNK_FLAT * drunk + wander * sinf(v.wander);
        const float goal = v.target * (1.0f + cents * 0.00057762f + cents * cents * 1.6682e-7f);      // 2^(cents/1200)
        if (v.hz <= 0.0f) v.hz = goal;
        const float g = dt / (0.03f + 0.15f * drunk * v.slow);
        v.hz += g / (1.0f + g) * (goal - v.hz); inc[i] = v.hz / sample_rate;
      }
      const float to = v.singing && i < active ? 1.0f : 0.0f;              // neighbours sit in different stands
      const float next = amp[i] + (to > amp[i] ? up : down) * (to - amp[i]);
      amp_step[i] = ((next < 1e-4f && to == 0.0f ? 0.0f : next) - amp[i]) * inv;
    }
    turn = (turn + 1) & 3;
  }
  void Sing(float bus[STANDS][MAX_BLOCK], int n) {
    for (int i = 0; i < SINGERS; i++) {
      float a = amp[i]; const float step = amp_step[i];
      if (a <= 0.0f && step <= 0.0f) { amp[i] = 0.0f; continue; }
      float p = ph[i]; const float d = inc[i], rd = d > 1e-6f ? 1.0f / d : 0.0f; float *out = bus[i & (STANDS - 1)];
      for (int k = 0; k < n; k++) {
        p += d; if (p >= 1.0f) p -= 1.0f;
        float y = 2.0f * p - 1.0f;
        if (p < d) { const float x = p * rd; y -= x + x - x * x - 1.0f; }
        else if (p > 1.0f - d) { const float x = (p - 1.0f) * rd; y -= x * x + x + x + 1.0f; }
        out[k] += a * y; a += step;
      }
      ph[i] = p; amp[i] = fmaxf(a, 0.0f);
    }
  }
};

// 5 Mouths: three formant filters per stand, and the shapes of the chants
struct MouthShape { float f1, f2, f3, a2, a3; };             // Hz, and how much of the upper two
const MouthShape M_OO = {300, 870, 2240, 0.35f, 0.1f}, M_OH = {480, 850, 2600, 0.5f, 0.15f}, M_AH = {730, 1090, 2440, 0.6f, 0.2f},
                 M_EH = {480, 1900, 2550, 0.45f, 0.25f}, M_L = {360, 1300, 2700, 0.3f, 0.1f}, M_N = {250, 1700, 2600, 0.12f, 0.05f};
enum { CHANT_OH, CHANT_LA, CHANT_NA, CHANT_OLE, CHANTS };
const float CHANT_TRIM[CHANTS] = {1.0f, 1.5f, 1.5f, 1.07f};   // open vowels lose some level; this evens them out
struct BandPass {                                            // state-variable, 0 dB at its centre
  float a1 = 1.0f, a2 = 0.0f, a3 = 0.0f, k = 1.0f, s1 = 0.0f, s2 = 0.0f;
  void Set(float hz, float q) {
    const float w = PI_F * hz / sample_rate, g = w * (1.0f + w * w * (0.33333f + 0.13333f * w * w));   // tan(w), fine below 5 kHz
    k = 1.0f / q; a1 = 1.0f / (1.0f + g * (g + k)); a2 = g * a1; a3 = g * a2;
  }
  float Process(float x) {
    const float v3 = x - s2, v1 = a1 * s1 + a2 * v3, v2 = s2 + a2 * s1 + a3 * v3;
    s1 = 2.0f * v1 - s1; s2 = 2.0f * v2 - s2;
    return k * v1;
  }
};
struct StandMouth {
  BandPass band[3]; float f[3] = {480, 850, 2600}, to[3] = {480, 850, 2600}, a2 = 0.5f, a3 = 0.15f, to2 = 0.5f, to3 = 0.15f, open = 1.0f, to_open = 1.0f;
  float wait = -1.0f, shape_left = 0.0f, late = 0.75f, scale = 1.0f; int syllable = 0;
  void Aim(const MouthShape &m, float how_open) { to[0] = m.f1; to[1] = m.f2; to[2] = m.f3; to2 = m.a2; to3 = m.a3; to_open = how_open; }
  void Update(int chant, float glide, float lip) {           // once a block
    const float dt = block_ms * 0.001f;
    if (wait >= 0.0f && (wait -= dt) < 0.0f) {               // the consonant, or the vowel's way in
      syllable++; shape_left = 0.07f; const bool second = (syllable & 1) == 0;
      if (chant == CHANT_LA || (chant == CHANT_OLE && second)) Aim(M_L, 0.4f);
      else if (chant == CHANT_NA) Aim(M_N, 0.35f);
      else if (chant == CHANT_OLE) Aim(M_OH, 0.75f);
      else Aim(M_OO, 0.6f);
    } else if (shape_left > 0.0f && (shape_left -= dt) <= 0.0f) {
      if (chant == CHANT_LA || chant == CHANT_NA) Aim(M_AH, 1.0f);
      else if (chant == CHANT_OLE && (syllable & 1) == 0) Aim(M_EH, 1.0f);
      else Aim(M_OH, 1.0f);
    }
    const float width[3] = {100.0f, 130.0f, 200.0f};
    for (int j = 0; j < 3; j++) { f[j] += glide * (to[j] - f[j]); band[j].Set(f[j] * scale, f[j] / width[j]); }
    a2 += glide * (to2 - a2); a3 += glide * (to3 - a3); open += lip * (to_open - open);
  }
};

// 1 FFT: a real-input FFT built on a half-size complex radix-2 (half the work of a plain
//   one). DaisyDuino has no FFT of its own.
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
  void Complex() {                                                 // forward, in place on zr/zi, unscaled
    for (int i = 0; i < HALF; i++) {
      const int j = rev[i];
      if (j > i) { float t = zr[i]; zr[i] = zr[j]; zr[j] = t; t = zi[i]; zi[i] = zi[j]; zi[j] = t; }
    }
    for (int i = 0; i < HALF; i += 2) {                              // first pass: the twiddle is 1
      const float ar = zr[i], ai = zi[i], br = zr[i + 1], bi = zi[i + 1];
      zr[i] = ar + br; zi[i] = ai + bi; zr[i + 1] = ar - br; zi[i + 1] = ai - bi;
    }
    for (int len = 4; len <= HALF; len <<= 1) {
      const int half = len >> 1, step = HALF / len;
      for (int k = 0; k < half; k++) {                               // one twiddle, all its butterflies
        const float wr = c_m[k * step], wi = -s_m[k * step];
        for (int a = k; a < HALF; a += len) {
          const int b = a + half;
          const float ar = zr[a], ai = zi[a], br = zr[b], bi = zi[b];
          const float tr = br * wr - bi * wi, ti = br * wi + bi * wr;
          zr[a] = ar + tr; zi[a] = ai + ti; zr[b] = ar - tr; zi[b] = ai - ti;
        }
      }
    }
  }
  void Forward(const float* x, float* re, float* im) {             // FFT_SIZE real samples -> bins 0..HALF
    for (int n = 0; n < HALF; n++) { zr[n] = x[2 * n]; zi[n] = x[2 * n + 1]; }
    Complex();
    for (int k = 0; k <= HALF; k++) {
      const int a = k & (HALF - 1), b = (HALF - k) & (HALF - 1);
      const float er = 0.5f * (zr[a] + zr[b]), ei = 0.5f * (zi[a] - zi[b]);
      const float dr = 0.5f * (zr[a] - zr[b]), di = 0.5f * (zi[a] + zi[b]);
      const float wr = c_n[k], wi = -s_n[k];                       // e^(-j 2 pi k / N), times -j D
      re[k] = er + wr * di + wi * dr;
      im[k] = ei - wr * dr + wi * di;
    }
  }
  void Inverse(const float* re, const float* im, float* x) {       // bins 0..HALF -> FFT_SIZE real samples (x HALF)
    for (int k = 0; k < HALF; k++) {
      const int b = HALF - k;
      const float er = 0.5f * (re[k] + re[b]), ei = 0.5f * (im[k] - im[b]);
      const float dr = 0.5f * (re[k] - re[b]), di = 0.5f * (im[k] + im[b]);
      const float wr = c_n[k], wi = s_n[k];                        // e^(+j 2 pi k / N)
      const float orr = dr * wr - di * wi, oi = dr * wi + di * wr;
      zr[k] = er - oi; zi[k] = -(ei + orr);                        // conj(E + j O): the inverse is the
    }                                                              // forward FFT of the conjugate, conjugated
    Complex();
    for (int n = 0; n < HALF; n++) { x[2 * n] = zr[n]; x[2 * n + 1] = -zi[n]; }
  }
};

// 1 / 6 Spectral frame: 1024-sample Hann frames every 256 samples. The ghost is rebuilt from scratch, so its
//   frames are written ahead of the read point rather than lined up with the input.
struct SpectralFrame {
  float in_ring[FFT_SIZE], out_ring[OUT_RING], window[FFT_SIZE], frame[FFT_SIZE], re[BINS], im[BINS];
  int in_pos = 0, hop_count = 0, ahead = 240, stage = 0;
  uint32_t now = 0, write_at = 0;
  bool due = false;
  RealFft fft;
  void Init(int block) {
    ahead = FRAME_STAGES * block;
    fft.Init();
    memset(in_ring, 0, sizeof(in_ring)); memset(out_ring, 0, sizeof(out_ring)); memset(re, 0, sizeof(re)); memset(im, 0, sizeof(im));
    for (int i = 0; i < FFT_SIZE; i++) window[i] = 0.5f - 0.5f * cosf(TWO_PI_F * (float)i / (float)FFT_SIZE);
  }
  float Push(float x) {                             // one sample in, one sample of ghost out
    in_ring[in_pos] = x; in_pos = (in_pos + 1) & (FFT_SIZE - 1);
    const int r = (int)(now & (uint32_t)(OUT_RING - 1));
    const float y = out_ring[r];
    out_ring[r] = 0.0f;
    now++;
    if (++hop_count == HOP) { hop_count = 0; due = true; }
    return y;
  }
  void Capture() {
    for (int i = 0; i < FFT_SIZE; i++) frame[i] = in_ring[(in_pos + i) & (FFT_SIZE - 1)] * window[i];
    write_at = now + (uint32_t)ahead; due = false; stage = 1;
  }
  void Analyze() { fft.Forward(frame, re, im); }
  void Synthesize() {
    fft.Inverse(re, im, frame);
    const float scale = 1.0f / (float)HALF;
    for (int i = 0; i < FFT_SIZE; i++) out_ring[(write_at + (uint32_t)i) & (uint32_t)(OUT_RING - 1)] += frame[i] * window[i] * scale;
  }
};

// 6 The far crowd: the near one's power per bin, ringing, replayed with fresh random phase
struct FarCrowd {
  float held[BINS], keep[BINS], take[BINS], sine[1024], last_ring = -1.0f; bool awake = false;
  void Init() {
    for (int i = 0; i < 1024; i++) sine[i] = sinf(TWO_PI_F * (float)i / 1024.0f);
    memset(held, 0, sizeof(held));
  }
  void Hold(const float *re, const float *im, float ring_s) {
    if (fabsf(ring_s - last_ring) > 0.01f) {
      last_ring = ring_s; const float per_hop = -13.8155f * hop_ms * 0.001f / ring_s;
      float g = expf(per_hop); const float step = expf(per_hop * 2.0f * bin_hz / 20000.0f);
      for (int k = 0; k <= TOP_BIN; k++) { const float loss = 1.0f - g; keep[k] = g; take[k] = loss / sqrtf(sqrtf(loss)); g *= step; }
    }
    float sum = 0.0f;
    for (int k = 1; k <= TOP_BIN; k++) { held[k] = keep[k] * held[k] + take[k] * (re[k] * re[k] + im[k] * im[k]) + 1e-20f; sum += held[k]; }
    awake = sum > 1e-8f;
  }
  void Replay(float *re, float *im) {
    for (int k = 1; k <= TOP_BIN; k++) {
      const float a = awake ? sqrtf(held[k]) : 0.0f; const uint32_t p = RandomBits() >> 22;
      re[k] = a * sine[(p + 256u) & 1023u]; im[k] = a * sine[p];
    }
    re[0] = im[0] = 0.0f;
    for (int k = TOP_BIN + 1; k < BINS; k++) re[k] = im[k] = 0.0f;
  }
  float Sine(float phase) const {                            // phase 0-1, for the howl
    const float p = phase * 1024.0f; const int n = (int)p; const float a = sine[n & 1023], b = sine[(n + 1) & 1023];
    return a + (p - (float)n) * (b - a);
  }
};

// 6 Stands: four delays, side by side in one ring in the big memory. With feedback, each stand hears the one before.
DSY_SDRAM_BSS float stand_ring[STAND_RING * STANDS];
struct Stands {
  uint32_t w = 0; float delay[STANDS] = {0}, step[STANDS] = {0}, dull[STANDS] = {0}, round = 0.0f, dull_c = 0.3f;
  float Share(int g) const { return 0.55f + 0.15f * (float)g; }
  void Init(float dist_s) { dull_c = 1.0f - expf(-TWO_PI_F * 2600.0f / sample_rate); for (int g = 0; g < STANDS; g++) delay[g] = dist_s * sample_rate * Share(g); }
  void Aim(float dist_s, float block) { for (int g = 0; g < STANDS; g++) step[g] = 0.008f * (dist_s * sample_rate * Share(g) - delay[g]) / block; }
  float Process(const float *in, float peak, float inv_peak) {
    float heard[STANDS], sum = 0.0f;
    for (int g = 0; g < STANDS; g++) {
      delay[g] += step[g];
      const int d = (int)delay[g]; const float fr = delay[g] - (float)d;
      const float a = stand_ring[((w - (uint32_t)d) & (uint32_t)(STAND_RING - 1)) * STANDS + (uint32_t)g];
      const float b = stand_ring[((w - (uint32_t)d - 1u) & (uint32_t)(STAND_RING - 1)) * STANDS + (uint32_t)g];
      heard[g] = a + fr * (b - a); sum += heard[g];
    }
    w = (w + 1u) & (uint32_t)(STAND_RING - 1);
    for (int g = 0; g < STANDS; g++) {
      float x = in[g];
      if (round > 0.001f) { dull[g] += dull_c * (heard[(g + STANDS - 1) & (STANDS - 1)] - dull[g]); x += peak * SoftClip(round * dull[g] * inv_peak); }
      stand_ring[w * (uint32_t)STANDS + (uint32_t)g] = x;
    }
    return sum;
  }
};

// 6 Claps, murmur and cheer. Everything here is at the level of 1.0 = your playing; the caller scales it.
struct Noises {
  BandPass clap, cheer, cheer2; Biquad2 murmur; uint32_t seed = 1;
  float next_clap = -1.0f, body = 0.0f, rise = 0.0f, body_c = 0.0f, rise_c = 0.0f, swell = 0.0f, hush = 0.0f, swell_c = 0.0f, hush_c = 0.0f, flutter = 1.0f; int claps_left = 0;
  float clap_g = 1.0f, murmur_g = 1.0f, cheer_g = 1.0f;
  void Init() {
    clap.Set(1500.0f, 1.0f); cheer.Set(1300.0f, 0.7f); cheer2.Set(2400.0f, 1.2f); murmur.Pass(false, 700.0f); seed = RandomBits() | 1u;
    swell_c = CoefFromMs(1000.0f * CHEER_S, sample_rate); hush_c = CoefFromMs(250.0f, sample_rate);
    clap_g = 26.0f * DbToGain(CLAP_DB); murmur_g = 18.0f * DbToGain(MURMUR_DB); cheer_g = 3.2f * DbToGain(CHEER_DB);
  }
  bool tapped = false;                                       // a tapped cheer is heard whatever Roar is set to
  void Cheer(float a) { swell += a; hush += a; if (swell > 1.2f) { swell = 1.2f; } if (hush > swell) hush = swell; }
  void Update(const Ear &ear, float drunk, bool claps) {     // once a block
    const float dt = block_ms * 0.001f, beat = ear.beat;
    if (ear.new_pick) {
      const float due = (0.5f * drunk + 0.04f * drunk * RandomPm()) * beat;                // sober: on the pick; drunk: half a beat late
      if (claps_left <= 0 || next_clap > beat) next_clap = due;
      else { float err = due - next_clap; err -= beat * roundf(err / beat); next_clap += 0.5f * (1.0f - drunk) * err; if (next_clap < 0.0f) next_clap += beat; }
      claps_left = 4;
    }
    if (claps_left > 0 && (next_clap -= dt) <= 0.0f) {
      claps_left--; next_clap += beat * (1.0f - 0.06f * drunk);
      if (claps) { const float a = (0.7f + 0.3f * Random01()) * (0.55f + 0.45f * ear.knows); body += a; rise += a; }
    }
    body_c = 1.0f / ((0.07f + 0.05f * drunk) * sample_rate); rise_c = 1.0f / ((0.004f + 0.03f * drunk) * sample_rate);
    if (swell < 0.003f) tapped = false;
    flutter += 0.02f * (1.0f + 0.8f * RandomPm() - flutter);
  }
  float White() { seed = seed * 1664525u + 1013904223u; return (float)(int32_t)seed * (1.0f / 2147483648.0f); }
  float Clap() {
    if (body < 1e-4f) return 0.0f;
    body -= body_c * body; rise -= rise_c * rise;
    return clap.Process(White()) * (body - rise) * clap_g;
  }
  float Roar(float excited, float roar, float cheer_roar) {
    swell -= swell_c * swell; hush -= hush_c * hush;
    const float n = White(), up = swell - hush;
    return flutter * (roar * murmur_g * excited * murmur.Process(n) + cheer_roar * cheer_g * up * (cheer.Process(n) + 0.5f * cheer2.Process(n)));
  }
};

// 7 PA: horn speakers and their echoes off the stands. The howl is the PA picking itself up.
DSY_SDRAM_BSS float pa_ring[65536];
struct Pa {
  Biquad2 low, high, dull; float on = 0.0f, t1 = 4000.0f, t_to = 4000.0f; uint32_t w = 0;
  float howl = 0.0f, howl_hz = 1000.0f, howl_to = 1000.0f, howl_ph = 0.0f, howl_g = 0.0f, howl_step = 0.0f;
  void Init() { low.Pass(true, PA_LOW_HZ); high.Pass(false, PA_HIGH_HZ); dull.Pass(false, 0.55f * PA_HIGH_HZ); }
  // Once a block. It takes off exponentially while a note rings, and a new pick knocks it back.
  void UpdateHowl(bool enabled, const Ear &ear, float block) {
    const float dt = block_ms * 0.001f; float want = howl;
    if (enabled && ear.notes > 0) {
      const float f = ear.list[0]; const float h = fmaxf(1.0f, roundf(HOWL_HZ / f)); howl_to = f * h;
      want = fmaxf(want, 0.004f); want += dt / HOWL_RISE_S * want * (1.0f - want);
      if (ear.new_pick) want *= 0.35f;
    } else { want -= dt / HOWL_FALL_S * want; if (want < 1e-4f) want = 0.0f; }
    howl = want; howl_step = (howl - howl_g) / block;
    howl_hz += 0.02f * (howl_to - howl_hz);
  }
  float Howl(const FarCrowd &table) {
    howl_g += howl_step; if (howl_g <= 1e-5f) return 0.0f;
    howl_ph += howl_hz / sample_rate; if (howl_ph >= 1.0f) howl_ph -= 1.0f;
    return SoftClip(1.5f * table.Sine(howl_ph) * (0.6f + 0.4f * howl_g)) * howl_g;
  }
  float Tap(float t) const { return pa_ring[(w - (uint32_t)t) & 65535u]; }
  float Process(float x, float want) {                       // x: guitar + howl
    on += 0.0006f * (want - on); t1 += 0.00008f * (t_to - t1);
    const float horn = high.Process(low.Process(x)), a = Tap(t1), b = Tap(1.63f * t1), c = Tap(2.21f * t1);
    w = (w + 1u) & 65535u;
    pa_ring[w] = horn + PA_REPEAT * dull.Process(c);
    const float pa = PA_DIRECT * x + 0.85f * horn + PA_ECHO * (0.8f * a + 0.65f * b + 0.55f * c);
    return x + on * (0.71f * pa - x);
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
Ear ear;
Choir choir;
StandMouth mouth[STANDS];
Stands stands;
SpectralFrame spectral;
FarCrowd far_crowd;
Noises noises;
Pa pa;
Biquad2 air, wet_lowcut;
OutputLimiter limiter;
TapHold fs_crowd;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k)  { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float DistTarget(float k)   { return 0.001f * DIST_MIN_MS * powf(DIST_MAX_MS / DIST_MIN_MS, k); }                // s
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
Scroll chant, feedback;
struct Blinker {                                             // LED_2: n short blinks, or one long one for 0
  float left = 0.0f; int count = 0;
  void Show(int n) { count = n; left = n > 0 ? 260.0f * (float)n : 700.0f; }
  bool Busy() const { return left > 0.0f; }
  bool Lit() { left -= block_ms; return count == 0 ? true : fmodf(left > 0.0f ? left : 0.0f, 260.0f) > 130.0f; }
};
Blinker blinker;

const float SING_TRIM = 13.0f;                              // makes "0 dB" mean the crowd is as loud as your dry signal
float crowd_k = 0.5f, level_k = 0.5f, sober_k = 0.5f, dist_k = 0.5f, roar_k = 0.5f, mix_k = 0.5f;
float param_c = 0.1f, encore_in_c = 0.01f, encore_out_c = 0.01f, duck_att = 0.1f, duck_rel = 0.01f, loud_att = 0.02f, loud_rel = 0.001f;
float encore = 0.0f, encore_boost = 1.0f, encore_dry = 0.1f, duck_floor = 0.7f, duck_env = 0.0f, last_air = 0.0f, start_gain = 0.7f, howl_gain = 0.3f, cheer_floor = 0.05f;
float live = 0.0f, loudness = 0.0f, recent = 0.0f;            // mean square of the dry now, as the crowd follows it, and lately
float dry_g = 1.0f, wet_g = 0.0f, level_g = 1.0f, sing_g = 0.0f, near_g = 1.0f, far_g = 0.0f, noise_g = 0.0f;
bool encore_held = false;

void FrameStage() {                                 // the far crowd: one share of the frame per audio block
  switch (spectral.stage) {
    case 1: spectral.Analyze(); break;
    case 2: far_crowd.Hold(spectral.re, spectral.im, FAR_RING_S + 3.0f * DistTarget(dist_k)); break;
    case 3: far_crowd.Replay(spectral.re, spectral.im); break;
    case 4: spectral.Synthesize(); break;
    case 5: break;
    default: return;
  }
  spectral.stage = spectral.stage < FRAME_STAGES ? spectral.stage + 1 : 0;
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
  const int n = size > (size_t)MAX_BLOCK ? MAX_BLOCK : (int)size; const float block = (float)n, step = 1.0f / block;
  static float dry_in[MAX_BLOCK], bus[STANDS][MAX_BLOCK];
  FrameStage();
  terrarium.Process();
  gate.Update();
  heat_boost.Update();
  fonepole(crowd_k, KnobScaled(K_CROWD), param_c);
  fonepole(level_k, KnobScaled(K_LEVEL), param_c);
  fonepole(sober_k, KnobScaled(K_SOBER), param_c);
  fonepole(dist_k, KnobScaled(K_DIST), param_c);
  fonepole(roar_k, KnobScaled(K_ROAR), param_c);
  fonepole(mix_k, KnobScaled(K_MIX), param_c);
  if (chant.Update(terrarium.Switch(SW_CHANT), CHANTS)) blinker.Show(chant.at + 1);
  if (feedback.Update(terrarium.Switch(SW_FEEDBACK), 4)) blinker.Show(feedback.at);
  const bool crowd_fb = feedback.at == 1 || feedback.at == 3, howl_fb = feedback.at >= 2;
  fs_crowd.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));               // tap = cheer, hold = encore
  encore_held = fs_crowd.holding;
  fonepole(encore, encore_held ? 1.0f : 0.0f, encore_held ? encore_in_c : encore_out_c);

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
  if (live > loudness) loudness += loud_att * (live - loudness); else if (!encore_held) loudness += loud_rel * (live - loudness);
  if (encore_held && loudness < 0.5f * recent) loudness += loud_att * (0.5f * recent - loudness);
  recent = loudness > recent ? loudness : recent + 0.0002f * (loudness - recent);   // 5 s
  const float loud = sqrtf(loudness), lately = sqrtf(recent);

  // 3 the ear
  const float drunk = 1.0f - sober_k, dist = DistTarget(dist_k);
  ear.Update(listener.picked, encore_held); listener.picked = false;
  if (ear.new_pick) for (int g = 0; g < STANDS; g++) mouth[g].wait = (0.05f + 0.2f * drunk * mouth[g].late) * (1.0f - 0.4f * ear.knows);
  if (ear.cheer_now) noises.Cheer(0.3f + 0.7f * ear.knows);
  if (fs_crowd.tapped) { noises.Cheer(1.0f); noises.tapped = true; }

  // 4-5 the singers
  choir.Update(ear, crowd_k, drunk, encore, block);
  memset(bus, 0, sizeof(bus));
  choir.Sing(bus, n);
  static const float glide = 1.0f - expf(-block_ms / 20.0f), lip = 1.0f - expf(-block_ms / 12.0f);
  for (int g = 0; g < STANDS; g++) {
    StandMouth &m = mouth[g]; m.Update(chant.at, glide, lip);
    for (int i = 0; i < n; i++) { const float x = bus[g][i]; bus[g][i] = (m.band[0].Process(x) + m.a2 * m.band[1].Process(x) + m.a3 * m.band[2].Process(x)) * m.open; }
  }

  // targets for this block
  noises.Update(ear, drunk, terrarium.Switch(SW_CLAPS));
  stands.Aim(dist, block); fonepole(stands.round, crowd_fb ? CROWD_FEEDBACK : 0.0f, 0.02f);
  pa.UpdateHowl(howl_fb, ear, block); pa.t_to = fclamp((0.06f + 0.5f * dist) * sample_rate, 100.0f, 29000.0f);
  const float air_hz = 12000.0f / (1.0f + dist / 0.12f);                     // duller with distance
  if (fabsf(air_hz - last_air) > 0.01f * air_hz) { last_air = air_hz; air.Pass(false, air_hz); }
  const float knows = Lerp(ear.knows, 1.0f, encore);
  const float sing_to = SING_TRIM * CHANT_TRIM[chant.at] * loud * Lerp(start_gain, 1.0f, knows) / sqrtf(fmaxf((float)choir.active, 1.0f));
  const float near_to = 1.0f - 0.5f * crowd_k, far_to = FAR_LEVEL * crowd_k;
  const float ref = loud + 1e-5f, now_ratio = fminf(1.0f, sqrtf(live) / ref);
  fonepole(duck_env, now_ratio, now_ratio > duck_env ? duck_att : duck_rel);
  const float duck = Lerp(1.0f, duck_floor, duck_env * (1.0f - encore));
  const float dry_to = DryTarget(mix_k) * Lerp(1.0f, encore_dry, encore);
  const float wet_to = Lerp(WetTarget(mix_k), full_gain * encore_boost, encore) * duck;
  const float cheer_level = fmaxf(lately, cheer_floor), cheer_roar = fmaxf(roar_k, noises.tapped ? 0.6f : 0.0f);
  const float dry_step = (dry_to - dry_g) * step, wet_step = (wet_to - wet_g) * step, level_step = (LevelTarget(level_k) - level_g) * step;
  const float sing_step = (sing_to - sing_g) * step, near_step = (near_to - near_g) * step, far_step = (far_to - far_g) * step, noise_step = (cheer_level - noise_g) * step;
  const float peak = 2.5f * lately + 1e-4f, inv_peak = 1.0f / peak, pa_to = terrarium.Switch(SW_PA) ? 1.0f : 0.0f;

  for (int i = 0; i < n; i++) {
    sing_g += sing_step; near_g += near_step; far_g += far_step; noise_g += noise_step;
    const float clap = 0.7f * noises.Clap() * noise_g * (lately > 0.003f ? 1.0f : 0.0f);
    float row[STANDS]; for (int g = 0; g < STANDS; g++) row[g] = bus[g][i] * sing_g;
    row[1] += clap; row[2] += clap;
    const float near_crowd = air.Process(0.5f * stands.Process(row, peak, inv_peak));       // 6
    const float far = spectral.Push(near_crowd);
    if (spectral.due) spectral.Capture();
    const float roar = noise_g * noises.Roar(ear.excited, roar_k, cheer_roar);
    const float wet = near_g * near_crowd + far_g * far + roar;
    const float guitar = pa.Process(dry_in[i] + howl_gain * lately * pa.Howl(far_crowd), pa_to);   // 7
    dry_g += dry_step; wet_g += wet_step; level_g += level_step;
    const float mixed = dry_g * guitar + wet_g * wet_lowcut.Process(wet);                    // 8
    const float safe = limiter.Process(level_g * out_cond.Process(mixed));                   // 9
    out[0][i] = terrarium.Output(in[0][i], safe);                                            // bypass = untouched input
    out[1][i] = out[0][i];                                                                   // mirrored
  }
  terrarium.SetLed(LED_2, blinker.Busy() ? blinker.Lit() : ear.knows > 0.4f || encore_held);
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
  memset(stand_ring, 0, sizeof(stand_ring)); memset(pa_ring, 0, sizeof(pa_ring));   // the big memory powers up full of junk
  terrarium.Init();
  StartHardwareRandom();
  delay(2);                                          // let it gather a little noise before the crowd is dealt
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  param_c = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  encore_in_c = CoefFromMs(ENCORE_IN_MS, block_rate); encore_out_c = CoefFromMs(ENCORE_OUT_MS, block_rate);
  duck_att = CoefFromMs(DUCK_ATTACK_MS, block_rate); duck_rel = CoefFromMs(DUCK_RELEASE_MS, block_rate);
  loud_att = CoefFromMs(LEVEL_ATTACK_MS, block_rate); loud_rel = CoefFromMs(500.0f * LEVEL_RELEASE_S, block_rate);
  noon_gain = DbToGain(CROWD_AT_NOON_DB); full_gain = DbToGain(CROWD_FULL_DB); start_gain = DbToGain(START_DB);
  encore_boost = DbToGain(ENCORE_BOOST_DB); encore_dry = DbToGain(ENCORE_DRY_DB); duck_floor = DbToGain(-DUCK_DB);
  howl_gain = 1.41f * DbToGain(HOWL_DB); cheer_floor = DbToGain(CHEER_FLOOR_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  crowd_k = KnobScaled(K_CROWD); level_k = KnobScaled(K_LEVEL); sober_k = KnobScaled(K_SOBER);
  dist_k = KnobScaled(K_DIST); roar_k = KnobScaled(K_ROAR); mix_k = KnobScaled(K_MIX);
  level_g = LevelTarget(level_k); dry_g = DryTarget(mix_k); wet_g = WetTarget(mix_k);
  PolyInit(sample_rate);
  gate.Init(); heat_boost.Init(); listener.Init(); choir.Init(); spectral.Init((int)block); far_crowd.Init(); noises.Init(); pa.Init(); limiter.Init();
  stands.Init(DistTarget(dist_k));
  for (int g = 0; g < STANDS; g++) { mouth[g].late = 0.5f + 0.5f * Random01(); mouth[g].scale = 0.94f + 0.06f * (float)g; }
  air.Pass(false, 5000.0f); wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  PolyAnalyse();                                     // returns at once unless new samples are waiting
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
