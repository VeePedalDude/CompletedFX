// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// Tesseract - a reverb built on a turning 4D hypercube
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono.
// Single file: the Terrarium hardware support is pasted in below, no extra
// headers to keep next to it.
//
// CONTROLS
//   KNOB_1 (A1) Mix      CCW dry only - noon = both full - CW wet only
//   KNOB_2 (A2) Decay    tail length, DECAY_MIN_S .. DECAY_MAX_S
//   KNOB_3 (A3) Size     scales every reflection time and tail line
//   KNOB_4 (A4) Tone     noon = flat; CCW darker, CW brighter
//   KNOB_5 (A5) Rate     how fast the tesseract turns (RATE_MIN_HZ .. RATE_MAX_HZ turns per second)
//   KNOB_6 (A6) Grains   level of the pitched grains taken off the reflections
//   SWITCH_1 (D10)       Octave-up grains on
//   SWITCH_2 (D9)        Reverse grains on
//                        Both ON: each grain is decided by where its reflection sits right now -
//                        outer half of the shape (w > 0) = octave up, inner cube (w < 0) = reverse.
//                        Both OFF: no grains (KNOB_6 does nothing).
//   SWITCH_3 (D8)        Rotation: OFF = one plane (XW, the classic animation)
//                                  ON  = two planes at once (XW + YZ, the double / Clifford rotation)
//   SWITCH_4 (D7)        Shimmer: grains are taken from the reverb tail and fed back, so they stack
//                        (needs SWITCH_1 or SWITCH_2 on; amount = KNOB_6)
//   FOOTSWITCH_1 (D25)   tap = bypass (10 ms crossfade)       LED_1 (D22) lit when the effect is on
//   FOOTSWITCH_2 (D26)   tap = Freeze on/off. While frozen your guitar gets the effect's compressor,
//                        colour and a simple echo, so it keeps the character over the frozen pad
//   BOTH held            Infinite delay: the echo holds what it has forever while you play over it.
//                        Let go of either one to release it (the repeats then fade away).
//                        Taps act when you let go, so pressing both never toggles bypass or freeze.
//   LED_2 (D23)          solid when frozen, fast blink while infinite; otherwise it blinks with the
//                        rotation (lit while corner 0 is on the outer side)
//
// SIGNAL FLOW
//   in[0] -> [0 Input conditioning + soft gate] = dry
//   dry -> [P1 Pre compressor] -> [P2 Pre colour: geometry saturator] -> [1 Input history]
//       -> [2 80 reflections] -> [3 16-line tail] -> [5 Tone + wet low cut]
//       -> [Q1 Post colour: geometry resonance] -> [Q2 Post dynamics: glue + duck] = wet
//   dry (frozen: compressed + coloured + [E Echo]) and wet -> [6 Mix]
//       -> [7 Output conditioning] -> [8 Limiter] -> bypass -> out[0]
//   Side paths: history (or tail, SWITCH_4) -> [4 Grains] -> into [3] and into the wet mix
//               tail -> [9 Feedback bus: low cut, high cut, limiter] -> grains (Shimmer)
//
// THE COLOUR STAGES FOLLOW THE SHAPE
//   Swell = how big the +W cube's shadow is right now: the inner cube growing into the outer
//   cube, the moment every tesseract animation is known for (0 = smallest, 1 = biggest).
//   Twist = where the +X cube sits in w (0 = far side, 1 = near side), a quarter turn apart.
//   Pre colour: drive rises with Swell; the even-harmonic lean flips side with Twist.
//   Post colour: a resonant peak on the wet glides up with Swell; its height follows Twist.
//
// THE GEOMETRY (all computed, nothing faked)
//   A tesseract with half-edge 1 has its centre at the origin. Every one of its parts has a centre
//   whose coordinates are -1, 0 or +1, with as many zeros as the part has dimensions:
//     16 corners (no zeros), 32 edges (one zero), 24 square faces (two zeros), 8 cubes (three zeros)
//   = 80 parts = 3^4 - 1. Each part is one reflection.
//   Rotation: the classic animation turns the shape in the XW plane (x and w trade places):
//       x' = x cos a - w sin a,   w' = x sin a + w cos a
//   SWITCH_3 adds the YZ plane turning at the same speed (a double rotation).
//   Projection: the warp you see in the animations (the inner cube swelling out until it becomes the
//   outer cube) is the 4D perspective projection. The eye sits on the w axis at EYE_DISTANCE:
//       s = EYE / (EYE - w'),   shadow point = s * (x', y', z')
//   Each reflection's time is the distance from the centre to its shadow point, so reflections
//   stretch and shrink as the parts swing through w. Its level follows s (closer to the eye looks
//   bigger and sounds louder). Its sign alternates with dimension: + corners, - edges, + faces, - cubes,
//   following the tesseract's Euler count 16 - 32 + 24 - 8 = 0.
//   Tail: one delay line per corner (16). Their mixing matrix is the 16x16 Hadamard, done as four
//   butterfly passes, one per axis X, Y, Z, W: each pass trades energy along the 8 edges that point
//   that way, so the sound literally travels the tesseract's 32 edges. Each line's length comes from
//   its corner's rest-pose shadow distance, swings gently with its corner's s, and its in/out level
//   swells with s too.
//   Speed limit: a moving reflection bends pitch. The faster the turn, the more the swing is pulled
//   in toward each reflection's rest-pose time, so the bend never passes ER_MAX_CENTS (LATE_MAX_CENTS for
//   the tail). Slow rates show the full geometry; fast rates are a tighter shimmer.
//   A fixed rest tilt (REST_TILT_*) turns the shape off its axes first, so no two reflections land
//   on exactly the same time.
//
// HOW IT RUNS
//   loop() is the "compiler": it turns the shape, projects it and works out every reflection time,
//   level and tail setting for the next 4 ms frame. The audio callback is the "player": it glides
//   from the last frame to the new one sample by sample. If loop() is ever late, the player holds.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (host estimate, not timed on a pedal): about 85-100% of CemeteryVerb's load on the same test rig
//   (host timing only; listen for strain on the pedal before raising counts or adding stages).
//   Memory: tail lines in SDRAM (515 KB); input history, grain and echo buffers in internal RAM (320 KB).
//   Latency: 1 ms (the output limiter looks ahead).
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

// --- 0 Input conditioning -------------------------------------------------------------
const float PRE_BOOST_DB      = 0.0f;     // dB. Gain into the pedal (dry and effect). Safe -12..+18
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz. Ultra-low roll-off (12 dB/oct). Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz. Ultra-high roll-off (12 dB/oct). Safe 10000..20000
const float GATE_THRESHOLD_DB = -60.0f;   // dBFS. Below this the soft gate starts turning noise down. Safe -90..-45
const float GATE_RATIO        = 2.0f;     // every 1 dB under the threshold becomes this many dB. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB. Most the gate will ever turn down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Detector release. Safe 10..100
const float GATE_OPEN_MS      = 1.0f;     // ms. How fast it opens when you play. Safe 0.5..5
const float GATE_CLOSE_MS     = 150.0f;   // ms. How gently it closes. Safe 50..500

// --- P Pre dynamics + colour (feeds the reverb; also the guitar while frozen) ------------------
const float PRE_COMP_THRESH_DB = -20.0f;  // dBFS. Compressor threshold. Safe -40..-10
const float PRE_COMP_RATIO    = 2.5f;     // Safe 1 (off) .. 8
const float PRE_COMP_ATTACK_MS = 6.0f;    // ms. Lower = more pick snap squashed. Safe 1..30
const float PRE_COMP_RELEASE_MS = 150.0f; // ms. Safe 50..600
const float PRE_COMP_MAKEUP_DB = 4.0f;    // dB. Gets back what the compressor takes. Safe 0..12
const float PRE_DRIVE_MIN_DB  = 2.0f;     // dB. Saturator drive when the inner cube is smallest. Safe 0..12
const float PRE_DRIVE_MAX_DB  = 9.0f;     // dB. Drive when it has swollen into the outer cube. Safe 0..18
const float PRE_ASYM          = 0.25f;    // even-harmonic lean, flips side with Twist. Safe 0..0.5

// --- Q Post colour + dynamics (wet only) ----------------------------------------------------
const float POST_PEAK_LO_HZ   = 350.0f;   // Hz. Resonance at the smallest Swell. Safe 150..1000
const float POST_PEAK_HI_HZ   = 2400.0f;  // Hz. Resonance at the biggest Swell. Safe 1000..5000
const float POST_PEAK_MIN_DB  = 1.5f;     // dB. Peak height with the +X cube far away. Safe 0..6
const float POST_PEAK_MAX_DB  = 5.0f;     // dB. Peak height with it near. Safe 0..9
const float POST_PEAK_Q       = 0.9f;     // width (higher = narrower, more vocal). Safe 0.5..3
const float GLUE_THRESH_DB    = -24.0f;   // dBFS. Wet glue compressor threshold. Safe -40..-6
const float GLUE_RATIO        = 1.6f;     // Safe 1 (off) .. 4
const float GLUE_ATTACK_MS    = 20.0f;    // ms. Safe 5..60
const float GLUE_RELEASE_MS   = 250.0f;   // ms. Safe 80..1000
const float GLUE_MAKEUP_DB    = 3.0f;     // dB. Gets back what the glue takes. Safe 0..8
const float DUCK_DB           = 3.0f;     // dB. How far the wet dips while you play hard. Safe 0 (off) .. 12
const float DUCK_THRESH_DB    = -18.0f;   // dBFS. Playing level where the full dip is reached. Safe -36..-6
const float DUCK_RELEASE_MS   = 400.0f;   // ms. How fast the wet blooms back after you stop. Safe 100..1500

// --- E Freeze echo + Infinite (FOOTSWITCH_2, both footswitches) -------------------------------
const float ECHO_MS           = 375.0f;   // ms. Echo time. Safe 80..650 (buffer limit)
const float ECHO_FEEDBACK     = 0.35f;    // repeats. Safe 0..0.8
const float ECHO_LEVEL_DB     = -5.0f;    // dB. Echoes under your playing. Safe -18..0
const float ECHO_LOWCUT_HZ    = 150.0f;   // Hz. Repeats lose low end. Safe 60..400
const float ECHO_HICUT_HZ     = 3500.0f;  // Hz. Repeats darken. Safe 1500..8000
const float ECHO_FADE_MS      = 1500.0f;  // ms. Echo fades out after you unfreeze / let go of Infinite. Safe 200..4000
const float INFINITE_FADE_MS  = 20.0f;    // ms. Glide into / out of the held loop. Safe 5..80

// --- 1 The tesseract ---------------------------------------------------------------------
const float EYE_DISTANCE      = 4.0f;     // half-edges. 4D eye on the w axis. Lower = stronger warp
                                          // (inner cube smaller, swells harder). Safe 3..8 (must stay above 2)
const float REST_TILT_XY_DEG  = 18.0f;    // degrees. Fixed tilt before the turn, so no two reflections or tail
const float REST_TILT_ZW_DEG  = 48.1f;    //   lines start on the same time. These four were searched for the
const float REST_TILT_XZ_DEG  = 37.2f;    //   widest spacing; others work, but avoid multiples of 45
const float REST_TILT_YW_DEG  = 41.6f;

// --- 2 Rotation (KNOB_5) --------------------------------------------------------------------
const float RATE_MIN_HZ       = 0.01f;    // turns per second at KNOB_5 fully CCW. Safe 0.002..0.05
const float RATE_MAX_HZ       = 0.5f;     // turns per second at KNOB_5 fully CW. Safe 0.1..1.5
const float RATE_GLIDE_MS     = 300.0f;   // ms. How fast the rate follows the knob. Safe 50..1000
const float ER_MAX_CENTS      = 12.0f;    // cents. Pitch-bend ceiling of the moving reflections: higher = more swirl
                                          // on held notes (12 = about the level wobble of CemeteryVerb). Safe 4..30
const float LATE_MAX_CENTS    = 4.0f;     // cents. Pitch-bend ceiling of the tail lines. Safe 1..10
const int   FRAME_BLOCKS      = 4;        // audio blocks per geometry frame (4 = 4 ms). Safe 2..8

// --- 3 Reflections --------------------------------------------------------------------------
const float ER_MIN_MS         = 4.0f;     // ms. Time of a reflection at the very centre. Safe 1..20
const float ER_SPAN_MS        = 90.0f;    // ms. Extra time of the farthest reflection at Size noon. Safe 30..130
const float ER_LEVEL_CORNER   = 1.0f;     // relative level of the 16 corners. Safe 0..1.5
const float ER_LEVEL_EDGE     = 0.75f;    // relative level of the 32 edges. Safe 0..1.5
const float ER_LEVEL_FACE     = 0.55f;    // relative level of the 24 faces. Safe 0..1.5
const float ER_LEVEL_CUBE     = 0.45f;    // relative level of the 8 cubes. Safe 0..1.5
const float ER_PERSPECTIVE    = 1.5f;     // how hard level follows apparent size (level ~ s^this). Safe 0..3
const float ER_LEVEL_DB       = -3.0f;    // dB. Reflections in the wet mix. Safe -18..+6
const float ER_TO_TAIL        = 1.0f;     // how much of the reflections feed the tail. Safe 0.3..1.5
const float WET_LOWCUT_HZ     = 60.0f;    // Hz. Two-pole low cut on the tail's feed and on the wet mix: stops sub-bass
                                          // building up in a long tail (7-string low B = 62 Hz stays). Safe 30..150

// --- 3 Tail (16 lines, one per corner) ------------------------------------------------------
const float LATE_MIN_MS       = 29.0f;    // ms. Shortest line at Size noon. Safe 15..50
const float LATE_MAX_MS       = 89.0f;    // ms. Longest line at Size noon. Safe 50..100 (buffer limit)
const float LATE_WARP         = 0.02f;    // fraction a line's length swings with its corner's s (slow rates). Safe 0..0.03
const float LATE_SWELL        = 0.35f;    // how much a line's in/out level swells with its corner's s. Safe 0..0.8
const float LATE_LEVEL_DB     = -6.0f;    // dB. Tail in the wet mix. Safe -18..+6
const float DECAY_MIN_S       = 0.6f;     // s. Decay (RT60) at KNOB_2 fully CCW. Safe 0.2..2
const float DECAY_MAX_S       = 25.0f;    // s. Decay at KNOB_2 fully CW. Safe 5..60
const float DECAY_HI_RATIO    = 0.55f;    // top-end decay as a fraction of the main decay. Safe 0.2..1
const float SIZE_MIN_X        = 0.5f;     // size multiplier at KNOB_3 fully CCW. Safe 0.3..1
const float SIZE_MAX_X        = 1.5f;     // size multiplier at KNOB_3 fully CW. Safe 1..1.5 (buffer limit)
const float SIZE_GLIDE_MS     = 400.0f;   // ms. Slow on purpose: size moves bend pitch. Safe 100..2000
const float FREEZE_GAIN       = 0.99999f; // loop gain when frozen. Keep < 1.0
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of freeze. Safe 50..500

// --- 4 Grains (KNOB_6, SWITCH_1/2/4) --------------------------------------------------------
const float GRAIN_MS          = 110.0f;   // ms. Grain length. Safe 40..160 (grain buffer limit)
const float GRAIN_OVERLAP     = 3.0f;     // grains sounding at once. Safe 1..6 (8 voices)
const int   GRAIN_STRIDE      = 37;       // steps through the 80 parts this many at a time (must share no factor with 80). Safe 3, 7, 11, 13, 37...
const float GRAIN_DIRECT      = 0.7f;     // grains heard straight in the wet mix. Safe 0..1.5
const float GRAIN_SEND        = 0.8f;     // grains sent into the tail. Safe 0..2
const float GRAIN_CURVE       = 2.0f;     // KNOB_6 taper: 2 = finer control at low amounts
const float GRAIN_LOWPASS_HZ  = 6000.0f;  // Hz. 12 dB/oct cut on the grains (tames octave-up fizz). Safe 2500..12000
const float SHIMMER_FB_MAX    = 0.9f;     // SWITCH_4: feedback at full KNOB_6. Safe 0.2..1.3 (high = climbs, rides the loop limiter)

// --- 5 Tone ------------------------------------------------------------------------------------
const float TONE_SHELF_HZ     = 2500.0f;  // Hz. Where the tone knob tilts. Safe 1000..6000
const float TONE_RANGE_DB     = 9.0f;     // dB cut/boost at the knob ends. Safe 3..12

// --- 7 Output conditioning ------------------------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 10000..20000

// --- 8 Output limiter -------------------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- 9 Feedback bus (Shimmer) ------------------------------------------------------------------
const float FB_LOWCUT_HZ      = 180.0f;   // Hz. Two-pole low cut in the loop. Safe 80..400
const float FB_HICUT_HZ       = 7000.0f;  // Hz. High cut in the loop. Safe 3000..16000
const float FB_CEILING_DB     = -22.0f;   // dBFS. How loud a regenerating loop may get. Safe -30..-6
const float FB_RELEASE_MS     = 400.0f;   // ms. Loop limiter release. Safe 50..2000

// --- Feel / knobs -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Tone / Grains follow speed. Safe 5..100
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int SW_OCT_UP  = SWITCH_1;   // D10
const int SW_REVERSE = SWITCH_2;   // D9
const int SW_DOUBLE  = SWITCH_3;   // D8
const int SW_SHIMMER = SWITCH_4;   // D7

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int PARTS     = 80;      // 16 corners + 32 edges + 24 faces + 8 cubes
const int CORNERS   = 16;
const int HIST_LEN  = 16384;   // input history for the reflections: 341 ms (internal RAM)
const int GRAIN_LEN = 32768;   // grain source: 683 ms (internal RAM)
const int GRAIN_VOICES = 8;
const int LINE_LEN  = 8192;    // per tail line: 170 ms (SDRAM)
const int LINE_PAD  = 40;      // first 3 = guard copy; the rest keeps the 16 lines off the same cache slots
float hist_mem[HIST_LEN];
float grain_mem[GRAIN_LEN];
const int ECHO_LEN = 32768;    // freeze echo: 683 ms (internal RAM)
float echo_mem[ECHO_LEN];
float DSY_SDRAM_BSS line_mem[CORNERS][LINE_LEN + LINE_PAD];

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;

float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float CentsToBend(float cents) { return powf(2.0f, cents / 1200.0f) - 1.0f; }   // fractional speed change
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
// tanh-shaped soft clip (rational, flat at +-1 beyond +-3) and its slope
float Clip(float x) { if (x > 3.0f) return 1.0f; if (x < -3.0f) return -1.0f; const float x2 = x * x; return x * (27.0f + x2) / (27.0f + 9.0f * x2); }
float ClipSlope(float x) { const float h = 1e-3f; return (Clip(x + h) - Clip(x - h)) / (2.0f * h); }

// Circular buffer on a fixed memory block. Delay 0 = newest sample.
struct Ring {
  float *buf = nullptr; int mask = 0, w = 0;
  void Init(float *mem, int len) { buf = mem; mask = len - 1; w = 0; memset(buf, 0, sizeof(float) * len); }
  void Write(float x) { buf[w] = x; w = (w + 1) & mask; }
  float Read(float d) const {                       // linear interpolation
    const int i = (int)d; const float f = d - (float)i;
    const float a = buf[(w - 1 - i) & mask], b = buf[(w - 2 - i) & mask];
    return a + f * (b - a);
  }
};

// RBJ biquads: shelves and 2nd-order Butterworth cuts, transposed direct form II.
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

// 0 / 7 Conditioning: boost, then ultra-low and ultra-high roll-off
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

// -----------------------------------------------------------------------------
// TESSERACT GEOMETRY (built in setup(), turned and projected in loop())
// -----------------------------------------------------------------------------
float part_p[PARTS][4];      // centre of each part after the rest tilt
int   part_dim[PARTS];       // 0 corner, 1 edge, 2 face, 3 cube
float part_level[PARTS];     // signed level: Euler sign x ER_LEVEL_* (before perspective)
float part_r_rest[PARTS];    // shadow distance in the rest pose (the turn starts here)
float corner_s_mean[CORNERS];
int   corner_part[CORNERS];  // part index of corner with bit pattern b (bit k set = coordinate k is +1)
int   corner_line[CORNERS];  // tail line length in samples at Size 1
float r_ref = 1.0f;          // farthest shadow distance seen in a turn (sets ER_SPAN_MS)
float max_dr = 1.0f;         // steepest change of a shadow distance per radian (either rotation mode)
float max_ds_rel = 1.0f;     // steepest change of a corner's s / its mean, per radian
float er_norm = 1.0f;        // keeps the 80 reflections at about unit loudness
int   cell_w = 0, cell_x = 0;  // the +W cube and the +X cube (drive the colour stages)
float swell_lo = 0.5f, swell_hi = 2.0f;   // range of the +W cube's s over a turn

void Rotate(const float *p, float a, float b, float *o) {       // XW by a, then YZ by b
  const float ca = cosf(a), sa = sinf(a), cb = cosf(b), sb = sinf(b);
  o[0] = p[0] * ca - p[3] * sa; o[3] = p[0] * sa + p[3] * ca;
  o[1] = p[1] * cb - p[2] * sb; o[2] = p[1] * sb + p[2] * cb;
}
void Project(const float *o, float &s, float &r) {               // 4D perspective, eye on the w axis
  s = EYE_DISTANCE / (EYE_DISTANCE - o[3]);
  r = s * sqrtf(o[0] * o[0] + o[1] * o[1] + o[2] * o[2]);
}
void TurnPlane(float *p, int i, int j, float deg) {
  const float a = deg * PI_F / 180.0f, c = cosf(a), s = sinf(a), x = p[i], y = p[j];
  p[i] = x * c - y * s; p[j] = x * s + y * c;
}
bool IsPrime(int n) { if (n < 2) return false; for (int k = 2; k * k <= n; k++) if (n % k == 0) return false; return true; }

void BuildTesseract() {
  int n = 0;
  for (int code = 0; code < 81; code++) {                        // every point of {-1,0,1}^4 but the centre
    float p[4]; int zeros = 0, bits = 0, c = code;
    for (int k = 0; k < 4; k++) { const int v = c % 3 - 1; c /= 3; p[k] = (float)v; if (v == 0) zeros++; if (v > 0) bits |= 1 << k; }
    if (zeros == 4) continue;
    const float lev[4] = {ER_LEVEL_CORNER, ER_LEVEL_EDGE, ER_LEVEL_FACE, ER_LEVEL_CUBE};
    part_dim[n] = zeros;
    part_level[n] = ((zeros & 1) ? -1.0f : 1.0f) * lev[zeros];   // Euler sign: + - + -
    if (zeros == 0) corner_part[bits] = n;
    if (zeros == 3 && p[3] > 0.0f) cell_w = n;
    if (zeros == 3 && p[0] > 0.0f) cell_x = n;
    TurnPlane(p, 0, 1, REST_TILT_XY_DEG); TurnPlane(p, 2, 3, REST_TILT_ZW_DEG);
    TurnPlane(p, 0, 2, REST_TILT_XZ_DEG); TurnPlane(p, 1, 3, REST_TILT_YW_DEG);
    for (int k = 0; k < 4; k++) part_p[n][k] = p[k];
    n++;
  }
  // one full turn, both modes, numerically: averages, extremes and steepest slopes
  const int STEPS = 720; const float da = 2.0f * PI_F / (float)STEPS;
  float s_sum[CORNERS] = {0}, r_prev[2][PARTS], s_prev[2][CORNERS];
  float energy = 0.0f; r_ref = 0.0f; max_dr = 0.0f;
  float ds_max[CORNERS] = {0};
  for (int st = 0; st <= STEPS; st++) {
    const float a = da * (float)st;
    for (int mode = 0; mode < 2; mode++) {
      float e = 0.0f;
      for (int i = 0; i < PARTS; i++) {
        float o[4], s, r; Rotate(part_p[i], a, mode ? a : 0.0f, o); Project(o, s, r);
        if (st > 0) max_dr = fmaxf(max_dr, fabsf(r - r_prev[mode][i]) / da);
        r_prev[mode][i] = r; r_ref = fmaxf(r_ref, r);
        if (st == 0) part_r_rest[i] = r;
        if (mode == 0 && st < STEPS) { const float g = part_level[i] * powf(s, ER_PERSPECTIVE); e += g * g; }
      }
      for (int b = 0; b < CORNERS; b++) {
        float o[4], s, r; Rotate(part_p[corner_part[b]], a, mode ? a : 0.0f, o); Project(o, s, r);
        if (st > 0) ds_max[b] = fmaxf(ds_max[b], fabsf(s - s_prev[mode][b]) / da);
        s_prev[mode][b] = s;
        if (mode == 0 && st < STEPS) s_sum[b] += s;
      }
      if (mode == 0 && st < STEPS) energy += e;
      { float o[4], s, r; Rotate(part_p[cell_w], a, mode ? a : 0.0f, o); Project(o, s, r);
        if (st == 0 && mode == 0) { swell_lo = s; swell_hi = s; }
        swell_lo = fminf(swell_lo, s); swell_hi = fmaxf(swell_hi, s); }
    }
  }
  er_norm = 1.0f / sqrtf(energy / (float)STEPS);
  max_ds_rel = 0.0f;
  for (int b = 0; b < CORNERS; b++) { corner_s_mean[b] = s_sum[b] / (float)STEPS; max_ds_rel = fmaxf(max_ds_rel, ds_max[b] / corner_s_mean[b]); }
  // tail lines: each corner's rest-pose shadow distance mapped onto LATE_MIN..MAX, then the nearest
  // unused prime number of samples (no two lines share a length or a common factor)
  float lo = 1e9f, hi = 0.0f;
  for (int b = 0; b < CORNERS; b++) { lo = fminf(lo, part_r_rest[corner_part[b]]); hi = fmaxf(hi, part_r_rest[corner_part[b]]); }
  for (int b = 0; b < CORNERS; b++) {
    const float t = (part_r_rest[corner_part[b]] - lo) / fmaxf(hi - lo, 1e-6f);
    int len = (int)((LATE_MIN_MS + (LATE_MAX_MS - LATE_MIN_MS) * t) * 0.001f * sample_rate);
    for (;; len++) {
      if (!IsPrime(len)) continue;
      bool used = false; for (int q = 0; q < b; q++) used = used || corner_line[q] == len;
      if (!used) break;
    }
    corner_line[b] = len;
  }
}

// One geometry frame: everything the player needs for the next FRAME_BLOCKS blocks
struct Frame {
  float er_d[PARTS], er_g[PARTS];          // reflection time (samples) and signed level
  float late_d[CORNERS], late_g[CORNERS];  // tail line read time (samples) and in/out level
  float fa[CORNERS], fb[CORNERS];          // tail decay filter per line
  uint8_t inner[PARTS];                    // 1 = part is on the inner side (w < 0) right now
  bool led;                                // corner 0 on the outer side
  float sat_k, sat_kb, sat_off, sat_norm;  // pre colour saturator
  float pk_b0, pk_b1, pk_b2, pk_a1, pk_a2;  // post colour resonance
};
Frame frame_next;                 // written by loop() while frame_ready is false
volatile bool frame_ready = false;
#define COMPILER_FENCE() __asm__ volatile("" ::: "memory")

// The compiler (loop() side): turns the shape one frame on and fills frame_next
struct Compiler {
  float a = 0.0f, b = 0.0f;                // rotation angles (rad): XW, YZ
  float rate = 0.1f, size = 1.0f;          // smoothed
  float set_decay = -1.0f, set_size = -1.0f;
  float c_rate = 0.01f, c_size = 0.01f, frame_s = 0.004f;
  void Init(float frame_rate) {
    c_rate = CoefFromMs(RATE_GLIDE_MS, frame_rate); c_size = CoefFromMs(SIZE_GLIDE_MS, frame_rate);
    frame_s = 1.0f / frame_rate;
  }
  void Compute(Frame &f, float rate_t, float size_t_, float decay_s, bool dbl) {
    fonepole(rate, rate_t, c_rate); fonepole(size, size_t_, c_size);
    const float w = 2.0f * PI_F * rate;                                // rad per second
    a += w * frame_s; if (a > 2.0f * PI_F) a -= 2.0f * PI_F;
    if (dbl) { b += w * frame_s; if (b > 2.0f * PI_F) b -= 2.0f * PI_F; }   // YZ only turns in double mode
    // speed limit: how far each reflection may swing from its average at this rate
    const float w_smp = w / sample_rate;
    const float span = ER_SPAN_MS * 0.001f * sample_rate * size / r_ref;     // samples per unit distance
    const float er_bend = w_smp * span * max_dr;                           // speed change at full swing
    const float er_swing = fminf(1.0f, CentsToBend(ER_MAX_CENTS) / fmaxf(er_bend, 1e-9f));
    const float er_min = ER_MIN_MS * 0.001f * sample_rate;
    for (int i = 0; i < PARTS; i++) {
      float o[4], s, r; Rotate(part_p[i], a, b, o); Project(o, s, r);
      f.er_d[i] = er_min + span * (part_r_rest[i] + er_swing * (r - part_r_rest[i]));
      f.er_g[i] = part_level[i] * powf(s, ER_PERSPECTIVE) * er_norm;
      f.inner[i] = o[3] < 0.0f ? 1 : 0;
    }
    const float late_bend = w_smp * (LATE_MAX_MS * 0.001f * sample_rate * size) * LATE_WARP * max_ds_rel;
    const float late_swing = fminf(1.0f, CentsToBend(LATE_MAX_CENTS) / fmaxf(late_bend, 1e-9f));
    for (int c = 0; c < CORNERS; c++) {
      float o[4], s, r; Rotate(part_p[corner_part[c]], a, b, o); Project(o, s, r);
      const float rel = s / corner_s_mean[c] - 1.0f;
      f.late_d[c] = (float)corner_line[c] * size * (1.0f + LATE_WARP * late_swing * rel) - 2.0f;
      f.late_g[c] = fclamp(1.0f + LATE_SWELL * rel, 0.3f, 2.0f);
      if (c == 0) f.led = o[3] > 0.0f;
    }
    // colour stages from Swell (+W cube shadow size) and Twist (+X cube depth)
    {
      float o[4], s, r; Rotate(part_p[cell_w], a, b, o); Project(o, s, r);
      const float swell = fclamp((s - swell_lo) / fmaxf(swell_hi - swell_lo, 1e-6f), 0.0f, 1.0f);
      Rotate(part_p[cell_x], a, b, o);
      const float twist = fclamp(0.5f * (o[3] + 1.0f), 0.0f, 1.0f);
      // pre: asymmetric soft clip, unity gain for small signals
      f.sat_k = DbToGain(PRE_DRIVE_MIN_DB + (PRE_DRIVE_MAX_DB - PRE_DRIVE_MIN_DB) * swell);
      f.sat_kb = f.sat_k * PRE_ASYM * (2.0f * twist - 1.0f);
      f.sat_off = Clip(f.sat_kb);
      f.sat_norm = 1.0f / (f.sat_k * ClipSlope(f.sat_kb));
      // post: RBJ peaking EQ
      const float hz = POST_PEAK_LO_HZ * powf(POST_PEAK_HI_HZ / POST_PEAK_LO_HZ, swell);
      const float A = powf(10.0f, (POST_PEAK_MIN_DB + (POST_PEAK_MAX_DB - POST_PEAK_MIN_DB) * twist) / 40.0f);
      const float w0 = 2.0f * PI_F * hz / sample_rate, al = sinf(w0) / (2.0f * POST_PEAK_Q), cw = cosf(w0);
      const float a0 = 1.0f + al / A;
      f.pk_b0 = (1.0f + al * A) / a0; f.pk_b1 = -2.0f * cw / a0; f.pk_b2 = (1.0f - al * A) / a0;
      f.pk_a1 = -2.0f * cw / a0;      f.pk_a2 = (1.0f - al / A) / a0;
    }
    // decay filters: only when Decay or Size moved
    if (fabsf(decay_s - set_decay) > 1e-3f * set_decay || fabsf(size - set_size) > 1e-4f) {
      set_decay = decay_s; set_size = size;
      for (int c = 0; c < CORNERS; c++) {
        const float len = (float)corner_line[c] * size;
        const float g_lo = powf(10.0f, -3.0f * len / (sample_rate * decay_s));
        const float g_hi = powf(10.0f, -3.0f * len / (sample_rate * decay_s * DECAY_HI_RATIO));
        f.fa[c] = (g_lo - g_hi) / (g_lo + g_hi);   // one-pole: DC gain g_lo, top-end gain g_hi
        f.fb[c] = g_lo * (1.0f - f.fa[c]);
      }
    }
  }
};

// 2 Reflections: 80 taps on the input history. Each tap's time and level glide in a straight line
//   across the frame. The block's history is written first, then the taps run one by one over it.
struct Reflections {
  float d[PARTS], dd[PARTS], g[PARTS], dg[PARTS];
  void ProcessBlock(const Ring &h, int w0, float *out, int n_smp) {
    const float *buf = h.buf; const int mask = h.mask;
    for (int n = 0; n < n_smp; n++) out[n] = 0.0f;
    for (int t = 0; t < PARTS; t++) {
      float dt = d[t], gt = g[t]; const float ddt = dd[t], dgt = dg[t];
      for (int n = 0; n < n_smp; n++) {
        const int i = (int)dt; const float fr = dt - (float)i;
        const int r = w0 + n - i;
        const float x0 = buf[r & mask], x1 = buf[(r - 1) & mask];
        out[n] += gt * (x0 + fr * (x1 - x0));
        dt += ddt; gt += dgt;
      }
      d[t] = dt; g[t] = gt;
    }
  }
};

// allpass coefficient (1 - fr) / (1 + fr) as a cubic for fr in 0.1..1.1 (no divide)
const float AP_C0 = 0.982104f, AP_C1 = -1.78806864f, AP_C2 = 1.14840994f, AP_C3 = -0.34188208f;

// 3 Tail: 16 lines on the 16 corners, Hadamard mix as four edge passes (X, Y, Z, W).
//   Line b belongs to the corner whose coordinate k is +1 when bit k of b is set, so the pass for
//   axis k pairs b with b ^ (1 << k): exactly the 8 edges along that axis.
struct Tail {
  float *buf[CORNERS]; int w = 0;
  float dcur[CORNERS], dd[CORNERS], gcur[CORNERS], dg[CORNERS], fa[CORNERS], fb[CORNERS], dfa[CORNERS], dfb[CORNERS], lp[CORNERS], ap[CORNERS];
  float in_sign[CORNERS], out_sign[CORNERS];
  void Init() {
    w = 0;
    for (int c = 0; c < CORNERS; c++) {
      buf[c] = line_mem[c]; memset(buf[c], 0, sizeof(float) * (LINE_LEN + LINE_PAD));
      lp[c] = ap[c] = 0.0f; dd[c] = dg[c] = dfa[c] = dfb[c] = 0.0f; gcur[c] = 1.0f; fa[c] = 0.0f; fb[c] = 0.5f;
      const int par = (c & 1) ^ ((c >> 1) & 1) ^ ((c >> 2) & 1) ^ ((c >> 3) & 1);   // corner parity
      in_sign[c] = par ? -1.0f : 1.0f;                // checkerboard of the 4-cube
      out_sign[c] = (c & 1) ? -1.0f : 1.0f;           // sign of x
    }
  }
  // freeze: 0 = normal decay, 1 = frozen (no damping, loop gain FREEZE_GAIN)
  float Process(float x, float freeze) {
    const int mask = LINE_LEN - 1;
    float o[CORNERS]; float y = 0.0f;
    for (int c = 0; c < CORNERS; c++) {
      dcur[c] += dd[c]; gcur[c] += dg[c]; fa[c] += dfa[c]; fb[c] += dfb[c];
      int n = (int)dcur[c]; float fr = dcur[c] - (float)n;
      if (fr < 0.1f) { fr += 1.0f; n -= 1; }
      const float a = AP_C0 + fr * (AP_C1 + fr * (AP_C2 + fr * AP_C3));
      const float *q = buf[c] + ((w - 2 - n) & mask);   // q[0] = delay n + 1, q[1] = delay n
      const float v = a * q[1] + q[0] - a * ap[c];      // allpass interpolation: keeps the top end
      ap[c] = v;
      if (freeze == 0.0f) lp[c] = fb[c] * v + fa[c] * lp[c];
      else {
        const float a_eff = fa[c] * (1.0f - freeze), b_eff = fb[c] + (FREEZE_GAIN - fb[c]) * freeze;
        lp[c] = b_eff * v + a_eff * lp[c];
      }
      o[c] = lp[c];
      y += out_sign[c] * gcur[c] * o[c];
    }
    for (int k = 0; k < 4; k++) {                        // X, Y, Z, W edge passes
      const int bit = 1 << k;
      for (int c = 0; c < CORNERS; c++) {
        if (c & bit) continue;
        const float p = o[c], q = o[c | bit]; o[c] = p + q; o[c | bit] = p - q;
      }
    }
    for (int c = 0; c < CORNERS; c++) {
      const float v = o[c] * 0.25f + in_sign[c] * gcur[c] * x;   // 1/4 = 1/sqrt(16): lossless mix
      buf[c][w] = v;
      if (w < 3) buf[c][w + LINE_LEN] = v;               // guard copy past the end
    }
    w = (w + 1) & mask;
    return y * 0.25f;
  }
};

// 4 Grains: each grain is one of the 80 reflections, read again at that part's current time and
//   level, then played an octave up (2x) or backwards. Parts are visited GRAIN_STRIDE at a time.
struct Grain { bool on = false; float d = 0.0f, rate = 1.0f, pos = 0.0f, len = 1.0f, gain = 1.0f; };
struct Grains {
  Ring ring; Grain g[GRAIN_VOICES]; Biquad2 lowpass1, lowpass2;
  float timer = 0.0f, norm = 1.0f; int part = 0;
  void Init() {
    ring.Init(grain_mem, GRAIN_LEN); norm = 1.0f / sqrtf(GRAIN_OVERLAP * 0.533f);
    lowpass1.Pass(false, GRAIN_LOWPASS_HZ); lowpass2.Pass(false, GRAIN_LOWPASS_HZ);
  }
  void Spawn(bool up, bool rev, const float *part_d, const float *part_g, const uint8_t *inner, float len) {
    int v = -1;
    for (int k = 0; k < GRAIN_VOICES; k++) if (!g[k].on) { v = k; break; }
    if (v < 0) return;
    part = (part + GRAIN_STRIDE) % PARTS;
    const float rate = (up && rev) ? (inner[part] ? -1.0f : 2.0f) : (up ? 2.0f : -1.0f);
    float d0 = part_d[part];
    if (rate > 1.0f) d0 = fmaxf(d0, (rate - 1.0f) * len + 4.0f);       // never overtake the write head
    const float d_max = (float)(GRAIN_LEN - 8);
    if (rate < 0.0f && d0 + (1.0f - rate) * len > d_max) d0 = d_max - (1.0f - rate) * len;
    g[v].on = true; g[v].d = d0; g[v].rate = rate; g[v].pos = 0.0f; g[v].len = len;
    g[v].gain = fminf(2.0f, fabsf(part_g[part]) * (float)PARTS * 0.1f);  // bigger shadow = louder grain
  }
  // run = false: keep recording only
  float Process(float x, bool up, bool rev, bool run, const float *part_d, const float *part_g, const uint8_t *inner) {
    ring.Write(x);
    if (!run || !(up || rev)) return 0.0f;
    const float len = GRAIN_MS * 0.001f * sample_rate;
    timer -= 1.0f;
    if (timer <= 0.0f) { timer += len / GRAIN_OVERLAP; Spawn(up, rev, part_d, part_g, inner, len); }
    float y = 0.0f;
    for (int k = 0; k < GRAIN_VOICES; k++) {
      Grain &gr = g[k];
      if (!gr.on) continue;
      const float p = gr.pos / gr.len;
      y += gr.gain * 4.0f * p * (1.0f - p) * ring.Read(gr.d);       // parabolic window
      gr.d += 1.0f - gr.rate; gr.pos += 1.0f;
      if (gr.pos >= gr.len) gr.on = false;
    }
    return lowpass2.Process(lowpass1.Process(y * norm));
  }
};

// 5 Tone: fixed split, only the top band's gain moves
struct ToneTilt {
  float split = 0.3f, lp = 0.0f, gain = 1.0f, target = 1.0f, glide = 0.002f;
  void Init() { split = 1.0f - expf(-2.0f * PI_F * TONE_SHELF_HZ / sample_rate); glide = CoefFromMs(KNOB_GLIDE_MS, sample_rate); }
  void SetDb(float db) { target = DbToGain(db); }
  float Process(float x) { fonepole(gain, target, glide); lp += split * (x - lp); return lp + gain * (x - lp); }
};

// 8 Output limiter: lookahead gain riding, then a last-resort clamp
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

// 9 Feedback bus: two-pole low cut, high cut, gain-riding limiter
struct FeedbackBus {
  float a_hp = 0.98f, c_lp = 0.5f, x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f, lp = 0.0f;
  float ceiling = 0.2f, env = 0.0f, gain = 1.0f, rel = 0.0001f, att = 0.02f;
  void Init() {
    a_hp = 1.0f / (1.0f + 2.0f * PI_F * FB_LOWCUT_HZ / sample_rate);
    c_lp = 1.0f - expf(-2.0f * PI_F * FB_HICUT_HZ / sample_rate);
    ceiling = DbToGain(FB_CEILING_DB);
    rel = 1.0f - expf(-1.0f / (FB_RELEASE_MS * 0.001f * sample_rate));
    att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
  }
  float Process(float x) {
    y1 = a_hp * (y1 + x - x1); x1 = x;
    y2 = a_hp * (y2 + y1 - x2); x2 = y1;
    lp += c_lp * (y2 - lp);
    const float ax = fabsf(lp);
    env = ax > env ? ax : env + rel * (ax - env);
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);
    return lp * gain;
  }
};

// P2 / Q1 colour stages. Their settings come ready-made in each frame from loop().
struct PreColour {
  float k = 1.0f, kb = 0.0f, off = 0.0f, norm = 1.0f, dc_x = 0.0f, dc_y = 0.0f, dc_a = 0.999f;
  void Init() { dc_a = 1.0f - 2.0f * PI_F * 8.0f / sample_rate; }
  void Set(const Frame &f) { k = f.sat_k; kb = f.sat_kb; off = f.sat_off; norm = f.sat_norm; }
  float Process(float x) {
    const float y = (Clip(k * x + kb) - off) * norm;
    dc_y = y - dc_x + dc_a * dc_y; dc_x = y;          // the lean makes DC; take it out
    return dc_y;
  }
};
struct PostColour {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Set(const Frame &f) { b0 = f.pk_b0; b1 = f.pk_b1; b2 = f.pk_b2; a1 = f.pk_a1; a2 = f.pk_a2; }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// P1 / Q2 Compressor: peak detector every sample, gain worked out once per block, gain glides
//   every sample. Optional duck: an outside level (the dry guitar) pushes the gain down too.
struct Dynamics {
  float thresh_db = -24.0f, ratio = 2.0f, makeup = 1.0f, env = 0.0f, gain = 1.0f, target = 1.0f;
  float c_att = 0.01f, c_rel = 0.001f, det_rel = 0.001f;
  float duck_env = 0.0f, duck_rel = 0.001f, duck_db = 0.0f;
  void Init(float th, float ra, float att_ms, float rel_ms, float makeup_db) {
    thresh_db = th; ratio = ra; makeup = DbToGain(makeup_db);
    c_att = 1.0f - expf(-1.0f / (att_ms * 0.001f * sample_rate));
    c_rel = 1.0f - expf(-1.0f / (rel_ms * 0.001f * sample_rate));
    det_rel = 1.0f - expf(-1.0f / (0.5f * rel_ms * 0.001f * sample_rate));
    duck_rel = 1.0f - expf(-1.0f / (DUCK_RELEASE_MS * 0.001f * sample_rate));
  }
  void Detect(float x) { const float ax = fabsf(x); env = ax > env ? ax : env + det_rel * (ax - env); }
  void DetectDuck(float x) { const float ax = fabsf(x); duck_env = ax > duck_env ? ax : duck_env + duck_rel * (ax - duck_env); }
  void Update() {                                      // once per block
    const float lvl = 20.0f * log10f(env + 1e-9f);
    const float over = lvl - thresh_db;                // 6 dB soft knee
    float cut = 0.0f;
    if (over > 3.0f) cut = over * (1.0f - 1.0f / ratio);
    else if (over > -3.0f) cut = (over + 3.0f) * (over + 3.0f) / 12.0f * (1.0f - 1.0f / ratio);
    if (duck_db > 0.0f) {
      const float d = 20.0f * log10f(duck_env + 1e-9f);
      cut += duck_db * fclamp((d - (DUCK_THRESH_DB - 12.0f)) / 12.0f, 0.0f, 1.0f);
    }
    target = makeup * DbToGain(-cut);
  }
  float Apply(float x) { gain += (target < gain ? c_att : c_rel) * (target - gain); return x * gain; }
};

// E Freeze echo. Always running (so Infinite can grab what you just played); only heard while
//   frozen or infinite. Infinite: input closes, feedback goes to exactly 1 and the loop filters step
//   out of the way, so the held loop never changes.
struct Echo {
  Ring ring; Biquad2 lc, hc; int d = 1000;
  void Init() { ring.Init(echo_mem, ECHO_LEN); lc.Pass(true, ECHO_LOWCUT_HZ); hc.Pass(false, ECHO_HICUT_HZ);
                d = (int)(fminf(ECHO_MS, 650.0f) * 0.001f * sample_rate); }
  float Process(float x, float inf) {                  // inf: 0 normal .. 1 held
    const float y = ring.buf[(ring.w - d) & ring.mask];
    const float yf = hc.Process(lc.Process(y));
    const float loop = yf + inf * (y - yf);
    const float fb = ECHO_FEEDBACK + inf * (1.0f - ECHO_FEEDBACK);
    ring.Write((1.0f - inf) * x + fb * loop);
    return y;
  }
};

Conditioner in_cond, out_cond;
Dynamics pre_comp, glue;
PreColour pre_colour;
PostColour post_colour, echo_post;   // the echoes get the same moving resonance as the wet
Echo echo;
SoftGate gate;
Ring history;
Compiler compiler;
Reflections reflections;
Tail tail;
Grains grains;
ToneTilt tone_tilt;
Biquad2 tail_lowcut, wet_lowcut;
OutputLimiter limiter;
FeedbackBus fb_bus;

// =============================================================================
// CONTROLS: knob -> parameter
// =============================================================================
float Around1(float k, float lo_x, float hi_x) { return k < 0.5f ? powf(lo_x, 1.0f - 2.0f * k) : powf(hi_x, 2.0f * k - 1.0f); }
float DryTarget(float k)    { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)    { return k < 0.5f ? 2.0f * k : 1.0f; }
float DecayTarget(float k)  { return DECAY_MIN_S * powf(DECAY_MAX_S / DECAY_MIN_S, k); }
float SizeTarget(float k)   { return Around1(k, SIZE_MIN_X, SIZE_MAX_X); }
float ToneTargetDb(float k) { return (2.0f * k - 1.0f) * TONE_RANGE_DB; }
float RateTarget(float k)   { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float GrainTarget(float k)  { return powf(k, GRAIN_CURVE); }

// player state (callback only)
float dry_g = 1.0f, wet_g = 1.0f, grain_g = 0.0f, shimmer_g = 0.0f, fdn_in = 1.0f, late_prev = 0.0f;
float c_knob = 0.01f, c_freeze = 0.001f, er_level = 1.0f, late_level = 1.0f;
float blk_dry[64], blk_er[64], blk_feed[64];
float frz_g = 0.0f, echo_g = 0.0f, inf_g = 0.0f, c_echo = 0.0001f, c_inf = 0.01f, echo_level = 0.5f;
volatile bool infinite = false;
bool combo = false, fs1_was = false, fs2_was = false;
uint8_t part_inner[PARTS];
int block_count = 0;
volatile bool frozen = false;
volatile bool led_outer = false;

// Player side of the frame hand-off: take the new frame (if loop() has one) and glide to it
void TakeFrame(int ramp) {
  if (!frame_ready) {                                    // loop() is late: hold still
    for (int i = 0; i < PARTS; i++) { reflections.dd[i] = 0.0f; reflections.dg[i] = 0.0f; }
    for (int c = 0; c < CORNERS; c++) { tail.dd[c] = 0.0f; tail.dg[c] = 0.0f; tail.dfa[c] = 0.0f; tail.dfb[c] = 0.0f; }
    return;
  }
  COMPILER_FENCE();
  const float inv = 1.0f / (float)ramp;
  for (int i = 0; i < PARTS; i++) {
    reflections.dd[i] = (frame_next.er_d[i] - reflections.d[i]) * inv;
    reflections.dg[i] = (frame_next.er_g[i] - reflections.g[i]) * inv;
    part_inner[i] = frame_next.inner[i];
  }
  for (int c = 0; c < CORNERS; c++) {
    tail.dd[c] = (frame_next.late_d[c] - tail.dcur[c]) * inv;
    tail.dg[c] = (frame_next.late_g[c] - tail.gcur[c]) * inv;
    tail.dfa[c] = (frame_next.fa[c] - tail.fa[c]) * inv;   // decay filters glide too (no steps while Decay turns)
    tail.dfb[c] = (frame_next.fb[c] - tail.fb[c]) * inv;
  }
  led_outer = frame_next.led;
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next);
  COMPILER_FENCE();
  frame_ready = false;                                   // loop() may build the next one
}

// =============================================================================
// AUDIO (48-sample blocks; a new geometry frame every FRAME_BLOCKS blocks)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  const int n_blk = (int)size;
  if (block_count++ % FRAME_BLOCKS == 0) TakeFrame(n_blk * FRAME_BLOCKS);
  // footswitches: taps act on release; both down together = Infinite (and cancels the taps)
  const bool fs1 = terrarium.FootswitchPressed(FOOTSWITCH_1), fs2 = terrarium.FootswitchPressed(FOOTSWITCH_2);
  if (fs1 && fs2) combo = true;
  infinite = fs1 && fs2;
  if (!combo) {
    if (fs1_was && !fs1) terrarium.SetEffectOn(!terrarium.EffectOn());
    if (fs2_was && !fs2) frozen = !frozen;
  }
  if (!fs1 && !fs2) combo = false;
  fs1_was = fs1; fs2_was = fs2;

  const bool up = terrarium.Switch(SW_OCT_UP), rev = terrarium.Switch(SW_REVERSE);
  const bool shimmer = terrarium.Switch(SW_SHIMMER) && (up || rev);
  const float k_mix = KnobScaled(KNOB_1), k_grain = GrainTarget(KnobScaled(KNOB_6));
  const float dry_t = DryTarget(k_mix), wet_t = WetTarget(k_mix);
  const float grain_t = (up || rev) ? k_grain : 0.0f;
  const float shimmer_t = shimmer ? k_grain * SHIMMER_FB_MAX : 0.0f;
  tone_tilt.SetDb(ToneTargetDb(KnobScaled(KNOB_4)));
  gate.Update(); pre_comp.Update(); glue.Update();

  // 0-2: conditioning, gate and history for the whole block, then all 80 reflections at once
  const int w0 = history.w;
  for (int i = 0; i < n_blk; i++) {
    blk_dry[i] = gate.Process(in_cond.Process(in[0][i]));                    // 0
    pre_comp.Detect(blk_dry[i]); glue.DetectDuck(blk_dry[i]);
    blk_feed[i] = pre_colour.Process(pre_comp.Apply(blk_dry[i]));           // P1, P2
    history.Write(blk_feed[i]);                                              // 1
  }
  reflections.ProcessBlock(history, w0, blk_er, n_blk);                      // 2

  for (int i = 0; i < n_blk; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob);
    fonepole(grain_g, grain_t, c_knob); fonepole(shimmer_g, shimmer_t, c_knob);
    fonepole(fdn_in, frozen ? 0.0f : 1.0f, c_freeze);
    fonepole(frz_g, frozen ? 1.0f : 0.0f, c_freeze);
    fonepole(inf_g, infinite ? 1.0f : 0.0f, c_inf);
    fonepole(echo_g, (frozen || infinite) ? echo_level : 0.0f, (frozen || infinite) ? c_freeze : c_echo);
    const float dry = blk_dry[i], er = blk_er[i], feed = blk_feed[i];
    const float fb = fb_bus.Process(late_prev);                                       // 9
    const bool grain_run = grain_g > 1e-6f || shimmer_g > 1e-6f;
    const float gr = grains.Process(shimmer ? fb : feed, up, rev, grain_run,
                                    reflections.d, reflections.g, part_inner);        // 4
    const float send = gr * (shimmer ? shimmer_g : grain_g * GRAIN_SEND);
    const float late = tail.Process(tail_lowcut.Process((er * ER_TO_TAIL + send) * fdn_in), 1.0f - fdn_in);   // 3
    late_prev = late;
    const float wet0 = wet_lowcut.Process(tone_tilt.Process(er_level * er + late_level * late + grain_g * GRAIN_DIRECT * gr));   // 5
    const float wet1 = post_colour.Process(wet0);                                     // Q1
    glue.Detect(wet1);
    const float wet = glue.Apply(wet1);                                               // Q2
    const float ech = echo.Process(feed, inf_g);                                      // E
    const float guitar = dry + frz_g * (feed - dry) + echo_g * echo_post.Process(ech);
    const float mixed = dry_g * guitar + wet_g * wet;                                 // 6
    const float safe = limiter.Process(out_cond.Process(mixed));                      // 7, 8
    out[0][i] = terrarium.Output(in[0][i], safe);                                     // bypass = untouched input
    out[1][i] = out[0][i];                                                            // Terrarium is mono
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void BuildFrame() {
  compiler.Compute(frame_next, RateTarget(KnobScaled(KNOB_5)), SizeTarget(KnobScaled(KNOB_3)),
                   DecayTarget(KnobScaled(KNOB_2)), terrarium.Switch(SW_DOUBLE));
}

void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float frame_rate = sample_rate / (float)(DAISY.AudioBlockSize() * FRAME_BLOCKS);
  terrarium.Init();
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  c_knob = CoefFromMs(KNOB_GLIDE_MS, sample_rate);
  c_freeze = CoefFromMs(FREEZE_FADE_MS, sample_rate);
  er_level = DbToGain(ER_LEVEL_DB); late_level = DbToGain(LATE_LEVEL_DB);
  echo_level = DbToGain(ECHO_LEVEL_DB);
  c_echo = CoefFromMs(ECHO_FADE_MS, sample_rate); c_inf = CoefFromMs(INFINITE_FADE_MS, sample_rate);
  terrarium.UseFootswitch1ForBypass(false);          // FS1 handled here (taps on release, combos)

  BuildTesseract();
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  pre_comp.Init(PRE_COMP_THRESH_DB, PRE_COMP_RATIO, PRE_COMP_ATTACK_MS, PRE_COMP_RELEASE_MS, PRE_COMP_MAKEUP_DB);
  glue.Init(GLUE_THRESH_DB, GLUE_RATIO, GLUE_ATTACK_MS, GLUE_RELEASE_MS, GLUE_MAKEUP_DB); glue.duck_db = DUCK_DB;
  pre_colour.Init();
  echo.Init();
  history.Init(hist_mem, HIST_LEN);
  tail.Init();
  grains.Init();
  tone_tilt.Init();
  tail_lowcut.Pass(true, WET_LOWCUT_HZ); wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  limiter.Init();
  fb_bus.Init();

  // first frame goes straight in (no glide), the second is waiting for the first ramp
  compiler.Init(frame_rate);
  compiler.rate = RateTarget(KnobScaled(KNOB_5)); compiler.size = SizeTarget(KnobScaled(KNOB_3));
  BuildFrame();
  for (int i = 0; i < PARTS; i++) { reflections.d[i] = frame_next.er_d[i]; reflections.g[i] = frame_next.er_g[i]; part_inner[i] = frame_next.inner[i]; }
  for (int c = 0; c < CORNERS; c++) {
    tail.dcur[c] = frame_next.late_d[c]; tail.gcur[c] = frame_next.late_g[c];
    tail.fa[c] = frame_next.fa[c]; tail.fb[c] = frame_next.fb[c];
  }
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next);
  BuildFrame();
  frame_ready = true;

  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  if (!frame_ready) {                                // the player took the last frame: build the next
    BuildFrame();
    COMPILER_FENCE();
    frame_ready = true;
  }
  const bool blink = (millis() / 60) & 1;
  terrarium.SetLed(LED_2, infinite ? blink : (frozen || (terrarium.EffectOn() && led_outer)));
  delay(1);
}
