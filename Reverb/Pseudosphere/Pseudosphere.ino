// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// Pseudosphere - a reverb on a horn of constant negative curvature
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono.
// Single file: the Terrarium hardware support is pasted in below, no extra
// headers to keep next to it.
//
// CONTROLS
//   KNOB_1 (A1) Mix      CCW dry only - noon = both full - CW wet only
//   KNOB_2 (A2) Decay    tail length, DECAY_MIN_S .. DECAY_MAX_S
//   KNOB_3 (A3) Size     scales every reflection time and tail line
//   KNOB_4 (A4) Tone     CCW darker, CW brighter. The corner rides the geometry (see COLOUR STAGES)
//   KNOB_5 (A5) Rate     how fast you circle the horn, and how fast the Endless climb moves
//   KNOB_6 (A6) Horn     level of the horn's ringing circles (SWITCH_1)
//   SWITCH_1 (D10)       Horn: the circles of the horn ring as tuned resonators
//   SWITCH_2 (D9)        Interval: OFF = the circles are an octave apart, ON = a fifth apart
//   SWITCH_3 (D8)        Endless: the ringing circles climb the horn forever (never arriving)
//   SWITCH_4 (D7)        Follow: the circles tune to the note you play (OFF = fixed ROOT_HZ)
//   FOOTSWITCH_1 (D25)   tap = bypass (10 ms crossfade)       LED_1 (D22) lit when the effect is on
//   FOOTSWITCH_2 (D26)   tap = Freeze on/off. While frozen your guitar gets the effect's compressor,
//                        colour and a simple echo, so it keeps the character over the frozen pad
//   BOTH held            Infinite delay: the echo holds what it has forever while you play over it.
//                        Let go of either one to release it (the repeats then fade away).
//                        Taps act when you let go, so pressing both never toggles bypass or freeze.
//   LED_2 (D23)          solid when frozen, fast blink while infinite; otherwise lit while you are
//                        on the source's side of the horn
//
// SIGNAL FLOW
//   in[0] -> [0 Input conditioning + soft gate] = dry
//   dry -> [P1 Pre compressor] -> [P2 Pre colour: geometry saturator] -> [1 Input history]
//       -> [2 81 geodesic reflections] -> [3 16-line tail] -> [5 Tone + wet low cut]
//       -> [Q1 Post colour: geometry resonance] -> [Q2 Post dynamics: glue + duck] = wet
//   reflections -> [4 Horn: 6 tuned circles] -> into [3] and into the wet mix
//   dry (frozen: compressed + coloured + [E Echo]) and wet -> [6 Mix]
//       -> [7 Output conditioning] -> [8 Limiter] -> bypass -> out[0]
//   loop() also runs [T Pitch tracker] for Follow
//
// THE GEOMETRY (all computed, nothing faked)
//   The pseudosphere is the horn you get by spinning a tractrix: a wide rim at the bottom, narrowing
//   forever upward. Every point of it bends like a saddle by the same amount (curvature -1). It is the
//   famous "impossible" surface: Hilbert proved no complete surface like this fits in our 3D space,
//   so the horn has to stop at a sharp rim and its top runs off to infinity.
//   Measured by height s above the rim, a circle around the horn is 2*pi*e^-s long: every ln 2 of
//   climb halves it. Unrolled, the horn is a strip of the hyperbolic half-plane (u = angle around,
//   v = e^s), with distance  d = arccosh(1 + (du^2 + dv^2) / (2 v1 v2)).
//   Reflections: you play at the rim, the listener stands LISTENER_HEIGHT up the horn. Sound can reach
//   them the short way or by winding round the horn k times; each winding is a different geodesic,
//   k = -40..40, 81 reflections. Their times are the geodesic lengths; their levels fall as the
//   wavefront spreads (sinh d) ^ -ER_SPREAD. Windings get closer together the further out you go, so
//   the echoes thicken with time on their own.
//   Rate: the listener circles the horn. One lap moves every winding onto the next one, endlessly. The
//   fastest lap is held down so no reflection bends pitch by more than ER_MAX_CENTS.
//   Tail: 16 lines, each the length of a geodesic that leaves the rim, climbs, winds and falls back
//   (length 2 arccosh(sqrt(1 + (pi W)^2)) for W windings), mixed by a 16x16 Hadamard matrix.
//
// THE TONAL SWITCHES (the horn as an instrument)
//   A wave running round a circle of the horn rings at the frequency whose wavelength fits the
//   circle, and its whole harmonic series. Because the circles shrink by e^-s, climbing the horn is
//   a musical scale: climb ln 2 and the circle rings an octave higher, climb ln 1.5 and it rings a
//   fifth higher. SWITCH_1 rings 6 such circles, spaced by SWITCH_2's interval, the lowest tuned to
//   ROOT_HZ or (SWITCH_4) to the note you play, folded into ROOT_FOLD_LO_HZ's octave.
//   SWITCH_3: the circles climb the horn without end. Each fades in at the bottom and out at the top,
//   so the stack rises forever and never gets higher - the horn's infinite top made audible.
//
// COLOUR STAGES FOLLOW THE LISTENER
//   Near = how close you are to standing straight above the source (1 = directly above).
//   Side = which side of the horn you are on (0..1 around the lap).
//   Pre colour: drive rises with Near; the even-harmonic lean flips side with Side.
//   Post colour: a resonant peak on the wet glides up with Near; its height follows Side.
//   Tone: the knob's corner swings half an octave either way with Side, then snaps to the nearest
//   harmonic of the note the horn rings on (ROOT_HZ, or your note with Follow), so it steps through
//   your overtones as you circle. Its resonant bump grows with Near.
//
// HOW IT RUNS
//   loop() is the "compiler": it moves the listener, works out all 81 geodesics, the tail, the horn's
//   tuning and the colour for the next 4 ms frame, and runs the pitch tracker. The audio callback is
//   the "player": it glides from the last frame to the new one sample by sample.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (host estimate, not timed on a pedal): about the same as CemeteryVerb on the same test rig, so
//   near the ceiling: listen for strain on the pedal. The pitch tracker runs outside the audio.
//   Memory: tail lines in SDRAM (515 KB); history, horn and echo buffers in internal RAM.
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

// --- 1 The pseudosphere -------------------------------------------------------------------
const float LISTENER_HEIGHT   = 1.0f;     // how far up the horn the listener stands (in curvature radii).
                                          // Higher = windings arrive closer together. Safe 0.3..2.5
const float ER_SPREAD         = 0.3f;     // how fast reflections fade with path length. Safe 0.1..0.6

// --- 2 Circling the horn (KNOB_5) ---------------------------------------------------------
const float RATE_MIN_HZ       = 0.005f;   // laps per second at KNOB_5 fully CCW. Safe 0.001..0.03
const float RATE_MAX_HZ       = 0.2f;     // laps per second at KNOB_5 fully CW (the pitch ceiling may hold
                                          // it lower at big sizes). Safe 0.05..0.3
const float RATE_GLIDE_MS     = 300.0f;   // ms. How fast the rate follows the knob. Safe 50..1000
const float ER_MAX_CENTS      = 12.0f;    // cents. Pitch-bend ceiling of the moving reflections. Safe 4..30
const int   FRAME_BLOCKS      = 4;        // audio blocks per geometry frame (4 = 4 ms). Safe 2..8

// --- 3 Reflections --------------------------------------------------------------------------
const float ER_MIN_MS         = 4.0f;     // ms. Time of the shortest path. Safe 1..20
const float ER_SPAN_MS        = 100.0f;   // ms. Extra time of the longest winding at Size noon. Safe 30..130
const float ER_LEVEL_DB       = -3.0f;    // dB. Reflections in the wet mix. Safe -18..+6
const float ER_TO_TAIL        = 1.0f;     // how much of the reflections feed the tail. Safe 0.3..1.5
const float WET_LOWCUT_HZ     = 60.0f;    // Hz. Two-pole low cut on the tail's feed and on the wet mix: stops sub-bass
                                          // building up in a long tail (7-string low B = 62 Hz stays). Safe 30..150

// --- 3 Tail (16 geodesic loops) -------------------------------------------------------------
const float LATE_MIN_MS       = 29.0f;    // ms. Shortest loop at Size noon. Safe 15..50
const float LATE_MAX_MS       = 89.0f;    // ms. Longest loop at Size noon. Safe 50..100 (buffer limit)
const float LATE_WARP         = 0.004f;   // fraction each loop's length swings as you circle. Safe 0..0.01
const float LATE_SWELL        = 0.3f;     // how much each loop's level swells as you pass its end. Safe 0..0.8
const float LATE_LEVEL_DB     = -6.0f;    // dB. Tail in the wet mix. Safe -18..+6
const float DECAY_MIN_S       = 0.6f;     // s. Decay (RT60) at KNOB_2 fully CCW. Safe 0.2..2
const float DECAY_MAX_S       = 25.0f;    // s. Decay at KNOB_2 fully CW. Safe 5..60
const float DECAY_HI_RATIO    = 0.55f;    // top-end decay as a fraction of the main decay. Safe 0.2..1
const float SIZE_MIN_X        = 0.5f;     // size multiplier at KNOB_3 fully CCW. Safe 0.3..1
const float SIZE_MAX_X        = 1.5f;     // size multiplier at KNOB_3 fully CW. Safe 1..1.5 (buffer limit)
const float SIZE_GLIDE_MS     = 400.0f;   // ms. Slow on purpose: size moves bend pitch. Safe 100..2000
const float FREEZE_GAIN       = 0.99999f; // loop gain when frozen. Keep < 1.0
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of freeze. Safe 50..500

// --- 4 Horn (SWITCH_1..4, KNOB_6) -------------------------------------------------------------
const float ROOT_HZ           = 82.41f;   // Hz. Lowest circle's note with Follow off (82.41 = low E). Safe 40..400
const float ROOT_FOLD_LO_HZ   = 61.74f;   // Hz. Followed notes are folded into this octave (61.74 = 7-string low B). Safe 40..130
const float ROOT_GLIDE_MS     = 60.0f;    // ms. How fast the circles retune to a new note. Safe 10..500
const float HORN_RING_S       = 1.6f;     // s. How long a circle rings on its own. Safe 0.3..6
const float HORN_DAMP_HZ      = 5000.0f;  // Hz. Each lap round a circle loses top end above this. Safe 1500..12000
const float HORN_LEVEL_DB     = 6.0f;     // dB. Horn at full KNOB_6. Safe -6..+12
const float HORN_TO_TAIL      = 0.5f;     // how much of the horn rings on in the tail. Safe 0..1.5
const float HORN_CURVE        = 2.0f;     // KNOB_6 taper: 2 = finer control at low amounts
const float HORN_SWITCH_MS    = 80.0f;    // ms. Horn fades in / out this fast with SWITCH_1. Safe 20..500
const float CLIMB_SLOW_S      = 24.0f;    // s per interval step at KNOB_5 fully CCW (Endless). Safe 4..60
const float CLIMB_FAST_S      = 3.0f;     // s per interval step at KNOB_5 fully CW. Safe 0.5..10
const float CLIMB_DIRECTION   = 1.0f;     // +1 = climb up the horn, -1 = fall down it forever

// --- T Pitch tracker (Follow) --------------------------------------------------------------------
const float FOLLOW_MIN_DBFS   = -46.0f;   // dBFS. Quieter than this, the circles keep their last note. Safe -60..-30
const float FOLLOW_CLARITY    = 0.15f;    // how clearly pitched a note must be (lower = stricter). Safe 0.08..0.3

// --- 5 Tone (KNOB_4) ----------------------------------------------------------------------------
const float TONE_SHELF_HZ     = 2500.0f;  // Hz. Centre of where the tone knob tilts. Safe 1000..6000
const float TONE_RANGE_DB     = 9.0f;     // dB cut/boost of the top band at the knob ends. Safe 3..12
const float TONE_SWING_OCT    = 0.5f;     // octaves the corner swings either way as you circle the horn. Safe 0..1.5
const float TONE_PEAK_MIN_DB  = 1.0f;     // dB. Resonant bump at the corner, far from the source. Safe 0..6
const float TONE_PEAK_MAX_DB  = 3.5f;     // dB. Bump when you pass straight above the source. Safe 0..9
const float TONE_Q            = 0.9f;     // corner sharpness (higher = more vocal). Safe 0.6..3
const float TONE_STEP_MS      = 30.0f;    // ms. How fast the corner slides from one harmonic to the next. Safe 5..300

// --- 7 Output conditioning ------------------------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 10000..20000

// --- 8 Output limiter -------------------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- Feel / knobs -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Tone / Horn follow speed. Safe 5..100
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int SW_HORN     = SWITCH_1;   // D10
const int SW_FIFTHS   = SWITCH_2;   // D9
const int SW_ENDLESS  = SWITCH_3;   // D8
const int SW_FOLLOW   = SWITCH_4;   // D7

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int TAPS      = 81;      // windings k = -40..40
const int WIND_MAX  = 40;
const int LOOPS     = 16;
const int CORNERS   = LOOPS;   // the tail code counts lines as "corners"
const int CIRCLES   = 6;
const int HIST_LEN  = 16384;   // input history for the reflections: 341 ms (internal RAM)
const int CIRCLE_LEN = 2048;   // per horn circle: down to 23 Hz (internal RAM)
const int ECHO_LEN  = 32768;   // freeze echo: 683 ms (internal RAM)
const int TRACK_LEN = 2048;    // pitch tracker input at 12 kHz: 171 ms
const int LINE_LEN  = 8192;    // per tail line: 170 ms (SDRAM)
const int LINE_PAD  = 40;      // first 3 = guard copy; the rest keeps the 16 lines off the same cache slots
float hist_mem[HIST_LEN];
float circle_mem[CIRCLES][CIRCLE_LEN];
float echo_mem[ECHO_LEN];
float track_mem[TRACK_LEN];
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
// PSEUDOSPHERE GEOMETRY (built in setup(), walked in loop())
// -----------------------------------------------------------------------------
const float TWO_PI_F = 2.0f * PI_F;
const float U_EDGE = TWO_PI_F * ((float)WIND_MAX + 0.5f);   // windings fade out toward +-U_EDGE
float listener_v = 2.718f;   // e^LISTENER_HEIGHT
float d_near = 1.0f, d_far = 10.0f, d_half = 2.0f;   // shortest path, longest winding, path half a lap round
float max_slope = 0.37f;     // steepest change of a path length per radian of lap
float er_norm = 1.0f;
int   loop_len[LOOPS];       // tail line lengths in samples at Size 1
float loop_phase[LOOPS];     // where each loop leaves the rim (radians round the horn)

// hyperbolic distance from the source (u = 0 on the rim, v = 1) to the listener at angle u
float PathLength(float u) {
  const float dv = listener_v - 1.0f;
  return acoshf(1.0f + (u * u + dv * dv) / (2.0f * listener_v));
}
float SpreadGain(float d) { return powf(sinhf(d), -ER_SPREAD); }
float EdgeWindow(float u) {                              // 1 in the middle, fades to 0 at +-U_EDGE
  const float a = fabsf(u) / U_EDGE;
  if (a < 0.75f) return 1.0f;
  if (a >= 1.0f) return 0.0f;
  const float c = cosf((a - 0.75f) / 0.25f * 0.5f * PI_F);
  return c * c;
}
bool IsPrime(int n) { if (n < 2) return false; for (int k = 2; k * k <= n; k++) if (n % k == 0) return false; return true; }

void BuildPseudosphere() {
  listener_v = expf(LISTENER_HEIGHT);
  d_near = PathLength(0.0f); d_far = PathLength(U_EDGE); d_half = PathLength(PI_F);
  max_slope = 0.0f;
  const int STEPS = 4000;
  for (int i = 0; i < STEPS; i++) {
    const float u = U_EDGE * (float)i / (float)STEPS, h = 1e-3f;
    max_slope = fmaxf(max_slope, (PathLength(u + h) - PathLength(u)) / h);
  }
  // loudness of the 81 reflections, averaged over one lap
  float e = 0.0f;
  for (int st = 0; st < 64; st++) {
    const float phi = TWO_PI_F * (float)st / 64.0f;
    for (int k = -WIND_MAX; k <= WIND_MAX; k++) {
      const float u = phi + TWO_PI_F * (float)k;
      const float g = SpreadGain(PathLength(u)) * EdgeWindow(u);
      e += g * g;
    }
  }
  er_norm = 1.0f / sqrtf(e / 64.0f);
  // tail: rim-to-rim geodesics winding W = 0.5 + 0.618 j times; length 2 arccosh(rho), rho^2 = 1 + (pi W)^2
  float len_geo[LOOPS];
  for (int j = 0; j < LOOPS; j++) {
    const float W = 0.5f + 0.618034f * (float)j, rho = sqrtf(1.0f + PI_F * PI_F * W * W);
    len_geo[j] = 2.0f * acoshf(rho);
    loop_phase[j] = TWO_PI_F * W;                         // a W-winding loop lands W laps round the horn
  }
  for (int j = 0; j < LOOPS; j++) {
    const float t = (len_geo[j] - len_geo[0]) / (len_geo[LOOPS - 1] - len_geo[0]);
    int len = (int)((LATE_MIN_MS + (LATE_MAX_MS - LATE_MIN_MS) * t) * 0.001f * sample_rate);
    for (;; len++) {
      if (!IsPrime(len)) continue;
      bool used = false; for (int q = 0; q < j; q++) used = used || loop_len[q] == len;
      if (!used) break;
    }
    loop_len[j] = len;
  }
}

// One frame: everything the player needs for the next FRAME_BLOCKS blocks
struct Frame {
  float er_d[TAPS], er_g[TAPS];            // reflection time (samples) and level
  float late_d[LOOPS], late_g[LOOPS];      // tail line read time and in/out level
  float fa[LOOPS], fb[LOOPS];              // tail decay filter per line
  float c_len[CIRCLES], c_win[CIRCLES], c_fb[CIRCLES];   // horn circles: length, fade, feedback
  uint8_t c_reset;                         // circles that just jumped from the top back to the bottom
  bool led;                                // on the source's side of the horn
  float sat_k, sat_kb, sat_off, sat_norm;  // pre colour saturator
  float pk_b0, pk_b1, pk_b2, pk_a1, pk_a2;  // post colour resonance
  float tn_a1, tn_a2, tn_a3, tn_peak;      // tone filter (corner on a harmonic of the horn's root)
};
Frame frame_next;
volatile bool frame_ready = false;
#define COMPILER_FENCE() __asm__ volatile("" ::: "memory")

// T Pitch tracker (YIN) on a 12 kHz copy of the input, run from loop()
volatile int track_w = 0;                  // written by the callback
struct Tracker {
  int last_run = 0; float note_hz = 0.0f;
  float x[TRACK_LEN];
  bool Run() {                             // true when a fresh, clear note was found
    const int w = track_w;
    if (((w - last_run) & (TRACK_LEN - 1)) < 256) return false;
    last_run = w;
    const int WIN = 400, TAU_MIN = 11, TAU_MAX = 210;   // 1090 Hz .. 57 Hz at 12 kHz
    const int n = WIN + TAU_MAX + 2;
    for (int i = 0; i < n; i++) x[i] = track_mem[(w - n + i) & (TRACK_LEN - 1)];
    float rms = 0.0f; for (int i = 0; i < WIN; i++) rms += x[i] * x[i];
    rms = sqrtf(rms / (float)WIN);
    if (20.0f * log10f(rms + 1e-9f) < FOLLOW_MIN_DBFS) return false;
    static float d[TAU_MAX + 2];
    float run = 0.0f; int best = -1;
    d[0] = 1.0f;
    for (int tau = 1; tau <= TAU_MAX + 1; tau++) {
      float s = 0.0f;
      for (int i = 0; i < WIN; i++) { const float df = x[i] - x[i + tau]; s += df * df; }
      run += s;
      d[tau] = s * (float)tau / fmaxf(run, 1e-12f);       // cumulative-mean-normalised difference
    }
    for (int tau = TAU_MIN; tau <= TAU_MAX; tau++) {
      if (d[tau] < FOLLOW_CLARITY) {
        while (tau < TAU_MAX && d[tau + 1] < d[tau]) tau++;
        best = tau; break;
      }
    }
    if (best < 0) return false;
    const float a = d[best - 1], b = d[best], c = d[best + 1], den = a - 2.0f * b + c;
    const float shift = fabsf(den) > 1e-9f ? 0.5f * (a - c) / den : 0.0f;
    note_hz = 12000.0f / ((float)best + fclamp(shift, -0.5f, 0.5f));
    return true;
  }
};

// The compiler (loop() side): moves the listener and the horn one frame on
struct Compiler {
  float phi = 0.0f;                        // listener's angle round the horn (radians, kept within 81 laps)
  float sigma = 0.0f;                      // how far the horn's circles have climbed within one step (0..1)
  float rate = 0.02f, size = 1.0f, root = 82.41f, root_target = 82.41f, interval = 0.693147f;
  float set_decay = -1.0f, set_size = -1.0f;
  float c_rate = 0.01f, c_size = 0.01f, c_root = 0.05f, frame_s = 0.004f;
  void Init(float frame_rate) {
    c_rate = CoefFromMs(RATE_GLIDE_MS, frame_rate); c_size = CoefFromMs(SIZE_GLIDE_MS, frame_rate);
    c_root = CoefFromMs(ROOT_GLIDE_MS, frame_rate); frame_s = 1.0f / frame_rate;
    c_endless = CoefFromMs(400.0f, frame_rate);
    c_tone = CoefFromMs(TONE_STEP_MS, frame_rate);
  }
  static float Fold(float hz) {
    while (hz >= 2.0f * ROOT_FOLD_LO_HZ) hz *= 0.5f;
    while (hz < ROOT_FOLD_LO_HZ) hz *= 2.0f;
    return hz;
  }
  void Compute(Frame &f, float k_rate, float size_t_, float decay_s, bool fifths, bool endless) {
    fonepole(rate, RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k_rate), c_rate);
    fonepole(size, size_t_, c_size);
    // lap: as fast as asked, but never so fast a reflection bends past ER_MAX_CENTS
    const float span = ER_SPAN_MS * 0.001f * sample_rate * size / (d_far - d_near);   // samples per unit length
    const float w_cap = CentsToBend(ER_MAX_CENTS) * sample_rate / (span * max_slope);  // rad per second
    const float w = fminf(TWO_PI_F * rate, w_cap);
    phi += w * frame_s;
    if (phi >= TWO_PI_F * (float)TAPS) phi -= TWO_PI_F * (float)TAPS;
    // 81 windings; each tap keeps its own path, sliding round and re-entering at the far end, where
    // it is silent (EdgeWindow) and the path length is the same on both sides, so nothing jumps
    const float er_min = ER_MIN_MS * 0.001f * sample_rate;
    float u_near = 1e9f;
    for (int i = 0; i < TAPS; i++) {
      float u = phi + TWO_PI_F * (float)(i - WIND_MAX);
      while (u >= U_EDGE) u -= TWO_PI_F * (float)TAPS;
      while (u < -U_EDGE) u += TWO_PI_F * (float)TAPS;
      const float d = PathLength(u);
      f.er_d[i] = er_min + span * (d - d_near);
      f.er_g[i] = SpreadGain(d) * EdgeWindow(u) * er_norm;
      if (fabsf(u) < fabsf(u_near)) u_near = u;
    }
    // tail loops: level and a little length swing as you pass where each one lands
    for (int j = 0; j < LOOPS; j++) {
      const float c = cosf(phi - loop_phase[j]);
      f.late_d[j] = (float)loop_len[j] * size * (1.0f + LATE_WARP * c) - 2.0f;
      f.late_g[j] = 1.0f + LATE_SWELL * c;
    }
    if (fabsf(decay_s - set_decay) > 1e-3f * set_decay || fabsf(size - set_size) > 1e-4f) {
      set_decay = decay_s; set_size = size;
      for (int j = 0; j < LOOPS; j++) {
        const float len = (float)loop_len[j] * size;
        const float g_lo = powf(10.0f, -3.0f * len / (sample_rate * decay_s));
        const float g_hi = powf(10.0f, -3.0f * len / (sample_rate * decay_s * DECAY_HI_RATIO));
        f.fa[j] = (g_lo - g_hi) / (g_lo + g_hi);
        f.fb[j] = g_lo * (1.0f - f.fa[j]);
      }
    }
    // horn: circle n sits (n + sigma) steps up; one step = ln 2 (octave) or ln 1.5 (fifth) of climb,
    // and a circle that high is e^-height as long, so it rings e^height times higher
    fonepole(root, root_target, c_root);
    const float step = fifths ? 0.405465f : 0.693147f;
    const float dir = CLIMB_DIRECTION > 0.0f ? 1.0f : -1.0f;
    bool settle = false;
    if (endless) {
      sigma += dir * frame_s / (CLIMB_SLOW_S * powf(CLIMB_FAST_S / CLIMB_SLOW_S, k_rate));
    } else if (sigma != 0.0f) {                            // Endless off: finish the step, then rest
      sigma += dir * frame_s / CLIMB_FAST_S;
      settle = true;
    }
    f.c_reset = 0;
    if (sigma >= 1.0f) { sigma -= 1.0f; f.c_reset = 1; }   // top circle drops to the bottom
    if (sigma < 0.0f) {
      if (settle) sigma = 0.0f;                            // falling back to rest: just land
      else { sigma += 1.0f; f.c_reset = 2; }               // bottom circle jumps to the top
    }
    if (settle && f.c_reset) sigma = 0.0f;
    fonepole(e_amt, (endless || sigma != 0.0f) ? 1.0f : 0.0f, c_endless);
    if (f.c_reset == 1) rot_flag = (rot_flag + CIRCLES - 1) % CIRCLES;   // everyone moved up one place
    if (f.c_reset == 2) rot_flag = (rot_flag + 1) % CIRCLES;             // everyone moved down one place
    for (int n = 0; n < CIRCLES; n++) {
      const int slot = (n + rot_flag) % CIRCLES;          // the circles keep their buffers as they climb
      const float pos = (float)n + sigma;                 // 0 .. CIRCLES
      const float hz = root * expf(step * pos);
      const float len = sample_rate / hz;
      f.c_len[slot] = fminf(len, (float)(CIRCLE_LEN - 4));
      const float win = sinf(PI_F * pos / (float)CIRCLES);
      f.c_win[slot] = 1.0f + e_amt * (win * win - 1.0f);   // Endless fades the ends of the stack
      f.c_fb[slot] = powf(10.0f, -3.0f * len / (sample_rate * HORN_RING_S));
    }
    reset_slot = f.c_reset == 1 ? rot_flag : (f.c_reset == 2 ? (rot_flag + CIRCLES - 1) % CIRCLES : -1);
    // colour from where the listener is
    {
      const float near = fclamp(1.0f - (PathLength(u_near) - d_near) / (d_half - d_near), 0.0f, 1.0f);
      const float side = 0.5f * (1.0f + sinf(phi));
      f.led = near > 0.5f;
      f.sat_k = DbToGain(PRE_DRIVE_MIN_DB + (PRE_DRIVE_MAX_DB - PRE_DRIVE_MIN_DB) * near);
      f.sat_kb = f.sat_k * PRE_ASYM * (2.0f * side - 1.0f);
      f.sat_off = Clip(f.sat_kb);
      f.sat_norm = 1.0f / (f.sat_k * ClipSlope(f.sat_kb));
      const float hz = POST_PEAK_LO_HZ * powf(POST_PEAK_HI_HZ / POST_PEAK_LO_HZ, near);
      const float A = powf(10.0f, (POST_PEAK_MIN_DB + (POST_PEAK_MAX_DB - POST_PEAK_MIN_DB) * side) / 40.0f);
      const float w0 = TWO_PI_F * hz / sample_rate, al = sinf(w0) / (2.0f * POST_PEAK_Q), cw = cosf(w0);
      const float a0 = 1.0f + al / A;
      f.pk_b0 = (1.0f + al * A) / a0; f.pk_b1 = -2.0f * cw / a0; f.pk_b2 = (1.0f - al * A) / a0;
      f.pk_a1 = -2.0f * cw / a0;      f.pk_a2 = (1.0f - al / A) / a0;
      // tone: the corner swings round the lap, then snaps to the nearest harmonic of the horn's root
      // (the note the circles ring on), so the filter's bump always lands on one of your overtones
      const float target = TONE_SHELF_HZ * powf(2.0f, TONE_SWING_OCT * (2.0f * side - 1.0f));
      const float harm = fmaxf(1.0f, floorf(target / root + 0.5f));
      fonepole(tone_hz, harm * root, c_tone);
      const float g = tanf(PI_F * fminf(tone_hz, 0.45f * sample_rate) / sample_rate), kq = 1.0f / TONE_Q;
      f.tn_a1 = 1.0f / (1.0f + g * (g + kq)); f.tn_a2 = g * f.tn_a1; f.tn_a3 = g * f.tn_a2;
      f.tn_peak = DbToGain(TONE_PEAK_MIN_DB + (TONE_PEAK_MAX_DB - TONE_PEAK_MIN_DB) * near);
    }
  }
  float tone_hz = 2500.0f, c_tone = 0.1f;
  int rot_flag = 0, reset_slot = -1;
  float e_amt = 0.0f, c_endless = 0.01f;
};

// 2 Reflections: 81 taps on the input history. Each tap's time and level glide in a straight line
//   across the frame. The block's history is written first, then the taps run one by one over it.
struct Reflections {
  float d[TAPS], dd[TAPS], g[TAPS], dg[TAPS];
  void ProcessBlock(const Ring &h, int w0, float *out, int n_smp) {
    const float *buf = h.buf; const int mask = h.mask;
    for (int n = 0; n < n_smp; n++) out[n] = 0.0f;
    for (int t = 0; t < TAPS; t++) {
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

// 3 Tail: 16 geodesic loops, mixed by a 16x16 Hadamard matrix done as four butterfly passes.
struct Tail {
  float *buf[CORNERS]; int w = 0;
  float dcur[CORNERS], dd[CORNERS], gcur[CORNERS], dg[CORNERS], fa[CORNERS], fb[CORNERS], dfa[CORNERS], dfb[CORNERS], lp[CORNERS], ap[CORNERS];
  float in_sign[CORNERS], out_sign[CORNERS];
  void Init() {
    w = 0;
    for (int c = 0; c < CORNERS; c++) {
      buf[c] = line_mem[c]; memset(buf[c], 0, sizeof(float) * (LINE_LEN + LINE_PAD));
      lp[c] = ap[c] = 0.0f; dd[c] = dg[c] = dfa[c] = dfb[c] = 0.0f; gcur[c] = 1.0f; fa[c] = 0.0f; fb[c] = 0.5f;
      const int par = (c & 1) ^ ((c >> 1) & 1) ^ ((c >> 2) & 1) ^ ((c >> 3) & 1);   // bit parity
      in_sign[c] = par ? -1.0f : 1.0f;                // checkerboard pattern
      out_sign[c] = (c & 1) ? -1.0f : 1.0f;           // alternate lines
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

// 4 Horn: six tuned circles. Each is a ring of delay whose length is the circle's circumference,
//   so it rings at that note and its harmonics. Damped a little every lap.
struct Horn {
  float *buf[CIRCLES]; int w = 0;
  float len[CIRCLES], dlen[CIRCLES], win[CIRCLES], dwin[CIRCLES], fb[CIRCLES], lp[CIRCLES], damp = 0.5f;
  void Init() {
    w = 0; damp = 1.0f - expf(-TWO_PI_F * HORN_DAMP_HZ / sample_rate);
    for (int n = 0; n < CIRCLES; n++) {
      buf[n] = circle_mem[n]; memset(buf[n], 0, sizeof(float) * CIRCLE_LEN);
      len[n] = 500.0f; dlen[n] = 0.0f; win[n] = 0.0f; dwin[n] = 0.0f; fb[n] = 0.9f; lp[n] = 0.0f;
    }
  }
  void Clear(int n) { memset(buf[n], 0, sizeof(float) * CIRCLE_LEN); lp[n] = 0.0f; }
  float Process(float x) {
    const int mask = CIRCLE_LEN - 1;
    float y = 0.0f;
    for (int n = 0; n < CIRCLES; n++) {
      len[n] += dlen[n]; win[n] += dwin[n];
      const int i = (int)len[n]; const float fr = len[n] - (float)i;
      const float a = buf[n][(w - i) & mask], b = buf[n][(w - i - 1) & mask];
      const float r = a + fr * (b - a);
      lp[n] += damp * (r - lp[n]);
      buf[n][w] = (1.0f - fb[n]) * win[n] * x + fb[n] * lp[n];   // (1 - fb): peak gain about 1
      y += win[n] * r;
    }
    w = (w + 1) & mask;
    return y;
  }
};

// 5 Tone: a resonant two-pole filter split (state-variable, trapezoidal) into low, corner and top
//   bands. KNOB_4 sets the top band's gain; the corner band gets the geometric mean of the two plus a
//   resonant bump. Low + corner + top add back to the input exactly, so with no tilt and no bump it is
//   flat. Corner frequency and bump come ready-made from loop() each frame.
struct ToneTilt {
  float a1 = 0.5f, a2 = 0.2f, a3 = 0.1f, kq = 1.11f, peak = 1.0f, ic1 = 0.0f, ic2 = 0.0f;
  float gain = 1.0f, target = 1.0f, mid = 1.0f, mid_t = 1.0f, glide = 0.002f;
  void Init() { kq = 1.0f / TONE_Q; glide = CoefFromMs(KNOB_GLIDE_MS, sample_rate); }
  void Set(const Frame &f) { a1 = f.tn_a1; a2 = f.tn_a2; a3 = f.tn_a3; peak = f.tn_peak; }
  void SetDb(float db) { target = DbToGain(db); mid_t = sqrtf(target) * peak; }   // once per block
  float Process(float x) {
    fonepole(gain, target, glide); fonepole(mid, mid_t, glide);
    const float v3 = x - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
    ic1 = 2.0f * v1 - ic1; ic2 = 2.0f * v2 - ic2;
    const float lo = v2, band = kq * v1, hi = x - band - lo;
    return lo + mid * band + gain * hi;
  }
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
Tracker tracker;
Reflections reflections;
Tail tail;
Horn horn;
ToneTilt tone_tilt;
Biquad2 tail_lowcut, wet_lowcut;
OutputLimiter limiter;

// =============================================================================
// CONTROLS: knob -> parameter
// =============================================================================
float Around1(float k, float lo_x, float hi_x) { return k < 0.5f ? powf(lo_x, 1.0f - 2.0f * k) : powf(hi_x, 2.0f * k - 1.0f); }
float DryTarget(float k)    { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)    { return k < 0.5f ? 2.0f * k : 1.0f; }
float DecayTarget(float k)  { return DECAY_MIN_S * powf(DECAY_MAX_S / DECAY_MIN_S, k); }
float SizeTarget(float k)   { return Around1(k, SIZE_MIN_X, SIZE_MAX_X); }
float ToneTargetDb(float k) { return (2.0f * k - 1.0f) * TONE_RANGE_DB; }
float HornTarget(float k)   { return powf(k, HORN_CURVE); }

// player state (callback only)
float dry_g = 1.0f, wet_g = 1.0f, horn_g = 0.0f, fdn_in = 1.0f;
float c_horn = 0.001f, c_knob = 0.01f, c_freeze = 0.001f, er_level = 1.0f, late_level = 1.0f, horn_level = 1.0f;
float blk_dry[64], blk_er[64], blk_feed[64];
float frz_g = 0.0f, echo_g = 0.0f, inf_g = 0.0f, c_echo = 0.0001f, c_inf = 0.01f, echo_level = 0.5f;
float track_lp = 0.0f, track_acc = 0.0f; int track_n = 0;
int block_count = 0;
volatile bool frozen = false;
volatile bool infinite = false;
bool combo = false, fs1_was = false, fs2_was = false;
volatile bool led_near = false;
volatile int reset_slot_next = -1;

// Player side of the frame hand-off
void TakeFrame(int ramp) {
  if (!frame_ready) {                                    // loop() is late: hold still
    for (int i = 0; i < TAPS; i++) { reflections.dd[i] = 0.0f; reflections.dg[i] = 0.0f; }
    for (int c = 0; c < LOOPS; c++) { tail.dd[c] = 0.0f; tail.dg[c] = 0.0f; tail.dfa[c] = 0.0f; tail.dfb[c] = 0.0f; }
    for (int n = 0; n < CIRCLES; n++) { horn.dlen[n] = 0.0f; horn.dwin[n] = 0.0f; }
    return;
  }
  COMPILER_FENCE();
  const float inv = 1.0f / (float)ramp;
  for (int i = 0; i < TAPS; i++) {
    reflections.dd[i] = (frame_next.er_d[i] - reflections.d[i]) * inv;
    reflections.dg[i] = (frame_next.er_g[i] - reflections.g[i]) * inv;
  }
  for (int c = 0; c < LOOPS; c++) {
    tail.dd[c] = (frame_next.late_d[c] - tail.dcur[c]) * inv;
    tail.dg[c] = (frame_next.late_g[c] - tail.gcur[c]) * inv;
    tail.dfa[c] = (frame_next.fa[c] - tail.fa[c]) * inv;
    tail.dfb[c] = (frame_next.fb[c] - tail.fb[c]) * inv;
  }
  const int rs = reset_slot_next;
  for (int n = 0; n < CIRCLES; n++) {
    if (n == rs) {                                       // jumped ends of the horn: silent, start clean
      horn.Clear(n); horn.len[n] = frame_next.c_len[n]; horn.dlen[n] = 0.0f;
    } else {
      horn.dlen[n] = (frame_next.c_len[n] - horn.len[n]) * inv;
    }
    horn.dwin[n] = (frame_next.c_win[n] - horn.win[n]) * inv;
    horn.fb[n] = frame_next.c_fb[n];
  }
  led_near = frame_next.led;
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next); tone_tilt.Set(frame_next);
  COMPILER_FENCE();
  frame_ready = false;
}

// =============================================================================
// AUDIO (48-sample blocks; a new frame every FRAME_BLOCKS blocks)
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

  const float k_mix = KnobScaled(KNOB_1);
  const float dry_t = DryTarget(k_mix), wet_t = WetTarget(k_mix);
  const float horn_t = terrarium.Switch(SW_HORN) ? HornTarget(KnobScaled(KNOB_6)) * horn_level : 0.0f;
  tone_tilt.SetDb(ToneTargetDb(KnobScaled(KNOB_4)));
  gate.Update(); pre_comp.Update(); glue.Update();

  // 0-2: conditioning, gate, pre stages and history for the whole block, then all 81 reflections
  const int w0 = history.w;
  for (int i = 0; i < n_blk; i++) {
    blk_dry[i] = gate.Process(in_cond.Process(in[0][i]));                    // 0
    pre_comp.Detect(blk_dry[i]); glue.DetectDuck(blk_dry[i]);
    blk_feed[i] = pre_colour.Process(pre_comp.Apply(blk_dry[i]));           // P1, P2
    history.Write(blk_feed[i]);                                              // 1
    track_lp += 0.25f * (blk_dry[i] - track_lp);                             // T: 12 kHz copy
    track_acc += track_lp;
    if (++track_n == 4) {
      track_mem[track_w & (TRACK_LEN - 1)] = track_acc * 0.25f;
      track_w = (track_w + 1) & (TRACK_LEN - 1);
      track_acc = 0.0f; track_n = 0;
    }
  }
  reflections.ProcessBlock(history, w0, blk_er, n_blk);                      // 2

  for (int i = 0; i < n_blk; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob); fonepole(horn_g, horn_t, c_horn);
    fonepole(fdn_in, frozen ? 0.0f : 1.0f, c_freeze);
    fonepole(frz_g, frozen ? 1.0f : 0.0f, c_freeze);
    fonepole(inf_g, infinite ? 1.0f : 0.0f, c_inf);
    fonepole(echo_g, (frozen || infinite) ? echo_level : 0.0f, (frozen || infinite) ? c_freeze : c_echo);
    const float dry = blk_dry[i], er = blk_er[i], feed = blk_feed[i];
    const float hn = horn_g > 1e-6f ? horn.Process(er * fdn_in) : 0.0f;                  // 4
    const float late = tail.Process(tail_lowcut.Process((er * ER_TO_TAIL + hn * horn_g * HORN_TO_TAIL) * fdn_in),
                                    1.0f - fdn_in);                                      // 3
    const float wet0 = wet_lowcut.Process(tone_tilt.Process(er_level * er + late_level * late + horn_g * hn));   // 5
    const float wet1 = post_colour.Process(wet0);                                        // Q1
    glue.Detect(wet1);
    const float wet = glue.Apply(wet1);                                                  // Q2
    const float ech = echo.Process(feed, inf_g);                                         // E
    const float guitar = dry + frz_g * (feed - dry) + echo_g * echo_post.Process(ech);
    const float mixed = dry_g * guitar + wet_g * wet;                                    // 6
    const float safe = limiter.Process(out_cond.Process(mixed));                         // 7, 8
    out[0][i] = terrarium.Output(in[0][i], safe);                                        // bypass = untouched input
    out[1][i] = out[0][i];                                                               // Terrarium is mono
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void BuildFrame() {
  compiler.Compute(frame_next, KnobScaled(KNOB_5), SizeTarget(KnobScaled(KNOB_3)), DecayTarget(KnobScaled(KNOB_2)),
                   terrarium.Switch(SW_FIFTHS), terrarium.Switch(SW_ENDLESS));
  reset_slot_next = compiler.reset_slot;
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
  c_horn = CoefFromMs(HORN_SWITCH_MS, sample_rate);
  c_freeze = CoefFromMs(FREEZE_FADE_MS, sample_rate);
  er_level = DbToGain(ER_LEVEL_DB); late_level = DbToGain(LATE_LEVEL_DB); horn_level = DbToGain(HORN_LEVEL_DB);
  echo_level = DbToGain(ECHO_LEVEL_DB);
  c_echo = CoefFromMs(ECHO_FADE_MS, sample_rate); c_inf = CoefFromMs(INFINITE_FADE_MS, sample_rate);
  terrarium.UseFootswitch1ForBypass(false);          // FS1 handled here (taps on release, combos)

  BuildPseudosphere();
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  pre_comp.Init(PRE_COMP_THRESH_DB, PRE_COMP_RATIO, PRE_COMP_ATTACK_MS, PRE_COMP_RELEASE_MS, PRE_COMP_MAKEUP_DB);
  glue.Init(GLUE_THRESH_DB, GLUE_RATIO, GLUE_ATTACK_MS, GLUE_RELEASE_MS, GLUE_MAKEUP_DB); glue.duck_db = DUCK_DB;
  pre_colour.Init();
  echo.Init();
  history.Init(hist_mem, HIST_LEN);
  memset(track_mem, 0, sizeof(track_mem));
  tail.Init();
  horn.Init();
  tone_tilt.Init();
  tail_lowcut.Pass(true, WET_LOWCUT_HZ); wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  limiter.Init();

  // first frame goes straight in (no glide), the second waits for the first ramp
  compiler.Init(frame_rate);
  compiler.rate = RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, KnobScaled(KNOB_5));
  compiler.size = SizeTarget(KnobScaled(KNOB_3));
  compiler.root = compiler.root_target = Compiler::Fold(ROOT_HZ);
  BuildFrame();
  for (int i = 0; i < TAPS; i++) { reflections.d[i] = frame_next.er_d[i]; reflections.g[i] = frame_next.er_g[i]; }
  for (int c = 0; c < LOOPS; c++) {
    tail.dcur[c] = frame_next.late_d[c]; tail.gcur[c] = frame_next.late_g[c];
    tail.fa[c] = frame_next.fa[c]; tail.fb[c] = frame_next.fb[c];
  }
  for (int n = 0; n < CIRCLES; n++) { horn.len[n] = frame_next.c_len[n]; horn.win[n] = frame_next.c_win[n]; horn.fb[n] = frame_next.c_fb[n]; }
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next); tone_tilt.Set(frame_next);
  BuildFrame();
  frame_ready = true;

  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  if (tracker.Run() && terrarium.Switch(SW_FOLLOW)) compiler.root_target = Compiler::Fold(tracker.note_hz);
  if (!terrarium.Switch(SW_FOLLOW)) compiler.root_target = Compiler::Fold(ROOT_HZ);
  if (!frame_ready) {                                // the player took the last frame: build the next
    BuildFrame();
    COMPILER_FENCE();
    frame_ready = true;
  }
  const bool blink = (millis() / 60) & 1;
  terrarium.SetLed(LED_2, infinite ? blink : (frozen || (terrarium.EffectOn() && led_near)));
  delay(1);
}
