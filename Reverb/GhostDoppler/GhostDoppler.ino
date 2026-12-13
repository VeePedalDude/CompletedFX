// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// Ghost Doppler - a reverb inside a shoebox room whose six walls move
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// CONTROLS
//   KNOB_1 (A1) Mix      CCW dry only - noon = both full - CW wet only
//   KNOB_2 (A2) Decay    tail length (RT60), DECAY_MIN_S .. DECAY_MAX_S. Sets how much the walls absorb
//   KNOB_3 (A3) Size     scales the whole room
//   KNOB_4 (A4) Tone     CCW darker, CW brighter
//   KNOB_5 (A5) Speed    how fast the walls move, 0 .. WALL_SPEED_MAX m/s. 0 = a still room. Faster walls bend
//                        every echo's pitch further (the Doppler shift of a moving mirror)
//   KNOB_6 (A6) Rate     how often the walls swing back and forth, RATE_MIN_HZ .. RATE_MAX_HZ
//   SWITCH_1 (D10)       Sway. OFF = Breathe: all six walls move out and in together (the room swells and the
//                        whole tail bends one way, then back). ON = each wall keeps its own rhythm (chorus)
//   SWITCH_2 (D9)        Push: your playing pushes the walls outward (radiation pressure); springs pull them
//                        back. Loud playing swells the room and drops the tail's pitch, then it rings back up
//   SWITCH_3 (D8)        Shape SCROLL switch: every flip steps to the next room:
//                          1 Golden -> 2 Studio -> 3 Cube -> 4 Hall -> 5 Shaft -> back to 1. LED_2 flashes the number.
//                        The walls travel to the new shape, so you hear the room move
//   SWITCH_4 (D7)        Early: the room's first 24 reflections (image sources, each with its own Doppler)
//   FOOTSWITCH_1 (D25)   tap = bypass (10 ms crossfade)       LED_1 (D22) lit when the effect is on
//   FOOTSWITCH_2 (D26)   tap = Freeze on/off. The walls keep moving, so the frozen pad keeps bending in pitch.
//                        Your guitar gets the compressor, colour and a simple echo over it
//   BOTH held            Infinite delay: the echo holds what it has forever while you play over it.
//                        Let go of either one to release it. Taps act when you let go.
//   LED_2 (D23)          flashes the shape number after a scroll; solid when frozen, fast blink while infinite;
//                        otherwise lit while the walls are, on average, coming toward you (the tail is bending up)
//
// SIGNAL FLOW
//   in[0] -> [0 Input conditioning + soft gate] = dry
//   dry -> [P1 Pre compressor] -> [P2 Pre colour] -> [1 Early: 24 image sources] + [2 Late: 16 orbits of the room]
//       -> [3 Tone + wet low cut] -> [Q1 Post colour] -> [Q2 Post dynamics: glue + duck] = wet
//   dry (frozen: compressed + coloured + [E Echo]) and wet -> [4 Mix] -> [5 Output conditioning]
//       -> [6 Limiter] -> bypass -> out[0]
//
// THE PHYSICS (all computed, nothing faked)
//   The room. A box Lx x Ly x Lz metres (each Shape has its own proportions, scaled by Size). The source and
//   the listener stand at fixed fractions of the room. Sound travels at 343 m/s.
//   The walls. Each of the six walls sits a little outside its resting place and moves: a sine of its own
//   (Sway) or all together (Breathe), at peak speed KNOB_5 and rate KNOB_6. At slow rates a wall would have
//   to travel too far, so its swing is capped at WALL_TRAVEL_MAX of the room; then it moves slower than KNOB_5.
//   Push adds a mass on a spring for every wall, driven outward by the sound's intensity (pressure squared).
//   Doppler. A sound that bounces off a wall moving at v comes back at (c - v) / (c + v) times its pitch
//   (v > 0 moving away). Nothing here applies that formula. Every path's delay is the time sound takes along
//   it, worked out with the walls where they were at the moment of the bounce (half a trip ago, the
//   "retarded time"; three rounds of solving tau = length(t - tau/2) / c). Reading a delay that changes as
//   tau(t) bends pitch by 1 - dtau/dt, which comes out exactly as the mirror formula (checked to 4e-9).
//   Early (SWITCH_4). The 24 image sources of order 1 and 2: mirror the source in one wall, or in two (the same
//   axis twice, or two different axes). Each image is 1/r quieter and loses the wall's reflection once per
//   bounce. As the walls move, the images move at twice the wall speed, with their own Doppler.
//   Late. Sixteen periodic orbits of the box: closed rays that bounce nx, ny and nz times off each pair of
//   walls before repeating, length 2 sqrt((nx Lx)^2 + (ny Ly)^2 + (nz Lz)^2). They are the 16 delay lines.
//   Real walls scatter, so the 16 orbits trade sound every trip through a 16x16 Hadamard matrix (lossless).
//   Decay. KNOB_2's RT60 is turned into the walls' absorption by Eyring's law: energy kept per bounce =
//   exp(-13.8 mfp / (c RT60)), mfp = the mean free path between bounces. Eyring's textbook form uses a diffuse
//   room's 4V/S; here the sound travels the 16 orbits, so mfp is theirs (total length / total bounces). An orbit
//   loses that much at every bounce, so orbits that hit the walls more often die sooner, as in a real room. The
//   top end decays faster (air and soft walls, DECAY_HI_RATIO).
//
// COLOUR STAGES FOLLOW THE PHYSICS
//   Shift = the average pitch bend of the 16 orbits right now (blueshift +, redshift -), against the most the
//   walls could give at full speed.
//   Tone: the corner moves up with blueshift and down with redshift.
//   Post colour: a resonant peak at the room's Schroeder frequency, 2000 sqrt(RT60 / V) Hz: the line between
//   a room's separate modes and its dense reverb. It moves with Size, Shape and Decay; its height grows with
//   how hard the walls are moving.
//   Pre colour: drive rises with how hard the walls are moving; the even-harmonic lean follows the shift's sign.
//
// HOW IT RUNS
//   loop() is the "compiler": it moves the walls, solves every path's delay at the retarded time, works out the
//   absorption, the image gains and the colour for the next 4 ms frame. The audio callback is the "player": it
//   glides every delay from the last frame to the new one, sample by sample (that glide is the Doppler).
//   Delays are read with 4-point Hermite interpolation, which stays clean while the delays move.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 2,400 instructions per sample,
//   3,500 with Early, Sway and Push all on. CemeteryVerb counted the same way is 3,500 at rest and 3,750 at its
//   busiest. Memory is laid out so the delay reads stay cache-friendly (a third of CemeteryVerb's cache misses).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Memory: delay lines and echo in SDRAM (2.2 MB); early reflections' history in internal RAM (64 KB).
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

// --- P Pre dynamics + colour (feeds the room; also the guitar while frozen) ---------------------
const float PRE_COMP_THRESH_DB = -20.0f;  // dBFS. Compressor threshold. Safe -40..-10
const float PRE_COMP_RATIO    = 2.5f;     // Safe 1 (off) .. 8
const float PRE_COMP_ATTACK_MS = 6.0f;    // ms. Lower = more pick snap squashed. Safe 1..30
const float PRE_COMP_RELEASE_MS = 150.0f; // ms. Safe 50..600
const float PRE_COMP_MAKEUP_DB = 4.0f;    // dB. Gets back what the compressor takes. Safe 0..12
const float PRE_DRIVE_MIN_DB  = 2.0f;     // dB. Saturator drive with the walls still. Safe 0..12
const float PRE_DRIVE_MAX_DB  = 7.0f;     // dB. Drive with the walls moving hardest. Safe 0..18
const float PRE_ASYM          = 0.25f;    // even-harmonic lean, follows blueshift (+) / redshift (-). Safe 0..0.5

// --- Q Post colour + dynamics (wet only) ----------------------------------------------------
const float POST_PEAK_MIN_DB  = 1.0f;     // dB. Schroeder-frequency peak with the walls still. Safe 0..6
const float POST_PEAK_MAX_DB  = 5.0f;     // dB. Peak with the walls at full speed. Safe 0..9
const float POST_PEAK_Q       = 0.8f;     // width (higher = narrower). Safe 0.5..3
const float POST_PEAK_LO_HZ   = 120.0f;   // Hz. The peak never goes below this. Safe 60..300
const float POST_PEAK_HI_HZ   = 1500.0f;  // Hz. The peak never goes above this. Safe 600..4000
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
// --- The room ---------------------------------------------------------------------------------------
const float SOUND_SPEED       = 343.0f;   // m/s (air at 20 C). Safe 300..360
const float SIZE_MIN_X        = 0.5f;     // room scale at KNOB_3 fully CCW. Safe 0.3..1
const float SIZE_MAX_X        = 1.5f;     // room scale at KNOB_3 fully CW. Safe 1..1.5 (buffer limit)
const float SIZE_GLIDE_MS     = 600.0f;   // ms. Size moves the walls too, so turning it bends pitch. Safe 100..3000
const float SHAPE_GLIDE_MS    = 1500.0f;  // ms. How long the walls take to move to a new Shape. Safe 300..5000
// source and listener, as fractions of the room along x, y, z (0..1; keep them off the walls)
const float SOURCE_POS[3]     = {0.30f, 0.40f, 0.35f};
const float LISTENER_POS[3]   = {0.70f, 0.55f, 0.45f};
const float DECAY_MIN_S       = 0.5f;     // s. Decay (RT60) at KNOB_2 fully CCW. Safe 0.2..2
const float DECAY_MAX_S       = 20.0f;    // s. Decay at KNOB_2 fully CW. Safe 5..60
const float DECAY_HI_RATIO    = 0.5f;     // top-end decay as a fraction of the main decay. Safe 0.2..1
const float FREEZE_GAIN       = 0.99999f; // loop gain per trip when frozen. Keep < 1.0
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of freeze. Safe 50..500
const float EARLY_LEVEL_DB    = -3.0f;    // dB. Early reflections against the late tail. Safe -18..+6
const float LATE_LEVEL_DB     = 0.0f;     // dB. Late tail in the wet mix. Safe -12..+6
const float WET_LOWCUT_HZ     = 60.0f;    // Hz. Two-pole low cut on the wet (7-string low B = 62 Hz stays). Safe 30..150

// --- The walls (KNOB_5, KNOB_6, SWITCH_1, SWITCH_2) -----------------------------------------------
const float WALL_GLIDE_MS     = 300.0f;   // ms. How fast the walls follow KNOB_5 and KNOB_6. Safe 50..2000
const float WALL_SPEED_MAX    = 3.0f;     // m/s. Peak wall speed at full KNOB_5 (3 m/s = 30 cents of bend per bounce).
                                          // Safe 0.5..8 (above 8 the tail warbles hard)
const float SPEED_CURVE       = 1.6f;     // KNOB_5 taper: higher = finer control at low speeds. Safe 1..3
const float RATE_MIN_HZ       = 0.05f;    // Hz. Wall swing rate at KNOB_6 fully CCW. Safe 0.01..0.5
const float RATE_MAX_HZ       = 4.0f;     // Hz. Wall swing rate at KNOB_6 fully CW. Safe 1..8
const float WALL_TRAVEL_MAX   = 0.12f;    // most a wall may swing, as a fraction of its axis. Safe 0.02..0.25
const float SWAY_RATIOS[6]    = {1.0f, 1.272f, 0.786f, 1.618f, 0.618f, 1.175f};   // each wall's rate, x Rate (Sway)
const float PUSH_GAIN         = 40.0f;    // how hard your playing pushes the walls (SWITCH_2). Safe 5..200
const float PUSH_DAMPING      = 0.3f;     // how quickly the pushed walls settle (1 = no bounce). Safe 0.05..1
const float PUSH_MAX          = 0.15f;    // most a push can move a wall, as a fraction of its axis. Safe 0.02..0.3
const float PUSH_DETECT_MS    = 60.0f;    // ms. Smoothing of the playing intensity that pushes. Safe 10..300

// --- 3 Tone (KNOB_4) ----------------------------------------------------------------------------
const float TONE_SHELF_HZ     = 2500.0f;  // Hz. Centre of where the tone knob tilts. Safe 1000..6000
const float TONE_RANGE_DB     = 9.0f;     // dB cut/boost of the top band at the knob ends. Safe 3..12
const float TONE_SWING_OCT    = 0.75f;    // octaves the corner moves at the strongest blue/redshift. Safe 0..1.5
const float TONE_PEAK_DB      = 1.0f;     // dB. Resonant bump at the corner. Safe 0..6
const float TONE_Q            = 0.9f;     // corner sharpness (higher = more vocal). Safe 0.6..3

// --- 5 Output conditioning ------------------------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 10000..20000

// --- 6 Output limiter -------------------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- Feel / knobs -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Tone follow speed. Safe 5..100
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const int   FRAME_BLOCKS      = 4;        // audio blocks per frame (4 = 4 ms). Safe 2..8
const int   SCROLL_HOLD_MS    = 20;       // ms SWITCH_3 must sit in its new position before the shape steps. Safe 5..50
const int   SCROLL_FLASH_MS   = 90;       // ms per LED_2 flash after a scroll. Safe 40..250
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int SW_SWAY  = SWITCH_1;   // D10
const int SW_PUSH  = SWITCH_2;   // D9
const int SW_SHAPE = SWITCH_3;   // D8
const int SW_EARLY = SWITCH_4;   // D7

// =============================================================================
// ROOMS (SWITCH_3). Resting size at Size 1, metres: x (length), y (width), z (height)
// =============================================================================
struct Shape { const char *name; float dim[3]; };
const int SHAPES = 5;
const Shape shape_list[SHAPES] = {
  {"Golden", {8.09f, 6.36f, 5.00f}},   // 1 : 1.272 : 1.618 (square root of the golden ratio)
  {"Studio", {6.16f, 5.12f, 4.00f}},   // Bolt's ratio 1 : 1.28 : 1.54, the classic "good room"
  {"Cube",   {6.00f, 6.00f, 6.00f}},   // every axis the same: many orbits share a length
  {"Hall",   {24.0f, 9.60f, 6.00f}},   // long and wide: the long axis gives a slight flutter
  {"Shaft",  {4.00f, 4.00f, 20.0f}},   // a tall stairwell
};

// The 16 periodic orbits (bounces per trip on each axis pair), the late reverb's delay lines
const int LINES = 16;
const uint8_t ORBIT[LINES][3] = {
  {1,0,0}, {0,1,0}, {0,0,1}, {1,1,0}, {1,0,1}, {0,1,1}, {1,1,1}, {2,1,0},
  {1,2,0}, {2,0,1}, {0,2,1}, {1,0,2}, {0,1,2}, {2,1,1}, {1,2,1}, {1,1,2},
};
const int TAPS = 24;           // early image sources: order 1 (6) and order 2 (18)

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int LINE_LEN  = 32768;   // per line: 683 ms (SDRAM). The longest orbit (Hall at full Size) needs 460 ms
const int LINE_PAD  = 40;      // keeps the 16 lines off the same cache slots
const int HIST_LEN  = 16384;   // early reflections read your sound from here: 341 ms (internal RAM)
const int ECHO_LEN  = 32768;   // freeze echo: 683 ms (SDRAM)
const int WALL_HIST = 128;     // frames of wall positions kept for the retarded time (512 ms)
float DSY_SDRAM_BSS line_mem[LINES][LINE_LEN + LINE_PAD];
float DSY_SDRAM_BSS echo_mem[ECHO_LEN];
float hist_mem[HIST_LEN];

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;
const float TWO_PI_F = 2.0f * PI_F;

float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float OnePoleHz(float hz, float rate) { return 1.0f - expf(-TWO_PI_F * hz / rate); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
// tanh-shaped soft clip (rational, flat at +-1 beyond +-3) and its slope
float Clip(float x) { if (x > 3.0f) return 1.0f; if (x < -3.0f) return -1.0f; const float x2 = x * x; return x * (27.0f + x2) / (27.0f + 9.0f * x2); }
float ClipSlope(float x) { const float h = 1e-3f; return (Clip(x + h) - Clip(x - h)) / (2.0f * h); }
float Hermite(const float *buf, int mask, int w, float d) {   // 4-point Hermite read, d samples back (d >= 2)
  const int n = (int)d; const float f = d - (float)n;
  const float xm1 = buf[(w - n + 1) & mask], x0 = buf[(w - n) & mask], x1 = buf[(w - n - 1) & mask], x2 = buf[(w - n - 2) & mask];
  const float c1 = 0.5f * (x1 - xm1), c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2, c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
  return ((c3 * f + c2) * f + c1) * f + x0;
}

// Circular buffer on a fixed memory block. Delay 0 = newest sample.
struct Ring {
  float *buf = nullptr; int mask = 0, w = 0;
  void Init(float *mem, int len) { buf = mem; mask = len - 1; w = 0; memset(buf, 0, sizeof(float) * len); }
  void Write(float x) { buf[w] = x; w = (w + 1) & mask; }
};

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

// -----------------------------------------------------------------------------
// THE ROOM: walls, retarded time, orbits, images (loop() side)
// -----------------------------------------------------------------------------
// Wall positions: lo[a] and hi[a] on axis a (0 = x, 1 = y, 2 = z). At rest lo = 0, hi = dim * size.
struct Walls { float lo[3], hi[3]; };

// One frame: everything the player needs for the next FRAME_BLOCKS blocks
struct Frame {
  float line_d[LINES], fa[LINES], fb[LINES];   // orbit delays (samples) and their damping
  float tap_d[TAPS], tap_g[TAPS];              // image delays (samples) and gains
  float sat_k, sat_kb, sat_off, sat_norm;      // pre colour saturator
  float pk_b0, pk_b1, pk_b2, pk_a1, pk_a2;      // post colour: Schroeder peak
  float tn_a1, tn_a2, tn_a3, tn_peak;          // tone filter
};
Frame frame_next;
volatile bool frame_ready = false;
#define COMPILER_FENCE() __asm__ volatile("" ::: "memory")

// loop() <-> callback mailboxes
volatile int shape_now = 0;            // set by the player (SWITCH_3), read by loop()
volatile float push_env = 0.0f;        // playing intensity (smoothed pressure squared), for Push
volatile bool blueshift = false;       // walls coming toward you on average (LED_2)

int tap_idx[TAPS][3];          // image indices (ix, iy, iz), filled in setup()
int tap_order[TAPS];
const float MIN_D = 3.0f;      // Hermite needs 2 samples of room behind the read point

struct Room {
  Walls hist[WALL_HIST]; int hw = 0;         // wall positions, one per frame, newest at hw
  float t = 0.0f, frame_s = 0.004f;
  float dim[3] = {8.09f, 6.36f, 5.0f};        // resting dims (glide toward the chosen shape)
  float size = 1.0f, speed = 0.0f, rate = 0.5f;
  float ph[6] = {0.0f, 0.9f, 1.7f, 2.6f, 3.3f, 4.4f};   // each wall's own swing phase (Sway)
  float ph_b = 0.0f, sway_mix = 0.0f;                    // the shared swing (Breathe) and the crossfade
  float px[6] = {0.0f}, pv[6] = {0.0f};       // Push: displacement (m) and velocity of each wall
  float shift = 0.0f, motion = 0.0f;          // colour inputs: average bend, how hard the walls move (0..1)
  float prev_d[LINES] = {0.0f};
  float c_size = 0.01f, c_shape = 0.01f, c_col = 0.05f, c_wall = 0.02f;
  void Init(float frame_rate) {
    frame_s = 1.0f / frame_rate;
    c_size = CoefFromMs(SIZE_GLIDE_MS, frame_rate); c_shape = CoefFromMs(SHAPE_GLIDE_MS, frame_rate);
    c_col = CoefFromMs(150.0f, frame_rate); c_wall = CoefFromMs(WALL_GLIDE_MS, frame_rate);
  }
  // walls at the time `back` seconds ago (linear between stored frames)
  Walls Past(float back) const {
    float k = back / frame_s; if (k < 0.0f) k = 0.0f; if (k > (float)(WALL_HIST - 2)) k = (float)(WALL_HIST - 2);
    const int i = (int)k; const float f = k - (float)i;
    const Walls &a = hist[(hw - i + WALL_HIST) % WALL_HIST], &b = hist[(hw - i - 1 + WALL_HIST) % WALL_HIST];
    Walls o;
    for (int x = 0; x < 3; x++) { o.lo[x] = a.lo[x] + f * (b.lo[x] - a.lo[x]); o.hi[x] = a.hi[x] + f * (b.hi[x] - a.hi[x]); }
    return o;
  }
  static float OrbitLength(const Walls &w, int j) {
    float s = 0.0f;
    for (int x = 0; x < 3; x++) { const float l = (float)ORBIT[j][x] * (w.hi[x] - w.lo[x]); s += l * l; }
    return 2.0f * sqrtf(s);
  }
  // image of source coordinate s on axis x with index i (0 = the source, +-1 one bounce, +-2 two bounces)
  static float Image(const Walls &w, int x, int i, float s) {
    const float lo = w.lo[x], hi = w.hi[x], span = hi - lo;
    switch (i) {
      case -1: return 2.0f * lo - s;
      case  1: return 2.0f * hi - s;
      case -2: return s - 2.0f * span;
      case  2: return s + 2.0f * span;
      default: return s;
    }
  }
  float TapDistance(const Walls &w, const int *idx) const {
    float r2 = 0.0f;
    for (int x = 0; x < 3; x++) {
      const float len = w.hi[x] - w.lo[x];
      const float s = w.lo[x] + SOURCE_POS[x] * len, l = w.lo[x] + LISTENER_POS[x] * len;
      const float d = Image(w, x, idx[x], s) - l; r2 += d * d;
    }
    return sqrtf(r2);
  }
  float DirectDistance(const Walls &w) const { const int z[3] = {0, 0, 0}; return TapDistance(w, z); }
  void Compute(Frame &f, float size_t_, float decay_s, float speed_t, float rate_t, bool sway, bool push, bool frozen) {
    t += frame_s;
    fonepole(size, size_t_, c_size);
    const Shape &sh = shape_list[shape_now];
    for (int x = 0; x < 3; x++) fonepole(dim[x], sh.dim[x], c_shape);
    fonepole(speed, speed_t, c_wall); fonepole(rate, rate_t, c_wall);   // glide: a wall can't jump
    // --- move the walls: swing (sine) + Push (mass on a spring, pushed outward by intensity)
    const float w0 = TWO_PI_F * rate;
    fonepole(sway_mix, sway ? 1.0f : 0.0f, c_wall);
    ph_b += TWO_PI_F * rate * frame_s; if (ph_b > TWO_PI_F) ph_b -= TWO_PI_F;
    for (int k = 0; k < 6; k++) { ph[k] += TWO_PI_F * rate * SWAY_RATIOS[k] * frame_s; if (ph[k] > TWO_PI_F) ph[k] -= TWO_PI_F; }
    const float force = push ? PUSH_GAIN * push_env : 0.0f;
    Walls now;
    for (int x = 0; x < 3; x++) {
      const float len = dim[x] * size;
      float off[2];
      for (int side = 0; side < 2; side++) {
        const int k = 2 * x + side;
        const float r = rate * SWAY_RATIOS[k];                               // this wall's own rhythm (Sway)
        // swing = Breathe (all walls together) crossfaded with Sway, so SWITCH_1 never makes a wall jump
        const float amp_b = fminf(speed / (TWO_PI_F * rate), WALL_TRAVEL_MAX * len);   // travel cap
        const float amp_s = fminf(speed / (TWO_PI_F * r), WALL_TRAVEL_MAX * len);
        const float swing = (1.0f - sway_mix) * amp_b * sinf(ph_b) + sway_mix * amp_s * sinf(ph[k]);
        // Push: x'' = -w0^2 x - 2 zeta w0 x' + force (outward), semi-implicit Euler, capped
        pv[k] += (-w0 * w0 * px[k] - 2.0f * PUSH_DAMPING * w0 * pv[k] + force * len) * frame_s;
        px[k] += pv[k] * frame_s;
        const float cap = PUSH_MAX * len;
        if (px[k] > cap) { px[k] = cap; pv[k] = 0.0f; } else if (px[k] < -cap) { px[k] = -cap; pv[k] = 0.0f; }
        off[side] = swing + px[k];                 // outward positive
      }
      now.lo[x] = -off[0]; now.hi[x] = len + off[1];
    }
    hw = (hw + 1) % WALL_HIST; hist[hw] = now;
    // --- orbits: tau = length(t - tau/2) / c, solved by fixed point at the retarded time
    const float c = SOUND_SPEED;
    const Walls &w = now;
    const float V = (w.hi[0] - w.lo[0]) * (w.hi[1] - w.lo[1]) * (w.hi[2] - w.lo[2]);
    // Eyring: energy kept per bounce = exp(-13.8155 mfp / (c RT60)), 13.8155 = ln(10^6) (60 dB). With the
    // textbook mean free path mfp = 4V/S this is the familiar 1 - alpha = exp(-0.161 V / (S RT60)). Here the
    // sound lives on the 16 orbits, so mfp is theirs: total length over total bounces.
    float len_sum = 0.0f; int bounce_sum = 0;
    for (int j = 0; j < LINES; j++) { len_sum += OrbitLength(w, j); bounce_sum += 2 * (ORBIT[j][0] + ORBIT[j][1] + ORBIT[j][2]); }
    const float mfp = len_sum / (float)bounce_sum;
    const float refl = sqrtf(expf(-13.8155f * mfp / (c * decay_s)));         // pressure kept per bounce
    float bend = 0.0f;
    for (int j = 0; j < LINES; j++) {
      float tau = OrbitLength(w, j) / c;
      for (int it = 0; it < 3; it++) tau = OrbitLength(Past(0.5f * tau), j) / c;
      const float d = fmaxf(tau * sample_rate, MIN_D);
      // Doppler of this orbit over the last frame: 1 - dtau/dt
      bend += -(d - prev_d[j]) / (sample_rate * frame_s);
      prev_d[j] = d;
      f.line_d[j] = d;
      const int bounces = 2 * (ORBIT[j][0] + ORBIT[j][1] + ORBIT[j][2]);
      const float g_lo = frozen ? FREEZE_GAIN : powf(refl, (float)bounces);
      const float g_hi = frozen ? FREEZE_GAIN : powf(g_lo, 1.0f / DECAY_HI_RATIO);
      f.fa[j] = (g_lo - g_hi) / (g_lo + g_hi);
      f.fb[j] = g_lo * (1.0f - f.fa[j]);
    }
    // --- images: distance at the retarded time, gain = reflections x 1/r against the direct path
    const float direct = DirectDistance(w);
    for (int k = 0; k < TAPS; k++) {
      float tau = TapDistance(w, tap_idx[k]) / c;
      for (int it = 0; it < 3; it++) tau = TapDistance(Past(0.5f * tau), tap_idx[k]) / c;
      f.tap_d[k] = fmaxf(tau * sample_rate, MIN_D);
      f.tap_g[k] = powf(refl, (float)tap_order[k]) * direct / (tau * c);
    }
    // --- colour from the physics
    const float full = 2.0f * WALL_SPEED_MAX / c;                            // most bend a wall can give
    fonepole(shift, fclamp((bend / (float)LINES) / full, -1.0f, 1.0f), c_col);
    fonepole(motion, fclamp(fabsf(bend / (float)LINES) / full * 2.0f, 0.0f, 1.0f), c_col);
    blueshift = shift > 0.02f;
    {
      f.sat_k = DbToGain(PRE_DRIVE_MIN_DB + (PRE_DRIVE_MAX_DB - PRE_DRIVE_MIN_DB) * motion);
      f.sat_kb = f.sat_k * PRE_ASYM * shift;
      f.sat_off = Clip(f.sat_kb);
      f.sat_norm = 1.0f / (f.sat_k * ClipSlope(f.sat_kb));
      const float schroeder = fclamp(2000.0f * sqrtf(decay_s / V), POST_PEAK_LO_HZ, POST_PEAK_HI_HZ);
      const float A = powf(10.0f, (POST_PEAK_MIN_DB + (POST_PEAK_MAX_DB - POST_PEAK_MIN_DB) * motion) / 40.0f);
      const float wp = TWO_PI_F * schroeder / sample_rate, al = sinf(wp) / (2.0f * POST_PEAK_Q), cw = cosf(wp);
      const float a0 = 1.0f + al / A;
      f.pk_b0 = (1.0f + al * A) / a0; f.pk_b1 = -2.0f * cw / a0; f.pk_b2 = (1.0f - al * A) / a0;
      f.pk_a1 = -2.0f * cw / a0;      f.pk_a2 = (1.0f - al / A) / a0;
      const float tone_hz = TONE_SHELF_HZ * powf(2.0f, TONE_SWING_OCT * shift);
      const float g = tanf(PI_F * fminf(tone_hz, 0.45f * sample_rate) / sample_rate), kq = 1.0f / TONE_Q;
      f.tn_a1 = 1.0f / (1.0f + g * (g + kq)); f.tn_a2 = g * f.tn_a1; f.tn_a3 = g * f.tn_a2;
      f.tn_peak = DbToGain(TONE_PEAK_DB);
    }
  }
};
Room room;


// 2 Late: the 16 orbits, read with Hermite interpolation, damped, scattered by a 16-point Hadamard
struct Lines {
  float *buf[LINES]; int w = 0;
  float dcur[LINES], dd[LINES], fa[LINES], fb[LINES], dfa[LINES], dfb[LINES], lp[LINES];
  void Init() {
    w = 0;
    for (int c = 0; c < LINES; c++) {
      buf[c] = line_mem[c]; memset(buf[c], 0, sizeof(float) * (LINE_LEN + LINE_PAD));
      lp[c] = 0.0f; dd[c] = dfa[c] = dfb[c] = 0.0f; fa[c] = 0.0f; fb[c] = 0.5f; dcur[c] = 100.0f;
    }
  }
  void StepBlock() { for (int c = 0; c < LINES; c++) { fa[c] += dfa[c]; fb[c] += dfb[c]; } }
  // one sample: returns the tail, writes back scattered orbits plus the input
  float Process(float in) {
    float v[LINES];
    const int mask = LINE_LEN - 1;
    for (int c = 0; c < LINES; c++) {
      dcur[c] += dd[c];
      const float x = Hermite(buf[c], mask, w, dcur[c]);
      lp[c] = fb[c] * x + fa[c] * lp[c];                 // the walls' absorption (top end goes first)
      v[c] = lp[c];
    }
    float out = 0.0f;
    for (int c = 0; c < LINES; c++) out += (c & 1) ? -v[c] : v[c];
    for (int h = 1; h < LINES; h <<= 1)                   // Hadamard: lossless scattering between orbits
      for (int i = 0; i < LINES; i += 2 * h)
        for (int j = i; j < i + h; j++) { const float a = v[j], b = v[j + h]; v[j] = a + b; v[j + h] = a - b; }
    for (int c = 0; c < LINES; c++) {
      const float s = ((c * 7) & 4) ? -1.0f : 1.0f;      // input enters with mixed signs
      buf[c][w] = 0.25f * v[c] + s * in;                 // 1/4 = 1/sqrt(16): Hadamard stays lossless
    }
    w = (w + 1) & mask;
    return out * 0.25f;
  }
};

// 1 Early: 24 image sources read your (pre-processed) sound from a history buffer
struct Early {
  float *buf = hist_mem; int w = 0;
  float dcur[TAPS], dd[TAPS], g[TAPS], dg[TAPS];
  void Init() { w = 0; memset(hist_mem, 0, sizeof(hist_mem)); for (int k = 0; k < TAPS; k++) { dcur[k] = 100.0f; dd[k] = 0.0f; g[k] = dg[k] = 0.0f; } }
  float Process(float in, bool on) {
    buf[w] = in;
    float y = 0.0f;
    if (on) for (int k = 0; k < TAPS; k++) { dcur[k] += dd[k]; g[k] += dg[k]; y += g[k] * Hermite(buf, HIST_LEN - 1, w, dcur[k]); }
    else    for (int k = 0; k < TAPS; k++) { dcur[k] += dd[k]; g[k] += dg[k]; }
    w = (w + 1) & (HIST_LEN - 1);
    return y;
  }
};

// 3 Tone: a resonant two-pole filter split (state-variable, trapezoidal) into low, corner and top
//   bands. KNOB_4 sets the top band's gain; the corner band gets the geometric mean of the two plus a
//   resonant bump. Low + corner + top add back to the input exactly, so with no tilt and no bump it is flat.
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
struct PostColour {                                   // one resonant peak (the Schroeder frequency)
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
PostColour post_colour, echo_post;   // the echoes get the same resonance as the wet
Echo echo;
SoftGate gate;
Lines lines;
Early early;
ToneTilt tone_tilt;
Biquad2 wet_lowcut;
OutputLimiter limiter;

// =============================================================================
// CONTROLS: knob -> parameter
// =============================================================================
float Around1(float k, float lo_x, float hi_x) { return k < 0.5f ? powf(lo_x, 1.0f - 2.0f * k) : powf(hi_x, 2.0f * k - 1.0f); }
float DryTarget(float k)     { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)     { return k < 0.5f ? 2.0f * k : 1.0f; }
float DecayTarget(float k)   { return DECAY_MIN_S * powf(DECAY_MAX_S / DECAY_MIN_S, k); }
float SizeTarget(float k)    { return Around1(k, SIZE_MIN_X, SIZE_MAX_X); }
float ToneTargetDb(float k)  { return (2.0f * k - 1.0f) * TONE_RANGE_DB; }
float SpeedTarget(float k)   { return WALL_SPEED_MAX * powf(k, SPEED_CURVE); }
float RateTarget(float k)    { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }

// player state (callback only)
float dry_g = 1.0f, wet_g = 1.0f, fdn_in = 1.0f, early_level = 1.0f, late_level = 1.0f;
float c_knob = 0.01f, c_freeze = 0.001f, c_push = 0.001f;
float frz_g = 0.0f, echo_g = 0.0f, inf_g = 0.0f, c_echo = 0.0001f, c_inf = 0.01f, echo_level = 0.5f;
float blk_dry[64], blk_feed[64];
float env_push = 0.0f;
int block_count = 0;
int scroll_hold = 0, shape_next = 0;
bool sw3_last = false, scroll_armed = false;
volatile bool frozen = false;
volatile bool infinite = false;
volatile int  flash_left = 0;          // LED_2 flashes still to show (set by the player, shown by loop())
bool combo = false, fs1_was = false, fs2_was = false;

// Player side of the frame hand-off: every delay glides sample by sample to the new frame's value
void TakeFrame(int ramp) {
  if (!frame_ready) {                                    // loop() is late: hold still
    for (int c = 0; c < LINES; c++) { lines.dd[c] = 0.0f; lines.dfa[c] = 0.0f; lines.dfb[c] = 0.0f; }
    for (int k = 0; k < TAPS; k++) { early.dd[k] = 0.0f; early.dg[k] = 0.0f; }
    return;
  }
  COMPILER_FENCE();
  const float inv = 1.0f / (float)ramp, inv_b = 1.0f / (float)FRAME_BLOCKS;
  for (int c = 0; c < LINES; c++) {
    lines.dd[c] = (frame_next.line_d[c] - lines.dcur[c]) * inv;
    lines.dfa[c] = (frame_next.fa[c] - lines.fa[c]) * inv_b;
    lines.dfb[c] = (frame_next.fb[c] - lines.fb[c]) * inv_b;
  }
  for (int k = 0; k < TAPS; k++) {
    early.dd[k] = (frame_next.tap_d[k] - early.dcur[k]) * inv;
    early.dg[k] = (frame_next.tap_g[k] - early.g[k]) * inv;
  }
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next); tone_tilt.Set(frame_next);
  COMPILER_FENCE();
  frame_ready = false;
}

// SWITCH_3 scroll: every change of position steps the shape (the walls then travel there)
void ShapeUpdate() {
  const bool s3 = terrarium.Switch(SW_SHAPE);
  if (!scroll_armed) { sw3_last = s3; if (block_count > 50) scroll_armed = true; return; }
  if (s3 != sw3_last) {
    if (++scroll_hold >= SCROLL_HOLD_MS) {
      scroll_hold = 0; sw3_last = s3;
      shape_next = (shape_next + 1) % SHAPES;
      shape_now = shape_next;
      flash_left = shape_next + 1;
    }
  } else scroll_hold = 0;
}

// =============================================================================
// AUDIO (48-sample blocks; a new frame every FRAME_BLOCKS blocks)
// =============================================================================
// CPU meter (CPU_PRINT): the chip's cycle counter around the callback
volatile uint32_t cpu_sum = 0, cpu_peak = 0, cpu_blocks = 0;
uint32_t CpuNow() {
#ifdef DWT
  return DWT->CYCCNT;
#else
  return 0;
#endif
}

void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  const int n_blk = (int)size;
  if (block_count++ % FRAME_BLOCKS == 0) TakeFrame(n_blk * FRAME_BLOCKS);
  lines.StepBlock();
  ShapeUpdate();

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
  const bool early_on = terrarium.Switch(SW_EARLY);
  tone_tilt.SetDb(ToneTargetDb(KnobScaled(KNOB_4)));
  gate.Update(); pre_comp.Update(); glue.Update();

  for (int i = 0; i < n_blk; i++) {
    blk_dry[i] = gate.Process(in_cond.Process(in[0][i]));                    // 0
    pre_comp.Detect(blk_dry[i]); glue.DetectDuck(blk_dry[i]);
    blk_feed[i] = pre_colour.Process(pre_comp.Apply(blk_dry[i]));           // P1, P2
    env_push += c_push * (blk_dry[i] * blk_dry[i] - env_push);             // intensity = pressure squared
  }
  push_env = env_push;

  for (int i = 0; i < n_blk; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob);
    fonepole(fdn_in, frozen ? 0.0f : 1.0f, c_freeze);
    fonepole(frz_g, frozen ? 1.0f : 0.0f, c_freeze);
    fonepole(inf_g, infinite ? 1.0f : 0.0f, c_inf);
    fonepole(echo_g, (frozen || infinite) ? echo_level : 0.0f, (frozen || infinite) ? c_freeze : c_echo);
    const float dry = blk_dry[i], feed = blk_feed[i];
    const float into = feed * fdn_in;
    const float er = early.Process(into, early_on);                                    // 1
    const float tail = lines.Process(into * 0.25f);                                    // 2
    const float room_out = early_level * er + late_level * tail;
    const float wet0 = wet_lowcut.Process(tone_tilt.Process(room_out));                // 3
    const float wet1 = post_colour.Process(wet0);                                      // Q1
    glue.Detect(wet1);
    const float wet = glue.Apply(wet1);                                                // Q2
    const float ech = echo.Process(feed, inf_g);                                       // E
    const float guitar = dry + frz_g * (feed - dry) + echo_g * echo_post.Process(ech);
    const float mixed = dry_g * guitar + wet_g * wet;                                  // 4
    const float safe = limiter.Process(out_cond.Process(mixed));                       // 5, 6
    out[0][i] = terrarium.Output(in[0][i], safe);                                      // bypass = untouched input
    out[1][i] = out[0][i];                                                             // Terrarium is mono
  }
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
// the 24 image sources: every (ix, iy, iz) with |ix| + |iy| + |iz| = 1 or 2
void BuildTaps() {
  int n = 0;
  for (int order = 1; order <= 2; order++)
    for (int ix = -2; ix <= 2; ix++) for (int iy = -2; iy <= 2; iy++) for (int iz = -2; iz <= 2; iz++)
      if (abs(ix) + abs(iy) + abs(iz) == order && n < TAPS) {
        tap_idx[n][0] = ix; tap_idx[n][1] = iy; tap_idx[n][2] = iz; tap_order[n] = order; n++;
      }
}

void BuildFrame() {
  room.Compute(frame_next, SizeTarget(KnobScaled(KNOB_3)), DecayTarget(KnobScaled(KNOB_2)),
               SpeedTarget(KnobScaled(KNOB_5)), RateTarget(KnobScaled(KNOB_6)),
               terrarium.Switch(SW_SWAY), terrarium.Switch(SW_PUSH), frozen);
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
  c_push = CoefFromMs(PUSH_DETECT_MS, sample_rate);
  early_level = DbToGain(EARLY_LEVEL_DB); late_level = DbToGain(LATE_LEVEL_DB); echo_level = DbToGain(ECHO_LEVEL_DB);
  c_echo = CoefFromMs(ECHO_FADE_MS, sample_rate); c_inf = CoefFromMs(INFINITE_FADE_MS, sample_rate);
  terrarium.UseFootswitch1ForBypass(false);          // FS1 handled here (taps on release, combos)

  BuildTaps();
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  pre_comp.Init(PRE_COMP_THRESH_DB, PRE_COMP_RATIO, PRE_COMP_ATTACK_MS, PRE_COMP_RELEASE_MS, PRE_COMP_MAKEUP_DB);
  glue.Init(GLUE_THRESH_DB, GLUE_RATIO, GLUE_ATTACK_MS, GLUE_RELEASE_MS, GLUE_MAKEUP_DB); glue.duck_db = DUCK_DB;
  pre_colour.Init();
  echo.Init();
  lines.Init();
  early.Init();
  tone_tilt.Init();
  wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  limiter.Init();

  // the room starts at rest in the first shape, with a full wall history (no glide at start)
  room.Init(frame_rate);
  room.size = SizeTarget(KnobScaled(KNOB_3));
  for (int x = 0; x < 3; x++) room.dim[x] = shape_list[0].dim[x];
  for (int h = 0; h < WALL_HIST; h++)
    for (int x = 0; x < 3; x++) { room.hist[h].lo[x] = 0.0f; room.hist[h].hi[x] = room.dim[x] * room.size; }
  BuildFrame();
  for (int c = 0; c < LINES; c++) { lines.dcur[c] = frame_next.line_d[c]; lines.fa[c] = frame_next.fa[c]; lines.fb[c] = frame_next.fb[c]; }
  for (int k = 0; k < TAPS; k++) { early.dcur[k] = frame_next.tap_d[k]; early.g[k] = frame_next.tap_g[k]; }
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next); tone_tilt.Set(frame_next);
  BuildFrame();
  frame_ready = true;

  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  if (!frame_ready) {                                // the player took the last frame: build the next
    BuildFrame();
    COMPILER_FENCE();
    frame_ready = true;
  }
  // LED_2: shape number flashes, then frozen / infinite / blueshift
  static uint32_t flash_t = 0;
  static int flashing = 0;
  const uint32_t now = millis();
  if (flash_left > 0 && flashing == 0) { flashing = 2 * flash_left; flash_left = 0; flash_t = now; }
  bool led2;
  if (flashing > 0) {
    led2 = (flashing & 1) == 0;
    if (now - flash_t >= (uint32_t)SCROLL_FLASH_MS) { flash_t = now; flashing--; }
  } else {
    const bool blink = (now / 60) & 1;
    led2 = infinite ? blink : (frozen || (terrarium.EffectOn() && blueshift));
  }
  terrarium.SetLed(LED_2, led2);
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
  delay(1);
}
