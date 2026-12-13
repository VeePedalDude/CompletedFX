// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// Rank48 - a reverb whose two rooms multiply each other through the new 48-multiplication algorithms
//          for 4x4 matrices
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// CONTROLS
//   KNOB_1 (A1) Mix      CCW dry only - noon = both full - CW wet only
//   KNOB_2 (A2) Decay    tail length, DECAY_MIN_S .. DECAY_MAX_S
//   KNOB_3 (A3) Size     scales every line of both rooms
//   KNOB_4 (A4) Tone     CCW darker, CW brighter
//   KNOB_5 (A5) Product  0 = two clean rooms. Turning up, each room's feedback is multiplied by the other room
//   KNOB_6 (A6) Ghost    0 = every product is exact. Turning up, the algorithm's own inner products (48 for most
//                        schemes) drift apart in time, so you hear the algorithm itself (needs some Product)
//   SWITCH_1 (D10)       Spin: both rooms' mixing turns slowly (faster while you play). OFF = it settles back
//   SWITCH_2 (D9)        Orbit: the algorithm walks its symmetry orbit. Same exact answer, different inner
//                        products, so the Ghost moves (heard only with Ghost up)
//   SWITCH_3 (D8)        Scheme SCROLL switch: every flip steps to the next algorithm:
//                          1 Patel 48 -> 2 sparse 48 -> 3 accurate 48 -> 4 canonical 48 -> 5 rational 48
//                          -> 6 Winograd squared 49 -> 7 schoolbook 64 -> back to 1. LED_2 flashes the number.
//                        With Ghost at 0 the switch changes nothing: every scheme gives the same answer.
//   SWITCH_4 (D7)        Carrier: OFF = Drift (the rooms multiply by how they agree, slowly);
//                        ON = Ring (they multiply sample by sample: ring-mod reverb)
//   FOOTSWITCH_1 (D25)   tap = bypass (10 ms crossfade)       LED_1 (D22) lit when the effect is on
//   FOOTSWITCH_2 (D26)   tap = Freeze on/off. While frozen your guitar gets the compressor, colour and a simple
//                        echo, so it keeps the character over the frozen pad
//   BOTH held            Infinite delay: the echo holds what it has forever while you play over it.
//                        Let go of either one to release it. Taps act when you let go.
//   LED_2 (D23)          flashes the scheme number after a scroll; solid when frozen, fast blink while infinite;
//                        otherwise lit while the Ghost's error is loud
//
// SIGNAL FLOW
//   in[0] -> [0 Input conditioning + soft gate] = dry
//   dry -> [P1 Pre compressor] -> [P2 Pre colour] -> [H1 Halfband down to 24 kHz]
//       -> [1 Two rooms: 32 lines read as two 4x4 matrices X, Y]
//       -> [2 Product: X times carrier(Y), with Ghost] -> [3 Mixing: Q X R^T and R Y Q^T]
//       -> [4 Blend + energy keeper] -> back into the lines
//   rooms -> [H2 Halfband up to 48 kHz] -> [5 Tone + wet low cut] -> [Q1 Post colour]
//       -> [Q2 Post dynamics: glue + duck] = wet
//   dry (frozen: compressed + coloured + [E Echo]) and wet -> [6 Mix] -> [7 Output conditioning]
//       -> [8 Limiter] -> bypass -> out[0]
//
// THE MATH (all computed, nothing faked)
//   The rooms. 32 delay lines, read every sample as two 4x4 matrices X and Y. A line's length depends on its
//   row and its column (row steps and column steps are different powers), so the matrix is a grid of times.
//   Mixing. X is fed back as  Q X R^T : Q mixes the rows, R mixes the columns. Q and R are 4D rotations, each
//   built from a pair of unit quaternions (v -> p v q*). Every 4D rotation is such a pair, and a rotation
//   keeps energy exactly, so the room is lossless before damping. At rest p is (1+i+j+k)/2, which makes Q a
//   4x4 Hadamard matrix: the room starts maximally diffuse. Y gets R Y Q^T (the rotations swap jobs).
//   The algorithms. The cross product below runs on a fast 4x4 algorithm instead of the schoolbook 64
//   multiplications. Five use 48: rational versions and refinements of the one AlphaEvolve found in 2025,
//   the first to beat Strassen's 49 for 4x4 in 56 years ("Patel 48" is Ruchit Patel's, with the fewest
//   additions). One uses 49 (Strassen-Winograd applied to itself). All come from the PLinOpt library
//   (Dumas, Pernet, Sedoglavic: github.com/jgdumas/plinopt, CeCILL-B licence) and were checked against
//   the plain product before they went in. Each one is three steps: 48 sums of A's entries, 48 sums of
//   B's entries, multiply them pairwise, then 16 sums of those 48 products give A times B exactly.
//   Product (KNOB_5). The cross term is C = X Yc, where Yc is the carrier: Y's lines smoothed (Ring), or
//   the slow running agreement of each X line with its Y line (Drift). For any matrices,
//   |X Yc| <= |X| |Yc| (Frobenius norms), so C / |Yc| is never bigger than X: the room is fed
//   (1 - Product) Q X R^T + Product C / |Yc|, which can never gain energy. The energy keeper then lifts
//   it back to the energy X had, averaged over KEEPER_MS, so Decay keeps meaning the same thing (no single
//   pass may gain more than KEEPER_PEAK_DB). Y is fed the same way with C turned on its side and scaled
//   to Y. In Ring the tail is shorter than the Decay knob says (about 70% at full Product): multiplying
//   sample by sample spreads energy where the keeper can't follow it.
//   Ghost (KNOB_6). The inner products of the cross product each go through their own short delay before
//   the final 16 sums. At 0 the delays are 0 and the result is exact. Turned up, the products arrive at
//   different times, the cancellations that make the algorithm exact stop lining up, and what's left is
//   the algorithm's signature. Which product gets which delay comes from the algorithm itself: products
//   are ranked by the size of their coefficients, and the heaviest arrive last. A guard holds the result
//   inside |X| |Yc|, so the Ghost can't break the energy bound.
//   Orbit (SWITCH_2). A B = (A G^T)(G B) for any rotation G: same exact answer, every inner product
//   different. Orbit turns G slowly.
//   Scheme (SWITCH_3). All seven algorithms give the same exact product; they differ only inside.
//   A switch fades the Ghost out, swaps, waits until the new products have filled the delays, and fades
//   back, so changing scheme is seamless (and silent at Ghost 0, which is the proof they're exact).
//
// COLOUR STAGES FOLLOW THE ALGEBRA
//   Angles. Every 4D rotation turns two planes, each by its own angle. For v -> p v q* the angles are
//     a(p) + a(q) and a(p) - a(q), with a(p) = arccos(p's real part)
//   (checked against the rotation's eigenvalues: equal to 1e-15). At rest Q is Hadamard, which turns both
//   planes by exactly 60 degrees; Spin pulls the two angles apart.
//   Shape. The cross product C is a 4x4 matrix; its singular values say how its energy is spread over four
//   directions. The player sums C^T C, loop() finds its eigenvalues (Jacobi rotations), which are the
//   singular values squared. Share k = eigenvalue k / their sum. Rank = (sum)^2 / (sum of squares): 1 when
//   C squeezes everything into one direction, 4 when it spreads evenly.
//   Error = how far the Ghost has pulled the cross product from the exact answer (0..1).
//   Post colour: two resonant peaks, one per angle of Q (0 .. 180 degrees -> POST_PEAK_LO_HZ .. HI_HZ), so
//     at rest they sit together at about 660 Hz and Spin splits them. Each peak's height follows the share
//     of C's biggest (first peak) and second (second peak) direction: an even quarter = POST_PEAK_MIN_DB,
//     half or more = POST_PEAK_MAX_DB. In practice the first peak moves with your playing, the second stays low.
//   Tone: the corner follows C's rank (rank 1 darker, rank 4 brighter); its resonant bump grows with Error.
//   Pre colour: drive rises with Error; the even-harmonic lean follows which way Q is turned.
//
// HOW IT RUNS
//   loop() is the "compiler": it turns the rotations and works out the line lengths, damping, Ghost delays
//   and colour for the next 4 ms frame. The audio callback is the "player": it glides from the last frame
//   to the new one. The rooms run at 24 kHz to halve their cost: a pair of 31-tap halfband filters takes the
//   signal down and back up, so the wet rolls off above about 10 kHz (the dry is untouched).
//   The mixing rotations and the Orbit's change of basis use plain schoolbook products: the answer is
//   identical and on this chip they cost far less. The fast algorithms run the cross product, where their
//   inside is what you hear.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The ALGORITHM LIBRARY (after
//   MEMORY) is generated from PLinOpt's files and checked: don't edit it by hand.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 3,560 instructions per
//   sample (3,700 on the schoolbook scheme), the same whatever the knobs do. CemeteryVerb counted the same
//   way is 3,500 at rest and 3,750 at its busiest, so this sits at the ceiling: listen for strain.
//   On this chip an add costs as much as a multiply, so the 48-multiply algorithms are slower than the
//   schoolbook way here. They're used because they're the subject, not to save time.
//   Memory: room lines and echo in SDRAM (650 KB); Ghost delays in DTCM (128 KB, see MEMORY).
//   Latency: 1 ms (the output limiter looks ahead); the rooms add 0.6 ms more on the wet (halfbands).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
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

// --- P Pre dynamics + colour (feeds the rooms; also the guitar while frozen) ---------------------
const float PRE_COMP_THRESH_DB = -20.0f;  // dBFS. Compressor threshold. Safe -40..-10
const float PRE_COMP_RATIO    = 2.5f;     // Safe 1 (off) .. 8
const float PRE_COMP_ATTACK_MS = 6.0f;    // ms. Lower = more pick snap squashed. Safe 1..30
const float PRE_COMP_RELEASE_MS = 150.0f; // ms. Safe 50..600
const float PRE_COMP_MAKEUP_DB = 4.0f;    // dB. Gets back what the compressor takes. Safe 0..12
const float PRE_DRIVE_MIN_DB  = 2.0f;     // dB. Saturator drive with no Ghost error. Safe 0..12
const float PRE_DRIVE_MAX_DB  = 9.0f;     // dB. Drive at full Ghost error. Safe 0..18
const float PRE_ASYM          = 0.25f;    // even-harmonic lean, follows which way Q is turned. Safe 0..0.5

// --- Q Post colour + dynamics (wet only) ----------------------------------------------------
const float POST_PEAK_LO_HZ   = 350.0f;   // Hz. Where a peak sits for a rotation angle of 0. Safe 150..1000
const float POST_PEAK_HI_HZ   = 2400.0f;  // Hz. Where a peak sits for 180 degrees (at rest both angles are 60). Safe 1000..5000
const float POST_PEAK_MIN_DB  = 1.0f;     // dB. Peak height when C spreads evenly (share 1/4). Safe 0..6
const float POST_PEAK_MAX_DB  = 6.0f;     // dB. Peak height when one direction holds half or more. Safe 0..9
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

// --- 1 The two rooms (32 lines) ----------------------------------------------------------------
const float LINE_MIN_MS       = 23.0f;    // ms. Shortest line at Size noon. Safe 12..40
const float LINE_MAX_MS       = 97.0f;    // ms. Longest line at Size noon. Safe 60..110 (buffer limit)
const float ROW_SHARE         = 0.56f;    // how much of the spread comes from the row (the rest from the column).
                                          // 0.5 = rows and columns equal (more repeated times). Safe 0.52..0.7
const float DECAY_MIN_S       = 0.6f;     // s. Decay (RT60) at KNOB_2 fully CCW. Safe 0.2..2
const float DECAY_MAX_S       = 25.0f;    // s. Decay at KNOB_2 fully CW. Safe 5..60
const float DECAY_HI_RATIO    = 0.55f;    // top-end decay as a fraction of the main decay. Safe 0.2..1
const float SIZE_MIN_X        = 0.5f;     // size multiplier at KNOB_3 fully CCW. Safe 0.3..1
const float SIZE_MAX_X        = 1.5f;     // size multiplier at KNOB_3 fully CW. Safe 1..1.5 (buffer limit)
const float SIZE_GLIDE_MS     = 400.0f;   // ms. Slow on purpose: size moves bend pitch. Safe 100..2000
const float FREEZE_GAIN       = 0.99999f; // loop gain when frozen. Keep < 1.0
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of freeze. Safe 50..500
const float WET_LOWCUT_HZ     = 60.0f;    // Hz. Two-pole low cut into the rooms and on the wet mix (7-string low B
                                          // = 62 Hz stays). Safe 30..150
const float WET_LEVEL_DB      = 0.0f;     // dB. Rooms in the wet mix. Safe -12..+6

// --- 3 Spin (SWITCH_1) --------------------------------------------------------------------------
const float SPIN_DEPTH        = 0.5f;     // radians. How far the rotations turn from Hadamard. Safe 0.1..0.8
                                          // (bigger turns toward un-mixed rooms: more ringing)
const float SPIN_REST_HZ      = 0.015f;   // Hz. How fast it turns when you're not playing. Safe 0.002..0.05
const float SPIN_PLAY_HZ      = 0.12f;    // Hz. How fast it turns while you play hard. Safe 0.03..0.4
const float SPIN_PLAY_DB      = -24.0f;   // dBFS. Playing level that reaches SPIN_PLAY_HZ. Safe -40..-10
const float SPIN_SETTLE_MS    = 3000.0f;  // ms. How fast it turns back to Hadamard with SWITCH_1 off. Safe 300..10000

// --- 2 Product (KNOB_5, SWITCH_4) ----------------------------------------------------------------
const float PRODUCT_CURVE     = 1.5f;     // KNOB_5 taper: higher = finer control at low amounts. Safe 1..3
const float PRODUCT_MAX       = 0.85f;    // share of the feedback the product takes at full KNOB_5. Safe 0.2..1
const float DRIFT_HZ          = 3.0f;     // Hz. Drift carrier: how slowly the rooms' agreement is tracked. Safe 0.5..20
const float RING_HZ           = 2500.0f;  // Hz. Ring carrier: top of the other room's lines. Safe 300..8000
const float CARRIER_NORM_MS   = 50.0f;    // ms. How long the carrier's size is remembered (a carrier fading toward 0
                                          // fades the product instead of flipping it). Safe 10..300
const float PRODUCT_LOWCUT_HZ = 40.0f;    // Hz. Takes the hum a product of two signals makes. Safe 20..150
const float KEEPER_MS         = 30.0f;    // ms. Energy keeper's ears (longer = smoother, less pumping). Safe 5..200
const float KEEPER_MAX_X      = 4.0f;     // most the keeper will lift the blend. Safe 1..8
const float KEEPER_PEAK_DB    = 3.0f;     // dB. Most one pass through the rooms may gain at any instant. Safe 0..3

// --- Ghost + Orbit + Scheme (KNOB_6, SWITCH_2, SWITCH_3) ------------------------------------------
const float GHOST_MAX_MS      = 20.0f;    // ms. Delay of the last inner product at full KNOB_6. Safe 1..21 (buffer limit)
const float GHOST_CURVE       = 1.5f;     // KNOB_6 taper. Safe 1..3
const float GHOST_GLIDE_MS    = 800.0f;   // ms. How fast the inner delays follow the knob. Safe 50..1000
const float ORBIT_HZ          = 0.03f;    // Hz. Orbit speed (SWITCH_2). Safe 0.005..0.3
const float SCHEME_FADE_MS    = 40.0f;    // ms. Ghost fade out / back in around a scheme change. Safe 10..200
const int   SCROLL_HOLD_MS    = 20;       // ms SWITCH_3 must sit in its new position before the scheme steps. Safe 5..50
const int   SCROLL_FLASH_MS   = 90;       // ms per LED_2 flash after a scroll. Safe 40..250
const float ERROR_LED         = 0.25f;    // Ghost error that lights LED_2 (0..1). Safe 0.05..0.8

// --- 5 Tone (KNOB_4) ----------------------------------------------------------------------------
const float TONE_SHELF_HZ     = 2500.0f;  // Hz. Centre of where the tone knob tilts. Safe 1000..6000
const float TONE_RANGE_DB     = 9.0f;     // dB cut/boost of the top band at the knob ends. Safe 3..12
const float TONE_SWING_OCT    = 0.5f;     // octaves the corner swings between C's rank 1 and rank 4. Safe 0..1.5
const float SHAPE_GLIDE_MS    = 300.0f;   // ms. How fast the colour follows C's shape. Safe 50..2000
const float TONE_PEAK_MIN_DB  = 1.0f;     // dB. Resonant bump with no Ghost error. Safe 0..6
const float TONE_PEAK_MAX_DB  = 3.5f;     // dB. Bump at full Ghost error. Safe 0..9
const float TONE_Q            = 0.9f;     // corner sharpness (higher = more vocal). Safe 0.6..3

// --- 7 Output conditioning ------------------------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 10000..20000

// --- 8 Output limiter -------------------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- Feel / knobs -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Tone / Product follow speed. Safe 5..100
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const int   FRAME_BLOCKS      = 4;        // audio blocks per frame (4 = 4 ms). Safe 2..8
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int SW_SPIN     = SWITCH_1;   // D10
const int SW_ORBIT    = SWITCH_2;   // D9
const int SW_SCHEME   = SWITCH_3;   // D8
const int SW_RING     = SWITCH_4;   // D7

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int N4        = 4;       // matrix side
const int N16       = 16;      // entries per matrix = lines per room
const int LINES     = 32;      // two rooms
const int MAX_RANK  = 64;      // most inner products of any scheme (schoolbook)
const int LINE_LEN  = 4096;    // per line: 170 ms at the rooms' 24 kHz (SDRAM)
const int LINE_PAD  = 40;      // first 3 = guard copy; the rest keeps the 32 lines off the same cache slots
const int NODE_LEN  = 512;     // per Ghost delay: 21 ms at 24 kHz (64 of them fill the 128 KB DTCM exactly)
const int ECHO_LEN  = 32768;   // freeze echo: 683 ms (SDRAM)
float DSY_SDRAM_BSS line_mem[LINES][LINE_LEN + LINE_PAD];
float DSY_SDRAM_BSS echo_mem[ECHO_LEN];
// The Ghost delays are read all over the place every sample. In ordinary RAM they would keep throwing each
//   other out of the 16 KB cache (that stalled v1 on the pedal). On the Daisy they live in DTCM instead: 128 KB
//   of zero-wait memory next to the core that never goes through the cache, and that nothing else here uses.
#if defined(STM32H7xx)
typedef float NodeRow[NODE_LEN];
NodeRow *const node_mem = (NodeRow *)0x20000000;          // DTCM
#else
float node_mem[MAX_RANK][NODE_LEN];                      // anywhere else (computer test builds)
#endif

// =============================================================================
// ALGORITHM LIBRARY (generated from PLinOpt's straight-line programs and checked against A*B; don't edit)
//   L_x(A, l): the 48 sums of A's entries     R_x(B, r): the 48 sums of B's entries
//   P_x(m, C): C = A*B from the products m[k] = l[k] * r[k]      matrices are row by row: A[4*row + col]
//   GHOST_x: each product's place in the arrival order (0 = on time, heaviest coefficients arrive last)
// =============================================================================
// (types first: the Arduino IDE puts its function prototypes above the first function)
struct Scheme {
  const char *name; int rank;
  void (*L)(const float *, float *); void (*R)(const float *, float *); void (*P)(const float *, float *);
  const uint8_t *ghost;
};
struct Quat { float w, x, y, z; };

void L_48_202(const float *i, float *o) {
  const float x10=i[0]+i[3]; o[0]=i[1]+x10; o[23]=i[6]-i[5]; o[12]=i[14]-i[13]; const float x11=i[1]+i[13];
  o[45]=x11-i[9]; o[36]=x11-i[5]; o[1]=i[6]-i[7]; const float x12=i[4]+i[7]; const float x13=(x10+x12)*0.5f;
  const float x14=x10-x13; o[11]=i[12]+x14; o[21]=x13-i[8]; const float x15=i[15]+o[11]; o[8]=x13-o[23];
  o[20]=i[2]-i[3]; o[27]=i[1]+x13; o[28]=x12-o[23]; const float x16=i[11]-o[21]; o[34]=o[45]-x16; o[44]=x15+o[34];
  const float x18=(i[10]+i[14])*0.5f; const float x19=i[6]-x18; o[39]=i[7]-x19; o[37]=o[36]+x19;
  const float x21=o[34]-o[37]; o[14]=o[8]-x21; o[47]=o[27]+x21; o[38]=x19+o[47]; o[42]=x18+o[14]; o[2]=i[10]-o[42];
  const float x23=o[39]-o[21]; o[43]=x18-i[13]; const float x17=i[10]-x18; const float x20=i[2]-x17; o[33]=i[3]-x20;
  o[16]=o[11]+x23; o[46]=x18+o[16]; o[22]=o[37]-x20; o[31]=o[33]+x23; o[10]=x16-o[31]; o[19]=x13-o[31];
  o[24]=o[43]+x21; o[6]=x20-o[47]; o[32]=x15-o[24]; o[4]=x16+o[24]; const float x22=o[11]-o[33]; o[26]=x19+o[16];
  o[3]=o[21]+x22; o[18]=o[39]+x22; o[5]=x15-o[18]; o[13]=x17-o[3]; o[17]=x14+o[18]; o[29]=x20-o[3]; o[7]=i[11];
  o[9]=i[13]; o[15]=i[15]; o[25]=i[1]; o[30]=i[7]; o[35]=i[8]; o[40]=i[12]; o[41]=i[3];
}

void R_48_202(const float *i, float *o) {
  o[46]=i[6]+i[10]; o[9]=i[7]+i[11]; const float y10=i[11]-i[8]; const float y12=i[0]-i[12];
  const float y13=i[2]-i[14]; o[4]=i[14]-i[6]; o[45]=i[12]-i[4]; o[20]=y10-i[9]; o[2]=i[10]+y10;
  const float y18=(i[5]-i[7])*0.5f; o[26]=o[46]-y13; o[29]=y12-i[8]; o[43]=o[9]+y18; const float y11=i[4]+y18;
  const float y14=(y12+y13)*0.5f; o[18]=i[1]+y14; const float y15=y12-y14; o[34]=y11-i[12];
  const float y22=i[11]-o[43]; o[11]=i[3]-y15; o[3]=o[29]-y15; o[24]=o[4]+y22; o[16]=y15-o[26];
  const float y20=i[13]-o[18]; const float y16=y22-i[6]; o[33]=o[20]-y20; const float y17=o[11]-i[15];
  const float y19=o[11]+o[24]; o[14]=o[2]-y16; o[21]=o[34]+y19; o[8]=o[18]+y19; o[41]=y17-o[33];
  const float y21=o[43]-o[33]; o[42]=y11-o[14]; o[37]=o[3]+y21; o[39]=o[14]+y21; o[47]=o[16]-y21; o[7]=o[21]-y17;
  o[23]=o[8]+y22; o[28]=o[8]-y16; o[35]=y15-o[21]; o[1]=o[39]-y20; o[6]=y16-o[47]; o[31]=o[23]+o[4]-o[21];
  o[30]=o[39]-y17; o[36]=o[37]+y18; o[38]=y11-o[47]; o[27]=o[31]-y19; o[22]=i[5]-o[36]; o[10]=o[31]+y20;
  o[19]=y14+o[31]; o[0]=y11+o[27]; o[25]=o[27]-y18; o[5]=i[13]; o[12]=i[11]; o[13]=i[8]; o[15]=i[15]; o[17]=i[1];
  o[32]=i[14]; o[40]=i[3]; o[44]=i[12];
}

void P_48_202(const float *i, float *o) {
  const float z18=i[9]+i[43]; const float z19=i[18]-z18-i[17]; const float z20=i[27]-i[25]; const float z21=i[3]+z20;
  const float z22=z21-i[13]; const float z23=i[21]-i[35]; const float z24=z23-z18; const float z25=i[19]+i[31];
  const float z26=i[11]-i[40]; const float z27=z25+z26; const float z28=z24-z27; const float z29=z19-z22-z28;
  const float z30=i[0]-i[25]+z29; const float z31=i[29]+z21; o[0]=z30-z31; const float z32=i[37]-z25;
  const float z33=i[22]+z32; const float z34=i[23]-z28; const float z35=i[8]+z34; const float z36=i[9]+i[12];
  const float z37=z35-z36-i[33]; const float z38=i[20]+z29-z37; o[1]=z33-z38; const float z39=z27-z35;
  const float z40=i[16]+z39; const float z41=i[46]+z40; const float z42=z41-z19; const float z43=i[28]+z34+z42;
  const float z44=z29+z42+i[14]-z26; const float z45=z36+i[2]+z44; const float z46=z43-z45; const float z47=i[47]-z23;
  const float z48=z31-z33; o[2]=i[6]-z46-z47+z48; o[3]=z37-z48-i[41]; const float z49=i[42]+z44;
  const float z50=z49-z30; const float z51=i[36]-z32; const float z52=i[26]+z40; const float z10=z51-z52;
  o[4]=z47+i[38]+z50+z10; const float z11=z20+z24; const float z12=i[39]+z11; const float z13=i[1]-z42+z12;
  o[5]=z13-z51; o[6]=z43+z52; o[7]=z10+i[30]+z28-z12; const float z14=i[34]-z39; const float z15=i[45]+z14;
  o[8]=z49+z15; const float z16=i[24]-z11; const float z17=i[4]-z16; o[9]=z13+i[10]-i[19]-z15-z38-z17; o[10]=z45+z17;
  o[11]=z15+i[7]-i[35]-z36-z17; o[12]=z50+i[44]+z22+z14; o[13]=z13+z38+i[5]+i[17]; o[14]=z46+z16+i[32]+z41;
  o[15]=z36+i[15]+i[40];
}

const uint8_t GHOST_48_202[48] = {12,14,15,39,16,1,31,2,43,8,17,28,9,21,35,0,44,22,41,47,10,42,23,32,36,24,18,40,19,13,6,46,7,29,30,25,20,37,33,38,3,4,26,27,5,11,34,45};

void L_48_sparse(const float *i, float *o) {
  o[12]=i[5]+i[6]; o[15]=i[7]-i[4]; o[40]=i[5]-o[15]; const float x17=i[8]*0.5f; o[43]=x17-o[12];
  const float x20=(i[13]-i[1])*0.5f; o[9]=i[4]+o[12]; o[46]=i[15]-i[13]; const float x10=i[0]+x17; o[44]=i[0]+i[2];
  o[2]=i[6]+i[10]; const float x11=i[14]-o[2]; o[6]=i[2]-x11; o[28]=i[6]-x11; o[20]=i[3]+i[11]; o[14]=x17+o[2];
  o[45]=i[1]+o[44]; o[34]=o[45]+x20; o[4]=i[13]+i[14]; o[24]=o[4]-x20; o[13]=i[3]-i[1]; o[29]=i[0]-o[13];
  const float x12=i[15]-i[7]; o[5]=i[3]+x12; o[10]=o[20]-x12; o[3]=x17+o[13]; o[26]=i[12]-o[46];
  const float x13=i[5]+i[9]-x20; o[31]=x20+o[10]; const float x14=o[3]-o[31]; o[19]=x13-o[31]; o[47]=x10+o[6];
  o[33]=o[20]-x17; o[41]=o[33]-x10; o[18]=o[33]+x14; const float x15=i[4]+x17; o[16]=x15-o[46];
  const float x16=i[12]-x15; o[38]=o[47]-x16; o[42]=x15+o[14]; o[21]=x14+o[16]; o[7]=o[21]-x20; o[35]=x13+o[21];
  const float x18=o[24]+o[43]; o[37]=o[34]+x18; o[27]=o[47]+x18; o[22]=o[37]-x10; o[25]=x13+o[27]; o[8]=x18-o[14];
  o[23]=x13-o[8]; o[36]=x16+o[37]; const float x19=o[8]+o[28]; o[11]=o[40]+x19; o[0]=o[27]-x19; o[39]=x14+o[11];
  o[17]=o[18]-x19; o[30]=o[39]-x16; o[1]=x15-o[39]; o[32]=i[14];
}

void R_48_sparse(const float *i, float *o) {
  o[9]=i[14]+i[2]; o[40]=i[10]-i[6]; o[15]=i[14]-o[40]; const float y17=i[11]*0.5f; o[43]=y17+o[9];
  const float y20=(i[12]+i[13])*0.5f; o[12]=o[9]-i[10]; o[4]=i[5]+i[13]; const float y10=i[8]+y17; o[29]=i[8]-i[0];
  o[36]=i[2]+i[3]; const float y11=i[1]+o[36]; o[38]=i[0]+y11; o[30]=y11+i[2]; o[25]=i[4]+i[7]; o[37]=o[36]-y17;
  o[13]=i[12]-o[29]; o[3]=o[13]-y20; o[46]=i[13]+i[1]; o[16]=o[46]-y20; o[45]=i[4]+i[12]; o[44]=i[8]-o[45];
  const float y12=i[6]+i[5]; o[35]=y12-i[4]; o[19]=o[25]+y12; o[34]=y17+o[45]; o[32]=i[9]-o[4];
  const float y13=i[14]+i[15]+y20; o[31]=o[19]+y20; const float y14=o[31]-o[34]; o[10]=y13+o[31]; o[47]=o[38]-y10;
  o[27]=o[25]-y17; o[0]=y10-o[27]; o[21]=y14-o[27]; const float y15=i[10]+y17; o[24]=y15+o[4];
  const float y16=i[9]+y15; o[6]=y16-o[47]; o[22]=y15-o[37]; o[18]=o[24]-y14; o[17]=y20-o[18]; o[5]=y13-o[18];
  const float y18=o[16]+o[43]; o[14]=y18-o[3]; o[33]=y18-o[47]; o[42]=y10-o[14]; o[20]=y13-o[33]; o[39]=y18+o[37];
  o[1]=y13+o[39]; o[2]=o[14]-y16; const float y19=o[39]-o[30]; o[11]=o[15]-y19; o[41]=o[33]-y19; o[8]=o[11]+y14;
  o[7]=o[21]+y19; o[28]=o[8]-y16; o[23]=o[8]+y15; o[26]=i[1];
}

void P_48_sparse(const float *i, float *o) {
  const float z10=i[18]+i[17]; const float z11=i[21]+z10; const float z19=z11-i[7]; const float z27=i[34]-i[45];
  const float z42=i[33]+i[20]-z27; const float z49=z42-z19; const float z52=i[44]+i[45]; const float z53=i[3]-i[13];
  const float z54=i[27]+z53; const float z12=i[25]-z54; const float z13=i[16]+i[46]; const float z14=z10-i[43]-i[9];
  const float z15=z27+z13-z14; const float z16=i[9]-i[12]; const float z17=z53+z14-z15; const float z18=i[24]-i[4];
  const float z20=z17-z18; const float z21=z16+z20; const float z22=z12-z11+i[35]; const float z23=z22+z21-i[23];
  const float z24=i[11]+i[40]; const float z25=i[32]+i[4]; const float z26=z15+i[14]-z24; const float z28=i[2]-z26;
  const float z29=z25+z28-z21; const float z30=i[8]-z13; const float z31=z14+i[47]+z10; const float z32=i[31]+z24;
  const float z33=z49-i[10]+z32; const float z34=i[26]+i[46]; const float z35=i[37]+z24+z15;
  const float z36=i[36]-z35; const float z37=z34+z36; const float z38=z12-z32-i[19]; const float z39=z22+z38;
  const float z40=i[13]-i[29]; const float z41=i[15]-i[40]; const float z43=i[42]+z52+z26; const float z44=i[30]+z37;
  const float z45=i[41]+i[20]; o[6]=z16+z41; const float z46=z29-i[28]; const float z47=i[5]-i[17]-z41-z42;
  const float z48=z33-z47; const float z50=z20+z40+i[22]+z35; const float z51=i[1]+z47; o[0]=z40+z52;
  o[1]=z29+z31+i[6]-z50; o[2]=z49+o[6]-z45+z50; o[3]=z45-z40-z48; o[4]=z43-z54-i[0]; o[5]=z46-z30; o[7]=z51+z17+i[39];
  o[8]=i[0]+i[25]-z52-z39; o[9]=z23-z38-z28-z46; o[10]=z19+z30-o[6]-z23; o[11]=z39+z48; o[12]=z31-i[38]+z43-z37;
  o[13]=z25+z34; o[14]=z19+z18+i[39]+z41-z44; o[15]=z36+z51+z33+z44;
}

const uint8_t GHOST_48_sparse[48] = {6,21,27,35,2,28,7,44,25,10,39,29,11,30,42,12,18,45,46,40,13,47,14,22,19,15,0,36,23,3,24,41,1,37,38,31,32,43,8,26,16,9,17,34,4,33,5,20};

void L_48_accurate(const float *i, float *o) {
  const float x32=i[15]-i[7]; const float x37=i[15]+i[7]; const float x34=i[3]+i[11]; const float x26=i[3]-i[11];
  const float x31=i[5]-i[13]; const float x30=i[5]+i[13]; const float x29=i[10]-i[2]; const float x28=i[10]+i[2];
  const float x40=i[1]+i[2]; const float x41=i[9]+i[10]; const float x36=i[13]+i[14]; const float x35=i[5]+i[6];
  const float x33=i[12]+i[4]; o[2]=i[12]-i[4]-x31; const float x27=i[8]-i[0]; o[9]=i[8]+i[0]-x28;
  const float x38=x33-x37; const float x39=x26+x27; o[15]=x27-x29; o[11]=x34+x28; o[7]=x34-x28; o[34]=o[11]-x41;
  o[26]=x40-o[34]; o[5]=x30+x33; o[13]=x30-x33; o[23]=x31+x32; o[28]=x31-x32; o[24]=x26+x29; o[25]=x30+x37;
  o[38]=o[23]-x35; const float x22=o[13]-o[23]; o[4]=x27+x29; o[37]=o[4]-x41; const float x17=o[15]-o[5];
  const float x23=o[24]-o[25]; o[44]=x17-x23; o[47]=x17+x23; const float x20=o[7]-o[28]; const float x19=o[2]-o[9];
  const float x42=o[2]+o[28]; const float x43=o[7]-o[9]; const float x25=x42+x43; const float x24=x42-x43;
  const float x18=o[37]+o[34]; o[41]=o[13]-x35; o[8]=x36-o[41]; const float x16=o[38]+o[41]; o[36]=x22+x18;
  o[32]=x22-x18; o[40]=x20+x23; o[43]=x20-x23; const float x21=o[4]-o[11]; o[45]=x21+x16; o[42]=x21-x16;
  o[39]=x17-x19; o[33]=x17+x19; o[46]=x19-x20; o[35]=x19+x20; o[6]=x36+o[38]; o[10]=x24-o[32]; o[14]=x24-o[42];
  o[12]=o[26]+x18; o[1]=o[45]+x25; o[31]=o[36]-x25; const float x15=x39-x38; const float x10=x39+x38; o[21]=x15-o[45];
  o[18]=x15-o[36]; o[20]=x10+o[32]; o[27]=x10-o[42]; const float x14=x35*2.0f; const float x13=x36*2.0f;
  const float x12=x41*2.0f; const float x11=x40*2.0f; o[16]=x14+o[33]; o[17]=x14+o[40]; o[0]=x11+o[40];
  o[19]=x11-o[33]; o[3]=o[39]+x13; o[30]=o[43]-x13; o[29]=o[43]+x12; o[22]=o[39]+x12;
}

void R_48_accurate(const float *i, float *o) {
  o[19]=i[5]-i[7]; o[12]=i[7]-i[4]; o[0]=i[5]+i[7]; o[26]=i[5]+i[6]; o[24]=i[15]-i[12]; o[25]=i[15]+i[12];
  o[2]=i[1]-i[2]; o[9]=i[1]+i[2]; o[14]=i[1]+i[3]; o[3]=i[8]+i[10]; o[30]=i[8]-i[10]; o[6]=i[10]-i[9];
  o[8]=i[8]+i[11]; o[10]=i[0]-i[2]; o[18]=i[12]+i[14]; o[21]=i[15]-i[13];
  const float y12=(i[6]-i[2]-i[10]-i[14])*0.5f; o[34]=o[26]-y12; o[36]=o[18]+y12;
  const float y14=(i[3]+i[11]+i[15]-i[7])*0.5f; o[41]=y14-o[8]; o[42]=o[14]-y14;
  const float y18=(i[0]+i[8]+i[12]-i[4])*0.5f; o[37]=y18-o[12]; o[4]=y14-o[37]; o[32]=o[10]-y18;
  const float y21=o[42]-o[32]; o[15]=y21-o[9]; const float y17=o[32]+o[42]; o[5]=o[2]-y17; o[20]=y12-o[32];
  o[13]=o[41]+y18; o[31]=o[36]-y18; const float y19=(i[5]-i[1]-i[13]-i[9])*0.5f; o[38]=y19-o[6]; o[23]=y12-o[38];
  const float y10=o[41]+o[38]; o[16]=y10+o[3]; o[45]=o[21]-y19; o[1]=o[45]-y14; o[11]=y19-o[34]; o[27]=o[42]+y19;
  const float y11=o[45]-o[36]; const float y15=o[45]+o[36]; const float y16=o[34]-o[37]; const float y20=o[34]+o[37];
  o[22]=y20-o[19]; o[28]=y15-o[25]; o[29]=o[0]-y16; o[7]=o[24]-y11; const float y13=o[41]-o[38]; o[17]=y13+o[30];
  o[43]=(y13+y16)*0.5f; o[40]=y16-o[43]; o[33]=(y10+y20)*0.5f; o[39]=o[33]-y20; o[35]=(y17+y15)*0.5f; o[47]=o[35]-y15;
  o[46]=(y11+y21)*0.5f; o[44]=o[46]-y21;
}

void P_48_accurate(const float *i, float *o) {
  const float z55=i[15]-i[24]; const float z49=i[44]+i[15]+i[24]; const float z54=i[5]-i[25];
  const float z48=i[47]-i[25]-i[5]; const float z53=i[9]+i[7]; const float z51=i[46]+i[9]-i[7];
  const float z50=i[28]+i[2]; const float z52=i[35]+i[28]-i[2]; const float z29=i[33]-i[16];
  const float z47=i[33]+i[19]; const float z38=i[32]+i[10]; const float z46=i[32]+i[20]; const float z28=i[36]+i[18];
  const float z39=i[36]-i[31]; const float z45=i[39]+i[3]; const float z26=i[39]+i[22]; const float z43=i[40]-i[0];
  const float z36=i[40]+i[17]; const float z34=i[42]+i[14]; const float z41=i[42]+i[27]; const float z31=i[43]+i[29];
  const float z40=i[43]+i[30]; const float z33=i[45]-i[1]; const float z30=i[45]+i[21]; const float z19=z29-z36;
  const float z12=z29+z36; const float z42=z54+z53; const float z25=z54-z53; const float z35=z55+z50;
  const float z44=z55-z50; const float z32=z52+z49; const float z37=z52-z49; const float z27=z51+z48;
  const float z63=z51-z48; const float z24=z39+z38; const float z59=z39-z38; const float z13=z47+z43;
  const float z23=z47-z43; const float z14=z31+z26; const float z22=z31-z26; const float z20=z41+z30;
  const float z60=z41-z30; const float z11=z45+z40; const float z10=z45-z40; const float z62=z37+z25;
  const float z61=z37-z25; const float z17=z34+z33; const float z15=z34-z33; const float z57=z35+z27;
  const float z16=z35-z27; const float z56=z46+z28; const float z58=z46-z28; const float z18=z42+z32;
  const float z21=z42-z32; const float z64=z63-z44; const float z65=z63+z44; o[1]=(z23-z20-z62)*0.25f;
  o[3]=(z15-z13-z57)*0.25f; o[5]=(z60-z57-z12)*0.25f; o[7]=(z19-z17-z62)*0.25f; o[8]=(z24-z16+z14)*0.25f;
  o[10]=(z61+z58-z22)*0.25f; o[12]=(z10+z61-z59)*0.25f; o[14]=(z11+z56-z16)*0.25f;
  o[2]=(z18-z58-z23)*0.25f+i[26]+i[34]; o[9]=(z20+z22+z21)*0.25f-i[11]-i[34]; o[15]=(z17-z10-z21)*0.25f+i[8]-i[41];
  o[4]=(z59-z19-z18)*0.25f-i[13]+i[41]; o[11]=(z15+z14-z64)*0.25f+i[4]+i[37]; o[0]=(z24+z65-z13)*0.25f-i[12]-i[37];
  o[6]=(z56-z65-z12)*0.25f+i[23]+i[38]; o[13]=(z11+z60+z64)*0.25f-i[6]-i[38];
}

const uint8_t GHOST_48_accurate[48] = {4,20,21,5,6,32,0,33,1,22,7,8,2,9,10,34,23,24,11,12,25,13,26,14,27,28,3,29,35,30,15,31,36,40,16,44,37,17,18,41,42,19,38,43,45,39,46,47};

void L_48_canonical(const float *i, float *o) {
  const float x24=i[12]-i[4]; const float x18=i[1]+i[13]; const float x16=i[8]+i[11]; const float x11=i[1]+i[6];
  const float x19=i[6]-i[14]; const float x17=i[0]+i[3]; const float x21=i[4]+i[7]; o[20]=i[1]+i[2]-i[3];
  o[29]=i[8]-i[12]-i[0]; o[28]=x21-i[6]; o[22]=x19-i[2]; o[36]=x18-i[5]; o[0]=i[1]+x17; o[4]=i[10]-x19;
  o[45]=x18-i[9]; o[26]=i[8]+x24; o[2]=i[10]-x16; o[42]=x16+i[9]; const float x20=(x21+x17)*0.5f; o[27]=i[1]+x20;
  o[21]=x20-i[8]; o[8]=o[27]-x11; const float x23=o[4]-o[45]; o[43]=(x11+x23)*0.5f; o[37]=o[43]-x23;
  const float x15=o[43]-i[14]; o[14]=x15-o[2]; o[33]=x15-o[20]; const float x14=i[13]+o[43];
  const float x10=o[36]-o[37]; const float x25=x24+x10; o[16]=i[8]+x25; const float x26=x25-o[33]; o[39]=i[7]+x10;
  const float x13=o[33]+o[39]; o[10]=i[11]-x13; o[31]=x13-o[21]; o[1]=x14-o[39]; o[46]=o[16]+x14;
  o[24]=i[14]+o[2]+o[8]; o[34]=o[24]-x23; const float x12=o[27]+o[34]; o[38]=x12-o[36]; o[47]=x12-o[37];
  o[19]=x20-o[31]; o[3]=x25+o[19]; o[17]=x17+x26; o[13]=x15-o[3]; o[18]=x20+x26; o[5]=i[15]+o[33]-o[39];
  const float x22=o[18]+o[5]; o[11]=x22-i[15]; o[44]=x22+o[34]; o[32]=x22-o[24]; o[6]=i[3]-o[33]-o[47]; o[12]=i[14];
  o[15]=i[15]; o[23]=i[6]; o[25]=i[1]; o[30]=i[7]; o[35]=i[8]; o[40]=i[12]; o[41]=i[3]; o[7]=i[11]; o[9]=i[13];
}

void R_48_canonical(const float *i, float *o) {
  const float x24=i[0]-i[3]; const float x18=i[7]+i[6]; const float x16=i[1]-i[13]; const float x11=i[8]-i[6];
  const float x19=i[11]-i[8]; const float x17=i[14]-i[2]; const float x21=i[0]-i[12]; o[4]=i[10]+i[14]-i[6];
  o[2]=i[10]+x19; o[42]=i[4]-x18; o[20]=i[9]-x19; o[1]=i[5]+x18; o[22]=x16-i[9]; o[36]=i[5]-x16;
  const float x20=(x21-x17)*0.5f; o[16]=x20-i[6]; o[18]=x20+i[1]; o[3]=o[16]-x11; const float x23=o[1]-o[20];
  o[43]=(x11+x23)*0.5f; o[14]=x23-o[43]; const float x15=o[43]-i[11]; o[37]=x15-o[22]; o[24]=o[4]-x15;
  const float x14=o[43]-i[7]; const float x10=o[42]+o[14]; const float x25=x24-x10; o[27]=i[1]+x25;
  const float x26=x25-o[24]; o[34]=x10-i[12]; const float x13=o[34]-o[24]; o[10]=i[13]-x13; o[31]=o[18]-x13;
  o[45]=x14-o[34]; o[33]=o[22]+i[11]+o[3]; o[39]=x23-o[33]; const float x12=o[39]-o[16]; o[47]=o[14]-x12;
  o[19]=x20+o[31]; o[8]=o[19]-x25; o[21]=x20-x26; o[7]=i[15]+o[24]+o[34]; const float x22=o[21]-o[7];
  o[6]=o[24]-o[47]-i[14]; o[0]=i[1]+x24; o[26]=i[6]+x17; o[11]=i[15]+x22; o[23]=o[8]-x15; o[35]=x17+x26;
  o[25]=o[27]-x14; o[28]=i[3]+i[2]+i[1]; o[29]=x21-i[8]; o[30]=o[39]-x22; o[41]=x22-o[33]; o[38]=o[42]+x12; o[9]=i[7];
  o[15]=i[15]; o[17]=i[1]; o[46]=i[6]; o[44]=i[12]; o[32]=i[14]; o[5]=i[13]; o[12]=i[11]; o[13]=i[8]; o[40]=i[3];
}

void P_48_canonical(const float *i, float *o) {
  const float z34=i[31]+i[19]; const float z42=i[8]+i[23]; const float z30=i[16]-z42; const float z35=i[34]+z42;
  const float z40=i[46]+z30; const float z28=i[12]+i[9]; const float z39=i[43]+i[9]; const float z10=i[18]-i[17]-z39;
  const float z41=z39-i[47]; const float z45=z10-z40; const float z33=i[25]-i[27]; const float z22=i[37]-z34-z33;
  const float z23=z39-i[21]+i[35]; const float z37=i[4]-z23; const float z24=i[26]+z30-z23; const float z44=z33+z23;
  const float z25=i[40]-i[11]-z34; const float z29=i[13]-i[3]; const float z43=z10+z29; const float z26=z42-z28-i[33];
  o[15]=i[15]+i[40]+z28; const float z27=i[14]+z34-z45+z43; const float z11=i[0]-i[27]+z43-z25;
  const float z12=i[28]+i[23]-z45-z25; const float z38=i[42]+z27; const float z36=i[36]-z22;
  const float z31=i[22]+z22; const float z13=z44-i[3]-i[29]; const float z32=i[24]-z37; const float z14=z32-z28;
  o[10]=i[2]+z27-z14; const float z15=i[20]-z43+z26; const float z16=i[45]+z44+z35; const float z17=i[1]+z45+i[39];
  o[6]=z24+z12; const float z18=o[10]-z12; const float z19=z13+z31; const float z20=z36-z24; o[0]=z13+z11;
  const float z21=z38-z11; o[11]=i[7]-i[35]+z14+z16; o[8]=z38+z16; o[1]=z31+z15; o[13]=i[5]+i[17]-z15+z17;
  o[9]=i[10]-i[19]+z32-z16+z15+z17; o[5]=z17-z36; o[12]=i[44]-z29+z35+z21; o[7]=i[30]+z25-i[39]+z20;
  o[14]=i[32]+z40+z37-z18; o[3]=z33-i[41]-z25+z26+z19; o[4]=i[38]+z21+z20-z41; o[2]=i[6]+z32+z18-z19+z41;
}

const uint8_t GHOST_48_canonical[48] = {10,11,12,40,13,1,24,2,41,3,25,23,4,26,33,0,42,27,44,47,14,45,15,28,35,29,16,43,17,18,5,46,6,36,37,30,19,34,31,38,7,8,20,22,9,21,32,39};

void L_48_rational(const float *i, float *o) {
  const float x61=i[2]+i[7]; const float x60=i[3]+i[6]; const float x59=i[1]-i[4]; const float x58=i[8]-i[13];
  const float x57=i[10]+i[15]; const float x56=i[11]+i[14]; const float x55=i[5]-i[0]; const float x54=i[9]-i[12];
  const float x53=i[2]-i[6]; const float x52=i[9]-i[13]; const float x51=i[10]+i[14]; const float x50=i[8]-i[12];
  const float x49=i[11]+i[15]; const float x48=i[1]+i[5]; const float x47=i[0]+i[4]; const float x46=i[3]-i[7];
  const float x45=x54-x58; const float x44=x61+x60; const float x43=x57-x56; const float x42=x55-x59;
  const float x41=x57+x56; const float x40=x59+x55; const float x39=x61-x60; const float x38=x58+x54;
  const float x37=x48+x47; const float x36=x52-x50; const float x35=x51-x49; const float x34=x53+x46; o[8]=x45-x34;
  const float x33=i[10]-i[14]; const float x32=i[8]+i[12]; const float x31=i[2]+i[6]; o[34]=x43+x37; o[27]=x44-x36;
  const float x30=i[9]+i[13]; const float x29=i[1]-i[5]; const float x28=i[3]+i[7]; o[24]=x35-x42;
  const float x27=i[11]-i[15]; const float x26=i[0]-i[4]; const float x25=x60+x59; const float x24=x43-x42;
  const float x23=x40+x45; const float x22=x39+x32+x30; o[36]=(x52+x48)*0.5f; o[38]=o[36]-x52;
  const float x21=x41+x44; o[12]=(x53+x51)*0.5f; o[2]=o[12]-x53; const float x20=x41-x44; o[22]=(x49+x46)*0.5f;
  o[6]=o[22]-x46; const float x19=x43+x42; const float x18=x38-x39; const float x17=x61-x55;
  const float x16=x28-x38-x31; const float x15=x39+x38; const float x14=x40-x45; const float x13=x26+x41-x29;
  o[9]=(x50+x47)*0.5f; o[42]=o[9]-x50; const float x12=x33+x27-x40; const float x11=x58+x57; const float x10=x56+x54;
  o[0]=o[27]-x12; o[1]=x50-x26; o[3]=x35-x44; o[4]=o[24]+x22; o[5]=x24-x15; o[7]=x24+x15; o[10]=x19+x18;
  o[11]=x25+x10; o[13]=x31-x51; o[14]=o[42]-o[2]; o[15]=x18-x19; o[16]=x37+x45; o[17]=x14-x20; o[18]=x25-x10;
  o[19]=x20+x14; o[20]=x53-x33; o[21]=x17+x11; o[23]=x13-o[8]; o[25]=o[27]+x12; o[26]=x48+x30; o[28]=x13+o[8];
  o[29]=x49+x28; o[30]=x52+x29; o[31]=x17-x11; o[32]=o[24]-x22; o[33]=x43-x34; o[35]=x21-x23; o[37]=o[36]+o[22];
  o[39]=x42-x36; o[40]=x23+x21; o[41]=x46+x27; o[43]=o[12]+o[9]; o[44]=o[34]+x16; o[45]=o[34]-x16; o[46]=x32-x47;
  o[47]=o[6]-o[38];
}

void R_48_rational(const float *i, float *o) {
  const float y21=i[4]-i[6]; const float y24=i[9]+i[10]; const float y25=i[13]+i[15]; const float y19=i[0]-i[3];
  o[38]=i[12]-i[4]; const float y22=i[12]-i[14]; o[0]=i[12]+i[8]; o[44]=i[12]-i[8]; o[42]=i[0]+i[8];
  const float y20=i[8]-i[11]; o[6]=i[5]-i[13]; o[47]=i[12]+i[5]; const float y26=i[5]+i[7]; o[32]=i[5]+i[1];
  o[28]=i[5]-i[1]; o[2]=i[9]+i[1]; o[14]=i[1]-i[8]; const float y23=i[1]+i[2]; const float y27=i[2]-y19;
  o[15]=y19-y20; o[7]=y19+y20; const float y18=i[7]-y21; o[17]=y21+y22; o[19]=y22-y21; o[16]=y21-y23;
  const float y30=i[4]+i[5]; o[26]=y30-o[16]; o[40]=y23-y24; o[3]=y22+y24; const float y28=i[11]+y24;
  const float y31=i[13]+i[14]; o[29]=y31-y24; o[35]=y23+y24; const float y29=y31+i[15]; o[33]=y25-y20; o[39]=y19+y26;
  o[30]=o[39]-y30; o[5]=y25+y26; const float y11=i[1]+i[0]; o[1]=y11-o[39]; o[46]=y11+o[16]; o[10]=y26-y25;
  o[43]=y28-y27; const float y17=o[39]-o[33]; const float y16=o[43]-i[8]; o[12]=y16-i[9]; const float y14=o[17]-o[40];
  const float y13=o[15]+o[5]; const float y12=o[3]-o[16]; o[11]=y14-y13; o[18]=y14+y13; o[45]=y28-y29; o[25]=y28+y29;
  o[31]=y17-y12; o[21]=y17+y12; o[37]=y29+y18; const float y15=o[37]-i[12]; o[22]=y15-i[13]; o[36]=y30+o[37];
  o[9]=y11-o[43]; o[41]=o[0]-i[15]-i[11]; o[23]=y18-y27; o[4]=y18+y27; o[8]=y16+y15-o[28]; const float y10=i[9]+i[8];
  o[20]=y10+o[33]; o[13]=y10-o[3]; const float y32=o[43]-o[37]; const float y33=o[32]+o[44]; o[24]=y32+y33;
  o[34]=y33-y32; o[27]=(o[36]+o[38])*2.0f-o[34];
}

void P_48_rational(const float *i, float *o) {
  const float z33=(i[0]+i[44])*0.25f; const float z34=i[24]+i[4]-i[32]; const float z32=(i[32]-i[28])*0.25f;
  const float z40=i[47]+z33+z32; const float z31=(i[14]-z40)*0.5f; const float z11=i[13]-i[46];
  const float z44=i[3]-i[13]-i[29]; const float z20=i[29]+i[26]; const float z51=i[16]+i[46]+i[26];
  const float z30=(i[25]+i[45])*0.25f; const float z29=(i[33]-i[41]-z44+i[20])*0.25f; const float z16=z31+z29;
  const float z28=(i[39]+i[30]+i[1]+z51)*0.25f; const float z35=z40+z31+z28; const float z36=i[8]+i[28]+i[23];
  const float z37=i[27]-i[0]-i[25]-z36; const float z14=i[31]-z37; const float z15=i[42]+z35;
  const float z58=z34+i[45]+i[34]-i[44]; const float z59=z20+(i[11]+i[21]-z58)*0.5f; const float z60=i[30]-i[41];
  const float z21=z60-z59; const float z46=z15+(i[7]-z59-z60)*0.25f; const float z27=(z58-z37)*0.5f;
  const float z17=z34-z27; const float z38=z27-z21-i[11]-z36; const float z12=i[2]+z16; const float z39=i[6]+z32+z16;
  const float z26=(z38-i[40])*0.25f; const float z41=i[20]-i[1]+(i[18]+z14)*0.5f; const float z10=z11+z41;
  const float z25=(z41-z11-i[17])*0.25f; const float z42=i[38]-z33+z35;
  const float z43=z20*0.5f+(i[35]-z38)*0.25f-z12; const float z45=(i[10]+z14-z10+z17)*0.25f+z39;
  const float z47=(i[19]-z10)*0.25f-z42; const float z24=(i[4]-i[23])*0.25f; const float z48=i[43]-z30+z24+i[37];
  const float z49=z29+i[37]+(z44-z48)*0.5f; const float z50=(z51+z48)*0.5f-z28;
  const float z23=(i[5]-i[18]+i[17]+z17)*0.25f; const float z13=i[22]-z49; const float z52=i[36]+z23-z50;
  const float z53=i[9]+z30-z26+z50; const float z19=z25+z13; const float z54=z13-z23; const float z18=z25+z52;
  o[12]=z15-z52; o[4]=z15+z52; o[13]=z12-z54; o[5]=z12+z54; const float z22=(i[15]-z21)*0.25f;
  const float z55=i[12]+z24+z49+z22; const float z56=z26-z55; o[7]=z46-z19; o[15]=z46+z19; o[9]=z56-z39; o[1]=z39+z56;
  o[10]=z55-z47; o[2]=z55+z47; o[14]=z43-z18; o[6]=z43+z18; const float z57=z22+z53; o[8]=z42+z57; o[0]=z57-z42;
  o[3]=z53-z45; o[11]=z53+z45;
}

const uint8_t GHOST_48_rational[48] = {16,4,0,30,17,31,1,5,42,18,6,43,19,7,28,32,33,34,44,8,9,38,20,21,45,22,10,46,23,11,12,39,24,35,47,13,25,40,2,36,37,14,3,41,26,27,15,29};

void L_49_156(const float *i, float *o) {
  o[35]=i[8]-i[9]; o[3]=i[1]-i[3]; o[7]=i[0]-i[1]+o[35]; o[9]=i[5]+i[13]; o[12]=i[4]+i[12]; o[15]=i[10]+i[14];
  o[22]=i[2]+i[6]; o[27]=o[22]-i[3]; o[13]=o[12]+o[7]; o[48]=o[13]-o[27]; o[44]=o[9]-i[7]; o[41]=o[35]+i[12];
  o[45]=o[3]+i[9]; o[20]=i[11]-o[15]; o[21]=o[27]-i[6]; o[46]=o[48]-o[44]; o[47]=o[12]-i[6]; o[42]=o[21]-o[7];
  o[6]=o[41]-o[48]; o[18]=i[15]+o[20]; o[39]=o[41]-i[13]; o[10]=o[45]+i[3]; o[8]=o[10]+o[13]; o[14]=o[20]+i[14];
  o[43]=o[22]-o[8]; o[2]=o[44]-i[13]; o[29]=o[15]+o[43]; o[4]=o[39]-o[46]; o[34]=o[48]+o[20]; o[31]=i[11]-o[45];
  o[1]=o[3]-o[6]; o[5]=o[47]-i[12]; o[11]=o[9]-o[13]; o[33]=i[14]-o[47]; o[28]=o[42]-o[14]; o[30]=i[15]-o[44];
  o[0]=o[42]+o[35]; o[25]=i[7]-o[27]; o[36]=i[9]+o[41]; o[32]=o[46]+o[18]; o[16]=i[15]; o[17]=i[11]; o[19]=i[14];
  o[23]=i[7]; o[24]=i[3]; o[26]=i[6]; o[37]=i[13]; o[38]=i[9]; o[40]=i[12];
}

void R_49_156(const float *i, float *o) {
  o[29]=i[12]+i[8]; o[8]=i[0]+i[4]+o[29]; o[9]=i[5]+i[13]; o[11]=i[4]+i[12]; o[12]=i[1]+i[9]; o[15]=i[10]+i[14];
  o[36]=i[2]+i[6]; o[41]=o[36]-i[3]; o[13]=o[8]-o[12]; o[48]=o[13]-o[41]; o[20]=o[15]-i[11]; o[44]=o[9]-i[7];
  o[2]=o[44]-i[13]; o[46]=o[11]-i[6]; o[34]=o[29]-i[9]; o[6]=o[48]-o[34]; o[47]=o[12]-i[3]; o[45]=o[48]-o[44];
  o[42]=o[48]-o[46]; o[43]=o[8]-o[36]; o[17]=i[15]-o[20]; o[31]=i[13]-o[34]; o[14]=o[20]-i[14]; o[28]=o[34]-i[12];
  o[7]=o[13]-o[11]; o[0]=o[28]-o[42]; o[27]=o[48]-o[20]; o[26]=i[11]-o[47]; o[3]=o[2]-o[6]; o[22]=o[15]-o[43];
  o[24]=o[17]+o[45]; o[4]=o[46]-i[12]; o[35]=o[41]-i[6]; o[21]=o[14]-o[42]; o[10]=o[9]-o[13]; o[38]=i[7]-o[41];
  o[1]=o[43]-o[29]; o[25]=i[14]-o[46]; o[5]=o[47]-i[9]; o[23]=i[15]-o[44]; o[16]=i[15]; o[18]=i[14]; o[19]=i[11];
  o[30]=i[13]; o[32]=i[12]; o[33]=i[9]; o[37]=i[7]; o[39]=i[6]; o[40]=i[3];
}

void P_49_156(const float *i, float *o) {
  const float z10=i[2]+i[5]; const float z23=i[41]+i[40]; const float z12=i[15]+i[36];
  const float z18=i[43]-i[36]+i[8]; const float z17=i[10]+i[45]-i[38]; const float z11=i[12]+i[13];
  const float z13=i[8]+i[29]; const float z16=i[40]+i[37]; const float z28=i[35]-i[42]-i[7];
  const float z27=i[46]+i[39]+i[11]; const float z26=i[48]+i[47]+z23-z11; const float z25=i[20]-i[19]-z23+z12;
  const float z24=i[34]-i[33]-z11+z13; const float z22=z10-i[44]-i[47]-z16; const float z21=z28-i[0];
  const float z14=i[22]+z18; const float z20=i[27]-i[26]+z14+z26; const float z19=i[6]-i[5]-z21+z26;
  o[13]=i[30]+i[33]-z22; const float z15=i[28]+i[7]+z24; o[3]=i[24]+z17+z20; o[2]=i[21]+z20-z28;
  o[11]=i[17]+i[38]+z25; o[15]=i[16]+i[19]+z16; o[10]=z25-i[14]+i[35]; o[5]=i[9]+i[12]+z22; o[4]=i[4]+z27-z19;
  o[0]=i[1]+z18+z19; o[6]=i[25]+z27+z14-o[2]; o[14]=i[18]-i[39]+z12-o[10]; o[7]=i[23]+i[26]-z10+o[5];
  o[12]=i[32]+i[11]+z13-z15-o[4]; o[1]=o[0]+i[3]+z17+z21; o[8]=z15-o[0]; o[9]=i[31]+i[10]+z24-o[1];
}

const uint8_t GHOST_49_156[49] = {34,35,7,22,23,24,44,36,37,8,25,26,27,45,9,10,0,1,2,3,20,28,29,4,11,12,13,38,30,31,5,14,15,16,39,32,33,6,17,18,19,40,46,47,21,41,42,43,48};

void L_school(const float *i, float *o) {   // product (row, col, k) = A[row][k] * B[k][col]
  for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) for (int k = 0; k < 4; k++) o[r * 16 + c * 4 + k] = i[r * 4 + k];
}
void R_school(const float *i, float *o) {
  for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) for (int k = 0; k < 4; k++) o[r * 16 + c * 4 + k] = i[k * 4 + c];
}
void P_school(const float *i, float *o) {
  for (int e = 0; e < 16; e++) o[e] = i[e * 4] + i[e * 4 + 1] + i[e * 4 + 2] + i[e * 4 + 3];
}
const uint8_t GHOST_school[64] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63};

const int SCHEMES = 7;
const Scheme scheme_list[SCHEMES] = {
  {"Patel 48",            48, L_48_202,       R_48_202,       P_48_202,       GHOST_48_202},
  {"sparse 48",           48, L_48_sparse,    R_48_sparse,    P_48_sparse,    GHOST_48_sparse},
  {"accurate 48",         48, L_48_accurate,  R_48_accurate,  P_48_accurate,  GHOST_48_accurate},
  {"canonical 48",        48, L_48_canonical, R_48_canonical, P_48_canonical, GHOST_48_canonical},
  {"rational 48",         48, L_48_rational,  R_48_rational,  P_48_rational,  GHOST_48_rational},
  {"Winograd squared 49", 49, L_49_156,       R_49_156,       P_49_156,       GHOST_49_156},
  {"schoolbook 64",       64, L_school,       R_school,       P_school,       GHOST_school},
};

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;
float tank_rate = 24000.0f;     // the rooms run at half rate
const float TWO_PI_F = 2.0f * PI_F;

float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float OnePoleHz(float hz, float rate) { return 1.0f - expf(-TWO_PI_F * hz / rate); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
// tanh-shaped soft clip (rational, flat at +-1 beyond +-3) and its slope
float Clip(float x) { if (x > 3.0f) return 1.0f; if (x < -3.0f) return -1.0f; const float x2 = x * x; return x * (27.0f + x2) / (27.0f + 9.0f * x2); }
float ClipSlope(float x) { const float h = 1e-3f; return (Clip(x + h) - Clip(x - h)) / (2.0f * h); }
float Norm2(const float *a) { float s = 0.0f; for (int k = 0; k < N16; k++) s += a[k] * a[k]; return s; }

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
// ROTATIONS: a 4D rotation is v -> p v q* for two unit quaternions (w, x, y, z)
// -----------------------------------------------------------------------------
Quat QMul(const Quat &a, const Quat &b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat QExp(float ax, float ay, float az) {          // unit quaternion of the turn (ax, ay, az) (half-angle form)
  const float a = sqrtf(ax * ax + ay * ay + az * az);
  if (a < 1e-9f) return {1.0f, 0.0f, 0.0f, 0.0f};
  const float s = sinf(a) / a;
  return {cosf(a), ax * s, ay * s, az * s};
}
// M[row*4+col] of v -> p v q*
void RotationMatrix(const Quat &p, const Quat &q, float *M) {
  const Quat qc = {q.w, -q.x, -q.y, -q.z};
  for (int c = 0; c < N4; c++) {
    Quat e = {c == 0 ? 1.0f : 0.0f, c == 1 ? 1.0f : 0.0f, c == 2 ? 1.0f : 0.0f, c == 3 ? 1.0f : 0.0f};
    const Quat v = QMul(QMul(p, e), qc);
    M[0 * 4 + c] = v.w; M[1 * 4 + c] = v.x; M[2 * 4 + c] = v.y; M[3 * 4 + c] = v.z;
  }
}
void Transpose(const float *A, float *T) { for (int r = 0; r < N4; r++) for (int c = 0; c < N4; c++) T[c * 4 + r] = A[r * 4 + c]; }

// One frame: everything the player needs for the next FRAME_BLOCKS blocks
struct Frame {
  float line_d[LINES], fa[LINES], fb[LINES];   // line read time (samples) and damping
  float Q[N16], R[N16];                       // the two mixing rotations
  float G[N16];                               // Orbit rotation
  float ghost_d[MAX_RANK];                    // inner product delays (samples)
  float sat_k, sat_kb, sat_off, sat_norm;     // pre colour saturator
  float pk_b0[2], pk_b1[2], pk_b2[2], pk_a1[2], pk_a2[2];   // post colour: two resonances
  float tn_a1, tn_a2, tn_a3, tn_peak;         // tone filter
};
Frame frame_next;
volatile bool frame_ready = false;
#define COMPILER_FENCE() __asm__ volatile("" ::: "memory")

// loop() <-> callback mailboxes
volatile int scheme_now = 0;          // scheme the player is using
volatile float play_env = 0.0f;       // dry level, for Spin speed
volatile float err_num = 0.0f, err_den = 0.0f;   // Ghost error, summed by the player
volatile float gram_mail[10];                    // C^T C (upper triangle), summed by the player
volatile bool err_fresh = false;

// Eigenvalues of a symmetric 4x4 (cyclic Jacobi rotations), largest first
void Eigen4(float A[4][4], float *ev) {
  for (int sweep = 0; sweep < 8; sweep++) {
    float off = 0.0f;
    for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) off += A[i][j] * A[i][j];
    if (off < 1e-30f) break;
    for (int p = 0; p < 4; p++) for (int q = p + 1; q < 4; q++) {
      if (fabsf(A[p][q]) < 1e-30f) continue;
      const float th = 0.5f * (A[q][q] - A[p][p]) / A[p][q];
      const float t = (th >= 0.0f ? 1.0f : -1.0f) / (fabsf(th) + sqrtf(th * th + 1.0f));
      const float c = 1.0f / sqrtf(t * t + 1.0f), s = t * c;
      for (int k = 0; k < 4; k++) {                  // A = J^T A J
        const float akp = A[k][p], akq = A[k][q];
        A[k][p] = c * akp - s * akq; A[k][q] = s * akp + c * akq;
      }
      for (int k = 0; k < 4; k++) {
        const float apk = A[p][k], aqk = A[q][k];
        A[p][k] = c * apk - s * aqk; A[q][k] = s * apk + c * aqk;
      }
    }
  }
  for (int i = 0; i < 4; i++) ev[i] = fmaxf(A[i][i], 0.0f);
  for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) if (ev[j] > ev[i]) { const float t = ev[i]; ev[i] = ev[j]; ev[j] = t; }
}
float PlaneAngle(float w) { return acosf(fclamp(w, -1.0f, 1.0f)); }
float FoldAngle(float a) { a = fabsf(a); return a > PI_F ? TWO_PI_F - a : a; }   // 0 .. pi

// The compiler (loop() side)
int   line_len[LINES];         // line lengths in samples at Size 1
struct Compiler {
  float spin_ph[6] = {0.0f, 1.1f, 2.3f, 0.4f, 3.0f, 5.2f};   // six slow phases: three turn p, three turn q
  float orbit_ph[6] = {0.0f, 0.7f, 1.9f, 2.6f, 4.1f, 5.0f};
  float spin_amt = 0.0f, size = 1.0f, ghost = 0.0f, err = 0.0f, rate = 0.0f;
  float set_decay = -1.0f, set_size = -1.0f;
  float c_size = 0.01f, c_settle = 0.01f, c_ghost = 0.01f, c_err = 0.05f, frame_s = 0.004f;
  void Init(float frame_rate) {
    c_size = CoefFromMs(SIZE_GLIDE_MS, frame_rate); c_settle = CoefFromMs(SPIN_SETTLE_MS, frame_rate);
    c_ghost = CoefFromMs(GHOST_GLIDE_MS, frame_rate); c_err = CoefFromMs(300.0f, frame_rate); frame_s = 1.0f / frame_rate;
    c_shape = CoefFromMs(SHAPE_GLIDE_MS, frame_rate);
  }
  void Compute(Frame &f, float size_t_, float decay_s, float ghost_t, bool spin, bool orbit) {
    fonepole(size, size_t_, c_size);
    // --- Spin: phases advance faster while you play; the turn glides to 0 with SWITCH_1 off
    const float env_db = 20.0f * log10f(play_env + 1e-9f);
    const float drive = fclamp((env_db - (SPIN_PLAY_DB - 30.0f)) / 30.0f, 0.0f, 1.0f);
    fonepole(rate, SPIN_REST_HZ + (SPIN_PLAY_HZ - SPIN_REST_HZ) * drive, 0.05f);
    fonepole(spin_amt, spin ? 1.0f : 0.0f, c_settle);
    const float spin_mult[6] = {1.0f, 1.618034f, 0.723607f, 1.414214f, 0.854102f, 1.272020f};
    for (int k = 0; k < 6; k++) {
      spin_ph[k] += TWO_PI_F * rate * spin_mult[k] * frame_s;
      if (spin_ph[k] > TWO_PI_F) spin_ph[k] -= TWO_PI_F;
    }
    const float d = SPIN_DEPTH * spin_amt;
    const Quat h = {0.5f, 0.5f, 0.5f, 0.5f};       // (1+i+j+k)/2: left-multiplying by it is a Hadamard matrix
    const Quat h2 = {0.5f, -0.5f, 0.5f, -0.5f};
    const Quat one = {1.0f, 0.0f, 0.0f, 0.0f};
    const Quat p1 = QMul(QExp(d * sinf(spin_ph[0]), d * sinf(spin_ph[1]), d * sinf(spin_ph[2])), h);
    const Quat q1 = QMul(QExp(d * sinf(spin_ph[3]), d * sinf(spin_ph[4]), d * sinf(spin_ph[5])), one);
    const Quat p2 = QMul(QExp(d * cosf(spin_ph[1]), d * cosf(spin_ph[2]), d * cosf(spin_ph[0])), h2);
    const Quat q2 = QMul(QExp(d * cosf(spin_ph[4]), d * cosf(spin_ph[5]), d * cosf(spin_ph[3])), one);
    RotationMatrix(p1, q1, f.Q); RotationMatrix(p2, q2, f.R);
    side = 0.5f * (1.0f + sinf(spin_ph[0]) * spin_amt);
    // the two plane angles of Q (v -> p1 v q1*)
    const float ap = PlaneAngle(p1.w), aq = PlaneAngle(q1.w);
    angle[0] = FoldAngle(ap + aq); angle[1] = FoldAngle(ap - aq);
    // --- Orbit: G turns all the way round, forever (it's invisible at Ghost 0)
    if (orbit) for (int k = 0; k < 6; k++) {
      orbit_ph[k] += TWO_PI_F * ORBIT_HZ * spin_mult[k] * frame_s;
      if (orbit_ph[k] > TWO_PI_F) orbit_ph[k] -= TWO_PI_F;
    }
    const float o = PI_F * 0.5f;
    RotationMatrix(QExp(o * sinf(orbit_ph[0]), o * sinf(orbit_ph[1]), o * sinf(orbit_ph[2])),
                   QExp(o * sinf(orbit_ph[3]), o * sinf(orbit_ph[4]), o * sinf(orbit_ph[5])), f.G);
    // --- lines: length and damping
    for (int j = 0; j < LINES; j++) f.line_d[j] = (float)line_len[j] * size - 2.0f;
    if (fabsf(decay_s - set_decay) > 1e-3f * set_decay || fabsf(size - set_size) > 1e-4f) {
      set_decay = decay_s; set_size = size;
      for (int j = 0; j < LINES; j++) {
        const float len = (float)line_len[j] * size;
        const float g_lo = powf(10.0f, -3.0f * len / (tank_rate * decay_s));
        const float g_hi = powf(10.0f, -3.0f * len / (tank_rate * decay_s * DECAY_HI_RATIO));
        f.fa[j] = (g_lo - g_hi) / (g_lo + g_hi);
        f.fb[j] = g_lo * (1.0f - f.fa[j]);
      }
    }
    // --- Ghost: product k of the current scheme arrives GHOST[k]/(rank-1) of the way to the full delay
    fonepole(ghost, ghost_t, c_ghost);
    const Scheme &s = scheme_list[scheme_now];
    const float full = ghost * fminf(GHOST_MAX_MS, 21.0f) * 0.001f * tank_rate;
    for (int k = 0; k < MAX_RANK; k++)
      f.ghost_d[k] = k < s.rank ? full * (float)s.ghost[k] / (float)(s.rank - 1) : 0.0f;
    // --- error from the player (how far the Ghost pulls the product from exact)
    if (err_fresh) {
      const float num = err_num, den = err_den;
      float G[4][4]; int n = 0;
      for (int i = 0; i < 4; i++) for (int j = i; j < 4; j++) { G[i][j] = G[j][i] = gram_mail[n]; n++; }
      err_fresh = false;
      float ev[4]; Eigen4(G, ev);
      const float sum = ev[0] + ev[1] + ev[2] + ev[3];
      if (sum > 1e-20f) {                              // silence: keep the last shape
        float sh[4], sq = 0.0f;
        for (int k = 0; k < 4; k++) { sh[k] = ev[k] / sum; sq += sh[k] * sh[k]; }   // shares add to 1
        fonepole(share[0], sh[0], c_shape); fonepole(share[1], sh[1], c_shape);
        fonepole(rank, 1.0f / fmaxf(sq, 0.25f), c_shape);  // 1 .. 4
      }
      fonepole(err, fclamp(sqrtf(num / (den + 1e-20f)), 0.0f, 1.0f), c_err);
    }
    // --- colour from the algebra
    {
      f.sat_k = DbToGain(PRE_DRIVE_MIN_DB + (PRE_DRIVE_MAX_DB - PRE_DRIVE_MIN_DB) * err);
      f.sat_kb = f.sat_k * PRE_ASYM * (2.0f * side - 1.0f);
      f.sat_off = Clip(f.sat_kb);
      f.sat_norm = 1.0f / (f.sat_k * ClipSlope(f.sat_kb));
      for (int k = 0; k < 2; k++) {                    // peak k: angle k of Q, height from C's share k
        const float hz = POST_PEAK_LO_HZ * powf(POST_PEAK_HI_HZ / POST_PEAK_LO_HZ, angle[k] / PI_F);
        const float t = fclamp((share[k] - 0.25f) * 4.0f, 0.0f, 1.0f);   // share 1/4 -> 0, 1/2 or more -> 1
        const float A = powf(10.0f, (POST_PEAK_MIN_DB + (POST_PEAK_MAX_DB - POST_PEAK_MIN_DB) * t) / 40.0f);
        const float w0 = TWO_PI_F * hz / sample_rate, al = sinf(w0) / (2.0f * POST_PEAK_Q), cw = cosf(w0);
        const float a0 = 1.0f + al / A;
        f.pk_b0[k] = (1.0f + al * A) / a0; f.pk_b1[k] = -2.0f * cw / a0; f.pk_b2[k] = (1.0f - al * A) / a0;
        f.pk_a1[k] = -2.0f * cw / a0;      f.pk_a2[k] = (1.0f - al / A) / a0;
      }
      const float spread = fclamp((rank - 1.0f) / 3.0f, 0.0f, 1.0f);
      const float tone_hz = TONE_SHELF_HZ * powf(2.0f, TONE_SWING_OCT * (2.0f * spread - 1.0f));
      const float g = tanf(PI_F * fminf(tone_hz, 0.45f * sample_rate) / sample_rate), kq = 1.0f / TONE_Q;
      f.tn_a1 = 1.0f / (1.0f + g * (g + kq)); f.tn_a2 = g * f.tn_a1; f.tn_a3 = g * f.tn_a2;
      f.tn_peak = DbToGain(TONE_PEAK_MIN_DB + (TONE_PEAK_MAX_DB - TONE_PEAK_MIN_DB) * err);
    }
  }
  float side = 0.5f, angle[2] = {1.0471976f, 1.0471976f};
  float share[2] = {0.25f, 0.25f}, rank = 4.0f, c_shape = 0.01f;
};

// allpass coefficient (1 - fr) / (1 + fr) as a cubic for fr in 0.1..1.1 (no divide)
const float AP_C0 = 0.982104f, AP_C1 = -1.78806864f, AP_C2 = 1.14840994f, AP_C3 = -0.34188208f;

// 1 Lines: 32 delay lines with allpass-interpolated reads and a damping filter each
struct Lines {
  float *buf[LINES]; int w = 0;
  float dcur[LINES], dd[LINES], fa[LINES], fb[LINES], dfa[LINES], dfb[LINES], lp[LINES], ap[LINES];
  float a_eff[LINES], b_eff[LINES];             // this block's damping (with freeze folded in)
  void Init() {
    w = 0;
    for (int c = 0; c < LINES; c++) {
      buf[c] = line_mem[c]; memset(buf[c], 0, sizeof(float) * (LINE_LEN + LINE_PAD));
      lp[c] = ap[c] = 0.0f; dd[c] = dfa[c] = dfb[c] = 0.0f; fa[c] = 0.0f; fb[c] = 0.5f; a_eff[c] = 0.0f; b_eff[c] = 0.5f;
    }
  }
  // freeze: 0 normal .. 1 no damping, loop gain FREEZE_GAIN
  void StepBlock(float freeze) {
    for (int c = 0; c < LINES; c++) {
      fa[c] += dfa[c]; fb[c] += dfb[c];
      a_eff[c] = fa[c] * (1.0f - freeze); b_eff[c] = fb[c] + (FREEZE_GAIN - fb[c]) * freeze;
    }
  }
  // read all 32 (damped): o[0..15] = X, o[16..31] = Y
  void Read(float *o) {
    const int mask = LINE_LEN - 1;
    for (int c = 0; c < LINES; c++) {
      dcur[c] += dd[c];
      int n = (int)dcur[c]; float fr = dcur[c] - (float)n;
      if (fr < 0.1f) { fr += 1.0f; n -= 1; }
      const float a = AP_C0 + fr * (AP_C1 + fr * (AP_C2 + fr * AP_C3));
      const float *q = buf[c] + ((w - 2 - n) & mask);   // q[0] = delay n + 1, q[1] = delay n
      const float v = a * q[1] + q[0] - a * ap[c];      // allpass interpolation: keeps the top end
      ap[c] = v;
      lp[c] = b_eff[c] * v + a_eff[c] * lp[c];
      o[c] = lp[c];
    }
  }
  void Write(const float *v) {
    for (int c = 0; c < LINES; c++) {
      buf[c][w] = v[c];
      if (w < 3) buf[c][w + LINE_LEN] = v[c];            // guard copy past the end
    }
    w = (w + 1) & (LINE_LEN - 1);
  }
};

// Schoolbook product, for the mixing rotations and the Orbit's change of basis (exact either way: the
//   48-term algorithm is kept for the cross product, where its inside is heard)
void MulPlain(const float *__restrict A, const float *__restrict B, float *__restrict C) {
  float b[N16]; for (int k = 0; k < N16; k++) b[k] = B[k];       // B stays in registers
  for (int r = 0; r < N4; r++) {
    const float a0 = A[r * 4], a1 = A[r * 4 + 1], a2 = A[r * 4 + 2], a3 = A[r * 4 + 3];
    for (int c = 0; c < N4; c++) C[r * 4 + c] = a0 * b[c] + a1 * b[4 + c] + a2 * b[8 + c] + a3 * b[12 + c];
  }
}

// 2 Product: C = X * Yc through the chosen scheme, each inner product through its own Ghost delay
struct Product {
  int w = 0;
  float gd[MAX_RANK], dgd[MAX_RANK];            // ghost delays (samples) and their per-block glide
  int   gi[MAX_RANK]; float gf[MAX_RANK];       // this block: whole samples and fraction
  float G[N16], Gt[N16];
  float hp_x[N16], hp_y[N16], hp_a = 0.99f;     // product low cut (one-pole high pass)
  float fade = 1.0f;                            // Ghost fade around a scheme change
  void Init() {
    w = 0; memset(node_mem, 0, sizeof(float) * MAX_RANK * NODE_LEN);
    for (int k = 0; k < MAX_RANK; k++) { gd[k] = 0.0f; dgd[k] = 0.0f; gi[k] = 0; gf[k] = 0.0f; }
    for (int k = 0; k < N16; k++) { hp_x[k] = hp_y[k] = 0.0f; G[k] = Gt[k] = (k % 5 == 0) ? 1.0f : 0.0f; }
    hp_a = 1.0f - OnePoleHz(PRODUCT_LOWCUT_HZ, tank_rate);
  }
  void StepBlock() {
    for (int k = 0; k < MAX_RANK; k++) { gd[k] += dgd[k]; gi[k] = (int)gd[k]; gf[k] = gd[k] - (float)gi[k]; }
  }
  // returns |C| guarded to |X||Yc|; e_num/e_den collect the Ghost error
  void Process(const Scheme &s, const float *X, const float *Yc, float *C, float bound, float &e_num, float &e_den) {
    float Xh[N16], Yh[N16], l[MAX_RANK], r[MAX_RANK], md[MAX_RANK], C0[N16];
    MulPlain(X, Gt, Xh); MulPlain(G, Yc, Yh);              // Orbit: (X G^T)(G Yc) = X Yc exactly
    s.L(Xh, l); s.R(Yh, r);
    const int mask = NODE_LEN - 1;
    float m[MAX_RANK];
    for (int k = 0; k < s.rank; k++) {
      m[k] = l[k] * r[k];
      float *nb = node_mem[k];
      nb[w] = m[k];
      const int i = w - gi[k];
      const float a = nb[i & mask], b = nb[(i - 1) & mask];
      md[k] = a + gf[k] * (b - a);
    }
    w = (w + 1) & mask;
    s.P(m, C0); s.P(md, C);                                 // exact, and with the Ghost
    float en = 0.0f, ed = 0.0f, n2 = 0.0f;
    for (int k = 0; k < N16; k++) {
      const float d = C[k] - C0[k];
      en += d * d; ed += C0[k] * C0[k];
      const float ck = C0[k] + fade * d;
      const float hp = ck - hp_x[k] + hp_a * hp_y[k];       // low cut
      hp_x[k] = ck; hp_y[k] = hp; C[k] = hp; n2 += hp * hp;
    }
    e_num += en; e_den += ed;
    const float b2 = bound * bound;                         // guard: |C| <= |X| |Yc|
    if (n2 > b2) { const float g = sqrtf(b2 / n2); for (int k = 0; k < N16; k++) C[k] *= g; }
  }
};

// H1 / H2 Halfbands: 31-tap, flat to 9.5 kHz (0.02 dB), -59 dB from 14.5 kHz. Taps at odd distances from
//   the centre (the centre is 0.5, the even distances are 0).
const float HB[8] = {0.315550531f, -0.098052436f, 0.050987028f, -0.029159358f,
                     0.016595290f, -0.008898610f, 0.004261189f, -0.001809992f};
struct HalfbandDown {                          // two samples in at 48 kHz, one out at 24 kHz
  float x[64]; int w = 0;
  void Init() { memset(x, 0, sizeof(x)); w = 0; }
  float Process(float a, float b) {
    x[w] = a; x[(w + 1) & 63] = b; w = (w + 2) & 63;
    const int c = w - 1 - 15;                  // centre: 15 samples behind the newest
    float y = 0.5f * x[c & 63];
    for (int j = 0; j < 8; j++) y += HB[j] * (x[(c - 2 * j - 1) & 63] + x[(c + 2 * j + 1) & 63]);
    return y;
  }
};
struct HalfbandUp {                            // one sample in at 24 kHz, two out at 48 kHz
  float u[32]; int w = 0;
  void Init() { memset(u, 0, sizeof(u)); w = 0; }
  void Process(float in, float &even, float &odd) {
    u[w] = in;
    float y = 0.0f;
    for (int q = 0; q < 8; q++) y += HB[q] * (u[(w - 7 + q) & 31] + u[(w - 8 - q) & 31]);
    even = 2.0f * y;
    odd = u[(w - 7) & 31];
    w = (w + 1) & 31;
  }
};

// 4 Energy keeper: lifts the blend back to the energy that came out of the lines (averaged over KEEPER_MS),
//   so Decay keeps meaning the same thing with Product up. Any single sample may gain at most KEEPER_PEAK_DB.
struct Keeper {
  float ex = 0.0f, em = 0.0f, c = 0.001f, peak2 = 2.0f, g_s = 1.0f, c_g = 0.01f;
  void Init() { c = CoefFromMs(KEEPER_MS, tank_rate); c_g = CoefFromMs(0.25f * KEEPER_MS, tank_rate);
                peak2 = DbToGain(2.0f * KEEPER_PEAK_DB); }
  float Gain(float in2, float mix2) {
    ex += c * (in2 - ex); em += c * (mix2 - em);
    const float t = fminf(sqrtf((ex + 1e-24f) / (em + 1e-24f)), KEEPER_MAX_X);
    g_s += c_g * (t - g_s);                                           // the lift itself glides
    float g = g_s;
    if (g * g * mix2 > peak2 * in2) g = sqrtf(peak2 * in2 / (mix2 + 1e-20f));
    return g;
  }
};

// 5 Tone: a resonant two-pole filter split (state-variable, trapezoidal) into low, corner and top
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
struct PostColour {                                  // two resonant peaks in series
  float b0[2] = {1.0f, 1.0f}, b1[2] = {0.0f, 0.0f}, b2[2] = {0.0f, 0.0f}, a1[2] = {0.0f, 0.0f}, a2[2] = {0.0f, 0.0f};
  float z1[2] = {0.0f, 0.0f}, z2[2] = {0.0f, 0.0f};
  void Set(const Frame &f) {
    for (int k = 0; k < 2; k++) { b0[k] = f.pk_b0[k]; b1[k] = f.pk_b1[k]; b2[k] = f.pk_b2[k]; a1[k] = f.pk_a1[k]; a2[k] = f.pk_a2[k]; }
  }
  float Process(float x) {
    for (int k = 0; k < 2; k++) {
      const float y = b0[k] * x + z1[k]; z1[k] = b1[k] * x - a1[k] * y + z2[k]; z2[k] = b2[k] * x - a2[k] * y; x = y;
    }
    return x;
  }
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
Compiler compiler;
Lines lines;
Product product;
Keeper keep_x, keep_y;
ToneTilt tone_tilt;
Biquad2 room_lowcut, wet_lowcut;
HalfbandDown hb_down;
HalfbandUp hb_up;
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
float ProductTarget(float k) { return PRODUCT_MAX * powf(k, PRODUCT_CURVE); }
float GhostTarget(float k)   { return powf(k, GHOST_CURVE); }

// player state (callback only)
float dry_g = 1.0f, wet_g = 1.0f, beta = 0.0f, fdn_in = 1.0f, wet_level = 1.0f;
float c_knob = 0.01f, c_knob_t = 0.02f, c_freeze = 0.001f, c_fade = 0.01f;
float frz_g = 0.0f, echo_g = 0.0f, inf_g = 0.0f, c_echo = 0.0001f, c_inf = 0.01f, echo_level = 0.5f;
float carrier[N16], c_drift = 0.001f, c_ring = 0.3f, yc_slow = 0.0f, c_norm = 0.001f;
float Qm[N16], Rm[N16], Qt[N16], Rt[N16];       // this block's mixing rotations (and turned on their side)
float dQ[N16], dR[N16], dG[N16];
float in_sign[LINES], out_sign[LINES];
float blk_dry[64], blk_feed[64], blk_in[64], blk_room[64], low_in[32], low_room[32];
float acc_num = 0.0f, acc_den = 0.0f, env_play = 0.0f, acc_gram[10];
int gram_tick = 0;
int block_count = 0, ramp_left = 0;
int scroll_hold = 0, scheme_wait = 0, scheme_next = 0;
bool sw3_last = false, scroll_armed = false;
volatile bool frozen = false;
volatile bool infinite = false;
volatile int  flash_left = 0;          // LED_2 flashes still to show (set by the player, shown by loop())
bool combo = false, fs1_was = false, fs2_was = false;

// Player side of the frame hand-off
void TakeFrame(int ramp) {
  if (!frame_ready) {                                    // loop() is late: hold still
    for (int c = 0; c < LINES; c++) { lines.dd[c] = 0.0f; lines.dfa[c] = 0.0f; lines.dfb[c] = 0.0f; }
    for (int k = 0; k < MAX_RANK; k++) product.dgd[k] = 0.0f;
    for (int k = 0; k < N16; k++) dQ[k] = dR[k] = dG[k] = 0.0f;
    return;
  }
  COMPILER_FENCE();
  const float inv = 1.0f / (float)ramp, inv_b = 1.0f / (float)FRAME_BLOCKS;
  for (int c = 0; c < LINES; c++) {
    lines.dd[c] = (frame_next.line_d[c] - lines.dcur[c]) * inv;
    lines.dfa[c] = (frame_next.fa[c] - lines.fa[c]) * inv_b;
    lines.dfb[c] = (frame_next.fb[c] - lines.fb[c]) * inv_b;
  }
  for (int k = 0; k < MAX_RANK; k++) product.dgd[k] = (frame_next.ghost_d[k] - product.gd[k]) * inv_b;
  for (int k = 0; k < N16; k++) {
    dQ[k] = (frame_next.Q[k] - Qm[k]) * inv_b; dR[k] = (frame_next.R[k] - Rm[k]) * inv_b;
    dG[k] = (frame_next.G[k] - product.G[k]) * inv_b;
  }
  pre_colour.Set(frame_next); post_colour.Set(frame_next); echo_post.Set(frame_next); tone_tilt.Set(frame_next);
  COMPILER_FENCE();
  frame_ready = false;
}

// Once per block: the rotations, damping and Ghost delays step a quarter of the way to the new frame
void StepBlock(float freeze) {
  for (int k = 0; k < N16; k++) { Qm[k] += dQ[k]; Rm[k] += dR[k]; product.G[k] += dG[k]; }
  Transpose(Qm, Qt); Transpose(Rm, Rt); Transpose(product.G, product.Gt);
  lines.StepBlock(freeze);
  product.StepBlock();
}

// SWITCH_3 scroll: every change of position steps the scheme. The Ghost fades out, the scheme swaps,
//   the new products fill the Ghost delays, then the Ghost fades back in.
void SchemeUpdate(int n_blk) {
  const bool s3 = terrarium.Switch(SW_SCHEME);
  if (!scroll_armed) { sw3_last = s3; if (block_count > 50) scroll_armed = true; return; }
  if (s3 != sw3_last) {
    if (++scroll_hold >= SCROLL_HOLD_MS) {
      scroll_hold = 0; sw3_last = s3;
      scheme_next = (scheme_next + 1) % SCHEMES;
      flash_left = scheme_next + 1;
    }
  } else scroll_hold = 0;
  // fade: out while a new scheme is waiting, hold at 0 until the delays have refilled, then back in
  if (scheme_next != scheme_now && product.fade <= 0.0f) {
    scheme_now = scheme_next;
    scheme_wait = (int)(fminf(GHOST_MAX_MS, 21.0f) * 0.001f * sample_rate) / n_blk + 2;
  }
  if (scheme_wait > 0) scheme_wait--;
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
  if (block_count++ % FRAME_BLOCKS == 0) TakeFrame(n_blk * FRAME_BLOCKS / 2);
  StepBlock(1.0f - fdn_in);
  SchemeUpdate(n_blk);
  const Scheme &sch = scheme_list[scheme_now];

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
  const float beta_t = frozen ? 0.0f : ProductTarget(KnobScaled(KNOB_5));
  const float fade_t = (scheme_next != scheme_now || scheme_wait > 0) ? 0.0f : 1.0f;
  const bool ring = terrarium.Switch(SW_RING);
  tone_tilt.SetDb(ToneTargetDb(KnobScaled(KNOB_4)));
  gate.Update(); pre_comp.Update(); glue.Update();

  // 0, P, H1: conditioning, gate and pre stages at 48 kHz, then down to the rooms' 24 kHz
  for (int i = 0; i < n_blk; i++) {
    fonepole(fdn_in, frozen ? 0.0f : 1.0f, c_freeze);
    blk_dry[i] = gate.Process(in_cond.Process(in[0][i]));                    // 0
    pre_comp.Detect(blk_dry[i]); glue.DetectDuck(blk_dry[i]);
    blk_feed[i] = pre_colour.Process(pre_comp.Apply(blk_dry[i]));           // P1, P2
    blk_in[i] = room_lowcut.Process(blk_feed[i]) * fdn_in * 0.25f;
    env_play = fmaxf(fabsf(blk_dry[i]), env_play * 0.9998f);
  }
  play_env = env_play;
  const int n_low = n_blk / 2;
  for (int j = 0; j < n_low; j++) low_in[j] = hb_down.Process(blk_in[2 * j], blk_in[2 * j + 1]);   // H1

  // 1-4: the rooms, at 24 kHz
  float v[LINES], X[N16], Y[N16], C[N16], AX[N16], AY[N16], T[N16], nxt[LINES];
  for (int j = 0; j < n_low; j++) {
    fonepole(beta, beta_t, c_knob_t);
    product.fade = fade_t > product.fade ? fminf(fade_t, product.fade + c_fade) : fmaxf(fade_t, product.fade - c_fade);
    lines.Read(v);                                                                       // 1
    float x2 = 0.0f, y2 = 0.0f;
    for (int k = 0; k < N16; k++) { X[k] = v[k]; Y[k] = v[N16 + k]; x2 += X[k] * X[k]; y2 += Y[k] * Y[k]; }
    // carrier: Ring = the other room's lines, top smoothed; Drift = slow agreement of each X line with its Y line
    float c2 = 0.0f;
    if (ring) for (int k = 0; k < N16; k++) { carrier[k] += c_ring * (Y[k] - carrier[k]); c2 += carrier[k] * carrier[k]; }
    else      for (int k = 0; k < N16; k++) { carrier[k] += c_drift * (X[k] * Y[k] - carrier[k]); c2 += carrier[k] * carrier[k]; }
    const float yc = sqrtf(c2) + 1e-12f, xn = sqrtf(x2) + 1e-12f, yn = sqrtf(y2);
    const float den = yc;
    product.Process(sch, X, carrier, C, xn * yc, acc_num, acc_den);                      // 2
    if ((++gram_tick & 3) == 0) {                      // C's shape for the colour: sum C^T C every 4th sample
      int n = 0;
      for (int a = 0; a < N4; a++) for (int b = a; b < N4; b++) {
        acc_gram[n++] += C[a] * C[b] + C[4 + a] * C[4 + b] + C[8 + a] * C[8 + b] + C[12 + a] * C[12 + b];
      }
    }
    // 3 mixing: Q X R^T and R Y Q^T
    MulPlain(Qm, X, T); MulPlain(T, Rt, AX);
    MulPlain(Rm, Y, T); MulPlain(T, Qt, AY);
    // 4 blend + energy keeper: (1 - beta) rotation + beta product scaled to each room
    const float px = beta / den, py = beta * yn / (xn * den), a = 1.0f - beta;
    float ax2 = 0.0f, ay2 = 0.0f;
    for (int r = 0; r < N4; r++) for (int c = 0; c < N4; c++) {
      const float vx = a * AX[r * 4 + c] + px * C[r * 4 + c];
      const float vy = a * AY[r * 4 + c] + py * C[c * 4 + r];               // C on its side
      AX[r * 4 + c] = vx; AY[r * 4 + c] = vy; ax2 += vx * vx; ay2 += vy * vy;
    }
    const float gx = keep_x.Gain(x2, ax2), gy = keep_y.Gain(y2, ay2);
    const float in_x = low_in[j];
    for (int k = 0; k < N16; k++) {
      nxt[k] = gx * AX[k] + in_sign[k] * in_x;
      nxt[N16 + k] = gy * AY[k] + in_sign[N16 + k] * in_x;
    }
    lines.Write(nxt);
    float room = 0.0f;
    for (int c = 0; c < LINES; c++) room += out_sign[c] * v[c];
    low_room[j] = room * 0.17677670f;                                                    // 1/sqrt(32)
  }
  for (int j = 0; j < n_low; j++) hb_up.Process(low_room[j], blk_room[2 * j], blk_room[2 * j + 1]);   // H2

  // 5-8 at 48 kHz
  for (int i = 0; i < n_blk; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob);
    fonepole(frz_g, frozen ? 1.0f : 0.0f, c_freeze);
    fonepole(inf_g, infinite ? 1.0f : 0.0f, c_inf);
    fonepole(echo_g, (frozen || infinite) ? echo_level : 0.0f, (frozen || infinite) ? c_freeze : c_echo);
    const float dry = blk_dry[i], feed = blk_feed[i];
    const float wet0 = wet_lowcut.Process(tone_tilt.Process(wet_level * blk_room[i]));   // 5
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
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
  if (block_count % FRAME_BLOCKS == 0 && !err_fresh) {   // hand the Ghost error to loop()
    err_num = acc_num; err_den = acc_den; acc_num = acc_den = 0.0f;
    for (int n = 0; n < 10; n++) { gram_mail[n] = acc_gram[n]; acc_gram[n] = 0.0f; }
    COMPILER_FENCE();
    err_fresh = true;
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
bool IsPrime(int n) { if (n < 2) return false; for (int k = 2; k * k <= n; k++) if (n % k == 0) return false; return true; }

// line (room, row, col): a grid of times, row steps and column steps are different powers of the spread
void BuildLines() {
  const float ratio = LINE_MAX_MS / LINE_MIN_MS;
  for (int j = 0; j < LINES; j++) {
    const int room = j / N16, row = (j % N16) / N4, col = j % N4;
    const float rs = room == 0 ? ROW_SHARE : 1.0f - ROW_SHARE;                 // Y's grid is X's turned over
    const float e = (rs * (float)row + (1.0f - rs) * (float)col) / 3.0f;       // 0 .. 1
    const float t = (float)room / 32.0f + e * (31.0f / 32.0f);                 // Y sits a little longer
    int len = (int)(LINE_MIN_MS * powf(ratio, t) * 0.001f * tank_rate);
    for (;; len++) {
      if (!IsPrime(len)) continue;
      bool used = false; for (int q = 0; q < j; q++) used = used || line_len[q] == len;
      if (!used) break;
    }
    line_len[j] = len;
    const int par = (row & 1) ^ (col & 1) ^ room;                              // input: checkerboard
    in_sign[j] = par ? -1.0f : 1.0f;
    out_sign[j] = ((row + 2 * col + room) & 1) ? -1.0f : 1.0f;
  }
}

void BuildFrame() {
  compiler.Compute(frame_next, SizeTarget(KnobScaled(KNOB_3)), DecayTarget(KnobScaled(KNOB_2)),
                   GhostTarget(KnobScaled(KNOB_6)), terrarium.Switch(SW_SPIN), terrarium.Switch(SW_ORBIT));
}


void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  tank_rate = 0.5f * sample_rate;
  const float frame_rate = sample_rate / (float)(DAISY.AudioBlockSize() * FRAME_BLOCKS);
  terrarium.Init();
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  c_knob = CoefFromMs(KNOB_GLIDE_MS, sample_rate);
  c_freeze = CoefFromMs(FREEZE_FADE_MS, sample_rate);
  c_drift = OnePoleHz(DRIFT_HZ, tank_rate); c_ring = OnePoleHz(RING_HZ, tank_rate);
  c_norm = CoefFromMs(CARRIER_NORM_MS, tank_rate);
  c_knob_t = CoefFromMs(KNOB_GLIDE_MS, tank_rate); c_fade = CoefFromMs(SCHEME_FADE_MS, tank_rate);
  wet_level = DbToGain(WET_LEVEL_DB); echo_level = DbToGain(ECHO_LEVEL_DB);
  c_echo = CoefFromMs(ECHO_FADE_MS, sample_rate); c_inf = CoefFromMs(INFINITE_FADE_MS, sample_rate);
  terrarium.UseFootswitch1ForBypass(false);          // FS1 handled here (taps on release, combos)

  BuildLines();
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  pre_comp.Init(PRE_COMP_THRESH_DB, PRE_COMP_RATIO, PRE_COMP_ATTACK_MS, PRE_COMP_RELEASE_MS, PRE_COMP_MAKEUP_DB);
  glue.Init(GLUE_THRESH_DB, GLUE_RATIO, GLUE_ATTACK_MS, GLUE_RELEASE_MS, GLUE_MAKEUP_DB); glue.duck_db = DUCK_DB;
  pre_colour.Init();
  echo.Init();
  lines.Init();
  product.Init();
  hb_down.Init(); hb_up.Init();
  keep_x.Init(); keep_y.Init();
  tone_tilt.Init();
  room_lowcut.Pass(true, WET_LOWCUT_HZ); wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  limiter.Init();
  for (int k = 0; k < N16; k++) carrier[k] = 0.0f;
  for (int n = 0; n < 10; n++) acc_gram[n] = gram_mail[n] = 0.0f;

  // first frame goes straight in (no glide), the second waits for the first ramp
  compiler.Init(frame_rate);
  compiler.size = SizeTarget(KnobScaled(KNOB_3));
  compiler.ghost = GhostTarget(KnobScaled(KNOB_6));
  BuildFrame();
  for (int c = 0; c < LINES; c++) { lines.dcur[c] = frame_next.line_d[c]; lines.fa[c] = frame_next.fa[c]; lines.fb[c] = frame_next.fb[c]; }
  for (int k = 0; k < MAX_RANK; k++) {
    product.gd[k] = frame_next.ghost_d[k];
  }
  for (int k = 0; k < N16; k++) { product.G[k] = frame_next.G[k]; Qm[k] = frame_next.Q[k]; Rm[k] = frame_next.R[k]; }
  StepBlock(0.0f);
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
  // LED_2: scheme number flashes, then frozen / infinite / Ghost error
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
    led2 = infinite ? blink : (frozen || (terrarium.EffectOn() && compiler.err > ERROR_LED));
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
