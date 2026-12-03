// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// CemeteryVerb - the "Take 2" cemetery IR rebuilt as an algorithmic reverb
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// No IR loader, no convolution. The IR was measured and turned into:
//   - 128 early-reflection taps (the exact echo pattern of the first 600 ms)
//   - three feedback delay networks (FDNs) that rebuild the wash:
//       BLOOM  ~1.5 s  (the swell that peaks around 350 ms)
//       BODY   ~15 s   (the main decay)
//       LONG   ~25 s   (the faint tail that hangs on)
//   - an EQ per network fitted to the IR's tone
// With every knob at noon the pedal matches the IR (dry + wet at the IR's balance).
//
// CONTROLS
//   KNOB_1 (A1) Mix       CCW dry only - noon = IR balance - CW wet only
//   KNOB_2 (A2) Decay     noon = measured decay; CCW shorter, CW longer
//   KNOB_3 (A3) Size      noon = measured space; scales echo times and network lengths
//   KNOB_4 (A4) Tone      noon = flat (as measured); CCW darker, CW brighter
//   KNOB_5 (A5) Early / Cloud
//                 SWITCH_2 OFF: Early - reflection level: 0 = none, noon = as measured, max = 2x
//                 SWITCH_2 ON:  Cloud - grain cloud amount (early reflections stay as measured)
//   KNOB_6 (A6) Predelay  extra gap before the reverb, 0..PREDELAY_MAX_MS
//   SWITCH_1 (D10)        ON = Drift + Ouija (OFF = both completely off):
//                           Drift: deeper slow modulation in the tail.
//                           Ouija: your playing pushes a planchette around a ouija board (brightness =
//                           left/right, picking strength = up/down; it glides on its own when you stop).
//                           Each letter it passes gives its own few reverb lines a faint nudge that fades
//                           over a couple of seconds; YES leans the grains forward, NO toward reverse.
//                           LED_1 flicks each time it crosses a letter.
//   SWITCH_2 (D9)         ON = Cloud: grains of your playing are scattered into the reverb
//   SWITCH_3 (D8)         Pitch SCROLL switch: every flip (either way) steps to the next grain pitch:
//                           Smear (detuned unison) -> Octave up -> Fifth up -> Octave down
//                           -> Octaves (up + down) -> Reverse -> back to Smear. Starts on Smear.
//                           LED_2 then flashes the new mode's number (1 = Smear ... 6 = Reverse).
//   SWITCH_4 (D7)         ON = Shimmer feedback: the grains are taken from the reverb tail and fed
//                         back in, so pitched layers keep stacking (amount = Cloud knob; needs SWITCH_2 ON)
//   FOOTSWITCH_1 (D25)    tap = bypass on/off     LED_1 (D22) lit when effect is on
//   FOOTSWITCH_2 (D26)    tap = Freeze on/off     LED_2 (D23) lit when frozen
//   BOTH footswitches     press together = Infinite on/off (both LEDs blink): the tail is fed back
//                         into itself and never dies; you keep adding to it. A low cut and a limiter
//                         in the loop stop bass build-up and runaway. Tap FS2 to leave Infinite.
//                         (Footswitch actions fire when you let go, so the combo can't misfire.)
//
// SIGNAL FLOW
//   in[0] -> [0a Pre boost] -> [0b Input ultra-low / ultra-high cut] -> [0c Soft gate]
//         -> [1 Input history + predelay] -> [2 Early taps] -> [3 Reflection filter]
//         -> [4 Bloom / Body / Long FDNs] -> [5 FDN EQs] -> [6 Tone] -> [7 Mix]
//         -> [7b Post boost] -> [7c Output ultra-low / ultra-high cut]
//         -> [8 Output soft limiter] -> [9 Bypass crossfade] -> out[0]
//   Side paths:  tail -> [10 Feedback bus: low cut, high cut, limiter] -> back into [4]
//                dry or feedback bus -> [11 Grain cloud] -> into [4] and into the wet mix
//                dry -> [12 Ouija board] -> nudges [4] line lengths and [11] grain direction (SWITCH_1)
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each one says what it does, its unit
//   and a safe range. The fitted defaults are what make it sound like the IR.
//
// BUILD NOTE
//   The sketch forces full-speed compiling itself (#pragma below), so the Tools -> Optimize menu doesn't matter.
//   CPU (estimated from an emulated ARM build: instructions + a cache model, not timed on a pedal):
//     about 2,800 instructions per sample with the knobs at rest, about 3,550 while turning Size with Cloud and Ouija on
//     (the budget is ~8,300 cycles per sample at the Daisy's 400 MHz; real cycles run higher than instructions).
//   To see the real number on your pedal: set CPU_PRINT = true (TWEAK ZONE) and watch the USB serial monitor.
//   Speed tricks used (none change the sound unless noted):
//     - The grain buffer and the input history sit in fast internal RAM.
//     - Leave the D2 RAM section and the chip's memory setup alone: DaisyDuino keeps the audio
//       DMA buffers there, uncached. Touching it garbles the audio (crushed, aliased sound).
//     - Network modulation targets are worked out every MOD_STEP samples; reads glide in between.
//     - The grain cloud stops computing when Cloud is off and faded out.
//     - KNOB_DEADBAND ignores pot wobble, so resting knobs cost nothing.
//     - The Ouija board (SWITCH_1) costs ~130 instructions per sample when on, nothing once off and faded,
//       and holds still while Size/Predelay glide (the costly moment).
//     - While Size/Predelay glide, each echo's read point moves in 16.16 fixed point (no float->int per echo).
//     - EARLY_TAP_MIN_GAIN skips the 25 quietest of the 128 echoes (small tone change; 0 = all).
//   The 24 network lines are spaced apart in SDRAM so they don't keep pushing each other out of the cache.
//   Latency: 1 ms (the output limiter looks ahead).
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- 0 Input conditioning ------------------------------------------------------
const float PRE_BOOST_DB      = 0.0f;     // dB. Gain into the pedal (dry and effect). Safe -12..+18
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz. Ultra-low roll-off (12 dB/oct): rumble, DC, handling thumps. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz. Ultra-high roll-off (12 dB/oct): RF and hiss above hearing. Safe 10000..20000
const float GATE_THRESHOLD_DB = -60.0f;   // dBFS, average level. Below this the soft gate starts turning noise down. Safe -90..-45
const float GATE_RATIO        = 2.0f;     // 2 = every 1 dB under the threshold becomes 2 dB. Safe 1.5..4 (higher = harder)
const float GATE_RANGE_DB     = 18.0f;    // dB. Most the gate will ever turn down (soft, never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Detector release (it rises in 1 ms). Safe 10..100
const float GATE_OPEN_MS      = 1.0f;     // ms. How fast it opens when you play. Safe 0.5..5
const float GATE_CLOSE_MS     = 150.0f;   // ms. How gently it closes as a note dies. Safe 50..500

// --- 7b/7c Output conditioning ---------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Ultra-low roll-off (12 dB/oct). Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Ultra-high roll-off (12 dB/oct). Safe 10000..20000

// --- 1 Predelay --------------------------------------------------------------
const float PREDELAY_MAX_MS   = 150.0f;   // ms at full KNOB_6. Safe 0..250

// --- 2 Early taps --------------------------------------------------------------
const float EARLY_MAX_GAIN    = 2.0f;     // x linear at full KNOB_5 (noon = 1x = as measured). Safe 1..4
const float EARLY_TAP_MIN_GAIN = 0.35f;   // CPU saver: skip echoes quieter than this (drops 25 of 128 taps, 0.2 dB of echo energy). 0 = all. Safe 0..0.4

// --- 4 Networks: fitted to the IR (decay in seconds, low = bass/mids, high = top end)
const float BLOOM_DECAY_S     = 1.47f;    // s. The swell. Safe 0.3..5
const float BLOOM_DECAY_HI_S  = 1.24f;    // s. Top-end decay of the swell. Keep <= BLOOM_DECAY_S
const float BLOOM_PREDELAY_MS = 30.6f;    // ms. When the swell starts after the echoes. Safe 0..40
const float BODY_DECAY_S      = 15.0f;    // s. Main decay. Safe 2..40
const float BODY_DECAY_HI_S   = 11.5f;    // s. Keep <= BODY_DECAY_S
const float BODY_PREDELAY_MS  = 5.3f;     // ms. Safe 0..40
const float LONG_DECAY_S      = 25.3f;    // s. The hang. Safe 5..60
const float LONG_DECAY_HI_S   = 21.0f;    // s. Keep <= LONG_DECAY_S
const float LONG_PREDELAY_MS  = 4.0f;     // ms. Safe 0..40

const float DECAY_MIN_X       = 0.2f;     // decay multiplier at KNOB_2 fully CCW. Safe 0.05..1
const float DECAY_MAX_X       = 2.5f;     // decay multiplier at KNOB_2 fully CW.  Safe 1..4
const float SIZE_MIN_X        = 0.6f;     // size multiplier at KNOB_3 fully CCW.  Safe 0.4..1
const float SIZE_MAX_X        = 1.4f;     // size multiplier at KNOB_3 fully CW.   Safe 1..1.45 (buffer limit)

const float MOD_DEPTH_MS      = 1.5f;     // ms. Slow wobble that keeps long tails from ringing. Safe 0.5..2.5
const float DRIFT_DEPTH_MS    = 3.0f;     // ms. SWITCH_1 ON. Safe 1.5..3 (buffer limit)
const float MOD_RATE_HZ       = 0.14f;    // Hz, slowest line. Safe 0.05..0.5
const float MOD_RATE_STEP_HZ  = 0.062f;   // Hz added per line. Safe 0.02..0.1
const int   MOD_STEP          = 16;       // samples between modulation updates (CPU saver). Power of two, safe 4..32
const float FREEZE_GAIN       = 0.99999f; // loop gain when frozen. Keep < 1.0
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of freeze (input fade + loop gain). Safe 50..500

// --- 5 Network EQs: fitted to the IR (dB and Hz) -----------------------------
const float BLOOM_LEVEL_DB    =  3.12f;   const float BODY_LEVEL_DB    = -3.88f;   const float LONG_LEVEL_DB    = -17.99f;
const float BLOOM_LOW_HZ      =  387.0f;  const float BODY_LOW_HZ      =  274.0f;  const float LONG_LOW_HZ      =  301.0f;
const float BLOOM_LOW_DB      = -10.24f;  const float BODY_LOW_DB      = -9.89f;   const float LONG_LOW_DB      = -5.06f;
const float BLOOM_HIGH_HZ     =  2286.0f; const float BODY_HIGH_HZ     =  3743.0f; const float LONG_HIGH_HZ     =  2317.0f;
const float BLOOM_HIGH_DB     = -4.27f;   const float BODY_HIGH_DB     = -3.50f;   const float LONG_HIGH_DB     = -7.18f;
// (low/high shelves: Hz safe 80..12000, dB safe -18..+6)

// --- 6 Tone ---------------------------------------------------------------------
const float TONE_SHELF_HZ     = 2500.0f;  // Hz. Where the tone knob tilts. Safe 1000..6000
const float TONE_RANGE_DB     = 9.0f;     // dB cut/boost at the knob ends. Safe 3..12

// --- 8 Output soft limiter (rides the gain down only when the output gets near full scale) --
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. How fast the gain comes back. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Sees peaks coming so the gain is already down. Adds this much latency. Safe 0.5..1.3

// --- 10 Feedback bus (Shimmer and Infinite) -----------------------------------------
const float SHIMMER_FB_MAX    = 1.0f;     // SWITCH_4: feedback at full Cloud. Safe 0.2..1.5 (near max it climbs and rides the loop limiter)
const float INFINITE_FB       = 1.5f;     // Infinite: loop gain (> 1 regenerates, the limiter holds the level). Safe 1.1..3
const float FB_LOWCUT_HZ      = 180.0f;   // Hz. Two-pole low cut in the loop: keeps the low end from building up. Safe 80..400
const float FB_HICUT_HZ       = 7000.0f;  // Hz. High cut in the loop: keeps fizz from building up. Safe 3000..16000
const float FB_CEILING_DB     = -22.0f;   // dBFS. Loop limiter ceiling: how loud a regenerating loop may get. Safe -30..-6
const float FB_RELEASE_MS     = 400.0f;   // ms. Loop limiter release. Safe 50..2000
const float INFINITE_FADE_MS  = 300.0f;   // ms. Glide into / out of Infinite. Safe 50..2000

// --- 11 Grain cloud ------------------------------------------------------------------
const float GRAIN_MS          = 140.0f;   // ms. Grain length at Size noon (Size scales it). Safe 40..240 (grain buffer limit)
const float GRAIN_OVERLAP     = 4.0f;     // grains sounding at once. Safe 1..7 (8 voices)
const float GRAIN_SPREAD_MS   = 300.0f;   // ms. How far back in time a grain may start (random). Safe 0..300 (grain buffer limit)
const float GRAIN_DETUNE_CENTS = 8.0f;    // cents. Random detune per grain in Smear. Safe 0..30
const float CLOUD_DIRECT      = 0.5f;     // cloud heard directly in the wet mix. Safe 0..1.5
const float CLOUD_SEND        = 1.0f;     // cloud sent into the reverb networks. Safe 0..2
const float CLOUD_CURVE       = 2.0f;     // Cloud knob taper: 2 = finer control at low amounts
const float CLOUD_LOWPASS_HZ  = 5000.0f;  // Hz. 12 dB/oct cut on the grains: tames the fizz of pitched-up grains. Safe 2500..12000

// --- 12 Ouija board (SWITCH_1 ON, together with Drift) ------------------------------------
const float OUIJA_NUDGE_MS     = 0.25f;   // ms. How far a letter shifts its reverb lines. Subtle on purpose. Safe 0..1
const float OUIJA_FADE_MS      = 2500.0f; // ms. How long a letter's nudge takes to fade away. Safe 500..8000
const float OUIJA_GLIDE_MS     = 300.0f;  // ms. How gently the lines move to and from a nudge (no pitch jumps). Safe 100..1000
const float OUIJA_PULL_HZ      = 0.4f;    // Hz. How quickly the planchette follows your playing. Safe 0.1..1.5
const float OUIJA_FRICTION     = 0.6f;    // 1 = glides straight in, lower = overshoots and swings. Safe 0.3..1.5
const float OUIJA_HIT_SIZE     = 0.045f;  // how close (board = 0..1) counts as touching a character. Safe 0.02..0.08
const float OUIJA_BRIGHT_SPLIT_HZ = 1200.0f; // Hz. Dark/bright split that steers left/right. Safe 500..3000
const float OUIJA_BRIGHT_MIN   = 0.28f;   // brightness (0..1) that puts it at the far left (fitted to guitar test signals). Safe 0..0.5
const float OUIJA_BRIGHT_MAX   = 0.58f;   // brightness at the far right. Safe 0.3..0.9
const float OUIJA_LEVEL_MIN_DB = -48.0f;  // dBFS input level at the bottom of the board. Safe -70..-30
const float OUIJA_LEVEL_MAX_DB = -18.0f;  // dBFS at the top (YES / NO live up there: dig in to reach them). Safe -30..0
const float OUIJA_GRAIN_LEAN   = 0.5f;    // most grains YES/NO will turn around (0..1). Safe 0..1
const float OUIJA_LEAN_FADE_MS = 4000.0f; // ms. How long a YES/NO lean lingers. Safe 1000..10000
const int   OUIJA_FLICK_MS     = 40;      // ms LED_1 blinks off (or on, in bypass) when a letter is crossed. Safe 10..150

// --- Knob calibration ------------------------------------------------------------------
const float KNOB_FULL_SCALE   = 1.0f;     // raw reading (0..1) your pots reach at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  KNOB_CAL_PRINT    = false;    // true: print raw knob readings over USB 4x a second (Tools -> USB support -> CDC),
                                          // turn each knob fully CW and put the highest number in KNOB_FULL_SCALE
const bool  CPU_PRINT         = false;    // true: print audio CPU load over USB 4x a second (average and peak, % of the
                                          // time budget per block). Keep peak under ~80%. Same USB setting as above
const float KNOB_DEADBAND     = 0.005f;   // ignore knob wobble smaller than this (0..1 scale). Saves CPU when knobs rest. Safe 0..0.01

// --- Feel -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Early / Tone follow speed. Safe 5..100
const float SIZE_GLIDE_MS     = 400.0f;   // ms. Slow on purpose: size and predelay moves bend pitch. Safe 100..2000
const float BYPASS_FADE_MS    = 10.0f;    // ms crossfade on FOOTSWITCH_1. Safe 2..50
const int   SCROLL_DEBOUNCE_MS = 20;      // ms SWITCH_3 must sit in its new position before the pitch steps. Safe 5..50
const int   SCROLL_FLASH_MS   = 90;       // ms per LED_2 flash after a scroll (flashes = mode number: 1 Smear .. 6 Reverse). Safe 40..250

// =============================================================================
// PINS (PedalPCB Terrarium)
// =============================================================================
const uint8_t PIN_MIX = A1, PIN_DECAY = A2, PIN_SIZE = A3, PIN_TONE = A4, PIN_EARLY = A5, PIN_PREDELAY = A6;
const uint8_t PIN_SWITCH_1 = D10, PIN_SWITCH_2 = D9, PIN_SWITCH_3 = D8, PIN_SWITCH_4 = D7;
const uint8_t PIN_FOOTSWITCH_1 = D25, PIN_FOOTSWITCH_2 = D26;
const uint8_t PIN_LED_1 = D22, PIN_LED_2 = D23;

// =============================================================================
// MEASURED DATA (from the IR - regenerate rather than hand-edit)
// =============================================================================
// Early taps: {time in samples at 48 kHz, gain}. Times cover 0..595 ms.
struct Tap { float pos; float gain; };
const int NUM_TAPS = 128;
const Tap TAPS[NUM_TAPS] = {
  { 1287, -1.01010f}, { 1300, +0.11915f}, { 1805, -0.58815f}, { 1974, -0.58674f},
  { 2323, +0.44206f}, { 2492, -0.34609f}, { 2627, -0.98478f}, { 2640, +0.11766f},
  { 2661, +0.46661f}, { 2841, -0.33132f}, { 3010, +0.25850f}, { 3121, -0.98572f},
  { 3145, -0.51398f}, { 3179, +0.27690f}, { 3314, -0.57004f}, { 3348, -0.31451f},
  { 3359, +0.29447f}, { 3528, -0.19183f}, { 3639, -0.57210f}, { 3663, +0.46782f},
  { 3697, -0.20118f}, { 3808, -0.57426f}, { 3832, -0.29878f}, { 3866, -0.18114f},
  { 3877, -0.15803f}, { 3967, +0.61991f}, { 4001, +0.41986f}, { 4035, +0.23882f},
  { 4157, +0.42893f}, { 4181, -0.35155f}, { 4215, +0.14924f}, { 4326, -0.33651f},
  { 4350, +0.27049f}, { 4384, +0.13884f}, { 4395, +0.11991f}, { 4461, -0.96237f},
  { 4485, +0.41546f}, { 4495, +0.41445f}, { 4519, +0.21949f}, { 4553, +0.13715f},
  { 4564, -0.12895f}, { 4654, +0.35685f}, { 4675, -0.35286f}, { 4688, -0.29552f},
  { 4699, +0.29477f}, { 4722, -0.19450f}, { 4955, +0.61984f}, { 4979, -0.59627f},
  { 5148, -0.56090f}, { 5307, -0.38017f}, { 5473, +0.36777f}, { 5497, +0.39465f},
  { 5642, +0.41323f}, { 5666, -0.37874f}, { 5801, +0.62933f}, { 5835, +0.42093f},
  { 6295, +0.60547f}, { 6789, -0.38399f}, { 6982, +0.41371f}, { 7141, -0.36936f},
  { 8129, -0.36427f}, { 9629, +1.04157f}, {10316, +0.53070f}, {10665, -0.51390f},
  {10969, +0.96008f}, {11003, -0.49059f}, {11463, +1.07586f}, {11487, +0.44547f},
  {11656, +0.70561f}, {11690, +0.36888f}, {11981, +0.50534f}, {12005, -0.55541f},
  {12150, +0.54127f}, {12309, -0.62719f}, {12343, -0.41837f}, {12499, -0.52693f},
  {12523, +0.40368f}, {12803, +0.96844f}, {12996, -0.37091f}, {13017, +0.39617f},
  {13297, -0.59532f}, {13321, +0.54509f}, {13490, +0.48436f}, {13535, -0.47118f},
  {13839, -0.47996f}, {13984, -0.43580f}, {14143, -0.55892f}, {14177, -0.40866f},
  {14390, -1.13923f}, {14637, -0.57868f}, {14875, -0.45287f}, {14908, -0.50037f},
  {15077, -0.61684f}, {15426, +0.42313f}, {15595, -0.45082f}, {15730, -1.14818f},
  {16224, -0.81627f}, {16248, -0.59645f}, {16417, -0.49253f}, {16742, -0.50878f},
  {16911, -0.59796f}, {17070, +0.71688f}, {17260, +0.46703f}, {17453, +0.38576f},
  {17564, -0.90854f}, {17588, +0.49402f}, {17598, +0.50747f}, {18058, +0.55388f},
  {18082, -0.64859f}, {18140, -0.37495f}, {18251, -0.59659f}, {18285, -0.39218f},
  {18410, -0.42669f}, {18576, +0.45794f}, {18745, +0.42385f}, {18769, -0.40961f},
  {18904, +0.57858f}, {18938, +0.46919f}, {19287, +0.36639f}, {19398, +0.57133f},
  {19422, +0.44765f}, {19432, -0.46138f}, {19916, +0.50961f}, {20085, +0.43621f},
  {23584, +0.37749f}, {26704, +0.60147f}, {28044, +0.37690f}, {28538, +0.48190f}
};
// Shape of one reflection (every echo in the IR has this same shape)
const int KERNEL_LEN = 9;
const float KERNEL[KERNEL_LEN] = {0.02819f, 0.03252f, 0.00352f, 0.00753f, 0.00467f, 0.00078f, 0.00147f, -0.00157f, -0.00101f};
// Grain pitch modes (SWITCH_3 scroll). Two ratios per mode: grains alternate between them.
const int PITCH_MODES = 6;
const float PITCH_RATIO[PITCH_MODES][2] = {
  {1.0f, 1.0f},          // Smear (detuned unison)
  {2.0f, 2.0f},          // Octave up
  {1.4983f, 1.4983f},    // Fifth up
  {0.5f, 0.5f},          // Octave down
  {2.0f, 0.5f},          // Octaves up + down
  {-1.0f, -1.0f},        // Reverse
};
// Network delay lengths in samples at 48 kHz (mutually prime spreads)
const int LINES = 8;
const int BLOOM_LENS[LINES] = {1201, 1433, 1669, 1997, 2341, 2789, 3217, 3761};
const int BODY_LENS[LINES]  = {2203, 2711, 3299, 3917, 4637, 5413, 6301, 7253};
const int LONG_LENS[LINES]  = {2503, 3001, 3607, 4253, 5003, 5807, 6703, 7717};

// =============================================================================
// MEMORY (the network lines live in SDRAM, the grain buffer in internal RAM; all buffers are cleared in setup())
// =============================================================================
const int HIST_LEN = 65536;   // input history: 1.36 s (taps x size + predelay). Must stay 65536 (16.16 read points)
const int ER_LEN   = 4096;    // early-reflection history for network predelays: 85 ms
const int LINE_LEN = 16384;   // per network line: 341 ms
float hist_mem[HIST_LEN + 1];             // internal RAM on purpose: 128 taps read it every sample, SDRAM is too slow
const int LINE_PAD = 40;      // 160 bytes between lines so the 24 lines don't fight over the same cache slots (first 3 = guard copy)
float DSY_SDRAM_BSS line_mem[3][LINES][LINE_LEN + LINE_PAD];
const int GRAIN_LEN = 32768;  // grain source: 0.68 s, in fast internal RAM (D1). Not in D2: that's where the audio DMA buffers live
const int GRAIN_VOICES = 8;
float grain_mem[GRAIN_LEN];
float er_mem[ER_LEN];

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;

// time in ms -> one-pole smoothing coefficient (for fonepole), at a given update rate
float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
// 10^x for x <= 0, float only (powf goes through slow software doubles on this chip). Error ~1e-7
float FastPow10(float x) {
  const float t = x * 3.32192809f;                 // 10^x = 2^t
  int i = (int)t; if (t < (float)i) i--;           // floor
  const float f = t - (float)i;
  float p = 1.0f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * (0.00961813f + f * 0.00133336f))));
  int32_t b; memcpy(&b, &p, 4); b += i * (1 << 23); memcpy(&p, &b, 4);
  return p;
}

// Circular buffer on a fixed memory block. Delay 0 = newest sample.
struct Ring {
  float *buf = nullptr; int mask = 0, w = 0;
  void Init(float *mem, int len) { buf = mem; mask = len - 1; w = 0; memset(buf, 0, sizeof(float) * len); }
  void Write(float x) { buf[w] = x; w = (w + 1) & mask; }
  float At(int d) const { return buf[(w - 1 - d) & mask]; }
  float Read(float d) const {                       // linear interpolation (network predelays)
    const int i = (int)d; const float f = d - (float)i;
    const float a = At(i), b = At(i + 1);
    return a + f * (b - a);
  }
};

// ShelfEq: RBJ shelf biquad (DaisySP's Biquad is a resonant lowpass only), transposed direct form II.
struct ShelfEq {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Shelf(bool high, float hz, float db) {
    const float A = powf(10.0f, db / 40.0f), w0 = 2.0f * PI_F * hz / sample_rate;
    const float c = cosf(w0), al = sinf(w0) * 0.70710678f, sa = 2.0f * sqrtf(A) * al;
    float nb0, nb1, nb2, na0, na1, na2;
    if (high) {
      nb0 = A * ((A + 1.0f) + (A - 1.0f) * c + sa); nb1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * c); nb2 = A * ((A + 1.0f) + (A - 1.0f) * c - sa);
      na0 = (A + 1.0f) - (A - 1.0f) * c + sa;       na1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * c);       na2 = (A + 1.0f) - (A - 1.0f) * c - sa;
    } else {
      nb0 = A * ((A + 1.0f) - (A - 1.0f) * c + sa); nb1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * c);  nb2 = A * ((A + 1.0f) - (A - 1.0f) * c - sa);
      na0 = (A + 1.0f) + (A - 1.0f) * c + sa;       na1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * c);      na2 = (A + 1.0f) + (A - 1.0f) * c - sa;
    }
    b0 = nb0 / na0; b1 = nb1 / na0; b2 = nb2 / na0; a1 = na1 / na0; a2 = na2 / na0;
  }
  // RBJ 2nd-order Butterworth low cut (high = true) or high cut (high = false)
  void Pass(bool high, float hz) {
    const float w0 = 2.0f * PI_F * hz / sample_rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    const float k = high ? (1.0f + c) * 0.5f : (1.0f - c) * 0.5f;
    b0 = k / na0; b1 = (high ? -2.0f * k : 2.0f * k) / na0; b2 = k / na0;
    a1 = -2.0f * c / na0; a2 = (1.0f - al) / na0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 0a/0b and 7b/7c Conditioning: boost, then ultra-low and ultra-high roll-off
struct Conditioner {
  ShelfEq low_cut, high_cut; float gain = 1.0f;
  void Init(float boost_db, float low_hz, float high_hz) {
    gain = DbToGain(boost_db); low_cut.Pass(true, low_hz); high_cut.Pass(false, high_hz);
  }
  float Process(float x) { return high_cut.Process(low_cut.Process(x * gain)); }
};

// 0c Soft gate: downward expander. Turns noise down gently below the threshold, never a hard mute.
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.02f, close_c = 0.0001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
  }
  void Update() {                                                     // once per block: level -> gain target
    const float level_db = 20.0f * log10f(env + 1e-9f);
    const float under = GATE_THRESHOLD_DB - level_db;
    const float cut_db = under > 0.0f ? fminf(GATE_RANGE_DB, under * (GATE_RATIO - 1.0f)) : 0.0f;
    target = DbToGain(-cut_db);
  }
  float Process(float x) {
    const float ax = fabsf(x);
    env += (ax > env ? env_att : env_rel) * (ax - env);               // average-level detector
    gain += (target > gain ? open_c : close_c) * (target - gain);     // fast open, gentle close
    return x * gain;
  }
};

// 1 Input history: every tap and the predelay read from here
struct InputHistory {
  Ring ring;
  void Init() { ring.Init(hist_mem, HIST_LEN); }
  void Process(float x) { ring.Write(x); if (ring.w == 1) hist_mem[HIST_LEN] = x; }   // guard copy of sample 0
};

// 2 Early taps: the measured echo pattern, stretched by Size and pushed back by Predelay
//   Only taps at least EARLY_TAP_MIN_GAIN loud are run (picked once in setup, kept in time order).
Tap taps_on[NUM_TAPS]; int taps_on_n = 0;
void PickTaps() {
  taps_on_n = 0;
  for (int t = 0; t < NUM_TAPS; t++) if (fabsf(TAPS[t].gain) >= EARLY_TAP_MIN_GAIN) taps_on[taps_on_n++] = TAPS[t];
}
//   Runs once per block, tap by tap (the history for the whole block is written first). Same math and
//   the same summation order as one sample at a time, but each tap reads one tidy run of memory.
struct EarlyTaps {
  // one tap over the block (used while knobs move, near the buffer wrap, and for leftovers)
  void OneTap(const Ring &h, const float *pre, const float *size, int w0, float *out, int n_smp, int t, bool steady) const {
    const float *buf = h.buf; const int mask = h.mask;
    const float g = taps_on[t].gain, tp = taps_on[t].pos;
    if (steady) {
      const float d = pre[0] + tp * size[0];
      const int i = (int)d; const float f = d - (float)i;
      int r = w0 - i;
      for (int n = 0; n < n_smp; n++, r++) {
        const float a = buf[r & mask], b = buf[(r - 1) & mask];
        out[n] += g * (a + f * (b - a));
      }
    } else {
      for (int n = 0; n < n_smp; n++) {
        const float d = pre[n] + tp * size[n];
        const int i = (int)d; const float f = d - (float)i;
        const int r = w0 + n - i;
        const float a = buf[r & mask], b = buf[(r - 1) & mask];
        out[n] += g * (a + f * (b - a));
      }
    }
  }
  // pre[n], size[n]: per-sample predelay and size; w0 = history write index before this block's first sample
  void ProcessBlock(const Ring &h, const float *pre, const float *size, int w0, float *out, int n_smp) const {
    const float *buf = h.buf; const int mask = h.mask;
    for (int n = 0; n < n_smp; n++) out[n] = 0.0f;
    const bool steady = pre[0] == pre[n_smp - 1] && size[0] == size[n_smp - 1];
    int t = 0;
    if (steady) {
      // 4 taps per pass (the per-sample sum still adds them in tap order, so the result is identical)
      for (; t + 4 <= taps_on_n; t += 4) {
        const float *p[4]; float g[4], f[4]; bool ok = true;
        for (int k = 0; k < 4; k++) {
          const float d = pre[0] + taps_on[t + k].pos * size[0];
          const int i = (int)d; f[k] = d - (float)i; g[k] = taps_on[t + k].gain;
          const int start = (w0 - i - 1) & mask;
          ok = ok && (start + n_smp < mask);
          p[k] = buf + start;
        }
        if (!ok) { for (int k = 0; k < 4; k++) OneTap(h, pre, size, w0, out, n_smp, t + k, true); continue; }
        float b0 = p[0][0], b1 = p[1][0], b2 = p[2][0], b3 = p[3][0];
        for (int n = 0; n < n_smp; n++) {
          const float a0 = p[0][n + 1], a1 = p[1][n + 1], a2 = p[2][n + 1], a3 = p[3][n + 1];
          float acc = out[n];
          acc += g[0] * (a0 + f[0] * (b0 - a0));
          acc += g[1] * (a1 + f[1] * (b1 - a1));
          acc += g[2] * (a2 + f[2] * (b2 - a2));
          acc += g[3] * (a3 + f[3] * (b3 - a3));
          out[n] = acc;
          b0 = a0; b1 = a1; b2 = a2; b3 = a3;
        }
      }
    }
    if (!steady) {
      // knobs moving: each tap's read point slides along a straight line across the block (the glides
      // are smooth enough that this matches the exact per-sample path to ~0.02 samples). Read points are
      // 16.16 fixed point: the history is exactly 65536 samples long, so the top 16 bits wrap by
      // themselves, and the guard sample after the end (hist_mem[HIST_LEN]) covers the last pair.
      const float inv = 1.0f / (float)(n_smp - 1);
      for (; t + 4 <= taps_on_n; t += 4) {
        uint32_t q[4], st[4]; float g[4];
        for (int k = 0; k < 4; k++) {
          const float tp = taps_on[t + k].pos;
          const float d0 = pre[0] + tp * size[0], d1 = pre[n_smp - 1] + tp * size[n_smp - 1];
          const int i0 = (int)d0; const float f0 = d0 - (float)i0;
          q[k] = ((uint32_t)(w0 - i0) << 16) - (uint32_t)(f0 * 65536.0f);        // read point w0 - d0
          st[k] = (uint32_t)(int32_t)((1.0f - (d1 - d0) * inv) * 65536.0f);     // moves 1 - delay change per sample
          g[k] = taps_on[t + k].gain;
        }
        uint32_t q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
        const float k16 = 1.0f / 65536.0f;
        for (int n = 0; n < n_smp; n++) {
          float acc = out[n];
          { const float *r = buf + (q0 >> 16); const float fr = (float)(q0 & 0xFFFFu) * k16; acc += g[0] * (r[0] + fr * (r[1] - r[0])); q0 += st[0]; }
          { const float *r = buf + (q1 >> 16); const float fr = (float)(q1 & 0xFFFFu) * k16; acc += g[1] * (r[0] + fr * (r[1] - r[0])); q1 += st[1]; }
          { const float *r = buf + (q2 >> 16); const float fr = (float)(q2 & 0xFFFFu) * k16; acc += g[2] * (r[0] + fr * (r[1] - r[0])); q2 += st[2]; }
          { const float *r = buf + (q3 >> 16); const float fr = (float)(q3 & 0xFFFFu) * k16; acc += g[3] * (r[0] + fr * (r[1] - r[0])); q3 += st[3]; }
          out[n] = acc;
        }
      }
    }
    for (; t < taps_on_n; t++) OneTap(h, pre, size, w0, out, n_smp, t, steady);
  }
};

// 3 Reflection filter: gives every tap the measured reflection shape
struct ReflectionFilter {
  float z[2 * KERNEL_LEN] = {0}; int w = 0;   // each sample stored twice, so the last 9 are always in a row
  float Process(float x) {
    w = (w == 0) ? KERNEL_LEN - 1 : w - 1;
    z[w] = x; z[w + KERNEL_LEN] = x;
    const float *p = z + w;                   // p[0] = newest ... p[8] = oldest
    float y = 0.0f;
    for (int i = 0; i < KERNEL_LEN; i++) y += KERNEL[i] * p[i];
    return y;
  }
};

// allpass coefficient (1 - fr) / (1 + fr) as a cubic for fr in 0.1..1.1 (no divide; any value is still an allpass)
const float AP_C0 = 0.982104f, AP_C1 = -1.78806864f, AP_C2 = 1.14840994f, AP_C3 = -0.34188208f;

// 4 FDN: 8 lines, Hadamard mix, decay filter per line, slow modulation.
//   Every MOD_STEP samples the LFOs step and each line gets a new target read position; between
//   steps the read position glides sample by sample, so Size moves stay smooth. Reads use allpass
//   interpolation, which keeps the top end of the tail.
//   The 8 lines share one write position.
struct Fdn {
  float *buf[LINES]; int w = 0;
  const int *base_len = nullptr;
  float len[LINES], fa[LINES], fb[LINES], lp[LINES], ap[LINES], dcur[LINES], dd[LINES];
  float lfo_c[LINES], lfo_s[LINES], rot_c[LINES], rot_s[LINES];
  float decay_lo = 1.0f, decay_hi = 1.0f;
  float set_size = -1.0f, set_x = -1.0f;

  void Init(int which, const int *lens, float lo_s, float hi_s) {
    base_len = lens; decay_lo = lo_s; decay_hi = hi_s; w = 0;
    for (int i = 0; i < LINES; i++) {
      buf[i] = line_mem[which][i]; memset(buf[i], 0, sizeof(float) * (LINE_LEN + 3));
      len[i] = (float)lens[i]; lp[i] = ap[i] = 0.0f; dcur[i] = len[i] - 2.0f; dd[i] = 0.0f;
      const float ph = 0.785f * (float)i, wr = 2.0f * PI_F * (MOD_RATE_HZ + MOD_RATE_STEP_HZ * (float)i) * (float)MOD_STEP / sample_rate;
      lfo_c[i] = cosf(ph); lfo_s[i] = sinf(ph); rot_c[i] = cosf(wr); rot_s[i] = sinf(wr);
    }
  }
  // Recompute line lengths and decay filters (every 16 samples, only when something moved)
  //   coefs = false: lengths only (cheap); the decay filters are refreshed on the calls with coefs = true
  void Update(float size, float decay_x, bool coefs) {
    if (fabsf(size - set_size) < 1e-5f && fabsf(decay_x - set_x) < 1e-4f) return;
    for (int i = 0; i < LINES; i++) len[i] = (float)base_len[i] * size;
    if (!coefs) return;
    set_size = size; set_x = decay_x;
    for (int i = 0; i < LINES; i++) {
      const float g_lo = FastPow10(-3.0f * len[i] / (sample_rate * decay_lo * decay_x));
      const float g_hi = FastPow10(-3.0f * len[i] / (sample_rate * decay_hi * decay_x));
      fa[i] = (g_lo - g_hi) / (g_lo + g_hi);   // one-pole: DC gain g_lo, top-end gain g_hi
      fb[i] = g_lo * (1.0f - fa[i]);
    }
  }
  // Every MOD_STEP samples: step the LFOs and set each line's glide to its new read position
  void Modulate(float depth_smp, const float *nudge) {   // nudge: extra delay per line in samples (Ouija)
    for (int i = 0; i < LINES; i++) {
      const float c = lfo_c[i] * rot_c[i] - lfo_s[i] * rot_s[i];
      lfo_s[i] = lfo_s[i] * rot_c[i] + lfo_c[i] * rot_s[i]; lfo_c[i] = c;
      const float k = 1.5f - 0.5f * (lfo_c[i] * lfo_c[i] + lfo_s[i] * lfo_s[i]);   // stay on the unit circle
      lfo_c[i] *= k; lfo_s[i] *= k;
      const float d = len[i] - 2.0f - depth_smp * 0.5f * (1.0f + lfo_s[i]) + nudge[i];
      dd[i] = (d - dcur[i]) * (1.0f / (float)MOD_STEP);
    }
  }
  // freeze: 0 = normal decay, 1 = frozen (no damping, loop gain FREEZE_GAIN); glides in between
  float Process(float x, float freeze) {
    const bool frozen_none = freeze == 0.0f;
    const int mask = LINE_LEN - 1;
    float o[LINES];
    for (int i = 0; i < LINES; i++) {
      const float *b = buf[i];
      dcur[i] += dd[i];
      int n = (int)dcur[i]; float fr = dcur[i] - (float)n;
      if (fr < 0.1f) { fr += 1.0f; n -= 1; }                  // keeps the allpass coefficient well behaved
      const float a = AP_C0 + fr * (AP_C1 + fr * (AP_C2 + fr * AP_C3));   // ~ (1 - fr) / (1 + fr), no divide
      const float *q = b + ((w - 2 - n) & mask);              // q[0] = delay n + 1, q[1] = delay n (guard copy covers the wrap)
      const float v = a * q[1] + q[0] - a * ap[i];            // allpass interpolation: no top-end loss
      ap[i] = v;
      if (frozen_none) lp[i] = fb[i] * v + fa[i] * lp[i];   // decay filter (no freeze: skip the blend)
      else {
        const float a_eff = fa[i] * (1.0f - freeze), b_eff = fb[i] + (FREEZE_GAIN - fb[i]) * freeze;
        lp[i] = b_eff * v + a_eff * lp[i];
      }
      o[i] = lp[i];
    }
    float y = 0.0f;
    for (int i = 0; i < LINES; i++) y += (((i >> 1) & 1) ? -o[i] : o[i]);
    // fast Hadamard mix, written out (same butterflies, same order as the 3-stage loop)
    #define BFLY(a, b) { const float p = o[a], q = o[b]; o[a] = p + q; o[b] = p - q; }
    BFLY(0, 1) BFLY(2, 3) BFLY(4, 5) BFLY(6, 7)
    BFLY(0, 2) BFLY(1, 3) BFLY(4, 6) BFLY(5, 7)
    BFLY(0, 4) BFLY(1, 5) BFLY(2, 6) BFLY(3, 7)
    #undef BFLY
    const float s = 0.35355339f;                            // 1/sqrt(8): lossless mix
    for (int i = 0; i < LINES; i++) {
      const float v = o[i] * s + ((i & 1) ? -x : x);
      buf[i][w] = v;
      if (w < 3) buf[i][w + LINE_LEN] = v;                    // guard copy past the end, so reads never wrap mid-run
    }
    w = (w + 1) & mask;
    return y * s;
  }
};

// 5 Network EQ: level + low shelf + high shelf (fitted to the IR)
struct FdnEq {
  ShelfEq low, high; float level = 1.0f;
  void Init(float level_db, float low_hz, float low_db, float high_hz, float high_db) {
    level = DbToGain(level_db); low.Shelf(false, low_hz, low_db); high.Shelf(true, high_hz, high_db);
  }
  float Process(float x) { return high.Process(low.Process(x * level)); }
};

// 6 Tone: fixed split at TONE_SHELF_HZ, only the top band's gain moves (click-free while turning)
struct ToneTilt {
  float hp_coef = 0.3f, lp = 0.0f, gain = 1.0f, target = 1.0f, glide = 0.002f;
  void Init() { hp_coef = 1.0f - expf(-2.0f * PI_F * TONE_SHELF_HZ / sample_rate); glide = CoefFromMs(KNOB_GLIDE_MS, sample_rate); }
  void SetDb(float db) { target = DbToGain(db); }
  float Process(float x) {
    fonepole(gain, target, glide);
    lp += hp_coef * (x - lp);                 // low band
    return lp + gain * (x - lp);              // low + gain * high = first-order shelf
  }
};

// 8 Output limiter: smooth gain riding, no waveshaping. Long sustained notes into a 15-25 s
//   reverb build up past full scale (the IR does this too); this keeps them from clipping.
struct OutputLimiter {
  float look[64] = {0}; int w = 0, delay = 48;
  float ceiling = 1.0f, env = 0.0f, gain = 1.0f, rel = 0.0001f, att = 0.1f;
  void Init() {
    ceiling = DbToGain(LIMIT_DBFS);
    delay = (int)(LIMIT_LOOKAHEAD_MS * 0.001f * sample_rate);
    if (delay > 63) delay = 63;
    if (delay < 1) delay = 1;
    rel = 1.0f - expf(-1.0f / (LIMIT_RELEASE_MS * 0.001f * sample_rate));
    att = 1.0f - expf(-5.0f / (float)delay);                   // gain is ~99% down by the time the peak leaves the delay
  }
  float Process(float x) {
    look[w] = x;
    const float delayed = look[(w - delay) & 63];
    w = (w + 1) & 63;
    const float ax = fabsf(x);
    env = ax > env ? ax : env + rel * (ax - env);              // peak follower on the incoming signal
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);     // fast down, slow up
    const float y = delayed * gain;
    return fmaxf(-1.0f, fminf(1.0f, y));                       // last-resort clamp (codec limit)
  }
};

// 10 Feedback bus: two-pole low cut, high cut, gain-riding limiter
struct FeedbackBus {
  float a_hp = 0.98f, c_lp = 0.5f, x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f, lp = 0.0f;
  float ceiling = 0.2f, env = 0.0f, gain = 1.0f, rel = 0.0001f, att = 0.02f;
  void Init() {
    a_hp = 1.0f / (1.0f + 2.0f * PI_F * FB_LOWCUT_HZ / sample_rate);
    c_lp = 1.0f - expf(-2.0f * PI_F * FB_HICUT_HZ / sample_rate);
    ceiling = DbToGain(FB_CEILING_DB);
    rel = 1.0f - expf(-1.0f / (FB_RELEASE_MS * 0.001f * sample_rate));
    att = 1.0f - expf(-1.0f / (0.001f * sample_rate));                 // 1 ms down
  }
  float Process(float x) {
    y1 = a_hp * (y1 + x - x1); x1 = x;                                 // low cut, pole 1
    y2 = a_hp * (y2 + y1 - x2); x2 = y1;                               // low cut, pole 2
    lp += c_lp * (y2 - lp);                                            // high cut
    const float ax = fabsf(lp);
    env = ax > env ? ax : env + rel * (ax - env);
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);
    return lp * gain;
  }
};

// 11 Grain cloud: up to 8 overlapping grains read from a 0.68 s buffer, each with a smooth window
struct Grain { bool on = false; float d = 0.0f, rate = 1.0f, pos = 0.0f, len = 1.0f; };
struct GrainCloud {
  Ring ring; Grain g[GRAIN_VOICES]; ShelfEq lowpass;
  float timer = 0.0f, norm = 1.0f, lean = 0.0f; uint32_t rng = 22222u; int flip = 0;   // lean: Ouija YES (+) / NO (-)
  void Init() { ring.Init(grain_mem, GRAIN_LEN); norm = 1.0f / sqrtf(GRAIN_OVERLAP * 0.533f); lowpass.Pass(false, CLOUD_LOWPASS_HZ); }
  float Rand() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (float)(rng & 0xFFFFFFu) / 16777216.0f; }
  void Spawn(int mode, float len) {
    int v = -1;
    for (int k = 0; k < GRAIN_VOICES; k++) if (!g[k].on) { v = k; break; }
    if (v < 0) return;
    float rate = PITCH_RATIO[mode][flip]; flip ^= 1;
    if (mode == 0) rate *= powf(2.0f, (2.0f * Rand() - 1.0f) * GRAIN_DETUNE_CENTS / 1200.0f);
    if (lean != 0.0f && Rand() < fabsf(lean) * OUIJA_GRAIN_LEAN) {    // Ouija: YES turns grains forward, NO backward
      if (lean > 0.0f) rate = fabsf(rate);
      else rate = -fminf(fabsf(rate), 1.0f);                           // reversed grains at most real speed (buffer room)
    }
    // start far enough back that a faster-than-real-time grain never overtakes the write head
    float d0 = 4.0f + fmaxf(0.0f, (rate - 1.0f) * len) + Rand() * GRAIN_SPREAD_MS * 0.001f * sample_rate;
    const float d_end = d0 + fmaxf(0.0f, (1.0f - rate) * len);
    const float d_max = (float)(GRAIN_LEN - 8);
    if (d_end > d_max) d0 -= d_end - d_max;                           // keep slow/reverse grains inside the buffer
    g[v].on = true; g[v].d = d0; g[v].rate = rate; g[v].pos = 0.0f; g[v].len = len;
  }
  // run = false: only keep recording (so the buffer is ready), no grains (saves CPU while Cloud is off)
  float Process(float x, int mode, float size, bool run) {
    ring.Write(x);
    if (!run) return 0.0f;
    const float len = GRAIN_MS * 0.001f * sample_rate * size;
    timer -= 1.0f;
    if (timer <= 0.0f) { timer += len / GRAIN_OVERLAP; Spawn(mode, len); }
    float y = 0.0f;
    for (int k = 0; k < GRAIN_VOICES; k++) {
      Grain &gr = g[k];
      if (!gr.on) continue;
      const float p = gr.pos / gr.len;
      y += 4.0f * p * (1.0f - p) * ring.Read(gr.d);                     // parabolic window: 0 at both ends
      gr.d += 1.0f - gr.rate; gr.pos += 1.0f;
      if (gr.pos >= gr.len) gr.on = false;
    }
    return lowpass.Process(y * norm);              // octave-up grains double the top end: cut the fizz
  }
};

// 12 Ouija board: the guitar pushes a planchette over the board; characters it touches nudge the reverb.
//   Board is 0..1 both ways (y = 1 at the top). Letters sit in two arcs like a real board, YES and NO in
//   the top corners. Each letter owns one line in each network. Worked out every MOD_STEP samples.
const int OUIJA_CHARS = 28;                      // 0..25 = A..Z, 26 = YES, 27 = NO
struct Ouija {
  float cx[OUIJA_CHARS], cy[OUIJA_CHARS];
  float lp = 0.0f, env_lo = 0.0f, env_hi = 0.0f, split = 0.1f, env_c = 0.001f;   // listening (every sample)
  float px = 0.5f, py = 0.3f, vx = 0.0f, vy = 0.0f, wx = 0.5f, wy = 0.4f;          // planchette + idle target
  float letter[26] = {0}, nudge[3][LINES] = {{0}}, lean = 0.0f;
  float dt = 0.0003f, k_pull = 6.0f, k_fric = 3.0f, fade_c = 0.999f, glide_c = 0.01f, lean_c = 0.999f, nudge_smp = 12.0f;
  int on_char = -1, wander = 0; uint32_t rng = 777u; bool flick = false, idle = true;   // idle: off and fully faded

  void Init(float rate) {
    for (int k = 0; k < 13; k++) {               // A..M top arc, N..Z lower arc
      const float x = 0.1f + 0.8f * (float)k / 12.0f, arc = 0.1f * sinf(PI_F * x);
      cx[k] = x;      cy[k] = 0.62f + arc;
      cx[k + 13] = x; cy[k + 13] = 0.40f + arc;
    }
    cx[26] = 0.1f; cy[26] = 0.93f; cx[27] = 0.9f; cy[27] = 0.93f;
    split = 1.0f - expf(-2.0f * PI_F * OUIJA_BRIGHT_SPLIT_HZ / rate);
    env_c = 1.0f - expf(-1.0f / (0.05f * rate));                       // 50 ms level followers
    dt = (float)MOD_STEP / rate;
    const float w = 2.0f * PI_F * OUIJA_PULL_HZ; k_pull = w * w; k_fric = 2.0f * OUIJA_FRICTION * w;
    fade_c = expf(-dt / (OUIJA_FADE_MS * 0.001f));
    glide_c = 1.0f - expf(-dt / (OUIJA_GLIDE_MS * 0.001f));
    lean_c = expf(-dt / (OUIJA_LEAN_FADE_MS * 0.001f));
    nudge_smp = OUIJA_NUDGE_MS * 0.001f * rate;
  }
  float Rand() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (float)(rng & 0xFFFFFFu) / 16777216.0f; }
  // every sample (only while on): a dark and a bright level follower
  void Listen(float x) {
    lp += split * (x - lp);
    env_lo += env_c * (fabsf(lp) - env_lo);
    env_hi += env_c * (fabsf(x - lp) - env_hi);
  }
  // every MOD_STEP samples. hold = true: freeze where it is (used while Size/Predelay glide, to save CPU)
  void Step(bool on, bool hold) {
    flick = false;
    if (hold) return;
    if (!on && idle) return;                     // switched off and nothing left to fade: costs nothing
    if (on) {
      // where the playing pushes: brightness -> x, level -> y. Quiet: drift toward a slowly wandering spot
      const float level = env_lo + env_hi;
      const float level_db = 20.0f * log10f(level + 1e-9f);
      float tx, ty, pull = k_pull;
      if (level_db > OUIJA_LEVEL_MIN_DB) {
        tx = (env_hi / (level + 1e-9f) - OUIJA_BRIGHT_MIN) / (OUIJA_BRIGHT_MAX - OUIJA_BRIGHT_MIN);
        ty = (level_db - OUIJA_LEVEL_MIN_DB) / (OUIJA_LEVEL_MAX_DB - OUIJA_LEVEL_MIN_DB);
      } else {
        if (--wander <= 0) { wander = (int)((1.5f + 2.0f * Rand()) / dt); wx = 0.1f + 0.8f * Rand(); wy = 0.35f + 0.4f * Rand(); }
        tx = wx; ty = wy; pull = k_pull * 0.15f;                       // nobody's pushing... it moves anyway
      }
      tx = fminf(1.0f, fmaxf(0.0f, tx)); ty = fminf(1.0f, fmaxf(0.0f, ty));
      vx += ((tx - px) * pull - vx * k_fric) * dt; vy += ((ty - py) * pull - vy * k_fric) * dt;
      px = fminf(1.0f, fmaxf(0.0f, px + vx * dt)); py = fminf(1.0f, fmaxf(0.0f, py + vy * dt));
      // which character is under the planchette
      int hit = -1; float best = OUIJA_HIT_SIZE * OUIJA_HIT_SIZE;
      for (int k = 0; k < OUIJA_CHARS; k++) {
        const float dx = px - cx[k], dy = py - cy[k], d2 = dx * dx + dy * dy;
        if (d2 < best) { best = d2; hit = k; }
      }
      if (hit != on_char && hit >= 0 && hit < 26) { letter[hit] = fmaxf(letter[hit], 0.6f); flick = true; }   // passing touch
      if (hit >= 0 && hit < 26) letter[hit] = fminf(1.0f, letter[hit] + dt * 0.5f);                          // lingering
      if (hit == 26) lean += (1.0f - lean) * 0.01f;                                                          // YES
      if (hit == 27) lean += (-1.0f - lean) * 0.01f;                                                         // NO
      on_char = hit;
    }
    // fade everything; lines glide toward their nudge (so switching off glides back too)
    lean *= lean_c; if (fabsf(lean) < 1e-4f) lean = 0.0f;
    float target[3][LINES] = {{0}};
    for (int k = 0; k < 26; k++) {
      letter[k] *= fade_c;
      if (letter[k] < 1e-4f) { letter[k] = 0.0f; continue; }
      const float a = letter[k] * nudge_smp;
      target[0][(k * 3) % LINES] += a; target[1][(k * 5 + 1) % LINES] -= a; target[2][(k * 7 + 2) % LINES] += a;
    }
    for (int n = 0; n < 3; n++)
      for (int i = 0; i < LINES; i++) {
        const float t = fminf(nudge_smp, fmaxf(-nudge_smp, target[n][i]));
        nudge[n][i] += glide_c * (t - nudge[n][i]);
      }
    if (!on) {                                   // fully faded? then park at exactly zero
      bool quiet = lean == 0.0f;
      for (int k = 0; k < 26 && quiet; k++) quiet = letter[k] == 0.0f;
      for (int n = 0; n < 3 && quiet; n++) for (int i = 0; i < LINES; i++) quiet = quiet && fabsf(nudge[n][i]) < 1e-3f;
      if (quiet) { memset(nudge, 0, sizeof(nudge)); on_char = -1; idle = true; }
    } else idle = false;
  }
};

// 9 Bypass crossfade between dry and effect
struct Bypass {
  float mix = 1.0f, coef = 0.002f;
  void Init() { coef = CoefFromMs(BYPASS_FADE_MS, sample_rate); }
  float Process(float dry, float wet, bool on) { fonepole(mix, on ? 1.0f : 0.0f, coef); return dry + mix * (wet - dry); }
};

InputHistory history;
EarlyTaps early_taps;
ReflectionFilter reflection;
Ring er_hist;
Fdn bloom, body, tail;
FdnEq bloom_eq, body_eq, tail_eq;
ToneTilt tone_tilt;
OutputLimiter limiter;
Conditioner in_cond, out_cond;
SoftGate gate;
Bypass bypass;
FeedbackBus fb_bus;
GrainCloud cloud;
Ouija ouija;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
DaisyHardware hw;
Switch footswitch_1, footswitch_2, switch_1, switch_2, switch_3, switch_4;
volatile float knob_mix = 0.5f, knob_decay = 0.5f, knob_size = 0.5f, knob_tone = 0.5f, knob_early = 0.5f, knob_pre = 0.0f;
volatile bool effect_on = true, frozen = false, infinite = false;
volatile int pitch_mode = 0;
volatile bool scroll_new = false;      // set by the scroll switch, picked up by loop() to flash LED_2
volatile bool ouija_flick = false;     // set when the planchette crosses a letter, picked up by loop() to flick LED_1

// noon = 1x; geometric so each side feels even
float Around1(float k, float lo_x, float hi_x) { return k < 0.5f ? powf(lo_x, 1.0f - 2.0f * k) : powf(hi_x, 2.0f * k - 1.0f); }
float DryTarget(float k)      { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)      { return k < 0.5f ? 2.0f * k : 1.0f; }
float DecayTarget(float k)    { return Around1(k, DECAY_MIN_X, DECAY_MAX_X); }
float SizeTarget(float k)     { return Around1(k, SIZE_MIN_X, SIZE_MAX_X); }
float ToneTargetDb(float k)   { return (2.0f * k - 1.0f) * TONE_RANGE_DB; }
float CloudTarget(float k)    { return powf(k, CLOUD_CURVE); }
float EarlyTarget(float k)    { return k < 0.5f ? 2.0f * k : 1.0f + (EARLY_MAX_GAIN - 1.0f) * (2.0f * k - 1.0f); }
float PredelayTarget(float k) { return k * PREDELAY_MAX_MS * 0.001f * sample_rate; }   // samples

// smoothed values (callback only)
float dry_g = 1.0f, wet_g = 1.0f, early_g = 1.0f, size_x = 1.0f, decay_x = 1.0f, pre_smp = 0.0f;
float mod_smp = 0.0f, fdn_in = 1.0f, freeze_amt = 0.0f, cloud_g = 0.0f, shimmer_g = 0.0f, inf_g = 0.0f, late_prev = 0.0f;
float c_inf = 0.0001f;
int fdn_rr = 0;
bool combo = false, sw3_last = false; int boot_blocks = 0, sw3_count = 0;
float blk_dry[64], blk_pre[64], blk_size[64], blk_taps[64];   // per-block scratch (block <= 64)
float c_knob = 0.01f, c_size = 0.001f, c_block = 0.05f, c_freeze = 0.001f, c_mod = 0.0001f;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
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

// Footswitches act on release: FS1 alone = bypass, FS2 alone = freeze, both together = Infinite
void StompUpdate() {
  const bool p1 = footswitch_1.Pressed(), p2 = footswitch_2.Pressed();
  if (p1 && p2) combo = true;
  const bool r1 = footswitch_1.FallingEdge(), r2 = footswitch_2.FallingEdge();
  if (!r1 && !r2) return;
  if (combo) {
    if (!p1 && !p2) { infinite = !infinite; frozen = false; combo = false; }
    return;
  }
  if (r1) effect_on = !effect_on;
  if (r2) { if (infinite) infinite = false; else frozen = !frozen; }
}

// SWITCH_3 scroll: any change of position steps the pitch mode (ignored while booting).
//   The new position has to hold for SCROLL_DEBOUNCE_MS before it counts, both ways, so contact
//   bounce or a short glitch can't step twice (the plain Switch debounce is quick to let go).
void ScrollUpdate() {
  const bool s3 = digitalRead(PIN_SWITCH_3) == LOW;                 // ON = closed to ground
  if (boot_blocks < 50) { boot_blocks++; sw3_last = s3; return; }
  if (s3 == sw3_last) { sw3_count = 0; return; }
  if (++sw3_count < SCROLL_DEBOUNCE_MS) return;
  sw3_count = 0; sw3_last = s3; pitch_mode = (pitch_mode + 1) % PITCH_MODES; scroll_new = true;
}

void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  footswitch_1.Debounce(); footswitch_2.Debounce();
  switch_1.Debounce(); switch_2.Debounce(); switch_3.Debounce(); switch_4.Debounce();
  StompUpdate();
  ScrollUpdate();

  // block-rate control updates
  fonepole(decay_x, DecayTarget(knob_decay), c_block);
  tone_tilt.SetDb(ToneTargetDb(knob_tone));
  const bool cloud_on = switch_2.Pressed(), shimmer = cloud_on && switch_4.Pressed();
  const int mode = pitch_mode;
  const float dry_t = DryTarget(knob_mix), wet_t = WetTarget(knob_mix);
  const float early_t = cloud_on ? 1.0f : EarlyTarget(knob_early);
  const float cloud_t = cloud_on ? CloudTarget(knob_early) : 0.0f;
  const float shimmer_t = shimmer ? CloudTarget(knob_early) * SHIMMER_FB_MAX : 0.0f;
  const float inf_t = infinite ? INFINITE_FB : 0.0f;
  const float size_t_ = SizeTarget(knob_size), pre_t = PredelayTarget(knob_pre);
  const bool ouija_on = switch_1.Pressed();
  const float mod_t = (ouija_on ? DRIFT_DEPTH_MS : MOD_DEPTH_MS) * 0.001f * sample_rate;
  const bool fz = frozen && !infinite;
  const float smp_per_ms = sample_rate * 0.001f;
  gate.Update();

  // 0-2 first pass: conditioning, gate, history, and the size/predelay glides, then all early taps at once
  const int n_blk = (int)size;
  const int w0 = history.ring.w;
  float sx = size_x, ps = pre_smp;
  for (int i = 0; i < n_blk; i++) {
    fonepole(sx, size_t_, c_size); fonepole(ps, pre_t, c_size);
    blk_size[i] = sx; blk_pre[i] = ps;
    blk_dry[i] = gate.Process(in_cond.Process(in[0][i]));                   // 0a, 0b, 0c
    history.Process(blk_dry[i]);                                            // 1
  }
  early_taps.ProcessBlock(history.ring, blk_pre, blk_size, w0, blk_taps, n_blk);   // 2
  const bool gliding = blk_pre[0] != blk_pre[n_blk - 1] || blk_size[0] != blk_size[n_blk - 1];   // Size/Predelay moving: the costly case

  for (size_t i = 0; i < size; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob); fonepole(early_g, early_t, c_knob);
    size_x = blk_size[i]; pre_smp = blk_pre[i];
    fonepole(mod_smp, mod_t, c_mod); fonepole(fdn_in, fz ? 0.0f : 1.0f, c_freeze); freeze_amt = 1.0f - fdn_in;
    fonepole(cloud_g, cloud_t, c_knob); fonepole(shimmer_g, shimmer_t, c_knob); fonepole(inf_g, inf_t, c_inf);
    if ((i & (MOD_STEP - 1)) == 0) {
      const int rr = fdn_rr; fdn_rr = (fdn_rr + 1) % 3;                // decay filters: one network per step
      bloom.Update(size_x, decay_x, rr == 0); body.Update(size_x, decay_x, rr == 1); tail.Update(size_x, decay_x, rr == 2);
      ouija.Step(ouija_on, gliding);                                        // 12 (holds still while Size/Predelay glide)
      if (ouija.flick) ouija_flick = true;
      cloud.lean = ouija.lean;
      bloom.Modulate(mod_smp, ouija.nudge[0]); body.Modulate(mod_smp, ouija.nudge[1]); tail.Modulate(mod_smp, ouija.nudge[2]);
    }

    const float raw = in[0][i];
    const float dry = blk_dry[i];
    if (ouija_on && !gliding) ouija.Listen(dry);
    const float taps = blk_taps[i];
    const float er = reflection.Process(taps);                              // 3
    const float fb = fb_bus.Process(late_prev);                             // 10 (last sample's tail)
    const bool cloud_run = cloud_on || cloud_g > 1e-6f || shimmer_g > 1e-6f;  // skip once fully faded out
    const float grains = cloud.Process(shimmer ? fb : dry, mode, size_x, cloud_run);   // 11
    const float grain_send = grains * (shimmer ? shimmer_g : cloud_g * CLOUD_SEND);
    er_hist.Write((er + grain_send) * fdn_in + inf_g * fb);
    float late = bloom_eq.Process(bloom.Process(er_hist.Read(BLOOM_PREDELAY_MS * smp_per_ms * size_x), freeze_amt))   // 4, 5
               + body_eq.Process(body.Process(er_hist.Read(BODY_PREDELAY_MS * smp_per_ms * size_x), freeze_amt))
               + tail_eq.Process(tail.Process(er_hist.Read(LONG_PREDELAY_MS * smp_per_ms * size_x), freeze_amt));
    late_prev = late;
    const float wet = tone_tilt.Process(early_g * er + late + cloud_g * CLOUD_DIRECT * grains);   // 6
    const float mixed = dry_g * dry + wet_g * wet;                          // 7
    const float shaped = out_cond.Process(mixed);                           // 7b, 7c
    const float safe = limiter.Process(shaped);                             // 8
    out[0][i] = bypass.Process(raw, safe, effect_on);                       // 9 (bypass = untouched input)
    out[1][i] = out[0][i];                                                  // Terrarium is mono
  }  const uint32_t cpu_used = CpuNow() - cpu_t0;
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  hw = DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float block_rate = sample_rate / (float)DAISY.AudioBlockSize();

  footswitch_1.Init(block_rate, true, PIN_FOOTSWITCH_1, INPUT_PULLUP);
  footswitch_2.Init(block_rate, true, PIN_FOOTSWITCH_2, INPUT_PULLUP);
  switch_1.Init(block_rate, true, PIN_SWITCH_1, INPUT_PULLUP);
  switch_2.Init(block_rate, true, PIN_SWITCH_2, INPUT_PULLUP);
  switch_3.Init(block_rate, true, PIN_SWITCH_3, INPUT_PULLUP);
  switch_4.Init(block_rate, true, PIN_SWITCH_4, INPUT_PULLUP);
  if (KNOB_CAL_PRINT || CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                 // flush tiny numbers to zero in the audio interrupt (dying tails stay cheap)
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  pinMode(PIN_LED_1, OUTPUT); pinMode(PIN_LED_2, OUTPUT);

  c_knob = CoefFromMs(KNOB_GLIDE_MS, sample_rate);
  c_size = CoefFromMs(SIZE_GLIDE_MS, sample_rate);
  c_block = CoefFromMs(KNOB_GLIDE_MS, block_rate);
  c_freeze = CoefFromMs(FREEZE_FADE_MS, sample_rate);
  c_mod = CoefFromMs(SIZE_GLIDE_MS, sample_rate);
  c_inf = CoefFromMs(INFINITE_FADE_MS, sample_rate);
  mod_smp = MOD_DEPTH_MS * 0.001f * sample_rate;

  PickTaps();
  history.Init();
  er_hist.Init(er_mem, ER_LEN);
  bloom.Init(0, BLOOM_LENS, BLOOM_DECAY_S, BLOOM_DECAY_HI_S);
  body.Init(1, BODY_LENS, BODY_DECAY_S, BODY_DECAY_HI_S);
  tail.Init(2, LONG_LENS, LONG_DECAY_S, LONG_DECAY_HI_S);
  bloom_eq.Init(BLOOM_LEVEL_DB, BLOOM_LOW_HZ, BLOOM_LOW_DB, BLOOM_HIGH_HZ, BLOOM_HIGH_DB);
  body_eq.Init(BODY_LEVEL_DB, BODY_LOW_HZ, BODY_LOW_DB, BODY_HIGH_HZ, BODY_HIGH_DB);
  tail_eq.Init(LONG_LEVEL_DB, LONG_LOW_HZ, LONG_LOW_DB, LONG_HIGH_HZ, LONG_HIGH_DB);
  tone_tilt.Init();
  limiter.Init();
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  fb_bus.Init();
  cloud.Init();
  ouija.Init(sample_rate);
  bypass.Init();

  DAISY.begin(AudioCallback);
}

// raw pot reading -> 0..1, stretched so full CW really reaches 1.0. Wobble smaller than KNOB_DEADBAND
// is ignored, so a knob you aren't touching holds still and the glides and network updates can rest.
float ReadKnob(uint8_t pin, float last) {
  const float k = fminf(1.0f, (analogRead(pin) / 1023.0f) / KNOB_FULL_SCALE);
  return (fabsf(k - last) > KNOB_DEADBAND || k <= 0.0f || k >= 1.0f) ? k : last;
}

void loop() {
  knob_mix = ReadKnob(PIN_MIX, knob_mix);
  knob_decay = ReadKnob(PIN_DECAY, knob_decay);
  knob_size = ReadKnob(PIN_SIZE, knob_size);
  knob_tone = ReadKnob(PIN_TONE, knob_tone);
  knob_early = ReadKnob(PIN_EARLY, knob_early);
  knob_pre = ReadKnob(PIN_PREDELAY, knob_pre);
  // after a scroll, LED_2 flashes the new pitch mode's number (1 = Smear ... 6 = Reverse)
  static uint32_t flash_t0 = 0; static int flashes = 0;
  if (scroll_new) { scroll_new = false; flashes = pitch_mode + 1; flash_t0 = millis(); }
  static uint32_t flick_t0 = 0;
  if (ouija_flick) { ouija_flick = false; flick_t0 = millis(); }
  bool led1 = effect_on, led2 = frozen;
  if (infinite) {                                   // both LEDs blink together in Infinite
    const bool blink = (millis() / 250) % 2 == 0;
    led1 = blink; led2 = blink;
  }
  if (flashes > 0) {
    const uint32_t t = millis() - flash_t0, period = 2 * SCROLL_FLASH_MS;
    if (t >= period * (uint32_t)flashes + 3 * SCROLL_FLASH_MS) flashes = 0;   // done, plus a short dark gap
    else led2 = t < period * (uint32_t)flashes && t % period < (uint32_t)SCROLL_FLASH_MS;
  }
  if (flick_t0 != 0 && millis() - flick_t0 < (uint32_t)OUIJA_FLICK_MS) led1 = !led1;   // Ouija letter flick
  digitalWrite(PIN_LED_1, led1 ? HIGH : LOW);
  digitalWrite(PIN_LED_2, led2 ? HIGH : LOW);
  static uint32_t last_print = 0;
  if (KNOB_CAL_PRINT && millis() - last_print > 250) {
    last_print = millis();
    const uint8_t pins[6] = {PIN_MIX, PIN_DECAY, PIN_SIZE, PIN_TONE, PIN_EARLY, PIN_PREDELAY};
    for (int k = 0; k < 6; k++) { Serial.print(analogRead(pins[k]) / 1023.0f, 3); Serial.print(k < 5 ? "  " : "\n"); }
  }
  static uint32_t last_cpu = 0;
  if (CPU_PRINT && millis() - last_cpu > 250 && cpu_blocks > 0) {
    last_cpu = millis();
#ifdef DWT
    const float budget = (float)SystemCoreClock * (float)DAISY.AudioBlockSize() / sample_rate;   // cycles per block
#else
    const float budget = 480000.0f;
#endif
    const float avg = 100.0f * (float)cpu_sum / (float)cpu_blocks / budget, peak = 100.0f * (float)cpu_peak / budget;
    cpu_sum = 0; cpu_blocks = 0; cpu_peak = 0;
    Serial.print("CPU avg % "); Serial.print(avg, 1); Serial.print("  peak % "); Serial.print(peak, 1); Serial.print("\n");
  }
  delay(1);
}
