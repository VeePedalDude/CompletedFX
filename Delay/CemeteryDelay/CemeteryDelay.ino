// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// CemeteryDelay - CemeteryVerb's echo pattern and grains, turned into a delay
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// Two delays:
//   MAIN   bold, clean repeats (no smear: whole-sample reads, nothing blurs them). The Busy knob
//          fills each repeat cycle with the cemetery IR's 24 strongest echoes, scaled to the delay
//          time, strongest first: from one clean echo to the cemetery's own rhythm.
//   GRAIN  a delay made of grains. Smear CCW = a clean second delay (grains back to back, in sync);
//          Smear CW = the scattered grain cloud. Pitch modes on the SWITCH_3 scroll.
//   The routing scroll (SWITCH_4) sets how the two feed each other.
//
// CONTROLS
//   KNOB_1 (A1) Mix       CCW dry only - noon = both full - CW wet only
//   KNOB_2 (A2) Time      main delay TIME_MIN_MS..TIME_MAX_MS. Grain delay = Time x GRAIN_TIME_RATIO
//   KNOB_3 (A3) Repeats   feedback (CW = long, never runs away: REPEATS_MAX)
//   KNOB_4 (A4) Busy      CCW one echo per repeat; CW adds the cemetery's echoes, strongest first
//   KNOB_5 (A5) Grain     grain delay level (SWITCH_2 ON)
//   KNOB_6 (A6) Smear     grain delay: CCW tight delay - CW scattered cloud
//   SWITCH_1 (D10)        ON = Ouija: your playing pushes a planchette around a ouija board (brightness =
//                           left/right, picking strength = up/down). Each letter it passes makes its two
//                           echoes in the Busy pattern a little louder for a few seconds; YES leans the
//                           grains forward, NO toward reverse. LED_1 flicks when it crosses a letter.
//   SWITCH_2 (D9)         ON = grain delay on
//   SWITCH_3 (D8)         Pitch SCROLL: every flip steps the grain pitch: Smear (unison) -> Octave up
//                           -> Fifth up -> Octave down -> Octaves (up + down) -> Reverse -> back.
//                           LED_2 flashes the new mode's number (1 = Smear ... 6 = Reverse).
//   SWITCH_4 (D7)         Routing SCROLL: every flip steps how the delays feed each other:
//                           1 Parallel     each delay repeats on its own
//                           2 Main->Grain  main repeats are fed into the grain delay
//                           3 Grain->Main  grain echoes are caught by the main delay
//                           4 Cross        each feeds the other (pitched repeats climb in Octave up)
//                           LED_1 flashes the new routing's number.
//   FOOTSWITCH_1 (D25)    tap = bypass on/off     LED_1 (D22) lit when effect is on
//   FOOTSWITCH_2 (D26)    tap = Freeze on/off     LED_2 (D23) lit when frozen: what's in the delays
//                         loops forever, new playing stays out
//   BOTH footswitches     press together = Infinite on/off (both LEDs blink): repeats never fade and
//                         you keep layering on top (the loop limiter holds the level). Tap FS2 to leave.
//                         (Footswitch actions fire when you let go, so the combo can't misfire.)
//
// SIGNAL FLOW
//   in[0] -> [0 Pre boost + conditioning + soft gate] -> [1 Main delay + Busy taps] -> [3 Wet tone] -> [4 Mix]
//         -> [5 Output conditioning + post boost] -> [6 Output limiter] -> [7 Bypass crossfade] -> out[0]
//   Side paths:  [2 Grain delay] <-> [1] as the routing says; every feedback goes through
//                [8 Loop protection: low cut, high cut, limiter]
//                dry -> [9 Ouija board] -> Busy tap levels and grain direction (SWITCH_1)
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each one says what it does, its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   Real CPU load: set CPU_PRINT = true and watch the USB serial monitor (keep the peak under ~80%).
//   Memory: both delay buffers in SDRAM. Leave the D2 RAM section and the chip's memory setup alone:
//   DaisyDuino keeps the audio DMA buffers there, uncached, and disturbing them garbles the audio.
//   Controls are read directly (not with TerrariumDuino.h) for CemeteryVerb's release-based
//   footswitch combos, scroll switches, LED flash codes and knob calibration.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- 0 Input conditioning ------------------------------------------------------
const float PRE_BOOST_DB      = 0.0f;     // dB. Gain into the pedal (dry and effect). Safe -12..+18
const float POST_BOOST_DB     = 0.0f;     // dB. Gain at the output, before the limiter. Safe -12..+12
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz. Ultra-low roll-off (12 dB/oct): rumble, DC, handling thumps. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz. Ultra-high roll-off (12 dB/oct). Safe 10000..20000
const float GATE_THRESHOLD_DB = -60.0f;   // dBFS. Below this the soft gate turns noise down, so hiss doesn't repeat. Safe -90..-45
const float GATE_RATIO        = 2.0f;     // 2 = every 1 dB under the threshold becomes 2 dB. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB. Most the gate will ever turn down (soft, never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Detector release (it rises in 1 ms). Safe 10..100
const float GATE_OPEN_MS      = 0.1f;     // ms. How fast it opens when you play (it opens on the first loud
                                          // sample, so pick attacks come through whole). Safe 0.05..2
const float GATE_CLOSE_MS     = 150.0f;   // ms. How gently it closes as a note dies. Safe 50..500

// --- 1 Main delay -------------------------------------------------------------------
const float TIME_MIN_MS       = 80.0f;    // ms at KNOB_2 fully CCW. Safe 20..500
const float TIME_MAX_MS       = 2000.0f;  // ms at KNOB_2 fully CW. Safe 500..2600 (buffer limit)
const float TIME_XFADE_MS     = 40.0f;    // ms. A new Time crossfades in this fast (no pitch bend, no click). Safe 10..150
const float REPEATS_MAX       = 0.95f;    // feedback at KNOB_3 fully CW. Keep < 1. Safe 0.5..0.98
const float BUSY_LEVEL        = 0.55f;    // level of the cemetery echoes against the main repeat. Safe 0.2..1
const int   BUSY_TAPS         = 24;       // how many of the cemetery's echoes Busy can bring in. Safe 1..24

// --- 2 Grain delay -------------------------------------------------------------------
const float GRAIN_TIME_RATIO  = 0.75f;    // grain delay time = main Time x this (0.75 = dotted). Safe 0.1..1.25
const float GRAIN_MS          = 120.0f;   // ms. Grain length. Safe 40..250
const float GRAIN_OVERLAP_MAX = 4.0f;     // grains sounding at once at Smear CW (CCW is always 2 = seamless). Safe 2..7
const float GRAIN_SPREAD_MS   = 300.0f;   // ms. How far a grain may wander from the grain delay time at Smear CW. Safe 0..400
const float GRAIN_JITTER      = 0.6f;     // how uneven grain timing gets at Smear CW (0 = even). Safe 0..1
const float GRAIN_DETUNE_CENTS = 8.0f;    // cents. Random detune per grain in Smear mode, at Smear CW. Safe 0..30
const float GRAIN_LOWPASS_HZ  = 6000.0f;  // Hz. 12 dB/oct cut on the grains: tames pitched-up fizz. Safe 2500..12000

// --- 3 Wet tone (the cemetery's colour, from the IR fit, softened) ------------------------
const float WET_LOW_HZ        = 274.0f;   // Hz. Low shelf on the echoes. Safe 80..800
const float WET_LOW_DB        = -4.0f;    // dB. Safe -12..+3
const float WET_HIGH_HZ       = 3743.0f;  // Hz. High shelf on the echoes. Safe 1500..10000
const float WET_HIGH_DB       = -3.5f;    // dB. Safe -12..+3

// --- 6 Output limiter (rides the gain down only near full scale) -------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- 8 Loop protection (every feedback path) ------------------------------------------
const float REPEAT_LOWCUT_HZ  = 60.0f;    // Hz. Low cut per repeat: keeps bass from piling up. Safe 30..200
const float REPEAT_HICUT_HZ   = 9000.0f;  // Hz. High cut per repeat: repeats darken a touch each pass. Safe 4000..16000
const float LOOP_CEILING_DB   = -6.0f;    // dBFS. How loud a building loop may get before it is held. Safe -20..-1
const float LOOP_RELEASE_MS   = 400.0f;   // ms. Safe 50..2000
const float FREEZE_FADE_MS    = 150.0f;   // ms. Glide into / out of Freeze and Infinite. Safe 50..500

// --- 9 Ouija board (SWITCH_1) ------------------------------------------------------------
const float OUIJA_TAP_BOOST   = 0.6f;     // how much louder a touched letter makes its two echoes (0.6 = +60%). Safe 0..1.5
const float OUIJA_FADE_MS     = 3000.0f;  // ms. How long a letter's boost takes to fade. Safe 500..8000
const float OUIJA_PULL_HZ     = 0.4f;     // Hz. How quickly the planchette follows your playing. Safe 0.1..1.5
const float OUIJA_FRICTION    = 0.6f;     // 1 = glides straight in, lower = overshoots and swings. Safe 0.3..1.5
const float OUIJA_HIT_SIZE    = 0.045f;   // how close (board = 0..1) counts as touching a character. Safe 0.02..0.08
const float OUIJA_BRIGHT_SPLIT_HZ = 1200.0f; // Hz. Dark/bright split that steers left/right. Safe 500..3000
const float OUIJA_BRIGHT_MIN  = 0.28f;    // brightness (0..1) at the far left (fitted to guitar test signals). Safe 0..0.5
const float OUIJA_BRIGHT_MAX  = 0.58f;    // brightness at the far right. Safe 0.3..0.9
const float OUIJA_LEVEL_MIN_DB = -48.0f;  // dBFS input level at the bottom of the board. Safe -70..-30
const float OUIJA_LEVEL_MAX_DB = -18.0f;  // dBFS at the top (YES / NO live up there: dig in to reach them). Safe -30..0
const float OUIJA_GRAIN_LEAN  = 0.5f;     // most grains YES/NO will turn around (0..1). Safe 0..1
const float OUIJA_LEAN_FADE_MS = 4000.0f; // ms. How long a YES/NO lean lingers. Safe 1000..10000
const int   OUIJA_FLICK_MS    = 40;       // ms LED_1 blinks when a letter is crossed. Safe 10..150

// --- Knobs and USB readouts ---------------------------------------------------------------
const float KNOB_FULL_SCALE   = 1.0f;     // raw reading (0..1) your pots reach at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  KNOB_CAL_PRINT    = false;    // true: print raw knob readings over USB 4x a second (Tools -> USB support -> CDC),
                                          // turn each knob fully CW and put the highest number in KNOB_FULL_SCALE
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second. Same USB setting
const float KNOB_DEADBAND     = 0.005f;   // ignore pot wobble smaller than this (0..1), so resting knobs stay put. Safe 0..0.01
const int   KNOB_READS        = 16;       // readings averaged per knob (quieter pots). Safe 1..32
const float TIME_HYSTERESIS   = 0.01f;    // Time must move this much (0..1) before the delay time changes, so pot
                                          // noise can never nudge the echoes. Safe 0.005..0.03
const float TIME_SMOOTH_MS    = 30.0f;    // ms of extra smoothing on the Time pot (before the step above). Safe 0..100

// --- Feel -------------------------------------------------------------------------------
const float KNOB_GLIDE_MS     = 20.0f;    // ms. Mix / Repeats / Busy / Grain / Smear follow speed. Safe 5..100
const float BYPASS_FADE_MS    = 10.0f;    // ms crossfade on FOOTSWITCH_1. Safe 2..50
const int   SCROLL_DEBOUNCE_MS = 20;      // ms a scroll switch must sit in its new position before it steps. Safe 5..50
const int   SCROLL_FLASH_MS   = 90;       // ms per LED flash after a scroll (flashes = the new number). Safe 40..250

// =============================================================================
// PINS (PedalPCB Terrarium)
// =============================================================================
const uint8_t PIN_MIX = A1, PIN_TIME = A2, PIN_REPEATS = A3, PIN_BUSY = A4, PIN_GRAIN = A5, PIN_SMEAR = A6;
const uint8_t PIN_SWITCH_1 = D10, PIN_SWITCH_2 = D9, PIN_SWITCH_3 = D8, PIN_SWITCH_4 = D7;
const uint8_t PIN_FOOTSWITCH_1 = D25, PIN_FOOTSWITCH_2 = D26;
const uint8_t PIN_LED_1 = D22, PIN_LED_2 = D23;

// =============================================================================
// MEASURED DATA (from the cemetery IR)
// =============================================================================
// The IR's 24 strongest early echoes, loudest first: {where in the repeat cycle (0..1 = 0..Time), level}.
// (Their times in the IR, 27..595 ms, are stretched or squeezed to the delay time.)
struct BusyTap { float at; float level; };
const int MAX_BUSY = 24;
const BusyTap BUSY[MAX_BUSY] = {
  {0.5512f, -1.000f}, {0.5042f, -0.992f}, {0.4017f, +0.937f}, {0.3374f, +0.907f},
  {0.0451f, -0.880f}, {0.1094f, -0.859f}, {0.0921f, -0.858f}, {0.4486f, +0.843f},
  {0.1563f, -0.838f}, {0.3844f, +0.836f}, {0.6155f, -0.791f}, {0.5685f, -0.711f},
  {0.5981f, +0.624f}, {0.4084f, +0.615f}, {0.6336f, -0.565f}, {0.2033f, +0.548f},
  {0.4313f, -0.546f}, {0.1390f, +0.540f}, {0.1736f, +0.540f}, {0.5283f, -0.537f},
  {0.2206f, +0.527f}, {0.9357f, +0.524f}, {0.5926f, -0.521f}, {0.6395f, -0.520f},
};
// Grain pitch modes (SWITCH_3 scroll). Two ratios per mode: grains alternate between them.
const int PITCH_MODES = 6;
const float PITCH_RATIO[PITCH_MODES][2] = {
  {1.0f, 1.0f},          // Smear (unison; detuned toward Smear CW)
  {2.0f, 2.0f},          // Octave up
  {1.4983f, 1.4983f},    // Fifth up
  {0.5f, 0.5f},          // Octave down
  {2.0f, 0.5f},          // Octaves up + down
  {-1.0f, -1.0f},        // Reverse
};
// Routing (SWITCH_4 scroll) as mix weights, so a change glides instead of jumping:
//   main loop  <- main repeat x MR + grain echo x MG
//   grain line <- your playing x GS + main repeat x GR + its own echo x GF
struct Route { float mr, mg, gs, gr, gf; };
const int ROUTINGS = 4;
const Route ROUTE[ROUTINGS] = {
  {1.0f, 0.0f, 1.0f, 0.0f, 1.0f},   // 1 Parallel
  {1.0f, 0.0f, 0.0f, 1.0f, 0.0f},   // 2 Main -> Grain
  {1.0f, 1.0f, 1.0f, 0.0f, 0.0f},   // 3 Grain -> Main
  {0.0f, 1.0f, 0.0f, 1.0f, 0.0f},   // 4 Cross
};

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int MAIN_LEN  = 131072;  // main delay: 2.73 s (Time max + crossfade room)
const int GRAIN_LEN = 131072;  // grain delay source: 2.73 s (grain time + spread + pitch room)
float DSY_SDRAM_BSS main_mem[MAIN_LEN];
float DSY_SDRAM_BSS grain_mem[GRAIN_LEN];
const int GRAIN_VOICES = 8;
const int CTRL_STEP = 16;      // samples between Ouija updates

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;

// time in ms -> one-pole smoothing coefficient (for fonepole), at a given update rate
float CoefFromMs(float ms, float rate) { return 1.0f / (ms * 0.001f * rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
// xorshift random number in 0..1; each user keeps its own seed
float XorRand(uint32_t &r) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; return (float)(r & 0xFFFFFFu) / 16777216.0f; }

// Circular buffer on a fixed memory block. Delay 0 = the newest sample.
struct Ring {
  float *buf = nullptr; int mask = 0, w = 0;
  void Init(float *mem, int len) { buf = mem; mask = len - 1; w = 0; memset(buf, 0, sizeof(float) * len); }
  void Write(float x) { buf[w] = x; w = (w + 1) & mask; }
  float At(int d) const { return buf[(w - 1 - d) & mask]; }
  float Read(float d) const {                       // linear interpolation (grains only)
    const int i = (int)d; const float f = d - (float)i;
    const float a = At(i), b = At(i + 1);
    return a + f * (b - a);
  }
};

// ShelfEq: RBJ shelf or Butterworth pass biquad, transposed direct form II.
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

// 0 / 5 Conditioning: boost, then ultra-low and ultra-high roll-off
struct Conditioner {
  ShelfEq low_cut, high_cut; float gain = 1.0f;
  void Init(float boost_db, float low_hz, float high_hz) {
    gain = DbToGain(boost_db); low_cut.Pass(true, low_hz); high_cut.Pass(false, high_hz);
  }
  float Process(float x) { return high_cut.Process(low_cut.Process(x * gain)); }
};

// 0 Soft gate: downward expander, so pick and amp hiss don't pile up in long repeats. Never a hard mute.
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.02f, close_c = 0.0001f;
  float open_level = 0.001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
    open_level = DbToGain(GATE_THRESHOLD_DB);
  }
  void Update() {                                                     // once per block: level -> gain target
    const float level_db = 20.0f * log10f(env + 1e-9f);
    const float under = GATE_THRESHOLD_DB - level_db;
    const float cut_db = under > 0.0f ? fminf(GATE_RANGE_DB, under * (GATE_RATIO - 1.0f)) : 0.0f;
    target = DbToGain(-cut_db);
  }
  float Process(float x) {
    const float ax = fabsf(x);
    env += (ax > env ? env_att : env_rel) * (ax - env);
    if (env > open_level) target = 1.0f;                              // open on the first loud sample, not next block
    gain += (target > gain ? open_c : close_c) * (target - gain);
    return x * gain;
  }
};

// 1 Main delay + Busy taps. Reads land on whole samples, so a repeat loses nothing per pass (bold, not
//   smeared). A new Time doesn't slide the read point (that bends pitch and grits): the old and new
//   read points crossfade over TIME_XFADE_MS, and every Busy tap follows along.
struct MainDelay {
  Ring line;
  int t_now = 4800, t_next = 4800; float xf = 0.0f, xf_step = 0.001f; bool fading = false;
  int tap_now[MAX_BUSY], tap_next[MAX_BUSY];
  float tap_gain[MAX_BUSY] = {0}, tap_step[MAX_BUSY] = {0};   // level x Busy fade-in x Ouija boost; ramps per sample
  int n_taps = 0;                                 // taps with any level (strongest first)
  // once per block: each tap ramps sample by sample from its gain now to the new one (no zipper)
  void SetGains(const float *target, int n_smp) {
    n_taps = 0;
    for (int k = 0; k < MAX_BUSY; k++) {
      tap_step[k] = (target[k] - tap_gain[k]) / (float)n_smp;
      if (target[k] != 0.0f || tap_gain[k] != 0.0f) n_taps = k + 1;
    }
  }

  void Init() { line.Init(main_mem, MAIN_LEN); xf_step = 1.0f / (TIME_XFADE_MS * 0.001f * sample_rate); SetTaps(t_now, tap_now); SetTaps(t_now, tap_next); }
  void SetTaps(int t, int *taps) { for (int k = 0; k < MAX_BUSY; k++) taps[k] = 1 + (int)(BUSY[k].at * (float)t); }
  // once per block: a new delay time starts a crossfade (one at a time; the next waits for this one)
  void SetTime(int t) {
    if (fading || t == t_now) return;
    t_next = t; SetTaps(t_next, tap_next); xf = 0.0f; fading = true;
  }
  // reads (before this sample is written): main repeat and the Busy echoes
  void Read(float &repeat, float &busy) {
    for (int k = 0; k < n_taps; k++) tap_gain[k] += tap_step[k];
    float r = line.At(t_now - 1), b = 0.0f;
    for (int k = 0; k < n_taps; k++) b += tap_gain[k] * line.At(tap_now[k] - 1);
    if (fading) {
      float r2 = line.At(t_next - 1), b2 = 0.0f;
      for (int k = 0; k < n_taps; k++) b2 += tap_gain[k] * line.At(tap_next[k] - 1);
      const float c = xf * xf * (3.0f - 2.0f * xf);                 // S-curve crossfade: no corners, no click
      r += c * (r2 - r); b += c * (b2 - b);
      xf += xf_step;
      if (xf >= 1.0f) { fading = false; t_now = t_next; for (int k = 0; k < MAX_BUSY; k++) tap_now[k] = tap_next[k]; }
    }
    repeat = r; busy = b;
  }
  void Write(float x) { line.Write(x); }
};

// 2 Grain delay: grains read the grain buffer around the grain delay time, each with a Hann window.
//   Smear 0: two grains at a time, evenly spaced, all at the same time and pitch: the windows add to
//   exactly 1, so it's a clean delay. Smear 1: more grains, random times and spacing: a cloud.
struct Grain { bool on = false; float d = 0.0f, rate = 1.0f, pos = 0.0f, len = 1.0f; };
struct GrainDelay {
  Ring ring; Grain g[GRAIN_VOICES]; ShelfEq lowpass;
  float timer = 0.0f, lean = 0.0f; uint32_t rng = 22222u; int flip = 0;   // lean: Ouija YES (+) / NO (-)
  void Init() { ring.Init(grain_mem, GRAIN_LEN); lowpass.Pass(false, GRAIN_LOWPASS_HZ); }
  float Rand() { return XorRand(rng); }
  void Spawn(int mode, float t_grain, float smear, float len) {
    int v = -1;
    for (int k = 0; k < GRAIN_VOICES; k++) if (!g[k].on) { v = k; break; }
    if (v < 0) return;
    float rate = PITCH_RATIO[mode][flip]; flip ^= 1;
    if (mode == 0) rate *= powf(2.0f, (2.0f * Rand() - 1.0f) * smear * GRAIN_DETUNE_CENTS / 1200.0f);
    if (lean != 0.0f && Rand() < fabsf(lean) * OUIJA_GRAIN_LEAN) {    // Ouija: YES turns grains forward, NO backward
      if (lean > 0.0f) rate = fabsf(rate);
      else rate = -fminf(fabsf(rate), 1.0f);                           // reversed grains at most real speed (buffer room)
    }
    // the grain is centred on the grain delay time, scattered by Smear; it must never pass the write
    // head (faster grains) or fall off the end of the buffer (slower and reversed grains)
    float d0 = t_grain + (Rand() - 0.5f) * smear * GRAIN_SPREAD_MS * 0.001f * sample_rate;
    d0 = fmaxf(d0, 4.0f + fmaxf(0.0f, (rate - 1.0f) * len));
    const float d_end = d0 + fmaxf(0.0f, (1.0f - rate) * len), d_max = (float)(GRAIN_LEN - 8);
    if (d_end > d_max) d0 -= d_end - d_max;
    g[v].on = true; g[v].d = d0; g[v].rate = rate; g[v].pos = 0.0f; g[v].len = len;
  }
  // reads only (call Write afterwards with this sample's input)
  float Process(int mode, float t_grain, float smear) {
    const float len = GRAIN_MS * 0.001f * sample_rate;
    const float overlap = 2.0f + (GRAIN_OVERLAP_MAX - 2.0f) * smear;
    timer -= 1.0f;
    if (timer <= 0.0f) {
      timer += len / overlap * (1.0f + smear * GRAIN_JITTER * (Rand() - 0.5f));
      Spawn(mode, t_grain, smear, len);
    }
    float y = 0.0f;
    for (int k = 0; k < GRAIN_VOICES; k++) {
      Grain &gr = g[k];
      if (!gr.on) continue;
      const float s = sinf(PI_F * gr.pos / gr.len);
      y += s * s * ring.Read(gr.d);                                      // Hann window: 0 at both ends
      gr.d += 1.0f - gr.rate; gr.pos += 1.0f;
      if (gr.pos >= gr.len) gr.on = false;
    }
    return lowpass.Process(y * (2.0f / overlap));                        // Hann windows at overlap N add to N/2
  }
  void Write(float x) { ring.Write(x); }
};

// 3 Wet tone: the cemetery's colour on the echoes (low shelf + high shelf)
struct WetTone {
  ShelfEq low, high;
  void Init() { low.Shelf(false, WET_LOW_HZ, WET_LOW_DB); high.Shelf(true, WET_HIGH_HZ, WET_HIGH_DB); }
  float Process(float x) { return high.Process(low.Process(x)); }
};

// 6 Output limiter: smooth gain riding, no waveshaping.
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
    env = ax > env ? ax : env + rel * (ax - env);
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);     // fast down, slow up
    return fmaxf(-1.0f, fminf(1.0f, delayed * gain));           // last-resort clamp (codec limit)
  }
};

// 8 Loop protection: low cut, high cut, gain-riding limiter on a feedback path.
//   hold: 0 = normal, 1 = Freeze (filters and limiter step aside so the loop repeats exactly); glides between.
struct LoopGuard {
  ShelfEq low_cut, high_cut;
  float ceiling = 0.5f, env = 0.0f, gain = 1.0f, rel = 0.0001f, att = 0.02f;
  void Init() {
    low_cut.Pass(true, REPEAT_LOWCUT_HZ); high_cut.Pass(false, REPEAT_HICUT_HZ);
    ceiling = DbToGain(LOOP_CEILING_DB);
    rel = 1.0f - expf(-1.0f / (LOOP_RELEASE_MS * 0.001f * sample_rate));
    att = 1.0f - expf(-1.0f / (0.001f * sample_rate));                 // 1 ms down
  }
  float Process(float x, float hold) {
    float y = high_cut.Process(low_cut.Process(x));
    const float ay = fabsf(y);
    env = ay > env ? ay : env + rel * (ay - env);
    const float target = env > ceiling ? ceiling / env : 1.0f;
    gain += (target < gain ? att : rel) * (target - gain);
    y *= gain;
    return y + hold * (x - y);
  }
};

// 9 Ouija board: the guitar pushes a planchette over the board; each letter it touches makes its two
//   Busy echoes louder for a while; YES/NO lean the grains. Board is 0..1 both ways (y = 1 at the top).
const int OUIJA_CHARS = 28;                      // 0..25 = A..Z, 26 = YES, 27 = NO
struct Ouija {
  float cx[OUIJA_CHARS], cy[OUIJA_CHARS];
  float lp = 0.0f, env_lo = 0.0f, env_hi = 0.0f, split = 0.1f, env_c = 0.001f;   // listening (every sample)
  float px = 0.5f, py = 0.3f, vx = 0.0f, vy = 0.0f, wx = 0.5f, wy = 0.4f;          // planchette + idle target
  float letter[26] = {0}, boost[MAX_BUSY] = {0}, lean = 0.0f;
  float dt = 0.0003f, k_pull = 6.0f, k_fric = 3.0f, fade_c = 0.999f, lean_c = 0.999f;
  int on_char = -1, wander = 0; uint32_t rng = 777u; bool flick = false;

  void Init() {
    for (int k = 0; k < 13; k++) {               // A..M top arc, N..Z lower arc
      const float x = 0.1f + 0.8f * (float)k / 12.0f, arc = 0.1f * sinf(PI_F * x);
      cx[k] = x;      cy[k] = 0.62f + arc;
      cx[k + 13] = x; cy[k + 13] = 0.40f + arc;
    }
    cx[26] = 0.1f; cy[26] = 0.93f; cx[27] = 0.9f; cy[27] = 0.93f;
    split = 1.0f - expf(-2.0f * PI_F * OUIJA_BRIGHT_SPLIT_HZ / sample_rate);
    env_c = 1.0f - expf(-1.0f / (0.05f * sample_rate));                // 50 ms level followers
    dt = (float)CTRL_STEP / sample_rate;
    const float w = 2.0f * PI_F * OUIJA_PULL_HZ; k_pull = w * w; k_fric = 2.0f * OUIJA_FRICTION * w;
    fade_c = expf(-dt / (OUIJA_FADE_MS * 0.001f));
    lean_c = expf(-dt / (OUIJA_LEAN_FADE_MS * 0.001f));
  }
  float Rand() { return XorRand(rng); }
  // every sample while on: a dark and a bright level follower
  void Listen(float x) {
    lp += split * (x - lp);
    env_lo += env_c * (fabsf(lp) - env_lo);
    env_hi += env_c * (fabsf(x - lp) - env_hi);
  }
  // every CTRL_STEP samples. Off: everything fades back to nothing.
  void Step(bool on) {
    flick = false;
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
      int hit = -1; float best = OUIJA_HIT_SIZE * OUIJA_HIT_SIZE;   // which character is under the planchette
      for (int k = 0; k < OUIJA_CHARS; k++) {
        const float dx = px - cx[k], dy = py - cy[k], d2 = dx * dx + dy * dy;
        if (d2 < best) { best = d2; hit = k; }
      }
      if (hit >= 0 && hit < 26) {                                                       // a letter
        if (hit != on_char) { letter[hit] = fmaxf(letter[hit], 0.6f); flick = true; }  // just arrived: a touch
        letter[hit] = fminf(1.0f, letter[hit] + dt * 0.5f);                             // staying: it grows
      }
      if (hit == 26) lean += (1.0f - lean) * 0.01f;                                    // YES
      if (hit == 27) lean += (-1.0f - lean) * 0.01f;                                   // NO
      on_char = hit;
    }
    lean *= lean_c; if (fabsf(lean) < 1e-4f) lean = 0.0f;
    for (int k = 0; k < MAX_BUSY; k++) boost[k] = 0.0f;
    for (int k = 0; k < 26; k++) {                                     // each letter owns two Busy echoes
      letter[k] *= fade_c;
      if (letter[k] < 1e-4f) { letter[k] = 0.0f; continue; }
      boost[k % MAX_BUSY] += letter[k]; boost[(k * 7 + 3) % MAX_BUSY] += letter[k];
    }
    for (int k = 0; k < MAX_BUSY; k++) boost[k] = fminf(1.0f, boost[k]);
  }
};

// 7 Bypass crossfade between dry and effect
struct Bypass {
  float mix = 1.0f, coef = 0.002f;
  void Init() { coef = CoefFromMs(BYPASS_FADE_MS, sample_rate); }
  float Process(float dry, float wet, bool on) { fonepole(mix, on ? 1.0f : 0.0f, coef); return dry + mix * (wet - dry); }
};

Conditioner in_cond, out_cond;
SoftGate gate;
MainDelay main_delay;
GrainDelay grain_delay;
WetTone wet_tone;
OutputLimiter limiter;
LoopGuard guard_main, guard_grain;
Ouija ouija;
Bypass bypass;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
DaisyHardware hw;
Switch footswitch_1, footswitch_2, switch_1, switch_2;   // SWITCH_3 / SWITCH_4 are read directly (scrolls)
volatile float knob_mix = 0.5f, knob_time = 0.5f, knob_repeats = 0.4f, knob_busy = 0.0f, knob_grain = 0.5f, knob_smear = 0.5f;
volatile bool effect_on = true, frozen = false, infinite = false;
volatile int pitch_mode = 0, routing = 0;
volatile bool pitch_new = false, routing_new = false;   // set by the scrolls, picked up by loop() to flash the LEDs
volatile bool ouija_flick = false;                      // set when the planchette crosses a letter

float DryTarget(float k)     { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)     { return k < 0.5f ? 2.0f * k : 1.0f; }
int   TimeTarget(float k)    { return (int)(TIME_MIN_MS * powf(TIME_MAX_MS / TIME_MIN_MS, k) * 0.001f * sample_rate); }   // samples
float RepeatsTarget(float k) { return k * REPEATS_MAX; }
float BusyTarget(float k)    { return k * (float)BUSY_TAPS; }      // how many taps are in (fractional = the next one fading in)

// smoothed values (callback only)
float dry_g = 1.0f, wet_g = 1.0f, repeats = 0.4f, busy = 0.0f, grain_g = 0.0f, smear = 0.5f, freeze_amt = 0.0f, inf_amt = 0.0f, in_g = 1.0f;
Route rt = ROUTE[0];                                   // gliding routing weights
float c_knob = 0.01f, c_block = 0.05f, c_freeze = 0.001f;
bool combo = false; int boot_blocks = 0;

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

// Scroll switch: any change of position steps it. The new position has to hold for SCROLL_DEBOUNCE_MS
//   before it counts, both ways, so contact bounce or a short glitch can't step twice.
struct Scroll {
  uint8_t pin = 0; bool last = false; int count = 0;
  void Init(uint8_t p) { pin = p; pinMode(pin, INPUT_PULLUP); }
  bool Stepped(bool booting) {                                     // once per block
    const bool s = digitalRead(pin) == LOW;                        // ON = closed to ground
    if (booting || s == last) { last = booting ? s : last; count = 0; return false; }
    if (++count < SCROLL_DEBOUNCE_MS) return false;
    count = 0; last = s; return true;
  }
};
Scroll scroll_pitch, scroll_routing;

void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  footswitch_1.Debounce(); footswitch_2.Debounce(); switch_1.Debounce(); switch_2.Debounce();
  StompUpdate();
  const bool booting = boot_blocks < 50;
  if (booting) boot_blocks++;
  if (scroll_pitch.Stepped(booting)) { pitch_mode = (pitch_mode + 1) % PITCH_MODES; pitch_new = true; }
  if (scroll_routing.Stepped(booting)) { routing = (routing + 1) % ROUTINGS; routing_new = true; }

  // block-rate control updates
  const bool ouija_on = switch_1.Pressed(), grains_on = switch_2.Pressed();
  const int mode = pitch_mode;
  const Route rt_t = ROUTE[grains_on ? routing : 0];    // grain delay off: nothing routes through it
  const float dry_t = DryTarget(knob_mix), wet_t = WetTarget(knob_mix), rep_t = RepeatsTarget(knob_repeats);
  const float grain_t = grains_on ? knob_grain : 0.0f;
  const bool fz = frozen && !infinite;
  fonepole(busy, BusyTarget(knob_busy), c_block);
  fonepole(smear, knob_smear, c_block);
  main_delay.SetTime(TimeTarget(knob_time));
  const float t_grain = (float)main_delay.t_now * GRAIN_TIME_RATIO;
  float tap_t[MAX_BUSY] = {0};
  for (int k = 0; k < BUSY_TAPS; k++) {                            // Busy: taps come in strongest first, each fades in
    const float fade = fminf(1.0f, fmaxf(0.0f, busy - (float)k));
    tap_t[k] = BUSY[k].level * BUSY_LEVEL * fade * (1.0f + OUIJA_TAP_BOOST * ouija.boost[k]);
  }
  main_delay.SetGains(tap_t, (int)size);
  grain_delay.lean = ouija.lean;
  gate.Update();

  for (size_t i = 0; i < size; i++) {
    fonepole(dry_g, dry_t, c_knob); fonepole(wet_g, wet_t, c_knob); fonepole(repeats, rep_t, c_knob);
    fonepole(grain_g, grain_t, c_knob);
    fonepole(freeze_amt, fz ? 1.0f : 0.0f, c_freeze); fonepole(inf_amt, infinite ? 1.0f : 0.0f, c_freeze);
    fonepole(in_g, fz ? 0.0f : 1.0f, c_freeze);
    fonepole(rt.mr, rt_t.mr, c_knob); fonepole(rt.mg, rt_t.mg, c_knob); fonepole(rt.gs, rt_t.gs, c_knob);
    fonepole(rt.gr, rt_t.gr, c_knob); fonepole(rt.gf, rt_t.gf, c_knob);
    if ((i & (CTRL_STEP - 1)) == 0) {
      ouija.Step(ouija_on);                                                  // 9
      if (ouija.flick) ouija_flick = true;
    }

    const float raw = in[0][i];
    const float dry = gate.Process(in_cond.Process(raw));                   // 0
    if (ouija_on) ouija.Listen(dry);

    // 1, 2 read both delays (their inputs are written below, once the routing is known)
    float repeat, busy_echoes;
    main_delay.Read(repeat, busy_echoes);
    const bool grain_run = grains_on || grain_g > 1e-6f || rt.mg > 1e-6f;
    const float grains = grain_run ? grain_delay.Process(mode, t_grain, smear) : 0.0f;

    // feedback: Repeats, pushed to 1 by Freeze / Infinite; 8 every loop goes through its guard
    const float fb = repeats + (1.0f - repeats) * fmaxf(freeze_amt, inf_amt);
    const float send = dry * in_g;                                          // Freeze keeps new playing out
    main_delay.Write(send + fb * guard_main.Process(rt.mr * repeat + rt.mg * grains, freeze_amt));
    grain_delay.Write(rt.gs * send + rt.gr * repeat + rt.gf * fb * guard_grain.Process(grains, freeze_amt));

    const float wet = wet_tone.Process(repeat + busy_echoes) + grain_g * grains;   // 3
    const float mixed = dry_g * dry + wet_g * wet;                          // 4
    const float safe = limiter.Process(out_cond.Process(mixed));            // 5, 6
    out[0][i] = bypass.Process(raw, safe, effect_on);                       // 7 (bypass = untouched input)
    out[1][i] = out[0][i];                                                  // Terrarium is mono
  }
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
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
  scroll_pitch.Init(PIN_SWITCH_3);
  scroll_routing.Init(PIN_SWITCH_4);
  if (KNOB_CAL_PRINT || CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                 // flush tiny numbers to zero in the audio interrupt (dying repeats stay cheap)
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  pinMode(PIN_LED_1, OUTPUT); pinMode(PIN_LED_2, OUTPUT);

  c_knob = CoefFromMs(KNOB_GLIDE_MS, sample_rate);
  c_block = CoefFromMs(KNOB_GLIDE_MS, block_rate);
  c_freeze = CoefFromMs(FREEZE_FADE_MS, sample_rate);

  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  gate.Init();
  main_delay.Init();
  grain_delay.Init();
  wet_tone.Init();
  limiter.Init();
  guard_main.Init();
  guard_grain.Init();
  ouija.Init();
  bypass.Init();

  DAISY.begin(AudioCallback);
}

// pot -> 0..1: KNOB_READS readings averaged, stretched so full CW really reaches 1.0
float ReadPot(uint8_t pin) {
  float sum = 0.0f;
  for (int i = 0; i < KNOB_READS; i++) sum += analogRead(pin);
  return fminf(1.0f, (sum / (float)KNOB_READS / 1023.0f) / KNOB_FULL_SCALE);
}
// a move smaller than `deadband` is ignored, so a knob you aren't touching holds still
float Hold(float k, float last, float deadband) {
  return (fabsf(k - last) > deadband || k <= 0.0f || k >= 1.0f) ? k : last;
}
float ReadKnob(uint8_t pin, float last) { return Hold(ReadPot(pin), last, KNOB_DEADBAND); }

// LED flash code: a dark lead-in (so the first flash shows even on a lit LED), n flashes, a dark gap.
//   Returns true while it is running.
struct Flasher {
  uint32_t t0 = 0; int n = 0;
  void Start(int count) { n = count; t0 = millis(); }
  bool Running(bool &led) {
    if (n <= 0) return false;
    const uint32_t period = 2 * SCROLL_FLASH_MS, lead = period, t = millis() - t0;
    if (t >= lead + period * (uint32_t)n + 3 * SCROLL_FLASH_MS) { n = 0; return false; }
    led = t >= lead && t - lead < period * (uint32_t)n && (t - lead) % period < (uint32_t)SCROLL_FLASH_MS;
    return true;
  }
};
Flasher flash_pitch, flash_routing;

void loop() {
  knob_mix = ReadKnob(PIN_MIX, knob_mix);
  static float time_smooth = -1.0f; static uint32_t time_ms = 0;         // Time: smoothed, then a bigger step,
  const float time_pot = ReadPot(PIN_TIME);                               // so pot noise never moves the echoes
  const uint32_t now = millis();
  if (time_smooth < 0.0f) time_smooth = time_pot;
  else time_smooth += fminf(1.0f, (float)(now - time_ms) / fmaxf(1.0f, TIME_SMOOTH_MS)) * (time_pot - time_smooth);
  time_ms = now;
  knob_time = Hold(time_smooth, knob_time, TIME_HYSTERESIS);
  knob_repeats = ReadKnob(PIN_REPEATS, knob_repeats);
  knob_busy = ReadKnob(PIN_BUSY, knob_busy);
  knob_grain = ReadKnob(PIN_GRAIN, knob_grain);
  knob_smear = ReadKnob(PIN_SMEAR, knob_smear);
  // LEDs: state, then flash codes after a scroll (LED_2 = pitch mode, LED_1 = routing), then the Ouija flick
  if (pitch_new) { pitch_new = false; flash_pitch.Start(pitch_mode + 1); }
  if (routing_new) { routing_new = false; flash_routing.Start(routing + 1); }
  static uint32_t flick_t0 = 0;
  if (ouija_flick) { ouija_flick = false; flick_t0 = millis(); }
  bool led1 = effect_on, led2 = frozen;
  if (infinite) {                                   // both LEDs blink together in Infinite
    const bool blink = (millis() / 250) % 2 == 0;
    led1 = blink; led2 = blink;
  }
  flash_pitch.Running(led2);
  const bool routing_flashing = flash_routing.Running(led1);
  if (!routing_flashing && flick_t0 != 0 && millis() - flick_t0 < (uint32_t)OUIJA_FLICK_MS) led1 = !led1;
  digitalWrite(PIN_LED_1, led1 ? HIGH : LOW);
  digitalWrite(PIN_LED_2, led2 ? HIGH : LOW);
  static uint32_t last_print = 0;
  if (KNOB_CAL_PRINT && millis() - last_print > 250) {
    last_print = millis();
    const uint8_t pins[6] = {PIN_MIX, PIN_TIME, PIN_REPEATS, PIN_BUSY, PIN_GRAIN, PIN_SMEAR};
    for (int k = 0; k < 6; k++) { Serial.print(analogRead(pins[k]) / 1023.0f, 3); Serial.print(k < 5 ? "  " : "\n"); }
  }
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
