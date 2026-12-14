// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// HelixVerb - a granular reverb whose tail is rerouted, recoloured and regrained by a DNA read head
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// CONTROLS
//   KNOB_1 (A1) Decay           tail length (RT60), DECAY_MIN_S .. DECAY_MAX_S
//   KNOB_2 (A2) Read Rate       how fast the read head moves along the strands, READ_MIN .. READ_MAX triplets/s
//   KNOB_3 (A3) Strand Offset   which triplet on strand B pairs with the read triplet on strand A (0 .. 15)
//   KNOB_4 (A4) Routing Depth   how far a mismatch can turn a pair of delay lines (0 .. ANGLE_MAX)
//   KNOB_5 (A5) Damping         baseline darkness of the tail and the grains (CCW bright, CW dark)
//   KNOB_6 (A6) Mix             CCW dry only - noon = both full - CW wet only
//   SWITCH_4 (D7)  Grain cloud on/off. Off also fades out both grain returns
//   SWITCH_3 (D8)  Grain pitch: OFF = unity, ON = +1 octave
//   SWITCH_2 (D9)  Replication: grains are sent back into the reverb's input (shimmer that builds in the tail)
//   SWITCH_1 (D10) Recycling: grains go round their own damped loop at unity pitch (they hang in the air)
//                  Replication and Recycling can run together.
//   FOOTSWITCH_1 (D25)  bypass (10 ms crossfade)      LED_1 (D22) lit when the effect is on
//   FOOTSWITCH_2 (D26)  not used (kept free for Frameshift)
//   LED_2 (D23)    flashes when the read head finds a mismatch between the strands
//
// SIGNAL FLOW
//   in[0] -> [0 Input conditioning + soft gate] = dry
//   dry + replication -> [2 Reverb: 8 lines, Hadamard, the helix's rotating pairs, damping, decay] = tail
//   tail -> [3 Grain cloud: two heads, unity or +1 octave, damped, windowed] -> recycling loop
//        \-> replication (back into 2)
//   dry and tail + grains -> [4 Mix] -> [5 Output conditioning] -> [6 Limiter] -> bypass -> out[0] (= out[1])
//   [1 DNA read head] runs in loop() and steers 2 and 3.
//
// THE DNA (all computed, nothing faked)
//   The strands. Strand A is a 48-base fragment of the eGFP sequence (STEMCELL training booklet, p. 51); strand B is
//   its reverse complement. Both loop. The read head takes three bases (a triplet) from each strand at a time and
//   moves one triplet per read. Strand Offset shifts which triplet of B sits opposite the one on A.
//   Routing (KNOB_4). Each base is a base-4 digit (A = 0, C = 1, G = 2, T = 3), so a triplet is a number 0..63.
//   The signed difference B - A (-63..63) picks a pair of delay lines (lines k and k+1, k = (read position +
//   difference + 63) mod 8) and sets that pair's rotation angle (difference / 63 x Routing Depth x ANGLE_MAX).
//   A matching pair (difference 0) leaves the routing alone. The angles glide (FOLD_MS) and the delay lines keep
//   ringing through every change. The mixing is a Hadamard matrix followed by the eight pairwise rotations: both
//   are orthogonal, so routing never adds or removes energy; decay is set separately by each line's gain.
//   Damping (KNOB_5). The filters have their own instruction of three pairs: the next three triplet pairs after
//   the read position. Pair 1's G+C count (0..6) sets overall brightness; pair 2's G/C difference (A minus B)
//   sets the contrast between the even lines and the odd lines; pair 3's base matches (0..3) set how slowly the
//   filters glide. Each group moves at most FILTER_SHIFT_OCT octaves from the knob's setting.
//   Slippage. A repeated base on strand B (two neighbours the same) lets the filter and grain reader slip one
//   triplet: forward, then backward next time, always followed by an aligned read. The next read comes
//   SLIP_TIMING sooner (forward) or later (backward). Routing is always decoded from the original pairing.
//   Grains. Two heads, launched alternately every half a launch period, so the rhythm never changes. Each grain
//   locks its pitch (D8), envelope and length when it starts. Envelope: rise curve from pair 1's G+C count,
//   peak position from pair 2's mismatches, fall curve from pair 3's matches. Length from a fourth pair's
//   matches: GRAIN_MIN_MS (no matches) .. GRAIN_MAX_MS (three). Every window starts and ends at exactly zero.
//   Head 1 is filtered by the even lines' damping, head 2 by the odd lines', after the pitch read and before
//   the window. An octave-up head reads the tail at double speed.
//
// HOW IT RUNS
//   loop() is the "compiler": it moves the read head, decodes the strands, glides the angles and filters and works
//   out the gains for the next 2 ms frame. The audio callback is the "player": it glides every rotation, filter
//   and gain sample by sample to the new frame (so a turning mix never clicks).
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): ~910 instructions/sample in the audio callback (CemeteryVerb ~3,500),
//     3.4 data-cache misses/sample (CemeteryVerb ~28). The read head adds a little in loop() every 2 ms.
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Memory: delay lines in SDRAM (129 KB); grain capture and recycling buffers in internal RAM (48 KB).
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
// --- 1 DNA read head ------------------------------------------------------------------------------
const float READ_MIN          = 0.6f;     // triplets/s at KNOB_2 fully CCW. Safe 0.25..2
const float READ_MAX          = 24.0f;    // triplets/s at KNOB_2 fully CW. Safe 6..30
const float SLIP_TIMING       = 0.12f;    // how much sooner/later the read after a slip comes (fraction of a read). Safe 0..0.2
const float LED_MS            = 35.0f;    // ms. LED_2 flash per mismatch. Safe 15..100

// --- 2 Reverb -------------------------------------------------------------------------------------
const float LINE_MS[8]        = {19.7f, 23.9f, 29.9f, 34.7f, 41.1f, 47.3f, 53.3f, 59.3f};   // ms. Safe 15..80
const float DECAY_MIN_S       = 0.45f;    // s. Decay (RT60) at KNOB_1 fully CCW. Safe 0.3..2
const float DECAY_MAX_S       = 9.0f;     // s. Decay at KNOB_1 fully CW. Safe 3..12
const float ANGLE_MAX         = 1.30f;    // radians. Largest turn a mismatch can give a pair of lines. Safe 0..1.57
const float FOLD_MS           = 42.0f;    // ms. How fast a pair turns to its new angle. Safe 12..250
const float DAMP_BRIGHT_HZ    = 16000.0f; // Hz. Damping corner at KNOB_5 fully CCW. Safe 5000..20000
const float DAMP_DARK_HZ      = 1400.0f;  // Hz. Damping corner at KNOB_5 fully CW. Safe 500..4000
const float FILTER_SHIFT_OCT  = 0.5f;     // octaves. Most the strands can move each group's corner. Safe 0..0.55
const float FILTER_GLIDE_MIN_MS = 35.0f;  // ms. Filter glide with no matches in its pair. Safe 20..300
const float FILTER_GLIDE_MAX_MS = 220.0f; // ms. Filter glide with three matches. Safe 20..300

// --- 3 Grain cloud --------------------------------------------------------------------------------
const float GRAIN_MAX_MS      = 42.7f;    // ms. Longest grain, and each head's launch period. Safe 20..80
const float GRAIN_MIN_MS      = 32.0f;    // ms. Shortest grain. Keep above half of GRAIN_MAX_MS. Safe 12..80
const float PEAK_MIN          = 0.30f;    // where the envelope peaks with no mismatches (fraction of the grain). Safe 0.25..0.75
const float PEAK_MAX          = 0.70f;    // where it peaks with three mismatches. Safe 0.25..0.75
const float CLOUD_LEVEL       = 0.35f;    // grains in the wet mix. Safe 0..0.5
const float REPLICATION_GAIN  = 0.12f;    // grains sent back into the reverb (soft-clipped). Safe 0..0.15
const float REPLICATION_SAFE_S = 5.0f;    // s. Above this Decay the send shrinks with the tail's own loss, so Replication
                                          // can sustain but never runs away. Safe 1.5..6 (higher = longer build-up)
const float RECYCLE_MS        = 85.3f;    // ms. Length of the recycling loop. Safe 40..170
const float RECYCLE_GAIN      = 0.58f;    // recycling loop gain. Keep below 0.75
const float RECYCLE_HZ        = 5200.0f;  // Hz. Recycling loop's damping. Safe 1500..10000
const float PATH_GLIDE_MS     = 75.0f;    // ms. Fade of the cloud and its returns when switched. Safe 25..250

// --- 4 Mix ----------------------------------------------------------------------------------------
const float WET_LEVEL_DB      = 2.0f;     // dB. Reverb + grains in the wet mix. Safe -12..+6
const float MIX_GLIDE_MS      = 20.0f;    // ms. Mix knob follow speed. Safe 5..80

// --- 5 Output conditioning ------------------------------------------------------------------
const float POST_BOOST_DB     = 0.0f;     // dB. Gain after the mix, before the limiter. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 20.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 10000..20000

// --- 6 Output limiter -------------------------------------------------------------------------
const float LIMIT_DBFS        = -0.5f;    // dBFS. Ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS  = 150.0f;   // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms. Adds this much latency. Safe 0.5..1.3

// --- Feel / knobs -------------------------------------------------------------------------------
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const int   FRAME_BLOCKS      = 2;        // audio blocks per frame (2 = 2 ms, how often the read head is checked). Safe 1..4
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int SW_RECYCLE   = SWITCH_1;   // D10
const int SW_REPLICATE = SWITCH_2;   // D9
const int SW_OCTAVE    = SWITCH_3;   // D8
const int SW_CLOUD     = SWITCH_4;   // D7

// =============================================================================
// THE STRANDS
// 48 bases from the published eGFP case-study sequence (STEMCELL training booklet, p. 51).
// Strand B is the reverse complement; the read head scans both in their stored order.
// =============================================================================
const char STRAND_A[] = "GCC" "CTG" "GCC" "CAC" "CCT" "GGT" "GAC" "CAC" "CCT" "GAC" "CTA" "CGG" "CGT" "GCA" "GTG" "CTT";
const char STRAND_B[] = "AAG" "CAC" "TGC" "ACG" "CCG" "TAG" "GTC" "AGG" "GTG" "GTC" "ACC" "AGG" "GTG" "GGC" "CAG" "GGC";
const int TRIPLETS = (int)(sizeof(STRAND_A) - 1) / 3;
static_assert(sizeof(STRAND_A) == sizeof(STRAND_B), "Strands must have equal lengths");
static_assert((sizeof(STRAND_A) - 1) % 3 == 0, "Strands must contain whole triplets");

// =============================================================================
// MEMORY (all buffers are cleared in setup())
// =============================================================================
const int LINES      = 8;
const int LINE_LEN   = 4096;      // per line: 85 ms (SDRAM). The longest LINE_MS must fit
const int LINE_PAD   = 40;        // keeps the 8 lines off the same cache slots
const int CAPTURE_LEN = 4096;     // grain capture: 85 ms. GRAIN_MAX_MS must fit
const int RECYCLE_LEN = 8192;     // recycling loop: 170 ms. RECYCLE_MS must fit
float DSY_SDRAM_BSS line_mem[LINES][LINE_LEN + LINE_PAD];
float capture_mem[CAPTURE_LEN];
float recycle_mem[RECYCLE_LEN];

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
float GlideCoef(float samples, float ms) { return 1.0f - expf(-samples / (ms * 0.001f * sample_rate)); }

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

// One frame: everything the player needs for the next FRAME_BLOCKS blocks
struct Frame {
  float cs[LINES], sn[LINES];        // the helix's pair rotations
  float fb[LINES];                   // each line's gain per trip (decay)
  float damp[2];                     // damping coefficient, even lines / odd lines (and grain heads 1 / 2)
  float rise, peak, fall;            // next grain's envelope
  int   grain_len;                   // next grain's length (samples)
  float rep_scale;                   // Replication send scale (keeps the grain loop below the tail's loss)
};
Frame frame_next;
volatile bool frame_ready = false;
#define COMPILER_FENCE() __asm__ volatile("" ::: "memory")
volatile bool led_pulse = false;     // mismatch flash (loop() side)

// 1 DNA read head (loop() side). A mismatch rewrites one rotation; a match leaves it ringing.
struct HelixReader {
  float phase = 0.0f, pulse = 0.0f, next_interval = 1.0f;
  bool slipped = false, slip_forward = true;
  int cursor = 0;
  float gene[LINES] = {0}, angle[LINES] = {0};
  float filter_target[2] = {0}, filter_oct[2] = {0}, filter_glide_ms = FILTER_GLIDE_MIN_MS;
  float rise = 0.5f, peak = 0.5f, fall = 0.5f;
  int grain_len = 2048, grain_min = 1536, grain_max = 2048;
  void Init() {
    grain_max = (int)(GRAIN_MAX_MS * 0.001f * sample_rate) & ~1;
    grain_min = (int)(GRAIN_MIN_MS * 0.001f * sample_rate);
    if (grain_max > CAPTURE_LEN - 4) grain_max = (CAPTURE_LEN - 4) & ~1;
    if (grain_min < grain_max / 2 + 1) grain_min = grain_max / 2 + 1;  // heads must always overlap
    if (grain_min > grain_max) grain_min = grain_max;
    grain_len = grain_max;
  }
  static int Base(char b) { return b == 'A' ? 0 : b == 'C' ? 1 : b == 'G' ? 2 : 3; }
  static int GC(const char *t) { int n = 0; for (int j = 0; j < 3; j++) n += (t[j] == 'G' || t[j] == 'C'); return n; }
  static int Matches(const char *a, const char *b) { int n = 0; for (int j = 0; j < 3; j++) n += a[j] == b[j]; return n; }
  static const char *A(int t) { return STRAND_A + 3 * (t % TRIPLETS); }
  static const char *B(int t, int offset) { return STRAND_B + 3 * ((t + offset) % TRIPLETS); }
  // the filter and grain instruction: the next pairs after the read position
  void ReadFilter(int offset) {
    const int bright = cursor, contrast = cursor + 1, glide = cursor + 2, length = cursor + 3;
    const int total = GC(A(bright)) + GC(B(bright, offset));                // pair 1: G+C, 0..6
    const int split = GC(A(contrast)) - GC(B(contrast, offset));            // pair 2: G/C difference, -3..3
    const int mism = 3 - Matches(A(contrast), B(contrast, offset));         // pair 2: mismatches, 0..3
    const int match = Matches(A(glide), B(glide, offset));                  // pair 3: matches, 0..3
    const int len_match = Matches(A(length), B(length, offset));            // pair 4: matches, 0..3
    rise = (float)total / 6.0f;
    peak = PEAK_MIN + (PEAK_MAX - PEAK_MIN) * (float)mism / 3.0f;
    fall = (float)match / 3.0f;
    grain_len = grain_min + (grain_max - grain_min) * len_match / 3;
    filter_target[0] = FILTER_SHIFT_OCT * (float)(3 - total - split) / 6.0f;   // even lines
    filter_target[1] = FILTER_SHIFT_OCT * (float)(3 - total + split) / 6.0f;   // odd lines
    filter_glide_ms = FILTER_GLIDE_MIN_MS + (FILTER_GLIDE_MAX_MS - FILTER_GLIDE_MIN_MS) * (float)match / 3.0f;
  }
  void Process(float rate, int offset, float depth, float frames) {
    phase += frames * rate / sample_rate;
    pulse = fmaxf(0.0f, pulse - frames);
    while (phase >= next_interval) {
      phase -= next_interval;
      const char *a = A(cursor), *b = B(cursor, offset);
      // base-4 triplet difference, -63..63
      const int diff = 16 * (Base(b[0]) - Base(a[0])) + 4 * (Base(b[1]) - Base(a[1])) + (Base(b[2]) - Base(a[2]));
      if (diff != 0) {
        const int pair = (cursor + diff + 63) % LINES;
        gene[pair] = (float)diff / 63.0f;
        pulse = LED_MS * 0.001f * sample_rate;
      }
      // a repeated base on B permits one slipped filter/grain read, then one aligned read; routing stays aligned
      const bool repeat = b[0] == b[1] || b[1] == b[2];
      slipped = repeat && !slipped;
      int filter_offset = offset;
      next_interval = 1.0f;
      if (slipped) {
        filter_offset = (offset + (slip_forward ? 1 : TRIPLETS - 1)) % TRIPLETS;
        next_interval += slip_forward ? -SLIP_TIMING : SLIP_TIMING;
        slip_forward = !slip_forward;
      }
      ReadFilter(filter_offset);
      cursor = (cursor + 1) % TRIPLETS;
    }
    const float fg = GlideCoef(frames, filter_glide_ms);
    for (int g = 0; g < 2; g++) filter_oct[g] += fg * (filter_target[g] - filter_oct[g]);
    const float ag = GlideCoef(frames, FOLD_MS);
    for (int j = 0; j < LINES; j++) angle[j] += ag * (ANGLE_MAX * depth * gene[j] - angle[j]);
  }
  void Compute(Frame &f, float decay_s, float damp_hz) {
    for (int j = 0; j < LINES; j++) {
      f.cs[j] = cosf(angle[j]); f.sn[j] = sinf(angle[j]);
      f.fb[j] = expf(-6.90775528f * LINE_MS[j] * 0.001f / decay_s);          // 60 dB down after decay_s
    }
    for (int g = 0; g < 2; g++) {
      const float hz = fminf(damp_hz * exp2f(filter_oct[g]), 0.45f * sample_rate);
      f.damp[g] = 1.0f - expf(-TWO_PI_F * hz / sample_rate);
    }
    f.rise = rise; f.peak = peak; f.fall = fall; f.grain_len = grain_len;
    // Replication guard: the loss per trip at Decay = REPLICATION_SAFE_S is the most loop gain the send may add
    float loss = 0.0f, safe = 0.0f;
    for (int j = 0; j < LINES; j++) {
      loss += 1.0f - f.fb[j];
      safe += 1.0f - expf(-6.90775528f * LINE_MS[j] * 0.001f / REPLICATION_SAFE_S);
    }
    f.rep_scale = fminf(1.0f, loss / safe);
  }
};
HelixReader reader;

// 2 Reverb: eight lines, Hadamard, the helix's rotating pairs; damping and decay per line
struct Network {
  float *buf[LINES]; int w = 0, delay[LINES];
  float damped[LINES], cs[LINES], sn[LINES], fb[LINES], damp[2];
  float dcs[LINES], dsn[LINES], dfb[LINES], ddamp[2];
  void Init() {
    w = 0;
    for (int j = 0; j < LINES; j++) {
      buf[j] = line_mem[j]; memset(buf[j], 0, sizeof(float) * (LINE_LEN + LINE_PAD));
      delay[j] = (int)(LINE_MS[j] * 0.001f * sample_rate); if (delay[j] > LINE_LEN - 1) delay[j] = LINE_LEN - 1;
      damped[j] = 0.0f; cs[j] = 1.0f; sn[j] = 0.0f; fb[j] = 0.0f; dcs[j] = dsn[j] = dfb[j] = 0.0f;
    }
    damp[0] = damp[1] = 1.0f; ddamp[0] = ddamp[1] = 0.0f;
  }
  float Process(float in) {
    const int mask = LINE_LEN - 1;
    float x[LINES], wet = 0.0f;
    damp[0] += ddamp[0]; damp[1] += ddamp[1];
    for (int j = 0; j < LINES; j++) {
      cs[j] += dcs[j]; sn[j] += dsn[j]; fb[j] += dfb[j];
      const float tap = buf[j][(w - delay[j]) & mask];
      wet += (j & 1) ? -tap : tap;
      damped[j] += damp[j & 1] * (tap - damped[j]);
      x[j] = fb[j] * damped[j];
    }
    for (int h = 1; h < LINES; h <<= 1)                       // Hadamard (scaled below)
      for (int i = 0; i < LINES; i += 2 * h)
        for (int j = i; j < i + h; j++) { const float a = x[j], b = x[j + h]; x[j] = a + b; x[j + h] = a - b; }
    for (int j = 0; j < LINES; j++) {                         // the helix's rotating pairs (j, j+1)
      const int n = (j + 1) % LINES;
      const float a = x[j], b = x[n];
      x[j] = cs[j] * a - sn[j] * b;
      x[n] = sn[j] * a + cs[j] * b;
    }
    for (int j = 0; j < LINES; j++) {
      const float sign = ((j >> 1) & 1) ? -1.0f : 1.0f;
      buf[j][w] = (x[j] + sign * in) * 0.35355339f;            // 1/sqrt(8): keeps the Hadamard lossless
    }
    w = (w + 1) & mask;
    return wet * 0.35355339f;
  }
};

// 3 Grain cloud: two overlapping heads on the captured tail, plus the recycling loop
struct GrainCloud {
  int cw = 0, rw = 0, recycle_d = 4096, period = 2048;
  int age[2] = {0, 1024}, len[2] = {2048, 2048};
  float rise[2] = {0.5f, 0.5f}, peak[2] = {0.5f, 0.5f}, fall[2] = {0.5f, 0.5f};
  float grain_lp[2] = {0.0f, 0.0f};
  bool up[2] = {false, false};
  float cloud = 0.0f, replication = 0.0f, recycle = 0.0f, c_path = 0.001f, reinject = 0.0f;
  daisysp::Tone recycle_lp;
  void Init() {
    memset(capture_mem, 0, sizeof(capture_mem)); memset(recycle_mem, 0, sizeof(recycle_mem));
    cw = rw = 0;
    period = reader.grain_max;
    age[0] = 0; age[1] = period / 2;
    recycle_d = (int)(RECYCLE_MS * 0.001f * sample_rate); if (recycle_d > RECYCLE_LEN - 1) recycle_d = RECYCLE_LEN - 1;
    recycle_lp.Init(sample_rate);
    float hz = RECYCLE_HZ; recycle_lp.SetFreq(hz);          // this DaisySP takes non-const references
    c_path = GlideCoef(1.0f, PATH_GLIDE_MS);
  }
  float Process(float tail, const Frame &f, const float *damp, bool on, bool octave, bool replicate, bool recycling) {
    cloud += c_path * ((on ? CLOUD_LEVEL : 0.0f) - cloud);
    replication += c_path * ((on && replicate ? REPLICATION_GAIN : 0.0f) - replication);
    recycle += c_path * ((on && recycling ? RECYCLE_GAIN : 0.0f) - recycle);
    const int cmask = CAPTURE_LEN - 1;
    float sum = 0.0f, weight = 0.0f;
    for (int g = 0; g < 2; g++) {
      if (age[g] == 0) {                                     // a new grain locks its shape, length and pitch
        len[g] = f.grain_len; up[g] = octave; rise[g] = f.rise; peak[g] = f.peak; fall[g] = f.fall;
      }
      const int pos = age[g];
      age[g] = (pos + 1) % period;                           // launch rhythm never changes
      if (pos >= len[g]) continue;
      const float p = (float)pos / (float)(len[g] - 1);
      const bool attack = p < peak[g];
      const float ramp = attack ? p / peak[g] : (1.0f - p) / (1.0f - peak[g]);
      const float shape = attack ? rise[g] : fall[g];
      const float window = ramp * ramp * (3.0f - 2.0f * ramp + (2.0f * shape - 1.0f) * (1.0f - ramp) * (1.0f - ramp));
      // a still read head plays at unity; one sample less delay per sample plays an octave up
      const int d = period + 1 - (up[g] ? pos : 0);
      const float tap = capture_mem[(cw - d) & cmask];
      grain_lp[g] += damp[g] * (tap - grain_lp[g]);          // this head's reverb group damping, before the window
      sum += window * grain_lp[g];
      weight += window;
    }
    capture_mem[cw] = tail; cw = (cw + 1) & cmask;
    const float grains = sum / fmaxf(1.0f, weight);
    float previous = recycle_mem[(rw - recycle_d) & (RECYCLE_LEN - 1)];
    const float recycled = recycle * recycle_lp.Process(previous);
    recycle_mem[rw] = grains + recycled; rw = (rw + 1) & (RECYCLE_LEN - 1);
    reinject = replication * f.rep_scale * daisysp::SoftClip(grains);
    return cloud * (grains + recycled);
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

Conditioner in_cond, out_cond;
SoftGate gate;
Network network;
GrainCloud cloud;
OutputLimiter limiter;

// =============================================================================
// CONTROLS: knob -> parameter
// =============================================================================
float DryTarget(float k)     { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float WetTarget(float k)     { return k < 0.5f ? 2.0f * k : 1.0f; }
float DecayTarget(float k)   { return DECAY_MIN_S + (DECAY_MAX_S - DECAY_MIN_S) * k * k; }
float ReadTarget(float k)    { return READ_MIN + (READ_MAX - READ_MIN) * k * k; }
int   OffsetTarget(float k)  { return (int)(k * (float)(TRIPLETS - 1) + 0.5f); }
float DampTarget(float k)    { return DAMP_BRIGHT_HZ * powf(DAMP_DARK_HZ / DAMP_BRIGHT_HZ, k); }

// player state (callback only)
float dry_g = 1.0f, wet_g = 0.0f, wet_level = 1.0f, c_mix = 0.01f;
Frame now_frame;                       // the frame being played (grain shapes come from here)
int block_count = 0;

// Player side of the frame hand-off: every rotation, gain and filter glides sample by sample to the new frame
void TakeFrame(int ramp) {
  if (!frame_ready) {                                    // loop() is late: hold still
    for (int j = 0; j < LINES; j++) network.dcs[j] = network.dsn[j] = network.dfb[j] = 0.0f;
    network.ddamp[0] = network.ddamp[1] = 0.0f;
    return;
  }
  COMPILER_FENCE();
  const float inv = 1.0f / (float)ramp;
  for (int j = 0; j < LINES; j++) {
    network.dcs[j] = (frame_next.cs[j] - network.cs[j]) * inv;
    network.dsn[j] = (frame_next.sn[j] - network.sn[j]) * inv;
    network.dfb[j] = (frame_next.fb[j] - network.fb[j]) * inv;
  }
  for (int g = 0; g < 2; g++) network.ddamp[g] = (frame_next.damp[g] - network.damp[g]) * inv;
  now_frame = frame_next;
  COMPILER_FENCE();
  frame_ready = false;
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
  const float k_mix = KnobScaled(KNOB_6);
  const float dry_t = DryTarget(k_mix), wet_t = WetTarget(k_mix);
  const bool on = terrarium.Switch(SW_CLOUD), octave = terrarium.Switch(SW_OCTAVE);
  const bool replicate = terrarium.Switch(SW_REPLICATE), recycling = terrarium.Switch(SW_RECYCLE);
  gate.Update();
  for (int i = 0; i < n_blk; i++) {
    fonepole(dry_g, dry_t, c_mix); fonepole(wet_g, wet_t, c_mix);
    const float dry = gate.Process(in_cond.Process(in[0][i]));                         // 0
    const float tail = network.Process(dry + cloud.reinject);                          // 2
    const float grains = cloud.Process(tail, now_frame, network.damp, on, octave, replicate, recycling);   // 3
    const float mixed = dry_g * dry + wet_g * wet_level * (tail + grains);             // 4
    const float safe = limiter.Process(out_cond.Process(mixed));                       // 5, 6
    out[0][i] = terrarium.Output(in[0][i], safe);                                      // bypass = untouched input
    out[1][i] = out[0][i];                                                             // mirrored
  }
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void BuildFrame() {
  reader.Process(ReadTarget(KnobScaled(KNOB_2)), OffsetTarget(KnobScaled(KNOB_3)), KnobScaled(KNOB_4),
                 (float)(DAISY.AudioBlockSize() * FRAME_BLOCKS));                    // 1
  reader.Compute(frame_next, DecayTarget(KnobScaled(KNOB_1)), DampTarget(KnobScaled(KNOB_5)));
  led_pulse = reader.pulse > 0.0f;
}

void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  terrarium.Init();
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  c_mix = CoefFromMs(MIX_GLIDE_MS, sample_rate);
  wet_level = DbToGain(WET_LEVEL_DB);
  in_cond.Init(PRE_BOOST_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_BOOST_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init();
  reader.Init();
  network.Init();
  cloud.Init();
  limiter.Init();
  // first frame goes straight in (no glide), the second waits for the first ramp
  BuildFrame();
  for (int j = 0; j < LINES; j++) { network.cs[j] = frame_next.cs[j]; network.sn[j] = frame_next.sn[j]; network.fb[j] = frame_next.fb[j]; }
  for (int g = 0; g < 2; g++) network.damp[g] = frame_next.damp[g];
  now_frame = frame_next;
  dry_g = DryTarget(KnobScaled(KNOB_6)); wet_g = WetTarget(KnobScaled(KNOB_6));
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
  terrarium.SetLed(LED_2, led_pulse);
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
