// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// CALABI - a spectral memory folded through five sheets of a hidden surface
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Your playing is split into its frequencies and written onto five sheets of a curved surface that winds round
// and round. Reading heads travel the same path at an offset, so what comes back is your sound with its
// frequencies folded, swapped and remembered.
//
// CONTROLS
//   KNOB_1 (A1) Level       output volume: CCW silent, noon unity, CW +12 dB
//   KNOB_2 (A2) Rate        how fast the heads travel round the surface
//   KNOB_3 (A3) Fold        how many times the spectrum folds over on itself
//   KNOB_4 (A4) Offset      how far the reading heads trail the writing heads
//   KNOB_5 (A5) Persistence how long the sheets remember, and how much of what they read is written back
//   KNOB_6 (A6) Mix         dry to wet. The dry stays full up to noon, then gives way
//   SWITCH_1 (D10) Preserve off = the spectrum is folded and moved around, on = every frequency stays put
//   SWITCH_2 (D9)  Transport the travel of the heads pushes the phase along, so the wet drifts and smears
//   SWITCH_3 (D8)  Prism    each head also reads narrow slices of the opposite sheets
//   SWITCH_4 (D7)  Invert   the reading heads read the spectrum upside down
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Freeze: tap = on/off, hold = only while held. The sheets stop being written; the heads
//                  keep reading what's there
//   LED_1          on = effect on
//   LED_2          on = frozen
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] ----------------------------------------------------------------> [5 Mix]
//   wet: [0] > [1 Window + FFT] > [2 Write the sheets] > [3 Read the sheets] > [4 Phase + inverse FFT] > [5 Mix]
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//   [3] also feeds back into [2] (Persistence)
//
// HOW IT WORKS
//   Every 256 samples a 1024-sample window of your playing is turned into its frequencies (141 Hz to 8 kHz).
//   The surface is a slice of a five-sheeted curve, worked out once at power-up. Five writing heads ride it, one per
//   sheet, and each decides where on its sheet every frequency lands. Five reading heads ride behind them.
//   What they read is turned back into sound and overlapped into a smooth stream. The work of each window is
//   spread evenly over its 256 samples, so the audio load stays flat.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU: about 140,000-163,000 instructions per 1 ms block, peaks near 202,000 (emulated M7, not timed)
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead). The wet comes 27 ms behind it: that's how long one window
//   takes to collect. Set DRY_ALIGN = true to delay the dry to match (smoother blend, but you feel the delay).
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
// =============================================================================
#pragma GCC optimize ("O3")   // full speed for this sketch whatever the Tools -> Optimize menu says
#include "DaisyDuino.h"
struct Complex; struct Cell; struct Params; struct Geo;   // for the Arduino IDE's auto-generated prototypes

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

// --- 2-3 The surface (KNOB_2..KNOB_5) ----------------------------------------------------------------
const float BRANCH_RADIUS     = 0.36f;    // shape of the surface; bigger = wilder head paths. Safe 0.05..0.5
const float RATE_MIN          = 0.025f;   // laps per second at KNOB_2 CCW. Safe 0.01..0.2
const float RATE_MAX          = 2.4f;     // laps per second at CW. Safe 0.5..4
const float FOLD_MIN          = 1.0f;     // folds at KNOB_3 CCW. Safe 1..2
const float FOLD_MAX          = 3.8f;     // folds at CW. Safe 2..6
const float OFFSET_MAX        = 0.95f;    // KNOB_4 CW: how far behind the readers trail, a share of one lap. Safe 0..1
const float MEMORY_MIN_MS     = 20.0f;    // ms the sheets remember at KNOB_5 CCW. Safe 10..100
const float MEMORY_MAX_MS     = 800.0f;   // ms at CW. Safe 200..2000
const float RECIRC_MAX        = 0.80f;    // KNOB_5 CW: share of each read written back. Under 1. Safe 0..0.9
const float PHASE_TRAVEL      = 0.7f;     // SW2: how hard the head travel pushes the phase (radians a window). Safe 0..2
const float PRISM_SHEAR       = 0.68f;    // SW3: how far the opposite-sheet reads slide. Safe 0..1
const float PRISM_QUAD        = 0.25f;    // SW3: and how much they wobble. Safe 0..0.5
const float MODE_GLIDE_MS     = 45.0f;    // ms, SW1..SW4 blend over this. Safe 20..200
const float FREEZE_GLIDE_MS   = 70.0f;    // ms, Freeze fades in over this. Safe 20..300

// --- 5 Mix (KNOB_6) -----------------------------------------------------------------------------
const bool  DRY_ALIGN         = false;    // true = delay the dry 27 ms to line up with the wet
const float MIX_DRY_HOLD      = 0.50f;    // KNOB_6 position where the dry starts to fade. Safe 0.3..1
const float WET_FOLD_GAIN     = 3.0f;     // the wet's gain with SW1 off (folding spreads the energy). Safe 1..5
const float WET_PRESERVE_GAIN = 1.7f;     // with SW1 on. Safe 0.5..3
const float WET_MAKEUP_DB     = 0.0f;   // dB on the wet, so Mix CW sits near the dry. Safe -6..+8
// Level matching, dB on the wet so Persistence and Fold don't jump the volume:
// [SW1 off / on][Persistence CCW, noon, CW][Fold CCW, noon, CW]; in between is blended.
const float LEVEL_MATCH_DB[2][3][3] = {
  {{-2.0f, 1.0f, 2.5f}, {-0.5f, 3.0f, 5.5f}, {13.0f, 17.5f, 19.0f}},
  {{-1.5f, -1.5f, -1.5f}, {1.5f, 1.5f, 1.5f}, {15.0f, 15.0f, 15.0f}}
};

// --- 6 Output (KNOB_1) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 0.0f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 25.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 8000..20000
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------------
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap, longer = hold (both footswitches). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_LEVEL = KNOB_1, K_RATE = KNOB_2, K_FOLD = KNOB_3, K_OFFSET = KNOB_4, K_PERSIST = KNOB_5, K_MIX = KNOB_6;
const int SW_PRESERVE = SWITCH_1, SW_TRANSPORT = SWITCH_2, SW_PRISM = SWITCH_3, SW_INVERT = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const float SR = 48000.0f, CY_PI = 3.14159265358979323846f, CY_TAU = 2.0f * CY_PI;
const int FFT_N = 1024, HOP = FFT_N / 4, BINS = FFT_N / 2 + 1;   // 1024-point windows, a new one every 256 samples
const int RING = 2048, LATENCY = FFT_N + HOP, SHEETS = 5, GEOM_N = 2048;
const int LOW_BIN = 3, HIGH_BIN = 170, CELLS = HIGH_BIN - LOW_BIN + 1;   // 141 Hz .. 7969 Hz
const float INV_FFT = 1.0f / FFT_N, OLA_GAIN = 2.0f / 3.0f;   // Hann in and out, 4x overlap sums to 1.5
float sample_rate = 48000.0f, block_ms = 1.0f;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float Blend(float a, float b, float t) { return a + (b - a) * t; }
float Match3(const float *m, float k) { return k < 0.5f ? Blend(m[0], m[1], 2.0f * k) : Blend(m[1], m[2], 2.0f * k - 1.0f); }
float Match9(const float (*m)[3], float ka, float kb) {
  const float r[3] = {Match3(m[0], kb), Match3(m[1], kb), Match3(m[2], kb)};
  return Match3(r, ka);
}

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

// ---- Complex numbers and small helpers
struct Complex { float r, i; };
Complex Mul(Complex a, Complex b) { return {a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r}; }
Complex Add(Complex a, Complex b) { return {a.r + b.r, a.i + b.i}; }
Complex Scale(Complex a, float g) { return {a.r * g, a.i * g}; }
Complex Div(Complex a, Complex b) { const float d = b.r * b.r + b.i * b.i; return {(a.r * b.r + a.i * b.i) / d, (a.i * b.r - a.r * b.i) / d}; }
float Mag(Complex a) { return sqrtf(a.r * a.r + a.i * a.i); }
float WrapPi(float x) { while (x > CY_PI) x -= CY_TAU; while (x < -CY_PI) x += CY_TAU; return x; }
float Triangle(float x) { x -= 2.0f * floorf(x * 0.5f); return 1.0f - fabsf(x - 1.0f); }   // folds 0..2 into 0..1..0
float CircLerp(float a, float b, float t) { return WrapPi(a + t * WrapPi(b - a)); }
float FastArg(float y, float x) {                     // atan2, polynomial (error about 1.2e-5 rad)
  const float ax = fabsf(x), ay = fabsf(y); const bool steep = ay > ax;
  const float z = fminf(ax, ay) / fmaxf(1e-20f, fmaxf(ax, ay)), q = z * z;
  float a = z * (0.9998660f + q * (-0.3302995f + q * (0.1801410f + q * (-0.0851330f + q * 0.0208351f))));
  if (steep) a = CY_PI * 0.5f - a;
  if (x < 0.0f) a = CY_PI - a;
  return y < 0.0f ? -a : a;
}

// ---- The surface: a slice of the Fermat quintic 1 + z1^5 + z2^5 = 0, with z1 = -1 + r e^(i theta). Going round once
//      steps to the next of its five sheets; five laps bring you home. Each point stores where it is and how
//      sharply the path bends there. Worked out once at power-up.
struct Geo { float x, y, k; };
struct Surface {
  Geo tab[GEOM_N];
  void Init() {
    float last = 0.0f, unwrapped = 0.0f;
    const float bound = powf(powf(1.0f + BRANCH_RADIUS, 5.0f) - 1.0f, 0.2f);
    for (int j = 0; j < GEOM_N; ++j) {
      const float theta = 5.0f * CY_TAU * (float)j / GEOM_N;
      const Complex a = {BRANCH_RADIUS * cosf(theta), BRANCH_RADIUS * sinf(theta)}, z = {a.r - 1.0f, a.i};
      const Complex z2 = Mul(z, z), z4 = Mul(z2, z2), z5 = Mul(z4, z), z3 = Mul(z2, z);
      const Complex w = {-1.0f - z5.r, -z5.i};
      const float arg = atan2f(w.i, w.r);
      if (j == 0) unwrapped = arg; else unwrapped += WrapPi(arg - last);
      last = arg;
      const float rad = powf(Mag(w), 0.2f), ang = unwrapped * 0.2f;
      const Complex root = {rad * cosf(ang), rad * sinf(ang)}, dz = {-a.i, a.r}, ddz = Scale(a, -1.0f);
      const Complex wp = Scale(Mul(z4, dz), -5.0f);
      const Complex wpp = Add(Scale(Mul(z3, Mul(dz, dz)), -20.0f), Scale(Mul(z4, ddz), -5.0f));
      const Complex ratio = Div(wp, w), d = Scale(Mul(root, ratio), 0.2f);
      const Complex dd = Mul(root, Add(Scale(Div(wpp, w), 0.2f), Scale(Mul(ratio, ratio), -0.16f)));
      const float speed = Mag(d), curv = fabsf(d.r * dd.i - d.i * dd.r) / fmaxf(1e-9f, speed * speed * speed);
      tab[j] = {root.r / bound, root.i / bound, curv / (curv + 2.0f)};
    }
  }
  Geo Read(float cycle) const {
    const float p = (cycle - floorf(cycle)) * GEOM_N; const int j = (int)p, k = (j + 1) & (GEOM_N - 1);
    const float t = p - j;
    return {Blend(tab[j].x, tab[k].x, t), Blend(tab[j].y, tab[k].y, t), Blend(tab[j].k, tab[k].k, t)};
  }
};
Surface surface;

// ---- Controls the spectral engine picks up once per window
struct Params { float rate, fold, offset, memory_ms, recirc, preserve, transport, prism, invert, freeze, trim; };

// ---- 1-4 The spectral engine. A memory cell holds a frequency's magnitude and its phase step (as a vector).
struct Cell { float m, r, i; };
Cell MixCell(Cell a, Cell b, float t) { return {Blend(a.m, b.m, t), Blend(a.r, b.r, t), Blend(a.i, b.i, t)}; }
float in_ring[RING], out_ring[RING];
struct SpectralEngine {
  Complex fft[FFT_N], roots[FFT_N / 2];
  uint16_t reversed[FFT_N];
  float window[FFT_N], prev[BINS], phase[BINS];
  float mass[SHEETS][CELLS];
  Cell memory[SHEETS][CELLS], target[SHEETS][CELLS], feedback[CELLS], source[CELLS];
  Geo writer[SHEETS], reader[SHEETS];
  unsigned clock = 0, frame_start = 0;
  int slice = 0, stage = 0, butterfly = 0;
  float cycle = 0.0f, keep = 0.0f, freeze = 0.0f, mode[4] = {}, frame_gain = 1.0f;
  float mode_coef = 0.0f, freeze_coef = 0.0f;
  Params p = {};
  void Init() {
    memset(in_ring, 0, sizeof(in_ring)); memset(out_ring, 0, sizeof(out_ring)); memset(memory, 0, sizeof(memory));
    memset(feedback, 0, sizeof(feedback)); memset(prev, 0, sizeof(prev)); memset(phase, 0, sizeof(phase));
    reversed[0] = 0;
    for (int k = 1; k < FFT_N; ++k) reversed[k] = (reversed[k >> 1] >> 1) | ((k & 1) * (FFT_N / 2));
    // Hann in and Hann out: both ends fade with zero slope, so a frame that doesn't line up with its neighbours
    // (folding, freezing) can't leave a corner in the output
    for (int k = 0; k < FFT_N; ++k) window[k] = 0.5f - 0.5f * cosf(CY_TAU * k / FFT_N);
    for (int k = 0; k < FFT_N / 2; ++k) roots[k] = {cosf(-CY_TAU * k / FFT_N), sinf(-CY_TAU * k / FFT_N)};
    mode_coef = 1.0f - expf(-(float)HOP / (SR * MODE_GLIDE_MS * 0.001f));
    freeze_coef = 1.0f - expf(-(float)HOP / (SR * FREEZE_GLIDE_MS * 0.001f));
  }
  Complex Twiddle(int k) const {
    k &= FFT_N - 1;
    if (k < FFT_N / 2) return {roots[k].r, -roots[k].i};
    return {-roots[k - FFT_N / 2].r, roots[k - FFT_N / 2].i};
  }
  Complex Unit(float angle) const {                   // e^(i angle) from the twiddle table
    const float q = angle * (FFT_N / CY_TAU); const int k = (int)floorf(q); const float t = q - k;
    const Complex a = Twiddle(k), b = Twiddle(k + 1);
    return {Blend(a.r, b.r, t), Blend(a.i, b.i, t)};
  }
  void Begin(const Params &np) {                      // start of a window: move the heads, glide the switches
    p = np;
    mode[0] += mode_coef * (p.preserve - mode[0]); mode[1] += mode_coef * (p.transport - mode[1]);
    mode[2] += mode_coef * (p.prism - mode[2]); mode[3] += mode_coef * (p.invert - mode[3]);
    freeze += freeze_coef * (p.freeze - freeze);
    if (p.freeze > 0.5f && freeze > 0.999f) freeze = 1.0f;
    cycle += p.rate * HOP / (SR * SHEETS);
    if (cycle >= 1.0f) cycle -= 1.0f;
    for (int j = 0; j < SHEETS; ++j) {
      writer[j] = surface.Read(cycle + (float)j / SHEETS);
      reader[j] = surface.Read(cycle + ((float)j + p.offset) / SHEETS);
    }
    keep = expf(-1000.0f * HOP / (SR * p.memory_ms));
    frame_gain = p.trim * Blend(WET_FOLD_GAIN, WET_PRESERVE_GAIN, mode[0]);
    frame_start = clock - FFT_N; stage = butterfly = 0;
  }
  void FFTChunk(bool inverse, int chunk) {            // 48 chunks = the 5120 butterflies of one transform
    const int count = (chunk + 1) * 5120 / 48 - chunk * 5120 / 48;
    for (int q = 0; q < count; ++q) {
      const int half = 1 << stage, j = butterfly & (half - 1), i = ((butterfly - j) << 1) + j;
      Complex w = roots[j * (FFT_N >> (stage + 1))];
      if (inverse) w.i = -w.i;
      const Complex u = fft[i], v = Mul(w, fft[i + half]);
      fft[i] = Add(u, v); fft[i + half] = {u.r - v.r, u.i - v.i};
      if (++butterfly == FFT_N / 2) { butterfly = 0; ++stage; }
    }
  }
  float Address(int k, Geo g, bool read) const {      // where on a sheet frequency k lands
    const float raw = (float)k / (CELLS - 1);
    const float offset = 0.40f * g.x + 0.17f * g.y;
    const float base = Blend(Triangle(p.fold * raw + offset), raw, mode[0]);
    const float inverted = Blend(Triangle(1.0f - raw + offset), 1.0f - raw, mode[0]);   // SW4: read it upside down
    return (read ? Blend(base, inverted, mode[3]) : base) * (CELLS - 1);
  }
  Cell ReadCell(int sheet, float q) const {
    q = fclamp(q, 0.0f, CELLS - 1); const int l = (int)q, h = l < CELLS - 1 ? l + 1 : l;
    return MixCell(memory[sheet][l], memory[sheet][h], q - l);
  }
  void Analyze(int k) {                               // 1: magnitude and phase step of each frequency
    const int bin = k + LOW_BIN;
    const float ph = FastArg(fft[bin].i, fft[bin].r), adv = CY_PI * 0.5f * (bin & 3);
    const float r = WrapPi(ph - prev[bin] - adv), m = Mag(fft[bin]);
    prev[bin] = ph;
    const Complex u = Unit(r);
    source[k] = MixCell({m, m * u.r, m * u.i}, feedback[k], p.recirc);   // KNOB_5: some of the last read goes back in
    for (int j = 0; j < SHEETS; ++j) { target[j][k] = {0.0f, 0.0f, 0.0f}; mass[j][k] = 0.0f; }
  }
  void Deposit(int k) {                               // 2: each writing head spreads frequency k onto its sheet
    if (freeze >= 1.0f) return;
    for (int j = 0; j < SHEETS; ++j) {
      const float q = Address(k, writer[j], false), f = q - (int)q; const int l = (int)q, h = l < CELLS - 1 ? l + 1 : l;
      const float g = 0.75f + 0.25f * writer[j].y; const Cell v = source[k];
      target[j][l].m += v.m * g * (1.0f - f); target[j][l].r += v.r * g * (1.0f - f); target[j][l].i += v.i * g * (1.0f - f); mass[j][l] += 1.0f - f;
      target[j][h].m += v.m * g * f; target[j][h].r += v.r * g * f; target[j][h].i += v.i * g * f; mass[j][h] += f;
    }
  }
  void Commit(int k) {                                // 2: the sheets take in the new writes at the memory rate
    const float amount = (1.0f - keep) * (1.0f - freeze);
    for (int j = 0; j < SHEETS; ++j) {
      const float v = 1.0f / fmaxf(1.0f, mass[j][k]); const Cell a = target[j][k];
      memory[j][k] = MixCell(memory[j][k], {a.m * v, a.r * v, a.i * v}, amount);
      if (memory[j][k].m < 1e-12f) memory[j][k] = {0.0f, 0.0f, 0.0f};
    }
  }
  Cell PrismRead(int j, int other, float q) const {   // SW3: a read from an opposite sheet, slid by the geometry
    const float shift = PRISM_SHEAR * (reader[j].x - writer[other].x) + PRISM_QUAD * (reader[j].y - writer[other].y);
    return ReadCell(other, Triangle(q / (CELLS - 1) + shift) * (CELLS - 1));
  }
  void Synthesize(int k) {                            // 3-4: the reading heads, then the phase of the output
    const int bin = k + LOW_BIN;
    Cell plain = {0, 0, 0}, prism = {0, 0, 0};
    float weight = 0.0f, wprism = 0.0f, transport = 0.0f;
    for (int j = 0; j < SHEETS; ++j) {
      const float q = Address(k, reader[j], true);
      const Cell a = ReadCell(j, q);
      const float x = (float)k / (CELLS - 1), center = 0.5f + 0.5f * reader[j].x;
      const float shape = fmaxf(0.12f, 1.0f - 2.1f * fabsf(x - center));
      const float g = (0.65f + 0.35f * shape) * (0.7f + 0.3f * reader[j].k) / (1.0f + 0.12f * j);
      plain.m += g * a.m; plain.r += g * a.r; plain.i += g * a.i; weight += g;
      transport += g * (reader[j].y - writer[j].y);
      if (mode[2] > 0.001f) {                         // SW3: narrow slices of the two opposite sheets
        const int u = (j + 2) % SHEETS, v = (j + 3) % SHEETS;
        const Cell c = MixCell(PrismRead(j, u, q), PrismRead(j, v, q), 0.5f + 0.45f * reader[j].y);
        const float h = 0.03f + shape * shape * shape * shape;
        prism.m += h * c.m; prism.r += h * c.r; prism.i += h * c.i; wprism += h;
      }
    }
    plain = {plain.m / weight, plain.r / weight, plain.i / weight};
    if (wprism > 0.0f) prism = {prism.m / wprism, prism.r / wprism, prism.i / wprism}; else prism = plain;
    const Cell a = MixCell(plain, prism, mode[2]);
    feedback[k] = a;
    const float adv = CY_PI * 0.5f * (bin & 3);
    const float r = FastArg(a.i, a.r);
    const float stored = fmaxf(mode[3], fmaxf(mode[1], freeze));   // how much the phase follows the memory
    // SW4 mirrors the phase step too; SW2 adds the head travel
    phase[bin] = WrapPi(phase[bin] + adv + stored * Blend(r, -r, mode[3]) + mode[1] * PHASE_TRAVEL * transport / weight);
    phase[bin] = CircLerp(phase[bin], prev[bin], 1.0f - stored);    // otherwise follow your live phase
    const float lobe = Unit(CY_PI * (3.0f * (float)k / (CELLS - 1) + reader[0].x)).r;
    const float comb = 0.03f + 0.97f * lobe * lobe * lobe * lobe;   // SW3 also cuts the output into a comb
    const float gain = frame_gain * Blend(1.0f, 2.5f * comb, mode[2]);
    fft[bin] = Scale(Unit(phase[bin]), a.m * gain);
    fft[FFT_N - bin] = {fft[bin].r, -fft[bin].i};
  }
  // One sample in, one out. Each sample also does 1/256th of the window's work (a slice), so the load stays flat:
  //   0-7 window in, 8-55 FFT, 56-79 analyze, 80-111 write, 112-127 commit, 128-191 read, 192-199 tidy,
  //   200-247 inverse FFT, 248-255 overlap-add out
  float Process(float x, const Params &np, float &aligned_dry) {
    const unsigned idx = clock & (RING - 1);
    aligned_dry = in_ring[(clock - LATENCY) & (RING - 1)];
    in_ring[idx] = x;
    const float y = out_ring[idx]; out_ring[idx] = 0.0f;
    if (slice == 0) Begin(np);
    if (slice < 8) { const int b = slice * 128; for (int j = b; j < b + 128; ++j) fft[reversed[j]] = {in_ring[(frame_start + j) & (RING - 1)] * window[j], 0.0f}; }
    else if (slice < 56) FFTChunk(false, slice - 8);
    else if (slice < 80) { const int q = slice - 56; for (int k = q * CELLS / 24; k < (q + 1) * CELLS / 24; ++k) Analyze(k); }
    else if (slice < 112) { const int q = slice - 80; for (int k = q * CELLS / 32; k < (q + 1) * CELLS / 32; ++k) Deposit(k); }
    else if (slice < 128) { const int q = slice - 112; for (int k = q * CELLS / 16; k < (q + 1) * CELLS / 16; ++k) Commit(k); }
    else if (slice < 192) { const int q = slice - 128; for (int k = q * CELLS / 64; k < (q + 1) * CELLS / 64; ++k) Synthesize(k); }
    else if (slice < 200) {
      const int q = slice - 192;
      if (q < 4) {                                    // clear the frequencies outside 141 Hz .. 8 kHz
        for (int k = q * BINS / 4; k < (q + 1) * BINS / 4; ++k)
          if (k < LOW_BIN || k > HIGH_BIN) { fft[k] = {0, 0}; if (k && k < FFT_N / 2) fft[FFT_N - k] = {0, 0}; }
      } else {                                        // bit-reverse for the inverse FFT
        for (int k = (q - 4) * FFT_N / 4; k < (q - 3) * FFT_N / 4; ++k)
          if (k < reversed[k]) { const Complex v = fft[k]; fft[k] = fft[reversed[k]]; fft[reversed[k]] = v; }
      }
      if (q == 7) stage = butterfly = 0;
    }
    else if (slice < 248) FFTChunk(true, slice - 200);
    else { const int b = (slice - 248) * 128; for (int j = b; j < b + 128; ++j) out_ring[(frame_start + LATENCY + j) & (RING - 1)] += fft[j].r * window[j] * INV_FFT * OLA_GAIN; }
    ++clock; slice = (slice + 1) & (HOP - 1);
    return y;
  }
};
SpectralEngine engine;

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

// The footswitches. A tap flips the state when you let go, a hold flips it only while held.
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
struct FootLatch {
  TapHold sw; bool latched = false;
  bool Update(bool raw) {
    const bool was = sw.stable;
    sw.Update(raw);
    if (was && !sw.stable && sw.tapped) latched = !latched;
    return (sw.stable && sw.holding) ? !latched : latched;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
FootLatch bypass_fs, freeze_fs;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
bool frozen = false;
float mix_s = 0.5f, level_s = 1.0f, wet_makeup = 1.0f, glide_coef = 0.001f;

Params ReadControls() {
  const float persist = KnobScaled(K_PERSIST), fold = KnobScaled(K_FOLD);
  const bool preserve = terrarium.Switch(SW_PRESERVE);
  Params q;
  q.rate = RATE_MIN * powf(RATE_MAX / RATE_MIN, KnobScaled(K_RATE));
  q.fold = Blend(FOLD_MIN, FOLD_MAX, fold);
  q.offset = OFFSET_MAX * KnobScaled(K_OFFSET);
  q.memory_ms = MEMORY_MIN_MS * powf(MEMORY_MAX_MS / MEMORY_MIN_MS, persist);
  q.recirc = RECIRC_MAX * persist * persist;
  q.preserve = preserve ? 1.0f : 0.0f;
  q.transport = terrarium.Switch(SW_TRANSPORT) ? 1.0f : 0.0f;
  q.prism = terrarium.Switch(SW_PRISM) ? 1.0f : 0.0f;
  q.invert = terrarium.Switch(SW_INVERT) ? 1.0f : 0.0f;
  q.freeze = frozen ? 1.0f : 0.0f;
  q.trim = DbToGain(Match9(LEVEL_MATCH_DB[preserve ? 1 : 0], persist, fold));
  return q;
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
  terrarium.Process();
  terrarium.SetEffectOn(!bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));   // latched = bypassed
  frozen = freeze_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));
  gate.Update();
  const Params q = ReadControls();
  const float mix = KnobScaled(K_MIX), level = LevelTarget(KnobScaled(K_LEVEL));
  for (size_t i = 0; i < size; ++i) {
    const float x = gate.Process(in_cond.Process(in[0][i]));                    // 0
    float aligned;
    const float wet = engine.Process(x, q, aligned);                            // 1-4
    const float dry = DRY_ALIGN ? aligned : x;
    fonepole(mix_s, mix, glide_coef); fonepole(level_s, level, glide_coef);
    const float dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix_s);           // 5
    const float safe = limiter.Process(level_s * out_cond.Process(dry_g * dry + mix_s * wet_makeup * wet));   // 6
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
  }
  terrarium.SetLed(LED_2, frozen);
  const uint32_t cpu_used = CpuNow() - cpu_t0;                                 // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  block_ms = 1000.0f * (float)DAISY.AudioBlockSize() / sample_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);          // FootLatch runs it: tap or hold
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  glide_coef = CoefFromMs(30.0f, sample_rate);
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  surface.Init();                                    // the surface, once
  engine.Init();
  terrarium.Process();
  mix_s = KnobScaled(K_MIX); level_s = LevelTarget(KnobScaled(K_LEVEL));
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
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
