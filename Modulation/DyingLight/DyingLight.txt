// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// DYING LIGHT - a swarm-synchronised spectral flanger
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. Single file.
//
// Your sound is split (FFT) into 16 zones from bass to treble. Each zone gets its own
// flange comb, and each comb is swept by its own "firefly" - an oscillator that is
// pulled toward the others' timing (the Kuramoto model of fireflies flashing in sync).
// Low Coupling: every zone sweeps on its own, a shimmering, many-layered flange.
// High Coupling: the swarm locks and the zones join into one full-range jet. Around noon
// it sits on the edge, catching and losing sync. The combs are drawn straight into the
// spectrum, so they move without any pitch wobble. After the combs, a little three-band
// drive breathes with the flock. Latency: 15.7 ms (dry included).
//
// CONTROLS
//   KNOB_1 Rate        the swarm's average sweep speed, 0.03-5 Hz
//   KNOB_2 Coupling    how hard the fireflies pull together. CCW = every zone free,
//                      noon = the edge of sync, CW = locked into one sweep
//   KNOB_3 Spread      how different the fireflies' own speeds are, 0-60%
//   KNOB_4 Manual      Flange: where the combs sit, 0.3-6 ms of delay.
//                      Phase: how many notches, 1-6
//   KNOB_5 Resonance   adds copies to the comb: CCW = classic flange (dry + one copy),
//                      CW = sharp ringing peaks and wide notches. Never clips
//   KNOB_6 Depth       dry to full comb, and how much of the flock drive comes in (CCW = clean)
//   SWITCH_1 (D10)     Mode: off = Flange (dry + delayed copies, evenly spaced notches),
//                      on = Phase (each zone a phaser: notches spaced by pitch, swept by
//                      the same fireflies)
//   SWITCH_2 (D9)      Wide: sweep travels 2 octaves (off) or 4 (on)
//   SWITCH_3 (D8)      Flash: real firefly sync (pulse-coupled) - each zone swoops when
//                      its firefly flashes, and flashes nudge each other into step
//   SWITCH_4 (D7)      Pitch lock: the sweep centres on the note you play (Flange: the
//                      combs line up with your harmonics; Phase: the notches gather round it)
//   FOOTSWITCH_1       bypass (LED_1)
//   FOOTSWITCH_2       tap = Scatter (throws the fireflies to random phases, then hear them
//                      find each other again), hold = freeze the swarm
//   LED_2              flashes when the swarm flashes together (dark when out of sync),
//                      solid while frozen
//
// SIGNAL FLOW
//   in > 0 Conditioning + gate > 1 FFT (512 frames, padded to 1024) > 2 Swarm sweeps 16 zone combs
//      > 3 Comb mask (Resonance, Depth, level match) > 4 Inverse FFT
//      > 5 Flock drive (low / mid / high soft saturation, each band's drive breathing with
//        the fireflies that sweep it) > 6 Conditioning + limiter > 7 Bypass > out
//
// Tweak values in the TWEAK ZONE only. Each shows its unit and a safe range.
// =============================================================================
#include "DaisyDuino.h"

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- 0 Conditioning (in and out) and soft gate ------------------------------------------
const float INPUT_LOWCUT_HZ   = 25.0f;    // Hz, rumble and DC cut. Safe 10..60
const float INPUT_HICUT_HZ    = 18000.0f; // Hz, ultrasonic cut. Safe 10000..20000
const float PRE_BOOST_DB      = 0.0f;     // dB, gain into the pedal. Safe -12..+18
const float POST_BOOST_DB     = 0.0f;     // dB, gain at the output, before the limiter. Safe -12..+12
const float GATE_THRESHOLD_DB = -65.0f;   // dBFS, hiss below this is turned down. Safe -90..-50
const float GATE_RATIO        = 2.0f;     // gate strength. Safe 1.5..4
const float GATE_RANGE_DB     = 18.0f;    // dB, most it turns down (never a hard mute). Safe 6..40
const float GATE_DETECT_MS    = 30.0f;    // ms. Safe 10..100
const float GATE_OPEN_MS      = 0.1f;     // ms. Safe 0.05..2
const float GATE_CLOSE_MS     = 150.0f;   // ms. Safe 50..500

// --- 1 Zones -------------------------------------------------------------------------------
const float ZONE_LOW_HZ       = 100.0f;   // Hz, centre of the lowest zone (everything below rides with it). Safe 60..300
const float ZONE_HIGH_HZ      = 12000.0f; // Hz, centre of the highest zone. Safe 4000..16000

// --- 2 Swarm -------------------------------------------------------------------------------
const float RATE_MIN_HZ       = 0.03f;    // Hz, average sweep at Rate CCW. Safe 0.01..0.2
const float RATE_MAX_HZ       = 5.0f;     // Hz, at Rate CW. Safe 1..8
const float SPREAD_MAX        = 0.6f;     // fireflies' own speeds differ by up to +-60% at Spread CW. Safe 0.1..1
const float COUPLING_MAX      = 2.0f;     // Coupling CW = this many times the pull needed to lock
                                          // (so noon sits right on the edge). Safe 1.2..4
const float SYNC_MIN_PULL_HZ  = 0.25f;    // Hz, least pull at Coupling CW, so even a slow, barely spread swarm locks
                                          // within a couple of seconds. Safe 0.05..1
const float FLASH_PULL_MAX    = 0.025f;    // Flash mode: how far one flash nudges the others at Coupling CW
                                          // (grows with Spread, so wide swarms still lock). Safe 0.02..0.15
const float FLASH_SHAPE       = 3.0f;     // Flash mode: firefly charge curve (higher = syncs faster). Safe 1..6
const float FLASH_DECAY       = 0.35f;    // Flash mode: share of a cycle the swoop takes to fall back. Safe 0.1..0.8
const float FLASH_RISE_MS     = 40.0f;    // ms, Flash mode: how fast a zone swoops up when it flashes. Safe 20..150
const float SYNC_LED_LEVEL    = 0.7f;     // swarm sync (0..1) above which LED_2 flashes with it. Safe 0.4..0.95

// --- 3 Combs -------------------------------------------------------------------------------
const float MANUAL_MIN_MS     = 0.3f;     // Flange: comb centre at Manual CCW (ms of delay). Safe 0.15..1
const float MANUAL_MAX_MS     = 6.0f;     // Flange: at Manual CW. Safe 2..10
const float COMB_MIN_MS       = 0.1f;     // Flange: shortest comb a sweep reaches; a wide sweep slides to fit. Safe 0.05..0.3
const float COMB_MAX_MS       = 10.0f;    // Flange: longest (10.7 ms is the FFT's limit). Safe 4..10
const float COMB_TAIL_MAX     = 0.94f;    // share of a frame Resonance's extra copies may reach (keeps them clean). Safe 0.5..0.98
const float PHASE_NOTCHES_MIN = 1.0f;     // Phase: notches at Manual CCW. Safe 1..3
const float PHASE_NOTCHES_MAX = 6.0f;     // Phase: notches at Manual CW. Safe 3..10
const float PHASE_CENTRE_HZ   = 700.0f;   // Hz, Phase: where the sweep is centred (Pitch lock: your note). Safe 200..2000
const float PHASE_CORNER_MAX_HZ = 9000.0f;// Hz, Phase: highest the sweep goes. Safe 3000..14000
const float PHASE_ORDER_MAX   = 3.0f;     // Phase: most copies Resonance adds (each one stretches the phaser). Safe 1..4
const float WIDTH_NARROW_OCT  = 2.0f;     // sweep width with Wide off, octaves. Safe 0.5..3
const float WIDTH_WIDE_OCT    = 4.0f;     // with Wide on. Safe 2..6
const float RESONANCE_MAX     = 8.0f;     // copies in the comb at Resonance CW (1 = classic flange: dry + one copy).
                                          // More = sharper peaks, wider notches. Safe 2..12
const float LEVEL_MATCH_MS    = 250.0f;   // ms, the fine level trim follows your playing this slowly (no pumping). Safe 50..1000
const float LEVEL_MATCH_MAX_DB = 12.0f;   // dB, most the level match lifts (sharp Resonance thins the sound). Safe 0..18
const float BASS_KEEP_HZ      = 120.0f;   // Hz, below this the bass stays clean (24 dB/oct crossover). Safe 60..250
const float TRANSIENT_JUMP_DB = 8.0f;     // dB a new slice must jump over the frame before it to count as a pick. Safe 4..20
const float TRANSIENT_KEEP    = 0.15f;    // comb depth left while a pick passes through (0 = pick fully clean). Safe 0..1
const float SWEEP_SLEW_OCT_S  = 6.0f;     // octaves/s, fastest a comb may move (faster smears in the FFT). Safe 2..15
const int   DELAY_EASE_PASSES = 4;        // smooths each zone's delay into the next (more = cleaner, softer zones). Safe 1..8
const float MODE_FADE_MS      = 60.0f;    // ms, Mode / Flash switches crossfade. Safe 20..200

// --- 4 Pitch lock (SWITCH_4) ------------------------------------------------------------------
const float PITCH_MIN_HZ      = 70.0f;    // Hz, lowest note it follows. Safe 50..100
const float PITCH_MAX_HZ      = 1000.0f;  // Hz, highest. Safe 500..1500
const float PITCH_CONFIDENCE  = 0.6f;     // 0..1, how clearly pitched before it follows (else holds). Safe 0.4..0.9
const float PITCH_GLIDE_MS    = 60.0f;    // ms, combs slide to a new note this fast. Safe 10..300

// --- 5 Flock drive -------------------------------------------------------------------------
const float DRIVE_DB          = 9.0f;     // dB, how hard the saturation is pushed on average. Safe 0..18
const float FLOCK_DRIVE_DB    = 6.0f;     // dB, how far the fireflies swing the drive up and down. Safe 0..12
const float DRIVE_LOW_SPLIT_HZ  = 400.0f; // Hz, low band below this. Safe 150..800
const float DRIVE_HIGH_SPLIT_HZ = 2500.0f;// Hz, high band above this. Safe 1500..5000
const float DRIVE_LOW_TRIM_DB = -6.0f;    // dB, the low band is driven this much less (keeps bass tight). Safe -12..0
const float DRIVE_WARMTH      = 0.15f;    // lopsided clipping for even harmonics (0 = symmetric). Safe 0..0.4
const float DRIVE_FIZZ_HZ     = 7000.0f;  // Hz, the drive's added harmonics are smoothed above this (clean highs stay). Safe 3000..14000
const float DRIVE_MIX         = 1.0f;     // how much of the drive comes in at Depth CW. Safe 0..1

// --- 6 Output -----------------------------------------------------------------------------
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------
const float PARAM_GLIDE_MS    = 40.0f;    // ms knob smoothing. Safe 5..200
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap (Scatter), longer = hold (freeze). Safe 150..600
const float FLASH_LED_MS      = 40.0f;    // ms LED_2 lights per swarm flash. Safe 10..100
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// =============================================================================
// PINS + HARDWARE (Terrarium helper, no need to edit)
//   Knobs A1-A6, switches D10 D9 D8 D7, footswitches D25 D26, LEDs D22 D23. Mono.
// =============================================================================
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

// control jobs
const int K_RATE = KNOB_1, K_COUPLING = KNOB_2, K_SPREAD = KNOB_3, K_MANUAL = KNOB_4, K_RESONANCE = KNOB_5, K_DEPTH = KNOB_6;
const int S_PHASE = SWITCH_1, S_WIDE = SWITCH_2, S_FLASH = SWITCH_3, S_PITCH_LOCK = SWITCH_4;
const int F_SCATTER = FOOTSWITCH_2;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int FRAME = 512;                     // 10.7 ms frames (the latency)
const int FFT_SIZE = 1024;                 // zero-padded: 47 Hz bins, room for 10 ms combs
const int HALF = FFT_SIZE / 2;
const int HOP = 256;                       // a new frame every 5.3 ms (50% overlap)
const int BINS = HALF + 1;
const int ZONES = 16;                      // = fireflies
const float TWO_PI_F = 2.0f * PI_F;
Terrarium terrarium;
float sample_rate = 48000.0f;
float block_size = 48.0f;
float block_ms = 1.0f;

float CoefFromMs(float ms, float rate) { return fminf(1.0f, 1.0f / (ms * 0.001f * rate)); }
float OnePoleCoef(float hz) { return 1.0f - expf(-TWO_PI_F * hz / sample_rate); }
float DbToGain(float db) { return powf(10.0f, db / 20.0f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
// fast approximations for the per-bin mask (plenty accurate for drawing notches)
float FastLog2(float x) {                                          // x > 0, error < 0.03
  union { float f; uint32_t i; } v = {x};
  const float e = (float)((int)((v.i >> 23) & 255) - 128);
  v.i = (v.i & 0x007FFFFFu) | 0x3F800000u;                         // mantissa in [1, 2)
  const float m = v.f;
  return e + (-0.34484843f * m + 2.02466578f) * m - 0.65871759f;
}
float FastExp2(float x) {                                          // error < 0.2%
  if (x < -60.0f) return 0.0f;
  const float fl = floorf(x), f = x - fl;
  union { float f; uint32_t i; } v;
  v.i = (uint32_t)((int)fl + 127) << 23;
  return v.f * (1.0f + f * (0.6960656f + f * (0.2244031f + f * 0.0794292f)));
}
float FastPow(float x, float p) { return x <= 1e-7f ? 0.0f : FastExp2(p * FastLog2(x)); }
float FastCos(float x) {                                           // any x, error < 0.001
  x = x * (1.0f / TWO_PI_F); x -= floorf(x + 0.5f);                // turns, -0.5..0.5
  const float a = fabsf(x);                                        // cos(2 pi a), a in 0..0.5
  const float t = a < 0.25f ? a : 0.5f - a;                        // fold to 0..0.25
  const float t2 = t * t;
  const float c = 1.0f + t2 * (-19.7392088f + t2 * (64.9393940f + t2 * (-85.4568172f + t2 * 60.2446432f)));
  return a < 0.25f ? c : -c;
}
uint32_t rng_state = 22222u;
float Random01() { rng_state = rng_state * 1664525u + 1013904223u; return (float)(rng_state >> 8) * (1.0f / 16777216.0f); }

// 12 dB/oct low cut (high = true) or high cut
struct Pass2 {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Init(bool high, float hz, float rate) {
    const float w0 = TWO_PI_F * hz / rate, c = cosf(w0), al = sinf(w0) * 0.70710678f, na0 = 1.0f + al;
    const float k = high ? (1.0f + c) * 0.5f : (1.0f - c) * 0.5f;
    b0 = k / na0; b1 = (high ? -2.0f * k : 2.0f * k) / na0; b2 = k / na0;
    a1 = -2.0f * c / na0; a2 = (1.0f - al) / na0;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

// 0 / 5 Conditioning
struct Conditioner {
  Pass2 low_cut, high_cut; float gain = 1.0f;
  void Init(float boost_db) { gain = DbToGain(boost_db); low_cut.Init(true, INPUT_LOWCUT_HZ, sample_rate); high_cut.Init(false, INPUT_HICUT_HZ, sample_rate); }
  float Process(float x) { return high_cut.Process(low_cut.Process(x * gain)); }
};

// 0 Soft gate: opens on the first loud sample, closes gently, never a hard mute
struct SoftGate {
  float env = 0.0f, gain = 1.0f, target = 1.0f, env_att = 0.02f, env_rel = 0.001f, open_c = 0.2f, close_c = 0.0001f;
  float open_level = 0.001f;
  void Init() {
    env_att = 1.0f - expf(-1.0f / (0.001f * sample_rate));
    env_rel = 1.0f - expf(-1.0f / (GATE_DETECT_MS * 0.001f * sample_rate));
    open_c = 1.0f - expf(-1.0f / (GATE_OPEN_MS * 0.001f * sample_rate));
    close_c = 1.0f - expf(-1.0f / (GATE_CLOSE_MS * 0.001f * sample_rate));
    open_level = DbToGain(GATE_THRESHOLD_DB);
  }
  void Update() {
    const float under = GATE_THRESHOLD_DB - 20.0f * log10f(env + 1e-9f);
    target = DbToGain(under > 0.0f ? -fminf(GATE_RANGE_DB, under * (GATE_RATIO - 1.0f)) : 0.0f);
  }
  float Process(float x) {
    const float ax = fabsf(x);
    env += (ax > env ? env_att : env_rel) * (ax - env);
    if (env > open_level) target = 1.0f;
    gain += (target > gain ? open_c : close_c) * (target - gain);
    return x * gain;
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

// 1 / 4 Spectral frame: 512-sample Hann frames every 256 samples, zero-padded to 1024 so a
//   comb up to 10 ms long fits without wrapping round, and its echoes only ever land after
//   the note, never before. A frame is captured at the hop, then its work is spread over the
//   next FRAME_STAGES audio blocks (FFT, draw, draw, resynthesise) so no single block runs
//   long. Latency: FRAME + FRAME_STAGES blocks. FRAME_STAGES blocks must fit inside one HOP.
const int FRAME_STAGES = 4;
const int OUT_RING = 2048;
struct SpectralFrame {
  float in_ring[FRAME] = {0}, out_ring[OUT_RING] = {0}, window[FRAME], frame[FFT_SIZE];
  float re[BINS], im[BINS];
  int in_pos = 0, hop_count = 0, latency = FRAME + FRAME_STAGES * 48, stage = 0;
  uint32_t now = 0, frame_start = 0;
  bool due = false;
  RealFft fft;
  void Init(int block) {
    latency = FRAME + FRAME_STAGES * block;
    fft.Init();
    for (int i = 0; i < FRAME; i++) window[i] = 0.5f - 0.5f * cosf(TWO_PI_F * i / FRAME);   // sums to 1 at 50% overlap
    jump = DbToGain(TRANSIENT_JUMP_DB) * DbToGain(TRANSIENT_JUMP_DB); quiet = DbToGain(-60.0f) * DbToGain(-60.0f);
  }
  float Push(float x) {                                            // one sample in, one out
    in_ring[in_pos] = x; in_pos = (in_pos + 1) & (FRAME - 1);
    const int r = (int)((now - (uint32_t)latency) & (OUT_RING - 1));
    const float y = out_ring[r];
    out_ring[r] = 0.0f;                                            // used up: clear for the frames to come
    now++;
    if (++hop_count == HOP) { hop_count = 0; due = true; frame_start = now - FRAME; }
    return y;
  }
  int pick_frames = 0;                                             // frames left that hold a fresh pick
  float jump = 6.3f, quiet = 1e-7f;
  bool Pick() {                                                    // did a pick just land in the newest slice?
    float e_new = 0.0f, e_old = 0.0f;
    for (int i = 0; i < FRAME; i++) {
      const float v = in_ring[(in_pos + i) & (FRAME - 1)];
      if (i >= FRAME - HOP) e_new += v * v; else e_old += v * v;
    }
    e_old /= (float)(FRAME - HOP); e_new /= (float)HOP;
    if (e_new > quiet && e_new > jump * e_old) pick_frames = FRAME / HOP;   // every frame it sits in
    else if (pick_frames > 0) pick_frames--;
    return pick_frames > 0;
  }
  void Capture() {                                                 // at the hop: window + zero pad
    for (int i = 0; i < FRAME; i++) frame[i] = in_ring[(in_pos + i) & (FRAME - 1)] * window[i];
    for (int i = FRAME; i < FFT_SIZE; i++) frame[i] = 0.0f;
    due = false; stage = 1;
  }
  void Analyze() { fft.Forward(frame, re, im); }                   // stage 1
  void ApplyMask(const float* mask_re, const float* mask_im) {
    for (int k = 0; k < BINS; k++) {
      const float a = re[k], b = im[k];
      re[k] = a * mask_re[k] - b * mask_im[k]; im[k] = a * mask_im[k] + b * mask_re[k];
    }
  }
  void Synthesize() {                                              // last stage: inverse + overlap-add
    fft.Inverse(re, im, frame);
    const float scale = 1.0f / (float)HALF;
    for (int i = 0; i < FFT_SIZE; i++) out_ring[(frame_start + (uint32_t)i) & (OUT_RING - 1)] += frame[i] * scale;
  }
};

// 2 Swarm: 16 fireflies, two ways to sync. Kuramoto (smooth): each one's speed is pulled
//   toward the swarm's average timing. Flash (pulse-coupled): each one charges up, flashes,
//   and every flash bumps the others' charge, so they fall into step flash by flash.
//   pos[] (0..1) is where each zone's comb sits in its sweep.
struct Swarm {
  float theta[ZONES], own_speed[ZONES], charge_phase[ZONES], since_flash[ZONES], flash_pos[ZONES];
  float pos[ZONES];
  float order = 0.0f, mean_phase = 0.0f;
  int flashed = 0;                                                 // how many flashed this step
  bool swarm_flash = false;                                        // the synced swarm flashed this step
  void Init() {
    for (int i = 0; i < ZONES; i++) {
      int r = 0;                                                   // bit-reversed order: neighbours get unlike speeds
      for (int b = 1, v = i; b < ZONES; b <<= 1, v >>= 1) r = (r << 1) | (v & 1);
      own_speed[i] = 2.0f * (float)r / (float)(ZONES - 1) - 1.0f;
      since_flash[i] = 10.0f; flash_pos[i] = 0.0f; pos[i] = 0.5f;
    }
    Scatter();
  }
  void Scatter() {
    for (int i = 0; i < ZONES; i++) { theta[i] = TWO_PI_F * Random01(); charge_phase[i] = Random01(); }
  }
  static float Charge(float p)    { return logf(1.0f + (expf(FLASH_SHAPE) - 1.0f) * p) / FLASH_SHAPE; }
  static float PhaseOf(float c)   { return (expf(FLASH_SHAPE * c) - 1.0f) / (expf(FLASH_SHAPE) - 1.0f); }
  void Step(float dt, float rate_hz, float spread, float coupling, float flash_mix, float rise_c) {
    if (dt <= 0.0f) return;                                        // frozen
    // Kuramoto: dtheta = own speed + K r sin(mean - theta)
    float cx = 0.0f, sy = 0.0f;
    for (int i = 0; i < ZONES; i++) { cx += cosf(theta[i]); sy += sinf(theta[i]); }
    const float r = sqrtf(cx * cx + sy * sy) / ZONES, psi = atan2f(sy, cx);
    const float w0 = TWO_PI_F * rate_hz, half_width = fmaxf(spread * w0, 0.05f * w0);
    const float lock = fmaxf((4.0f / PI_F) * half_width, TWO_PI_F * SYNC_MIN_PULL_HZ);   // 4/pi * width = the pull that just locks
    const float pull = coupling * COUPLING_MAX * lock;
    const float old_mean = mean_phase;
    for (int i = 0; i < ZONES; i++) {
      theta[i] += dt * (w0 * (1.0f + spread * own_speed[i]) + pull * r * sinf(psi - theta[i]));
      if (theta[i] >= TWO_PI_F) theta[i] -= TWO_PI_F;
      if (theta[i] < 0.0f) theta[i] += TWO_PI_F;
    }
    // Flash: charge up, flash at full, bump the others
    flashed = 0;
    bool fired[ZONES];
    for (int i = 0; i < ZONES; i++) {
      fired[i] = false;
      charge_phase[i] += dt * rate_hz * (1.0f + spread * own_speed[i]);
      since_flash[i] += dt * rate_hz;
    }
    const float bump = coupling * FLASH_PULL_MAX * (0.5f + 2.0f * spread);
    bool again = true;
    while (again) {
      again = false;
      for (int i = 0; i < ZONES; i++) {
        if (fired[i] || charge_phase[i] < 1.0f) continue;
        fired[i] = true; flashed++; charge_phase[i] = 0.0f; since_flash[i] = 0.0f;
        for (int j = 0; j < ZONES; j++) {
          if (fired[j]) continue;
          const float c = Charge(fminf(charge_phase[j], 1.0f)) + bump;
          charge_phase[j] = c >= 1.0f ? 1.0f : PhaseOf(c);
          if (c >= 1.0f) again = true;
        }
      }
    }
    // flash order: how bunched the charge phases are
    float fx = 0.0f, fy = 0.0f;
    for (int i = 0; i < ZONES; i++) { fx += cosf(TWO_PI_F * charge_phase[i]); fy += sinf(TWO_PI_F * charge_phase[i]); }
    const float flash_order = sqrtf(fx * fx + fy * fy) / ZONES;
    // where each comb sits: Kuramoto = a smooth sweep; Flash = a swoop up and a fall back
    for (int i = 0; i < ZONES; i++) {
      const float swoop = expf(-since_flash[i] / FLASH_DECAY);
      flash_pos[i] += rise_c * (swoop - flash_pos[i]);
      pos[i] = Lerp(0.5f - 0.5f * cosf(theta[i]), flash_pos[i], flash_mix);
    }
    // the swarm "flashes" when it's in step and its average passes the top of the sweep (theta = pi)
    mean_phase = psi;
    const bool kura_flash = r > SYNC_LED_LEVEL && old_mean > 0.0f && mean_phase < 0.0f && old_mean - mean_phase > PI_F;   // passed the top (pi)
    const bool pulse_flash = flashed * 2 >= ZONES || (flashed > 0 && flash_order > SYNC_LED_LEVEL);
    swarm_flash = flash_mix > 0.5f ? pulse_flash : kura_flash;
    order = Lerp(r, flash_order, flash_mix);
  }
};

// 4 Pitch lock: autocorrelation on a 12 kHz copy, spread over many blocks (a few lags each)
const int PITCH_DOWN = 4;                  // 48 kHz -> 12 kHz
const int PITCH_BUF = 1024;                // 85 ms at 12 kHz
const int PITCH_WIN = 512;
const int PITCH_LAGS_PER_BLOCK = 6;
struct PitchTracker {
  float buf[PITCH_BUF] = {0}, snap[PITCH_BUF];
  int pos = 0, down_count = 0, lag = 0, lag_lo = 12, lag_hi = 171, best_lag = 0;
  float best = 0.0f, prev2 = 0.0f, prev1 = 0.0f, energy0 = 0.0f;
  float period_ms = 4.0f;                                          // last confident period
  bool confident = false;
  Pass2 aa;
  void Init() {
    const float rate = sample_rate / PITCH_DOWN;
    aa.Init(false, 0.2f * rate, sample_rate);
    lag_lo = (int)(rate / PITCH_MAX_HZ); lag_hi = (int)(rate / PITCH_MIN_HZ);
    if (lag_hi > PITCH_BUF - PITCH_WIN - 2) lag_hi = PITCH_BUF - PITCH_WIN - 2;
    lag = lag_hi + 1;
  }
  void Push(float x) {
    const float y = aa.Process(x);
    if (++down_count < PITCH_DOWN) return;
    down_count = 0;
    buf[pos] = y; pos = (pos + 1) & (PITCH_BUF - 1);
  }
  float Corr(int l) const {
    float c = 0.0f, e = 0.0f;
    for (int n = 0; n < PITCH_WIN; n++) { c += snap[n] * snap[n + l]; e += snap[n + l] * snap[n + l]; }
    return c / sqrtf(energy0 * e + 1e-12f);
  }
  void Update() {                                                  // once per block
    if (lag > lag_hi) {                                            // start a new search on a fresh snapshot
      for (int n = 0; n < PITCH_BUF; n++) snap[n] = buf[(pos + n) & (PITCH_BUF - 1)];
      energy0 = 0.0f;
      for (int n = 0; n < PITCH_WIN; n++) energy0 += snap[n] * snap[n];
      lag = lag_lo; best = 0.0f; best_lag = 0; prev1 = prev2 = 0.0f;
    }
    for (int k = 0; k < PITCH_LAGS_PER_BLOCK && lag <= lag_hi; k++, lag++) {
      const float c = Corr(lag);
      // first strong peak wins (avoids jumping an octave down)
      if (prev1 > prev2 && prev1 >= c && prev1 > best * 1.1f && best_lag == 0 && prev1 > PITCH_CONFIDENCE) { best = prev1; best_lag = lag - 1; }
      prev2 = prev1; prev1 = c;
    }
    if (lag > lag_hi) {
      confident = best_lag > 0 && energy0 > 1e-6f;
      if (confident) period_ms = 1000.0f * (float)best_lag * PITCH_DOWN / sample_rate;
    }
  }
};

// 3 Comb drawer: each FFT bin belongs to two neighbouring zones (smooth crossover in pitch);
//   each zone's comb is placed by its firefly. Flange: the dry plus copies delayed d, 2d,
//   3d... (Resonance adds copies: sharper peaks, wider notches). Phase: the copy goes through
//   a phaser chain instead, so the notches are spaced by pitch. One gain keeps the level
//   matched to the dry.
struct CombDrawer {
  uint8_t zone[BINS]; float blend[BINS], keep[BINS], tilt[BINS], mask_re[BINS], mask_im[BINS], delay[BINS], corner[BINS];
  float level_gain = 1.0f, trim = 1.0f, level_c = 0.01f, level_max = 4.0f;
  float swing[ZONES] = {0}, max_slew = 0.03f;
  void Init() {
    const float span = log2f(ZONE_HIGH_HZ / ZONE_LOW_HZ);
    for (int k = 0; k < BINS; k++) {
      const float f = fmaxf((float)k * sample_rate / FFT_SIZE, 20.0f);
      const float u = Clamp(log2f(f / ZONE_LOW_HZ) / span * (ZONES - 1), 0.0f, (float)(ZONES - 1) - 0.001f);
      zone[k] = (uint8_t)u;
      blend[k] = 0.5f - 0.5f * cosf(PI_F * (u - (float)zone[k]));
      const float b = Clamp(0.5f * log2f(f / BASS_KEEP_HZ), 0.0f, 1.0f);   // 0 at BASS_KEEP_HZ, 1 two octaves up
      keep[k] = 0.5f + 0.5f * cosf(PI_F * b);                          // 1 = left clean
      tilt[k] = 1.0f / fmaxf((float)k, 1.0f);                           // a pink-ish guide for the level match
      mask_re[k] = 1.0f; mask_im[k] = 0.0f;
    }
    level_c = CoefFromMs(LEVEL_MATCH_MS, sample_rate / HOP);
    max_slew = SWEEP_SLEW_OCT_S * (float)HOP / sample_rate;
    level_max = DbToGain(LEVEL_MATCH_MAX_DB);
  }
  // one zone's harmonic comb at bin k: ((1 + e^-j phi) / 2)^order, blended between whole orders.
  // c, s = cos and sin of half the comb phase (phi / 2) at this bin.
  static void Harmonic(float c, float s, float order, float& out_r, float& out_i) {
    const int whole = (int)order;
    const float frac = order - (float)whole;
    float pr = 1.0f, pi = 0.0f;                                       // B^whole, B = c * (c - j s)
    const float br = c * c, bi = -c * s;
    for (int n = 0; n < whole; n++) { const float t = pr * br - pi * bi; pi = pr * bi + pi * br; pr = t; }
    const float nr = pr * br - pi * bi, ni = pr * bi + pi * br;       // B^(whole + 1)
    out_r = Lerp(pr, nr, frac); out_i = Lerp(pi, ni, frac);
  }
  // Flange: each zone's delay is eased into its neighbours' and the comb's phase
  // is built up bin by bin from it, so every copy really sits d later in time.
  // Phase (a phaser): each zone's copy goes through a chain of allpass stages whose corner the
  // firefly sweeps; notches land where the chain turns the copy upside down. Both only ever
  // ring after the note, never before. centre_ms / centre_hz: where the sweep sits.
  // the frame's settings, held from Prepare() through Finish()
  float b_stages = 2.0f, b_mix = 0.0f, b_depth = 0.0f, harm_order = 1.0f, phaser_order = 1.0f;
  bool flange_on = true, phase_on = false;
  float half_phase = 0.0f, half_phaser = 0.0f, lag_prev = 0.0f;     // half the copies' phase, built up bin by bin from 0
  float e_in = 0.0f, e_out = 0.0f, t_in = 0.0f, t_out = 0.0f;
  void Prepare(const float* pos, float centre_ms, float centre_hz, float width_oct, float stages, float phase_mix,
               float order, float depth) {
    const float tail = COMB_TAIL_MAX * (float)FRAME;                  // samples the copies may reach
    phaser_order = fminf(order, PHASE_ORDER_MAX);
    const float corner_floor = phaser_order * stages * sample_rate / (PI_F * tail);   // keeps the phaser's delay in the frame
    float zone_value[ZONES], longest = 1.0f;
    flange_on = phase_mix < 0.999f; phase_on = phase_mix > 0.001f;
    b_stages = stages; b_mix = phase_mix; b_depth = depth;
    for (int z = 0; z < ZONES; z++) {                                  // each zone's sweep, slew-limited so a comb never
      const float want = width_oct * (pos[z] - 0.5f);                  // jumps further in one frame than it can glide
      swing[z] += Clamp(want - swing[z], -max_slew, max_slew);
    }
    for (int mode = 0; mode < 2; mode++) {                             // fill delay[] (harmonic) then corner[] (phase)
      if ((mode == 0 && !flange_on) || (mode == 1 && !phase_on)) continue;
      for (int z = 0; z < ZONES; z++) {
        const float sw = exp2f(swing[z]);
        zone_value[z] = mode == 0 ? Clamp(centre_ms * sw, COMB_MIN_MS, COMB_MAX_MS) * 0.001f * sample_rate
                                  : Clamp(centre_hz * sw, corner_floor, PHASE_CORNER_MAX_HZ);
        if (mode == 0) longest = fmaxf(longest, zone_value[z]);
      }
      float* v = mode == 0 ? delay : corner;
      for (int k = 0; k < BINS; k++) v[k] = Lerp(zone_value[zone[k]], zone_value[zone[k] + 1], blend[k]);
      for (int pass = 0; pass < DELAY_EASE_PASSES; pass++) {           // ease zone to zone across bins
        float prev = v[0];
        for (int k = 1; k < BINS - 1; k++) { const float cur = v[k]; v[k] = 0.25f * prev + 0.5f * cur + 0.25f * v[k + 1]; prev = cur; }
      }
    }
    harm_order = fminf(order, fmaxf(1.0f, tail / longest - 1.0f));   // copies must fit the frame (one
                                                                       // order for every bin, so nothing smears)
    half_phase = 0.0f; half_phaser = 0.0f; lag_prev = 0.0f;
    e_in = 0.0f; e_out = 0.0f; t_in = 0.0f; t_out = 0.0f;
  }
  void Bins(int k_from, int k_to, const float* re, const float* im) {   // the mask for bins k_from .. k_to - 1
    const float bin_hz = sample_rate / FFT_SIZE;
    const float stages = b_stages, phase_mix = b_mix, depth = b_depth;
    for (int k = k_from; k < k_to; k++) {
      float hr = 0.0f, hi = 0.0f, pr = 0.0f, pi = 0.0f;
      if (flange_on) {
        if (k > 0) half_phase += 0.5f * PI_F * (delay[k - 1] + delay[k]) / FFT_SIZE;
        const float c = FastCos(half_phase), sn = FastCos(half_phase - 0.5f * PI_F);
        Harmonic(c, sn, harm_order, hr, hi);
      }
      if (phase_on) {                                                      // the chain's delay at this bin (seconds),
        const float f = (float)k * bin_hz;                             // built up like the flange's, so it stays causal
        const float lag = stages * corner[k] / (PI_F * (corner[k] * corner[k] + f * f));
        if (k > 0) half_phaser += PI_F * bin_hz * 0.5f * (lag_prev + lag);
        lag_prev = lag;
        Harmonic(FastCos(half_phaser), FastCos(half_phaser - 0.5f * PI_F), phaser_order, pr, pi);
      }
      const float cr = Lerp(hr, pr, phase_mix), ci = Lerp(hi, pi, phase_mix);
      const float mr = 1.0f - depth + depth * cr;
      const float mi = depth * ci;
      mask_re[k] = mr; mask_im[k] = mi;
      const float p = re[k] * re[k] + im[k] * im[k], w = 1.0f - keep[k], m2 = mr * mr + mi * mi;
      e_in += p * w; e_out += p * w * m2;
      t_in += tilt[k] * w; t_out += tilt[k] * w * m2;
    }
  }
  void Finish(bool playing) {
    // level match: an instant part from the mask alone (no lag on a fresh pick), and a slow
    // trim from what you actually play
    const float instant = sqrtf(t_in / fmaxf(t_out, 1e-9f));
    if (playing && e_out > 1e-12f) {
      const float want = Clamp(sqrtf(e_in / e_out) / instant, 0.5f, 2.0f);
      trim += level_c * (want - trim);
    }
    level_gain = Clamp(instant * trim, 1.0f / level_max, level_max);
    for (int k = 0; k < BINS; k++) { mask_re[k] *= level_gain; mask_im[k] *= level_gain; }
  }
};

// 4b Bass keep: below BASS_KEEP_HZ the output is the clean signal (delayed to line up),
//   through a Linkwitz-Riley crossover in time rather than in the spectrum, so nothing smears.
struct BassKeep {
  float ring[2048] = {0}; int pos = 0, delay = 560;
  Pass2 lp1, lp2, hp1, hp2;
  void Init(int samples) {
    delay = samples;
    lp1.Init(false, BASS_KEEP_HZ, sample_rate); lp2.Init(false, BASS_KEEP_HZ, sample_rate);
    hp1.Init(true, BASS_KEEP_HZ, sample_rate); hp2.Init(true, BASS_KEEP_HZ, sample_rate);
  }
  float Process(float clean, float effect) {                       // clean = straight input, effect = spectral output
    ring[pos] = clean;
    const float late = ring[(pos - delay) & 2047];
    pos = (pos + 1) & 2047;
    return lp2.Process(lp1.Process(late)) + hp2.Process(hp1.Process(effect));   // clean lows + effect highs
  }
};

// 5 Flock drive: the output splits into low / mid / high (they sum back exactly). Each band
//   is soft-saturated, its drive swung by the mean position of the fireflies sweeping that
//   band's zones. Only the drive's added harmonics are smoothed above DRIVE_FIZZ_HZ, then a
//   DC trim. Level-matched for small signals, so it adds grit, not volume.
struct FlockDrive {
  float low = 0.0f, mid_lp = 0.0f, low_c = 0.05f, mid_c = 0.3f;    // band splits
  float fizz1 = 0.0f, fizz2 = 0.0f, fizz_c = 0.5f, dc = 0.0f, dc_c = 0.001f;
  float bias_out = 0.0f;
  float target_db[3] = {0, 0, 0};
  float gain[3] = {1, 1, 1}, gain_step[3] = {0, 0, 0}, gain_c = 0.1f;
  void Init() {
    low_c = OnePoleCoef(DRIVE_LOW_SPLIT_HZ); mid_c = OnePoleCoef(DRIVE_HIGH_SPLIT_HZ);
    fizz_c = OnePoleCoef(DRIVE_FIZZ_HZ); dc_c = OnePoleCoef(10.0f);
    bias_out = Soft(DRIVE_WARMTH);
    gain_c = CoefFromMs(10.0f, sample_rate / block_size);
  }
  static float Soft(float x) {                                     // tanh-like, smooth to +-1
    if (x > 3.0f) return 1.0f;
    if (x < -3.0f) return -1.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
  }
  void SetFlock(const float* pos) {                                // once per frame: mean firefly position per band
    float sum[3] = {0, 0, 0}; int n[3] = {0, 0, 0};
    for (int z = 0; z < ZONES; z++) {
      const float hz = ZONE_LOW_HZ * powf(ZONE_HIGH_HZ / ZONE_LOW_HZ, (float)z / (float)(ZONES - 1));
      const int b = hz < DRIVE_LOW_SPLIT_HZ ? 0 : (hz < DRIVE_HIGH_SPLIT_HZ ? 1 : 2);
      sum[b] += pos[z]; n[b]++;
    }
    for (int b = 0; b < 3; b++) {
      const float p = n[b] ? sum[b] / (float)n[b] : 0.5f;
      target_db[b] = DRIVE_DB + FLOCK_DRIVE_DB * (2.0f * p - 1.0f) + (b == 0 ? DRIVE_LOW_TRIM_DB : 0.0f);
    }
  }
  void Update() {                                                  // once per block: glide the band drives
    for (int b = 0; b < 3; b++) {
      const float g = DbToGain(target_db[b]);
      gain_step[b] = gain_c * (g - gain[b]) / block_size;
    }
  }
  float Band(float x, float g) const { return (Soft(g * x + DRIVE_WARMTH) - bias_out) / g; }
  float Process(float x, float mix) {
    for (int b = 0; b < 3; b++) gain[b] += gain_step[b];
    if (mix <= 0.0f) return x;
    low += low_c * (x - low); mid_lp += mid_c * (x - mid_lp);
    const float lo = low, mi = mid_lp - low, hi = x - mid_lp;       // sums back to x exactly
    const float driven = Band(lo, gain[0]) + Band(mi, gain[1]) + Band(hi, gain[2]);
    float extra = driven - x;                                      // what the drive added
    fizz1 += fizz_c * (extra - fizz1); fizz2 += fizz_c * (fizz1 - fizz2);
    dc += dc_c * (fizz2 - dc);
    extra = fizz2 - dc;
    return x + mix * extra;
  }
};

// 6 Output limiter (gain riding, no clipping)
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
FlockDrive drive;
BassKeep bass_keep;
SoftGate gate;
SpectralFrame spectral;
Swarm swarm;
PitchTracker pitch;
CombDrawer comb;
OutputLimiter limiter;
TapHold fs_scatter;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float Knob(int k) { return fminf(1.0f, terrarium.Knob(k) / KNOB_FULL_SCALE); }
float RateHz(float k)      { return RATE_MIN_HZ * powf(RATE_MAX_HZ / RATE_MIN_HZ, k); }
float SpreadAmount(float k){ return SPREAD_MAX * k; }
float ManualMs(float k)    { return MANUAL_MIN_MS * powf(MANUAL_MAX_MS / MANUAL_MIN_MS, k); }
float Stages(float k)      { return 2.0f * (PHASE_NOTCHES_MIN + (PHASE_NOTCHES_MAX - PHASE_NOTCHES_MIN) * k); }   // 2 allpass stages per notch
float Order(float k)       { return 1.0f + (RESONANCE_MAX - 1.0f) * k * k * k; }   // cubed: noon is still close to a classic flange
float DepthAmount(float k) { return 1.0f - (1.0f - k) * (1.0f - k); }   // noon = 0.75: deep notches already
float CentreMs(float ms, float width_oct) {                       // slides the centre so the whole sweep fits
  const float half = exp2f(0.5f * width_oct);
  return Clamp(ms, COMB_MIN_MS * half, COMB_MAX_MS / half);
}
float LockedMs(float manual_ms, float period_ms) {                // the note's period, moved by whole octaves
  return period_ms / exp2f(roundf(log2f(period_ms / manual_ms)));  // to sit nearest Manual
}

float rate_k = 0.5f, coupling_k = 0.5f, spread_k = 0.5f, manual_k = 0.5f, res_k = 0.0f, depth_k = 0.5f;
float param_coef = 0.1f, mode_coef = 0.1f, pitch_coef = 0.1f;
float width_oct = WIDTH_NARROW_OCT, phase_mix = 0.0f, flash_mix = 0.0f, centre_ms = 1.0f, centre_hz = PHASE_CENTRE_HZ;
float rise_c = 0.2f, input_env = 0.0f, env_c = 0.001f, playing_level = 0.001f;
float led_ms = 0.0f;
bool frozen = false;

// one spectral frame: captured at the hop, then one stage per audio block (keeps every block short)
bool frame_playing = false;
void CaptureFrame() {                                              // at the hop: 1 capture, 2 move the swarm, 3 place the combs
  const bool pick = spectral.Pick();                               // a fresh pick passes (nearly) clean: no
  frame_playing = input_env > playing_level;                       // smear before it
  spectral.Capture();
  swarm.Step(frozen ? 0.0f : (float)HOP / sample_rate, RateHz(rate_k), SpreadAmount(spread_k), coupling_k, flash_mix, rise_c);
  if (swarm.swarm_flash) led_ms = FLASH_LED_MS;
  drive.SetFlock(swarm.pos);
  comb.Prepare(swarm.pos, centre_ms, centre_hz, width_oct, Stages(manual_k), phase_mix, Order(res_k),
               DepthAmount(depth_k) * (pick ? TRANSIENT_KEEP : 1.0f));
}
void FrameStage() {
  switch (spectral.stage) {
    case 1:                                                        // 1 FFT
      spectral.Analyze();
      break;
    case 2:                                                        // 3 draw the combs (first half)
      comb.Bins(0, BINS / 2, spectral.re, spectral.im);
      break;
    case 3:                                                        // 3 draw the combs (second half)
      comb.Bins(BINS / 2, BINS, spectral.re, spectral.im);
      comb.Finish(frame_playing);
      spectral.ApplyMask(comb.mask_re, comb.mask_im);
      break;
    case 4:                                                        // 4 resynthesise
      spectral.Synthesize();
      break;
    default:
      return;
  }
  spectral.stage = spectral.stage < FRAME_STAGES ? spectral.stage + 1 : 0;
}

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  FrameStage();                                                    // this block's share of the frame work
  terrarium.Process();
  gate.Update();
  // knobs
  fonepole(rate_k, Knob(K_RATE), param_coef);
  fonepole(coupling_k, Knob(K_COUPLING), param_coef);
  fonepole(spread_k, Knob(K_SPREAD), param_coef);
  fonepole(manual_k, Knob(K_MANUAL), param_coef);
  fonepole(res_k, Knob(K_RESONANCE), param_coef);
  fonepole(depth_k, Knob(K_DEPTH), param_coef);
  // footswitch 2: tap = scatter, hold = freeze
  fs_scatter.Update(terrarium.FootswitchPressed(F_SCATTER));
  if (fs_scatter.tapped) swarm.Scatter();
  frozen = fs_scatter.holding;
  // switches (all crossfade)
  fonepole(width_oct, terrarium.Switch(S_WIDE) ? WIDTH_WIDE_OCT : WIDTH_NARROW_OCT, mode_coef);
  fonepole(phase_mix, terrarium.Switch(S_PHASE) ? 1.0f : 0.0f, mode_coef);
  fonepole(flash_mix, terrarium.Switch(S_FLASH) ? 1.0f : 0.0f, mode_coef);
  if (phase_mix < 1e-4f) phase_mix = 0.0f;
  if (phase_mix > 0.9999f) phase_mix = 1.0f;
  // where the combs sit: Manual, or the note you play when locked
  const bool locked = terrarium.Switch(S_PITCH_LOCK);
  if (locked) pitch.Update();                                      // only listens for the note when locked
  const float manual_ms = ManualMs(manual_k);
  const float want_ms = locked ? LockedMs(manual_ms, pitch.period_ms) : manual_ms;
  fonepole(centre_ms, CentreMs(want_ms, width_oct), locked ? pitch_coef : param_coef);
  fonepole(centre_hz, locked ? 1000.0f / pitch.period_ms : PHASE_CENTRE_HZ, locked ? pitch_coef : param_coef);

  drive.Update();
  const float drive_mix = DRIVE_MIX * DepthAmount(depth_k);
  for (size_t n = 0; n < size; n++) {
    const float dry = in[0][n];
    const float x = gate.Process(in_cond.Process(dry));                         // 0
    input_env += env_c * (fabsf(x) - input_env);
    pitch.Push(x);
    float y = spectral.Push(x);                                                 // 1-4 (14.7 ms late)
    if (spectral.due) CaptureFrame();                                           //   every 256 samples
    y = bass_keep.Process(x, y);                                                // 4b the deep bass stays clean
    y = drive.Process(y, drive_mix);                                            // 5
    y = limiter.Process(out_cond.Process(y));                                   // 6
    out[0][n] = terrarium.Output(dry, y);                                       // 7
    out[1][n] = out[0][n];
  }
  led_ms -= block_ms;
  terrarium.SetLed(LED_2, frozen || led_ms > 0.0f);
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  block_size = (float)DAISY.AudioBlockSize();
  const float block_rate = sample_rate / block_size;
  block_ms = 1000.0f / block_rate;
  terrarium.Init();
  param_coef = CoefFromMs(PARAM_GLIDE_MS, block_rate);
  mode_coef = CoefFromMs(MODE_FADE_MS, block_rate);
  pitch_coef = CoefFromMs(PITCH_GLIDE_MS, block_rate);
  rise_c = CoefFromMs(FLASH_RISE_MS, sample_rate / HOP);
  env_c = 1.0f - expf(-1.0f / (0.05f * sample_rate));
  playing_level = DbToGain(-70.0f);
  in_cond.Init(PRE_BOOST_DB); out_cond.Init(POST_BOOST_DB); gate.Init(); limiter.Init(); drive.Init();
  spectral.Init((int)block_size); swarm.Init(); pitch.Init(); comb.Init();
  bass_keep.Init(spectral.latency);
  rate_k = Knob(K_RATE); coupling_k = Knob(K_COUPLING); spread_k = Knob(K_SPREAD);
  manual_k = Knob(K_MANUAL); res_k = Knob(K_RESONANCE); depth_k = Knob(K_DEPTH);
  width_oct = terrarium.Switch(S_WIDE) ? WIDTH_WIDE_OCT : WIDTH_NARROW_OCT;
  phase_mix = terrarium.Switch(S_PHASE) ? 1.0f : 0.0f;
  flash_mix = terrarium.Switch(S_FLASH) ? 1.0f : 0.0f;
  centre_ms = CentreMs(ManualMs(manual_k), width_oct);
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;   // flush denormals to zero
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
}
