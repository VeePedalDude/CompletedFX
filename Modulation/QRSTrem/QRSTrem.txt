// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// QRS TREM - a tremolo with a heartbeat
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// The volume doesn't swing on a sine wave: it pulses the way a heart does, with a breath riding underneath. Pick and the
// heart thumps along with you. Turn on the drums and a lub-dub kit plays on the beat, pushing your guitar aside each hit.
//
// CONTROLS
//   KNOB_1 (A1) BPM        20-400 beats a minute. It never holds dead steady, a heart doesn't
//   KNOB_2 (A2) Strength   how deep the beat cuts, how hard the thumps hit, how easily your picking sets them off
//   KNOB_3 (A3) Kinetics   lazy and wide (CCW) to sharp and snappy (CW). Tightens the drums too
//   KNOB_4 (A4) Tone       open (CCW) to heard through a stethoscope (CW)
//   KNOB_5 (A5) Drive      guitar drive, and the drums' volume. CCW = drums silent, about 80% = full, CW = +6 dB
//   KNOB_6 (A6) Level      output volume: CCW silent, noon unity, CW +12 dB of boost
//   SWITCH_1 (D10) Systole   snippets of what you just played come back reversed, in the first half of each beat
//   SWITCH_2 (D9)  Half      drums on every other beat
//   SWITCH_3 (D8)  Diastole  the same, in the second half of each beat
//   SWITCH_4 (D7)  Lub only  drums: no dub, just a four-on-the-floor kick
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   drums: tap = on/off, hold = only while held
//   LED_1          on = effect on. With drums on, it flashes on every hit
//   LED_2          flashes on each beat
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Drive] > [2 Heartbeat trem] > [3 Sidechain] > [4 Snippets] > [5 Heart sounds]
//      > [6 Stethoscope] > [7 Drums] > [8 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The beat. Each heartbeat is three humps of volume loss, the shape a heart draws on a monitor. Kinetics makes them
//   narrower and closer. Strength makes them deeper. The tempo wanders a little, as a real pulse does.
//   The breath. A slower swell under the beat: deeper and slower at low BPM, shallower and quicker when it races.
//   Snippets. The last second or so of your playing is kept, and short pieces of it come back reversed, with dropouts.
//   They duck out of the way while you pick and under the kick.
//   Drums. Two sine kicks that sweep down in pitch, a low long lub and a higher short dub, on the heartbeat. The guitar's
//   lows make room under each hit, its highs barely move.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 55,000 instructions per 1 ms block at noon,
//     84,000 with everything up (Stadium averages about 116,000).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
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

// --- 1-2 Heartbeat -----------------------------------------------------------------------------------
const float BPM_MIN           = 20.0f;    // BPM, KNOB_1 CCW. Safe 10..60
const float BPM_MAX           = 400.0f;   // BPM, KNOB_1 CW. Safe 120..400
const float HRV_AMOUNT        = 0.06f;    // how far the tempo wanders, 0.06 = 6%. 0 = a metronome. Safe 0..0.15
const float MAKEUP_AMOUNT     = 0.70f;    // how much of the trem's average dip is given back. Safe 0..0.9
const float DRIVE_MAX_DB      = 12.0f;    // dB into the drive at KNOB_5 CW (scaled to 55%). Safe 0..24

// --- 4 Snippets (SW1, SW3) ---------------------------------------------------------------------------
const float SYS_DELAY_MS      = 50.0f;    // ms back a systole snippet starts. Safe 10..300
const float SYS_WINDOW_MS     = 100.0f;   // ms of guitar per systole snippet. Safe 30..300
const float DIA_DELAY_MS      = 80.0f;    // Safe 10..300
const float DIA_WINDOW_MS     = 120.0f;   // Safe 30..300
const float DROP_CHANCE       = 0.002f;   // per sample, the chance a snippet drops out for 10-30 ms. Safe 0..0.01
const float LAYER_LP_HZ       = 4000.0f;  // Hz, the snippets' top end. 800 = darker. Safe 500..12000
const float PICK_LAYER_DEPTH  = 0.60f;    // snippets step back this much while you pick (0.6 = -8 dB). Safe 0..0.9
const float DRUM_LAYER_DEPTH  = 0.40f;    // and under the kick. Safe 0..0.9
const float LAYER_MAKEUP_DB   = 4.5f;    // dB, so turning the snippets on doesn't drop the volume. Safe 0..6

// --- 5 Heart sounds -----------------------------------------------------------------------------------
const float HEART_MIX         = 0.8f;     // the thumps your picking sets off. 0 = none. Safe 0..1.5
const float S1_HZ             = 45.0f;    // Hz, the lub. Safe 25..120
const float S1_MS             = 130.0f;   // ms, its length. Safe 40..300
const float S1_GAIN           = 1.00f;
const float S2_HZ             = 60.0f;    // Hz, the dub. Safe 25..160
const float S2_MS             = 80.0f;    // ms. Safe 30..300
const float S2_GAIN           = 0.85f;

// --- 6 Stethoscope (KNOB_4) ---------------------------------------------------------------------------
const float STETHO_LOW_HZ     = 600.0f;   // Hz, how muffled at CW. Safe 200..2000
const float STETHO_MAKEUP_DB  = 4.5f;    // dB at CW, gives back some of what the muffling takes. Safe 0..8

// --- 7 Drums (FS2, SW2, SW4) ---------------------------------------------------------------------------
const float DRUM_LEVEL        = 0.35f;    // the kit's volume at Drive ~80%. Safe 0.1..1
const float LUB_HIGH_HZ       = 95.0f;    // Hz, where the lub's pitch starts. Safe 60..200
const float LUB_LOW_HZ        = 46.0f;    // and where it settles. Safe 30..90
const float DUB_HIGH_HZ       = 150.0f;   // Safe 80..300
const float DUB_LOW_HZ        = 72.0f;    // Safe 40..140
const float SC_LOW_DEPTH      = 0.65f;    // guitar below 200 Hz under the kick (0.65 = -9 dB). Safe 0..0.9
const float SC_HIGH_DEPTH     = 0.25f;    // guitar above 200 Hz (-2.5 dB). Safe 0..0.9

// --- 4 Output (KNOB_1) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 1.5f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 25.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 8000..20000
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------------
const float PARAM_GLIDE_MS    = 30.0f;    // ms knob smoothing. Safe 5..200
const float SWITCH_FADE_MS    = 12.0f;    // ms, out and back in when you change effects. Safe 5..50
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap, longer = hold (both footswitches). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_BPM = KNOB_1, K_STRENGTH = KNOB_2, K_KINETICS = KNOB_3, K_TONE = KNOB_4, K_DRIVE = KNOB_5, K_LEVEL = KNOB_6;
const int SW_SYSTOLE = SWITCH_1, SW_HALF = SWITCH_2, SW_DIASTOLE = SWITCH_3, SW_LUB_ONLY = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }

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

// A knob that glides to where you set it
struct Glide {
  float target = 0.0f, value = 0.0f, a = 0.0025f;
  void Set(float t) { target = t; }
  void Snap(float t) { target = value = t; }
  void Tick() { value += a * (target - value); }
};

struct EnvFollow {
  float y = 0.0f, atk = 0.0f, rel = 0.0f;
  void Init(float atk_ms, float rel_ms) { atk = expf(-1.0f / (sample_rate * atk_ms * 0.001f)); rel = expf(-1.0f / (sample_rate * rel_ms * 0.001f)); }
  float Run(float x) { x = fabsf(x); const float a = x > y ? atk : rel; y = a * y + (1.0f - a) * x; return y; }
};

struct DcCut {
  float a = 0.995f, x1 = 0.0f, y1 = 0.0f;
  void Init(float fc) { a = fclamp(1.0f - TWO_PI_F * fc / sample_rate, 0.9f, 0.9997f); }
  float Run(float x) { const float y = x - x1 + a * y1; x1 = x; y1 = y; return y; }
};

struct OnePoleLow {
  float a = 0.0f, b = 0.0f, y = 0.0f;
  void Init(float fc) { b = expf(-TWO_PI_F * fc / sample_rate); a = 1.0f - b; }
  float Run(float x) { y = a * x + b * y; return y; }
};

float SoftSat(float x) { x = fclamp(x, -3.0f, 3.0f); return fclamp(x * (27.0f + x * x) / (27.0f + 9.0f * x * x), -1.0f, 1.0f); }
float SkewTri(float ph, float duty) {            // breath: up for 40% of the cycle, down for 60%
  const float y = ph < duty ? ph / (duty + 1e-6f) : 1.0f - (ph - duty) / (1.0f - duty + 1e-6f);
  return 2.0f * y - 1.0f;
}
float PhaseDistance(float phase, float centre) { float d = phase - centre; while (d > 0.5f) d -= 1.0f; while (d < -0.5f) d += 1.0f; return d; }
float Hump(float phase, float centre, float width) { const float d = PhaseDistance(phase, centre); return expf(-0.5f * d * d / (width * width + 1e-9f)); }

uint32_t rng_s = 2463534242u;
uint32_t XorShift() { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 17; rng_s ^= rng_s << 5; return rng_s; }
float URand() { return (float)(XorShift() >> 8) * (1.0f / 16777216.0f); }

// 4 Snippets: the last 1.37 s of guitar, read back in pieces
const uint32_t BUF_SIZE = 1u << 16, BUF_MASK = BUF_SIZE - 1u;
float DSY_SDRAM_BSS abuf[BUF_SIZE];              // SDRAM isn't cleared at power-up: setup() does it
uint32_t widx = 0;
struct Snippet {
  bool active = false; int32_t rpos = 0; int8_t step = 1; int life = 0, age = 0, drop_hold = 0, drop_len = 0; float hp = 0.0f;
  // max_out caps the length, so a snippet ends before the next beat starts another
  void Trigger(bool reverse, int pre_delay, int window_ms, int max_out) {
    active = true; age = 0;
    int window = (int)((float)window_ms * 0.001f * sample_rate); if (window < 1) window = 1;
    step = reverse ? -2 : 1;
    life = reverse ? 3 * window : window;                 // in buffer samples (age += |step|)
    const int step_abs = reverse ? 2 : 1;
    if (max_out < 1) max_out = 1;
    if (life / step_abs > max_out) life = max_out * step_abs;
    const int32_t base = (int32_t)widx - pre_delay;
    rpos = reverse ? base - window : base - life;
    drop_hold = drop_len = 0;
  }
  float Step() {
    if (!active) return 0.0f;
    const float x = fclamp((float)age / (float)life, 0.0f, 1.0f);
    float env;
    if (step < 0) env = x < 0.05f ? x * 20.0f : x > 0.7f ? (1.0f - x) * 3.33f : 1.0f;
    else { env = x < 0.1f ? x * 10.0f : x > 0.9f ? (1.0f - x) * 10.0f : 1.0f; if (x < 0.1f || x > 0.9f) env *= env; }
    float s = abuf[(uint32_t)rpos & BUF_MASK];
    if (step < 0) { const float h = s - hp; hp = s * 0.95f + hp * 0.05f; s = h * 0.7f + s * 0.3f; }
    rpos += step;
    const int FADE = 48;                                    // 1 ms at 48 kHz
    if (drop_hold > 0) {                                    // a dropout, faded in and out
      const int elapsed = drop_len - drop_hold;
      const float g = elapsed < FADE ? 1.0f - (float)(elapsed + 1) / (float)FADE : drop_hold <= FADE ? 1.0f - (float)drop_hold / (float)FADE : 0.0f;
      s *= g; drop_hold--;
    } else if (URand() < DROP_CHANCE) {
      drop_len = drop_hold = (int)((10.0f + URand() * 20.0f) * 0.001f * sample_rate) + 2 * FADE;
    }
    age += step < 0 ? -step : step;
    if (age >= life) active = false;
    return step < 0 ? s * env * 1.5f : s * env;
  }
};

// 5 Heart sounds: a low thump with a little click at the front
struct HeartSound {
  float phase = 0.0f, freq = 40.0f, env = 0.0f, decay = 0.9994f; bool on = false; uint32_t nz = 0x2545F491u;   // its own noise, so it never moves the tempo
  float Generate() {
    if (!on) return 0.0f;
    env *= decay;
    if (env < 0.001f) { on = false; env = 0.0f; return 0.0f; }
    phase += freq / sample_rate; if (phase > 1.0f) phase -= 1.0f;
    const float s = sinf(TWO_PI_F * phase) + 0.5f * sinf(2.0f * TWO_PI_F * phase) + 0.3f * sinf(3.0f * TWO_PI_F * phase);
    float click = 0.0f;
    if (env > 0.9f) { nz ^= nz << 13; nz ^= nz >> 17; nz ^= nz << 5; click = (env - 0.9f) * 10.0f * ((float)(nz & 0xFFFF) / 65536.0f - 0.5f); }
    return (s * 0.7f + click) * env;
  }
  void Trigger(float f, float amp, float ms) {
    freq = f; env = amp; phase = 0.0f; on = true;
    decay = expf(-1.0f / (sample_rate * fmaxf(ms * 0.001f / 2.9957f, 0.001f)));
  }
};

// 7 A kick: a sine that sweeps down in pitch, with a short noise click
struct Kick {
  float ph = 0.0f, env = 0.0f, penv = 0.0f, click = 0.0f, hi = 100.0f, lo = 50.0f, a_env = 0.999f, a_pitch = 0.99f, a_click = 0.9f, click_amt = 0.3f;
  uint32_t nz = 0x9E3779B9u;                                // its own noise: switching the kit on mustn't move the tempo
  void Trigger(float f_hi, float f_lo, float t60_ms, float pitch_ms, float amp, float clk) {   // t60: -60 dB time
    hi = f_hi; lo = f_lo; a_env = expf(-6.9078f / (sample_rate * t60_ms * 0.001f)); a_pitch = expf(-1.0f / (sample_rate * pitch_ms * 0.001f));
    a_click = expf(-1.0f / (sample_rate * 0.0012f));
    env = fmaxf(env, amp);                                  // a tail still ringing carries on from where it is: no phase jump
    penv = 1.0f; click = 1.0f; click_amt = clk;
  }
  float Run() {
    if (env < 1e-5f) { env = 0.0f; return 0.0f; }
    ph += (lo + (hi - lo) * penv) / sample_rate; if (ph >= 1.0f) ph -= 1.0f;
    penv *= a_pitch;
    float s = sinf(TWO_PI_F * ph) * env;
    env *= a_env;
    nz ^= nz << 13; nz ^= nz >> 17; nz ^= nz << 5;
    s += ((float)(nz & 0xFFFF) / 32768.0f - 1.0f) * click * click_amt * env;
    click *= a_click;
    return s;
  }
};

// 4 Output limiter: lookahead gain riding, then a last-resort clamp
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

// The footswitches: the state flips the moment you press. Let go quickly and it stays, hold and it flips back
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
struct LatchSwitch {
  TapHold sw; bool latched = true;
  bool Update(bool raw) { sw.Update(raw); if (sw.tapped) latched = !latched; return sw.stable ? !latched : latched; }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
LatchSwitch bypass_fs, drum_fs;
EnvFollow in_env;
DcCut dc;
OnePoleLow post_lp;
Snippet sys_lane, dia_lane;
HeartSound s1, s2;
Kick lub, dub;
Glide p_bpm, p_strength, p_kin, p_tone, p_drive, p_level;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity

// the heartbeat's state
float beat_phase = 0.0f, breath_phase = 0.0f, breath_smooth = 0.0f, breath_jitter = 0.0f, hrv = 0.0f;
float g_fast = 1.0f, g_slow = 1.0f, slew1 = 0.0f, slew2 = 0.0f, atten_avg = 0.0f, makeup = 1.0f;
float st1 = 0.0f, st2 = 0.0f;                        // stethoscope filter
float lane_sys = 0.0f, lane_dia = 0.0f, last_layer = 0.0f, heart_gain = 0.0f, heart_mix = 1.0f;
float drum_key = 0.0f, sc_low = 0.0f, pick_key = 0.0f, delay_buf[2048] = {0};
uint32_t delay_idx = 0, beat_count = 0;
bool s1_done = false, s2_done = false, was_sys = false, was_dia = false;
int drum_flash_left = 0;
volatile bool drum_flash = false, drums_on = false;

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
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  drums_on = drum_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));    // starts off
  gate.Update();
  p_bpm.Set(BPM_MIN + (BPM_MAX - BPM_MIN) * KnobScaled(K_BPM)); p_strength.Set(KnobScaled(K_STRENGTH)); p_kin.Set(KnobScaled(K_KINETICS));
  p_tone.Set(KnobScaled(K_TONE)); p_drive.Set(KnobScaled(K_DRIVE)); p_level.Set(KnobScaled(K_LEVEL));
  p_bpm.Tick(); p_strength.Tick(); p_kin.Tick(); p_tone.Tick(); p_drive.Tick(); p_level.Tick();
  const bool sys_rev = terrarium.Switch(SW_SYSTOLE), dia_rev = terrarium.Switch(SW_DIASTOLE), half = terrarium.Switch(SW_HALF), lub_only = terrarium.Switch(SW_LUB_ONLY);

  const float bpm = fclamp(p_bpm.value, BPM_MIN, BPM_MAX), strength = fclamp(p_strength.value, 0.0f, 1.0f), kin = fclamp(p_kin.value, 0.0f, 1.0f);
  const float beat_s = 60.0f / bpm;

  // 2 the shape of a beat: three humps, narrower and closer with Kinetics
  const float q_ms = fmaxf(40.0f - 28.0f * kin, 8.0f), s_ms = fmaxf(60.0f - 38.0f * kin, 12.0f);
  const float q_w = fmaxf(12.0f - 8.0f * kin, 3.0f), r_w = fmaxf(14.0f - 9.0f * kin, 4.0f), s_w = fmaxf(12.0f - 7.0f * kin, 3.0f);
  const float q_off = -(q_ms * 0.001f) / beat_s, s_off = (s_ms * 0.001f) / beat_s;
  const float sig_q = (q_w * 0.001f) / beat_s, sig_r = (r_w * 0.001f) / beat_s, sig_s = (s_w * 0.001f) / beat_s;
  const float a_r = 0.45f + 1.35f * strength, a_q = 0.25f + 0.60f * strength, a_s = 0.25f + 0.70f * strength;
  const float depth = 0.20f + 1.40f * strength, floor_g = fmaxf(0.20f - 0.16f * strength, 0.04f);

  hrv = fclamp(hrv + (URand() - 0.5f) * 0.0005f, -HRV_AMOUNT, HRV_AMOUNT);   // the pulse wanders
  const float bps = (bpm / 60.0f) * (1.0f + hrv), d_phi = bps / sample_rate;

  // the breath: deeper and slower at low BPM
  const float bpm_norm = fclamp((bpm - 60.0f) / 120.0f, 0.0f, 1.0f);
  const float breath_hz = bps / (6.0f - 2.0f * bpm_norm);
  const float breath_depth = (0.20f * (1.0f - bpm_norm) + 0.08f * bpm_norm) * (0.5f + 0.5f * strength);
  float breath_d_phi = breath_hz * (1.0f + breath_jitter) / sample_rate;

  const float drive_gain = 1.0f + (DbToGain(DRIVE_MAX_DB * powf(fclamp(p_drive.value, 0.0f, 1.0f), 0.6f)) - 1.0f) * 0.55f;
  const float level_gain = LevelTarget(p_level.value);
  const float atten_tc = expf(-1.0f / (0.060f * sample_rate)), mk_tc = expf(-1.0f / (0.080f * sample_rate));
  const int lane_max = (int)(0.9f * beat_s * sample_rate);

  // 5 S1 just after the humps, S2 one systole later. Systole's share of the beat grows as the heart speeds up
  const float systole = fclamp(0.40f / sqrtf(beat_s), 0.30f, 0.55f);
  const float s1_phase = fminf(s_off + 2.0f * sig_s, 0.5f * systole), s2_phase = s1_phase + systole;

  // 6 stethoscope: a low-pass from 12 kHz down to STETHO_LOW_HZ, and a short tube echo
  const float tone = fclamp(p_tone.value, 0.0f, 1.0f);
  const float st_g = tanf(PI_F * 12000.0f * powf(STETHO_LOW_HZ / 12000.0f, tone) / sample_rate), st_k = 1.0f / (0.707f + 0.8f * tone);
  const float st_a1 = 1.0f / (1.0f + st_g * (st_g + st_k)), st_a2 = st_g * st_a1, st_a3 = st_g * st_a2;
  const float tube = (5.0f + 10.0f * tone) * 0.001f * sample_rate, tube_fb = 0.3f + 0.25f * tone;
  const float tube_wet = (0.2f + 0.3f * tone) * fclamp(tone / 0.05f, 0.0f, 1.0f), stetho_makeup = DbToGain(STETHO_MAKEUP_DB * tone);

  const float layer_a = 1.0f - expf(-TWO_PI_F * LAYER_LP_HZ / sample_rate), lane_a = 1.0f - expf(-1.0f / (0.020f * sample_rate));

  // 7 drums: Kinetics tightens them, Strength accents the lub. A hit always ends before the next
  const float drum_scale = 1.3f - 0.6f * kin, drum_period_ms = beat_s * 1000.0f * (half ? 2.0f : 1.0f);
  const float lub_t60 = fminf(260.0f * drum_scale, 0.9f * drum_period_ms), dub_t60 = fminf(160.0f * drum_scale, 0.6f * drum_period_ms);
  const float drv = fclamp((p_drive.value - 0.05f) / 0.95f, 0.0f, 1.0f), drum_vol = 2.0f * drv * drv * drv;   // a little dead zone, then cubic
  const float drum_key_scale = fclamp(drum_vol, 0.0f, 1.0f), lub_amp = 0.8f + 0.2f * strength;
  const float key_atk = CoefFromMs(1.5f, sample_rate), key_rel = CoefFromMs(90.0f, sample_rate), pick_atk = CoefFromMs(5.0f, sample_rate), pick_rel = CoefFromMs(200.0f, sample_rate);
  const float sc_split = 1.0f - expf(-TWO_PI_F * 200.0f / sample_rate);
  const int flash_len = (int)(fminf(0.045f, 0.4f * systole * beat_s) * sample_rate);
  const bool drums = drums_on;
  const float layer_makeup = DbToGain(LAYER_MAKEUP_DB);

  for (size_t n = 0; n < size; n++) {
    const float x = gate.Process(in_cond.Process(in[0][n]));                // 0
    const float env = in_env.Run(x);
    pick_key += (fminf(env * 4.0f, 1.0f) > pick_key ? pick_atk : pick_rel) * (fminf(env * 4.0f, 1.0f) - pick_key);
    heart_gain += 0.01f * (fclamp((env - (0.02f + 0.18f * (1.0f - strength))) * (0.6f + strength) * 8.0f, 0.0f, 1.0f) - heart_gain);

    beat_phase += d_phi;
    if (beat_phase >= 1.0f) { beat_phase -= 1.0f; beat_count++; s1_done = s2_done = false; }
    const bool this_beat = !half || (beat_count & 1u) == 0;
    if (!s1_done && beat_phase >= s1_phase && beat_phase < s1_phase + 0.05f) {
      s1.Trigger(S1_HZ + 10.0f * (1.0f - kin), S1_GAIN * (0.8f + 0.2f * strength), S1_MS);
      if (drums && this_beat) { lub.Trigger(LUB_HIGH_HZ, LUB_LOW_HZ, lub_t60, 22.0f, lub_amp, 0.25f); drum_flash_left = flash_len; }
      s1_done = true;
    }
    if (!s2_done && beat_phase > s2_phase && beat_phase < s2_phase + 0.08f) {
      s2.Trigger(S2_HZ + 15.0f * (1.0f - kin), S2_GAIN * (0.75f + 0.25f * strength), S2_MS);
      if (drums && !lub_only && this_beat) { dub.Trigger(DUB_HIGH_HZ, DUB_LOW_HZ, dub_t60, 14.0f, 0.7f, 0.35f); drum_flash_left = flash_len; }
      s2_done = true;
    }
    float hearts = (s1.Generate() + s2.Generate()) * 0.3f * heart_gain;
    const float kit = SoftSat((lub.Run() + dub.Run()) * 1.2f) * DRUM_LEVEL * drum_vol;      // tails always finish: no click turning it off
    const float key_in = fclamp((lub.env + 0.7f * dub.env) * drum_key_scale, 0.0f, 1.0f);
    drum_key += (key_in > drum_key ? key_atk : key_rel) * (key_in - drum_key);
    heart_mix += lane_a * ((drums ? 0.0f : 1.0f) - heart_mix);                // with the kit on, the kit is the heartbeat
    if (heart_mix < 1e-5f) heart_mix = 0.0f;
    hearts *= heart_mix;

    // 2 the trem
    breath_phase += breath_d_phi;
    if (breath_phase >= 1.0f) { breath_phase -= 1.0f; breath_jitter = (URand() - 0.5f) * 0.06f; breath_d_phi = breath_hz * (1.0f + breath_jitter) / sample_rate; }
    breath_smooth += 0.005f * (SkewTri(breath_phase, 0.40f) - breath_smooth);
    const float g_r = Hump(beat_phase, 0.0f, sig_r);
    const float energy = fminf(a_r * g_r + 0.7f * (a_q * Hump(beat_phase, q_off, sig_q) + a_s * Hump(beat_phase, s_off, sig_s)), 1.0f);
    const float g_val = fmaxf(1.0f - fclamp(depth * (1.0f + breath_smooth * breath_depth), 0.05f, 1.8f) * energy, floor_g);
    g_fast += slew1 * (g_val - g_fast); g_slow += slew2 * (g_fast - g_slow);
    atten_avg = atten_tc * atten_avg + (1.0f - atten_tc) * (1.0f - g_slow);
    makeup = mk_tc * makeup + (1.0f - mk_tc) / fmaxf(1.0f - MAKEUP_AMOUNT * fclamp(atten_avg, 0.0f, 1.0f), 0.25f);

    abuf[widx & BUF_MASK] = x; widx++;
    const float driven = SoftSat((x + 0.20f * g_r * fabsf(x)) * drive_gain);   // 1, a little lopsided on the beat

    // 4 snippets
    const bool sys_now = beat_phase < 0.30f, dia_now = beat_phase > 0.45f && beat_phase < 0.95f;
    if (sys_now && !was_sys) sys_lane.Trigger(sys_rev, (int)(SYS_DELAY_MS * 0.001f * sample_rate), (int)SYS_WINDOW_MS, lane_max);
    if (dia_now && !was_dia) dia_lane.Trigger(dia_rev, (int)(DIA_DELAY_MS * 0.001f * sample_rate), (int)DIA_WINDOW_MS, lane_max);
    was_sys = sys_now; was_dia = dia_now;
    lane_sys += lane_a * ((sys_rev ? 1.0f : 0.0f) - lane_sys); lane_dia += lane_a * ((dia_rev ? 1.0f : 0.0f) - lane_dia);
    last_layer += layer_a * (lane_sys * sys_lane.Step() + lane_dia * dia_lane.Step() - last_layer);
    const float layer = last_layer * (1.0f - PICK_LAYER_DEPTH * pick_key) * (1.0f - DRUM_LAYER_DEPTH * drum_key);

    // 3 two-band sidechain: the guitar's lows make room for the kick, its highs barely move
    float y = driven * g_slow * makeup;
    sc_low += sc_split * (y - sc_low);
    y = sc_low * (1.0f - SC_LOW_DEPTH * drum_key) + (y - sc_low) * (1.0f - SC_HIGH_DEPTH * drum_key);

    const float lanes = fmaxf(lane_sys, lane_dia), mix = fminf(0.25f + 0.25f * strength, 0.5f) * lanes;
    float o = ((1.0f - mix) * y + mix * layer) * (1.0f + (layer_makeup - 1.0f) * lanes);
    o += hearts * HEART_MIX;                                                   // 5

    // 6 stethoscope
    const float rp = (float)delay_idx - tube; const int32_t ri = (int32_t)floorf(rp); const float fr = rp - (float)ri;
    const float d0 = delay_buf[(uint32_t)ri & 2047u], d1 = delay_buf[(uint32_t)(ri + 1) & 2047u], delayed = d0 + fr * (d1 - d0);
    delay_buf[delay_idx] = o + SoftSat(delayed * tube_fb * 0.7f); delay_idx = (delay_idx + 1) & 2047u;
    o = o * (1.0f - tube_wet) + delayed * tube_wet;
    const float v3 = o - st2, v1 = st_a1 * st1 + st_a2 * v3, v2 = st2 + st_a2 * st1 + st_a3 * v3;
    st1 = 2.0f * v1 - st1; st2 = 2.0f * v2 - st2;
    o = v2 * stetho_makeup;

    o += kit;                                                                  // 7 after the stethoscope, so Tone can't smother it
    o = post_lp.Run(dc.Run(o));
    const float safe = limiter.Process(level_gain * out_cond.Process(o));    // 8
    out[0][n] = terrarium.Output(in[0][n], safe);                            // bypass = untouched input
    out[1][n] = out[0][n];                                                   // mirrored
  }
  terrarium.SetLed(LED_2, beat_phase < fminf(0.045f / beat_s, 0.3f));
  drum_flash_left = drum_flash_left > (int)size ? drum_flash_left - (int)size : 0;
  drum_flash = drum_flash_left > 0;
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float block_rate = sample_rate / (float)DAISY.AudioBlockSize();
  block_ms = 1000.0f / block_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);          // LatchSwitch runs it: tap or hold
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  slew1 = 1.0f - expf(-TWO_PI_F * 350.0f / sample_rate); slew2 = 1.0f - expf(-TWO_PI_F * 45.0f / sample_rate);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  drum_fs.latched = false;
  p_bpm.Snap(BPM_MIN + (BPM_MAX - BPM_MIN) * KnobScaled(K_BPM)); p_strength.Snap(KnobScaled(K_STRENGTH)); p_kin.Snap(KnobScaled(K_KINETICS));
  p_tone.Snap(KnobScaled(K_TONE)); p_drive.Snap(KnobScaled(K_DRIVE)); p_level.Snap(KnobScaled(K_LEVEL));
  memset(abuf, 0, sizeof(abuf));
  dc.Init(20.0f); post_lp.Init(12000.0f); in_env.Init(3.0f, 120.0f);
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  if (terrarium.EffectOn() && drums_on) digitalWrite(D22, drum_flash ? HIGH : LOW);   // LED_1 flashes on every hit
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
