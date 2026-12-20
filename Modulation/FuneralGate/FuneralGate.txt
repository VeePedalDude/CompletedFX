// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// POLYMETER FUNERAL GATE - a tremolo that plays two meters at once
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Two meters run on one beat, say 4 against 3. Each beat opens the gate, their downbeats hit hardest, and when
// both downbeats land together (every 12 beats in 4:3) the phrase comes round and the LEDs flare.
//
// CONTROLS
//   KNOB_1 (A1) Tempo     30-240 BPM
//   KNOB_2 (A2) Depth     how far the gate closes between hits. CW = silence between them
//   KNOB_3 (A3) Feel      smooth pulses (CCW) to a hard chopper (CW)
//   KNOB_4 (A4) Shape     Smooth: how quickly each pulse dies away. Step: how long the gate stays open
//   KNOB_5 (A5) Level     output volume: CCW silent, noon unity, CW +12 dB
//   KNOB_6 (A6) Mix       dry to gated
//   SWITCH_1 (D10) Phrase    the beat where both meters start together hits harder, and the LEDs strobe
//   SWITCH_2 (D9)  Combine   off = both meters add up (busy). On = only where they agree comes through
//   SWITCH_3 (D8)  Swap      swaps the two meters (4:3 becomes 3:4)
//   SWITCH_4 (D7)  Layer     off = the first meter alone. On = both
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   meters: tap = next pair, hold = back one. The LEDs blink the new pair: first meter, then second
//   LED_1          the first meter: a flick each beat, longer on its downbeat, a strobe when the phrase comes round
//   LED_2          the same for the second meter. Both dark = bypassed
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate] > [1 Beat clock, two meters] > [2 Pulse shape, accents] > [3 Gate, level make-up]
//      > [4 Mix] > [5 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   One clock counts beats. Each meter counts its own bar on that clock, so their downbeats drift apart and meet
//   again after the least common multiple of the two (4:3 meets every 12 beats, 7:5 every 35).
//   Each beat opens the gate with a pulse. How hard depends on where the beat falls in each bar: a downbeat opens
//   it fully, the middle of the bar a little less, the rest less again.
//   As the gate cuts more of the sound, a little level is given back so the pedal doesn't just get quieter.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The meter pairs are a list you can
//   edit, any two numbers from 2 to 16.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 18,000 instructions per 1 ms block, steady across settings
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

// --- 1 Beat clock and meters (KNOB_1, FOOTSWITCH_2) --------------------------------------------
const float TEMPO_MIN_BPM     = 30.0f;    // BPM, KNOB_1 CCW. Safe 20..80
const float TEMPO_MAX_BPM     = 240.0f;   // BPM, KNOB_1 CW. Safe 120..400
struct MeterPair { uint8_t a, b; };
const MeterPair METERS[] = {              // tap FOOTSWITCH_2 to step through. Each 2..16
  {3, 2}, {4, 3}, {5, 4}, {7, 4}, {5, 3}, {7, 5},
};
const int   START_METER       = 1;        // which pair it powers up on, counting from 0 (1 = 4:3)

// --- 2 Pulses and accents (KNOB_3, KNOB_4, SWITCH_1) -------------------------------------------
const float DECAY_MIN         = 2.0f;     // Smooth: slowest fade per beat at KNOB_4 CCW. Safe 0.5..5
const float DECAY_MAX         = 10.0f;    // fastest at KNOB_4 CW. Safe 5..30
const float DUTY_MIN          = 0.10f;    // Step: shortest open share of a beat at KNOB_4 CCW. Safe 0.05..0.3
const float DUTY_MAX          = 0.85f;    // longest at KNOB_4 CW. Safe 0.5..0.95
const float PULSE_ATTACK_MS   = 3.0f;     // ms, how fast a pulse opens. Shorter = snappier, under 1 clicks. Safe 1..20
const float STEP_EDGE_MS      = 2.5f;     // ms, the chopper's edges. Under 1 clicks. Safe 1..10
const float ACCENT_DOWNBEAT   = 1.00f;    // how far a downbeat opens the gate. Safe 0.5..1
const float ACCENT_MIDDLE     = 0.75f;    // the middle of an even bar (beat 3 of 4). Odd bars use ACCENT_ODD_MID
const float ACCENT_ODD_MID    = 0.65f;    // the centre of an odd bar (beat 3 of 5)
const float ACCENT_OTHER      = 0.45f;    // every other beat. Safe 0.1..1
const float COINCIDE_GAIN     = 2.2f;     // Combine on: how hard agreeing beats open. Safe 1..4
const float PHRASE_BOOST_DB   = 3.0f;     // dB louder on the beat where the phrase comes round. Safe 0..6

// --- 3 Gate ----------------------------------------------------------------------------------
const float GATE_FLOOR        = 0.02f;    // the most it closes, 0.02 = -34 dB. Safe 0..0.3
const float MAKEUP_AMOUNT     = 0.7f;     // how much of the average cut is given back as level. Safe 0..0.9
const float MAKEUP_MAX        = 2.2f;     // x, the most level it gives back (2.2 = +7 dB). Safe 1..4

// --- 4 Mix -------------------------------------------------------------------------------------
// (KNOB_6, straight dry/gated crossfade)

// --- 5 Output (KNOB_5) -----------------------------------------------------------------------------------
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
const int K_TEMPO = KNOB_1, K_DEPTH = KNOB_2, K_FEEL = KNOB_3, K_SHAPE = KNOB_4, K_LEVEL = KNOB_5, K_MIX = KNOB_6;
const int SW_PHRASE = SWITCH_1, SW_COMBINE = SWITCH_2, SW_SWAP = SWITCH_3, SW_LAYER = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
const int NUM_METERS = (int)(sizeof(METERS) / sizeof(METERS[0]));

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

// ---- 1 Beat clock: one beat grid, two bar counters
uint32_t Gcd(uint32_t a, uint32_t b) { while (b) { const uint32_t r = a % b; a = b; b = r; } return a; }
struct BeatClock {
  float phase = 0.0f;            // 0..1 through the current beat
  int bar_a = 0, bar_b = 0;      // beat number inside each meter's bar
  bool Tick(float inc, int ma, int mb) {   // true on a new beat
    phase += inc;
    if (phase < 1.0f) return false;
    phase -= 1.0f;
    bar_a = (bar_a + 1) % ma; bar_b = (bar_b + 1) % mb;
    return true;
  }
};

// ---- 2 Accents: how far a beat opens the gate, by where it falls in its bar
float Accent(int meter, int beat) {
  if (beat == 0) return ACCENT_DOWNBEAT;
  if ((meter & 1) == 0) return beat == meter / 2 ? ACCENT_MIDDLE : ACCENT_OTHER;
  return beat == meter / 2 ? ACCENT_ODD_MID : ACCENT_OTHER;
}

// The pulse inside one beat, 0..1. Smooth: a short rise, then an exponential fade. Step: open for the duty, then
// shut, with soft edges. The old version jumped from closed to open in one sample and clicked on every beat.
float SmoothPulse(float ph, float decay, float rise) {
  if (ph >= rise) return expf(-(ph - rise) * decay);
  const float tail = expf(-(1.0f - rise) * decay), up = ph / rise;   // rise from where the last beat's fade got to
  return tail + (1.0f - tail) * up * up * (3.0f - 2.0f * up);
}
float StepPulse(float ph, float duty, float edge) {
  const float open = fclamp(ph / edge, 0.0f, 1.0f), shut = fclamp((duty - ph) / edge + 1.0f, 0.0f, 1.0f);
  const float g = fminf(open, shut);
  return g * g * (3.0f - 2.0f * g);
}

// 5 Output limiter: lookahead gain riding, then a last-resort clamp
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

// LED flashes. Brightness is told by how long it stays lit; the phrase gets three quick strobes.
struct LedPulse {
  int pin = D22; bool on = false; uint32_t off_at = 0; int strobes = 0; uint32_t next = 0;
  void Flash(uint32_t now, uint32_t ms) { strobes = 0; on = true; off_at = now + ms; }
  void Strobe(uint32_t now) { strobes = 3; on = false; next = now; }
  bool Update(uint32_t now) {
    if (strobes > 0) {
      if (now >= next) {
        on = !on;
        if (!on && --strobes <= 0) { strobes = 0; return false; }
        next = now + (on ? 35u : 22u);
      }
      return on;
    }
    if (on && now >= off_at) on = false;
    return on;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
LatchSwitch bypass_fs;
TapHold meter_fs;
BeatClock clock_;
LedPulse led_a, led_b;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float k_tempo = 0.4f, k_depth = 0.6f, k_feel = 0.0f, k_shape = 0.5f, k_level = 0.5f, k_mix = 1.0f, knob_a = 0.05f;
float layer_s = 0.0f, comb_s = 0.0f, phrase_s = 0.0f, sw_glide = 0.002f;
float acc_a = 1.0f, acc_b = 1.0f, acc_glide = 0.01f;
float gain_s = 1.0f, level_s = 1.0f, mix_s = 1.0f, cut_avg = 0.0f, makeup = 1.0f, avg_a = 0.0001f, gain_a = 0.1f;
volatile int meter_index = START_METER;
// beat events from the audio to the LEDs in loop(): a counter per event, and what kind (1 beat, 2 bar, 3 phrase)
volatile uint32_t led_seq = 0;
volatile uint8_t led_type_a = 0, led_type_b = 0;
volatile int show_a = 0, show_b = 0;   // a pair to blink out after a meter change
volatile uint32_t show_seq = 0;

void ReadControls() {
  k_tempo += knob_a * (KnobScaled(K_TEMPO) - k_tempo); k_depth += knob_a * (KnobScaled(K_DEPTH) - k_depth);
  k_feel += knob_a * (KnobScaled(K_FEEL) - k_feel);    k_shape += knob_a * (KnobScaled(K_SHAPE) - k_shape);
  k_level += knob_a * (KnobScaled(K_LEVEL) - k_level); k_mix += knob_a * (KnobScaled(K_MIX) - k_mix);
}

void CurrentMeters(int &a, int &b) {
  const int idx = meter_index < 0 ? 0 : (meter_index >= NUM_METERS ? NUM_METERS - 1 : meter_index);
  a = METERS[idx].a < 2 ? 2 : METERS[idx].a; b = METERS[idx].b < 2 ? 2 : METERS[idx].b;
  if (terrarium.Switch(SW_SWAP)) { const int t = a; a = b; b = t; }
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
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  meter_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));
  static bool was_holding = false;
  const bool hold_start = meter_fs.holding && !was_holding;
  was_holding = meter_fs.holding;
  if (meter_fs.tapped || hold_start) {                        // tap = next pair, hold = back one
    meter_index = (meter_index + (hold_start ? NUM_METERS - 1 : 1)) % NUM_METERS;
    int a, b; CurrentMeters(a, b);
    show_a = a; show_b = b; show_seq++;
  }
  ReadControls();
  gate.Update();

  int ma, mb; CurrentMeters(ma, mb);
  if (clock_.bar_a >= ma) clock_.bar_a %= ma;                 // a new pair: keep counting from where we are
  if (clock_.bar_b >= mb) clock_.bar_b %= mb;
  const bool layer = terrarium.Switch(SW_LAYER), coincide = terrarium.Switch(SW_COMBINE), phrase = terrarium.Switch(SW_PHRASE);
  const float beat_inc = Lerp(TEMPO_MIN_BPM, TEMPO_MAX_BPM, fclamp(k_tempo, 0.0f, 1.0f)) / 60.0f / sample_rate;
  const float beat_s = 1.0f / (beat_inc * sample_rate);
  const float depth = fclamp(k_depth, 0.0f, 1.0f), feel = fclamp(k_feel, 0.0f, 1.0f), shape = fclamp(k_shape, 0.0f, 1.0f);
  const float decay = Lerp(DECAY_MIN, DECAY_MAX, shape), duty = Lerp(DUTY_MIN, DUTY_MAX, shape);
  const float rise = fminf(PULSE_ATTACK_MS * 0.001f / beat_s, 0.2f), edge = fminf(STEP_EDGE_MS * 0.001f / beat_s, 0.1f);
  const float level = LevelTarget(fclamp(k_level, 0.0f, 1.0f)), mix = fclamp(k_mix, 0.0f, 1.0f);
  const float phrase_g = DbToGain(PHRASE_BOOST_DB) - 1.0f;

  for (size_t i = 0; i < size; i++) {
    const float x = gate.Process(in_cond.Process(in[0][i]));                     // 0

    if (clock_.Tick(beat_inc, ma, mb)) {                                          // 1
      const bool bar_a = clock_.bar_a == 0, bar_b = clock_.bar_b == 0, sync = bar_a && bar_b;
      led_type_a = sync ? 3 : (bar_a ? 2 : 1);
      led_type_b = !layer ? 0 : (sync ? 3 : (bar_b ? 2 : 1));
      led_seq++;
    }

    // 2 how open the gate is right now
    const float ph = clock_.phase;
    const float pulse = Lerp(SmoothPulse(ph, decay, rise), StepPulse(ph, duty, edge), feel);
    acc_a += acc_glide * (Accent(ma, clock_.bar_a) - acc_a);                      // accents change with the rise,
    acc_b += acc_glide * (Accent(mb, clock_.bar_b) - acc_b);                      // not in one sample
    const float pa = acc_a * pulse, pb = acc_b * pulse;
    layer_s += sw_glide * ((layer ? 1.0f : 0.0f) - layer_s);                     // switches fade over ~10 ms
    comb_s  += sw_glide * ((coincide ? 1.0f : 0.0f) - comb_s);
    phrase_s += sw_glide * ((phrase ? 1.0f : 0.0f) - phrase_s);
    const float both = Lerp(fminf(pa + pb, 1.0f), fminf(pa * pb * COINCIDE_GAIN, 1.0f), comb_s);
    const float open = Lerp(fminf(pa, 1.0f), both, layer_s);
    float g = fmaxf(1.0f - depth * (1.0f - open), GATE_FLOOR);                    // 3 pulses open it
    if (clock_.bar_a == 0 && clock_.bar_b == 0) g *= 1.0f + phrase_g * phrase_s * pulse;
    gain_s += gain_a * (g - gain_s);                                              // a last safety smoothing

    // give back some of the average cut, slowly, so the pedal doesn't simply get quieter as Depth goes up
    cut_avg += avg_a * ((1.0f - fminf(gain_s, 1.0f)) - cut_avg);
    makeup = fminf(1.0f / fmaxf(1.0f - MAKEUP_AMOUNT * cut_avg, 0.05f), MAKEUP_MAX);

    level_s += 0.002f * (level - level_s); mix_s += 0.002f * (mix - mix_s);
    const float wet = x * gain_s * makeup;
    const float safe = limiter.Process(level_s * out_cond.Process(x + mix_s * (wet - x)));   // 4, 5
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
  }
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
  terrarium.UseFootswitch1ForBypass(false);          // LatchSwitch runs it: tap or hold
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  knob_a = 1.0f - expf(-block_ms / 20.0f);           // 20 ms knob glide
  gain_a = CoefFromMs(0.5f, sample_rate);
  sw_glide = CoefFromMs(10.0f, sample_rate);
  acc_glide = CoefFromMs(PULSE_ATTACK_MS * 0.5f, sample_rate);
  avg_a = CoefFromMs(1500.0f, sample_rate);
  led_a.pin = D22; led_b.pin = D23;
  meter_index = START_METER < NUM_METERS ? START_METER : 0;
  terrarium.Process();
  k_tempo = KnobScaled(K_TEMPO); k_depth = KnobScaled(K_DEPTH); k_feel = KnobScaled(K_FEEL);
  k_shape = KnobScaled(K_SHAPE); k_level = KnobScaled(K_LEVEL); k_mix = KnobScaled(K_MIX);
  level_s = LevelTarget(k_level); mix_s = k_mix;
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  const uint32_t now = millis();
  static uint32_t last_seq = 0, last_show = 0, show_next = 0;
  static int show_stage = -1, show_count = 0;
  if (show_seq != last_show) { last_show = show_seq; show_stage = 0; show_count = 0; show_next = now; }

  if (show_stage >= 0) {                                   // blink the new pair: first meter on LED_1, then LED_2
    if (now >= show_next) {
      if (show_stage == 0 && show_count < show_a) { led_a.Flash(now, 55); show_count++; show_next = now + 120; }
      else if (show_stage == 0) { show_stage = 1; show_count = 0; show_next = now + 260; }
      else if (show_stage == 1 && show_count < show_b) { led_b.Flash(now, 55); show_count++; show_next = now + 120; }
      else show_stage = -1;
    }
  } else if (led_seq != last_seq) {                        // the beat
    last_seq = led_seq;
    if (terrarium.EffectOn()) {
      const uint8_t ta = led_type_a, tb = led_type_b;
      if (ta == 3) led_a.Strobe(now); else if (ta) led_a.Flash(now, ta == 2 ? 55 : 14);
      if (tb == 3) led_b.Strobe(now); else if (tb) led_b.Flash(now, tb == 2 ? 55 : 14);
    }
  }
  digitalWrite(D22, led_a.Update(now) ? HIGH : LOW);       // these LEDs show the beat, not on/off: both dark = bypassed
  digitalWrite(D23, led_b.Update(now) ? HIGH : LOW);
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
