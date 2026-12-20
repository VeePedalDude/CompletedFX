// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// NUMBERS STATION - your guitar, broadcast and caught on an old shortwave receiver
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Your signal goes out through a tube transmitter, bounces off the ionosphere and comes back on a tube receiver
// with a mechanical filter and a small speaker. The sky fades and smears it; you tune it in.
//
// CONTROLS
//   KNOB_1 (A1) Mix          dry to radio. The dry stays full up to noon, then gives way
//   KNOB_2 (A2) Tuning       noon is on the station. Either way detunes: AM fades and thins, SSB goes Donald Duck
//   KNOB_3 (A3) Spread       how far apart the sky's echoes land (much further with SW2 on)
//   KNOB_4 (A4) Turbulence   how fast and deep the signal fades and wobbles, and how much it crackles
//   KNOB_5 (A5) Bandwidth    the receiver's filter, 450 Hz (CCW) to 6.8 kHz (CW)
//   KNOB_6 (A6) Level        output volume: CCW silent, noon unity, CW +12 dB. Past noon the tubes are pushed harder
//   SWITCH_1 (D10) SSB         off = AM, on = single sideband
//   SWITCH_2 (D9)  Long path   the signal takes the long way round the planet: echoes up to 105 ms
//   SWITCH_3 (D8)  AGC         the receiver rides its own gain, pumping on loud notes
//   SWITCH_4 (D7)  Static      noise, crackles, neighbouring stations, the BFO leaking and mains hum
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   lose the signal: tap = lost until you tap again, hold = only while held. It fades back in
//   LED_1          on = effect on
//   LED_2          on = strong reception (off while the signal's lost)
//
// SIGNAL FLOW
//   dry:   in > [0 Conditioning + gate] ----------------------------------------------------------> [5 Mix]
//   radio: [0] > [1 Transmitter: tube, transformer] > [2 Ionosphere: five paths]
//              > [3 Receiver: mixer, AGC, mechanical filter, detector] > [4 Receiver amp: tube, transformer, speaker]
//              > [5 Mix]
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The sky. A ground wave and two pairs of ionospheric paths, each arriving a little later and drifting in phase
//   on its own slow, Doppler-ish wobble, so the signal fades and colours as they slide past each other.
//   The radio. Everything runs as a complex baseband signal, so there's no literal carrier to simulate. AM finds
//   and removes the carrier envelope; SSB beats the signal against a local oscillator that you tune. Both are
//   inspired by a classic military receiver, not measured from one.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 87,000 instructions per 1 ms block, steady across settings
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead); the radio about 4 ms more.
//   Memory: the sky's delay lines live in the Seed's SDRAM.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
//   No radio signal is transmitted: it's all inside the pedal.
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

// --- 1-4 The radio --------------------------------------------------------------------------------
const float SR=48000.0f;                  // Hz, fixed
const size_t BLOCK=48;                    // samples, 1 ms
const float RADIO_PI=3.141592653589793f;
const float TX_HP=120.0f, TX_LP=7200.0f;  // Hz, 70..250 / 4000..9000
const int HILBERT_HALF=127;               // samples, group delay (do not change)
const int HILBERT_RING=256;               // samples, power of 2, >= 2*half+1
const int HILBERT_PAIRS=64;               // odd symmetric tap pairs
const float TX_CARRIER=0.78f;              // AM baseband carrier, 0.5..1.5
const float TX_MOD=0.70f;                  // modulation depth factor, 0.3..0.9
const float TX_GATE_LOW=0.00012f;          // input envelope, 0.00005..0.0005
const float TX_GATE_HIGH=0.0010f;         // input envelope, > low
const float TX_GATE_RELEASE_MS=95.0f;     // ms, decay envelope leaves enough room for 105 ms paths
const int PATHS=5;                        // ground, E+/E-, F+/F-
const int SCATTER=3;                      // phasors per scattering path
const size_t SKY_BUFFER=8192;             // samples, > 120 ms at 48 kHz
const float PATH_RATIO[PATHS]={0.0f,0.12f,0.28f,0.61f,1.00f};
const float PATH_WEIGHT[PATHS]={0.50f,0.26f,0.19f,0.17f,0.13f};
const float SPREAD_MIN_MS=0.15f, SPREAD_MAX_MS=10.0f; // realistic 0.15..10
const float LONG_MIN_MS=3.0f, LONG_MAX_MS=105.0f;     // musical range
const float PATH_GLIDE_MS=180.0f;          // ms, 80..400
const float DOPPLER_MIN_HZ=0.04f, DOPPLER_MAX_HZ=2.5f; // Hz
const float FADE_MIN=0.10f, FADE_MAX=1.0f;  // scatter fraction
const float DOPPLER_RATIO[PATHS][SCATTER]={
  {0.0f,0.0f,0.0f},{0.61f,-1.37f,0.23f},{-0.46f,1.09f,-0.83f},
  {1.71f,-0.72f,0.39f},{-1.28f,0.88f,-0.31f}
};
const float LOSS_FLOOR=0.015f;             // held FS2 channel gain, 0..0.1
const float LOSS_ATTACK_MS=65.0f;          // ms, 20..150
const float LOSS_RECOVER_MS=650.0f;        // ms, 150..1200
const float MODE_GLIDE_MS=45.0f;           // ms, switch crossfade
const float KNOB_GLIDE_MS=40.0f;           // ms
const float TUNE_MAX_HZ=600.0f;            // BFO detune +/- Hz, 100..1000
const float TUNE_DEADBAND=0.025f;          // symmetric fraction near center
const float BW_MIN_HZ=450.0f, BW_MAX_HZ=6800.0f; // receiver upper cutoff
const float RX_HP=160.0f;                  // Hz, 80..300
const float IF_MIN_HZ=700.0f;              // Hz, min complex IF lowpass
const float AM_DETUNE_MIN=0.25f;           // lower bound on detune attenuation
const float WHISTLE1_HZ=730.0f, WHISTLE2_HZ=1670.0f; // Hz, adjacent carriers
const float WHISTLE_GAIN=0.018f;            // linear, 0..0.05
const float STATIC_GAIN=0.055f;             // linear, 0..0.15
const float CRACKLE_GAIN=0.075f;            // linear, 0..0.2
const float CRACKLE_RATE=1.4f;              // events per sec at high turbulence
const float CRACKLE_ATTACK_MS=1.5f, CRACKLE_DECAY_MS=35.0f; // ms
const float AGC_ENV_ATTACK_MS=12.0f, AGC_ENV_RELEASE_MS=260.0f;
const float AGC_GAIN_ATTACK_MS=18.0f;
const float AGC_GAIN_MIN=0.35f, AGC_GAIN_MAX=3.0f;
// V2 hardware coloration (baseband equivalents, not measured component values).
const float TX_IRON_HZ=180.0f, TX_IRON_DRIVE=1.8f; // Hz 80..350; drive 0..3
const float TX_TUBE_DRIVE=1.1f, TX_TUBE_BIAS=0.12f; // linear 0..3 / 0..0.25
const float TX_PREGAIN=2.5f, TX_MOD_LIMIT=1.65f; // 1..3 / 1.1..2.0 (can overmodulate AM). Rounds off, never a hard clip
const float IF_MIX_DRIVE=0.42f, IF_MIX_EXTRA=0.65f; // 0..2, extra at max A6
const float IF_MECH_Q_WIDE=0.75f, IF_MECH_Q_NARROW=1.20f; // Q 0.7..1.8
const float IF_AGC_AM_TARGET=0.47f, IF_AGC_SSB_TARGET=0.17f; // amplitude 0.1..0.8
const float IF_AGC_HANG_MS=130.0f, IF_AGC_HANG_RELEASE_MS=850.0f; // ms 0..600 / 200..2000
const float IF_AGC_BW_COUPLING=0.16f; // fractional cutoff variation 0..0.25
const float DETECTOR_KNEE=0.035f, DETECTOR_DROOP_MS=0.24f; // linear 0..0.1 / ms 0.05..0.7
const float LO_WANDER_HZ=2.8f, LO_PULL_HZ=2.0f; // Hz 0..8 / 0..6
const float LO_DRIFT_RATE_HZ=0.19f, LO_FLUTTER_RATE_HZ=0.83f; // Hz 0.03..2
const float BFO_LEAK_GAIN=0.006f, IMAGE_LEAK=0.018f; // linear 0..0.03 / 0..0.05
const float RX_SAG_MS=15.0f, RX_RECOVERY_MS=190.0f, RX_SAG_DEPTH=0.45f; // ms / ms / 0..0.8
const float RX_DRIVE_MAKEUP=1.8f; // wet gain given back as Level pushes the tubes, so CW is really louder. 0..2.5
const float RX_TUBE_BIAS=0.14f, RX_IRON_HZ=210.0f, RX_IRON_DRIVE=1.6f; // 0..0.3 / Hz / 0..3
const float SPKR_HP_HZ=210.0f, SPKR_LP_HZ=4100.0f; // Hz 100..350 / 2500..6000
const float SPKR_RESONANCE_HZ=1250.0f, SPKR_Q=1.65f, SPKR_PEAK=0.40f; // Hz / Q / gain
const float HUM_HZ=60.0f, HUM_GAIN=0.0030f, RIPPLE_DEPTH=0.012f; // Hz / linear / fractional
const float RX_WET_GAIN=1.45f;              // unity calibration, 0.8..3
const float RX_DRIVE=0.38f, RX_DRIVE_EXTRA=1.6f;
const float SSB_TRIM_DB=-3.0f;                // dB on SSB so it sits level with AM. -6..0
const float AGC_MAKEUP_AM_DB=4.0f, AGC_MAKEUP_SSB_DB=6.0f; // dB back with SW3 on, so the AGC pumps without getting quieter. 0..8
const float BW_REF_HZ=1800.0f, BW_MAKEUP=0.5f; // narrower than this, give back level (0 = none, 1 = all). Hz / 0..1

// --- 5 Mix (KNOB_1) ------------------------------------------------------------------------------
const float MIX_DRY_HOLD=0.50f;             // KNOB_1 position where the dry starts to fade. 0.3..1
const float WET_MAKEUP_DB=0.0f;               // dB on the radio, so Mix CW sits near the dry. -6..+6

// --- 6 Output (KNOB_6) -----------------------------------------------------------------------------------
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
const int K_MIX = KNOB_1, K_TUNE = KNOB_2, K_SPREAD = KNOB_3, K_STORM = KNOB_4, K_BANDWIDTH = KNOB_5, K_LEVEL = KNOB_6;
const int SW_SSB = SWITCH_1, SW_LONG = SWITCH_2, SW_AGC = SWITCH_3, SW_STATIC = SWITCH_4;
float sample_rate = 48000.0f, block_ms = 1.0f;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float Knee(float x) {                                 // straight to 0.7, then rounds off toward 1
  const float a = fabsf(x), k = 0.7f;
  if (a <= k) return x;
  const float o = a - k;
  return copysignf(k + o / (1.0f + o / (1.0f - k)), x);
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
DSY_SDRAM_BSS DelayLine<float,SKY_BUFFER> sky_i;
DSY_SDRAM_BSS DelayLine<float,SKY_BUFFER> sky_q;
float CoefMs(float ms){return 1.0f-expf(-1000.0f/(ms*SR));}
float Clip01(float x){return fminf(1.0f,fmaxf(0.0f,x));}
float LPcoef(float hz){return 1.0f-expf(-2.0f*RADIO_PI*hz/SR);}
float LevelTarget(float k){return k<0.5f ? 4.0f*k*k : DbToGain(LEVEL_BOOST_DB*(2.0f*k-1.0f));}   // noon = unity
float TuningTarget(float k){
  const float v=2.0f*k-1.0f;
  const float mag=fmaxf(0.0f,(fabsf(v)-TUNE_DEADBAND)/(1.0f-TUNE_DEADBAND));
  return copysignf(TUNE_MAX_HZ*mag*mag,v);
}
float BandwidthTarget(float k){return BW_MIN_HZ*powf(BW_MAX_HZ/BW_MIN_HZ,k);}

// =============================================================================
// MODULES
// =============================================================================

// Bounded asymmetric tube transfer; remove bias offset at zero input.
float Tube(float x,float drive,float bias){
  const float a=x+bias;
  return a/(1.0f+drive*fabsf(a))-bias/(1.0f+drive*fabsf(bias));
}
// A lossy low-frequency magnetic state approximates transformer saturation
// with memory. Not a literal hysteresis loop / magnetic material model.
float Iron(float x,float &flux,float coeff,float drive){
  fonepole(flux,x,coeff);
  return x-flux*(drive*fabsf(flux))/(1.0f+drive*fabsf(flux));
}

// 1: bandlimited analytic signal: centered FIR Hilbert quadrature.
struct Transmitter {
  ATone hp;
  Tone lp;
  ATone dc;
  float flux=0.0f,iron_c=0.0f;
  float buffer[2*HILBERT_RING]={}, coeff[HILBERT_PAIRS]={};
  unsigned pos=0;
  float env=0.0f, release=0.0f, gate=0.0f, i=0.0f,q=0.0f;
  void Init(){
    hp.Init(SR);lp.Init(SR);
    float lo=TX_HP,hi=TX_LP;hp.SetFreq(lo);lp.SetFreq(hi);
    release=CoefMs(TX_GATE_RELEASE_MS);
    dc.Init(SR);float dc_hz=TX_HP;dc.SetFreq(dc_hz);iron_c=LPcoef(TX_IRON_HZ);
    for(int j=0;j<HILBERT_PAIRS;++j){
      const float k=float(2*j+1);
      const float ph=RADIO_PI*k/float(HILBERT_HALF+1);
      const float window=0.42f+0.5f*cosf(ph)+0.08f*cosf(2.0f*ph);
      coeff[j]=2.0f*window/(RADIO_PI*k);
    }
  }
  void Process(float x){
    env=fmaxf(fabsf(x),env*(1.0f-release));
    gate=Clip01((env-TX_GATE_LOW)/(TX_GATE_HIGH-TX_GATE_LOW));
    x=hp.Process(x);
    x=Tube(TX_PREGAIN*x,TX_TUBE_DRIVE,TX_TUBE_BIAS);
    x=Iron(x,flux,iron_c,TX_IRON_DRIVE);
    x=dc.Process(x);x=lp.Process(x);
    // Restore modulation headroom; strong guitar can cross carrier zero. Rounded, not a hard clamp: the clamp's
    // overtones folded back down (a 5 kHz note grew a 2 kHz whistle at -35 dB).
    x=TX_MOD_LIMIT*Knee(2.0f*x/TX_MOD_LIMIT);
    buffer[pos]=buffer[pos+HILBERT_RING]=x;
    unsigned center=(pos-HILBERT_HALF)&(HILBERT_RING-1);
    if(center<unsigned(HILBERT_HALF))center+=HILBERT_RING;
    const float *middle=buffer+center;
    i=middle[0];q=0.0f;
    for(int j=0;j<HILBERT_PAIRS;++j){
      const int k=2*j+1;
      q+=coeff[j]*(middle[-k]-middle[k]);
    }
    pos=(pos+1u)&(HILBERT_RING-1);
  }
} tx;

struct ChannelSample {
  float am_i=0.0f,am_q=0.0f,ssb_i=0.0f,ssb_q=0.0f;
  float carrier_i=0.0f,carrier_q=0.0f;
};

// 2: five complex paths. Ground wave plus two magneto-ionic pairs.
// Control-rate phasors; linear interpolation of complex gains per sample.
struct Skywave {
  float phase[PATHS][SCATTER]={};
  float re[PATHS]={},im[PATHS]={},dr[PATHS]={},di[PATHS]={};
  float spread=1.0f, spread_target=1.0f, glide=0.0f;
  float loss=1.0f, loss_in=0.0f, loss_out=0.0f, strength=0.0f;
  void Init(float k){
    sky_i.Init();sky_q.Init();glide=CoefMs(PATH_GLIDE_MS);
    loss_in=CoefMs(LOSS_ATTACK_MS);loss_out=CoefMs(LOSS_RECOVER_MS);
    spread=spread_target=SPREAD_MIN_MS+(SPREAD_MAX_MS-SPREAD_MIN_MS)*k;
    for(int p=0;p<PATHS;++p){
      re[p]=PATH_WEIGHT[p];im[p]=0.0f;
      for(int j=0;j<SCATTER;++j){
        const float seed=float(p+1)*0.17321f+float(j+1)*0.38197f;
        phase[p][j]=seed-floorf(seed);
      }
    }
  }
  void SetTargets(float spread_k,float turbulence,bool long_path,size_t count){
    const float normal=SPREAD_MIN_MS+(SPREAD_MAX_MS-SPREAD_MIN_MS)*spread_k;
    const float distant=LONG_MIN_MS+(LONG_MAX_MS-LONG_MIN_MS)*spread_k;
    spread_target=long_path?distant:normal;
    const float rate=DOPPLER_MIN_HZ*powf(DOPPLER_MAX_HZ/DOPPLER_MIN_HZ,turbulence);
    const float fade=FADE_MIN+(FADE_MAX-FADE_MIN)*turbulence;
    const float duration=float(count)/SR, inv=1.0f/float(count);
    for(int p=1;p<PATHS;++p){
      float a=0.0f,b=0.0f;
      for(int j=0;j<SCATTER;++j){
        phase[p][j]+=rate*DOPPLER_RATIO[p][j]*duration;
        phase[p][j]-=floorf(phase[p][j]);
        const float theta=2.0f*RADIO_PI*phase[p][j];
        a+=cosf(theta);b+=sinf(theta);
      }
      const float r=PATH_WEIGHT[p]*(1.0f-fade+fade*a/float(SCATTER));
      const float s=PATH_WEIGHT[p]*fade*b/float(SCATTER);
      dr[p]=(r-re[p])*inv;di[p]=(s-im[p])*inv;
    }
  }
  ChannelSample Process(float in_i,float in_q,bool lost){
    fonepole(spread,spread_target,glide);
    fonepole(loss,lost?LOSS_FLOOR:1.0f,lost?loss_in:loss_out);
    ChannelSample c;
    // Real and quadrature delayed streams are shared by both modes.
    for(int p=0;p<PATHS;++p){
      re[p]+=dr[p];im[p]+=di[p];
      const float delay_s=1.0f+PATH_RATIO[p]*spread*(SR*0.001f);
      const float a=sky_i.Read(delay_s),b=sky_q.Read(delay_s);
      const float r=re[p]*loss,s=im[p]*loss;
      c.am_i+=r*a;c.am_q+=s*a;
      c.ssb_i+=r*a-s*b;c.ssb_q+=s*a+r*b;
      c.carrier_i+=r;c.carrier_q+=s;
    }
    sky_i.Write(in_i);sky_q.Write(in_q);
    strength=c.carrier_i*c.carrier_i+c.carrier_q*c.carrier_q;
    return c;
  }
} skywave;

// Recursive complex oscillator: trig once per block, drift correction at
// the block boundary. Avoid six transcendental calls per audio sample.
struct RadioOsc {
  float c=1.0f,s=0.0f,dc=1.0f,ds=0.0f;
  void SetHz(float hz){
    const float step=2.0f*RADIO_PI*hz/SR;
    dc=cosf(step);ds=sinf(step);
    const float norm=1.0f/sqrtf(fmaxf(0.0001f,c*c+s*s));
    c*=norm;s*=norm;
  }
  void Step(){
    const float next=c*dc-s*ds;
    s=s*dc+c*ds;c=next;
  }
};

// Mechanical IF approximation: common damped second-order resonant section.
// Shared coefficients, independent histories for carrier / AM / SSB I and Q.
// Direct form II transposed, coefficients move slowly at block rate.
struct ResonantSection {
  float b0=0.0f,b1=0.0f,b2=0.0f,a1=0.0f,a2=0.0f;
  void Set(float hz,float quality,bool bandpass){
    const float w=2.0f*RADIO_PI*hz/SR;
    const float c=cosf(w),alpha=sinf(w)/(2.0f*quality),norm=1.0f/(1.0f+alpha);
    a1=-2.0f*c*norm;a2=(1.0f-alpha)*norm;
    b0=(bandpass?alpha:0.5f*(1.0f-c))*norm;
    b1=bandpass?0.0f:2.0f*b0;b2=bandpass?-b0:b0;
  }
  float Process(float x,float &z1,float &z2) const {
    const float y=b0*x+z1;
    z1=b1*x-a1*y+z2;z2=b2*x-a2*y;
    return y;
  }
};

// 3: mixer, IF gain control, resonant mechanical filter, demodulation.
struct Receiver {
  float bw=2500.0f,tune=0.0f,mode=0.0f,interference=0.0f;
  float bw_target=2500.0f,tune_target=0.0f,mode_target=0.0f,noise_target=0.0f;
  float af_c=0.0f,af_target=0.0f,if_c=0.0f;
  float audio_lp=0.0f,noise_lp=0.0f,dc_env=0.0f,det_env=0.0f;
  float z1[6]={},z2[6]={},filter_bw=2500.0f;
  ResonantSection mech;
  RadioOsc bfo, adjacent1, adjacent2, wander, flutter;
  float osc_tune=0.0f,pull=0.0f;
  float burst=0.0f,burst_target=0.0f,burst_up=0.0f,burst_down=0.0f;
  float smooth=0.0f,mode_coef=0.0f,storm=0.0f;
  float agc_env=0.0f,agc_gain=1.0f,agc_on=0.0f,agc_target=0.0f,agc_wanted=1.0f;
  float env_a=0.0f,env_r=0.0f,gain_a=0.0f,hang_r=0.0f;
  float detector_c=0.0f,mix_drive=IF_MIX_DRIVE,mix_target=IF_MIX_DRIVE;
  float ssb_trim=1.0f,bw_makeup=1.0f,agc_am=1.0f,agc_ssb=1.0f;
  unsigned hang=0;
  uint32_t rng=0x6d2b79f5u;
  ATone hp;
  float Rand(){
    rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
    return float(rng>>8)*(1.0f/16777216.0f);
  }
  void Init(float initial_bw,float initial_tune){
    hp.Init(SR);float f=RX_HP;hp.SetFreq(f);
    ssb_trim=DbToGain(SSB_TRIM_DB);agc_am=DbToGain(AGC_MAKEUP_AM_DB);agc_ssb=DbToGain(AGC_MAKEUP_SSB_DB);
    smooth=CoefMs(KNOB_GLIDE_MS);mode_coef=CoefMs(MODE_GLIDE_MS);
    burst_up=CoefMs(CRACKLE_ATTACK_MS);burst_down=CoefMs(CRACKLE_DECAY_MS);
    env_a=CoefMs(AGC_ENV_ATTACK_MS);env_r=CoefMs(AGC_ENV_RELEASE_MS);
    gain_a=CoefMs(AGC_GAIN_ATTACK_MS);
    hang_r=CoefMs(IF_AGC_HANG_RELEASE_MS);detector_c=CoefMs(DETECTOR_DROOP_MS);
    bw=bw_target=filter_bw=initial_bw;tune=tune_target=osc_tune=initial_tune;
    af_c=af_target=LPcoef(bw);if_c=LPcoef(fmaxf(IF_MIN_HZ,bw));
    mech.Set(fmaxf(IF_MIN_HZ,bw),IF_MECH_Q_WIDE,false);
  }
  void SetTargets(float new_bw,float new_tune,float turbulence,bool ssb,bool noisy,bool agc,float drive,size_t count){
    bw_target=new_bw;tune_target=new_tune;af_target=LPcoef(new_bw);
    mode_target=ssb?1.0f:0.0f;noise_target=noisy?1.0f:0.0f;
    agc_target=agc?1.0f:0.0f;mix_target=IF_MIX_DRIVE+IF_MIX_EXTRA*drive;
    storm=turbulence;
    const float block_glide=1.0f-expf(-1000.0f*float(count)/(KNOB_GLIDE_MS*SR));
    fonepole(osc_tune,new_tune,block_glide);
    wander.SetHz(LO_DRIFT_RATE_HZ*float(count));flutter.SetHz(LO_FLUTTER_RATE_HZ*float(count));
    wander.Step();flutter.Step();
    const float drift=LO_WANDER_HZ*(0.7f*wander.s+0.3f*flutter.s);
    bfo.SetHz(osc_tune+drift+LO_PULL_HZ*pull);
    adjacent1.SetHz(WHISTLE1_HZ-0.35f*osc_tune);
    adjacent2.SetHz(WHISTLE2_HZ+0.35f*osc_tune);
    const float coupled=new_bw*(1.0f-IF_AGC_BW_COUPLING*agc_on*Clip01((agc_gain-1.0f)/2.0f));
    fonepole(filter_bw,coupled,0.5f*block_glide);
    const float narrow=1.0f-Clip01((filter_bw-BW_MIN_HZ)/(BW_MAX_HZ-BW_MIN_HZ));
    mech.Set(fmaxf(IF_MIN_HZ,filter_bw),IF_MECH_Q_WIDE+(IF_MECH_Q_NARROW-IF_MECH_Q_WIDE)*narrow,false);
    if_c=LPcoef(fmaxf(IF_MIN_HZ,filter_bw));
    // AVC control voltage changes on the millisecond scale, not at RF.
    const float target=IF_AGC_AM_TARGET+mode*(IF_AGC_SSB_TARGET-IF_AGC_AM_TARGET);
    agc_wanted=fminf(AGC_GAIN_MAX,fmaxf(AGC_GAIN_MIN,target/fmaxf(target/AGC_GAIN_MAX,agc_env)));
    burst_target=Rand()<CRACKLE_RATE*(0.1f+0.9f*storm)*float(count)/SR?1.0f:0.0f;
  }
  float Diode(float magnitude,float &state){
    // Baseband diode knee and capacitor discharge / diagonal clipping.
    const float rect=magnitude*magnitude/(magnitude+DETECTOR_KNEE);
    state=fmaxf(rect,state*(1.0f-detector_c));
    return rect+0.45f*(state-rect);
  }
  float Process(const ChannelSample &c,float gate){
    fonepole(bw,bw_target,smooth);fonepole(tune,tune_target,smooth);
    bw_makeup=powf(fmaxf(1.0f,BW_REF_HZ/bw),BW_MAKEUP);   // a narrow filter loses level; give some back
    fonepole(af_c,af_target,smooth);
    fonepole(mode,mode_target,mode_coef);fonepole(interference,noise_target,mode_coef);
    fonepole(agc_on,agc_target,mode_coef);fonepole(mix_drive,mix_target,mode_coef);
    fonepole(burst,burst_target,burst_target>burst?burst_up:burst_down);
    adjacent1.Step();adjacent2.Step();bfo.Step();
    const float n1=2.0f*Rand()-1.0f,n2=2.0f*Rand()-1.0f;
    fonepole(noise_lp,n1,if_c);
    const float noise=STATIC_GAIN*(0.25f+0.75f*storm)*noise_lp+CRACKLE_GAIN*burst*n2;
    const float amount=gate*interference;
    const float adj_i=amount*(WHISTLE_GAIN*(adjacent1.c+0.55f*adjacent2.c)+noise);
    const float adj_q=amount*(WHISTLE_GAIN*(adjacent1.s+0.55f*adjacent2.s));
    const float ci=TX_CARRIER*c.carrier_i,cq=TX_CARRIER*c.carrier_q;
    const float ar=ci+TX_MOD*c.am_i+adj_i,aq=cq+TX_MOD*c.am_q+adj_q;
    const float si=c.ssb_i+adj_i,sq=c.ssb_q+adj_q;
    // Run both detector branches while crossfading; otherwise only the
    // selected mode needs IF arithmetic. Reset unused resonator histories.
    const bool use_am=mode<0.999f || mode_target<0.5f;
    const bool use_ssb=mode>0.001f || mode_target>0.5f;
    const float aa=use_am?sqrtf(ar*ar+aq*aq):0.0f;
    const float sa=use_ssb?sqrtf(si*si+sq*sq):0.0f;
    const float detector=use_am?(use_ssb?aa+mode*(sa-aa):aa):sa;
    fonepole(agc_env,detector,detector>agc_env?env_a:env_r);
    if(agc_wanted<agc_gain){hang=unsigned(IF_AGC_HANG_MS*SR*0.001f);fonepole(agc_gain,agc_wanted,gain_a);}
    else if(hang>0){--hang;}else{fonepole(agc_gain,agc_wanted,hang_r);}
    fonepole(pull,Clip01(agc_env)*gate,env_r);
    const float gain=1.0f+agc_on*(agc_gain-1.0f);
    // Radial IF overload mixes carrier/sidebands/adjacent stations together,
    // producing real intermodulation without aliasing a synthetic RF carrier.
    float am=0.0f,ssb=0.0f;
    if(use_am){
      const float ca=sqrtf(ci*ci+cq*cq);
      const float amg=gain/(1.0f+mix_drive*gain*aa);
      const float cg=gain/(1.0f+mix_drive*gain*ca);
      const float fci=mech.Process(ci*cg,z1[0],z2[0]),fcq=mech.Process(cq*cg,z1[1],z2[1]);
      const float fi=mech.Process(ar*amg,z1[2],z2[2]),fq=mech.Process(aq*amg,z1[3],z2[3]);
      am=(Diode(sqrtf(fi*fi+fq*fq),det_env)-Diode(sqrtf(fci*fci+fcq*fcq),dc_env))/TX_MOD;
      const float off=tune/fmaxf(IF_MIN_HZ,bw*0.6f);
      am*=fmaxf(AM_DETUNE_MIN,1.0f/(1.0f+off*off));
    }else{
      for(unsigned j=0;j<4;++j)z1[j]=z2[j]=0.0f;
      det_env=dc_env=0.0f;
    }
    if(use_ssb){
      const float ssg=gain/(1.0f+mix_drive*gain*sa);
      const float fsi=mech.Process(si*ssg,z1[4],z2[4]),fsq=mech.Process(sq*ssg,z1[5],z2[5]);
      // Imprecise image cancellation and product detector BFO leakage.
      ssb=fsi*bfo.c-fsq*bfo.s+IMAGE_LEAK*(fsi*bfo.c+fsq*bfo.s)+amount*BFO_LEAK_GAIN*bfo.c;
    }else{
      z1[4]=z1[5]=z2[4]=z2[5]=0.0f;
    }
    ssb*=ssb_trim;
    float y=use_am?(use_ssb?am+mode*(ssb-am):am):ssb;
    y*=bw_makeup*(1.0f+agc_on*(agc_am+mode*(agc_ssb-agc_am)-1.0f));
    y=hp.Process(y);
    fonepole(audio_lp,y,af_c);
    return audio_lp;
  }
} receiver;

// 4: biased tube stage, rectifier sag/ripple, transformer and speaker EQ.
struct ReceiverAmp {
  float drive=RX_DRIVE,sag=0.0f,flux=0.0f,hum_mix=0.0f;
  float sag_a=0.0f,sag_r=0.0f,iron_c=0.0f,coef=0.0f,lp_c=0.0f,lp=0.0f;
  float z1=0.0f,z2=0.0f;
  ATone hp;
  ResonantSection speaker;
  RadioOsc hum;
  void Init(){
    sag_a=CoefMs(RX_SAG_MS);sag_r=CoefMs(RX_RECOVERY_MS);
    iron_c=LPcoef(RX_IRON_HZ);lp_c=LPcoef(SPKR_LP_HZ);coef=CoefMs(MODE_GLIDE_MS);
    hp.Init(SR);float f=SPKR_HP_HZ;hp.SetFreq(f);
    speaker.Set(SPKR_RESONANCE_HZ,SPKR_Q,true);hum.SetHz(HUM_HZ);
  }
  void SetTargets(){hum.SetHz(HUM_HZ);}
  float Process(float x,bool noisy,float drive_target,float gate){
    fonepole(drive,drive_target,coef);fonepole(hum_mix,noisy?1.0f:0.0f,coef);
    const float a=fabsf(x);
    fonepole(sag,a,a>sag?sag_a:sag_r);
    hum.Step();
    const float ripple=1.0f+hum_mix*RIPPLE_DEPTH*(hum.c*hum.c-hum.s*hum.s);
    x*=RX_WET_GAIN*ripple/(1.0f+RX_SAG_DEPTH*sag);
    x=Tube(x,drive,RX_TUBE_BIAS);
    x=Iron(x,flux,iron_c,RX_IRON_DRIVE);
    x=hp.Process(x);
    fonepole(lp,x,lp_c);
    const float colored=lp+SPKR_PEAK*speaker.Process(lp,z1,z2);
    const float makeup=1.0f+RX_DRIVE_MAKEUP*Clip01((drive-RX_DRIVE)/RX_DRIVE_EXTRA);
    return gate*(makeup*colored+hum_mix*HUM_GAIN*(hum.s+0.4f*(2.0f*hum.c*hum.s)));
  }
} amp;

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
LatchSwitch bypass_fs, loss_fs;
float mix_s = 1.0f, level_s = 1.0f, wet_makeup = 1.0f, glide_coef = 0.001f;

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
// AUDIO / SETUP
// =============================================================================
// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in,float **out,size_t size){
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  const bool lost = loss_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));   // starts off
  gate.Update();
  const float mix=KnobScaled(K_MIX);
  const float tune=TuningTarget(KnobScaled(K_TUNE));
  const float spread=KnobScaled(K_SPREAD);
  const float storm=KnobScaled(K_STORM);
  const float bw=BandwidthTarget(KnobScaled(K_BANDWIDTH));
  const float level_knob=KnobScaled(K_LEVEL);
  const float level=LevelTarget(level_knob);
  const float push=fmaxf(0.0f,2.0f*level_knob-1.0f);                   // Level past noon pushes the tubes
  const float drive=RX_DRIVE+RX_DRIVE_EXTRA*push;
  const bool ssb=terrarium.Switch(SW_SSB), long_path=terrarium.Switch(SW_LONG);
  const bool agc=terrarium.Switch(SW_AGC), noisy=terrarium.Switch(SW_STATIC);
  skywave.SetTargets(spread,storm,long_path,size);
  receiver.SetTargets(bw,tune,storm,ssb,noisy,agc,push,size);
  amp.SetTargets();
  for(size_t i=0;i<size;++i){
    const float x=gate.Process(in_cond.Process(in[0][i]));                  // 0
    tx.Process(x);                                                         // 1 transmitter
    const ChannelSample channel=skywave.Process(tx.i,tx.q,lost);           // 2 propagation
    const float received=receiver.Process(channel,tx.gate);                // 3 IF and detector
    const float wet=amp.Process(received,noisy,drive,tx.gate);             // 4 receiver amplifier
    fonepole(mix_s,mix,glide_coef); fonepole(level_s,level,glide_coef);
    const float dry_g=1.0f-Smoothstep(MIX_DRY_HOLD,1.0f,mix_s);            // 5
    const float safe=limiter.Process(level_s*out_cond.Process(dry_g*x+mix_s*wet_makeup*wet));   // 6
    out[0][i]=terrarium.Output(in[0][i],safe);                             // bypass = untouched input
    out[1][i]=out[0][i];                                                   // mirrored
  }
  terrarium.SetLed(LED_2,skywave.strength>0.1225f && !lost);
  const uint32_t cpu_used = CpuNow() - cpu_t0;                            // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup(){
  DAISY.init(DAISY_SEED,AUDIO_SR_48K);              // DaisyDuino's default block is 48 samples (1 ms)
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
  loss_fs.latched = false;
  glide_coef = CoefFromMs(KNOB_GLIDE_MS, sample_rate);
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  terrarium.Process();
  tx.Init();skywave.Init(KnobScaled(K_SPREAD));
  receiver.Init(BandwidthTarget(KnobScaled(K_BANDWIDTH)),TuningTarget(KnobScaled(K_TUNE)));
  amp.Init();
  mix_s=KnobScaled(K_MIX); level_s=LevelTarget(KnobScaled(K_LEVEL));
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop(){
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
