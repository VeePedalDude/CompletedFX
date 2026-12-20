// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// ECHOLOCATION - your guitar as sonar
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// Your playing goes out through a sonar transmitter into the sea, bounces off a target, the surface and the
// seabed, and comes back up through an old receiver. The water darkens every echo the further it travels.
//
// CONTROLS
//   KNOB_1 (A1) Mix        dry to sea. The dry stays full up to noon, then gives way
//   KNOB_2 (A2) Range      how far away the target is, 12-340 m: the echoes spread out and darken with distance
//   KNOB_3 (A3) Depth      how deep the water is, 12-180 m: where the seabed returns land
//   KNOB_4 (A4) Motion     the target drifts, so the echoes bend in pitch
//   KNOB_5 (A5) Regen      how much of the echo goes back out again
//   KNOB_6 (A6) Level      output volume: CCW silent, noon unity, CW +12 dB. Past noon the receiver is pushed harder
//   SWITCH_1 (D10) Thermocline  a warm layer over cold water bends the sound, and the echoes wander
//   SWITCH_2 (D9)  Seabed       off = soft sediment, on = a hard, metallic bottom that rings
//   SWITCH_3 (D8)  Repeater     the receiver re-sends what it hears, saturated, for longer echo trains
//   SWITCH_4 (D7)  Old set      a narrow, overdriven vintage receiver, with its noise and hum
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   ping: sends the last 100 ms you played out as a sonar pulse, even after you stop
//   LED_1          on = effect on
//   LED_2          on = a ping is going out, or echoes are coming back
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] -----------------------------------------------------------> [5 Mix]
//   sea: [0] > [1 Transmitter] > [2 Ping] > [3 The sea: eight paths, absorption] > [4 Receiver] > [5 Mix]
//        some of [3] goes back out with Regen
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//
// HOW IT WORKS
//   The sea. Every echo is a real round trip: straight to the target, or off the surface (which flips it upside
//   down), the seabed, or both. Their travel times come from the speed of sound in sea water at that temperature
//   and depth, and with the thermocline on, from rays bent through two layers. The water swallows the highs more
//   the further an echo travels, much more than real water would, so you can hear it.
//   The loop. Everything sent back out is kept below unity gain, so the echoes always die away.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 133,000 instructions per 1 ms block, steady across settings
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
//   Memory: the sea (1.4 s of delay) lives in the Seed's SDRAM.
//   Knobs: if full CW doesn't reach the end of a range, see KNOB_FULL_SCALE in the TWEAK ZONE.
//   Not a navigational sonar: nothing leaves the pedal.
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

// --- 1-4 The sonar (units after each line; ranges are safe values) -----------------------------
const float SR=48000.0f;                 // Hz; fixed
const size_t BLOCK=48;                   // samples, fixed
const float ECHO_PI=3.141592653589793f;
const size_t SEA_MEM=65536;               // samples; 1.365 s, SDRAM
const size_t CAP_MEM=4800;                // samples; 100 ms at 48 kHz
const unsigned PATH_COUNT=8;
const unsigned GEOMETRY_BLOCKS=8;       // 8 ms geometry update; audio interpolates
const float RANGE_LO=12.0f,RANGE_HI=340.0f; // m, 5..400
const float DEPTH_LO=12.0f,DEPTH_HI=180.0f; // m, 8..200
const float SURFACE_TEMP=17.0f,DEEP_TEMP=5.0f,SALINITY=35.0f; // C/C/PSU
const float SOURCE_DEPTH_RATIO=0.24f,TARGET_DEPTH_RATIO=0.64f,LAYER_DEPTH_RATIO=0.44f;
const float SURFACE_REFLECT=-0.70f,BOTTOM_SOFT=0.30f,BOTTOM_HARD=0.76f;
const float PATH_WEIGHT_LIMIT=0.90f;      // sum abs weights <= 0.90
const float MOTION_LIMIT_M=2.6f,MOTION_RATE_HZ=0.37f; // m and Hz
const float THERMO_SWING_M=9.5f,THERMO_RATE_HZ=0.95f; // added m and Hz
const float THERMO_MAX_RANGE_FRACTION=0.35f; // displacement limit
const float METAL_F1=1080.0f,METAL_F2=2490.0f,METAL_RES=0.79f; // Hz / 0..0.85
const float METAL_MIX=1.5f,METAL_BAND_MIX=0.52f; // wet-only resonance gains
const float REGEN_DIRECT=0.82f,REGEN_CURVE=0.42f; // direct feedback fraction / knob exponent
const float METAL_LEVEL_TRIM=0.21f,REGEN_LEVEL_TRIM=0.18f; // fractional, mode-only makeup
const float REGEN_HOT_DRIVE=3.8f,REGEN_WET_DIRECT=0.48f; // nonlinear loop and audible repeat
const float VINTAGE_HP=480.0f,VINTAGE_LP=1850.0f; // Hz
const float VINTAGE_PRE=8.0f,VINTAGE_DRIVE=3.3f,VINTAGE_BIAS=0.14f,VINTAGE_GAIN=1.28f;
const float PATH_GLIDE_MS=180.0f, COLOUR_GLIDE_MS=55.0f; // ms
const float ABSORB_SCALE=24.0f;            // musical magnification, 1..40
const float ABSORB_LOW_KHZ=0.5f,ABSORB_HIGH_KHZ=8.0f; // kHz
const float WATER_SPLIT_HZ=1550.0f;       // Hz, 800..3000
const float REGEN_NORMAL=0.72f,REGEN_HIGH=0.95f; // linear, max <=0.95
const float REGEN_DRIVE=0.30f;            // 0..1
const float TX_HP_HZ=85.0f,TX_LP_HZ=6500.0f; // Hz
const float TX_DRIVE=0.55f,TX_BIAS=0.08f;  // linear
const float TX_IRON_HZ=150.0f,TX_IRON_DRIVE=0.9f; // Hz / 0..2
const float TX_PIEZO_HZ=2050.0f,TX_PIEZO_RES=0.58f,TX_PIEZO_MIX=0.45f; // Hz / 0..0.8 / 0..1
const float PULSE_GAIN=1.35f;             // pulse gain, 0.5..2
const float RX_HP_HZ=140.0f,RX_LP_HZ=3900.0f; // Hz
const float RX_PIEZO_HZ=1620.0f,RX_PIEZO_RES=0.68f,RX_PIEZO_MIX=0.58f;
const float RX_TRANSFORMER_HZ=210.0f,RX_IRON_DRIVE=1.25f;
const float RX_GAIN=3.0f,RX_DRIVE=0.45f,RX_DRIVE_EXTRA=1.45f,RX_BIAS=0.10f;
const float RX_TVG_MIN=0.85f,RX_TVG_MAX=1.75f; // time-varying gain proxy via range
const float AVC_TARGET=0.25f,AVC_ATTACK_MS=18.0f,AVC_RELEASE_MS=470.0f; // amp, ms
const float AVC_MAX=1.45f,AVC_MIN=0.45f;   // gain
const float SAG_ATTACK_MS=22.0f,SAG_RELEASE_MS=215.0f,SAG_DEPTH=0.65f;
const float NOISE_GAIN=0.009f,HUM_GAIN=0.0018f,HUM_HZ=60.0f,RIPPLE=0.018f;
const float GATE_LOW=0.00008f,GATE_HIGH=0.0010f,GATE_RELEASE_MS=420.0f;
const float VINTAGE_SMOOTH=0.05f;          // rounds the old set's tube corner, so its overtones don't fold back. 0.02..0.2
const float PULSE_REC_LEVEL=0.003f;       // the ping only records while you play louder than this (-50 dBFS). 0.0005..0.02
const float SEABED_TRIM_DB=-3.6f, REPEATER_TRIM_DB=-2.2f, OLD_SET_TRIM_DB=-1.6f; // dB, so the switches don't jump the level. -8..0

// --- 5 Mix (KNOB_1) ------------------------------------------------------------------------------
const float MIX_DRY_HOLD=0.50f;           // KNOB_1 position where the dry starts to fade. 0.3..1
const float WET_MAKEUP_DB=-4.0f;             // dB on the sea, so Mix CW sits near the dry. -10..+6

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
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap, longer = hold (FOOTSWITCH_1). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_MIX = KNOB_1, K_RANGE = KNOB_2, K_DEPTH = KNOB_3, K_MOTION = KNOB_4, K_REGEN = KNOB_5, K_LEVEL = KNOB_6;
const int SW_THERMO = SWITCH_1, SW_SEABED = SWITCH_2, SW_REPEATER = SWITCH_3, SW_OLDSET = SWITCH_4;
float sample_rate = 48000.0f, block_ms = 1.0f;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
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
DSY_SDRAM_BSS DelayLine<float,SEA_MEM> ocean_mem;

float Clamp(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}
float TimeCoef(float ms){return 1.0f-expf(-1000.0f/(SR*ms));}
float PoleCoef(float hz){return 1.0f-expf(-2.0f*ECHO_PI*hz/SR);}
float Tube(float x,float drive,float bias){
  const float a=x+bias;
  return a/(1.0f+drive*fabsf(a))-bias/(1.0f+drive*fabsf(bias));
}
// The same tube with its corner rounded (a sharp corner sprays overtones that fold back as stray tones when
// driven hard, as the old set is: a 1234 Hz note grew a 1108 Hz tone at -45 dB)
float SmoothAbs(float a){return sqrtf(a*a+VINTAGE_SMOOTH*VINTAGE_SMOOTH)-VINTAGE_SMOOTH;}
float SmoothTube(float x,float drive,float bias){
  const float a=x+bias;
  return a/(1.0f+drive*SmoothAbs(a))-bias/(1.0f+drive*SmoothAbs(bias));
}
// Halfband filter for the 2x oversampled old-set tube (23 taps, every other one is zero)
struct HalfBand {
  float z[23] = {0};
  float Run(float x) {
    static const float c[6] = {-0.000171618f, 0.002421813f, -0.010517505f, 0.031470201f, -0.083021369f, 0.309848418f};
    for (int k = 22; k > 0; k--) z[k] = z[k - 1];
    z[0] = x;
    float y = 0.5f * z[11];
    for (int j = 0; j < 6; j++) y += c[j] * (z[2 * j] + z[22 - 2 * j]);
    return y;
  }
};
float Iron(float x,float &flux,float coeff,float drive){
  fonepole(flux,x,coeff);
  return x-flux*drive*fabsf(flux)/(1.0f+drive*fabsf(flux));
}
float SoundSpeed(float temp,float depth){
  // Simplified seawater sound speed approximation, m/s; depth in metres.
  return 1449.2f+4.6f*temp-0.055f*temp*temp+0.00029f*temp*temp*temp
    +(1.34f-0.01f*temp)*(SALINITY-35.0f)+0.016f*depth;
}
float Absorption(float khz){
  const float f2=khz*khz;
  return 0.11f*f2/(1.0f+f2)+44.0f*f2/(4100.0f+f2)+0.000275f*f2+0.003f; // dB/km
}
float RayLength(float range,float vertical){return sqrtf(range*range+vertical*vertical);}
float LayerTime(float range,float h1,float h2,float c1,float c2){
  // Fermat travel-time minimum; horizontal slowness equal on both sides.
  float lo=0.0f,hi=range;
  for(unsigned j=0;j<14;++j){
    const float x=(lo+hi)*0.5f,y=range-x;
    const float p1=x/(c1*RayLength(x,h1)),p2=y/(c2*RayLength(y,h2));
    if(p1>p2)hi=x;else lo=x;
  }
  const float x=(lo+hi)*0.5f;
  return RayLength(x,h1)/c1+RayLength(range-x,h2)/c2;
}
float LevelTarget(float k){return k<0.5f ? 4.0f*k*k : DbToGain(LEVEL_BOOST_DB*(2.0f*k-1.0f));}   // noon = unity
float RangeTarget(float x){return RANGE_LO*powf(RANGE_HI/RANGE_LO,x);}

// 1. Analog transmitter / piezoelectric resonance.
struct Transmitter {
  ATone hp;Tone lp;Svf piezo;
  float flux=0.0f,iron_c=0.0f;
  void Init(){
    hp.Init(SR);float f=TX_HP_HZ;hp.SetFreq(f);
    lp.Init(SR);f=TX_LP_HZ;lp.SetFreq(f);
    piezo.Init(SR);piezo.SetFreq(TX_PIEZO_HZ);piezo.SetRes(TX_PIEZO_RES);
    iron_c=PoleCoef(TX_IRON_HZ);
  }
  float Process(float x){
    x=hp.Process(x);x=Tube(x,TX_DRIVE,TX_BIAS);x=Iron(x,flux,iron_c,TX_IRON_DRIVE);
    x=lp.Process(x);piezo.Process(x);
    return x+TX_PIEZO_MIX*piezo.Band();
  }
} tx;

// 2. Capture the most recent 100 ms you played, then play exactly one smooth pulse. Recording pauses while you're
// quiet (so a ping after you stop still has your last notes in it; before, it sent 100 ms of silence) and while
// the pulse plays.
struct Pulse {
  float mem[CAP_MEM]={};
  size_t pos=0,read_pos=0,remain=0;
  unsigned quiet=0u;
  void Init(){}
  void Trigger(){if(remain==0){read_pos=pos;remain=CAP_MEM;}}
  float Process(float x){
    quiet=fabsf(x)>PULSE_REC_LEVEL?0u:quiet+1u;              // samples since you last played
    if(remain==0){if(quiet<480u){mem[pos]=x;if(++pos==CAP_MEM)pos=0;}return x;}   // keeps going through 10 ms of quiet
    const float u=float(CAP_MEM-remain)/float(CAP_MEM-1);
    const float window=16.0f*u*u*(1.0f-u)*(1.0f-u);
    const float pulse=mem[read_pos]*window*PULSE_GAIN;
    if(++read_pos==CAP_MEM)read_pos=0;
    --remain;
    return x+pulse;
  }
} pulse;

// 3/4. Eight round-trip ray paths. Pressure-release surface inverts sign.
// Single shared line, convex shelves and positive interpolation give a
// conservative L-infinity bound on feedback (no FDN or fabricated RT60).
struct Ocean {
  float delay_s[PATH_COUNT]={},goal[PATH_COUNT]={},weight[PATH_COUNT]={},wg[PATH_COUNT]={};
  float low_gain[PATH_COUNT]={},high_gain[PATH_COUNT]={},lg[PATH_COUNT]={},hg[PATH_COUNT]={},low[PATH_COUNT]={};
  float range=60.0f,depth=50.0f,phase=0.0f,phase2=0.4f,layer=0.0f,hard=0.0f,motion=0.0f;
  float glide=0.0f,block_colour=0.0f,colour=0.0f,water_c=0.0f,regen=0.0f,regen_goal=0.0f;
  float tail=0.0f,metal_mode=0.0f,regen_mode=0.0f,regen_mode_target=0.0f;
  float seabed_trim=1.0f,repeater_trim=1.0f;
  Svf metal1,metal2;
  void Init(float r,float d,float m,float fb,bool therm,bool bottom,bool regenerative){
    ocean_mem.Init();glide=TimeCoef(PATH_GLIDE_MS);
    seabed_trim=DbToGain(SEABED_TRIM_DB);repeater_trim=DbToGain(REPEATER_TRIM_DB);colour=TimeCoef(COLOUR_GLIDE_MS);
    metal1.Init(SR);metal1.SetFreq(METAL_F1);metal1.SetRes(METAL_RES);
    metal2.Init(SR);metal2.SetFreq(METAL_F2);metal2.SetRes(METAL_RES);
    metal_mode=bottom?1.0f:0.0f;regen_mode=regenerative?1.0f:0.0f;
    block_colour=1.0f-expf(-float(BLOCK*GEOMETRY_BLOCKS)*1000.0f/(COLOUR_GLIDE_MS*SR));
    water_c=PoleCoef(WATER_SPLIT_HZ);range=r;depth=d;motion=m;
    layer=therm?1.0f:0.0f;hard=bottom?1.0f:0.0f;
    SetTargets(r,d,m,fb,therm,bottom,regenerative,BLOCK*GEOMETRY_BLOCKS);
    for(unsigned i=0;i<PATH_COUNT;++i){delay_s[i]=goal[i];weight[i]=wg[i];low_gain[i]=lg[i];high_gain[i]=hg[i];}
    regen=regen_goal;
  }
  void SetTargets(float r,float d,float m,float fb,bool therm,bool bottom,bool regenerative,size_t n){
    fonepole(range,r,block_colour);fonepole(depth,d,block_colour);
    fonepole(layer,therm?1.0f:0.0f,block_colour);fonepole(hard,bottom?1.0f:0.0f,block_colour);
    fonepole(motion,m,block_colour);
    const float rate=MOTION_RATE_HZ*(0.4f+0.6f*motion)+layer*THERMO_RATE_HZ*(0.25f+0.75f*motion);
    phase+=rate*float(n)/SR;
    phase2+=0.61f*rate*float(n)/SR;
    if(phase>=1.0f)phase-=1.0f;
    if(phase2>=1.0f)phase2-=1.0f;
    const float swing=fminf(range*THERMO_MAX_RANGE_FRACTION,MOTION_LIMIT_M*motion*motion+layer*THERMO_SWING_M*motion);
    const float moving=range+swing*sinf(2.0f*ECHO_PI*phase);
    const float moving2=range+swing*sinf(2.0f*ECHO_PI*phase2);
    const float zs=SOURCE_DEPTH_RATIO*depth,zt=TARGET_DEPTH_RATIO*depth,zl=LAYER_DEPTH_RATIO*depth;
    const float c1=SoundSpeed(SURFACE_TEMP,zl*0.5f);
    const float c2=SoundSpeed(SURFACE_TEMP+layer*(DEEP_TEMP-SURFACE_TEMP),(zl+depth)*0.5f);
    const float c_avg=2.0f*c1*c2/(c1+c2);
    const float direct=RayLength(moving,zt-zs),surf=RayLength(moving,zs+zt);
    const float bot=RayLength(moving2,2.0f*depth-zt-zs);
    const float bounce=RayLength(moving2,2.0f*depth+zt-zs);
    const float refr=RayLength(moving2,zt-zs);
    const float td=LayerTime(moving,zl-zs,zt-zl,c1,c2);
    const float ts=surf/c1,tb=bot/c_avg,tm=bounce/c_avg;
    const float tr=LayerTime(moving2,zl-zs,zt-zl,c1,c2);
    const float lengths[PATH_COUNT]={2.0f*direct,direct+surf,direct+bot,2.0f*surf,2.0f*bot,surf+bot,direct+bounce,2.0f*refr+0.35f*depth};
    const float times[PATH_COUNT]={2.0f*td,td+ts,td+tb,2.0f*ts,2.0f*tb,ts+tb,td+tm,2.0f*tr+0.35f*depth/c2};
    const float b=BOTTOM_SOFT+(BOTTOM_HARD-BOTTOM_SOFT)*hard,s=SURFACE_REFLECT;
    const float refl[PATH_COUNT]={1.0f,s,b,s*s,b*b,s*b,s*b,0.65f*layer};
    float total=0.0f;
    for(unsigned i=0;i<PATH_COUNT;++i){
      goal[i]=Clamp(times[i]*SR,2.0f,float(SEA_MEM-3));
      // geometrical spreading, normalized separately from absolute range loss
      wg[i]=refl[i]*lengths[0]/lengths[i];total+=fabsf(wg[i]);
      const float km=lengths[i]*0.001f;
      lg[i]=powf(10.0f,-ABSORB_SCALE*Absorption(ABSORB_LOW_KHZ)*km/20.0f);
      hg[i]=powf(10.0f,-ABSORB_SCALE*Absorption(ABSORB_HIGH_KHZ)*km/20.0f);
      // Extra sediment loss on paths that touch the seabed.
      if(i==2||i==4||i==5||i==6)hg[i]*=0.24f+0.74f*hard;
    }
    const float norm=PATH_WEIGHT_LIMIT/fmaxf(total,0.0001f);
    // Range attenuation and bounded receiver time-varying gain.
    const float range_loss=1.0f/(1.0f+range/360.0f);
    for(unsigned i=0;i<PATH_COUNT;++i)wg[i]*=norm*range_loss;
    regen_mode_target=regenerative?1.0f:0.0f;
    regen_goal=regenerative?REGEN_HIGH*powf(fb,REGEN_CURVE):REGEN_NORMAL*fb;
  }
  float Process(float x){
    float y=0.0f,direct=0.0f,bottom_return=0.0f;
    for(unsigned i=0;i<PATH_COUNT;++i){
      fonepole(delay_s[i],goal[i],glide);fonepole(weight[i],wg[i],colour);
      fonepole(low_gain[i],lg[i],colour);fonepole(high_gain[i],hg[i],colour);
      const float delayed=ocean_mem.Read(delay_s[i]); // linear interpolation: bounded
      fonepole(low[i],delayed,water_c);
      const float ray=high_gain[i]*delayed+(low_gain[i]-high_gain[i])*low[i];
      const float contribution=weight[i]*ray;
      y+=contribution;
      if(i==0)direct=ray;
      if(i==2||i==4||i==5||i==6)bottom_return+=contribution;
    }
    fonepole(regen,regen_goal,colour);
    fonepole(metal_mode,hard,colour);fonepole(regen_mode,regen_mode_target,colour);
    // Normal multipath decay vs. a direct-recirculating, saturating sonar repeater.
    // A convex blend keeps the loop norm <= 1 before feedback gain.
    const float loop_in=y+regen_mode*REGEN_DIRECT*(direct-y);
    const float loop_drive=REGEN_DRIVE+regen_mode*REGEN_HOT_DRIVE;
    const float loop=loop_in/(1.0f+loop_drive*fabsf(loop_in));
    ocean_mem.Write(x+regen*loop);
    // Seabed ringing is a reception characteristic, not in the stable loop.
    metal1.Process(bottom_return);metal2.Process(bottom_return);
    const float ringing=METAL_MIX*(metal1.Band()+METAL_BAND_MIX*metal2.Band());
    // Strong, compressed returns from the direct regenerative repeater.
    const float repeated=REGEN_WET_DIRECT*regen_mode*regen*direct/(1.0f+REGEN_HOT_DRIVE*fabsf(direct));
    const float trim=(1.0f+metal_mode*(seabed_trim-1.0f))*(1.0f+regen_mode*(repeater_trim-1.0f));
    const float result=trim*(y+metal_mode*ringing+repeated)*(1.0f-METAL_LEVEL_TRIM*metal_mode)*(1.0f-REGEN_LEVEL_TRIM*regen_mode*regen);
    tail=fmaxf(fabsf(result),tail*0.9994f);
    return result;
  }
  float TVG()const{return RX_TVG_MIN+(RX_TVG_MAX-RX_TVG_MIN)*Clamp(range/RANGE_HI,0.0f,1.0f);}
} ocean;

// 5. Hydrophone/piezo receiver, slow AVC, tube/iron, rectifier sag,
// bandlimited communications speaker. Noise follows the returned signal,
// so long echoes are audible but a silent input cannot create idle hum.
struct Receiver {
  ATone hp,vintage_hp;Tone lp,vintage_lp;Svf piezo;
  HalfBand vup,vdown;
  float flux=0.0f,iron_c=0.0f,env=0.0f,sag=0.0f,gate_env=0.0f,noise=0.0f;
  float drive=RX_DRIVE,drive_target=RX_DRIVE,aged=0.0f,aged_target=0.0f;
  float attack=0.0f,release=0.0f,sag_a=0.0f,sag_r=0.0f,gate_r=0.0f,glide=0.0f,noise_c=0.0f;
  float ac=1.0f,as=0.0f,hc=0.0f,hs=0.0f,agc=1.0f,agc_target=1.0f,old_set_trim=1.0f;
  uint32_t rng=0x91e10da5u;
  void Init(){
    hp.Init(SR);float f=RX_HP_HZ;hp.SetFreq(f);
    lp.Init(SR);f=RX_LP_HZ;lp.SetFreq(f);
    vintage_hp.Init(SR);f=VINTAGE_HP;vintage_hp.SetFreq(f);
    vintage_lp.Init(SR);f=VINTAGE_LP;vintage_lp.SetFreq(f);
    piezo.Init(SR);piezo.SetFreq(RX_PIEZO_HZ);piezo.SetRes(RX_PIEZO_RES);
    iron_c=PoleCoef(RX_TRANSFORMER_HZ);attack=TimeCoef(AVC_ATTACK_MS);release=TimeCoef(AVC_RELEASE_MS);
    sag_a=TimeCoef(SAG_ATTACK_MS);sag_r=TimeCoef(SAG_RELEASE_MS);gate_r=TimeCoef(GATE_RELEASE_MS);
    glide=TimeCoef(COLOUR_GLIDE_MS);noise_c=PoleCoef(2300.0f);
    hc=cosf(2.0f*ECHO_PI*HUM_HZ/SR);hs=sinf(2.0f*ECHO_PI*HUM_HZ/SR);
    old_set_trim=DbToGain(OLD_SET_TRIM_DB);
  }
  void SetTargets(float k,bool noise_on){
    drive_target=RX_DRIVE+RX_DRIVE_EXTRA*fmaxf(0.0f,2.0f*k-1.0f);
    aged_target=noise_on?1.0f:0.0f;
    agc_target=Clamp(AVC_TARGET/fmaxf(AVC_TARGET/AVC_MAX,env),AVC_MIN,AVC_MAX);
    const float norm=1.0f/sqrtf(fmaxf(0.1f,ac*ac+as*as));ac*=norm;as*=norm;
  }
  float Process(float x,float tvg){
    const float a=fabsf(x);
    fonepole(env,a,a>env?attack:release);fonepole(agc,agc_target,glide);
    fonepole(sag,a,a>sag?sag_a:sag_r);
    gate_env=fmaxf(a,gate_env*(1.0f-gate_r));
    const float gate=Clamp((gate_env-GATE_LOW)/(GATE_HIGH-GATE_LOW),0.0f,1.0f);
    fonepole(drive,drive_target,glide);fonepole(aged,aged_target,glide);
    const float next=ac*hc-as*hs;as=as*hc+ac*hs;ac=next;
    rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
    fonepole(noise,2.0f*float(rng>>8)/16777216.0f-1.0f,noise_c);
    x=x*RX_GAIN*tvg*agc/(1.0f+SAG_DEPTH*sag);
    x=x*(1.0f+aged*RIPPLE*(ac*ac-as*as))+aged*gate*NOISE_GAIN*noise;
    piezo.Process(x);x+=RX_PIEZO_MIX*piezo.Band();
    x=Tube(x,drive,RX_BIAS);x=Iron(x,flux,iron_c,RX_IRON_DRIVE);
    x=hp.Process(x);x=lp.Process(x);
    // Two receiver voicings: full bandwidth or overloaded narrowband audio.
    // the old set's tube is pushed hard: run it at twice the sample rate so its overtones don't fold back
    const float v0=vup.Run(2.0f*x),v1=vup.Run(0.0f);
    vdown.Run(SmoothTube(VINTAGE_PRE*v0,VINTAGE_DRIVE,VINTAGE_BIAS));
    float vintage=vdown.Run(SmoothTube(VINTAGE_PRE*v1,VINTAGE_DRIVE,VINTAGE_BIAS));
    vintage=vintage_hp.Process(vintage);vintage=vintage_lp.Process(vintage);
    const float coloured=(x+aged*(VINTAGE_GAIN*vintage-x))*(1.0f+aged*(old_set_trim-1.0f));
    return coloured*(1.0f+0.25f*(drive-RX_DRIVE))+aged*gate*HUM_GAIN*(as+0.35f*2.0f*ac*as);
  }
} receiver;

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
LatchSwitch bypass_fs;
float mix_s = 0.5f, level_s = 1.0f, wet_makeup = 1.0f, glide_coef = 0.001f;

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
unsigned geometry_tick=0;
void AudioCallback(float **in,float **out,size_t size){
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  terrarium.SetEffectOn(bypass_fs.Update(terrarium.FootswitchPressed(FOOTSWITCH_1)));
  if(terrarium.FootswitchTapped(FOOTSWITCH_2))pulse.Trigger();                // ping
  gate.Update();
  const float mix=KnobScaled(K_MIX),range=RangeTarget(KnobScaled(K_RANGE));
  const float depth=DEPTH_LO+(DEPTH_HI-DEPTH_LO)*KnobScaled(K_DEPTH);
  const float motion=KnobScaled(K_MOTION),fb=KnobScaled(K_REGEN),level_k=KnobScaled(K_LEVEL);
  const float level=LevelTarget(level_k);
  if(geometry_tick==0)ocean.SetTargets(range,depth,motion,fb,terrarium.Switch(SW_THERMO),terrarium.Switch(SW_SEABED),terrarium.Switch(SW_REPEATER),size*GEOMETRY_BLOCKS);
  if(++geometry_tick==GEOMETRY_BLOCKS)geometry_tick=0;
  receiver.SetTargets(level_k,terrarium.Switch(SW_OLDSET));
  const float tvg=ocean.TVG();
  for(size_t i=0;i<size;++i){
    const float x=gate.Process(in_cond.Process(in[0][i]));                  // 0
    const float sent=pulse.Process(tx.Process(x));                         // 1, 2 transmitter and ping
    const float echo=ocean.Process(sent);                                  // 3 the sea and the loop
    const float wet=receiver.Process(echo,tvg);                            // 4 receiver
    fonepole(mix_s,mix,glide_coef); fonepole(level_s,level,glide_coef);
    const float dry_g=1.0f-Smoothstep(MIX_DRY_HOLD,1.0f,mix_s);            // 5
    const float safe=limiter.Process(level_s*out_cond.Process(dry_g*x+mix_s*wet_makeup*wet));   // 6
    out[0][i]=terrarium.Output(in[0][i],safe);                             // bypass = untouched input
    out[1][i]=out[0][i];                                                   // mirrored
  }
  terrarium.SetLed(LED_2,pulse.remain>0||ocean.tail>0.018f);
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
  glide_coef = CoefFromMs(COLOUR_GLIDE_MS, sample_rate);
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  terrarium.Process();
  tx.Init();pulse.Init();
  ocean.Init(RangeTarget(KnobScaled(K_RANGE)),DEPTH_LO+(DEPTH_HI-DEPTH_LO)*KnobScaled(K_DEPTH),
    KnobScaled(K_MOTION),KnobScaled(K_REGEN),terrarium.Switch(SW_THERMO),terrarium.Switch(SW_SEABED),terrarium.Switch(SW_REPEATER));
  receiver.Init();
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
