// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// POINCARE - a reverb in a closed universe
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// There are no walls. Sound leaves you, goes all the way around a small curved universe, and comes back from
// every direction at once. In the Poincare dodecahedral space it comes back 120 ways; in a plain 3-sphere it
// comes back once, focused, from the far side.
//
// CONTROLS
//   KNOB_1 (A1) Mix         dry to wet. The dry stays full up to noon, then gives way
//   KNOB_2 (A2) Radius      the size of the universe, 3 m to 30 m. Bigger = longer gaps, lower modes
//   KNOB_3 (A3) Absorption  how much the space soaks up. CCW = rings long, CW = dies fast and dark
//   KNOB_4 (A4) Distance    how far you stand from the source. Further = the returns spread wider
//   KNOB_5 (A5) Motion      how far and how fast SW3 and SW4 move things. CCW = still
//   KNOB_6 (A6) Level       output volume: CCW silent, noon unity, CW +12 dB
//   SWITCH_1 (D10) Sphere   off = Poincare space (120 returns), on = the plain 3-sphere (one focused return)
//   SWITCH_2 (D9)  Disperse off = every pitch travels at the same speed, on = highs and lows drift apart
//   SWITCH_3 (D8)  Orbit    off = you stand still, on = you circle the source
//   SWITCH_4 (D7)  Breathe  off = fixed size, on = the universe slowly swells and shrinks
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Freeze: tap = on/off, hold = only while held. The universe holds and stops listening
//   BOTH           Infinite: it holds forever and keeps listening, so what you play stacks on top. Tap
//                  FOOTSWITCH_2 (or both again) to let go
//   LED_1          on = effect on
//   LED_2          on = frozen or infinite
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] -------------------------------------------------------------> [5 Mix]
//   wet: [0] > [1 Wet feed] > [2 Round trips] > [3 Returns] --- above the crossover --+
//              [1 Wet feed] > [4 Low modes] -------------------- below the crossover --+> [5 Wet blend] > [5 Mix]
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//   The geometry is worked out 250 times a second in loop(), out of the audio.
//
// HOW IT WORKS
//   Round trips. Each space has one loop as long as a trip around the universe (half for Poincare space, where
//   the far side is folded back onto you). It sets the decay: lows, mids and highs each die at their own rate.
//   Returns. The 120 ways back are read from that loop's history at the length of each geodesic, as 60 pairs.
//   Low modes. Below the crossover a ray picture is wrong, so twenty-eight resonators play the space's own
//   standing waves instead, at their real frequencies. A crossover joins the two halves.
//   The sound straight from source to you is taken out: you only hear what came back around the universe.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The GROUP DATA below it is the
//   geometry of the space; leave it alone.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU: about 181,000 instructions per 1 ms block in Poincare space (the 3-sphere is lighter), counted on an
//   emulated Cortex-M7 build, not timed on a pedal. The geometry is worked out in loop(), outside that.
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
//   Memory: the Poincare loop (64 KB) sits in the Seed's fastest RAM (DTCM, unused by the Arduino build), the
//   3-sphere loop (128 KB) in the external SDRAM.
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

// --- 1 Wet feed ----------------------------------------------------------------------------------
const float FEED_LOWCUT_HZ    = 25.0f;    // Hz, the lows kept out of the universe. Safe 20..120
const float FEED_HICUT_HZ     = 16000.0f; // Hz, the highs kept out. Safe 6000..18000

// --- 2-3 The universe (KNOB_2, KNOB_3, KNOB_4) -----------------------------------------------------
const float RADIUS_MIN        = 3.0f;     // m, KNOB_2 CCW. Safe 2..6
const float RADIUS_MAX        = 30.0f;    // m, KNOB_2 CW. Longer than 30 won't fit the 3-sphere loop. Safe 10..30
const float DISTANCE_MIN      = 0.055f;   // KNOB_4 CCW, as an angle (radians) around the universe. Safe 0.03..0.1
const float DISTANCE_MAX      = 0.295f;   // KNOB_4 CW. Keep well under 0.4 (the returns pile up). Safe 0.2..0.35
const float RING_LOW_S        = 3.5f;     // s, how long the lowest lows ring at KNOB_3 noon. Safe 1..8
const float RING_HIGH_S       = 0.60f;    // s, how long the highest highs ring at noon. Safe 0.2..2
const float RING_SPLIT_HZ     = 2000.0f;  // Hz, where the ring time is halfway between. Safe 800..5000
const float ABSORB_RANGE      = 4.0f;     // KNOB_3 CCW rings this many times longer, CW this many shorter. Safe 1.5..5
const float SHELF_LO_HZ       = 1000.0f;  // Hz, the loop's low band ends here. Safe 400..1500
const float SHELF_HI_HZ       = 2200.0f;  // Hz, its high band starts here. Safe 1500..5000
const float CROSS_POINCARE    = 29.0f;    // crossover between modes and returns, in units of c/(2 pi R). Safe 15..40
const float CROSS_SPHERE      = 12.0f;    // the same for the 3-sphere. Safe 6..20

// --- 2-3 Movement (KNOB_5, SWITCH_2, SWITCH_3, SWITCH_4) -------------------------------------------
const float DISPERSION        = 0.03f;    // SW2: how far highs run ahead, a share of the round trip. Safe 0..0.05
const float BREATHE_DEPTH     = 0.075f;   // SW4: how far the radius swells at KNOB_5 CW, a share. Safe 0..0.1
const float MOTION_RATE_MIN   = 0.04f;    // Hz, the orbit/breathing rate just above KNOB_5 CCW. Safe 0.02..0.1
const float MOTION_RATE_MAX   = 0.72f;    // Hz, at CW. Safe 0.2..1
const float GLIDE_MS          = 100.0f;   // ms, lengths and decays glide over this. Safe 50..250
const float TOPOLOGY_FADE_MS  = 95.0f;    // ms, SW1 crossfades the two spaces. Safe 50..300
const float LOOP_START_MS     = 40.0f;    // ms, the space SW1 brings in fades its loop up over this. Safe 10..100

// --- 3 Freeze and Infinite (footswitches) ---------------------------------------------------------
const float FREEZE_MS         = 150.0f;   // ms, Freeze and Infinite fade in and out. Safe 100..300
const float FREEZE_GAIN       = 0.99999f; // how much a frozen loop keeps each round trip. Under 1. Safe 0.9999..0.99999
const float INFINITE_GAIN     = 0.9996f;  // the same for Infinite (fades over minutes). Safe 0.999..0.9999
const float INFINITE_INPUT    = 0.5f;     // how much of your playing stacks into an infinite universe. Safe 0.1..1
const float HOLD_MAX_DB       = 3.0f;     // dB, a frozen hold is kept at the level it started, by at most this much.
                                          // Safe 0..6
const float TANK_RAIL         = 4.0f;     // the most the loops can hold. Normal playing stays far below. Safe 2..6

// --- 5 Mix (KNOB_1) ------------------------------------------------------------------------------
const float MIX_DRY_HOLD      = 0.50f;    // KNOB_1 position where the dry starts to fade. Safe 0.3..1
const float WET_MAKEUP_DB     = 0.0f;   // dB on the wet, so Mix CW sits near the dry. Safe -6..+8
const float WET_LOWCUT_HZ     = 60.0f;    // Hz, the wet's lowest lows. Safe 30..120
const float WET_HICUT_HZ      = 12000.0f; // Hz, the wet's highest highs. Safe 6000..16000
// Level matching, dB on the wet so Radius, Distance and SW1 don't jump the volume.
// [Poincare / 3-sphere][Radius CCW, noon, CW][Distance CCW, noon, CW]; in between is blended.
const float LEVEL_MATCH_DB[2][3][3] = {
  {{-9.0f, -13.0f, -15.5f}, {-4.5f, -10.0f, -14.0f}, {1.0f, -5.5f, -9.0f}},
  {{-4.5f, -4.0f, -4.0f}, {0.0f, -1.0f, 0.5f}, {9.0f, 9.5f, 9.5f}}
};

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
// GROUP DATA - the 120 symmetries of the Poincare space (unit quaternions, one of each +/- pair). Leave alone.
// =============================================================================
const int PAIRS = 60, MODES = 28, DISP_STAGES = 8;
const float GROUP[PAIRS][4] = {
  {1.000000000f,0.000000000f,0.000000000f,0.000000000f}, {0.000000000f,-1.000000000f,0.000000000f,0.000000000f}, {0.000000000f,0.000000000f,-1.000000000f,0.000000000f},
  {0.000000000f,0.000000000f,0.000000000f,-1.000000000f}, {-0.500000000f,-0.500000000f,-0.500000000f,-0.500000000f}, {-0.500000000f,-0.500000000f,-0.500000000f,0.500000000f},
  {-0.500000000f,-0.500000000f,0.500000000f,-0.500000000f}, {-0.500000000f,-0.500000000f,0.500000000f,0.500000000f}, {-0.500000000f,0.500000000f,-0.500000000f,-0.500000000f},
  {-0.500000000f,0.500000000f,-0.500000000f,0.500000000f}, {-0.500000000f,0.500000000f,0.500000000f,-0.500000000f}, {-0.500000000f,0.500000000f,0.500000000f,0.500000000f},
  {0.000000000f,-0.500000000f,-0.809016994f,-0.309016994f}, {0.000000000f,-0.500000000f,-0.809016994f,0.309016994f}, {0.000000000f,-0.500000000f,0.809016994f,-0.309016994f},
  {0.000000000f,-0.500000000f,0.809016994f,0.309016994f}, {0.000000000f,-0.809016994f,-0.309016994f,-0.500000000f}, {0.000000000f,-0.809016994f,0.309016994f,-0.500000000f},
  {0.000000000f,0.809016994f,-0.309016994f,-0.500000000f}, {0.000000000f,0.809016994f,0.309016994f,-0.500000000f}, {0.000000000f,-0.309016994f,-0.500000000f,-0.809016994f},
  {0.000000000f,0.309016994f,-0.500000000f,-0.809016994f}, {0.000000000f,-0.309016994f,-0.500000000f,0.809016994f}, {0.000000000f,0.309016994f,-0.500000000f,0.809016994f},
  {-0.500000000f,0.000000000f,-0.309016994f,-0.809016994f}, {-0.500000000f,0.000000000f,0.309016994f,-0.809016994f}, {-0.500000000f,0.000000000f,-0.309016994f,0.809016994f},
  {-0.500000000f,0.000000000f,0.309016994f,0.809016994f}, {-0.500000000f,-0.809016994f,0.000000000f,-0.309016994f}, {-0.500000000f,-0.809016994f,0.000000000f,0.309016994f},
  {-0.500000000f,0.809016994f,0.000000000f,-0.309016994f}, {-0.500000000f,0.809016994f,0.000000000f,0.309016994f}, {-0.500000000f,-0.309016994f,-0.809016994f,0.000000000f},
  {-0.500000000f,0.309016994f,-0.809016994f,0.000000000f}, {-0.500000000f,-0.309016994f,0.809016994f,0.000000000f}, {-0.500000000f,0.309016994f,0.809016994f,0.000000000f},
  {-0.809016994f,0.000000000f,-0.500000000f,-0.309016994f}, {-0.809016994f,0.000000000f,-0.500000000f,0.309016994f}, {0.809016994f,0.000000000f,-0.500000000f,-0.309016994f},
  {0.809016994f,0.000000000f,-0.500000000f,0.309016994f}, {-0.809016994f,-0.500000000f,-0.309016994f,0.000000000f}, {-0.809016994f,-0.500000000f,0.309016994f,0.000000000f},
  {0.809016994f,-0.500000000f,-0.309016994f,0.000000000f}, {0.809016994f,-0.500000000f,0.309016994f,0.000000000f}, {-0.809016994f,-0.309016994f,0.000000000f,-0.500000000f},
  {-0.809016994f,0.309016994f,0.000000000f,-0.500000000f}, {0.809016994f,-0.309016994f,0.000000000f,-0.500000000f}, {0.809016994f,0.309016994f,0.000000000f,-0.500000000f},
  {-0.309016994f,0.000000000f,-0.809016994f,-0.500000000f}, {0.309016994f,0.000000000f,-0.809016994f,-0.500000000f}, {-0.309016994f,0.000000000f,0.809016994f,-0.500000000f},
  {0.309016994f,0.000000000f,0.809016994f,-0.500000000f}, {-0.309016994f,-0.500000000f,0.000000000f,-0.809016994f}, {0.309016994f,-0.500000000f,0.000000000f,-0.809016994f},
  {-0.309016994f,-0.500000000f,0.000000000f,0.809016994f}, {0.309016994f,-0.500000000f,0.000000000f,0.809016994f}, {-0.309016994f,-0.809016994f,-0.500000000f,0.000000000f},
  {0.309016994f,-0.809016994f,-0.500000000f,0.000000000f}, {-0.309016994f,0.809016994f,-0.500000000f,0.000000000f}, {0.309016994f,0.809016994f,-0.500000000f,0.000000000f}
};
// The standing waves that exist in Poincare space (all the others cancel out)
const int PDS_K[MODES] = {12, 20, 24, 30, 32, 36, 40, 42, 44, 48, 50, 52, 54, 56, 60, 62, 64, 66, 68, 70, 72, 74, 76, 78, 80, 82, 84, 86};
const unsigned PDS_LEN = 16384, SPH_LEN = 32768, DIRECT_LEN = 2048;   // loop sizes (powers of two)

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_MIX = KNOB_1, K_RADIUS = KNOB_2, K_ABSORB = KNOB_3, K_DISTANCE = KNOB_4, K_MOTION = KNOB_5, K_LEVEL = KNOB_6;
const int SW_SPHERE = SWITCH_1, SW_DISPERSE = SWITCH_2, SW_ORBIT = SWITCH_3, SW_BREATHE = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const float SR = 48000.0f, C_SOUND = 343.0f, TWO_PI_F = 2.0f * PI_F;
const size_t BLOCK = 48;                              // the returns are rendered this many samples at a time
const unsigned FRAME_MS = 4;                          // the geometry is worked out this often (ms)
float sample_rate = 48000.0f, block_ms = 1.0f;
struct Frame;
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float Blend(float a, float b, float k) { return a + k * (b - a); }
float PoleHz(float hz) { return 1.0f - expf(-TWO_PI_F * hz / SR); }
float Match3(const float *m, float k) { return k < 0.5f ? Blend(m[0], m[1], 2.0f * k) : Blend(m[1], m[2], 2.0f * k - 1.0f); }
float Match9(const float (*m)[3], float kr, float kd) {
  const float r[3] = {Match3(m[0], kd), Match3(m[1], kd), Match3(m[2], kd)};
  return Match3(r, kr);
}
template <class F> void SetHz(F &f, float hz) { f.SetFreq(hz); }   // DaisySP wants a variable, not a constant
template <class F> float Run(F &f, float x) { return f.Process(x); }
float Radius(float k) { return RADIUS_MIN * powf(RADIUS_MAX / RADIUS_MIN, k); }
float RingTime(float hz, float scale) { const float a = hz / RING_SPLIT_HZ; return scale * (RING_HIGH_S + (RING_LOW_S - RING_HIGH_S) / (1.0f + a * a)); }
float Decay(float samples, float hz, float scale) { return expf(-6.90775528f * samples / (SR * RingTime(hz, scale))); }
float Rail(float v) {                                 // straight to 90% of TANK_RAIL, then rounds off toward 115%
  const float a = fabsf(v), k = 0.9f * TANK_RAIL;
  if (a <= k) return v;
  const float o = a - k;
  return copysignf(k + o / (1.0f + 4.0f * o / TANK_RAIL), v);
}
float Hermite(float a, float b, float c, float d, float t) {   // 4-point cubic read, for a moving loop
  const float m = 0.5f * (c - a), n = 0.5f * (d - b);
  return b + t * (m + t * (3.0f * (c - b) - 2.0f * m - n + t * (2.0f * (b - c) + m + n)));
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

// ---- Loop memory. DTCM (0x20000000) is the M7's zero-wait RAM; the Arduino build leaves it empty.
#if defined(STM32H7xx)
float *const pds_mem = (float *)0x20000000;          // 64 KB of DTCM
#else
float pds_store[PDS_LEN]; float *const pds_mem = pds_store;
#endif
float DSY_SDRAM_BSS sph_mem[SPH_LEN];                 // 128 KB, external SDRAM
float direct_mem[DIRECT_LEN];
unsigned direct_pos = 0;

// ---- Geometry frame: everything the audio needs, worked out in loop() every FRAME_MS. Two copies: loop() fills one
//      while the audio reads the other.
struct TapPair { float d1, d2, g1, g2; };             // a pair of returns: both lengths (samples) and strengths
struct ModeControl { float c, s, ic, w; };            // a standing wave: rotation (cos, sin), ring per sample, weight
struct LoopControl { float period, read_delay, lo, mid, hi, ap_a, ap_q, cross; };
struct Frame {
  TapPair tap[PAIRS], sphere;
  LoopControl tank[2];
  ModeControl mode[2][MODES];
  float direct, direct_gain, topology, motion, trim[2];
};
Frame frames[2];
volatile unsigned front = 0;
volatile bool sw_sphere = false, sw_disperse = false, sw_orbit = false, sw_breathe = false;
volatile bool frozen = false, infinite = false;

struct Geometry {
  float last_r = 10.0f, r_glide = 10.0f, angle_glide = 0.175f, phase = 0.0f, orbit = 0.0f, breathe = 0.0f, disperse = 0.0f;
  void Init() { r_glide = Radius(KnobScaled(K_RADIUS)); angle_glide = Blend(DISTANCE_MIN, DISTANCE_MAX, KnobScaled(K_DISTANCE)); }
  void Compile(Frame &f) {
    const float motion_k = KnobScaled(K_MOTION), r_target = Radius(KnobScaled(K_RADIUS));
    const float loss = powf(ABSORB_RANGE, 1.0f - 2.0f * KnobScaled(K_ABSORB));
    fonepole(r_glide, r_target, 0.035f);
    fonepole(angle_glide, Blend(DISTANCE_MIN, DISTANCE_MAX, KnobScaled(K_DISTANCE)), 0.035f);
    fonepole(orbit, sw_orbit ? motion_k : 0.0f, 0.06f);
    fonepole(breathe, sw_breathe ? motion_k : 0.0f, 0.06f);
    fonepole(disperse, sw_disperse ? 1.0f : 0.0f, 0.06f);
    phase += TWO_PI_F * Blend(MOTION_RATE_MIN, MOTION_RATE_MAX, motion_k * motion_k) * 0.001f * (float)FRAME_MS;
    if (phase > TWO_PI_F) phase -= TWO_PI_F;
    float r = r_glide * (1.0f + BREATHE_DEPTH * breathe * sinf(phase));
    if (frozen || infinite) r = last_r; else last_r = r;   // a held universe keeps its size
    // Where you stand, as a unit quaternion; SW3 walks it round a closed path
    const float az = 0.99f + orbit * 2.4f * sinf(phase), el = 0.42f + orbit * 0.65f * cosf(phase);
    const float sa = sinf(angle_glide), q0 = cosf(angle_glide);
    const float qx = sa * cosf(el) * cosf(az), qy = sa * cosf(el) * sinf(az), qz = sa * sinf(el);
    const float to_samples = r * SR / C_SOUND, half_trip = PI_F * to_samples;
    float dots[PAIRS], u0[PAIRS], u1[PAIRS];
    const float direct = angle_glide * to_samples;
    for (int i = 0; i < PAIRS; ++i) {                 // each symmetry = one way back, and its antipode
      const float *g = GROUP[i];
      const float dot = fclamp(g[0] * q0 - g[1] * qx - g[2] * qy - g[3] * qz, -0.99999f, 0.99999f);
      dots[i] = dot; u0[i] = 1.0f; u1[i] = 2.0f * dot;
      const float theta = acosf(dot), d = theta * to_samples;
      const float weight = sa / sqrtf(fmaxf(0.00001f, 1.0f - dot * dot));   // curved space focuses, not 1/r
      f.tap[i] = {d, half_trip - d, weight * Decay(d, 1200.0f, loss), weight * Decay(half_trip - d, 1200.0f, loss)};
    }
    // 3-sphere: the direct path, and the long way round (inverted: it passed the focus on the far side)
    f.sphere = {direct, 2.0f * half_trip - direct, Decay(direct, 1200.0f, loss), -Decay(2.0f * half_trip - direct, 1200.0f, loss)};
    f.direct = direct; f.direct_gain = Decay(direct, 1200.0f, loss);
    for (int j = 0; j < 2; ++j) {                     // the round-trip loops (Poincare: half a trip)
      const float period = j ? 2.0f * half_trip : half_trip;
      const float total = period * DISPERSION * disperse;
      const float a = (1.0f - total / (float)DISP_STAGES) / (1.0f + total / (float)DISP_STAGES);
      f.tank[j] = {period, period - total, Decay(period, 100.0f, loss), Decay(period, 1200.0f, loss), Decay(period, 7500.0f, loss),
                   a, sqrtf(fmaxf(0.0f, 1.0f - a * a)),
                   fclamp(C_SOUND * (j ? CROSS_SPHERE : CROSS_POINCARE) / (TWO_PI_F * r), 35.0f, 2000.0f)};
    }
    // Standing waves: frequency from k(k+2)/R^2, weight from the space's projector at your position
    int next = 0;
    const float scale = 2.0f * C_SOUND * C_SOUND * sa / (PI_F * r * r * SR);
    float s0 = 1.0f, s1 = 2.0f * q0;
    for (int k = 1; k <= PDS_K[MODES - 1]; ++k) {
      if (k > 1) {
        for (int i = 0; i < PAIRS; ++i) { const float z = 2.0f * dots[i] * u1[i] - u0[i]; u0[i] = u1[i]; u1[i] = z; }
        const float z = 2.0f * q0 * s1 - s0; s0 = s1; s1 = z;
      }
      for (int j = 0; j < 2; ++j) {
        const int index = j ? k - 1 : next;
        if (index >= MODES || (!j && k != PDS_K[index])) continue;
        float sum = s1;
        if (!j) { sum = 0.0f; for (int i = 0; i < PAIRS; ++i) sum += 2.0f * u1[i]; }
        float freq = C_SOUND * sqrtf((float)k * (float)(k + 2)) / (TWO_PI_F * r);
        const float u = freq / 6000.0f;
        freq *= 1.0f + DISPERSION * disperse * u * u / (1.0f + u * u);
        const float alpha = 6.90775528f / RingTime(freq, loss), rad = expf(-alpha / SR);
        const float omega = TWO_PI_F * freq;
        const float omega_d = sqrtf(fmaxf(1.0f, omega * omega - alpha * alpha));
        const float arg = omega_d / SR;
        f.mode[j][index] = {cosf(arg), sinf(arg), rad, scale * (float)(k + 1) * sum / omega_d};
        if (!j) ++next;
      }
    }
    f.topology = sw_sphere ? 1.0f : 0.0f;
    f.motion = fclamp(breathe * 20.0f, 0.0f, 1.0f);
    const float kr = KnobScaled(K_RADIUS), kd = KnobScaled(K_DISTANCE);
    for (int j = 0; j < 2; ++j) f.trim[j] = DbToGain(Match9(LEVEL_MATCH_DB[j], kr, kd));
  }
};
Geometry geometry;

// ---- 1 Wet feed: the lows and highs kept out of the universe (the dry stays whole)
struct WetFeed {
  ATone hp; Tone lp;
  void Init() { hp.Init(sample_rate); SetHz(hp, FEED_LOWCUT_HZ); lp.Init(sample_rate); SetHz(lp, FEED_HICUT_HZ); }
  float Process(float x) { return Run(lp, Run(hp, x)); }
};

// ---- 2 A round-trip loop. Still: allpass fractional read (lossless, holds a freeze). Breathing: a cubic read.
//      SW2 adds a chain of allpasses (highs arrive early). Then the three-band decay, and back in.
//      The space not in use just records its input, and starts looping when SW1 brings it in.
struct Loop {
  float *mem = nullptr; unsigned mask = 0, pos = 0; float sign = 1.0f;
  LoopControl cur = {};
  float lo = 0.0f, hi = 0.0f, p_lo = 0.0f, p_hi = 0.0f, ap = 0.0f;
  float lattice[DISP_STAGES] = {}, last_delay = 0.0f, hold_delay = 0.0f;
  bool held = false, fresh = false;
  float ap_target = 1.0f;
  float glide = 0.0f, block_glide = 0.0f, motion_coef = 0.0f, moving = 0.0f, loop_in = 1.0f, loop_step = 0.001f;
  void Init(float *storage, unsigned n, float polarity, const LoopControl &g) {
    mem = storage; mask = n - 1; sign = polarity; memset(mem, 0, n * sizeof(float));
    cur = g; last_delay = g.read_delay; ap_target = g.ap_a;
    glide = CoefFromMs(GLIDE_MS, SR); block_glide = 1.0f - expf(-1000.0f * (float)BLOCK / (SR * GLIDE_MS));
    p_lo = PoleHz(SHELF_LO_HZ); p_hi = PoleHz(SHELF_HI_HZ); motion_coef = CoefFromMs(60.0f, SR);
    loop_step = 1000.0f / (SR * LOOP_START_MS);
  }
  void Update(const LoopControl &g, float freeze, float endless) {   // once per block
    fonepole(cur.lo, g.lo, block_glide); fonepole(cur.mid, g.mid, block_glide); fonepole(cur.hi, g.hi, block_glide);
    if (freeze < 0.001f && endless < 0.001f) ap_target = g.ap_a;   // a held universe keeps its dispersion
    if (freeze > 0.02f || endless > 0.02f) { if (!held) { hold_delay = cur.read_delay; held = true; } }   // park the length
    else held = false;
    last_delay = held ? hold_delay : g.read_delay;
  }
  void Record(float x) { fonepole(cur.read_delay, last_delay, glide); mem[pos] = x; pos = (pos + 1) & mask; }
  void Restart() { moving = 0.0f; memset(lattice, 0, sizeof(lattice)); fresh = true; loop_in = 0.0f; }
  void Process(float x, float freeze, float endless, float motion) {
    fonepole(cur.read_delay, last_delay, glide);
    const float d = cur.read_delay;
    int n = (int)d; float fr = d - (float)n;
    if (fr < 0.1f) { fr += 1.0f; --n; }
    const unsigned i = (pos - (unsigned)n) & mask;
    const float a = (1.0f - fr) / (1.0f + fr);
    if (fresh) ap = mem[(i - 1) & mask];              // a loop coming back in starts from its own history, no step
    const float parked = a * mem[i] + mem[(i - 1) & mask] - a * ap; ap = parked;
    fonepole(moving, motion * (1.0f - freeze) * (1.0f - endless), motion_coef);
    float raw = parked;
    if (moving > 0.001f) {
      const unsigned j = (pos - (unsigned)d) & mask;
      const float z = Hermite(mem[(j + 1) & mask], mem[j], mem[(j - 1) & mask], mem[(j - 2) & mask], d - (float)(int)d);
      raw = Blend(parked, z, moving);
    }
    fonepole(cur.ap_a, ap_target, glide);              // every sample: a stepped chain would ring at the top
    cur.ap_q = sqrtf(fmaxf(0.0f, 1.0f - cur.ap_a * cur.ap_a));
    if (cur.ap_q < 0.0001f) memset(lattice, 0, sizeof(lattice));   // switched out: nothing left to come back
    else {                                            // SW2: normalized allpass chain, keeps energy
      for (int j = 0; j < DISP_STAGES; ++j) {
        const float z = cur.ap_a * raw + cur.ap_q * lattice[j];
        lattice[j] = cur.ap_q * raw - cur.ap_a * lattice[j]; raw = z;
      }
    }
    if (fresh) { lo = hi = raw; fresh = false; }
    fonepole(lo, raw, p_lo); fonepole(hi, raw, p_hi);
    const float damp = cur.hi * raw + (cur.mid - cur.hi) * hi + (cur.lo - cur.mid) * lo;
    const float feedback = Blend(Blend(damp, INFINITE_GAIN * raw, endless), FREEZE_GAIN * raw, freeze);
    loop_in = fminf(1.0f, loop_in + loop_step);      // a restarted loop fades its feedback in (no step to go round)
    mem[pos] = Rail(x + sign * loop_in * feedback);   // the loop is kept under TANK_RAIL
    pos = (pos + 1) & mask;
  }
};

// ---- 3 Returns: 60 pairs of reads from the Poincare loop (or one pair from the 3-sphere loop), a block at a time.
//      Each read head is a 16.16 fixed-point position that keeps running from block to block and steers toward its
//      new length, so it never jumps. Reads are linear (outside the loop, so no loss builds up).
int32_t Wrap(uint32_t delta, uint32_t span) {         // shortest way round the ring, signed
  delta &= span - 1u;
  return delta >= span / 2u ? (int32_t)delta - (int32_t)(span / 2u) - (int32_t)(span / 2u) : (int32_t)delta;
}
uint32_t Q16(float d) { const int w = (int)d; return ((uint32_t)w << 16) + (uint32_t)((d - (float)w) * 65536.0f); }
struct Returns {
  TapPair cur[PAIRS], scur, dcur;
  uint32_t head[PAIRS][2], shead[2], dhead[2];
  float bc = 0.0f;
  void Init(const Frame &f) { for (int i = 0; i < PAIRS; ++i) cur[i] = f.tap[i]; scur = f.sphere; dcur = Direct(f); bc = 1.0f - expf(-1000.0f * (float)BLOCK / (SR * GLIDE_MS)); }
  // The straight path, read exactly like the returns so it cancels exactly (only its second head carries no weight)
  static TapPair Direct(const Frame &f) { return {f.direct, f.direct, f.direct_gain, 0.0f}; }
  void Park(uint32_t *h, unsigned end, const TapPair &g) { h[0] = (end << 16) - Q16(g.d1); h[1] = (end << 16) - Q16(g.d2); }
  void Pair(float *out, unsigned count, const float *buf, unsigned mask, unsigned start, TapPair &t, const TapPair &g, uint32_t *h) {
    const float d1 = Blend(t.d1, g.d1, bc), d2 = Blend(t.d2, g.d2, bc), g1 = Blend(t.g1, g.g1, bc), g2 = Blend(t.g2, g.g2, bc);
    const float inv = 1.0f / (float)count;
    const unsigned end = start + count;
    const uint32_t span = (mask + 1u) << 16;          // the ring's length in 16.16
    const int32_t step1 = Wrap(((end << 16) - Q16(d1)) - h[0], span) / (int32_t)count;   // aim at the new length
    const int32_t step2 = Wrap(((end << 16) - Q16(d2)) - h[1], span) / (int32_t)count;
    uint32_t p1 = h[0], p2 = h[1];
    float w1 = t.g1, w2 = t.g2;
    const float dw1 = (g1 - w1) * inv, dw2 = (g2 - w2) * inv;
    for (unsigned j = 0; j < count; ++j) {
      const unsigned a = (p1 >> 16) & mask, b = (p2 >> 16) & mask;
      const float x = Blend(buf[a], buf[(a + 1) & mask], (float)(p1 & 65535) * 0.0000152587890625f);
      const float y = Blend(buf[b], buf[(b + 1) & mask], (float)(p2 & 65535) * 0.0000152587890625f);
      out[j] += w1 * x + w2 * y; p1 += (uint32_t)step1; p2 += (uint32_t)step2; w1 += dw1; w2 += dw2;
    }
    h[0] = p1; h[1] = p2;
    t = {d1, d2, g1, g2};
  }
  void Process(float *a, float *b, float *direct, unsigned count, const Loop &pds, const Loop &sph, unsigned pa, unsigned pb,
               unsigned pd, const Frame &f, bool use_pds, bool use_sphere) {
    Pair(direct, count, direct_mem, DIRECT_LEN - 1, pd, dcur, Direct(f), dhead);
    for (int i = 0; i < PAIRS; ++i) {
      if (use_pds) Pair(a, count, pds.mem, pds.mask, pa, cur[i], f.tap[i], head[i]);
      else { cur[i] = f.tap[i]; Park(head[i], pa + count, f.tap[i]); }   // a space not in use stays aimed
    }
    if (use_sphere) Pair(b, count, sph.mem, sph.mask, pb, scur, f.sphere, shead);
    else { scur = f.sphere; Park(shead, pb + count, f.sphere); }
  }
};

// ---- 4 Low modes: each standing wave is a decaying rotation with its weight at your position
struct LowModes {
  ModeControl cur[MODES];
  float zc[MODES] = {}, zs[MODES] = {}, bc = 0.0f;
  void Init(const ModeControl *g) { for (int i = 0; i < MODES; ++i) cur[i] = g[i]; bc = 1.0f - expf(-1000.0f * (float)BLOCK / (SR * GLIDE_MS)); }
  void Update(const ModeControl *g, float freeze, float endless) {   // once per block
    const float hold = Blend(endless, 1.0f, freeze);
    for (int i = 0; i < MODES; ++i) {
      fonepole(cur[i].c, g[i].c, bc); fonepole(cur[i].s, g[i].s, bc);
      fonepole(cur[i].ic, Blend(g[i].ic, 0.99999994f, hold), bc); fonepole(cur[i].w, g[i].w, bc);
      const float norm = sqrtf(cur[i].c * cur[i].c + cur[i].s * cur[i].s);   // keep it a pure rotation
      if (norm > 0.5f) { cur[i].c /= norm; cur[i].s /= norm; }
    }
  }
  float Process(float x) {
    float sum = 0.0f;
    for (int i = 0; i < MODES; ++i) {
      const ModeControl &g = cur[i];
      const float u = zc[i], v = zs[i];
      zc[i] = g.ic * (g.c * u - g.s * v) + x; zs[i] = g.ic * (g.s * u + g.c * v);
      if (fabsf(zc[i]) > 4096.0f || fabsf(zs[i]) > 4096.0f) { zc[i] *= 0.5f; zs[i] *= 0.5f; }   // runaway guard only
      sum += g.w * zs[i];
    }
    return sum;
  }
  void Clear() { memset(zc, 0, sizeof(zc)); memset(zs, 0, sizeof(zs)); }
};

// ---- 4 Crossover (Linkwitz-Riley 4th order): returns above, low modes below
struct CrossBiquad {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f, z1 = 0.0f, z2 = 0.0f;
  void Set(float f, bool hp) {
    const float w = TWO_PI_F * f / SR, cs = cosf(w), sn = sinf(w), a = sn * 0.70710678118f, inv = 1.0f / (1.0f + a);
    b0 = (hp ? 0.5f * (1.0f + cs) : 0.5f * (1.0f - cs)) * inv; b1 = (hp ? -2.0f : 2.0f) * b0; b2 = b0;
    a1 = -2.0f * cs * inv; a2 = (1.0f - a) * inv;
  }
  float Process(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};
struct Crossover {
  CrossBiquad lp[2], hp[2];
  float hz = 100.0f, bc = 0.0f;
  void Init(float f) { hz = f; bc = 1.0f - expf(-1000.0f * (float)BLOCK / (SR * GLIDE_MS)); Set(); }
  void Set() { for (int i = 0; i < 2; ++i) { lp[i].Set(hz, false); hp[i].Set(hz, true); } }
  void Update(float f) { fonepole(hz, f, bc); Set(); }
  float Process(float high, float low) { return hp[1].Process(hp[0].Process(high)) + lp[1].Process(lp[0].Process(low)); }
};

// ---- 5 Wet blend: tone, and a slow keeper that holds a frozen universe at the level it was frozen at
struct WetBlend {
  ATone hp; Tone lp;
  float hold_energy = 0.0f, hold_ref = 0.0f, hold_gain = 1.0f, hec = 0.0f, hgc = 0.0f, hold_max = 1.0f;
  void Init() {
    hp.Init(sample_rate); SetHz(hp, WET_LOWCUT_HZ); lp.Init(sample_rate); SetHz(lp, WET_HICUT_HZ);
    hec = CoefFromMs(250.0f, SR); hgc = CoefFromMs(300.0f, SR); hold_max = DbToGain(HOLD_MAX_DB);
  }
  float Process(float wet, float freeze) {
    wet = Run(lp, Run(hp, wet));
    fonepole(hold_energy, wet * wet, hec);
    if (freeze < 0.9995f) { hold_ref = hold_energy; fonepole(hold_gain, 1.0f, hgc); }
    else fonepole(hold_gain, fclamp(sqrtf(hold_ref / fmaxf(hold_energy, 1e-12f)), 1.0f / hold_max, hold_max), hgc);
    return wet * hold_gain;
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

// The footswitches. A tap flips the state when you let go, a hold flips it only while held. Pressing both together
// is a third switch (Infinite), so a tap only counts once you let go.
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
  TapHold sw; bool latched = false, tap = false, muted = false;
  bool Update(bool raw) {
    const bool was = sw.stable;
    sw.Update(raw); tap = false;
    if (was && !sw.stable) { if (!muted && sw.tapped) { latched = !latched; tap = true; } muted = false; }
    if (muted) return latched;
    return (sw.stable && sw.holding) ? !latched : latched;
  }
};

Conditioner in_cond, out_cond;
SoftGate gate;
OutputLimiter limiter;
FootLatch bypass_fs, freeze_fs;
WetFeed wet_feed;
Loop pds, sphere;
Returns returns;
LowModes modes[2];
Crossover cross[2];
WetBlend wet_blend;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
bool combo = false;
float hold_s = 0.0f, endless_s = 0.0f, listen_s = 1.0f, topo_s = 0.0f, freeze_coef = 0.001f, glide_coef = 0.001f, topo_step = 0.001f;
float mix_s = 0.5f, level_s = 1.0f, wet_makeup = 1.0f;
float trim_s[2] = {1.0f, 1.0f};

void UpdateFootswitches() {
  const bool a = terrarium.FootswitchPressed(FOOTSWITCH_1), b = terrarium.FootswitchPressed(FOOTSWITCH_2);
  if (a && b && !combo) {                               // both: Infinite on or off
    combo = true; infinite = !infinite; freeze_fs.latched = false;
    bypass_fs.muted = freeze_fs.muted = true;
  }
  if (!a && !b) combo = false;
  terrarium.SetEffectOn(!bypass_fs.Update(a));          // bypass_fs.latched = true means bypassed
  const bool f = freeze_fs.Update(b);
  if (freeze_fs.tap && infinite) { infinite = false; freeze_fs.latched = false; }   // a tap lets go of Infinite
  frozen = f && !infinite;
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
bool active_old[2] = {true, true};

void RenderBlock(float **in, float **out, unsigned offset, unsigned count, const Frame &f, float mix, float level) {
  float a[BLOCK] = {}, b[BLOCK] = {}, direct[BLOCK] = {}, low_a[BLOCK], low_b[BLOCK], dry[BLOCK], blend[BLOCK];
  const unsigned start_a = pds.pos, start_b = sphere.pos, start_d = direct_pos;
  const bool active[2] = {topo_s < 0.999f || f.topology < 0.5f, topo_s > 0.001f || f.topology > 0.5f};
  for (int j = 0; j < 2; ++j) {
    if (active[j] && !active_old[j]) { modes[j].Clear(); if (j == 0) pds.Restart(); else sphere.Restart(); }
    active_old[j] = active[j];
    modes[j].Update(f.mode[j], hold_s, endless_s); cross[j].Update(f.tank[j].cross);
  }
  pds.Update(f.tank[0], hold_s, endless_s); sphere.Update(f.tank[1], hold_s, endless_s);
  for (unsigned i = 0; i < count; ++i) {
    dry[i] = gate.Process(in_cond.Process(in[0][offset + i]));                 // 0
    fonepole(hold_s, frozen ? 1.0f : 0.0f, freeze_coef); fonepole(endless_s, infinite ? 1.0f : 0.0f, freeze_coef);
    fonepole(listen_s, frozen ? 0.0f : (infinite ? INFINITE_INPUT : 1.0f), freeze_coef);
    if (topo_s < f.topology) topo_s = fminf(f.topology, topo_s + topo_step); else if (topo_s > f.topology) topo_s = fmaxf(f.topology, topo_s - topo_step);
    blend[i] = topo_s;
    const float x = wet_feed.Process(dry[i]) * listen_s;                       // 1
    if (active[0]) pds.Process(x, hold_s, endless_s, f.motion); else pds.Record(x);           // 2
    if (active[1]) sphere.Process(x, hold_s, endless_s, f.motion); else sphere.Record(x);
    direct_mem[direct_pos] = x; direct_pos = (direct_pos + 1) & (DIRECT_LEN - 1);   // 3 the path straight to you, to take out
    low_a[i] = active[0] ? modes[0].Process(x) : 0.0f; low_b[i] = active[1] ? modes[1].Process(x) : 0.0f;   // 4
  }
  returns.Process(a, b, direct, count, pds, sphere, start_a, start_b, start_d, f, active[0], active[1]);   // 3
  for (unsigned i = 0; i < count; ++i) {
    fonepole(trim_s[0], f.trim[0], glide_coef); fonepole(trim_s[1], f.trim[1], glide_coef);
    const float wa = active[0] ? trim_s[0] * cross[0].Process(a[i] - direct[i], low_a[i] - direct[i]) : 0.0f;
    const float wb = active[1] ? trim_s[1] * cross[1].Process(b[i] - direct[i], low_b[i] - direct[i]) : 0.0f;
    const float wet = wet_blend.Process(Blend(wa, wb, blend[i]), hold_s);      // 5
    fonepole(mix_s, mix, glide_coef); fonepole(level_s, level, glide_coef);
    const float dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix_s);
    const float safe = limiter.Process(level_s * out_cond.Process(dry_g * dry[i] + mix_s * wet_makeup * wet));   // 6
    out[0][offset + i] = terrarium.Output(in[0][offset + i], safe);             // bypass = untouched input
    out[1][offset + i] = out[0][offset + i];                                    // mirrored
  }
}

void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  UpdateFootswitches();
  gate.Update();
  sw_sphere = terrarium.Switch(SW_SPHERE); sw_disperse = terrarium.Switch(SW_DISPERSE);
  sw_orbit = terrarium.Switch(SW_ORBIT); sw_breathe = terrarium.Switch(SW_BREATHE);
  const float mix = KnobScaled(K_MIX), level = LevelTarget(KnobScaled(K_LEVEL));
  const Frame &f = frames[front];
  for (unsigned offset = 0; offset < size; offset += BLOCK) {
    const unsigned count = (size - offset < BLOCK) ? (unsigned)(size - offset) : (unsigned)BLOCK;
    RenderBlock(in, out, offset, count, f, mix, level);
  }
  terrarium.SetLed(LED_2, frozen || infinite);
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
  terrarium.UseFootswitch1ForBypass(false);          // FootLatch runs it: tap, hold, or both for Infinite
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  glide_coef = CoefFromMs(45.0f, sample_rate);
  freeze_coef = CoefFromMs(FREEZE_MS, sample_rate);
  topo_step = 1000.0f / (sample_rate * TOPOLOGY_FADE_MS);
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  bypass_fs.latched = false; freeze_fs.latched = false;
  terrarium.Process();
  geometry.Init();
  geometry.Compile(frames[0]); frames[1] = frames[0];
  const Frame &f = frames[0];
  wet_feed.Init();
  pds.Init(pds_mem, PDS_LEN, -1.0f, f.tank[0]);       // Poincare returns flip polarity each half trip
  sphere.Init(sph_mem, SPH_LEN, 1.0f, f.tank[1]);
  returns.Init(f);
  for (int i = 0; i < PAIRS; ++i) returns.Park(returns.head[i], pds.pos, f.tap[i]);
  returns.Park(returns.shead, sphere.pos, f.sphere);
  returns.Park(returns.dhead, 0, Returns::Direct(f));
  memset(direct_mem, 0, sizeof(direct_mem));
  for (int j = 0; j < 2; ++j) { modes[j].Init(f.mode[j]); cross[j].Init(f.tank[j].cross); trim_s[j] = f.trim[j]; }
  topo_s = f.topology;
  wet_blend.Init();
  mix_s = KnobScaled(K_MIX); level_s = LevelTarget(KnobScaled(K_LEVEL));
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  static uint32_t last_frame = 0;
  const uint32_t now = millis();
  if (now - last_frame >= FRAME_MS) {                // work out the next geometry, then hand it to the audio
    last_frame = now;
    const unsigned back = 1 - front;
    geometry.Compile(frames[back]);
    front = back;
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
}
