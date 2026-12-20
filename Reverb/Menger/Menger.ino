// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// MENGER - a reverb inside a breathing stone sponge
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// The room is a Menger sponge: a stone cube with tunnels cut through it, and smaller tunnels through those, down
// to four levels. Your guitar goes in and rattles through the cavities. The walls can slowly breathe, and the
// stone itself can ring along.
//
// CONTROLS
//   KNOB_1 (A1) Mix         dry to wet. The dry stays full up to noon, then gives way
//   KNOB_2 (A2) Size        the sponge from 3 m to 13.5 m across. Bigger = longer, lower and darker
//   KNOB_3 (A3) Recursion   how deep the tunnels go, 1 to 4 levels. Deeper = denser, shorter, more hollow
//   KNOB_4 (A4) Absorption  CCW = hard ringing stone, CW = soaks up the sound fast
//   KNOB_5 (A5) Deformation how far and how fast the walls move. CCW = still
//   KNOB_6 (A6) Level       output volume: CCW silent, noon unity, CW +12 dB
//   SWITCH_1 (D10) Diffuse  off = clear first reflections, on = smeared into the tail
//   SWITCH_2 (D9)  Solid    off = you hear the air in the cavities, on = the stone body rings along
//   SWITCH_3 (D8)  Travel   off = the whole sponge breathes as one, on = waves of strain ripple through the levels
//   SWITCH_4 (D7)  Mutate   the tunnels between levels pinch shut and open, and a shortcut opens to the core
//   FOOTSWITCH_1   bypass: tap = on/off, hold = the opposite until you let go
//   FOOTSWITCH_2   Freeze: tap = on/off, hold = only while held. The room holds and stops listening
//   BOTH           Infinite: the room holds forever and keeps listening, so what you play stacks on top. Tap
//                  FOOTSWITCH_2 (or both again) to let go
//   LED_1          on = effect on
//   LED_2          on = frozen or infinite
//
// SIGNAL FLOW
//   dry: in > [0 Conditioning + gate] ------------------------------------------------------------> [5 Mix]
//   wet: [0] > [1 Wet feed] > [2 First reflections] > [3 Cavities + stone ports] > [4 Resonances] > [5 Mix]
//        [2] also feeds [3]; [3] also feeds [4]
//   [5 Mix] > [6 Output, Level, limiter] > bypass > out
//   The geometry (every delay, decay and resonance) is worked out 250 times a second in loop(), out of the audio.
//
// HOW IT WORKS
//   The numbers come from tracing sound through a 9 m sponge, one model for each recursion level: when the strong
//   first reflections land, how long the paths between walls are, how fast each band dies, and the modes of both
//   the air and the stone. Recursion and Size blend and scale those tables.
//   First reflections. Twelve taps, each with its own low, mid and high strength.
//   Cavities. A four-line room for the outer chamber and two smaller two-line rooms for the inner levels, each
//   mixed by a matrix that keeps energy. Tunnels join them: a junction that passes lows through and bounces highs
//   back, sized from the tunnel width. Two stone modes trade energy with the inner rooms.
//   Resonances. Twenty tuned two-pole resonators: eight air modes and twelve of the stone.
//   Deformation stretches everything together, so delays get longer while the modes drop.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The GEOMETRY DATA below it is the
//   traced sponge; leave it alone unless you've traced your own.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): about 152,000 instructions per 1 ms block in the audio, plus the geometry in loop()
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead).
//   Memory: about 54 KB of delay lines, in the Seed's fast internal RAM.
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
const float FEED_LOWCUT_HZ    = 60.0f;    // Hz, the lows kept out of the sponge. Safe 25..120
const float FEED_HICUT_HZ     = 16000.0f; // Hz, the highs kept out. Safe 6000..18000

// --- 2-4 The sponge (KNOB_2, KNOB_3, KNOB_4, SWITCH_1, SWITCH_2) ---------------------------------
const float SCALE_MIN         = 0.35f;    // KNOB_2 CCW, times the traced 9 m sponge (3.15 m). Safe 0.3..0.8
const float SCALE_MAX         = 1.5f;     // KNOB_2 CW (13.5 m). Safe 1..1.5
const float ABSORB_RANGE      = 4.0f;     // KNOB_4 CCW rings this many times longer than the trace, CW this many
                                          // times shorter; noon is as traced. Safe 1.5..5
const float SPLIT_LO_HZ       = 650.0f;   // Hz, where the lows end for reflections and decay. Safe 300..1000
const float SPLIT_HI_HZ       = 2600.0f;  // Hz, where the highs start. Safe 1500..5000
const float EARLY_CLEAR       = 1.0f;     // first reflections with SW1 off. Safe 0..1.5
const float EARLY_DIFFUSE     = 0.28f;    // with SW1 on. Safe 0..1
const float TAIL_CLEAR        = 0.60f;    // the cavities' tail with SW1 off. Safe 0..1.5
const float TAIL_DIFFUSE      = 1.20f;    // with SW1 on. Safe 0.5..1.5
const float AIR_LEVEL         = 0.65f;    // air resonances with SW2 off. Safe 0..1
const float AIR_SOLID         = 0.10f;    // with SW2 on. Safe 0..1
const float STONE_LEVEL       = 0.10f;    // stone resonances with SW2 off. Safe 0..1
const float STONE_SOLID       = 1.0f;     // with SW2 on. Safe 0..1.5
const float SOLID_EARLY       = 0.33f;    // SW2 on also turns the reflections down by this. Safe 0.2..1
const float SOLID_TAIL        = 0.48f;    // and the tail by this. Safe 0.2..1
const float BODY_EXCHANGE_AIR   = 0.016f; // how hard the stone modes trade with the rooms, SW2 off. Safe 0..0.05
const float BODY_EXCHANGE_SOLID = 0.065f; // with SW2 on. Safe 0.02..0.12
const float BODY_RETURN       = 0.25f;    // the stone ports straight into the wet. Safe 0..0.5
const float STONE_Q           = 55.0f;    // how long the stone modes ring (loss, a guess, not measured). Safe 20..150

// --- 3 Motion (KNOB_5, SWITCH_3, SWITCH_4) ---------------------------------------------------------
const float MOTION_STRAIN     = 0.08f;    // how far the walls stretch at KNOB_5 CW, a share of the size. Safe 0..0.08
const float MOTION_RATE_MIN   = 0.035f;   // Hz, breathing rate just above CCW. Safe 0.02..0.1
const float MOTION_RATE_MAX   = 0.65f;    // Hz, at CW. Inner levels move 3x and 9x faster. Safe 0.2..1
const float APERTURE_MIN      = 0.12f;    // SW4: how far a tunnel pinches, a share of its width. Safe 0.05..0.5
const float APERTURE_ANGLE    = 0.7853981634f;   // radians, how much a fully open tunnel passes. Safe 0..0.785
const float GLIDE_MS          = 75.0f;    // ms, delays and decays glide over this. Safe 40..200
const float MODE_GLIDE_MS     = 65.0f;    // ms, resonances and switch blends glide over this. Safe 30..200

// --- 3 Freeze and Infinite (footswitches) ---------------------------------------------------------
const float FREEZE_MS         = 150.0f;   // ms, Freeze and Infinite fade in and out. Safe 100..300
const float FREEZE_GAIN       = 0.99999f; // how much a frozen room keeps each time round. Under 1. Safe 0.9999..0.99999
// A frozen room loses its first reflections and the strings driving it; this lifts the hold back up near the live
// level, in dB, at recursion 1, 2, 3, 4. [SW2 off/on]. Safe 0..24
const float FREEZE_LIFT_DB[2][4] = {
  {20.5f, 15.5f, 18.0f, 18.0f},
  {15.0f, 10.5f, 6.5f, 17.5f}
};
const float MODE_FREEZE_RADIUS = 0.9999995f; // the same per sample for the resonances (about 5 minutes to die). Safe 0.999999..0.9999999
const float INFINITE_GAIN     = 0.9996f;  // the same for Infinite (it fades over minutes). Safe 0.999..0.9999
const float INFINITE_INPUT    = 0.5f;     // how much of your playing stacks into an infinite room. Safe 0.1..1
const float TANK_RAIL         = 4.0f;     // the most each room line can hold. Hot playing in the longest room peaks
                                          // near 1.1; a long held note on a resonance can climb higher. Safe 2..6

// --- 5 Mix (KNOB_1) ------------------------------------------------------------------------------
const float MIX_DRY_HOLD      = 0.50f;    // KNOB_1 position where the dry starts to fade. Safe 0.3..1
const float WET_MAKEUP_DB     = 0.0f;   // dB on the wet, so Mix CW sits near the dry. Safe -6..+8
const float WET_LOWCUT_HZ     = 60.0f;    // Hz, the wet's lowest lows. Safe 30..120
const float WET_HICUT_HZ      = 12000.0f; // Hz, the wet's highest highs. Safe 6000..16000
// Level matching: the wet's trim in dB at recursion 1, 2, 3, 4 (KNOB_3 CCW .. CW), so the knob and switches
// don't jump the volume. [SW2 off/on][SW1 off/on]
const float LEVEL_MATCH_DB[2][2][4] = {
  {{4.5f, 4.0f, 3.0f, 2.5f}, {0.0f, 0.5f, -1.5f, -2.0f}},
  {{1.0f, 1.5f, 3.0f, 9.5f}, {0.0f, 0.0f, 0.5f, 4.0f}}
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
// GEOMETRY DATA - the traced 9 m sponge, one row per recursion level. Leave alone.
// =============================================================================
const int LINES = 8, TAPS = 16, AIR_MODES = 12, MODES = 28;
const int ACTIVE_TAPS = 12, ACTIVE_MODES = 20;
const int TAP_PICK[ACTIVE_TAPS] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13};              // the taps that carry 86% of the energy
const int MODE_PICK[ACTIVE_MODES] = {4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 18, 19, 20, 21, 22, 24, 25, 26};   // 98% of it
const float FDN_INPUT = 0.22f, FDN_OUTPUT = 1.55f, EARLY_OUTPUT = 1.7f, AIR_OUTPUT = 0.50f, SOLID_OUTPUT = 1.45f;
const float CHILD_RETURN = 0.33f, CORE_RETURN = 0.35f;   // the inner rooms in the wet
const int FDN_CAP[LINES] = {128, 512, 1024, 2048, 256, 1024, 128, 256};    // ring sizes (powers of two)
const int FDN_MEM = 5425;
const int FDN_OFF[LINES] = {0, 135, 654, 1685, 3740, 4003, 5034, 5169};   // rings 7 samples apart (cache)
const size_t EARLY_MEM = 8192;
// Line lengths in samples: outer room 0..3, middle room 4..5, core room 6..7
const float BASE_DELAY[4][LINES] = {{67, 211, 467, 953, 139, 317, 47, 107}, {37, 113, 317, 857, 61, 283, 23, 97},
                                    {17, 47, 167, 677, 29, 227, 11, 73}, {5, 17, 83, 541, 11, 181, 23, 61}};
// Ring times (s) for lows, mids, highs, and their calibration
const float BASE_T60[4][3] = {{3.178f, 1.17f, 0.432f}, {2.132f, 0.899f, 0.381f}, {1.453f, 0.675f, 0.334f}, {0.954f, 0.496f, 0.302f}};
const float T60_CAL[4][3] = {{1.08f, 0.88f, 0.66f}, {1.06f, 0.94f, 0.69f}, {1.13f, 0.77f, 0.735f}, {0.98f, 0.95f, 0.77f}};
struct TapData { float delay_s, lo, mid, hi; };   // delay in samples, then strength per band
const TapData EARLY[4][TAPS] = {
  {
    {1231.0f,-0.0644413479f,-0.0619448631f,-0.0550220056f}, {1288.0f,-0.0675922312f,-0.0644449593f,-0.05602867f}, {1354.0f,-0.0824435248f,-0.0780835592f,-0.0667628819f}, {1406.0f,-0.0759658611f,-0.0707225834f,-0.0577280329f},
    {1455.0f,-0.0518851837f,-0.0486988991f,-0.0404560745f}, {1644.0f,-0.0587306159f,-0.0533631178f,-0.0407905292f}, {1748.0f,0.0468597421f,0.04319486f,0.0341630135f}, {1839.0f,-0.0685822048f,-0.0619016074f,-0.0465708376f},
    {1890.0f,-0.079821331f,-0.0715591331f,-0.052511883f}, {2245.0f,0.0450552021f,0.0388949502f,0.0257861264f}, {2609.0f,-0.0593934979f,-0.0497502951f,-0.0302929689f}, {2893.0f,-0.0584596771f,-0.0476899947f,-0.0270603883f},
    {2945.0f,-0.0526171355f,-0.0445527979f,-0.0285025806f}, {3002.0f,-0.0641432266f,-0.0516724479f,-0.0283388537f}, {3051.0f,0.0681506879f,0.0566330606f,0.0344008562f}, {3617.0f,-0.0558585304f,-0.0422462504f,-0.0196056525f}
  },
  {
    {1231.0f,0.0418434833f,0.0400966405f,0.0353424913f}, {1328.0f,0.04817963f,0.0459720406f,0.0401627326f}, {1380.0f,-0.119037267f,-0.111379332f,-0.0923841124f}, {1454.0f,-0.0887516257f,-0.0824703714f,-0.0668559744f},
    {1571.0f,-0.057439648f,-0.0523690777f,-0.0403652788f}, {1637.0f,0.0615666115f,0.0554069315f,0.0412000804f}, {1749.0f,-0.0737746823f,-0.066743451f,-0.0506277521f}, {1801.0f,-0.0577928136f,-0.0532526255f,-0.0423048082f},
    {1878.0f,0.0728384067f,0.0644316185f,0.045712085f}, {2074.0f,-0.0598804342f,-0.0515065348f,-0.0341501946f}, {2152.0f,0.0557574992f,0.0483697214f,0.0326285594f}, {2437.0f,-0.0541435687f,-0.0447965914f,-0.0268351494f},
    {2672.0f,0.0497131071f,0.0414900119f,0.025327143f}, {3051.0f,-0.0580860476f,-0.0480541829f,-0.0308334851f}, {3402.0f,-0.0478161925f,-0.0374418392f,-0.0193541816f}, {3806.0f,0.053378983f,0.0437204552f,0.0270889428f}
  },
  {
    {762.0f,-0.0383397329f,-0.037139216f,-0.0338223209f}, {833.0f,0.0383388519f,0.0371306824f,0.0337679578f}, {1232.0f,0.0597783069f,0.0566197666f,0.0487688334f}, {1329.0f,0.0803657808f,0.0762666886f,0.0655552998f},
    {1405.0f,0.118692407f,0.11099991f,0.092082198f}, {1455.0f,-0.0652179521f,-0.0612141695f,-0.0508600405f}, {1748.0f,-0.0646446743f,-0.0598001977f,-0.0478443932f}, {1801.0f,0.0791015026f,0.073083976f,0.0583495557f},
    {1890.0f,0.0723696176f,0.0636628772f,0.0447916435f}, {1993.0f,-0.0571030327f,-0.0502404165f,-0.0361286962f}, {2092.0f,-0.0434506586f,-0.0369232699f,-0.0234732935f}, {2149.0f,-0.0564306934f,-0.0484324908f,-0.0316292094f},
    {2231.0f,0.056436029f,0.048459847f,0.0317508318f}, {2298.0f,-0.0669792643f,-0.0579265022f,-0.0392131722f}, {2758.0f,-0.0539726555f,-0.0438722372f,-0.0266496481f}, {3314.0f,-0.0487788402f,-0.039764889f,-0.0232315066f}
  },
  {
    {780.0f,0.029104046f,0.0281916938f,0.0256676551f}, {835.0f,-0.0504088825f,-0.0488216606f,-0.0444080887f}, {917.0f,-0.0291026247f,-0.0281779301f,-0.0255800636f}, {1177.0f,0.0376702979f,0.0327621236f,0.0262270164f},
    {1232.0f,0.0486787732f,0.0446272414f,0.0357037735f}, {1287.0f,-0.0803793726f,-0.0755579954f,-0.0653197393f}, {1354.0f,0.0949759635f,0.0895178872f,0.0756700228f}, {1405.0f,-0.140585209f,-0.132968074f,-0.11340256f},
    {1470.0f,0.0800167506f,0.0740751114f,0.060164093f}, {1748.0f,0.0566669764f,0.0524354215f,0.0420280641f}, {1801.0f,0.0695961673f,0.0646417569f,0.0521007782f}, {2061.0f,-0.0606135754f,-0.0521951314f,-0.0348641358f},
    {2238.0f,-0.049820368f,-0.0399554468f,-0.0254567226f}, {2456.0f,-0.0612376021f,-0.0535028683f,-0.0366483128f}, {2944.0f,-0.0431792904f,-0.0337265751f,-0.0197801053f}, {3026.0f,0.0679641006f,0.0508323132f,0.0272360907f}
  }
};
struct ModeData { float hz, weight; };
const ModeData MODAL[4][MODES] = {   // modes 0..11 air, 12..27 stone. Level 4 has no modal data (weights 0)
  {
    {21.7773893f,-0.0318542207f}, {48.0515903f,0.0255357951f}, {56.8768757f,-0.0410861926f}, {66.0648315f,-0.0709191386f},
    {73.5142531f,0.0998575693f}, {104.947467f,-0.0881041384f}, {131.58717f,0.120966224f}, {132.193004f,0.135437021f},
    {135.189086f,0.0926694489f}, {139.958442f,-0.11494068f}, {150.245553f,-0.0248757034f}, {158.428089f,0.153753867f},
    {97.1389245f,-0.00215569549f}, {123.92583f,0.00822411093f}, {182.533337f,-0.0760528202f}, {189.249391f,0.00128889434f},
    {195.047164f,0.222505816f}, {200.057559f,-0.000964096009f}, {203.277197f,0.0101556375f}, {231.871032f,-0.255309192f},
    {238.171484f,0.000519578394f}, {253.493269f,0.00131494098f}, {294.068195f,0.0984115691f}, {298.437886f,-0.00372457171f},
    {324.94592f,-0.00106892617f}, {341.395312f,0.133830873f}, {374.955221f,-0.156838426f}, {418.629311f,0.0276348515f}
  },
  {
    {19.5317154f,0.018773736f}, {25.8788802f,-0.0460873103f}, {26.8146365f,0.0167174918f}, {48.9173358f,0.0451421026f},
    {57.7963234f,-0.082372951f}, {73.978563f,0.177593832f}, {88.3278281f,-0.0388093361f}, {99.9088419f,0.115368495f},
    {103.679995f,-0.184324608f}, {135.373809f,-0.0703783598f}, {140.593954f,-0.161524524f}, {155.18082f,0.0429072528f},
    {84.8898808f,-0.00100945846f}, {124.267966f,0.0619763288f}, {135.784898f,0.000227686071f}, {164.889171f,-0.0489521401f},
    {173.247823f,0.000241098203f}, {179.493272f,-0.000342845848f}, {179.538864f,0.291403568f}, {191.310918f,0.00532947136f},
    {212.239539f,-0.433785185f}, {274.071581f,0.0539235493f}, {274.388562f,-0.00564482502f}, {329.237582f,-0.000205680385f},
    {330.561691f,0.0958186206f}, {331.077467f,0.000239095121f}, {338.964249f,-0.000466009962f}, {344.576832f,-0.000434437732f}
  },
  {
    {24.0555828f,0.0513806555f}, {29.055392f,-0.0772679359f}, {39.8229098f,-0.0312524494f}, {40.5738801f,0.0307123094f},
    {50.3847812f,0.0409756606f}, {50.4603186f,0.0313914842f}, {89.0252928f,-0.0366028365f}, {90.2298717f,0.0292122673f},
    {90.6379404f,-0.0339603488f}, {137.354148f,-0.115490603f}, {141.777472f,-0.471735831f}, {152.238938f,-0.0500176192f},
    {66.3375093f,0.00368690417f}, {109.804293f,0.0731722946f}, {141.384624f,-0.0241340488f}, {152.750226f,0.219439994f},
    {154.579979f,0.00416763109f}, {169.344164f,0.00347999296f}, {177.420227f,-0.413889766f}, {183.010763f,0.0086224821f},
    {232.652927f,-0.0356547728f}, {234.328972f,0.00214467246f}, {236.151769f,0.0765521125f}, {254.78386f,0.00346031031f},
    {273.091037f,-0.0805207649f}, {273.673141f,0.0358326011f}, {274.744407f,0.00495390909f}, {291.465052f,-0.0102877437f}
  },
  {
    {24.0555828f,0.0f}, {29.055392f,0.0f}, {39.8229098f,0.0f}, {40.5738801f,0.0f},
    {50.3847812f,0.0f}, {50.4603186f,0.0f}, {89.0252928f,0.0f}, {90.2298717f,0.0f},
    {90.6379404f,0.0f}, {137.354148f,0.0f}, {141.777472f,0.0f}, {152.238938f,0.0f},
    {66.3375093f,0.0f}, {109.804293f,0.0f}, {141.384624f,0.0f}, {152.750226f,0.0f},
    {154.579979f,0.0f}, {169.344164f,0.0f}, {177.420227f,0.0f}, {183.010763f,0.0f},
    {232.652927f,0.0f}, {234.328972f,0.0f}, {236.151769f,0.0f}, {254.78386f,0.0f},
    {273.091037f,0.0f}, {273.673141f,0.0f}, {274.744407f,0.0f}, {291.465052f,0.0f}
  }
};

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_MIX = KNOB_1, K_SIZE = KNOB_2, K_RECURSION = KNOB_3, K_ABSORB = KNOB_4, K_DEFORM = KNOB_5, K_LEVEL = KNOB_6;
const int SW_DIFFUSE = SWITCH_1, SW_SOLID = SWITCH_2, SW_TRAVEL = SWITCH_3, SW_MUTATE = SWITCH_4;

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f, block_ms = 1.0f;
const float TWO_PI_F = 2.0f * PI_F;
const unsigned FRAME_MS = 4;                          // the geometry is worked out this often (ms)
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Smoothstep(float e0, float e1, float x) { x = fclamp((x - e0) / (e1 - e0), 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float Blend(float a, float b, float k) { return a + k * (b - a); }
float PoleHz(float hz) { return 1.0f - expf(-TWO_PI_F * hz / sample_rate); }
template <class F> void SetHz(F &f, float hz) { f.SetFreq(hz); }   // DaisySP wants a variable, not a constant
template <class F> float Run(F &f, float x) { return f.Process(x); }
float Rail(float v) {                                 // straight to 90% of TANK_RAIL, then rounds off toward 115%
  const float a = fabsf(v), k = 0.9f * TANK_RAIL;
  if (a <= k) return v;
  const float o = a - k;
  return copysignf(k + o / (1.0f + 4.0f * o / TANK_RAIL), v);
}
float Hermite(float a, float b, float c, float d, float t) {   // 4-point cubic read, for the moving paths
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

float early_mem[EARLY_MEM], fdn_mem[FDN_MEM];         // 54 KB, internal RAM

// ---- Geometry frame: everything the audio needs, worked out in loop() every FRAME_MS. Two copies: loop() fills one
//      while the audio reads the other.
struct LineControl { float delay_s, lo, mid, hi; };   // length (samples) and gain per pass for each band
struct ModeControl { float c, s, inject, weight; };   // a resonator's pole (cos, sin), input scale, output weight
struct JunctionControl { float c, s, a; };            // a tunnel: how much crosses, and its allpass corner
struct Frame {
  TapData tap[TAPS];
  LineControl line[LINES];
  ModeControl mode[MODES];
  JunctionControl passage[3], bridge[2];
  float strain[3], motion, child, core;
  float mix, level, early, late, air, solid, trim, lift;
};
Frame frames[2];
volatile unsigned front = 0;
volatile bool sw_diffuse = false, sw_solid = false, sw_travel = false, sw_mutate = false;
volatile bool frozen = false, infinite = false;

struct Geometry {
  float last_size = 1.0f, last_depth = 1.5f;
  float phase[3] = {0.0f, 0.0f, 0.0f};                // breathing phases; they keep running across switches
  float motion = 0.0f, travel = 0.0f, mutate = 0.0f;
  void Compile(Frame &f) {
    float size = Blend(SCALE_MIN, SCALE_MAX, KnobScaled(K_SIZE)), depth = 3.0f * KnobScaled(K_RECURSION);
    const float absorption = KnobScaled(K_ABSORB);
    const bool diffuse = sw_diffuse, body = sw_solid;
    if (frozen || infinite) { size = last_size; depth = last_depth; }   // a held room keeps its shape
    else { last_size = size; last_depth = depth; }
    const int l = (int)depth, h = l < 3 ? l + 1 : l;
    const float k = depth - (float)l;
    const float decay = powf(ABSORB_RANGE, 1.0f - 2.0f * absorption);
    fonepole(motion, KnobScaled(K_DEFORM), 0.045f);
    fonepole(travel, sw_travel ? 1.0f : 0.0f, 0.08f);
    fonepole(mutate, sw_mutate ? 1.0f : 0.0f, 0.08f);
    const float rate = Blend(MOTION_RATE_MIN, MOTION_RATE_MAX, motion * motion);
    float ratio = 1.0f;
    for (int tier = 0; tier < 3; ++tier) {            // strain = how far each level is stretched right now
      phase[tier] += TWO_PI_F * rate * ratio * (float)FRAME_MS * 0.001f;
      if (phase[tier] >= TWO_PI_F) phase[tier] -= TWO_PI_F;
      const float breathe = sinf(phase[0]);
      const float wave = sinf(phase[tier] - (float)tier * TWO_PI_F / 3.0f);
      f.strain[tier] = MOTION_STRAIN * motion * Blend(breathe, wave, travel);
      ratio *= 3.0f;
    }
    f.motion = motion;
    f.child = fclamp(depth, 0.0f, 1.0f); f.core = fclamp(depth - 1.0f, 0.0f, 1.0f);
    for (int i = 0; i < TAPS; ++i) {                  // first reflections: earlier taps belong to the outer level
      const int tier = i < 5 ? 0 : (i < 11 ? 1 : 2);
      const float strain = f.strain[tier] * (tier == 0 ? 1.0f : (tier == 1 ? f.child : f.core));
      f.tap[i].delay_s = size * (1.0f + strain) * Blend(EARLY[l][i].delay_s, EARLY[h][i].delay_s, k);
      f.tap[i].lo = Blend(EARLY[l][i].lo, EARLY[h][i].lo, k);
      f.tap[i].mid = Blend(EARLY[l][i].mid, EARLY[h][i].mid, k);
      f.tap[i].hi = Blend(EARLY[l][i].hi, EARLY[h][i].hi, k);
    }
    for (int i = 0; i < LINES; ++i) {                 // cavity lines: length, and the gain per pass for each band
      const int tier = i < 4 ? 0 : (i < 6 ? 1 : 2);
      const int dl = l + tier < 3 ? l + tier : 3, dh = h + tier < 3 ? h + tier : 3;
      const float d = fclamp(size * Blend(BASE_DELAY[l][i], BASE_DELAY[h][i], k), 2.0f, (float)(FDN_CAP[i] - 5));
      const float dt = -3.0f * d / sample_rate;
      const float t0 = size * decay * Blend(BASE_T60[dl][0] * T60_CAL[dl][0], BASE_T60[dh][0] * T60_CAL[dh][0], k);
      const float t1 = fminf(t0, size * decay * Blend(BASE_T60[dl][1] * T60_CAL[dl][1], BASE_T60[dh][1] * T60_CAL[dh][1], k));
      const float t2 = fminf(t1, size * decay * Blend(BASE_T60[dl][2] * T60_CAL[dl][2], BASE_T60[dh][2] * T60_CAL[dh][2], k));
      f.line[i] = {d, powf(10.0f, dt / t0), powf(10.0f, dt / t1), powf(10.0f, dt / t2)};
    }
    for (int i = 0; i < 2; ++i) {                     // tunnels into the next level (1 m, then 1/3 m at 9 m)
      const float active = i == 0 ? f.child : f.core;
      const float gate = 0.5f + 0.5f * sinf(phase[i + 1]);
      const float open = Blend(1.0f, Blend(0.4f, Blend(APERTURE_MIN, 1.0f, gate), motion), mutate);
      const float width = (i == 0 ? 1.0f : 1.0f / 3.0f) * size * open * (1.0f + f.strain[i + 1]);
      const float angle = APERTURE_ANGLE * open * active;
      const float cutoff = fclamp(343.0f / (2.0f * width), 60.0f, 3500.0f);   // a narrow tunnel passes only lows
      const float t = tanf(PI_F * cutoff / sample_rate);
      f.passage[i] = {cosf(angle), sinf(angle), (1.0f - t) / (1.0f + t)};
      const float modal_availability = 1.0f - fclamp(depth - 2.0f, 0.0f, 1.0f);
      const float b = active * modal_availability * (body ? BODY_EXCHANGE_SOLID : BODY_EXCHANGE_AIR);
      f.bridge[i] = {cosf(b), sinf(b), 0.0f};
    }
    // SW4 also opens a shortcut from the outer room to the core as the tunnels pinch
    const float shortcut = mutate * f.core * (0.65f + 0.35f * motion * sinf(phase[2]));
    const float shortcut_width = (1.0f / 3.0f) * size * (1.0f + f.strain[2]);
    const float shortcut_t = tanf(PI_F * fclamp(343.0f / (2.0f * shortcut_width), 60.0f, 3500.0f) / sample_rate);
    const float shortcut_angle = APERTURE_ANGLE * shortcut;
    f.passage[2] = {cosf(shortcut_angle), sinf(shortcut_angle), (1.0f - shortcut_t) / (1.0f + shortcut_t)};
    for (int i = 0; i < MODES; ++i) {                 // resonances drop as the sponge grows or stretches
      const bool air = i < AIR_MODES;
      const int tier = i % 3;
      const float strain = f.strain[tier] * (tier == 0 ? 1.0f : (tier == 1 ? f.child : f.core));
      const float freq = fclamp(Blend(MODAL[l][i].hz, MODAL[h][i].hz, k) / (size * (1.0f + strain)), 15.0f, 10000.0f);
      const float t0 = size * decay * Blend(BASE_T60[l][0] * T60_CAL[l][0], BASE_T60[h][0] * T60_CAL[h][0], k);
      const float radius = expf(air ? -6.90775528f / (sample_rate * t0) : -PI_F * freq / (sample_rate * STONE_Q));
      const float angle = TWO_PI_F * freq / sample_rate;
      f.mode[i] = {radius * cosf(angle), radius * sinf(angle), sqrtf(fmaxf(0.0f, 1.0f - radius * radius)),
                   Blend(MODAL[l][i].weight, MODAL[h][i].weight, k)};
    }
    f.early = diffuse ? EARLY_DIFFUSE : EARLY_CLEAR; f.late = diffuse ? TAIL_DIFFUSE : TAIL_CLEAR;
    f.air = body ? AIR_SOLID : AIR_LEVEL; f.solid = body ? STONE_SOLID : STONE_LEVEL;
    if (body) { f.early *= SOLID_EARLY; f.late *= SOLID_TAIL; }
    const float *m = LEVEL_MATCH_DB[body ? 1 : 0][diffuse ? 1 : 0];
    f.trim = DbToGain(Blend(m[l], m[h], k));
    const float *u = FREEZE_LIFT_DB[body ? 1 : 0];
    f.lift = DbToGain(Blend(u[l], u[h], k));
  }
};
Geometry geometry;

// ---- 1 Wet feed: the lows and highs kept out of the sponge (the dry stays whole)
struct WetFeed {
  ATone hp; Tone lp;
  void Init() { hp.Init(sample_rate); SetHz(hp, FEED_LOWCUT_HZ); lp.Init(sample_rate); SetHz(lp, FEED_HICUT_HZ); }
  float Process(float x) { return Run(lp, Run(hp, x)); }
};

// ---- 2 First reflections: twelve taps, each split into lows, mids and highs by two one-pole filters
struct EarlyReflections {
  TapData cur[TAPS];
  float lp1[TAPS] = {}, lp2[TAPS] = {};
  unsigned pos = 0;
  float c = 0.0f, bc = 0.0f, lo = 0.0f, hi = 0.0f;
  void Init(const Frame &f) {
    memset(early_mem, 0, sizeof(early_mem));
    c = CoefFromMs(GLIDE_MS, sample_rate); bc = 1.0f - expf(-block_ms / GLIDE_MS);
    lo = PoleHz(SPLIT_LO_HZ); hi = PoleHz(SPLIT_HI_HZ);
    for (int i = 0; i < TAPS; ++i) cur[i] = f.tap[i];
  }
  void Update(const Frame &f) {                       // once per block
    for (int i = 0; i < TAPS; ++i) { fonepole(cur[i].lo, f.tap[i].lo, bc); fonepole(cur[i].mid, f.tap[i].mid, bc); fonepole(cur[i].hi, f.tap[i].hi, bc); }
  }
  float Process(float x, const Frame &f) {
    early_mem[pos] = x;
    float sum = 0.0f;
    for (int j = 0; j < ACTIVE_TAPS; ++j) {
      const int i = TAP_PICK[j];
      TapData &t = cur[i];
      fonepole(t.delay_s, f.tap[i].delay_s, c);
      const unsigned d = (unsigned)t.delay_s; const float fr = t.delay_s - d;
      const float y = Hermite(early_mem[(pos - d + 1) & (EARLY_MEM - 1)], early_mem[(pos - d) & (EARLY_MEM - 1)],
                              early_mem[(pos - d - 1) & (EARLY_MEM - 1)], early_mem[(pos - d - 2) & (EARLY_MEM - 1)], fr);
      fonepole(lp1[i], y, lo); fonepole(lp2[i], y, hi);
      sum += t.hi * y + (t.mid - t.hi) * lp2[i] + (t.lo - t.mid) * lp1[i];
    }
    pos = (pos + 1) & (EARLY_MEM - 1);
    return sum;
  }
};

// ---- 3 A tunnel between two rooms: rotate the pair, put an allpass on one side, rotate back. Passes energy across
//      without ever adding any (lossless for any fixed setting); the allpass passes lows across, reflects highs.
struct Junction {
  float sn = 0.0f, cs = 1.0f, a = 0.0f, q = 1.0f, state = 0.0f;
  void Update(const JunctionControl &g, float c) {
    fonepole(sn, g.s, c); fonepole(a, g.a, c);
    cs = sqrtf(1.0f - sn * sn); q = sqrtf(1.0f - a * a);
  }
  void Process(float &x, float &y) {
    const float u = cs * x + sn * y, v = -sn * x + cs * y;
    const float z = a * v - q * state; state = q * v + a * state;
    x = cs * u - sn * z; y = sn * u + cs * z;
  }
};

// ---- 3 A stone mode coupled to a room line: a rotation trades energy between the wave and a resonator
struct StonePort {
  float x = 0.0f, y = 0.0f, bs = 0.0f, br = 1.0f, pc = 0.0f, ps = 0.0f;
  void Update(const JunctionControl &g, const ModeControl &m, float c, float freeze) {
    fonepole(bs, g.s * (1.0f - freeze), c); fonepole(pc, m.c, c); fonepole(ps, m.s, c);
    br = sqrtf(1.0f - bs * bs);
  }
  float Process(float &wave) {
    const float z = br * x + bs * wave; wave = br * wave - bs * x;
    x = pc * z - ps * y; y = ps * z + pc * y;
    return x;
  }
};

// ---- 3 The cavities. Lines 0..3 = outer room, 4..5 = middle room, 6..7 = core. Each room is mixed by a Hadamard
//      matrix (keeps energy); tunnels join outer-middle, middle-core and (SW4) outer-core. A still line is read
//      with an allpass (lossless, holds a freeze cleanly); a moving one with a cubic read; they crossfade.
struct Cavities {
  LineControl cur[LINES];
  float lp1[LINES] = {}, lp2[LINES] = {}, ap[LINES] = {};
  int w[LINES] = {};
  float c = 0.0f, bc = 0.0f, lo = 0.0f, hi = 0.0f, child = 0.0f, core = 0.0f;
  float strain[3] = {}, moving = 0.0f;
  Junction junction[3];
  StonePort stone[2];
  float inner = 0.0f, radiation = 0.0f;               // the inner rooms and the stone ports, for the wet and [4]
  void Init(const Frame &f) {
    memset(fdn_mem, 0, sizeof(fdn_mem));
    c = CoefFromMs(GLIDE_MS, sample_rate); bc = 1.0f - expf(-block_ms / GLIDE_MS);
    lo = PoleHz(SPLIT_LO_HZ); hi = PoleHz(SPLIT_HI_HZ);
    for (int i = 0; i < LINES; ++i) cur[i] = f.line[i];
    child = f.child; core = f.core;
  }
  void Update(const Frame &f, float freeze) {         // once per block
    for (int i = 0; i < LINES; ++i) { fonepole(cur[i].lo, f.line[i].lo, bc); fonepole(cur[i].mid, f.line[i].mid, bc); fonepole(cur[i].hi, f.line[i].hi, bc); }
    for (int i = 0; i < 2; ++i) stone[i].Update(f.bridge[i], f.mode[i == 0 ? 18 : 20], bc, freeze);
  }
  float Read(int i, int n) const { return fdn_mem[FDN_OFF[i] + ((w[i] - n) & (FDN_CAP[i] - 1))]; }
  float Process(float x, const Frame &f, float freeze, float endless, float listen) {
    float y[LINES], sum = 0.0f, sub = 0.0f, micro = 0.0f;
    fonepole(child, f.child, c); fonepole(core, f.core, c);
    // Frozen or infinite, the lines park (stop moving) so the hold is steady
    fonepole(moving, fclamp(f.motion * 30.0f, 0.0f, 1.0f) * (1.0f - freeze) * (1.0f - endless), c);
    for (int i = 0; i < 3; ++i) fonepole(strain[i], f.strain[i], c);
    const float pickup_motion = 0.12f * freeze * fclamp(f.motion * 8.0f, 0.0f, 1.0f);   // a frozen room still shimmers a little
    for (int i = 0; i < LINES; ++i) {
      LineControl &t = cur[i];
      fonepole(t.delay_s, f.line[i].delay_s, c);
      const int tier = i < 4 ? 0 : (i < 6 ? 1 : 2);
      const float distance = fmaxf(2.0f, t.delay_s * (1.0f + strain[tier]));
      float parked = 0.0f, p = 0.0f;
      if (moving < 0.999f) {                          // still: allpass fractional read
        int n = (int)t.delay_s; float fr = t.delay_s - (float)n;
        if (fr < 0.1f) { fr += 1.0f; --n; }
        const float coeff = (1.0f - fr) / (1.0f + fr);
        parked = coeff * Read(i, n) + Read(i, n + 1) - coeff * ap[i]; ap[i] = parked;
      }
      if (moving > 0.001f || freeze > 0.001f) {       // moving: cubic read at the stretched length
        const int d = (int)distance; const float fr2 = distance - (float)d;
        p = Hermite(Read(i, d - 1), Read(i, d), Read(i, d + 1), Read(i, d + 2), fr2);
      }
      const float raw = moving >= 0.999f ? p : (moving <= 0.001f ? parked : Blend(parked, p, moving));
      if (moving >= 0.999f) ap[i] = raw;
      fonepole(lp1[i], raw, lo); fonepole(lp2[i], raw, hi);
      const float damp = t.hi * raw + (t.mid - t.hi) * lp2[i] + (t.lo - t.mid) * lp1[i];
      y[i] = Blend(Blend(damp, INFINITE_GAIN * raw, endless), FREEZE_GAIN * raw, freeze);
      const float pickup = Blend(raw, p, pickup_motion);
      if (i < 4) sum += ((i >> 1) & 1) ? -pickup : pickup;
      else if (i < 6) sub += (i & 1) ? -pickup : pickup;
      else micro += (i & 1) ? -pickup : pickup;
    }
    // Mix each room (Hadamard butterflies), then the tunnels trade between rooms
    #define BF(a, b) { const float u = y[a], v = y[b]; y[a] = u + v; y[b] = u - v; }
    BF(0, 1) BF(2, 3) BF(0, 2) BF(1, 3)
    BF(4, 5) BF(6, 7)
    #undef BF
    for (int i = 0; i < LINES; ++i) y[i] *= i < 4 ? 0.5f : 0.70710678118f;
    for (int i = 0; i < 3; ++i) junction[i].Update(f.passage[i], c * (1.0f - freeze));   // every sample: no zipper. Frozen tunnels stay put
    junction[0].Process(y[0], y[4]);
    junction[1].Process(y[5], y[6]);
    junction[2].Process(y[2], y[7]);
    radiation = stone[0].Process(y[5]) + stone[1].Process(y[7]);
    const float feed = x * FDN_INPUT * listen;
    for (int i = 0; i < LINES; ++i) {
      const float v = y[i] + (i < 4 ? ((i & 1) ? -feed : feed) : 0.0f);
      fdn_mem[FDN_OFF[i] + w[i]] = Rail(v);           // each line is kept under TANK_RAIL
      w[i] = (w[i] + 1) & (FDN_CAP[i] - 1);
    }
    inner = 0.70710678118f * (child * sub + core * micro);
    return sum * 0.5f + 0.70710678118f * (CHILD_RETURN * child * sub + CORE_RETURN * core * micro);
  }
};

// ---- 4 Resonances: twenty two-pole resonators (rotations that shrink a little each sample, so always stable).
//      Frozen, they stop listening and their ring is stretched to FREEZE_GAIN, so they hold with the cavities.
struct Resonances {
  ModeControl cur[MODES];
  float zc[MODES] = {}, zs[MODES] = {}, pc[MODES] = {}, ps[MODES] = {};
  float c = 0.0f, listen = 1.0f;
  void Init(const Frame &f) { c = 1.0f - expf(-block_ms / MODE_GLIDE_MS); for (int i = 0; i < MODES; ++i) cur[i] = f.mode[i]; }
  void Update(const Frame &f, float hold) {           // once per block
    listen = 1.0f - hold;
    for (int i = 0; i < MODES; ++i) {
      ModeControl &t = cur[i]; const ModeControl &g = f.mode[i];
      fonepole(t.c, g.c, c); fonepole(t.s, g.s, c); fonepole(t.inject, g.inject, c); fonepole(t.weight, g.weight, c);
      const float r = sqrtf(t.c * t.c + t.s * t.s) + 1e-12f;
      const float stretch = Blend(1.0f, MODE_FREEZE_RADIUS / r, hold);   // frozen: they barely lose anything
      pc[i] = t.c * stretch; ps[i] = t.s * stretch;
    }
  }
  void Process(float x, float &air, float &solid) {
    air = solid = 0.0f;
    for (int j = 0; j < ACTIVE_MODES; ++j) {
      const int i = MODE_PICK[j];
      const ModeControl &t = cur[i];
      const float v = pc[i] * zc[i] - ps[i] * zs[i] + t.inject * listen * x;
      zs[i] = ps[i] * zc[i] + pc[i] * zs[i]; zc[i] = v;
      if (i < AIR_MODES) air += t.weight * v; else solid += t.weight * v;
    }
  }
};

// ---- 5 The wet blend: reflections, tail, air and stone, with the switch blends gliding
struct WetBlend {
  ATone hp; Tone lp;
  float c = 0.0f, early_g = 1.0f, late_g = 0.6f, air_g = 0.5f, solid_g = 0.1f, trim = 1.0f, lift = 1.0f;
  void Init(const Frame &f) {
    hp.Init(sample_rate); SetHz(hp, WET_LOWCUT_HZ); lp.Init(sample_rate); SetHz(lp, WET_HICUT_HZ);
    c = CoefFromMs(MODE_GLIDE_MS, sample_rate);
    early_g = f.early; late_g = f.late; air_g = f.air; solid_g = f.solid; trim = f.trim; lift = f.lift;
  }
  float Process(float er, float late, float air, float solid, const Frame &f, float hold) {
    fonepole(early_g, f.early, c); fonepole(late_g, f.late, c); fonepole(air_g, f.air, c); fonepole(solid_g, f.solid, c);
    fonepole(trim, f.trim, c); fonepole(lift, f.lift, c);
    const float wet = EARLY_OUTPUT * er * early_g + FDN_OUTPUT * late * late_g + AIR_OUTPUT * air * air_g + SOLID_OUTPUT * solid * solid_g;
    return (1.0f + hold * (lift - 1.0f)) * trim * Run(lp, Run(hp, wet));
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
EarlyReflections early;
Cavities cavities;
Resonances resonances;
WetBlend wet_blend;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k) { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
bool combo = false;
float hold_s = 0.0f, endless_s = 0.0f, listen_s = 1.0f, freeze_coef = 0.001f, glide_coef = 0.001f;
float mix_s = 0.5f, level_s = 1.0f, wet_makeup = 1.0f;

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
void AudioCallback(float **in, float **out, size_t size) {
  const uint32_t cpu_t0 = CpuNow();
  terrarium.Process();
  UpdateFootswitches();
  gate.Update();
  sw_diffuse = terrarium.Switch(SW_DIFFUSE); sw_solid = terrarium.Switch(SW_SOLID);
  sw_travel = terrarium.Switch(SW_TRAVEL); sw_mutate = terrarium.Switch(SW_MUTATE);
  const float mix = KnobScaled(K_MIX), level = LevelTarget(KnobScaled(K_LEVEL));
  const float hold_t = frozen ? 1.0f : 0.0f, endless_t = infinite ? 1.0f : 0.0f;
  const float listen_t = frozen ? 0.0f : (infinite ? INFINITE_INPUT : 1.0f);
  const Frame &f = frames[front];
  early.Update(f); cavities.Update(f, hold_s); resonances.Update(f, hold_s);

  for (size_t i = 0; i < size; ++i) {
    const float x = gate.Process(in_cond.Process(in[0][i]));                    // 0
    fonepole(hold_s, hold_t, freeze_coef); fonepole(endless_s, endless_t, freeze_coef);
    fonepole(listen_s, listen_t, freeze_coef);
    const float feed = wet_feed.Process(x);                                     // 1
    const float er = early.Process(feed * listen_s, f) * (1.0f - hold_s);       // 2
    const float late = cavities.Process(feed + 0.35f * er, f, hold_s, endless_s, listen_s);   // 3
    float air, solid;
    resonances.Process(feed * listen_s + 0.12f * late + 0.18f * cavities.inner, air, solid);   // 4
    solid += BODY_RETURN * cavities.radiation;
    const float wet = wet_blend.Process(er, late, air, solid, f, hold_s);
    fonepole(mix_s, mix, glide_coef); fonepole(level_s, level, glide_coef);
    const float dry_g = 1.0f - Smoothstep(MIX_DRY_HOLD, 1.0f, mix_s);           // 5
    const float safe = limiter.Process(level_s * out_cond.Process(dry_g * x + mix_s * wet_makeup * wet));   // 6
    out[0][i] = terrarium.Output(in[0][i], safe);                               // bypass = untouched input
    out[1][i] = out[0][i];                                                      // mirrored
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
  wet_makeup = DbToGain(WET_MAKEUP_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); limiter.Init();
  bypass_fs.latched = false; freeze_fs.latched = false;
  terrarium.Process();
  geometry.Compile(frames[0]); frames[1] = frames[0];
  wet_feed.Init(); early.Init(frames[0]); cavities.Init(frames[0]); resonances.Init(frames[0]); wet_blend.Init(frames[0]);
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
