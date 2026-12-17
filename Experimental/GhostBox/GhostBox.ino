// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// GHOST BOX - something is talking in your guitar's static
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono in, mono out copied to both channels.
// Single file: the Terrarium hardware support is pasted in below, no extra headers to keep next to it.
//
// It holds the sound of what you just played and a mouth babbles with it, in syllables that follow English
// spelling-sound habits. There is no word list in here. Any words you hear are yours.
//
// CONTROLS
//   KNOB_1 (A1) Contact   CCW = only the held static, CW = only the voice
//   KNOB_2 (A2) Level     output volume: CCW silent, noon unity, CW +12 dB of boost
//   KNOB_3 (A3) Linger    how long it holds on to what you played, 0.3-10 s
//   KNOB_4 (A4) Voice     CCW = sung on your notes, CW = whispered
//   KNOB_5 (A5) Throat    CCW = big and deep, noon = a person, CW = small
//   KNOB_6 (A6) Mix       CCW dry, noon = dry with the voice under it, CW = only the ghost
//   SWITCH_1 (D10) Radio      puts the ghost on an old AM radio that scans the dial, one station a syllable: hiss,
//                             crackle, fading, whistles, and tuning that drifts as the pedal warms up.
//                             Flip it off and on to retune to a new set of stations.
//   SWITCH_2 (D9)  Duet       a second, deeper voice answers when the first one finishes
//   SWITCH_3 (D8)  Backwards  words are spoken in reverse
//   SWITCH_4 (D7)  Two-way    the ghost comes through a small gritty radio, with a squelch after each phrase
//   FOOTSWITCH_1   bypass (LED_1)
//   FOOTSWITCH_2   tap = Freeze: it keeps talking with the sound it has now (tap again to let go)
//                  hold = Possess: full voice, your dry guitar ducks, until you let go
//   LED_2          flickers with the voice, solid while frozen
//
// SIGNAL FLOW
//   in > [0 Conditioning + gate + heat boost] > dry > [8 Mix] > [9 Output conditioning, Level, limiter] > bypass > out
//                              > [1 FFT] > [2 Hold: string partials / noise, kept for Linger]
//                              > [3 Ear: what does the held sound resemble?]
//                              > [4 Mouth: picks words, moves three formants and a hiss]
//                              > [5 Throat: shapes the held sound] > [6 inverse FFT] > [7 Radio, Two-way]
//                              > back into [8 Mix: level match, duck]
//
// HOW IT WORKS
//   Hold. Every 5.3 ms the spectrum is split into string partials (bins well above their neighbours) and the rest:
//   pick, scrape, buzz. Both are kept as power per bin, fade over Linger, and are replayed with fresh random phase.
//   Ear. Where the held sound is loudest below 1 kHz and from 0.8 to 3.2 kHz stands in for a vowel's two formants;
//   its brightness and how pitched it is stand in for a consonant.
//   Mouth. Words are 1-3 syllables, each an onset, a vowel and a coda from the lists below. Every choice is whatever
//   resembles the held sound most, plus chance. A pick starts a new phrase and makes a hard consonant likely.
//   Radio. No broadcasts in here, it only behaves like a receiver. One level control (a radio's AGC) rides the voice
//   and the hiss together, so when a station fades or the ghost stops talking, the hiss rushes up to fill the gap.
//   Heat boost. The pre boost is run by the chip's own temperature. Cold, it's a clean lift. As the pedal warms up it
//   gets louder, starts to lean on one side of the wave like a warm tube, and the top end softens. Both the dry guitar
//   and the ghost hear it.
//   Chance. Every dice roll is stirred with the chip's hardware random generator, which runs on electrical noise, so
//   no two power-ups babble alike. The radio's drift is the chip's own temperature sensor, magnified.
//   Level match. The ghost's loudness is measured from your dry signal, so it sits at the same depth under soft and
//   hard playing, steps back while you play and comes forward in the gaps.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says its unit and a safe range. The sounds it knows are in THE MOUTH.
//
// IDEAS TO EXPLORE (not built in, untested)
//   Let it hear the room. Your guitar is an antenna: between notes the pickups still hear hum, dimmer buzz, phones,
//     laptops and motors. The gate and WAKE_DB throw that away. Turn it up when you stop playing, filter out the
//     mains hum, and feed it to the ghost instead.
//   Give it a real radio. An Si4732 / Si4735 AM/FM/shortwave module runs on 3.3 V and I2C (D11, D12 are free on the
//     Terrarium). Send its audio through a capacitor to the Seed's unused second audio input (in[1]) and let Radio
//     hop between real stations. The antenna has to come outside a metal enclosure.
//
// BUILD NOTE
//   The Tools -> Optimize menu doesn't matter: the #pragma below compiles this sketch at full speed.
//   CPU (counted on an emulated Cortex-M7 build, not timed on a pedal): up to ~70,000 instructions per 1 ms block on average,
//     126,000 in the busiest block (Dying Light: 100,000 and 132,000).
//   Real load: set CPU_PRINT = true and watch the USB serial monitor.
//   Latency: dry 1 ms (the output limiter looks ahead). The voice follows your playing about 30 ms behind.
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

// --- 0 Heat boost (pre boost, run by the chip's temperature) ----------------------------------
const float BOOST_COLD_DB     = 3.0f;     // dB, pre boost with a cold chip. Safe 0..12
const float BOOST_HOT_DB      = 9.0f;     // dB, and with a hot one. Safe 0..15 (both at 0 = no pre boost)
const float HEAT_COLD_C       = 30.0f;    // C, the chip counts as cold here (it runs hotter than the room). Safe 10..45
const float HEAT_HOT_C        = 60.0f;    // C, and as hot here. Closer together = quicker to change. Safe 45..90
const float HEAT_COLOUR       = 1.0f;     // how much the heat colours the tone. 0 = clean boost at any heat. Safe 0..1
const float HEAT_LEAN         = 0.30f;    // how lopsided it gets hot: even harmonics, warmth. Safe 0..0.6
const float HEAT_TOP_HZ       = 7000.0f;  // Hz, where the top end softens when hot. Safe 3000..16000

// --- 2 Hold (KNOB_3) --------------------------------------------------------------------------
const float LINGER_MIN_S      = 0.3f;     // s, held sound down 60 dB, Linger CCW. Safe 0.1..1
const float LINGER_MAX_S      = 10.0f;    // s, at CW. Safe 3..30
const float LINGER_HIGHS      = 2.0f;     // how much faster the highs fade than the lows (0 = together). Safe 0..4
const float PARTIAL_RATIO     = 4.0f;     // a bin this many times its neighbours' floor is a string partial. Safe 2..10
const float WAKE_DB           = -62.0f;   // dBFS, quieter than this and it has nothing to say. Safe -75..-45

// --- 4 Mouth ----------------------------------------------------------------------------------
const float TALK_RATE         = 6.0f;     // syllables a second (also how often Radio changes station). Safe 2..8
const float CHANCE            = 1.5f;     // 0 = always the closest sound (repetitive), high = pure babble. Safe 0.5..5
const float LIP_GLIDE_MS      = 22.0f;    // ms, how fast the mouth moves between sounds. Safe 10..50
const float VOICE_GLIDE_MS    = 7.0f;     // ms, how fast the voice starts and stops. Safe 4..20
const float WORD_GAP_MS       = 50.0f;    // ms between words (up to 60 more by chance). Safe 20..200
const float PHRASE_GAP_MS     = 250.0f;   // ms between phrases (up to 750 more by chance). Safe 100..1000
const int   PHRASE_WORDS      = 4;        // longest phrase, in words. Safe 1..8
const float PICK_JUMP_DB      = 6.0f;     // dB, a jump this big is a pick. Safe 3..12
const float PICK_MEMORY_MS    = 80.0f;    // ms after a pick when a hard consonant is likely. Safe 30..200

// --- 5 Throat (KNOB_5) ------------------------------------------------------------------------
const float THROAT_MIN        = 0.7f;     // formant scale at Throat CCW (big head). Safe 0.5..0.9
const float THROAT_MAX        = 1.4f;     // at CW (small head). Safe 1.1..1.8
const float FORMANT2_LEVEL    = 0.36f;    // power of the 2nd formant against the 1st (clearer vowels). Safe 0.1..0.8
const float FORMANT3_LEVEL    = 0.12f;    // and the 3rd (presence). Safe 0.03..0.5
const float HISS_DB           = -7.0f;    // dB, trim on s, sh, f, t sounds (higher = clearer, harsher). Safe -18..0

// --- SW1 Radio ----------------------------------------------------------------------------------
const float RADIO_HISS_DB     = -5.0f;    // dB, the loudest the hiss gets under the voice (between stations). Safe -30..0
const float RADIO_FLOOR_DB    = -12.0f;   // dB, how noisy reception is on a good station. Safe -30..-3
const float RADIO_HOP         = 0.7f;     // how far the signal drops while it hunts for the next station. Safe 0..1
const float RADIO_OWN_COLOUR  = 0.5f;     // 0 = plain hiss, 1 = hiss coloured by your strings' own noise. Safe 0..1
const float RADIO_LOW_HZ      = 200.0f;   // Hz, the radio's range, low end. Safe 80..500
const float RADIO_HIGH_HZ     = 4500.0f;  // Hz, and high end. Safe 2500..7000
const float FADE_DEPTH        = 0.85f;    // how deep stations fade. 0 = never. Safe 0..1
const float FADE_S            = 1.5f;     // s, roughly how long between fades. Safe 0.3..6
const float PUMP_MS           = 300.0f;   // ms, how fast the hiss swells back after the voice. Safe 80..1000
const float CRACKLE_PER_S     = 7.0f;     // pops a second on a good station (4x that on a bad one). Safe 0..40
const float CRACKLE_DB        = -2.0f;    // dB, a typical pop. Safe -24..+6
const float WHISTLE_CHANCE    = 0.35f;    // share of stations with a whistle on them. Safe 0..1
const float WHISTLE_DB        = -24.0f;   // dB, its level. Safe -50..-12
const float DRIFT_HZ_PER_C    = 120.0f;   // Hz the dial slides for each degree C the chip warms. 0 = never drifts. Safe 0..500

// --- SW2 Duet -----------------------------------------------------------------------------------
const float DUET_THROAT       = 0.80f;    // the second voice's head size against the first's. Safe 0.6..1.4
const bool  DUET_OCTAVE_DOWN  = true;     // true: it sings an octave below your notes
const float DUET_REPLY_MS     = 180.0f;   // ms before one voice answers the other. Safe 50..600

// --- SW3 Backwards ------------------------------------------------------------------------------
const float BACKWARDS_SWELL   = 0.85f;    // each reversed sound swells up into its end (0 = flat). Safe 0..1

// --- SW4 Two-way radio --------------------------------------------------------------------------
const float TWOWAY_LOW_HZ     = 450.0f;   // Hz, nothing below this. Safe 200..800
const float TWOWAY_HIGH_HZ    = 2800.0f;  // Hz, nothing above this. Safe 2000..4500
const float TWOWAY_DRIVE      = 3.0f;     // grit, the same at any playing level. Safe 1..8
const float TWOWAY_LEVEL_DB   = 1.0f;     // dB, level trim when it's on. Safe -12..+12
const float SQUELCH_MS        = 70.0f;    // ms, the "kssh" after each phrase (0 = none). Safe 0..200
const float SQUELCH_LEVEL     = 0.8f;     // its level. Safe 0..1.5

// --- 8 Mix (KNOB_6) -----------------------------------------------------------------------------
const float VOICE_AT_NOON_DB  = -5.0f;    // dB, the ghost under your dry signal at noon. Safe -15..+3
const float VOICE_FULL_DB     = 0.0f;     // dB, the ghost alone at CW, against your dry level. Safe -6..+6
const float MAKEUP_DB         = 4.0f;     // dB, makes up for the gaps between syllables. Safe 0..9
const float WET_LOWCUT_HZ     = 160.0f;   // Hz, keeps the ghost out of your low strings. Safe 60..300
const float DUCK_DB           = 4.0f;     // dB, it steps back this far while you play. Safe 0..12
const float DUCK_ATTACK_MS    = 15.0f;    // ms. Safe 5..60
const float DUCK_RELEASE_MS   = 180.0f;   // ms. Safe 60..600
const float LEVEL_ATTACK_MS   = 40.0f;    // ms, how fast the ghost's level follows louder playing. Safe 15..150

// --- FS2 Possess --------------------------------------------------------------------------------
const float POSSESS_BOOST_DB  = 4.0f;     // dB, the voice comes up this much. Safe 0..9
const float POSSESS_DRY_DB    = -18.0f;   // dB, your dry guitar drops to this. Safe -60..0
const float POSSESS_LINGER_S  = 10.0f;    // s, it holds on at least this long while possessed. Safe 2..30
const float POSSESS_IN_MS     = 120.0f;   // ms, swell in. Safe 20..1000
const float POSSESS_OUT_MS    = 250.0f;   // ms, let go. Safe 50..2000

// --- 9 Output (KNOB_2) -----------------------------------------------------------------------------------
const float LEVEL_BOOST_DB    = 12.0f;    // dB, post boost at Level CW (noon is 0 dB). Safe 0..18
const float POST_TRIM_DB      = 0.0f;     // dB, fixed trim on top of the Level knob. Safe -12..+12
const float OUTPUT_LOWCUT_HZ  = 25.0f;    // Hz. Safe 10..60
const float OUTPUT_HICUT_HZ   = 18000.0f; // Hz. Safe 8000..20000
const float LIMIT_DBFS         = -0.5f;   // dBFS ceiling. Safe -6..-0.1
const float LIMIT_RELEASE_MS   = 150.0f;  // ms. Safe 30..1000
const float LIMIT_LOOKAHEAD_MS = 1.0f;    // ms (adds this latency). Safe 0.5..1.3

// --- Feel ---------------------------------------------------------------------------------------
const float PARAM_GLIDE_MS    = 30.0f;    // ms knob smoothing. Safe 5..200
const float SWITCH_FADE_MS    = 40.0f;    // ms, switches crossfade. Safe 10..200
const float FOOT_DEBOUNCE_MS  = 20.0f;    // ms a footswitch must hold still to count. Safe 5..60
const float FOOT_HOLD_MS      = 300.0f;   // ms: shorter = tap (Freeze), longer = hold (Possess). Safe 150..600
const float KNOB_FULL_SCALE   = 1.0f;     // raw pot reading at full CW. 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1
const bool  CPU_PRINT         = false;    // true: print audio CPU load (average and peak %) over USB 4x a second
                                          // (Tools -> USB support: CDC, then the Serial Monitor). Keep the peak under ~80%

// =============================================================================
// PINS (PedalPCB Terrarium) - handled by the hardware support above
//   A1..A6 knobs, D10 D9 D8 D7 = SWITCH_1..4, D25/D26 footswitches, D22/D23 LEDs
// =============================================================================
const int K_CONTACT = KNOB_1, K_LEVEL = KNOB_2, K_LINGER = KNOB_3, K_VOICE = KNOB_4, K_THROAT = KNOB_5, K_MIX = KNOB_6;
const int SW_RADIO = SWITCH_1, SW_DUET = SWITCH_2, SW_BACKWARDS = SWITCH_3, SW_TWOWAY = SWITCH_4;

// =============================================================================
// THE MOUTH: every sound it can make, and how sounds go together
// =============================================================================
// Segments: the positions a mouth passes through.
enum { M_IY, M_IH, M_EH, M_AE, M_AA, M_AO, M_UH, M_UW, M_AH, M_AX, M_ER, M_L, M_R, M_W, M_Y, M_M, M_N, M_NG, M_S, M_SH, M_F, M_TH, M_HH, M_Z, M_V, M_DH,
       CLOSED, VCLOSED, P_BURST, T_BURST, K_BURST, PUFF, SEGS };
struct Seg {
  float f1, f2, f3;      // Hz, the three formants (0 = whatever the neighbouring sound needs)
  float highs;           // how much of formants 2 and 3 gets out
  float voiced, noise;   // level of the voice, level of the hiss
  float hiss_hz, width;  // Hz, the hiss band's centre and half width (0 = a breath through the formants)
  float ms;              // length in ms at 2.7 syllables a second
};
const Seg SEG[SEGS] = {
  // vowels (Peterson and Barney's averages)
  {270, 2290, 3010, 1, 1, 0, 0, 0, 110}, {390, 1990, 2550, 1, 1, 0, 0, 0, 100}, {530, 1840, 2480, 1, 1, 0, 0, 0, 110},   // ee i e
  {660, 1720, 2410, 1, 1, 0, 0, 0, 130}, {730, 1090, 2440, 1, 1, 0, 0, 0, 130}, {570, 840, 2410, 1, 1, 0, 0, 0, 130},    // a ah aw
  {440, 1020, 2240, 1, 1, 0, 0, 0, 100}, {300, 870, 2240, 1, 1, 0, 0, 0, 110}, {640, 1190, 2390, 1, 1, 0, 0, 0, 100},    // oo(book) oo(moon) uh
  {500, 1500, 2500, 1, 0.8f, 0, 0, 0, 60}, {490, 1350, 1690, 1, 1, 0, 0, 0, 110},                                        // @ er
  // l r w y, then m n ng
  {360, 1300, 2700, 0.6f, 0.7f, 0, 0, 0, 60}, {310, 1060, 1380, 0.7f, 0.7f, 0, 0, 0, 60},
  {290, 610, 2150, 0.5f, 0.7f, 0, 0, 0, 55}, {260, 2070, 3020, 0.7f, 0.7f, 0, 0, 0, 50},
  {250, 1100, 2300, 0.15f, 0.45f, 0, 0, 0, 70}, {250, 1700, 2600, 0.2f, 0.45f, 0, 0, 0, 65}, {250, 2300, 2800, 0.2f, 0.45f, 0, 0, 0, 70},
  // s sh f th h, then z v dh
  {0, 0, 0, 0, 0, 0.8f, 6000, 2500, 95}, {0, 0, 0, 0, 0, 0.9f, 3000, 1400, 95}, {0, 0, 0, 0, 0, 0.4f, 5000, 6000, 80},
  {0, 0, 0, 0, 0, 0.3f, 6000, 5000, 75}, {0, 0, 0, 0, 0, 0.55f, 0, 0, 60},
  {0, 0, 0, 0, 0.35f, 0.5f, 6000, 2500, 75}, {0, 0, 0, 0, 0.4f, 0.25f, 5000, 6000, 60}, {0, 0, 0, 0, 0.45f, 0.15f, 6000, 5000, 50},
  // lips closed (silent, voiced), the bursts of p t k, and the puff of air after them
  {0, 0, 0, 0, 0, 0, 0, 0, 55}, {0, 0, 0, 0, 0.1f, 0, 0, 0, 45},
  {0, 0, 0, 0, 0, 0.7f, 900, 1800, 12}, {0, 0, 0, 0, 0, 0.9f, 4500, 3500, 15}, {0, 0, 0, 0, 0, 0.9f, 2000, 1300, 18}, {0, 0, 0, 0, 0, 0.45f, 0, 0, 28}};

// Sounds: one letter each, made of 1-3 segments. For consonants: how bright (0-1), voiced (0/1), a hard stop (0/1).
struct Phone { char letter; int n; int seg[3]; float bright, voiced, stop; };
const Phone PHONE[] = {
  {'i', 1, {M_IY, 0, 0}, 0, 1, 0}, {'I', 1, {M_IH, 0, 0}, 0, 1, 0}, {'e', 1, {M_EH, 0, 0}, 0, 1, 0}, {'a', 1, {M_AE, 0, 0}, 0, 1, 0},
  {'A', 1, {M_AA, 0, 0}, 0, 1, 0}, {'O', 1, {M_AO, 0, 0}, 0, 1, 0}, {'U', 1, {M_UH, 0, 0}, 0, 1, 0}, {'u', 1, {M_UW, 0, 0}, 0, 1, 0},
  {'V', 1, {M_AH, 0, 0}, 0, 1, 0}, {'x', 1, {M_AX, 0, 0}, 0, 1, 0}, {'R', 1, {M_ER, 0, 0}, 0, 1, 0}, {'E', 2, {M_EH, M_IY, 0}, 0, 1, 0},
  {'Y', 2, {M_AA, M_IY, 0}, 0, 1, 0}, {'o', 2, {M_AO, M_UW, 0}, 0, 1, 0}, {'W', 2, {M_AA, M_UW, 0}, 0, 1, 0}, {'q', 2, {M_AO, M_IY, 0}, 0, 1, 0},
  {'l', 1, {M_L, 0, 0}, 0.3f, 1, 0}, {'r', 1, {M_R, 0, 0}, 0.2f, 1, 0}, {'w', 1, {M_W, 0, 0}, 0.1f, 1, 0}, {'j', 1, {M_Y, 0, 0}, 0.6f, 1, 0},
  {'m', 1, {M_M, 0, 0}, 0.1f, 1, 0}, {'n', 1, {M_N, 0, 0}, 0.3f, 1, 0}, {'N', 1, {M_NG, 0, 0}, 0.4f, 1, 0},
  {'s', 1, {M_S, 0, 0}, 1, 0, 0}, {'S', 1, {M_SH, 0, 0}, 0.75f, 0, 0}, {'f', 1, {M_F, 0, 0}, 0.7f, 0, 0}, {'T', 1, {M_TH, 0, 0}, 0.8f, 0, 0},
  {'h', 1, {M_HH, 0, 0}, 0.5f, 0, 0}, {'z', 1, {M_Z, 0, 0}, 0.9f, 1, 0}, {'v', 1, {M_V, 0, 0}, 0.4f, 1, 0}, {'D', 1, {M_DH, 0, 0}, 0.5f, 1, 0},
  {'p', 3, {CLOSED, P_BURST, PUFF}, 0.2f, 0, 1}, {'t', 3, {CLOSED, T_BURST, PUFF}, 0.8f, 0, 1}, {'k', 3, {CLOSED, K_BURST, PUFF}, 0.5f, 0, 1},
  {'b', 2, {VCLOSED, P_BURST, 0}, 0.2f, 1, 1}, {'d', 2, {VCLOSED, T_BURST, 0}, 0.6f, 1, 1}, {'g', 2, {VCLOSED, K_BURST, 0}, 0.4f, 1, 1}};
const int PHONES = (int)(sizeof(PHONE) / sizeof(PHONE[0]));
// How English starts and ends a syllable. Add, remove or repeat entries to change its accent (3 letters at most).
const char *const ONSETS[] = {"", "b", "d", "g", "p", "t", "k", "m", "n", "l", "r", "w", "j", "h", "s", "S", "f", "T", "D", "z", "v",
  "st", "sp", "sk", "sn", "sm", "sl", "sw", "pl", "bl", "kl", "gl", "fl", "pr", "br", "tr", "dr", "kr", "gr", "fr", "Tr", "tw", "str", "spr"};
const char *const CODAS[] = {"", "n", "m", "N", "t", "d", "k", "p", "s", "z", "l", "r", "v", "f", "T", "S",
  "st", "nt", "nd", "ts", "ks", "lt", "ld", "Nk", "mp", "lz", "nz", "rd", "rt"};
const int ONSET_COUNT = (int)(sizeof(ONSETS) / sizeof(ONSETS[0])), CODA_COUNT = (int)(sizeof(CODAS) / sizeof(CODAS[0]));
const char STRONG_VOWELS[] = "iIeaAOUuVREYoWq";   // vowels of a strong syllable
const char WEAK_VOWELS[]   = "xIRio";             // and of a weak one

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
const int FFT_SIZE = 1024, HALF = FFT_SIZE / 2, BINS = HALF + 1;   // 21 ms frames, 47 Hz bins
const int HOP = 256;                        // a new frame every 5.3 ms
const int FRAME_STAGES = 5;                 // a frame's work is spread over this many blocks (must fit inside one HOP)
const int TOP_BIN = 200;                    // the ghost lives below this (9.4 kHz)
const int OUT_RING = 2048;
float sample_rate = 48000.0f, block_ms = 1.0f, hop_ms = 5.333f, bin_hz = 46.875f;
const float TWO_PI_F = 2.0f * PI_F;

float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (ms * 0.001f * rate)); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float DbToPower(float db) { return powf(10.0f, db * 0.1f); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }
float KnobScaled(int k) { return fclamp(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
uint32_t rng_state = 0x6B057B0Cu;
// Chance: a fast scrambler, stirred with a fresh word of electrical noise whenever the chip has one ready.
//   It never waits for one, so it can't hold up the audio.
uint32_t RandomBits() {
#ifdef RNG
  if ((RNG->SR & (RNG_SR_DRDY | RNG_SR_SEIS | RNG_SR_CEIS)) == RNG_SR_DRDY) rng_state ^= RNG->DR;
#endif
  if (rng_state == 0u) rng_state = 0x6B057B0Cu;      // the scrambler would stick at zero
  rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
  return rng_state;
}
void StartHardwareRandom() {
#ifdef RNG
  RCC->CR |= RCC_CR_HSI48ON;                         // its clock (DaisyDuino already runs it; harmless twice)
  RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN; (void)RCC->AHB2ENR;
  RNG->CR |= RNG_CR_RNGEN;
#endif
}
void CheckHardwareRandom() {                         // if the generator reports a fault, restart it
#ifdef RNG
  if (RNG->SR & (RNG_SR_SEIS | RNG_SR_CEIS)) { RNG->CR &= ~RNG_CR_RNGEN; RNG->SR = 0; RNG->CR |= RNG_CR_RNGEN; }
#endif
}
float Random01() { return (float)(RandomBits() >> 8) * (1.0f / 16777216.0f); }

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

// Chip heat: the processor's built-in temperature sensor. now_c = degrees warmed since power-up (drives the radio's
//   drift), chip_c = the temperature itself (drives the heat boost).
struct ChipHeat {
  volatile float now_c = 0.0f, chip_c = 0.5f * (HEAT_COLD_C + HEAT_HOT_C);   // halfway until the first reading
  float start_c = 0.0f, smooth_c = 0.0f; bool started = false; uint32_t last = 0;
  void Poll() {                                      // from loop(), 4 times a second
#if defined(ATEMP) && defined(TEMPSENSOR_CAL1_ADDR)
    if (millis() - last < 250) return;
    last = millis();
    analogReadResolution(16);                        // the sensor moves 2 mV per degree: 10 bits can't see that
    const float raw = (float)analogRead(ATEMP);
    analogReadResolution(10);                        // what the knobs expect
    const float cal1 = (float)*TEMPSENSOR_CAL1_ADDR, cal2 = (float)*TEMPSENSOR_CAL2_ADDR;
    if (raw < 1.0f || cal2 <= cal1) return;
    const float c = (float)TEMPSENSOR_CAL1_TEMP + (raw - cal1) * (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1);
    if (!started) { started = true; start_c = smooth_c = c; }
    smooth_c += 0.1f * (c - smooth_c);
    chip_c = smooth_c;
    now_c = fclamp(smooth_c - start_c, -60.0f, 60.0f);
#endif
  }
};
ChipHeat heat;

// 0 Heat boost: a clean lift that turns into a lopsided, softer one as the chip warms.
struct HeatBoost {
  float warmth = 0.5f, gain = 1.4f, colour = 0.0f, lean = 0.0f, lean_out = 0.0f, slope = 1.0f, top_c = 0.5f, top = 0.0f, glide = 0.01f, top_hot = 0.6f;
  float Target() const { return fclamp((heat.chip_c - HEAT_COLD_C) / (HEAT_HOT_C - HEAT_COLD_C), 0.0f, 1.0f); }
  void Init() { glide = CoefFromMs(500.0f, 1000.0f / block_ms); top_hot = 1.0f - expf(-TWO_PI_F * HEAT_TOP_HZ / sample_rate); warmth = Target(); Update(); }
  void Update() {                                    // once a block; the chip changes over minutes, so this only glides
    fonepole(warmth, Target(), glide);
    gain = DbToGain(Lerp(BOOST_COLD_DB, BOOST_HOT_DB, warmth));
    colour = warmth * HEAT_COLOUR; lean = HEAT_LEAN * colour;
    lean_out = SoftClip(lean); slope = 1.0f / (1.0f - lean_out * lean_out);      // keeps quiet notes at the full boost
  }
  float Process(float x) {
    const float clean = x * gain, warm = (SoftClip(clean + lean) - lean_out) * slope;
    const float y = clean + colour * (warm - clean);
    top += top_hot * (y - top);
    return y + colour * 0.7f * (top - y);
  }
};

// 1 / 6 Spectral frame: 1024-sample Hann frames every 256 samples. The ghost is rebuilt from scratch, so its
//   frames are written ahead of the read point rather than lined up with the input.
struct SpectralFrame {
  float in_ring[FFT_SIZE], out_ring[OUT_RING], window[FFT_SIZE], frame[FFT_SIZE], re[BINS], im[BINS];
  int in_pos = 0, hop_count = 0, ahead = 240, stage = 0;
  uint32_t now = 0, write_at = 0;
  bool due = false;
  RealFft fft;
  void Init(int block) {
    ahead = FRAME_STAGES * block;
    fft.Init();
    memset(in_ring, 0, sizeof(in_ring)); memset(out_ring, 0, sizeof(out_ring)); memset(re, 0, sizeof(re)); memset(im, 0, sizeof(im));
    for (int i = 0; i < FFT_SIZE; i++) window[i] = 0.5f - 0.5f * cosf(TWO_PI_F * (float)i / (float)FFT_SIZE);
  }
  float Push(float x) {                             // one sample in, one sample of ghost out
    in_ring[in_pos] = x; in_pos = (in_pos + 1) & (FFT_SIZE - 1);
    const int r = (int)(now & (uint32_t)(OUT_RING - 1));
    const float y = out_ring[r];
    out_ring[r] = 0.0f;
    now++;
    if (++hop_count == HOP) { hop_count = 0; due = true; }
    return y;
  }
  void Capture() {
    for (int i = 0; i < FFT_SIZE; i++) frame[i] = in_ring[(in_pos + i) & (FFT_SIZE - 1)] * window[i];
    write_at = now + (uint32_t)ahead; due = false; stage = 1;
  }
  void Analyze() { fft.Forward(frame, re, im); }
  void Synthesize() {
    fft.Inverse(re, im, frame);
    const float scale = 1.0f / (float)HALF;
    for (int i = 0; i < FFT_SIZE; i++) out_ring[(write_at + (uint32_t)i) & (uint32_t)(OUT_RING - 1)] += frame[i] * window[i] * scale;
  }
};

// 2 / 3 Held sound and ear. partial[] and noise[] are the kept power per bin; loudness is the dry level (power)
//   it stands for, fading at the same speed. The ear boils it down to a few numbers the mouth chooses by.
struct HeldSound {
  float power[BINS], partial[BINS], noise[BINS], keep[BINS], take[BINS];
  float last_linger = -1.0f, loud_keep = 0.9f, loud_attack = 0.1f, loudness = 0.0f, live = 0.0f;
  float total = 0.0f, pitched = 0.0f, bright = 0.5f, low_centre = 500.0f, high_centre = 1500.0f;   // the ear
  float slow_power = 0.0f, pick_jump = 4.0f, wake = 1e-6f;
  int pick_frames = 0, pick_memory = 15;
  void Init() {
    memset(power, 0, sizeof(power)); memset(partial, 0, sizeof(partial)); memset(noise, 0, sizeof(noise));
    loud_attack = CoefFromMs(LEVEL_ATTACK_MS, 1000.0f / hop_ms);
    pick_jump = DbToPower(PICK_JUMP_DB); wake = DbToPower(WAKE_DB);
    pick_memory = (int)(PICK_MEMORY_MS / hop_ms);
  }
  void SetLinger(float seconds) {
    if (fabsf(seconds - last_linger) < 0.002f * seconds) return;
    last_linger = seconds;
    const float per_hop = -13.8155f * hop_ms * 0.001f / seconds;        // power, 60 dB down after Linger
    loud_keep = expf(per_hop);
    const float step = expf(per_hop * LINGER_HIGHS * bin_hz / 20000.0f);
    float g = loud_keep;
    for (int k = 0; k <= TOP_BIN; k++) { keep[k] = g; take[k] = sqrtf(1.0f - g); g *= step; }
  }
  bool Awake() const { return loudness > wake && total > 1e-12f; }
  void Listen(const float *re, const float *im, bool frozen) {
    float all = 0.0f;
    for (int k = 1; k < HALF; k++) { power[k] = re[k] * re[k] + im[k] * im[k]; all += power[k]; }
    live = all * (16.0f / (3.0f * (float)FFT_SIZE * (float)FFT_SIZE));   // mean square of the input in this frame
    if (live > pick_jump * slow_power && live > wake) pick_frames = pick_memory;
    else if (pick_frames > 0) pick_frames--;
    slow_power += 0.1f * (live - slow_power);
    if (!frozen) {
      loudness *= loud_keep;
      if (live > loudness) loudness += loud_attack * (live - loudness);
      for (int k = 1; k <= TOP_BIN; k++) {          // partial or noise? against the 3rd quietest of 11 neighbours
        float a = 1e30f, b = 1e30f, c = 1e30f;
        for (int j = k - 5; j <= k + 5; j++) {
          const float v = power[j < 1 ? 1 : j];
          if (v < c) { if (v < b) { c = b; if (v < a) { b = a; a = v; } else b = v; } else c = v; }
        }
        const float floor_power = 2.0f * c, p = power[k];
        const float tonal = p > PARTIAL_RATIO * floor_power ? p - floor_power : 0.0f;
        partial[k] = keep[k] * partial[k] + take[k] * tonal + 1e-20f;
        noise[k] = keep[k] * noise[k] + take[k] * (p - tonal) + 1e-20f;
      }
    }
    Ear();
  }
  void Ear() {
    float tonal = 0.0f, m1 = 0.0f, w1 = 1e-20f, m2 = 0.0f, w2 = 1e-20f, mb = 0.0f, wb = 1e-20f;
    total = 0.0f;
    for (int k = 1; k <= TOP_BIN; k++) {
      const float p = partial[k] + noise[k], f = (float)k * bin_hz, pf = p * f;
      tonal += partial[k]; total += p;
      if (f >= 200.0f && f <= 1000.0f) { m1 += pf; w1 += p; }
      if (f >= 800.0f && f <= 3200.0f) { m2 += pf; w2 += p; }
      if (f >= 100.0f) { mb += pf; wb += p; }
    }
    pitched = total > 1e-12f ? tonal / total : 0.0f;
    low_centre = fclamp(m1 / w1, 200.0f, 1000.0f); high_centre = fclamp(m2 / w2, 800.0f, 3200.0f);
    bright = fclamp(logf(fmaxf(mb / wb, 100.0f) / 300.0f) * 0.3338f, 0.0f, 1.0f);   // 0 at 300 Hz, 1 at 6 kHz
  }
};

// 4 Mouth: says words. A word is a row of segments; the mouth glides from one to the next.
const int WORD_SEGS = 56;
struct Mouth {
  int word[WORD_SEGS], count = 0, at = 0, words_left = 0, words_said = 0;
  float shape[WORD_SEGS][3], highs_of[WORD_SEGS], level_of[WORD_SEGS], length_of[WORD_SEGS];
  float spent = 0.0f, wait = 0.0f, lip_c = 0.2f, voice_c = 0.5f;
  bool reversed = false, finished_phrase = false;
  // the mouth right now
  float formant[3] = {500.0f, 1500.0f, 2500.0f}, highs = 1.0f, voiced = 0.0f, hiss = 0.0f, breath = 0.0f, hiss_hz = 3000.0f, hiss_width = 2000.0f;
  void Init() { lip_c = CoefFromMs(LIP_GLIDE_MS, 1000.0f / hop_ms); voice_c = CoefFromMs(VOICE_GLIDE_MS, 1000.0f / hop_ms); }
  bool Busy() const { return at < count || words_left > 0; }
  bool Sounding() const { return voiced > 0.003f || hiss > 0.003f; }
  static const Phone &Find(char c) { for (int i = 0; i < PHONES; i++) if (PHONE[i].letter == c) return PHONE[i]; return PHONE[9]; }

  // How much does this consonant (the first of a cluster) resemble the held sound?
  static float ConsonantFit(const char *s, const HeldSound &held) {
    if (!*s) return -0.8f;
    const Phone &p = Find(*s);
    const float db = (held.bright - p.bright) / 0.3f, dv = (fminf(1.0f, 2.0f * held.pitched) - p.voiced) / 0.6f;
    return -db * db - dv * dv + (held.pick_frames > 0 ? 1.5f * p.stop : -0.3f * p.stop);
  }
  static float VowelFit(char v, const HeldSound &held) {
    const Seg &s = SEG[Find(v).seg[0]];
    const float d1 = logf(s.f1 / held.low_centre) / 0.35f, d2 = logf(s.f2 / held.high_centre) / 0.35f;
    return -d1 * d1 - d2 * d2;
  }
  static const char *BestOf(const char *const *list, int n, const HeldSound &held) {
    int best = 0; float best_fit = -1e9f;
    for (int i = 0; i < n; i++) { const float f = ConsonantFit(list[i], held) + CHANCE * Random01(); if (f > best_fit) { best_fit = f; best = i; } }
    return list[best];
  }
  void Say(char c, float length, float level) {
    const Phone &p = Find(c);
    for (int i = 0; i < p.n && count < WORD_SEGS; i++) { word[count] = p.seg[i]; length_of[count] = length; level_of[count] = level; count++; }
  }
  void NewWord(HeldSound &held, bool backwards) {
    count = 0; at = 0; spent = 0.0f; reversed = backwards;
    const float r = Random01();
    const int syllables = r < 0.5f ? 1 : (r < 0.85f ? 2 : 3);
    for (int s = 0; s < syllables; s++) {
      const bool strong = s == 0;                                        // the first syllable carries the stress
      const float length = strong ? 1.25f : 0.75f, level = strong ? 1.0f : 0.65f;
      for (const char *p = BestOf(ONSETS, ONSET_COUNT, held); *p; p++) Say(*p, 1.0f, level);
      const char *vowels = strong ? STRONG_VOWELS : WEAK_VOWELS; char vowel = vowels[0]; float best_fit = -1e9f;
      for (const char *v = vowels; *v; v++) { const float f = VowelFit(*v, held) + CHANCE * Random01(); if (f > best_fit) { best_fit = f; vowel = *v; } }
      Say(vowel, length, level);
      if (s == syllables - 1 || Random01() < 0.3f)                       // inside a word most syllables are open
        for (const char *p = BestOf(CODAS, CODA_COUNT, held); *p; p++) Say(*p, 1.0f, level);
      held.pick_frames = 0;
    }
    float f[3] = {500.0f, 1500.0f, 2500.0f}, h = 1.0f;                   // during a hiss the mouth already has the
    for (int i = count - 1; i >= 0; i--) {                               // shape of the sound after it
      const Seg &s = SEG[word[i]];
      if (s.f1 > 0.0f) { f[0] = s.f1; f[1] = s.f2; f[2] = s.f3; h = s.highs; }
      for (int j = 0; j < 3; j++) shape[i][j] = f[j];
      highs_of[i] = h;
    }
    words_said++;
  }
  // One frame. may_start: this voice has the floor.
  void Speak(HeldSound &held, float rate, bool may_start, bool backwards, bool squelch) {
    float want_voiced = 0.0f, want_hiss = 0.0f, want_breath = 0.0f;
    const float pass = hop_ms * rate / 2.7f;                              // ms of the table's time in one frame
    finished_phrase = false;
    if (at < count) {
      const int i = reversed ? count - 1 - at : at;
      const Seg &s = SEG[word[i]];
      const float length = fmaxf(s.ms * length_of[i], 2.0f * pass);       // at least two frames, or it can't be heard
      for (int j = 0; j < 3; j++) formant[j] += lip_c * (shape[i][j] - formant[j]);
      highs += lip_c * (highs_of[i] - highs);
      const float swell = reversed ? 1.0f - BACKWARDS_SWELL * (1.0f - fminf(1.0f, (spent + pass) / length)) : 1.0f;
      want_voiced = s.voiced * level_of[i] * swell; want_hiss = s.noise * level_of[i] * swell;
      if (s.hiss_hz > 0.0f) { hiss_hz = s.hiss_hz; hiss_width = s.width; } else want_breath = 1.0f;
      spent += pass;
      if (spent >= length) {
        spent -= length; at++;                                            // the remainder carries over, so Rate stays true
        if (at >= count) {
          if (--words_left > 0) wait = WORD_GAP_MS + 60.0f * Random01();
          else { words_left = 0; wait = PHRASE_GAP_MS + 750.0f * Random01(); finished_phrase = true; squelch_left = squelch ? SQUELCH_MS : 0.0f; }
        }
      }
    } else {
      wait -= pass;
      if (squelch_left > 0.0f) {                                          // the radio lets go of the button: kssh
        squelch_left -= hop_ms; want_hiss = SQUELCH_LEVEL; hiss_hz = 1800.0f; hiss_width = 1500.0f;
      }
      const bool new_phrase = words_left <= 0;
      if ((wait <= 0.0f || (held.pick_frames > 0 && new_phrase)) && (may_start || !new_phrase) && held.Awake()) {
        if (new_phrase) words_left = 1 + (int)((float)PHRASE_WORDS * Random01());
        squelch_left = 0.0f;
        NewWord(held, backwards);
      }
    }
    voiced += voice_c * (want_voiced - voiced);
    hiss += voice_c * (want_hiss - hiss);
    breath += voice_c * (want_breath - breath);
  }
  float squelch_left = 0.0f;
};

// SW1 Radio: an AM receiver scanning a dial of 8 stations, one a syllable.
//   Each station has a strength and a small tuning error; the chip's heat slides all of them. What the AGC does with
//   the signal and the noise gives the hiss level and the voice level. Pops and whistles are added after the FFT.
struct Radio {
  struct Station { float strength, error_hz; bool whistles; } dial[8];
  int station = 0; bool tuned = false;
  float at = 0.0f, fade = 1.0f, fade_to = 1.0f, fade_wait = 0.0f, fade_c = 0.02f, gain = 1.0f, gain_up = 0.02f, gain_down = 0.2f, tuned_at_c = 0.0f;
  float signal = 1.0f, hiss = 0.3f, voice = 1.0f, whistle_hz = 0.0f, whistle_to = 0.0f, floor_g = 0.25f;   // what the rest of the pedal reads
  float am[BINS];
  // the part that runs per sample
  float pop = 0.0f, pop_decay = 0.99f, tone_phase = 0.0f, tone_hz = 0.0f, tone_g = 0.0f, pop_g = 1.0f, tone_level = 0.05f, glide = 0.001f;
  Biquad2 low, high;
  void Init() {
    const float hops = 1000.0f / hop_ms;
    fade_c = CoefFromMs(350.0f, hops); gain_up = CoefFromMs(PUMP_MS, hops); gain_down = CoefFromMs(25.0f, hops);
    floor_g = DbToGain(RADIO_FLOOR_DB); pop_g = 6.0f * DbToGain(CRACKLE_DB); tone_level = 1.414f * DbToGain(WHISTLE_DB);
    glide = CoefFromMs(25.0f, sample_rate); low.Pass(true, RADIO_LOW_HZ); high.Pass(false, RADIO_HIGH_HZ);
    for (int k = 0; k < BINS; k++) {
      const float f = fmaxf((float)k * bin_hz, 1.0f), a = RADIO_LOW_HZ / f, b = f / RADIO_HIGH_HZ, a4 = a * a * a * a, b4 = b * b * b * b;
      am[k] = 1.0f / ((1.0f + a4) * (1.0f + b4 * b4));
    }
  }
  void Retune() {                                    // a new dial, and the drift starts from here
    for (Station &s : dial) {
      s.strength = 0.6f + 0.4f * Random01(); s.whistles = Random01() < WHISTLE_CHANCE;
      s.error_hz = (Random01() < 0.5f ? -1.0f : 1.0f) * (s.whistles ? 200.0f + 1600.0f * Random01() : 60.0f * Random01());
    }
    tuned_at_c = heat.now_c; tuned = true;
  }
  void Step(float rate, float on, float voice_now) { // once a frame; voice_now: how loud the ghost is talking, 0-1
    if (on < 0.001f) { tuned = false; return; }
    if (!tuned) Retune();
    const float frames = 1000.0f / (rate * hop_ms);
    at += 1.0f;
    if (at >= frames) { at -= frames; station = (station + 1) & 7; }
    const Station &s = dial[station];
    float off = s.error_hz + DRIFT_HZ_PER_C * (heat.now_c - tuned_at_c);
    off -= 10000.0f * floorf(off * 0.0001f + 0.5f);  // 10 kHz along, you're on the next channel
    fade_wait -= hop_ms * 0.001f;
    if (fade_wait <= 0.0f) { fade_wait = FADE_S * (0.4f + 1.2f * Random01()); const float r = Random01(); fade_to = 1.0f - FADE_DEPTH * r * r; }
    fade += fade_c * (fade_to - fade);
    const float miss = off / 2500.0f, hunting = at < 0.15f * frames ? 1.0f - RADIO_HOP : 1.0f;
    signal = s.strength * fade * hunting / (1.0f + miss * miss);
    const float heard = signal * signal * (0.15f + 0.85f * voice_now * voice_now);       // carrier, plus the talking on it
    const float want = 1.0f / sqrtf(floor_g * floor_g + heard);
    gain += (want > gain ? gain_up : gain_down) * (want - gain);
    hiss = fminf(1.0f, floor_g * gain); voice = fminf(1.25f, signal * gain);
    whistle_to = s.whistles ? fabsf(off) : 0.0f;
    if (Random01() < CRACKLE_PER_S * (1.0f + 3.0f * hiss * hiss) * hop_ms * 0.001f) {  // a pop: most are small, a few are big
      const float r = Random01(); pop = 0.3f + 0.9f * r * r * r * r;
      pop_decay = expf(-1.0f / (sample_rate * 0.001f * (0.2f + 3.0f * Random01() * Random01())));
    }
  }
  float Noises(const float *sine) {                  // pops and whistle, at the level of 1.0 = the ghost's
    float x = 0.0f;
    if (pop > 0.001f) { x = pop * pop_g * (2.0f * Random01() - 1.0f); pop *= pop_decay; }
    tone_hz += glide * (whistle_to - tone_hz);
    tone_g += glide * ((whistle_to > 0.0f ? tone_level * hiss : 0.0f) - tone_g);
    tone_phase += tone_hz / sample_rate; if (tone_phase >= 1.0f) tone_phase -= 1.0f;
    const float p = tone_phase * 1024.0f; const int n = (int)p; const float a = sine[n & 1023], b = sine[(n + 1) & 1023];
    return high.Process(low.Process(x + tone_g * (a + (p - (float)n) * (b - a))));
  }
};

// 5 Throat: draws the ghost's power spectrum: the static, plus each voice through its mouth.
//   Sung vowels use the held partials, evened out so the mouth decides the tone, not the guitar.
struct Throat {
  float comb[BINS], draw[BINS], shape[BINS], band[BINS], sine[1024], smooth_c = 0.08f, hiss_power = 0.2f, comb_mean = 1.0f;
  void Init() {
    for (int i = 0; i < 1024; i++) sine[i] = sinf(TWO_PI_F * (float)i / 1024.0f);
    smooth_c = 1.0f - expf(-1.0f / 12.0f); hiss_power = DbToPower(HISS_DB);
    memset(comb, 0, sizeof(comb)); memset(draw, 0, sizeof(draw));
  }
  void Static(const HeldSound &held, float level, const Radio &radio, float hiss, float on) {   // levels: power against the dry's
    const float g = held.total > 1e-12f ? (1.0f - on) * level / held.total : 0.0f;
    for (int k = 1; k <= TOP_BIN; k++) draw[k] = g * (held.partial[k] + held.noise[k]);
    if (on < 0.001f) return;
    float noise_sum = 1e-20f, flat_sum = 1e-20f;                              // the radio's hiss: no string tones in it
    for (int k = 1; k <= TOP_BIN; k++) { noise_sum += held.noise[k] * radio.am[k]; flat_sum += radio.am[k]; }
    const float own = on * hiss * RADIO_OWN_COLOUR / noise_sum, flat = on * hiss * (1.0f - RADIO_OWN_COLOUR) / flat_sum;
    for (int k = 1; k <= TOP_BIN; k++) draw[k] += radio.am[k] * (own * held.noise[k] + flat);
  }
  void ThroughRadio(const Radio &radio, float on) {                          // the voice gets the same narrow range
    if (on < 0.001f) return;
    for (int k = 1; k <= TOP_BIN; k++) draw[k] *= Lerp(1.0f, radio.am[k], on);
  }
  void Comb(const HeldSound &held) {                // partials over their own smoothed level
    float y = 0.0f, sum = 0.0f;
    for (int k = 1; k <= TOP_BIN; k++) { y += smooth_c * (held.partial[k] - y); comb[k] = y; }
    y = 0.0f;
    for (int k = TOP_BIN; k >= 1; k--) { y += smooth_c * (comb[k] - y); comb[k] = held.partial[k] / (y + 1e-12f); sum += comb[k]; }
    comb_mean = sum / (float)TOP_BIN;
  }
  void Voice(const Mouth &m, const HeldSound &held, float level, float whisper, float scale, bool octave_down) {
    if (!m.Sounding()) return;
    const float f1 = m.formant[0] * scale, f2 = m.formant[1] * scale, f3 = m.formant[2] * scale;
    const float a2 = FORMANT2_LEVEL * m.highs, a3 = FORMANT3_LEVEL * m.highs;
    const bool sung_ok = comb_mean > 1e-6f;
    const float sung = sung_ok ? (1.0f - whisper) * fminf(1.0f, 4.0f * held.pitched) : 0.0f;
    const float even = sung_ok ? 1.0f / comb_mean : 0.0f;
    float shape_sum = 1e-9f, band_sum = 1e-9f;
    for (int k = 1; k <= TOP_BIN; k++) {
      const float f = (float)k * bin_hz;
      const float x1 = (f - f1) / 90.0f, x2 = (f - f2) / 110.0f, x3 = (f - f3) / 170.0f;
      const float p1 = 1.0f / (1.0f + x1 * x1), p2 = 1.0f / (1.0f + x2 * x2), p3 = 1.0f / (1.0f + x3 * x3);
      shape[k] = 0.002f + p1 * sqrtf(p1) + a2 * p2 * sqrtf(p2) + a3 * p3 * sqrtf(p3);
      const float xh = (f - m.hiss_hz) / m.hiss_width, q = 1.0f / (1.0f + xh * xh);
      band[k] = q * q;
      shape_sum += shape[k]; band_sum += band[k];
    }
    const float hiss = m.hiss * m.hiss * hiss_power * level;
    const float g_voiced = m.voiced * m.voiced * level / shape_sum, g_breath = hiss * m.breath / shape_sum, g_hiss = hiss * (1.0f - m.breath) / band_sum;
    for (int k = 1; k <= TOP_BIN; k++) {
      const int from = octave_down ? 2 * k : k;                            // reading the comb at 2k sings an octave lower
      const float c = from <= TOP_BIN ? even * comb[from] : 1.0f;
      draw[k] += shape[k] * (g_voiced * (sung * c + 1.0f - sung) + g_breath) + band[k] * g_hiss;
    }
  }
  // power per bin -> a spectrum with fresh random phase; loudness is the dry's mean square
  void Render(float loudness, float *re, float *im) {
    const float scale = loudness * (float)FFT_SIZE * (float)FFT_SIZE / 3.0f;   // makes the overlapped frames come out at that level
    for (int k = 1; k <= TOP_BIN; k++) {
      const float amp = sqrtf(draw[k] * scale);
      const uint32_t ph = RandomBits() >> 22;
      re[k] = amp * sine[(ph + 256u) & 1023u]; im[k] = amp * sine[ph];
    }
    re[0] = im[0] = 0.0f;
    for (int k = TOP_BIN + 1; k < BINS; k++) re[k] = im[k] = 0.0f;
  }
};

// 7 Two-way radio: a small band, clipped. It's driven relative to the ghost's own level, so soft notes are as gritty.
struct TwoWay {
  Biquad2 low1, low2, high1, high2, after; float level = 1.0f, on = 0.0f, fade_c = 0.001f;
  void Init() {
    low1.Pass(true, TWOWAY_LOW_HZ); low2.Pass(true, TWOWAY_LOW_HZ); high1.Pass(false, TWOWAY_HIGH_HZ); high2.Pass(false, TWOWAY_HIGH_HZ);
    after.Pass(false, 1.3f * TWOWAY_HIGH_HZ); level = DbToGain(TWOWAY_LEVEL_DB); fade_c = CoefFromMs(SWITCH_FADE_MS, sample_rate);
  }
  float Process(float x, float ref, float inv_ref, float want) {
    on += fade_c * (want - on);
    const float b = high2.Process(high1.Process(low2.Process(low1.Process(x))));
    const float y = after.Process(SoftClip(b * inv_ref * TWOWAY_DRIVE) * ref) * level;
    return x + on * (y - x);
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
SoftGate gate;
SpectralFrame spectral;
HeldSound held;
Mouth mouth[2];
Radio radio;
Throat throat;
TwoWay twoway;
Biquad2 wet_lowcut;
OutputLimiter limiter;
HeatBoost heat_boost;
TapHold fs_ghost;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float LevelTarget(float k)  { return k < 0.5f ? 4.0f * k * k : DbToGain(LEVEL_BOOST_DB * (2.0f * k - 1.0f)); }   // noon = unity
float LingerTarget(float k) { return LINGER_MIN_S * powf(LINGER_MAX_S / LINGER_MIN_S, k); }
float ThroatTarget(float k) { return k < 0.5f ? Lerp(THROAT_MIN, 1.0f, 2.0f * k) : Lerp(1.0f, THROAT_MAX, 2.0f * k - 1.0f); }   // noon = 1
float DryTarget(float k)    { return k < 0.5f ? 1.0f : 2.0f * (1.0f - k); }
float noon_gain = 0.56f, full_gain = 1.0f;
float WetTarget(float k)    { return k < 0.5f ? noon_gain * 2.0f * k : Lerp(noon_gain, full_gain, 2.0f * k - 1.0f); }

float contact_k = 0.5f, level_k = 0.5f, linger_k = 0.5f, voice_k = 0.5f, throat_k = 0.5f, mix_k = 0.5f;
float param_c = 0.1f, switch_c = 0.1f, possess_in_c = 0.01f, possess_out_c = 0.01f, duck_att = 0.1f, duck_rel = 0.01f;
float radio_on = 0.0f, possess = 0.0f, duck_env = 0.0f, makeup = 1.0f, possess_boost = 1.0f, possess_dry = 0.1f, duck_floor = 0.6f, hiss_power = 0.3f;
float dry_g = 1.0f, wet_g = 0.0f, level_g = 1.0f;
bool frozen = false, possessing = false;
int floor_holder = 0;                               // which voice may start the next phrase

// 2-5 one frame's thinking: hold, hear, speak, draw
void ListenStage() {
  const float linger = LingerTarget(linger_k);
  held.SetLinger(possessing ? fmaxf(linger, POSSESS_LINGER_S) : linger);
  held.Listen(spectral.re, spectral.im, frozen);
  const float rate = TALK_RATE;
  const bool duet = terrarium.Switch(SW_DUET), backwards = terrarium.Switch(SW_BACKWARDS), squelch = terrarium.Switch(SW_TWOWAY);
  for (int v = 0; v < 2; v++) mouth[v].Speak(held, rate, v == floor_holder, backwards, squelch);
  if (mouth[floor_holder].finished_phrase && (duet || floor_holder == 1)) {   // over to you
    const int other = 1 - floor_holder;
    if (duet) mouth[other].wait = DUET_REPLY_MS + SQUELCH_MS * (squelch ? 1.0f : 0.0f);
    floor_holder = other;
  }
  if (!duet && floor_holder == 1 && !mouth[1].Busy()) floor_holder = 0;
  radio.Step(rate, radio_on, fminf(1.0f, fmaxf(mouth[0].voiced + mouth[0].hiss, mouth[1].voiced + mouth[1].hiss)));
}
void DrawStage() {
  const float contact = Lerp(contact_k, 1.0f, possess);
  const float quiet = 1.0f - contact, air = radio_on * (1.0f - possess);                     // possessed: the radio clears
  const float talk = (1.0f - quiet * quiet) * Lerp(1.0f, radio.voice * radio.voice, air);    // the voice leads from noon up
  const float hiss = radio.hiss * radio.hiss * (2.5f * quiet * quiet + hiss_power * contact);
  const float whisper = voice_k, scale = ThroatTarget(throat_k);
  throat.Comb(held);
  throat.Static(held, quiet * quiet, radio, hiss, air);
  throat.Voice(mouth[0], held, talk, whisper, scale, false);
  throat.Voice(mouth[1], held, talk, whisper, scale * DUET_THROAT, DUET_OCTAVE_DOWN);
  throat.ThroughRadio(radio, air);
}
void FrameStage() {                                 // one share of the frame per audio block, so no block runs long
  switch (spectral.stage) {
    case 1: spectral.Analyze(); break;                                                        // 1
    case 2: ListenStage(); break;                                                             // 2-4
    case 3: DrawStage(); break;                                                               // 5
    case 4: throat.Render(held.Awake() ? held.loudness : 0.0f, spectral.re, spectral.im); break;
    case 5: spectral.Synthesize(); break;                                                     // 6
    default: return;
  }
  spectral.stage = spectral.stage < FRAME_STAGES ? spectral.stage + 1 : 0;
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
  FrameStage();                                                             // this block's share of 1-6
  terrarium.Process();
  gate.Update();
  heat_boost.Update();
  fonepole(contact_k, KnobScaled(K_CONTACT), param_c);
  fonepole(level_k, KnobScaled(K_LEVEL), param_c);
  fonepole(linger_k, KnobScaled(K_LINGER), param_c);
  fonepole(voice_k, KnobScaled(K_VOICE), param_c);
  fonepole(throat_k, KnobScaled(K_THROAT), param_c);
  fonepole(mix_k, KnobScaled(K_MIX), param_c);
  fonepole(radio_on, terrarium.Switch(SW_RADIO) ? 1.0f : 0.0f, switch_c);
  fs_ghost.Update(terrarium.FootswitchPressed(FOOTSWITCH_2));               // tap = freeze, hold = possess
  if (fs_ghost.tapped) frozen = !frozen;
  possessing = fs_ghost.holding;
  fonepole(possess, possessing ? 1.0f : 0.0f, possessing ? possess_in_c : possess_out_c);

  // duck: how loud is the dry now, against the level the ghost stands for?
  const float ref = sqrtf(held.loudness) + 1e-5f, now_ratio = fminf(1.0f, sqrtf(held.live) / ref);
  fonepole(duck_env, now_ratio, now_ratio > duck_env ? duck_att : duck_rel);
  const float duck = Lerp(1.0f, duck_floor, duck_env * (1.0f - possess));
  const float dry_to = DryTarget(mix_k) * Lerp(1.0f, possess_dry, possess);
  const float wet_to = Lerp(WetTarget(mix_k), full_gain * possess_boost, possess) * duck * makeup;
  const float step = 1.0f / (float)size, dry_step = (dry_to - dry_g) * step, wet_step = (wet_to - wet_g) * step, level_step = (LevelTarget(level_k) - level_g) * step;
  const float inv_ref = 1.0f / ref, two_way_to = terrarium.Switch(SW_TWOWAY) ? 1.0f : 0.0f;
  const float radio_g = held.Awake() ? sqrtf(held.loudness) * radio_on * (1.0f - possess) : 0.0f;

  for (size_t i = 0; i < size; i++) {
    const float x = heat_boost.Process(gate.Process(in_cond.Process(in[0][i])));   // 0
    float ghost = spectral.Push(x);                                         // 1-6, worked out in FrameStage
    if (spectral.due) spectral.Capture();
    if (radio_on > 0.001f) ghost += radio_g * radio.Noises(throat.sine);   // 7 pops and whistle
    ghost = twoway.Process(ghost, ref, inv_ref, two_way_to);                // 7
    dry_g += dry_step; wet_g += wet_step; level_g += level_step;
    const float mixed = dry_g * x + wet_g * wet_lowcut.Process(ghost);      // 8
    const float safe = limiter.Process(level_g * out_cond.Process(mixed));  // 9
    out[0][i] = terrarium.Output(in[0][i], safe);                           // bypass = untouched input
    out[1][i] = out[0][i];                                                  // mirrored
  }
  terrarium.SetLed(LED_2, frozen || mouth[0].voiced + mouth[0].hiss + mouth[1].voiced + mouth[1].hiss > 0.3f);
  const uint32_t cpu_used = CpuNow() - cpu_t0;                              // CPU meter
  cpu_sum += cpu_used; cpu_blocks++; if (cpu_used > cpu_peak) cpu_peak = cpu_used;
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  const float block = (float)DAISY.AudioBlockSize(), block_rate = sample_rate / block;
  block_ms = 1000.0f / block_rate; hop_ms = 1000.0f * (float)HOP / sample_rate; bin_hz = sample_rate / (float)FFT_SIZE;
  terrarium.Init();
  StartHardwareRandom();
#ifdef FPU_FPDSCR_FZ_Msk
  FPU->FPDSCR |= FPU_FPDSCR_FZ_Msk;                  // flush tiny numbers to zero in the audio interrupt
  __set_FPSCR(__get_FPSCR() | FPU_FPDSCR_FZ_Msk);
#endif
  param_c = CoefFromMs(PARAM_GLIDE_MS, block_rate); switch_c = CoefFromMs(SWITCH_FADE_MS, block_rate);
  possess_in_c = CoefFromMs(POSSESS_IN_MS, block_rate); possess_out_c = CoefFromMs(POSSESS_OUT_MS, block_rate);
  duck_att = CoefFromMs(DUCK_ATTACK_MS, block_rate); duck_rel = CoefFromMs(DUCK_RELEASE_MS, block_rate);
  noon_gain = DbToGain(VOICE_AT_NOON_DB); full_gain = DbToGain(VOICE_FULL_DB); makeup = DbToGain(MAKEUP_DB);
  possess_boost = DbToGain(POSSESS_BOOST_DB); possess_dry = DbToGain(POSSESS_DRY_DB);
  duck_floor = DbToGain(-DUCK_DB); hiss_power = DbToPower(RADIO_HISS_DB);
  in_cond.Init(INPUT_TRIM_DB, INPUT_LOWCUT_HZ, INPUT_HICUT_HZ);
  out_cond.Init(POST_TRIM_DB, OUTPUT_LOWCUT_HZ, OUTPUT_HICUT_HZ);
  gate.Init(); heat_boost.Init(); spectral.Init((int)block); held.Init(); mouth[0].Init(); mouth[1].Init(); radio.Init(); throat.Init(); twoway.Init(); limiter.Init();
  wet_lowcut.Pass(true, WET_LOWCUT_HZ);
  contact_k = KnobScaled(K_CONTACT); level_k = KnobScaled(K_LEVEL); linger_k = KnobScaled(K_LINGER);
  voice_k = KnobScaled(K_VOICE); throat_k = KnobScaled(K_THROAT); mix_k = KnobScaled(K_MIX);
  level_g = LevelTarget(level_k); dry_g = DryTarget(mix_k); wet_g = WetTarget(mix_k) * makeup;
  held.SetLinger(LingerTarget(linger_k));
  if (CPU_PRINT) Serial.begin(115200);
#ifdef DWT
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  heat.Poll();
  CheckHardwareRandom();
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
