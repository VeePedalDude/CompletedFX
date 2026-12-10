// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// COCHLEA v1.14 - critical Hopf bank halo, bowed swell, smeared delay, feedback
// PedalPCB Terrarium (Daisy Seed). Arduino IDE + DaisyDuino. Single file: no
// extra headers needed (TerrariumDuino.h is pasted in below).
//
// Build setting: Tools > Optimize > "Faster (-O2)". The default "Smallest (-Os)"
// measured ~13% slower on the oscillator bank.
//
// WHAT IT IS
//   A bank of 61 resonators, one per semitone from E2 to E7, each poised at the
//   edge of oscillation the way the hair cells in your inner ear are. Below the
//   edge they ring like sympathetic strings; at the edge quiet notes bloom nearly
//   as big as loud ones; past it they sing on their own. Only the partials of the
//   note you just played are allowed to sustain - the halo is made of what you play.
//
// CONTROLS
//   KNOB_1 (A1)  EDGE      CCW = 0.1 s ring, up to ~15 s just before noon.
//                          Noon = the edge (endless bloom). CW = past it: your
//                          last note keeps singing, louder toward max.
//   KNOB_2 (A2)  PARTIALS  CCW = strongest partial only (pure), CW = every
//                          partial within 20 dB (full harmonic halo).
//   KNOB_3 (A3)  BOW       Swell shape, locked to your tempo (median of your last
//                          4 pick gaps). CCW = reverse: each note crescendos
//                          across the gap. ~10 o'clock = full at 40% of the gap,
//                          then held. Past that = staccato, down to 35% of the gap.
//                          Harder picks bow faster, softer ones slower. Held notes
//                          are levelled (up to +15 dB); the pick attack is removed.
//                          Also sets how fast FEEDBACK blooms (0.8 s .. 0.05 s).
//   KNOB_4 (A4)  BRIGHT    Halo tilt, dark <-> bright (+/-6 dB per octave). The
//                          halo keeps its level while you turn it.
//   KNOB_5 (A5)  SENSE     How hard you must pick to restart the swell.
//                          CCW = firm picks only, CW = every touch.
//   KNOB_6 (A6)  LEVEL     Output. Unity at noon, +12 dB at max.
//   SWITCH_4 (D7)  SWELL > DRY    swell the dry guitar
//   SWITCH_3 (D8)  SWELL > HALO   swell the halo (it closes and blooms back)
//                                  both OFF = no swell. Best with BOTH on.
//   SWITCH_2 (D9) / SWITCH_1 (D10)  FEEDBACK (FreqOut style):
//       D9 only = fundamental, D10 only = octave, both = natural (octave, then
//       after 1.5 s held it leaps to the 12th), neither = off. It grows out of
//       your note, follows your pitch and bends, settles ~4 dB over the mix,
//       follows the dry swell, and never enters the halo or the delay. Mute the
//       strings to stop it; otherwise it outlives the string by ~4 s, then fades.
//   FOOTSWITCH_1 (D25)  BYPASS   tap = toggle, hold > 0.5 s = momentary.
//   FOOTSWITCH_2 (D26)  tap = FREEZE on/off (halo becomes a drone at the level
//                       you heard; BRIGHT still reshapes it; LED_2 blinks).
//                       hold = INFINITE while held: the delay's feedback rises to
//                       99.5% with a drifting colour delay in the loop.
//   LED_1 (D22)  effect on        LED_2 (D23)  halo sounding / slow blink = FREEZE
//   Always on: bank from E4 up (HIGH), tempo-locked smeared delay.
//
// SIGNAL FLOW (one sample)
//   in -> [1 InputCompressor] -> [2 Pre-shaper] -> [3 Hopf bank = halo]
//      -> [4 Swell (dry + halo)] -> [5 Feedback voice] -> [6 Bow tilt on halo]
//      -> [7 Smeared delay] -> [8 Output expander (dry + delay)]
//      -> + halo + feedback -> [9 Level + safety knee] -> [10 Bypass] -> out
//   loop() listens to your raw guitar: pick detection (tempo, strength, swell
//   shape), which partials sustain, which note FEEDBACK locks to, level match.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each says what it does, its unit and a
//   safe range. Times are ms unless the name ends in _S (seconds).
// =============================================================================
#include "DaisyDuino.h"
#include <atomic>

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- 1 InputCompressor (evens out your picking for the swell and the halo) --------
const float CMP_THRESH_DB    = -36.0f;   // dBFS. Safe -48..-20
const float CMP_RATIO        = 2.5f;     // x:1. Safe 1..6
const float CMP_MAKEUP_DB    = 7.5f;     // dB, unity at a typical playing level. Safe 0..15
const float CMP_ATTACK_MS    = 10.0f;    // ms. Safe 2..30
const float CMP_RELEASE_MS   = 150.0f;   // ms. Safe 50..500
const float CMP_GLIDE_MS     = 1.0f;     // ms, gain smoothing

// --- 2 Sympathetic pre-shaper (harmonics land on pitches already ringing) ----
const float SH_DRIVE         = 4.0f;     // x, resting drive. Safe 1..8
const float SH_BLOOM         = 4.0f;     // x, extra drive at full halo bloom. Safe 0..8
const float SH_HALO_PUSH     = 0.12f;    // how hard the halo pushes the curve. Safe 0..0.3
const float SH_HALO_ENV_MS   = 50.0f;    // ms, halo envelope follower
const float SH_HALO_PEAK_MS  = 2000.0f;  // ms, memory of the halo's peak

// --- 3 Hopf bank (the halo) ---------------------------------------------------
const int   BANK_N           = 61;       // oscillators, one per semitone (fixed: E2..E7)
const int   BANK_MIDI_LOW    = 40;       // MIDI note of oscillator 0 (E2)
const int   BANK_FIRST_SOUND = 24;       // HIGH: oscillators below this (E4) are silent
const float DRIVE_WIDTH      = 0.015f;   // drive resonator width, fraction of f (+/-26 cents). Safe 0.005..0.04
const float DRIVE_GAIN_DB    = 12.0f;    // dB into the bank. Safe 6..18
const float EDGE_MU_MAX      = 0.02f;    // EDGE CW: how far past the edge. Safe 0.005..0.05
const float RING_MIN_S       = 0.1f;     // s, EDGE CCW ring time
const float RING_MAX_S       = 20.0f;    // s, ring time just below the edge
const float RING_OTHER_S     = 0.3f;     // s, ring time of oscillators your note didn't select
const float EDGE_DETENT      = 0.04f;    // knob span around noon that reads as exactly the edge
const float HALO_LEVEL       = 0.9f;     // fixed halo level (old HALO knob position). Safe 0.5..1
const float TILT_RANGE_DB    = 12.0f;    // dB, BRIGHT span (+/- half). Safe 6..24
const float PARTIALS_MIN_DB  = 1.0f;     // dB window at PARTIALS CCW (strongest only)
const float PARTIALS_MAX_DB  = 20.0f;    // dB window at PARTIALS CW
const int   AMP_EVERY        = 8;        // samples between amplitude-limit refreshes (power of 2)
// bank-drive gate, keyed by your raw guitar: idle hiss and hum never feed the bank
const float DRIVE_GATE_DB    = -58.0f;   // dBFS, below this you are not playing. Safe -70..-45
const float DRIVE_GATE_SLOPE = 5.0f;     // dB of cut per dB under the gate (1:6 expander)
const float DRIVE_GATE_ATTACK_MS  = 10.0f;
const float DRIVE_GATE_RELEASE_MS = 60.0f;
const float DRIVE_GATE_GLIDE_MS   = 2.0f;

// --- Touch (each pick vs your recent picks) -------------------------------------
const float TOUCH_PARTIALS   = 0.5f;     // dB of partial window per dB harder pick
const float TOUCH_RING       = 0.5f;     // ring x2^TOUCH_RING per 6 dB harder pick

// --- 4 Swell (slow gear) -------------------------------------------------------
constexpr float LOOKAHEAD_MS = 16.0f;    // ms the swelled paths run late (covers pick detection)
constexpr float CUT_MS       = 2.0f;     // ms fade of the old note at a new pick
const float RISE_SLOW_S      = 1.5f;     // s, BOW staccato rise at the slow end
const float RISE_FAST_S      = 0.025f;   // s, BOW CW rise
const float DUTY_MIN         = 0.35f;    // BOW CW: note lasts 35% of your pick gap
const float LEGATO_BOW       = 0.4f;     // BOW below this = legato (no suck-out)
const float REVERSE_FRAC     = 1.0f;     // BOW CCW: rise spans the whole gap
const float ARRIVE_FRAC      = 0.4f;     // BOW at LEGATO_BOW: full at 40% of the gap
const float LEVELLER_MAX     = 5.6f;     // x, sustain leveller ceiling (+15 dB). Safe 1..8
const float LEVELLER_GATE    = 0.0316f;  // stop levelling below -30 dB re the note
const float LEVELLER_ENV_MS  = 10.0f;
const float LEVELLER_GLIDE_MS = 20.0f;
const float ROUTE_FADE_MS    = 10.0f;    // ms, D7/D8 crossfades (no click mid-note)
const float SENSE_FIRM_DB    = -35.0f;   // dBFS a pick must reach at SENSE CCW
const float SENSE_LIGHT_DB   = -65.0f;   // dBFS at SENSE CW
const float SWELL_DEFAULT_GAP_S = 0.4f;  // s, assumed pick gap before you've played two notes

// --- 5 Feedback voice (D9/D10) -------------------------------------------------
const float FB_GROW_S        = 0.05f;    // s, growth time constant past the edge
const float FB_OVER          = 1.75f;    // x the mix level it settles at (~+4 dB)
const float FB_DRIVE         = 0.5f;     // how hard your note pulls the voice into lock
const float FB_ONSET_SLOW_S  = 0.8f;     // s, bloom at BOW CCW
const float FB_ONSET_FAST_S  = 0.05f;    // s, bloom at BOW CW (0.2 s at noon)
const float FB_NATURAL_HOLD_S = 1.5f;    // s, NATURAL: octave held this long, then the 12th
const float FB_LEAP_ONSET_S  = 0.3f;     // s, bloom of the 12th after the leap
const float FB_MUTE_DB       = 10.0f;    // dB drop within ~10 ms = you muted -> dies
const float FB_FLOOR_DB      = -66.0f;   // dBFS, string gone below this ...
const float FB_HOLD_S        = 4.0f;     // s ... then the voice carries on this long, then fades
const float FB_GRAB_DB       = -62.0f;   // dBFS, a mode switch grabs a ringing note above this
const float FB_TRACK_DB      = 35.0f;    // dB, pitch tracking holds once your note is this far under its peak
const float FB_RISE_MIN      = 0.25f;    // a partial must gain >= 25% of the pick's largest gain
const float FB_RETUNE_MS     = 4.0f;     // ms fade before retargeting to a new note
const float FB_LEAP_MS       = 14.0f;    // ms dip before the leap to the 12th
const float FB_MUTE_MS       = 10.0f;    // ms decay constant when muted (~0.1 s to silence)
const float FB_FADE_MS       = 420.0f;   // ms decay constant when the string is gone (~2 s)
const float FB_PITCH_GLIDE_MS = 3.0f;    // ms, pitch follow
const float FB_ENV_MS        = 20.0f;    // ms, the voice's own level follower
const float FB_GAIN_GLIDE_MS = 10.0f;

// --- 6 Bow pressure (halo opens as a swelled note rises) ------------------------
const float BP_DRIVE_MIN     = 0.35f;    // shaper drive at the start of a swell (x normal)
const float BP_SPLIT_HZ      = 250.0f;   // Hz, tilt pivot
const float BP_HIGH_CUT      = 0.95f;    // highs down 26 dB at the start of a swell
const float BP_LOW_LIFT      = 0.4f;     // lows up 2.9 dB (level stays about steady)
const float BP_GLIDE_MS      = 30.0f;

// --- 7 Smeared delay (time = your pick tempo) -----------------------------------
const float DLY_MIN_MS       = 100.0f;   // ms, shortest period
constexpr float DLY_MAX_MS   = 1500.0f;  // ms, longest period
const float DLY_START_MS     = 375.0f;   // ms, period at power-up
const float DLY_TAP[4]       = { 0.78f, 0.91f, 1.04f, 1.17f };   // taps x period (40% smear)
const float DLY_FB           = 0.75f;    // feedback. Safe 0..0.85
const float DLY_FB_INF       = 0.995f;   // INFINITE feedback (keep < 1)
const float DLY_MIX          = 0.7f;     // wash level
const float DLY_TONE_HZ      = 3000.0f;  // Hz, repeats darken each pass
const float DLY_TONE_INF_OPEN = 0.5f;    // how much the tone opens in INFINITE
constexpr float DLY_XFADE_MS = 30.0f;    // ms, tempo change crossfade
const float DLY_DC_HZ        = 10.0f;    // Hz, DC blocker in the loop
const float DLY_LIMIT        = 1.5f;     // soft limiter in the loop (acts above ~0.3)
const float DLY_SEND_FADE_MS = 10.0f;
const float DLY_INF_FADE_MS  = 50.0f;    // ms into / out of INFINITE
const int   AP_N             = 7;        // allpass diffusers: first AP_IN on the input,
const int   AP_IN            = 3;        // the rest inside the feedback loop
const int   AP_LEN[AP_N]     = { 887, 1693, 2687, 2903, 4127, 5153, 6311 };   // samples (18-131 ms)
const float AP_G             = 0.7f;     // diffusion. Safe 0.5..0.75
const float COL_MS           = 17.0f;    // ms, INFINITE colour delay
const float COL_DEPTH_MS     = 4.0f;     // ms drift
const float COL_RATE_HZ      = 0.5f;     // Hz
const float COL_G            = 0.5f;     // colour allpass coefficient
const float DUCK_DEPTH       = 0.75f;    // wash ducks 12 dB at the peak of a swelled note
const float DUCK_GLIDE_MS    = 10.0f;
const float WASH_INTO_HALO   = 0.25f;    // the wash feeds your notes' partials (one way)
const float WASH_GATE_DB     = -55.0f;   // dBFS, only while the wash holds real echoes
const float WASH_GATE_ATTACK_MS  = 20.0f;
const float WASH_GATE_RELEASE_MS = 50.0f;

// --- 8 Output expander (dry + delay; the halo keeps its own dynamics) ------------
const float EXP_BELOW_DB     = 24.0f;    // dB under your playing level where it starts
const float EXP_RATIO        = 2.0f;     // 1:2 downward
const float EXP_ATTACK_MS    = 5.0f;
const float EXP_RELEASE_MS   = 50.0f;
const float EXP_PROGRAM_MS   = 2000.0f;  // ms, how fast "your playing level" follows you
const float EXP_GLIDE_MS     = 4.0f;

// --- 9 Output -------------------------------------------------------------------
const float LEVEL_MAX        = 4.0f;     // x at LEVEL max (+12 dB); unity at noon
const float LEVEL_GLIDE_MS   = 20.0f;
const float SAFETY_KNEE      = 0.9f;     // soft knee above this (never clips hard)

// --- Pick detection / level match (loop) -----------------------------------------
const float ONSET_FLOOR_DB   = -55.0f;   // dBFS, quieter onsets are ignored
const float ONSET_RISE_DB    = 3.0f;     // a pick = edge energy this far over the last 21 ms
const float ONSET_HPF_HZ     = 20.0f;
const float ONSET_REFRACT_MS = 80.0f;    // ms, minimum gap between picks
const float PARTIAL_LATCH_MS = 120.0f;   // ms after a pick before its partials are chosen
const float TEMPO_MAX_GAP_S  = 2.5f;     // s, longer gaps don't count toward tempo
const float MATCH_DOWN_MS    = 150.0f;   // ms, halo level pull-down on overshoot
const float MATCH_UP_MS      = 1500.0f;  // ms, halo level rise
const float METER_MS         = 300.0f;   // ms, level meters for matching and the LED
const float BYPASS_HOLD_MS   = 500.0f;   // ms, FOOTSWITCH_1 held longer = momentary
const float FS2_HOLD_MS      = 300.0f;   // ms, FOOTSWITCH_2 held longer = INFINITE

// =============================================================================
// TERRARIUM CONTROLS (TerrariumDuino.h, pasted in unchanged)
// =============================================================================
// Pins (Daisy Seed), from PedalPCB's terrarium.h and its Petal pin tables:
//   KNOB_1..6     A1  A2  A3  A4  A5  A6   SWITCH_1..4  D10 D9 D8 D7 (ON = to ground)
//   FOOTSWITCH_1  D25   FOOTSWITCH_2  D26  LED_1 D22  LED_2 D23   Audio: mono.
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

// =============================================================================
// PINS: which Terrarium control does what
// =============================================================================
const int K_EDGE = KNOB_1, K_PARTIALS = KNOB_2, K_BOW = KNOB_3;
const int K_BRIGHT = KNOB_4, K_SENSE = KNOB_5, K_LEVEL = KNOB_6;
const int S_SWELL_DRY = SWITCH_4, S_SWELL_HALO = SWITCH_3;   // D7, D8
const int S_FB_FUND = SWITCH_2, S_FB_OCT = SWITCH_1;         // D9, D10
const int L_HALO = LED_2;

// =============================================================================
// SHARED HELPERS + DERIVED SIZES
// =============================================================================
constexpr float SR = 48000.0f;                               // sample rate (fixed: AUDIO_SR_48K)
const float TWOPI = 6.2831853f;
const int   LOOKAHEAD_N = (int)(LOOKAHEAD_MS * 0.001f * SR);     // 768
const int   CUT_N       = (int)(CUT_MS * 0.001f * SR);           // 96
const int   DLY_XFADE_N = (int)(DLY_XFADE_MS * 0.001f * SR);     // 1440
const uint32_t DLY_LEN  = (uint32_t)(DLY_MAX_MS * 0.001f * SR * 1.17f) + 8;   // longest tap fits
const int   AP_TOTAL    = 887 + 1693 + 2687 + 2903 + 4127 + 5153 + 6311;
const int   COL_LEN     = 2048;                          // > (COL_MS + COL_DEPTH_MS) in samples
const uint32_t RING_LEN = 4096;                          // input ring for pick detection
const uint32_t HOP      = 256;                           // samples per analysis hop

static inline float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float DbToGain(float db) { return powf(10.0f, db / 20.0f); }
static inline float PowerDb(float p, float floor) { return 10.0f * log10f(p + floor); }
// time in ms -> one-pole smoothing coefficient per sample
static inline float CoefMs(float ms) { return 1.0f / (ms * 0.001f * SR); }
// time constant in ms -> per-sample multiplier for an exponential decay
static inline float DecayMs(float ms) { return expf(-1.0f / (ms * 0.001f * SR)); }
// one-pole lowpass coefficient for a cutoff in Hz
static inline float CoefHz(float hz) { return 1.0f - expf(-TWOPI * hz / SR); }
// rational tanh, exact limit +/-1
static inline float Squash(float x) {
  if (x > 3.0f) return 1.0f;
  if (x < -3.0f) return -1.0f;
  const float x2 = x * x;
  return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}
// follow a power envelope: fast when rising, slow when falling
static inline void Follow(float &env, float p, float up, float down) { env += (p - env) * (p > env ? up : down); }
// glide toward a target and land exactly (no denormals)
static inline void Glide(float &v, float target, float c) {
  v += (target - v) * c;
  if (fabsf(target - v) < 1e-5f) v = target;
}

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
Terrarium terrarium;
DaisyHardware hw;

// ---- loop -> callback hand-off -------------------------------------------------
// Bank tuning and per-oscillator controls are double buffered: loop() fills the
// spare copy, then flips the index. The callback reads one copy per block.
struct BankTune {        // per oscillator: rotation, drive resonator (full and 1/4 rate)
  float rotC[BANK_N], rotS[BANK_N], w[BANK_N], unit[BANK_N];
  float drvC[BANK_N], drvS[BANK_N], drvG[BANK_N];
  float drv4C[BANK_N], drv4S[BANK_N], drv4G[BANK_N];
};
struct BankCtl {         // per oscillator: output weight, edge (mu), wash forcing
  float weight[BANK_N], mu[BANK_N], wash[BANK_N];
  float wetScale;
};
BankTune tuneBuf[2];
BankCtl  ctlBuf[2];
std::atomic<int> tuneIdx(0), ctlIdx(0);

std::atomic<float> knobLevel(1.0f);
std::atomic<bool>  routeDry(false), routeHalo(false), frozen(false), infinite(false);
std::atomic<float> dlyTarget(DLY_START_MS * 0.001f * SR);
// swell: one pick, published as a sample position plus its envelope
std::atomic<bool>     swNew(false);
std::atomic<uint32_t> swPickAt(0);
std::atomic<float>    swRiseInc(0.001f);
std::atomic<int32_t>  swHoldN(-1), swRelN(480);
// feedback: target note from loop()
std::atomic<bool>  fbNew(false), fbMute(false), fbFadeOut(false), fbNatural(false);
std::atomic<int>   fbNote(0), fbRatioNew(1);
std::atomic<float> fbLevelNew(0.1f), fbOnsetInc(0.001f);

// ---- callback -> loop ----------------------------------------------------------
float inRing[RING_LEN];
std::atomic<uint32_t> inCount(0);            // samples written to inRing so far
std::atomic<float> meterIn(0.0f), meterHalo(0.0f);   // ~300 ms mean squares

// The bank's state is read by loop() too (note detection, freeze level).
float oscRe[BANK_N], oscIm[BANK_N];          // Hopf oscillators (the halo)
float drvRe[BANK_N], drvIm[BANK_N];          // narrow drive resonators in front of them

// ---- 1 InputCompressor --------------------------------------------------------------
struct InputCompressor {
  float env = 0.0f, target = 1.0f, gain = 1.0f;
  float att, rel, glide;
  void Init() { att = CoefMs(CMP_ATTACK_MS); rel = CoefMs(CMP_RELEASE_MS); glide = CoefMs(CMP_GLIDE_MS); }
  void Block() {
    const float over = PowerDb(env, 1e-12f) - CMP_THRESH_DB;
    target = DbToGain((over > 0.0f ? -over * (1.0f - 1.0f / CMP_RATIO) : 0.0f) + CMP_MAKEUP_DB);
  }
  float Process(float x) {
    Follow(env, x * x, att, rel);
    gain += (target - gain) * glide;
    return x * gain;
  }
};

// ---- 3a Bank-drive gate (keyed by your raw guitar) -------------------------------
struct DriveGate {
  float env = 0.0f, target = 0.0f, gain = 0.0f;
  float att, rel, glide;
  void Init() { att = CoefMs(DRIVE_GATE_ATTACK_MS); rel = CoefMs(DRIVE_GATE_RELEASE_MS); glide = CoefMs(DRIVE_GATE_GLIDE_MS); }
  void Block() {
    const float l = PowerDb(env, 1e-14f);
    target = l >= DRIVE_GATE_DB ? 1.0f : DbToGain(Clamp((l - DRIVE_GATE_DB) * DRIVE_GATE_SLOPE, -80.0f, 0.0f));
  }
  bool Playing() const { return target >= 1.0f; }
  void Process(float raw) {
    Follow(env, raw * raw, att, rel);
    gain += (target - gain) * glide;
  }
};

// ---- 2 Sympathetic pre-shaper ------------------------------------------------------
// soft tanh whose drive follows the halo's bloom; the halo pushes the curve but its
// own linear part is taken back out (no halo -> bank -> halo loop)
struct PreShaper {
  float env = 0.0f, peak = 1e-6f, prevHalo = 0.0f;
  float envC, peakDecay;
  void Init() { envC = CoefMs(SH_HALO_ENV_MS); peakDecay = 1.0f - CoefMs(SH_HALO_PEAK_MS); }
  float Process(float x, float routeAmt, float swellGain) {
    env += (fabsf(prevHalo) - env) * envC;
    peak = env > peak ? env : peak * peakDecay;
    const float bloom = env / (peak + 1e-9f);                         // 0..1
    const float bowPressure = 1.0f - routeAmt * (1.0f - BP_DRIVE_MIN) * (1.0f - swellGain);
    const float drive = (SH_DRIVE + SH_BLOOM * bloom) * bowPressure;
    const float push = SH_HALO_PUSH * prevHalo;
    return Squash(drive * (x + push)) / drive - push;
  }
};

// ---- 3 Hopf bank --------------------------------------------------------------------
//   dz/dt = w*(mu + i)*z - w*|z|^2*z + w*drive, one z per semitone
struct HopfBank {
  float weight[BANK_N], dWeight[BANK_N];    // output weights, ramped over a block
  float ampK[BANK_N];                       // amplitude limit, refreshed every AMP_EVERY samples
  float edge[BANK_N];                       // 1 + w*mu, per block
  float holdAmp[BANK_N];                    // FREEZE: amplitudes captured at the press
  float lowAcc = 0.0f;                      // low drive resonators run at 1/4 rate
  int   lowCnt = 0;
  bool  ramp = false, wasFrozen = false, lowUpdate = false;
  const BankTune *T; const BankCtl *C;

  void Block(const BankTune &t, const BankCtl &c, bool hold, size_t size) {
    T = &t; C = &c;
    if (hold && !wasFrozen)                  // freeze exactly this moment
      for (int k = 0; k < BANK_N; k++) { holdAmp[k] = sqrtf(oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k]); drvRe[k] = drvIm[k] = 0.0f; }
    wasFrozen = hold;
    ramp = false;
    for (int k = 0; k < BANK_N; k++) {
      dWeight[k] = (C->weight[k] - weight[k]) / (float)size;
      if (k >= BANK_FIRST_SOUND && dWeight[k] != 0.0f) ramp = true;
      edge[k] = 1.0f + T->w[k] * C->mu[k];
    }
    for (int k = 0; k < BANK_FIRST_SOUND; k++) oscRe[k] = oscIm[k] = 0.0f;   // HIGH: silent (their drive resonators still listen)
  }
  void BlockEnd(bool hold) {
    for (int k = 0; k < BANK_N; k++) {
      if (hold) {                            // no rounding creep, however long
        const float m = sqrtf(oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k]);
        if (m > 0.0f) { const float g = holdAmp[k] / m; oscRe[k] *= g; oscIm[k] *= g; }
      }
      weight[k] = C->weight[k];              // land exactly
      if (oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k] < 1e-24f) oscRe[k] = oscIm[k] = 0.0f;   // no denormals
      if (drvRe[k] * drvRe[k] + drvIm[k] * drvIm[k] < 1e-24f) drvRe[k] = drvIm[k] = 0.0f;
    }
  }
  // drive = your guitar (always, even in FREEZE: note detection), wash = echoes forced
  // into your notes' partials, input = 0 in FREEZE
  float Process(size_t n, float drive, float wash, float input, bool hold) {
    if ((n & (AMP_EVERY - 1)) == 0) {        // semi-implicit cubic term, stable at any amplitude
      for (int k = BANK_FIRST_SOUND; k < BANK_N; k++)
        ampK[k] = hold ? T->unit[k] : edge[k] / (1.0f + T->w[k] * (oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k]));
    }
    // low notes' drive resonators only DETECT, and sit far below 6 kHz: 4-sample
    // average (no fold-back), then one update of the same resonator at 12 kHz
    lowAcc += drive;
    lowUpdate = ++lowCnt >= 4;
    if (lowUpdate) {
      const float xl = 0.25f * lowAcc; lowAcc = 0.0f; lowCnt = 0;
      for (int k = 0; k < BANK_FIRST_SOUND; k++) {
        const float ur = drvRe[k] * T->drv4C[k] - drvIm[k] * T->drv4S[k] + T->drv4G[k] * xl;
        drvIm[k] = drvRe[k] * T->drv4S[k] + drvIm[k] * T->drv4C[k];
        drvRe[k] = ur;
      }
    }
    float wet = 0.0f;
    for (int k = BANK_FIRST_SOUND; k < BANK_N; k++) {
      // narrow passive resonator in front of the active oscillator (basilar membrane)
      const float ur = drvRe[k] * T->drvC[k] - drvIm[k] * T->drvS[k] + T->drvG[k] * drive;
      const float ui = drvRe[k] * T->drvS[k] + drvIm[k] * T->drvC[k];
      drvRe[k] = ur; drvIm[k] = ui;
      const float zr = oscRe[k], zi = oscIm[k], a = ampK[k], w = T->w[k];
      const float nr = (zr * T->rotC[k] - zi * T->rotS[k]) * a + w * input * (ur + C->wash[k] * wash);
      oscIm[k] = (zr * T->rotS[k] + zi * T->rotC[k]) * a + w * input * ui;
      oscRe[k] = nr;
      if (ramp) weight[k] += dWeight[k];
      wet += weight[k] * nr;
    }
    return wet;
  }
};

// ---- 4 Swell: look-ahead line, bow envelope, sustain leveller, routing ---------------
enum { SW_IDLE, SW_CUT, SW_RISE, SW_HOLD, SW_REL, SW_OFF };
struct Swell {
  float line[LOOKAHEAD_N];                  // input, LOOKAHEAD_N behind
  int   pos = 0;
  bool  pending = false;                    // a pick is waiting to reach the output
  uint32_t pickAt = 0;
  float pInc = 0.001f; int32_t pHold = -1, pRel = 480;   // the pending note's envelope
  int   state = SW_IDLE;
  float phase = 1.0f, from = 0.0f, gain = 1.0f, inc = 0.001f;
  int32_t cnt = 0, holdN = -1, relN = 480;
  float levEnv = 0.0f, levRef = 0.0f, levGain = 1.0f;     // sustain leveller
  float toDry = 0.0f, toHalo = 0.0f;                       // routing crossfades 0..1
  float levC, levGlide, routeC;
  void Init() { levC = CoefMs(LEVELLER_ENV_MS); levGlide = CoefMs(LEVELLER_GLIDE_MS); routeC = CoefMs(ROUTE_FADE_MS); }
  float Delayed() const { return line[pos]; }
  void Pick(uint32_t at, float riseInc, int32_t hold, int32_t rel) { pickAt = at; pInc = riseInc; pHold = hold; pRel = rel; pending = true; }
  // outPos = absolute sample position now reaching the output of the look-ahead line
  void Process(float x, float delayed, uint32_t outPos, bool dryOn, bool haloOn) {
    if (pending && (int32_t)(outPos - (pickAt - CUT_N)) >= 0) {   // close just before the pick arrives
      pending = false; from = gain; cnt = CUT_N; state = SW_CUT;
      inc = pInc; holdN = pHold; relN = pRel;
    }
    // cut the old note -> rise -> hold -> suck out -> silence
    switch (state) {
      case SW_CUT:  gain = from * (float)(--cnt) / (float)CUT_N;
                    if (cnt <= 0) { state = SW_RISE; phase = 0.0f; } break;
      case SW_RISE: phase += inc;
                    if (phase >= 1.0f) { phase = 1.0f; state = SW_HOLD; cnt = holdN; levRef = levEnv; }
                    gain = phase * phase * phase; break;            // accelerating rise (reverse-like)
      case SW_HOLD: gain = 1.0f;
                    if (cnt >= 0 && --cnt <= 0) { state = SW_REL; cnt = relN; from = gain; } break;
      case SW_REL:  { const float q = (float)(--cnt) / (float)relN; gain = from * q * q;   // quick suck-out
                      if (cnt <= 0) { state = SW_OFF; gain = 0.0f; } } break;
      case SW_OFF:  gain = 0.0f; break;
      default:      gain = 1.0f; break;
    }
    // while held, even out the guitar's decay (bowed-string sustain)
    levEnv += (fabsf(delayed) - levEnv) * levC;
    float levT = 1.0f;
    if ((state == SW_HOLD || state == SW_REL) && levEnv > LEVELLER_GATE * levRef && levEnv > 1e-6f)
      levT = Clamp(levRef / levEnv, 1.0f, LEVELLER_MAX);
    levGain += (levT - levGain) * levGlide;
    line[pos] = x; if (++pos >= LOOKAHEAD_N) pos = 0;
    Glide(toDry, dryOn ? 1.0f : 0.0f, routeC);
    Glide(toHalo, haloOn ? 1.0f : 0.0f, routeC);
  }
  float Dry(float x, float delayed) const { return (1.0f - toDry) * x + toDry * delayed * gain * levGain; }
  float DryGain() const { return (1.0f - toDry) + toDry * gain; }
  float HaloGain() const { return (1.0f - toHalo) + toHalo * gain; }
};

// ---- 5 Feedback voice: a Hopf oscillator past the edge, locked to your note --------
enum { FB_OFF, FB_RETUNE, FB_ONSET, FB_FULL, FB_LEAP, FB_DYING };
struct FeedbackVoice {
  int   state = FB_OFF, note = 0, ratio = 1, track = 0;   // track = drive resonator followed
  bool  natural = false, pendingNew = false;
  float level = 0.1f, onsetInc = 0.001f, onset = 0.0f, gate = 0.0f, gain = 0.0f;
  float f = 220.0f, w = 0.03f, rc = 1.0f, rs = 0.0f, pc = 0.0f, ps = 0.0f, pg = 0.0f, mu = 0.0f;
  float zr = 0.0f, zi = 0.0f, ur = 0.0f, ui = 0.0f, amp = 1.0f;
  float qr = 0.0f, qi = 0.0f, prevR = 0.0f, prevI = 0.0f;   // pitch: sum of u[n]*conj(u[n-1])
  float dieK = 0.998f, env = 1e-3f, peakE = 0.0f;
  uint32_t held = 0;
  float retuneK, leapK, muteK, fadeK, pitchC, envC, gainC;
  void Init() {
    retuneK = DecayMs(FB_RETUNE_MS); leapK = DecayMs(FB_LEAP_MS);
    muteK = DecayMs(FB_MUTE_MS); fadeK = DecayMs(FB_FADE_MS);
    pitchC = Clamp(1.0f / FB_PITCH_GLIDE_MS, 0.0f, 1.0f);    // per 1 ms block
    envC = CoefMs(FB_ENV_MS); gainC = CoefMs(FB_GAIN_GLIDE_MS);
  }
  void Block() {
    if (fbNew.exchange(false)) { pendingNew = true; state = FB_RETUNE; }
    if (fbMute.exchange(false) && state != FB_OFF) { state = FB_DYING; pendingNew = false; dieK = muteK; }
    if (fbFadeOut.exchange(false) && state != FB_OFF && state != FB_DYING) { state = FB_DYING; pendingNew = false; dieK = fadeK; }
    if (state == FB_OFF) return;
    // follow YOUR pitch: the strongest drive resonator around the note, its measured rotation
    const float ue = drvRe[track] * drvRe[track] + drvIm[track] * drvIm[track];
    if (ue > peakE) peakE = ue;
    const bool trackable = ue > peakE * powf(10.0f, -FB_TRACK_DB / 10.0f);
    if (qr * qr + qi * qi > 1e-30f && trackable) {
      const float hz = atan2f(qi, qr) * SR / TWOPI / (track < BANK_FIRST_SOUND ? 4.0f : 1.0f);   // low resonators turn 4x per update
      if (hz > 30.0f && hz < 5000.0f) f += ((float)ratio * hz - f) * pitchC;
    }
    qr = qi = 0.0f;
    int best = track; float bestE = -1.0f;
    for (int k = note - 2; k <= note + 2; k++) {
      if (k < 0 || k >= BANK_N) continue;
      const float e = drvRe[k] * drvRe[k] + drvIm[k] * drvIm[k];
      if (e > bestE) { bestE = e; best = k; }
    }
    if (best != track && trackable) { track = best; prevR = drvRe[best]; prevI = drvIm[best]; }
    w = TWOPI * f / SR;
    rc = cosf(w); rs = sinf(w);
    const float r = 1.0f - DRIVE_WIDTH * w;
    pc = r * rc; ps = r * rs; pg = 1.0f - r;
    mu = 1.0f / (w * SR * FB_GROW_S);                               // same growth time at any pitch
  }
  float Process(size_t n, float x, bool lowUpdate) {
    if (state == FB_OFF) return 0.0f;
    if (track >= BANK_FIRST_SOUND || lowUpdate) {                   // pitch accumulator (low resonators: per update)
      const float a = drvRe[track], b = drvIm[track];
      qr += a * prevR + b * prevI; qi += b * prevR - a * prevI; prevR = a; prevI = b;
    }
    const float vr = ur * pc - ui * ps + pg * x;                    // the voice's own narrow drive
    ui = ur * ps + ui * pc; ur = vr;
    if ((n & (AMP_EVERY - 1)) == 0) amp = (1.0f + w * mu) / (1.0f + w * (zr * zr + zi * zi));
    const float nr = (zr * rc - zi * rs) * amp + w * ur * FB_DRIVE;
    zi = (zr * rs + zi * rc) * amp + w * ui * FB_DRIVE;
    zr = nr;
    switch (state) {
      case FB_RETUNE:                                               // fade, then the new note's feedback
        gate *= retuneK;
        if (gate < 1e-3f) {
          gate = 0.0f;
          if (!pendingNew) { state = FB_OFF; break; }
          pendingNew = false;
          note = fbNote; track = note; ratio = fbRatioNew; natural = fbNatural;
          level = fbLevelNew; onsetInc = fbOnsetInc;
          f = 440.0f * powf(2.0f, (float)(BANK_MIDI_LOW + note - 69) / 12.0f) * (float)ratio;
          zr = 1e-4f; zi = ur = ui = 0.0f; onset = 0.0f; held = 0; state = FB_ONSET;
          env = sqrtf(mu > 1e-6f ? mu : 1e-6f);
          prevR = drvRe[track]; prevI = drvIm[track]; peakE = 0.0f;
        }
        break;
      case FB_ONSET: onset += onsetInc; if (onset >= 1.0f) { onset = 1.0f; state = FB_FULL; }
                     gate = onset * onset; break;                   // blooms in
      case FB_FULL:  gate = 1.0f;
                     if (natural && ratio == 2 && ++held > (uint32_t)(FB_NATURAL_HOLD_S * SR)) state = FB_LEAP; break;
      case FB_LEAP:  gate *= leapK;                                 // natural feedback leaps: dip, then the 12th
                     if (gate < 0.02f) { ratio = 3; f *= 1.5f; zr = 1e-4f; zi = 0.0f; onset = 0.0f; onsetInc = 1.0f / (FB_LEAP_ONSET_S * SR); state = FB_ONSET; } break;
      case FB_DYING: gate *= dieK; if (gate < 1e-4f) { gate = 0.0f; state = FB_OFF; zr = zi = ur = ui = 0.0f; } break;
      default: break;
    }
    // level from the voice itself (self-oscillation or lock): settles at the target rms
    env += (sqrtf(zr * zr + zi * zi) - env) * envC;
    const float target = level * 1.414f / (env > 1e-3f ? env : 1e-3f);
    gain += (target - gain) * gainC;
    float out = gate * gain * zr;
    if (!(fabsf(out) < 1e3f)) { out = 0.0f; zr = zi = 0.0f; }       // NaN/runaway guard
    return out;
  }
};

// ---- 6 Bow pressure: tilt on the summed halo that opens as the swell rises --------
struct BowTilt {
  float lp = 0.0f, hi = 1.0f, lo = 1.0f, lpC, glide;
  void Init() { lpC = CoefHz(BP_SPLIT_HZ); glide = CoefMs(BP_GLIDE_MS); }
  float Process(float x, float dark) {                              // dark: 1 = start of a swell
    hi += ((1.0f - BP_HIGH_CUT * dark) - hi) * glide;
    lo += ((1.0f + BP_LOW_LIFT * dark) - lo) * glide;
    lp += (x - lp) * lpC;
    return lo * lp + hi * (x - lp);
  }
};

// ---- 7 Smeared delay: multi-tap, diffused every pass, INFINITE colour --------------
float DSY_SDRAM_BSS dlyBuf[DLY_LEN];
float apBuf[AP_TOTAL];                     // internal SRAM: faster than SDRAM
float colBuf[COL_LEN];
struct Taps {                              // 4 taps: integer + fraction, per period
  float period = -1.0f; uint32_t i[4]; float fr[4];
  void Set(float p) {
    period = p;
    for (int t = 0; t < 4; t++) {
      const float d = Clamp(p * DLY_TAP[t], 2.0f, (float)DLY_LEN - 2.0f);
      i[t] = (uint32_t)d; fr[t] = d - (float)i[t];
    }
  }
};
struct SmearDelay {
  uint32_t wr = 0;
  float periodA = DLY_START_MS * 0.001f * SR, periodB = 0.0f;
  int   xfade = 0;
  Taps  a, b;
  int   apPos[AP_N] = { 0 }, apOff[AP_N];
  int   colW = 0;
  float colC = 1.0f, colS = 0.0f, colRotC, colRotS, colMid, colDepth;
  float out = 0.0f, send = 0.0f, inf = 0.0f, dcX = 0.0f, dcY = 0.0f;
  float washEnv = 0.0f, washTarget = 0.0f, washGain = 0.0f;
  float toneC, sendC, infC, washAtt, washRel, washGlide, dcR;
  void Init() {
    memset(dlyBuf, 0, sizeof(dlyBuf));     // SDRAM is NOT zeroed at power-up
    memset(apBuf, 0, sizeof(apBuf));
    memset(colBuf, 0, sizeof(colBuf));
    int off = 0;
    for (int s = 0; s < AP_N; s++) { apOff[s] = off; off += AP_LEN[s]; }
    colRotC = cosf(TWOPI * COL_RATE_HZ / SR); colRotS = sinf(TWOPI * COL_RATE_HZ / SR);
    colMid = COL_MS * 0.001f * SR; colDepth = COL_DEPTH_MS * 0.001f * SR;
    toneC = CoefHz(DLY_TONE_HZ); sendC = CoefMs(DLY_SEND_FADE_MS); infC = CoefMs(DLY_INF_FADE_MS);
    washAtt = CoefMs(WASH_GATE_ATTACK_MS); washRel = CoefMs(WASH_GATE_RELEASE_MS); washGlide = CoefMs(DRIVE_GATE_GLIDE_MS);
    dcR = 1.0f - TWOPI * DLY_DC_HZ / SR;
  }
  float Allpass(int s, float x) {          // Schroeder allpass, stage s
    float &d = apBuf[apOff[s] + apPos[s]];
    const float y = -AP_G * x + d;
    d = x + AP_G * y;
    if (++apPos[s] >= AP_LEN[s]) apPos[s] = 0;
    return y;
  }
  float Read(uint32_t off, float fr) {     // off + fr samples back
    const uint32_t i1 = wr >= off ? wr - off : wr + DLY_LEN - off;
    const uint32_t i0 = i1 == 0 ? DLY_LEN - 1 : i1 - 1;
    return dlyBuf[i1] + fr * (dlyBuf[i0] - dlyBuf[i1]);
  }
  float Sum(const Taps &t) {               // equal-amplitude sum: |H| <= 1, can't run away
    const float t2 = Read(t.i[2], t.fr[2]);
    const float acc = 0.25f * (Read(t.i[0], t.fr[0]) + Read(t.i[1], t.fr[1]) + t2 + Read(t.i[3], t.fr[3]));
    return acc + inf * (t2 - acc);         // INFINITE: fade to one unity tap (diffusers still smear)
  }
  void Block(float target) {
    const float m = 1.0f / sqrtf(colC * colC + colS * colS); colC *= m; colS *= m;   // renormalise LFO
    if (a.period != periodA) a.Set(periodA);
    if (xfade == 0 && fabsf(target - periodA) > 0.03f * periodA) { periodB = target; xfade = DLY_XFADE_N; }
  }
  // the wash's level gates how much of it is forced into the halo
  float WashGate() {
    Follow(washEnv, out * out, washAtt, washRel);
    washGain += (washTarget - washGain) * washGlide;
    return washGain;
  }
  void WashBlock() {
    const float l = PowerDb(washEnv, 1e-14f);
    washTarget = l >= WASH_GATE_DB ? 1.0f : DbToGain(Clamp((l - WASH_GATE_DB) * DRIVE_GATE_SLOPE, -80.0f, 0.0f));
  }
  float Process(float x, bool infOn) {
    float tap = Sum(a);
    if (xfade > 0) {                        // tempo change: crossfade to the new taps
      if (b.period != periodB) b.Set(periodB);
      tap += (1.0f - (float)xfade / (float)DLY_XFADE_N) * (Sum(b) - tap);
      if (--xfade == 0) { periodA = periodB; a = b; }
    }
    float sm = tap;                         // SMEAR: every pass diffuses further
    for (int s = AP_IN; s < AP_N; s++) sm = Allpass(s, sm);
    // COLOUR (INFINITE): a drifting delay wired as an allpass - holds energy, adds detune
    if (inf > 0.0f) {
      const float nc = colC * colRotC - colS * colRotS; colS = colC * colRotS + colS * colRotC; colC = nc;
      float r = (float)colW - (colMid + colDepth * colS); if (r < 0.0f) r += (float)COL_LEN;
      const int i0 = (int)r; const float fr = r - (float)i0; const int i1 = i0 + 1 >= COL_LEN ? 0 : i0 + 1;
      const float y = -COL_G * sm + colBuf[i0] + fr * (colBuf[i1] - colBuf[i0]);
      colBuf[colW] = sm + COL_G * y;
      sm += inf * (y - sm);
    } else colBuf[colW] = sm;
    if (++colW >= COL_LEN) colW = 0;
    out += (sm - out) * (toneC + DLY_TONE_INF_OPEN * inf);           // repeats sit back (open in INFINITE)
    if (!(fabsf(out) < 1e3f) || fabsf(out) < 1e-20f) out = 0.0f;   // NaN / runaway / denormal guard
    send += (1.0f - send) * sendC;
    Glide(inf, infOn ? 1.0f : 0.0f, infC);
    float in = send * x;                    // first repeat already smeared
    for (int s = 0; s < AP_IN; s++) in = Allpass(s, in);
    const float dc = out - dcX + dcR * dcY; dcX = out; dcY = dc;    // DC-blocked, soft-limited feedback
    const float fb = DLY_FB + (DLY_FB_INF - DLY_FB) * inf;
    float wIn = in + Squash(DLY_LIMIT * fb * dc) / DLY_LIMIT;
    if (fabsf(wIn) < 1e-20f || !(fabsf(wIn) < 1e3f)) wIn = 0.0f;
    dlyBuf[wr] = wIn; if (++wr >= DLY_LEN) wr = 0;
    return out;
  }
};

// ---- 8 Output expander (dry + delay) ------------------------------------------------
struct OutExpander {
  float env = 0.0f, program = 1e-3f, target = 1.0f, gain = 1.0f;   // program: your playing level
  float att, rel, progC, glide;
  void Init() { att = CoefMs(EXP_ATTACK_MS); rel = CoefMs(EXP_RELEASE_MS); progC = CoefMs(EXP_PROGRAM_MS); glide = CoefMs(EXP_GLIDE_MS); }
  void Block() {
    const float l = PowerDb(env, 1e-14f), thr = PowerDb(program, 1e-14f) - EXP_BELOW_DB;
    target = l < thr ? DbToGain(Clamp((l - thr) * (EXP_RATIO - 1.0f), -40.0f, 0.0f)) : 1.0f;
  }
  float Process(float x, bool playing) {
    Follow(env, x * x, att, rel);
    if (playing) program += (env - program) * progC;              // only learns while you play
    gain += (target - gain) * glide;
    return x * gain;
  }
};

InputCompressor    compressor;
DriveGate     driveGate;
PreShaper     shaper;
HopfBank      bank;
Swell         swell;
FeedbackVoice feedback;
BowTilt       bowTilt;
SmearDelay    wash;
OutExpander   expander;
float level = 1.0f, wetScale = 0.1f, meterInS = 0.0f, meterHaloS = 0.0f, duck = 1.0f;
float levelC, wetScaleC, meterC, duckC;
const float HALO_GAIN = 4.0f * HALO_LEVEL * HALO_LEVEL;

// =============================================================================
// AUDIO (runs every block: 48 samples = 1 ms)
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
  terrarium.Process();
  const BankTune &T = tuneBuf[tuneIdx];
  const BankCtl  &C = ctlBuf[ctlIdx];
  const bool hold = frozen, infOn = infinite;
  const bool toDry = routeDry, toHalo = routeHalo, swellOn = toDry || toHalo;
  if (swNew.exchange(false) && swellOn) swell.Pick(swPickAt, swRiseInc, swHoldN, swRelN);   // picks count only while routed
  const float levelT = knobLevel;
  const float bankIn = DbToGain(DRIVE_GAIN_DB);
  const float input = hold ? 0.0f : 1.0f;                // FREEZE: nothing new reaches the oscillators
  uint32_t count = inCount;

  compressor.Block(); driveGate.Block(); wash.WashBlock(); expander.Block();   // dynamics at block rate
  feedback.Block();
  wash.Block(dlyTarget);
  bank.Block(T, C, hold, size);

  for (size_t n = 0; n < size; n++) {
    const float raw = in[0][n];
    inRing[count & (RING_LEN - 1)] = raw;
    count++;
    const float xc = compressor.Process(raw);                                         // 1
    driveGate.Process(raw);
    const float routeAmt = swell.toDry > swell.toHalo ? swell.toDry : swell.toHalo;
    const float x = shaper.Process(xc, routeAmt, swell.gain);                         // 2
    const float xLate = swell.Delayed();
    // drive resonators hear ONLY your guitar (late when the halo is swelled)
    const float drive = ((1.0f - swell.toHalo) * x + swell.toHalo * xLate) * driveGate.gain * bankIn;
    const float washIn = WASH_INTO_HALO * wash.WashGate() * wash.out * bankIn * input * 0.25f;
    float halo = bank.Process(n, drive, washIn, input, hold);                         // 3
    meterInS   += (x * x - meterInS) * meterC;
    meterHaloS += (halo * halo - meterHaloS) * meterC;
    level    += (levelT - level) * levelC;
    wetScale += (C.wetScale - wetScale) * wetScaleC;
    swell.Process(x, xLate, count - (uint32_t)LOOKAHEAD_N, toDry, toHalo);           // 4
    const float fb = feedback.Process(n, x, bank.lowUpdate) * swell.DryGain();       // 5 follows the dry swell
    const float dry = swell.Dry(x, xLate);
    halo = bowTilt.Process(halo, swell.toHalo * (1.0f - swell.gain)) * swell.HaloGain();   // 6
    const float echoes = wash.Process(dry, infOn);                                    // 7
    const float haloOut = HALO_GAIN * wetScale * halo;
    shaper.prevHalo = haloOut;                                                        //   (pushes the shaper next sample)
    duck += ((swellOn ? 1.0f - DUCK_DEPTH * swell.gain : 1.0f) - duck) * duckC;      //   wash breathes with the swell
    float mix = expander.Process(dry + DLY_MIX * echoes * duck, driveGate.Playing()); // 8
    mix += haloOut + fb;
    float e = level * mix;                                                            // 9
    if (!(fabsf(e) < 1e3f)) e = 0.0f;                                                 //   never a bad value to the DAC
    if (e > SAFETY_KNEE) e = SAFETY_KNEE + (1.0f - SAFETY_KNEE) * Squash((e - SAFETY_KNEE) * 10.0f);
    else if (e < -SAFETY_KNEE) e = -SAFETY_KNEE + (1.0f - SAFETY_KNEE) * Squash((e + SAFETY_KNEE) * 10.0f);
    out[0][n] = terrarium.Output(raw, e);                                             // 10
    out[1][n] = out[0][n];
  }
  bank.BlockEnd(hold);
  meterIn = meterInS;
  meterHalo = meterHaloS;
  inCount = count;
}

// =============================================================================
// ANALYSIS (loop): picks -> partials, swell shape, feedback target; level match
// =============================================================================
// loop() state
float muEdge = 0.0f, decayRate = 0.0f, tiltDb = 0.0f, partialsDb = 1.0f;
float wetScaleDb = -20.0f;                 // typical settled value: no loud first note after boot
float bowK = 0.5f, senseDb = -50.0f;
int   fbMode = 0;                          // 0 off, 1 fundamental, 2 octave, 3 natural
float peakDrive[BANK_N], preDrive[BANK_N]; // drive peaks since the last pick / at the pick
bool  selected[BANK_N];                    // partials of your last note
float selectedRel[BANK_N];                 // their drive relative to the strongest (power)
float touchDb = 0.0f, touchMean = -30.0f;  // last pick vs your recent picks
uint32_t analysed = 0, lastOnset = 0, latchAt = 0, lastSwell = 0;
bool  anyOnset = false, latchPending = false, anySwell = false;
uint32_t gaps[4] = { 0 }; int gapCount = 0;
float pickMean = -30.0f;
float edgeHist[4] = { -140.0f, -140.0f, -140.0f, -140.0f };
float levelHist[3] = { -140.0f, -140.0f, -140.0f };
float hpX = 0.0f, hpY = 0.0f, prevY = 0.0f, hpR;
bool  fbActive = false; uint32_t fbQuiet = 0; int fbTarget = -1;
bool  isFrozen = false;                    // FREEZE latch (FOOTSWITCH_2 tap)

void PublishTune() {
  BankTune &T = tuneBuf[1 - tuneIdx];
  for (int k = 0; k < BANK_N; k++) {
    const float f = 440.0f * powf(2.0f, (float)(BANK_MIDI_LOW + k - 69) / 12.0f);   // A440, fixed
    const float w = TWOPI * f / SR;
    T.rotC[k] = cosf(w); T.rotS[k] = sinf(w); T.w[k] = w;
    T.unit[k] = 1.0f / sqrtf(T.rotC[k] * T.rotC[k] + T.rotS[k] * T.rotS[k]);   // FREEZE: exact unit rotation
    const float r = 1.0f - DRIVE_WIDTH * w;                                  // complex one-pole, unity at centre
    T.drvC[k] = r * T.rotC[k]; T.drvS[k] = r * T.rotS[k]; T.drvG[k] = 1.0f - r;
    const float r4 = r * r * r * r;                                           // same resonator, every 4 samples
    T.drv4C[k] = r4 * cosf(4.0f * w); T.drv4S[k] = r4 * sinf(4.0f * w); T.drv4G[k] = 1.0f - r4;
  }
  tuneIdx = 1 - tuneIdx;
}

float weightCache[BANK_N], weightTilt = 1e9f;   // recomputed only when BRIGHT moves
void PublishCtl() {
  BankCtl &C = ctlBuf[1 - ctlIdx];
  if (tiltDb != weightTilt) {
    // BRIGHT keeps the halo's level: rebalance against what is ringing now, at once
    // (the level match alone is too slow and a fast turn would hit the safety knee)
    float eOld = 0.0f, eNew = 0.0f;
    const bool first = weightTilt > 1e8f;
    weightTilt = tiltDb;
    for (int k = 0; k < BANK_N; k++) {
      const float a2 = oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k];
      eOld += weightCache[k] * weightCache[k] * a2;
      weightCache[k] = k >= BANK_FIRST_SOUND ? DbToGain(tiltDb * (float)(k - 24) / 12.0f) : 0.0f;   // centred on E4
      eNew += weightCache[k] * weightCache[k] * a2;
    }
    if (!first && !isFrozen && eOld > 1e-20f && eNew > 1e-20f)
      wetScaleDb = Clamp(wetScaleDb + 10.0f * log10f(eOld / eNew), -40.0f, 30.0f);
  }
  const float otherRate = 6.9078f / RING_OTHER_S;                         // ln(1000) / T60
  const float touch = powf(2.0f, TOUCH_RING * Clamp(touchDb, -12.0f, 12.0f) / 6.0f);   // harder = longer
  const BankTune &T = tuneBuf[tuneIdx];
  for (int k = 0; k < BANK_N; k++) {
    C.weight[k] = weightCache[k];
    const float om = T.w[k] * SR;                                         // rad/s
    // your note's partials follow EDGE (same ring time at every pitch); the rest ring out
    if (!selected[k]) C.mu[k] = -(decayRate > otherRate ? decayRate : otherRate) / om;
    else C.mu[k] = decayRate > 0.0f ? -decayRate / touch / om : muEdge * sqrtf(selectedRel[k]) * touch;
    C.wash[k] = selected[k] ? 1.0f : 0.0f;
  }
  C.wetScale = DbToGain(wetScaleDb);
  ctlIdx = 1 - ctlIdx;
}

// feedback level: FB_OVER above everything you hear (dry + halo)
float FeedbackLevel() {
  const float halo = HALO_GAIN * DbToGain(wetScaleDb);
  const float p = meterIn + meterHalo * halo * halo;
  return FB_OVER * sqrtf(p > 1e-10f ? p : 1e-10f);
}
float FeedbackOnsetInc() { return 1.0f / (FB_ONSET_SLOW_S * powf(FB_ONSET_FAST_S / FB_ONSET_SLOW_S, bowK) * SR); }

// one pick -> the swell envelope for this note (tempo, strength, BOW)
void PublishSwell(uint32_t h, float levelDb) {
  if (anySwell && h - lastSwell < (uint32_t)(TEMPO_MAX_GAP_S * SR)) { gaps[gapCount % 4] = h - lastSwell; gapCount++; }
  anySwell = true; lastSwell = h;
  float gap = SWELL_DEFAULT_GAP_S * SR;                       // tempo: median of the last 4 gaps
  if (gapCount > 0) {
    const int n = gapCount < 4 ? gapCount : 4; uint32_t v[4];
    for (int i = 0; i < n; i++) v[i] = gaps[i];
    for (int i = 1; i < n; i++) for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { const uint32_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    gap = (float)v[n / 2];
  }
  dlyTarget = Clamp(gap, DLY_MIN_MS * 0.001f * SR, DLY_MAX_MS * 0.001f * SR);
  const float dS = levelDb - pickMean; pickMean += 0.2f * dS;     // harder than usual = faster bow
  const float strength = Clamp(powf(2.0f, -dS / 6.0f), 0.5f, 2.0f);
  float rise;                                                    // seconds
  int32_t holdN = -1, relN = 480;
  if (bowK <= LEGATO_BOW) {                                      // legato / reverse: full volume just before your next pick
    const float frac = REVERSE_FRAC - (REVERSE_FRAC - ARRIVE_FRAC) * bowK / LEGATO_BOW;
    const float arrive = gap - 0.01f * SR;
    rise = Clamp(frac * gap * strength, 0.02f * SR, arrive > 0.02f * SR ? arrive : 0.02f * SR) / SR;
  } else {                                                       // staccato: note = duty x your gap
    rise = RISE_SLOW_S * powf(RISE_FAST_S / RISE_SLOW_S, bowK) * strength;
    const float duty = 1.0f - (1.0f - DUTY_MIN) * (bowK - LEGATO_BOW) / (1.0f - LEGATO_BOW);
    const float noteN = duty * gap;
    relN = (int32_t)Clamp(0.25f * noteN, 0.01f * SR, 0.12f * SR);
    const float riseMax = noteN - (float)relN;
    if (rise * SR > riseMax) rise = (riseMax > 0.01f * SR ? riseMax : 0.01f * SR) / SR;
    holdN = (int32_t)(noteN - rise * SR - (float)relN); if (holdN < 1) holdN = 1;
  }
  swRiseInc = 1.0f / (rise * SR);
  swHoldN = holdN;
  swRelN = relN;
  swPickAt = h - HOP - 64u;                                      // a pick late in the previous hop is caught here
  swNew = true;
}

void ProcessHop(uint32_t h) {
  float eb = 0.0f, ed = 0.0f;
  for (uint32_t i = 0; i < HOP; i++) {
    const float x = inRing[(h + i) & (RING_LEN - 1)];
    const float y = x - hpX + hpR * hpY; hpX = x; hpY = y;      // DC/rumble out
    const float d = y - prevY; prevY = y;                       // edge (difference) energy
    eb += y * y; ed += d * d;
  }
  const float lb = PowerDb(eb / (float)HOP, 1e-14f);
  const float ld = PowerDb(ed / (float)HOP, 1e-14f);
  // a new pick must beat the LOUDEST of the last 4 hops (21 ms, one period of low E)
  float ref = edgeHist[0];
  for (int i = 1; i < 4; i++) if (edgeHist[i] > ref) ref = edgeHist[i];
  edgeHist[3] = edgeHist[2]; edgeHist[2] = edgeHist[1]; edgeHist[1] = edgeHist[0]; edgeHist[0] = ld;
  const bool rising = ld - ref > ONSET_RISE_DB;
  const uint32_t refract = (uint32_t)(ONSET_REFRACT_MS * 0.001f * SR);
  if (lb > senseDb && rising && (!anySwell || h - lastSwell >= refract)) PublishSwell(h, lb);   // SENSE
  // FEEDBACK outlives the string like a sustainer: dies on a MUTE (sudden drop; natural
  // decay is ~0.1 dB per 10 ms), fades FB_HOLD_S after the string is gone
  levelHist[2] = levelHist[1]; levelHist[1] = levelHist[0]; levelHist[0] = lb;
  if (fbActive) {
    if (lb < levelHist[2] - FB_MUTE_DB && levelHist[2] > FB_FLOOR_DB + 6.0f) { fbActive = false; fbMute = true; fbQuiet = 0; }
    else if (lb < FB_FLOOR_DB) {
      if (++fbQuiet > (uint32_t)((0.3f + FB_HOLD_S) * SR / HOP)) { fbActive = false; fbFadeOut = true; fbQuiet = 0; }
    } else fbQuiet = 0;
  }
  if (lb > ONSET_FLOOR_DB && rising && (!anyOnset || h - lastOnset >= refract)) {
    anyOnset = true; lastOnset = h;
    touchDb = lb - touchMean; touchMean += 0.2f * touchDb;      // this pick vs your recent picks
    latchPending = true; latchAt = h + (uint32_t)(PARTIAL_LATCH_MS * 0.001f * SR);   // let the resonators respond
    for (int k = 0; k < BANK_N; k++) { peakDrive[k] = 0.0f; preDrive[k] = drvRe[k] * drvRe[k] + drvIm[k] * drvIm[k]; }
  }
}

// FEEDBACK target: the lowest REAL partial (a drive peak, not leakage) that GAINED energy
// with this pick, and whose harmonic series holds the pick's strongest new partial.
// Old notes and wash echoes are far weaker than a fresh pick, so they can't win unless
// they're harmonically related to what you just played.
int FindNote() {
  float rise[BANK_N], rmx = 0.0f;
  for (int k = 0; k < BANK_N; k++) { rise[k] = fmaxf(peakDrive[k] - preDrive[k], 0.0f); if (rise[k] > rmx) rmx = rise[k]; }
  if (rmx <= 0.0f) return -1;
  int cand[BANK_N], nc = 0, kmax = -1; float rbest = 0.0f;
  for (int k = 0; k < BANK_N; k++) {
    const float l = k > 0 ? peakDrive[k - 1] : 0.0f, r = k < BANK_N - 1 ? peakDrive[k + 1] : 0.0f;
    if (peakDrive[k] >= l && peakDrive[k] >= r && rise[k] >= FB_RISE_MIN * rmx) {
      cand[nc++] = k;
      if (rise[k] > rbest) { rbest = rise[k]; kmax = k; }
    }
  }
  static const int HARMONIC_STEPS[8] = { 0, 12, 19, 24, 28, 31, 34, 36 };   // semitones to harmonics 1..8
  for (int i = 0; i < nc; i++)
    for (int s = 0; s < 8; s++) if (kmax - cand[i] == HARMONIC_STEPS[s]) return cand[i];
  return -1;
}

void Analyze() {
  const uint32_t w = inCount;
  if (w - analysed > RING_LEN - HOP) analysed = w - (RING_LEN - HOP);     // never read a stale ring
  while (w - analysed >= HOP) { ProcessHop(analysed); analysed += HOP; }
  for (int k = 0; k < BANK_N; k++) {
    const float d = drvRe[k] * drvRe[k] + drvIm[k] * drvIm[k];
    if (d > peakDrive[k]) peakDrive[k] = d;
  }
  if (!latchPending || (int32_t)(w - latchAt) < 0) return;
  latchPending = false;
  // your note's partials: local drive peaks within the PARTIALS window of the strongest
  float mx = 0.0f;
  for (int k = 0; k < BANK_N; k++) if (peakDrive[k] > mx) mx = peakDrive[k];
  const float win = Clamp(partialsDb + TOUCH_PARTIALS * Clamp(touchDb, -12.0f, 12.0f), 1.0f, PARTIALS_MAX_DB);
  const float thr = mx * powf(10.0f, -win / 10.0f);
  for (int k = 0; k < BANK_N; k++) {
    const float l = k > 0 ? peakDrive[k - 1] : 0.0f, r = k < BANK_N - 1 ? peakDrive[k + 1] : 0.0f;
    selected[k] = mx > 0.0f && peakDrive[k] >= thr && peakDrive[k] >= l && peakDrive[k] >= r;
    selectedRel[k] = mx > 0.0f ? peakDrive[k] / mx : 0.0f;
  }
  if (fbMode == 0) return;
  const int note = FindNote();
  if (note < 0) return;
  fbTarget = note;
  fbNote = note; fbRatioNew = fbMode == 1 ? 1 : 2; fbNatural = fbMode == 3;
  fbLevelNew = FeedbackLevel();
  fbOnsetInc = FeedbackOnsetInc();
  fbNew = true; fbActive = true;
}

// halo as loud as your dry: slow match while you play, fast pull-down on overshoot.
// FREEZE: the drone stays exactly as loud as you heard it (from the frozen amplitudes),
// so BRIGHT reshapes it without changing its level.
bool  wasFrozenLoop = false;
float holdEnergy = 0.0f, holdScaleDb = 0.0f, holdA2[BANK_N];
float HeldEnergy(const float *w) {
  float e = 0.0f;
  for (int k = 0; k < BANK_N; k++) e += w[k] * w[k] * holdA2[k];
  return 0.5f * e;
}
void LevelMatch(float dtMs, bool held) {
  const float mi = meterIn, mw = meterHalo;
  const float *w = ctlBuf[ctlIdx].weight;
  if (held) {
    if (!wasFrozenLoop) {
      for (int k = 0; k < BANK_N; k++) holdA2[k] = oscRe[k] * oscRe[k] + oscIm[k] * oscIm[k];
      holdEnergy = HeldEnergy(w); holdScaleDb = wetScaleDb;
    }
    const float e = HeldEnergy(w);
    if (holdEnergy > 1e-20f && e > 1e-20f) wetScaleDb = Clamp(holdScaleDb + 10.0f * log10f(holdEnergy / e), -40.0f, 30.0f);
  } else if (mi > 1e-6f && mw > 1e-12f) {
    const float target = Clamp(10.0f * log10f(mi / mw), -40.0f, 30.0f);
    const float tau = target < wetScaleDb - 3.0f ? MATCH_DOWN_MS : MATCH_UP_MS;
    wetScaleDb += (target - wetScaleDb) * Clamp(dtMs / tau, 0.0f, 1.0f);
  }
  wasFrozenLoop = held;
}

// =============================================================================
// CONTROLS: knob/switch -> parameters (loop)
// =============================================================================
bool fs1Was = false, fs2Was = false;
uint32_t fs1At = 0, fs2At = 0;

void ReadControls(uint32_t now) {
  // EDGE: a detent at noon = exactly the edge (mu = 0)
  const float u = 2.0f * terrarium.Knob(K_EDGE) - 1.0f, au = fabsf(u);
  const float e = au < EDGE_DETENT ? 0.0f : (au - EDGE_DETENT) / (1.0f - EDGE_DETENT);
  if (u < 0.0f && e > 0.0f) {                                     // ring time, log-even: 20 s -> 0.1 s
    decayRate = 6.9078f / (RING_MAX_S * powf(RING_MIN_S / RING_MAX_S, e));
    muEdge = 0.0f;
  } else { decayRate = 0.0f; muEdge = EDGE_MU_MAX * e * e; }
  partialsDb = PARTIALS_MIN_DB + (PARTIALS_MAX_DB - PARTIALS_MIN_DB) * terrarium.Knob(K_PARTIALS);
  bowK = terrarium.Knob(K_BOW);
  tiltDb = TILT_RANGE_DB * (terrarium.Knob(K_BRIGHT) - 0.5f);
  senseDb = SENSE_FIRM_DB - (SENSE_FIRM_DB - SENSE_LIGHT_DB) * terrarium.Knob(K_SENSE);
  const float lv = terrarium.Knob(K_LEVEL);
  knobLevel = LEVEL_MAX * lv * lv;

  routeDry = terrarium.Switch(S_SWELL_DRY);
  routeHalo = terrarium.Switch(S_SWELL_HALO);
  // FEEDBACK mode: D9 = fundamental, D10 = octave, both = natural (octave -> 12th)
  const bool fund = terrarium.Switch(S_FB_FUND), oct = terrarium.Switch(S_FB_OCT);
  const int m = fund && oct ? 3 : oct ? 2 : fund ? 1 : 0;
  if (m != fbMode) {
    fbMode = m;
    if (m == 0) { fbActive = false; fbMute = true; }
    else if (fbTarget >= 0 && levelHist[0] > FB_GRAB_DB) {         // apply to the note ringing now
      fbNote = fbTarget; fbRatioNew = m == 1 ? 1 : 2; fbNatural = m == 3;
      if (!fbActive) { fbLevelNew = FeedbackLevel(); fbOnsetInc = FeedbackOnsetInc(); }
      fbNew = true; fbActive = true;
    }
  }

  // FOOTSWITCH_1: tap toggles (TerrariumDuino), a long hold flips back on release = momentary
  const bool fs1 = terrarium.FootswitchPressed(FOOTSWITCH_1);
  if (fs1 && !fs1Was) fs1At = now;
  if (!fs1 && fs1Was && now - fs1At >= (uint32_t)BYPASS_HOLD_MS) terrarium.SetEffectOn(!terrarium.EffectOn());
  fs1Was = fs1;
  // FOOTSWITCH_2: tap = FREEZE on/off, hold = INFINITE while held
  const bool fs2 = terrarium.FootswitchPressed(FOOTSWITCH_2);
  if (fs2 && !fs2Was) fs2At = now;
  if (!fs2 && fs2Was && now - fs2At < (uint32_t)FS2_HOLD_MS) isFrozen = !isFrozen;
  fs2Was = fs2;
  frozen = isFrozen;
  infinite = fs2 && now - fs2At >= (uint32_t)FS2_HOLD_MS;
}

void UpdateLeds(uint32_t now) {
  bool on = meterHalo * DbToGain(2.0f * wetScaleDb) > 1e-6f;      // halo above ~-60 dBFS
  if (isFrozen) on = (now / 500) % 2 == 0;                        // FREEZE: slow blink
  terrarium.SetLed(L_HALO, on);
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
uint32_t lastMs = 0;

void setup() {
  hw = DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  terrarium.Init();
  compressor.Init(); driveGate.Init(); shaper.Init(); swell.Init();
  feedback.Init(); bowTilt.Init(); wash.Init(); expander.Init();
  levelC = CoefMs(LEVEL_GLIDE_MS); wetScaleC = CoefMs(LEVEL_GLIDE_MS);
  meterC = CoefMs(METER_MS); duckC = CoefMs(DUCK_GLIDE_MS);
  hpR = 1.0f - TWOPI * ONSET_HPF_HZ / SR;
  PublishTune(); PublishTune();
  PublishCtl(); PublishCtl();
  for (int k = 0; k < BANK_N; k++) bank.weight[k] = ctlBuf[ctlIdx].weight[k];
  lastMs = millis();
  DAISY.begin(AudioCallback);
}

void loop() {
  const uint32_t now = millis();
  terrarium.Poll();
  ReadControls(now);
  Analyze();
  if (now - lastMs >= 1) {
    LevelMatch((float)(now - lastMs), isFrozen);
    lastMs = now;
    PublishCtl();
    UpdateLeds(now);
  }
}
