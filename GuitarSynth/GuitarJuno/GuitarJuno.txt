// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// GUITAR JUNO  -  POLYPHONIC JUNO-STYLE ANALOG SYNTH
// =============================================================================
//
// An FFT in loop() finds up to six notes in what you play. Each note gets its
// own Juno-style voice: a DCO (sawtooth, pulse with PWM and a sub octave), a
// 24 dB/oct resonant low-pass, an envelope, a shared LFO and the BBD chorus.
// Nothing is turned into MIDI notes on the way: each voice is handed the
// string's own frequency every few milliseconds, so bends and vibrato come
// through as pitch, not as note events. How hard you pick a note opens that
// note's filter and sets its envelope depth, the way velocity does on a synth.
// A guitar lane (lead or clean) can be mixed in alongside.
//
// CONTROLS
//   KNOB_1  CUTOFF     filter frequency: dark -> open
//   KNOB_2  GUITAR     the guitar lane's volume, summed with the synth
//   KNOB_3  RESONANCE  flat -> on the edge of whistling
//   KNOB_4  TOUCH      how far your picking opens each note's filter
//   KNOB_5  ENVELOPE   plucky and short -> slow swell with a long tail
//   KNOB_6  SYNTH      the synth's volume
//   SWITCH_1  PATCH    every flip: the next patch, LED_2 blinks its number
//                      1 POLYSYNTH 2 STRINGS 3 BRASS 4 BASS
//                      5 PAD 6 ORGAN 7 SWEEP 8 PLUCK
//   SWITCH_2  CHORUS   every flip: off -> I -> II, LED_2 blinks the mode
//   SWITCH_3  LANE     the guitar lane's voice: off = lead, on = clean
//   SWITCH_4  FAST     the LFO and the arp run faster
//   FOOTSWITCH_1       tap: arp over the held notes (0/7/12 on one note)
//                      hold: harmony a fifth up, while held. LED_1 shows both
//   FOOTSWITCH_2       tap: the LFO into the filter on/off    hold: momentary
//
// SIGNAL FLOW
//   in[0] -> [0 Clean-up: 20 Hz / 18 kHz] -> [1 Gate + pick detector]
//         -> [2 Tracker feed: hum cut, band limit, 12 kHz ring]  (FFT in loop())
//         -> [3 Loudness follower]
//   per voice: [4 DCO: saw + pulse/PWM + sub + noise] -> [5 VCF: 24 dB/oct + resonance]
//              -> [6 VCA: the envelope and the string's own loudness]
//   voices -> [7 Chorus I / II] -> [8 Output filters] -> [9 Synth volume]
//   in[0] -> [10 Guitar lane: lead or clean] -> [11 Duck under the synth] -> [12 Mix]
//
// Guitar conditioning and pitch tracking from the Console Guitar Synth,
// based on original by John Summers
// https://www.youtube.com/@johnsummers7121
// =============================================================================
#include "DaisyDuino.h"
#include <math.h>

// =============================================================================
// TerrariumDuino.h (the EARTHLING repo's Terrarium helper), pasted in: one file
// =============================================================================
// TerrariumDuino.h - PedalPCB Terrarium controls for DaisyDuino (Arduino IDE).
// Copy this file into your sketch folder, next to YourEffect.ino.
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

// =============================================================================
// TWEAK ZONE
// =============================================================================

// --- Knobs -------------------------------------------------------------------
#define KNOB_FULL_SCALE   1.0f    // raw reading (0..1) your pots reach at full CW.
                                  // 1.0 = standard pots; if yours stop short, try 0.75. Safe 0.5..1

// --- The patches (SWITCH_1 steps through them) --------------------------------
#define START_PATCH         0     // 0 POLYSYNTH 1 STRINGS 2 BRASS 3 BASS 4 PAD 5 ORGAN 6 SWEEP 7 PLUCK
#define NUM_PATCHES         8
#define PATCH_GLIDE_MS     25.0f  // ms a patch change slides over, so it cannot click. Safe 5..300

// --- 4 DCO -------------------------------------------------------------------
#define DCO_SUB_OCT         1     // octaves the sub sits below the note. Safe 1..2
#define DCO_NOISE_LP     8000.0f  // Hz, the noise source is rolled off here. Safe 2000..12000

// --- 5 VCF (KNOB_1 cutoff, KNOB_3 resonance) ----------------------------------
#define VCF_MIN_HZ         70.0f  // Hz at KNOB_1 fully CCW, before any modulation. Safe 40..200
#define VCF_MAX_OCT         7.5f  // octaves above VCF_MIN_HZ at full CW. Safe 5..8
#define VCF_CEIL_HZ     14000.0f  // Hz the cutoff is held under, however much is added. Safe 8000..18000
#define VCF_RES_MAX         3.7f  // resonance at KNOB_3 full. Over ~4 it whistles on its own. Safe 2..3.9
#define VCF_TUNE            1.554f // puts the four poles where the dial says the corner is. Safe 1.2..2
#define VCF_G_MAX           0.98f // the most the stages may open. Keep under 1
#define VCF_GLIDE           0.3f  // 0..1 how fast the cutoff may move. Lower = smoother, slower. Safe 0.1..1

// --- 6 VCA and 5's envelope (KNOB_5) -------------------------------------------
#define ENV_ATTACK_MIN_MS   1.0f  // ms at KNOB_5 fully CCW. Safe 0.5..20
#define ENV_ATTACK_MAX_MS 350.0f  // ...at full CW. The slowest patch multiplies this by 5. Safe 80..1200
#define ENV_DECAY_MIN_MS   90.0f  // ms. Safe 30..300
#define ENV_DECAY_MAX_MS 2200.0f  // Safe 500..6000
#define ENV_REL_MIN_MS    110.0f  // ms the synth rings on after the string stops. Safe 30..400
#define ENV_REL_MAX_MS   1800.0f  // Safe 400..6000
#define ENV_SUS_MIN         0.0f  // 0..1 level a held note settles to, KNOB_5 CCW. Safe 0..0.5
#define ENV_SUS_MAX         0.85f // ...at full CW. Safe 0.4..1
#define VOICE_ATT_MS        3.0f  // ms a voice fades in. Safe 1..20
#define VOICE_REL_MS       25.0f  // ms a voice fades out when its note vanishes. Safe 5..80
#define VOICE_STEAL_MS      3.0f  // ms a sounding voice fades out before it takes a new note. Safe 1..20
#define VOICE_SILENT        0.003f// below this a voice can restart at once. Safe 0.001..0.02

// --- LIFE: the pitch movement a real string has ---------------------------------
// Two things are put back here that a tracked pitch does not have on its own.
//   1 BLOOM. Pluck a string hard and it goes sharp: the wider swing stretches it,
//     which raises its tension. It settles as the note dies away. Always sharp,
//     never flat, and it follows the square of how loud the note is, so a hard
//     pick blooms far more than a soft one and each note settles at its own rate.
//   2 DRIFT. A real string never sits perfectly still. The tracker's own reading
//     does not either - it moves least on a clear single note and most on low
//     notes and chords - so the drift below is sized from the wobble the tracker
//     is actually showing. A confident note stays straight; a shaky one gets
//     enough movement to cover it.
#define BLOOM_CENTS        25.0f  // cents sharp at the hardest pick (see BLOOM_FULL_LEVEL). 0 = off. Safe 0..60
#define BLOOM_FULL_LEVEL    0.50f // the input level counted as the hardest pick. Lower it if your
                                  //   pickup is quiet, raise it if it is hot. Safe 0.1..1
#define DRIFT_K             6.0f  // x the wobble the tracker is showing. 0 = off. Safe 0..12
#define DRIFT_MAX_CENTS    12.0f  // cents, the most drift it will ever add. Safe 0..30
#define DRIFT_HZ            1.2f  // Hz, how fast the drift wanders. Safe 0.2..4
#define POLY_WOB_SLOW       0.008f// how slowly the wobble's reference average moves (per analysis). Safe 0.002..0.05
#define POLY_WOB_AVG        0.020f// how slowly the wobble reading itself settles. Safe 0.005..0.1

// --- KNOB_4 TOUCH -------------------------------------------------------------
#define TOUCH_CUT_OCT       3.2f  // octaves of cutoff a hard pick adds at full KNOB_4. Safe 0..5
#define TOUCH_ENV_MIN       0.35f // share of the filter envelope left for the softest pick. Safe 0..1

// --- The LFO (shared; SWITCH_4 speeds it up, FOOTSWITCH_2 sends it to the filter) --
#define LFO_FAST_X          3.0f  // x rate with SWITCH_4 on. Safe 1.5..8
#define LFO_FADE_MS       120.0f  // ms the LFO fades into the filter. Safe 10..1000

// --- 7 Chorus (SWITCH_2: off / I / II) ------------------------------------------
#define CHORUS_BUF       1024     // samples of delay line (21 ms at 48 kHz). Leave as is
#define CHORUS_BASE_MS      6.0f  // ms the tap sits at. Safe 3..12
#define CHORUS_I_HZ         0.5f  // Hz, mode I. Safe 0.1..2
#define CHORUS_I_MS         1.6f  // ms of sweep, mode I. Safe 0.2..4
#define CHORUS_II_HZ        0.83f // Hz, mode II. Safe 0.2..3
#define CHORUS_II_MS        2.8f  // ms of sweep, mode II. Safe 0.5..5
#define CHORUS_MIX          0.6f  // 0..1 how much of the swept copy is added. Safe 0.2..1
#define CHORUS_FADE_MS     15.0f  // ms a mode change fades over. Safe 5..100

// --- 8 / 9 Output --------------------------------------------------------------
#define SYNTH_OUT_LP_HZ 12000.0f  // Hz, takes the digital edge off. Safe 6000..18000
#define SYNTH_OUT_HP_HZ    25.0f  // Hz. Safe 10..60
#define SYNTH_MIX           0.9f  // the voice bus level; divided by sqrt(voices). Safe 0.3..1.5
#define SYNTH_TRIM          0.75f // overall synth level. Safe 0.3..1.5

// --- The arp (FOOTSWITCH_1) ------------------------------------------------------
#define ARP_HZ              7.0f  // steps per second. Safe 2..30
#define HARMONY_SEMITONES  7
#define ARP_STEPS          3
const int ARP_PATTERN[ARP_STEPS] = { 0, 7, 12 };

#define HOLD_THRESHOLD_MS  250

// --- 1 Gate -------------------------------------------------------------------
#define GATE_ATT_MS      1.0f     // follower attack
#define GATE_REL_MS    120.0f     // follower release
#define GATE_OPEN_THR    0.020f   // level that opens the gate
#define GATE_CLOSE_THR   0.010f   // level that closes it (hysteresis)
#define GATE_MIN_ON_MS  40.0f
#define GATE_GAIN_ATT_MS  5.0f
#define GATE_GAIN_REL_MS 60.0f

// --- 3 Loudness follower --------------------------------------------------------
#define ENV_ATT_MS        1.5f    // follower attack
#define ENV_REL_MS      320.0f    // follower release
#define ENV_REF_REL_MS 1500.0f    // reference (playing-level) release
#define ENV_REF_MIN       0.02f   // quietest reference - stops noise blooming
#define ENV_FLOOR         0.002f  // below this the voice is silent

// --- 1 Pick detector (how hard, and when) ----------------------------------------
#define TOUCH_LO            0.04f   // picking level read as softest
#define TOUCH_HI            0.50f   // ...and as hardest
#define TOUCH_FLOOR         0.06f   // depth left for the softest note at A3 full
#define TOUCH_CAPTURE_MS   20.0f    // how long a new note keeps reading the pick
#define TOUCH_HOLD_MS     150.0f    // peak hold on the pick level
#define PICK_RATIO          1.7f    // jump in level that counts as a new pick
#define PICK_FLOOR          0.01f
#define PICK_HOLDOFF_MS    80.0f

// --- 10 Guitar lane (KNOB_2) ------------------------------------------------------
#define GTR_RMS_MS         18.0f    // leveller detector time
#define GTR_THRESH          0.035f  // leveller threshold
#define GTR_RATIO_STAGES    3       // 1 = 2:1, 2 = 4:1, 3 = 8:1
#define GTR_GAIN_ATT_MS    20.0f    // leveller attack
#define GTR_GAIN_REL_MS   220.0f    // leveller release
#define GTR_MAKEUP         10.0f    // post-leveller gain
#define GTR_EXP_THRESH      0.002f  // expander threshold
#define GTR_EXP_RANGE       3.0f    // expander range
#define GTR_PEAK_THRESH     0.70f   // brick wall after makeup
#define GTR_PEAK_ATT_MS     0.1f    // limiter attack
#define GTR_PEAK_REL_MS    80.0f
#define GTR_PRESENCE_ON     1       // high shelf on/off
#define GTR_PRESENCE        0.25f   // shelf amount
#define GTR_PRESENCE_HZ  2200.0f

#define GTR_DRIVE           0.62f   // 0..1 -> roughly 1x to 30x into the stages
#define GTR_BITE            0.45f   // stage asymmetry, 0 = symmetric
#define GTR_STAGE_LOWCUT  180.0f    // between the stages
#define GTR_STAGE_LP     3800.0f    // between the stages
#define GTR_MID_HZ       2000.0f    // lead peak
#define GTR_MID_GAIN        1.6f    // mid peak amount
#define GTR_CAB_HZ       4600.0f    // speaker roll-off, 2 pole
#define GTR_LOWCUT_HZ     110.0f    // after the cab
#define GTR_OVERSAMPLE      2       // oversampling factor for the clipping
#define GTR_OS_LP_HZ     9000.0f    // decimation filter
#define GTR_CLEAN_GAIN      1.5f    // clean voice level, set to sit with the lead
#define GTR_CLEAN_ON_LOW    1       // 1 = D8 closed is clean; 0 = D8 closed is lead
#define GTR_MODE_FADE_MS   15.0f    // lead <-> clean crossfade
#define GTR_HARM            0.0f    // harmonics shaper, was the A1 knob; 0 = off

#define HARM_ORDERS         7
#define HARM_IN_GAIN        1.5f
#define HARM_MIX            0.55f
#define HARM_SAT_MAX        3.5f
#define HARM_SPREAD         3.0f
#define HARM_SRC_HZ      2200.0f

// --- 11 Duck: the lane steps back while the synth speaks ----------------------------
#define DUCK_ON             1
#define DUCK_AMOUNT         2.2f    // 0 = off; higher ducks the lane harder
#define DUCK_ATT_MS         5.0f
#define DUCK_REL_MS       150.0f

// --- 2 Tracker -----------------------------------------------------------------------
#define POLY_VOICES        6
#define POLY_DEC           4        // 48 kHz -> 12 kHz
#define POLY_SR        12000.0f
#define POLY_LOG2N        11        // 2048 points: 171 ms window, 5.9 Hz bins
#define POLY_N           (1 << POLY_LOG2N)
#define POLY_HOP         100        // a new analysis every 8.3 ms
#define POLY_MIN_WIN     480        // samples of note needed before the first look (40 ms)
#define POLY_FMIN         60.5f     // lowest note: B1 (61.7 Hz) tracks, so drop D and 7-string tunings work;
                                    // mains hum at 60 Hz stays out
#define POLY_FMAX       1350.0f     // highest note
#define POLY_TOP_HZ     3500.0f     // highest partial looked at
#define POLY_LP_HZ      3000.0f     // band limit ahead of the decimator
#define POLY_HP_HZ        70.0f     // hum rejection
#define POLY_PEAKS        48
#define POLY_HARMS         8        // partials summed per candidate
#define POLY_PEAK_REL      0.03f    // ignore peaks under this share of the loudest
#define POLY_PEAK_ABS      0.0015f  // ...and under this level outright
#define POLY_NOTE_REL      0.20f    // a note needs this share of the strongest note
#define POLY_KEEP_REL      0.10f    // ...but a sounding voice holds on down to this
#define POLY_HARM_TOL      0.025f   // how far a partial may sit from h * f0
#define POLY_MATCH         1.045f   // a voice follows its note this far per frame
#define POLY_CONFIRM       2        // frames a new note must last before it sounds
#define POLY_RELEASE       4        // frames a voice outlives its note
#define POLY_WEIGHT_MIN    0.5f     // quietest a weak note's voice is set
#define POLY_SETTLE      1024       // samples (85 ms) after a pick before a sounding voice's pitch is updated:
                                    // a short window reads the pitch coarsely, and the voice would wobble

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
Terrarium terrarium;
float sample_rate;

inline float fastTanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

// 2^x, within about 0.02% over -8..8: the filter's cutoff without a powf() per voice
inline float Exp2f(float x) {
    if (x < -20.0f) return 0.0f;
    if (x >  20.0f) x = 20.0f;
    const float xi = floorf(x), xf = x - xi;
    const float p = 1.0f + xf * (0.6931472f + xf * (0.2402265f + xf * (0.0555041f + xf * 0.0096181f)));
    union { float f; int32_t i; } u;
    u.i = (int32_t)((xi + 127.0f) * 8388608.0f);      // 2^xi, built straight into the exponent
    return p * u.f;
}

// Exponential knob map
inline float RateMap(float t, float lo, float hi) { return lo * powf(hi / lo, t); }

// 0 Clean-up / 8 output filters
struct OnePole {
    float a, b, y;
    void init() { a = 0.0f; b = 1.0f; y = 0.0f; }
    void set(float fc, float fs) { a = expf(-2.0f * PI_F * fc / fs); b = 1.0f - a; }
    float processLP(float x) { y = b * x + a * y; return y; }
    float processHP(float x) { y = b * x + a * y; return x - y; }
};
OnePole filt_out_hp, filt_out_lp, noise_lp;

struct SimpleDcBlock {
    float x1, y1, r;
    void Init(float sr, float fc = 15.0f) { x1 = y1 = 0.0f; r = expf(-2.0f * PI_F * fc / sr); }
    float Process(float x) { float y = x - x1 + r * y1; x1 = x; y1 = y; return y; }
};

// 1 Gate
struct GateDetector {
    float env, gain;
    bool  gate;
    int   on_counter, min_on_samples;
    float a_att, a_rel, g_att, g_rel;

    void Init(float sr) {
        env = gain = 0.0f; gate = false; on_counter = 0;
        min_on_samples = (int)(GATE_MIN_ON_MS * 0.001f * sr);
        a_att = 1.0f - expf(-1.0f / (GATE_ATT_MS      * 0.001f * sr));
        a_rel = 1.0f - expf(-1.0f / (GATE_REL_MS      * 0.001f * sr));
        g_att = 1.0f - expf(-1.0f / (GATE_GAIN_ATT_MS * 0.001f * sr));
        g_rel = 1.0f - expf(-1.0f / (GATE_GAIN_REL_MS * 0.001f * sr));
    }

    bool Process(float x) {
        float a = fabsf(x);
        env += (a > env ? a_att : a_rel) * (a - env);

        if (gate) {
            if (on_counter < min_on_samples) on_counter++;
            else if (env < GATE_CLOSE_THR)   gate = false;
        } else if (env > GATE_OPEN_THR) {
            gate = true;
            on_counter = 0;
        }

        gain += (gate ? g_att : g_rel) * ((gate ? 1.0f : 0.0f) - gain);
        return gate;
    }
};

// 1 Pick detector
struct Touch {
    float fast, slow, hold;
    float a_fatt, a_frel, a_slow, a_hold, inv_span;
    int   holdoff, holdoff_len;

    void Init(float sr) {
        fast = slow = hold = 0.0f; holdoff = 0;
        a_fatt = 1.0f - expf(-1.0f / (0.5f  * 0.001f * sr));
        a_frel = 1.0f - expf(-1.0f / (20.0f * 0.001f * sr));
        a_slow = 1.0f - expf(-1.0f / (40.0f * 0.001f * sr));
        a_hold = 1.0f - expf(-1.0f / (TOUCH_HOLD_MS * 0.001f * sr));
        holdoff_len = (int)(PICK_HOLDOFF_MS * 0.001f * sr);
        inv_span = 1.0f / logf(TOUCH_HI / TOUCH_LO);
    }

    // True on the sample a new pick is seen.
    inline bool Process(float x) {
        float a = fabsf(x);
        fast += (a > fast ? a_fatt : a_frel) * (a - fast);
        slow += a_slow * (fast - slow);
        hold  = (fast > hold) ? fast : hold + a_hold * (fast - hold);
        if (holdoff > 0) { holdoff--; return false; }
        if (fast > PICK_RATIO * slow + PICK_FLOOR) { holdoff = holdoff_len; return true; }
        return false;
    }

    // 0..1, logarithmic between TOUCH_LO and TOUCH_HI. Block rate.
    float Velocity() const {
        if (hold <= TOUCH_LO) return 0.0f;
        float v = logf(hold / TOUCH_LO) * inv_span;
        return (v > 1.0f) ? 1.0f : v;
    }
};

// 3 Loudness follower
struct SynthDynamics {
    float env, ref, level;
    float a_att, a_rel, a_ref;

    void Init(float sr) {
        env = ref = level = 0.0f;
        a_att = 1.0f - expf(-1.0f / (ENV_ATT_MS     * 0.001f * sr));
        a_rel = 1.0f - expf(-1.0f / (ENV_REL_MS     * 0.001f * sr));
        a_ref = 1.0f - expf(-1.0f / (ENV_REF_REL_MS * 0.001f * sr));
    }

    inline void Process(float x) {
        float a = fabsf(x);
        env += (a > env ? a_att : a_rel) * (a - env);
        ref = (env > ref) ? env : ref + a_ref * (env - ref);
        float r = (ref < ENV_REF_MIN) ? ENV_REF_MIN : ref;
        float n = env / r;
        if (n > 1.0f) n = 1.0f;
        level = (n < ENV_FLOOR) ? 0.0f : n;
    }
};

// 10 Guitar lane
struct HiFiGuitar {

    float rms2, gain_lvl, peak, gain_pk, shelf;
    float a_rms, a_gatt, a_grel, a_att, a_rel, a_shelf;
    // lead voicing
    Svf   mid, cab;
    float hp1_x, hp1_y, hp2_x, hp2_y, lp_z;
    float a_hp1, a_hp2, a_slp, drive_g;
    float os_prev, os_d1, os_d2, os_d3, a_oslp;
    float harm, harm_w[HARM_ORDERS + 1], harm_sat, harm_norm;
    float hsrc1, hsrc2, a_hsrc;
    float lead_mix, a_mode;         // 1 = lead, 0 = clean
    bool  lead;

    void Init(float sr) {
        rms2 = 0.0f; gain_lvl = 1.0f; peak = 0.0f; gain_pk = 1.0f; shelf = 0.0f;
        lead = true; lead_mix = 1.0f;
        a_mode = 1.0f - expf(-1.0f / (GTR_MODE_FADE_MS * 0.001f * sr));
        a_rms   = 1.0f - expf(-1.0f / (GTR_RMS_MS        * 0.001f * sr));
        a_gatt  = 1.0f - expf(-1.0f / (GTR_GAIN_ATT_MS    * 0.001f * sr));
        a_grel  = 1.0f - expf(-1.0f / (GTR_GAIN_REL_MS    * 0.001f * sr));
        a_att   = 1.0f - expf(-1.0f / (GTR_PEAK_ATT_MS   * 0.001f * sr));
        a_rel   = 1.0f - expf(-1.0f / (GTR_PEAK_REL_MS   * 0.001f * sr));
        a_shelf = expf(-2.0f * PI_F * GTR_PRESENCE_HZ / sr);

        hp1_x = hp1_y = hp2_x = hp2_y = lp_z = 0.0f;
        os_prev = os_d1 = os_d2 = os_d3 = 0.0f;
        harm = 0.0f; harm_sat = 1.0f; harm_norm = 1.0f; hsrc1 = hsrc2 = 0.0f;
        a_hsrc = expf(-2.0f * PI_F * HARM_SRC_HZ / sr);
        for (int k = 0; k <= HARM_ORDERS; k++) harm_w[k] = 0.0f;
        SetHarm(GTR_HARM);
        a_hp2 = expf(-2.0f * PI_F * GTR_LOWCUT_HZ    / sr);
#if GTR_OVERSAMPLE
        float osr = sr * (float)GTR_OVERSAMPLE;
        a_hp1 = expf(-2.0f * PI_F * GTR_STAGE_LOWCUT / osr);
        a_slp = expf(-2.0f * PI_F * GTR_STAGE_LP     / osr);
        a_oslp= expf(-2.0f * PI_F * GTR_OS_LP_HZ     / osr);
#else
        a_hp1 = expf(-2.0f * PI_F * GTR_STAGE_LOWCUT / sr);
        a_slp = expf(-2.0f * PI_F * GTR_STAGE_LP     / sr);
        a_oslp= 0.0f;
#endif
        drive_g = 1.0f + GTR_DRIVE * 29.0f;
        mid.Init(sr); mid.SetDrive(1.0f); mid.SetRes(0.45f); mid.SetFreq(GTR_MID_HZ);
        cab.Init(sr); cab.SetDrive(1.0f); cab.SetRes(0.10f); cab.SetFreq(GTR_CAB_HZ);
    }

    static inline float Stage(float x, float bias) {
        float v = x + bias;
        if (v >  1.0f) v =  1.0f;
        else if (v < -1.0f) v = -1.0f;
        return v - (v * v * v) * 0.33333333f;
    }

    // Chebyshev shaper, fixed at GTR_HARM now that A1 is the FM depth knob.
    void SetHarm(float t) {
        harm = t;
        float sum = 0.0f;
        float a = (t < 0.5f) ? t * 2.0f : 1.0f;
        for (int k = 2; k <= HARM_ORDERS; k++) {
            float start = (float)(k - 2) / (float)(HARM_ORDERS - 1);
            float w = (a - start) * HARM_SPREAD;
            if (w < 0.0f) w = 0.0f;
            if (w > 1.0f) w = 1.0f;
            harm_w[k] = w / (float)(k - 1);
            sum += harm_w[k];
        }
        harm_norm = 1.0f / (1.0f + sum * HARM_MIX * 0.5f);
        harm_sat = (t > 0.5f) ? 1.0f + (t - 0.5f) * 2.0f * (HARM_SAT_MAX - 1.0f) : 1.0f;
    }

    inline float Shape(float x) {
        if (harm < 0.001f) return x;
        hsrc1 += (1.0f - a_hsrc) * (x     - hsrc1);
        hsrc2 += (1.0f - a_hsrc) * (hsrc1 - hsrc2);
        float src = hsrc2;
        float u = src * HARM_IN_GAIN;
        if (u >  1.0f) u =  1.0f;
        else if (u < -1.0f) u = -1.0f;
        float t0 = 1.0f, t1 = u, acc = 0.0f;
        for (int k = 2; k <= HARM_ORDERS; k++) {
            float t2 = 2.0f * u * t1 - t0;
            t0 = t1; t1 = t2;
            acc += harm_w[k] * t2;
        }
        float y = (x + acc * HARM_MIX) * harm_norm;
        if (harm_sat > 1.0f) y = Stage(y * harm_sat, 0.0f) * (1.0f / harm_sat + 0.55f);
        return y;
    }

    // Clipping stages and the filter between them.
    inline float Drive(float y) {
        y = Stage(y * drive_g * 0.35f, GTR_BITE * drive_g * 0.02f);
        float h1 = a_hp1 * (hp1_y + y - hp1_x); hp1_x = y; hp1_y = h1;
        lp_z += (1.0f - a_slp) * (h1 - lp_z);
        return Stage(lp_z * drive_g * 0.5f, GTR_BITE * drive_g * 0.05f);
    }

    float Process(float x) {

        float in = x;

        // --- leveller ---
        rms2 += a_rms * (in * in - rms2);
        float rms = sqrtf(rms2) + 1.0e-7f;

        float g = 1.0f;
        if (rms > GTR_THRESH) {
            float r = GTR_THRESH / rms;
            g = sqrtf(r);                                  // 2:1
#if GTR_RATIO_STAGES >= 2
            g *= sqrtf(sqrtf(r));                          // 4:1
#endif
#if GTR_RATIO_STAGES >= 3
            g *= sqrtf(sqrtf(sqrtf(r)));                   // 8:1
#endif
        }
        float e = (rms - GTR_EXP_THRESH) / (GTR_EXP_THRESH * GTR_EXP_RANGE);
        if (e < 0.0f) e = 0.0f;
        if (e > 1.0f) e = 1.0f;
        e = e * e * (3.0f - 2.0f * e);          // smoothstep

        gain_lvl += (g < gain_lvl ? a_gatt : a_grel) * (g - gain_lvl);

        float y = in * gain_lvl * GTR_MAKEUP * e;

        lead_mix += a_mode * ((lead ? 1.0f : 0.0f) - lead_mix);
        float clean = y * GTR_CLEAN_GAIN;
        if (lead_mix > 0.001f) {
#if GTR_OVERSAMPLE
            float step = 1.0f / (float)GTR_OVERSAMPLE;
            for (int h = 1; h <= GTR_OVERSAMPLE; h++) {
                float f  = (float)h * step;                      // linear interpolation
                float vi = os_prev + (y - os_prev) * f;
                float v  = Drive(vi);
                os_d1 += (1.0f - a_oslp) * (v     - os_d1);      // three poles of
                os_d2 += (1.0f - a_oslp) * (os_d1 - os_d2);      // decimation filter
                os_d3 += (1.0f - a_oslp) * (os_d2 - os_d3);
            }
            os_prev = y;
            y = os_d3;
#else
            y = Drive(y);
#endif
            // mid peak, then the cabinet
            mid.Process(y);
            y += mid.Band() * GTR_MID_GAIN;
            cab.Process(y);
            y = clean + lead_mix * (cab.Low() - clean);
        } else {
            y = clean;
        }
        float h2 = a_hp2 * (hp2_y + y - hp2_x); hp2_x = y; hp2_y = h2;
        y = Shape(h2 * 0.45f);

        // --- presence ---
#if GTR_PRESENCE_ON
        shelf += (1.0f - a_shelf) * (y - shelf);           // low pass
        y += (y - shelf) * GTR_PRESENCE;                   // + the highs again
#endif

        // --- peak limiter ---
        float a = fabsf(y);
        peak += (a > peak ? a_att : a_rel) * (a - peak);
        float gp = (peak > GTR_PEAK_THRESH) ? GTR_PEAK_THRESH / peak : 1.0f;
        gain_pk = (gp < gain_pk) ? gp : gain_pk + a_rel * (gp - gain_pk);

        y *= gain_pk;
        if      (y >  1.0f) y =  1.0f;   // the limiter has an attack time, so
        else if (y < -1.0f) y = -1.0f;   // fast transients can still poke through
        return y;
    }
};

// =============================================================================
// THE PATCHES
// =============================================================================
// saw/pulse/sub/noise  the DCO mixer, 0..1 each (they add up, then soft clip)
// pw                   pulse width, 0.5 = square; pwm = how far the LFO moves it
// cut                  octaves added to KNOB_1; res adds to KNOB_3
// env_vcf              octaves the envelope opens the filter (negative = closes it)
// a/d/r                x the times KNOB_5 sets; sus = level a held note settles to
// vca_env              0 = loudness from the string alone, 1 = from the envelope
// lfo_hz/vcf/pitch     the LFO's rate, its depth into the filter (octaves) and into pitch
// kybd                 the filter follows the note's pitch, 0..1
// life                 0..1 how much bloom and drift this patch gets (see LIFE above)
// trim                 patch level, set by measurement so the eight sit together
struct JunoPatch {
    float saw, pulse, sub, noise;
    float pw, pwm;
    float cut, res, env_vcf;
    float a, d, sus, r, vca_env;
    float lfo_hz, lfo_vcf, lfo_pitch;
    float kybd, life, trim;

    // A patch change slides, it does not jump: every number above walks to the new
    // patch's over PATCH_GLIDE_MS. (The struct is nothing but floats.)
    void GlideTo(const JunoPatch& t, float c) {
        float* now = (float*)this;
        const float* want = (const float*)&t;
        for (unsigned i = 0; i < sizeof(JunoPatch) / sizeof(float); i++) now[i] += c * (want[i] - now[i]);
    }
};

const JunoPatch PATCHES[NUM_PATCHES] = {
//    saw  pulse  sub  noise    pw   pwm    cut   res  env     a     d   sus     r vca_e  lfoHz lfoVcf lfoPit  kybd  life  trim
    { 0.70f, 0.50f, 0.30f, 0.00f, 0.50f, 0.10f, 2.60f, 0.0f, 1.30f, 1.0f, 1.0f, 0.60f, 1.0f, 0.35f, 0.35f, 0.15f, 0.002f, 0.40f, 1.00f, 1.00f },  // 1 POLYSYNTH
    { 0.80f, 0.45f, 0.00f, 0.00f, 0.50f, 0.35f, 2.40f, 0.1f, 0.70f, 3.0f, 2.0f, 0.80f, 2.5f, 0.80f, 0.50f, 0.10f, 0.003f, 0.30f, 1.00f, 1.12f },  // 2 STRINGS
    { 0.90f, 0.30f, 0.00f, 0.00f, 0.50f, 0.00f, 1.40f, 0.6f, 2.40f, 1.5f, 1.2f, 0.55f, 1.0f, 0.50f, 0.30f, 0.05f, 0.001f, 0.30f, 0.80f, 1.50f },  // 3 BRASS
    { 0.75f, 0.00f, 0.60f, 0.00f, 0.50f, 0.00f, 0.70f, 1.0f, 2.60f, 0.3f, 0.5f, 0.10f, 0.5f, 0.60f, 0.30f, 0.00f, 0.000f, 0.15f, 0.50f, 2.33f },  // 4 BASS
    { 0.00f, 0.80f, 0.25f, 0.00f, 0.50f, 0.50f, 2.00f, 0.2f, 0.40f, 5.0f, 3.0f, 0.85f, 3.0f, 0.90f, 0.25f, 0.20f, 0.004f, 0.30f, 1.00f, 1.27f },  // 5 PAD
    { 0.20f, 0.60f, 0.55f, 0.00f, 0.50f, 0.00f, 3.40f, 0.0f, 0.00f, 0.2f, 0.3f, 1.00f, 0.4f, 0.15f, 0.40f, 0.00f, 0.000f, 0.50f, 0.30f, 1.03f },  // 6 ORGAN
    { 0.85f, 0.00f, 0.00f, 0.04f, 0.50f, 0.00f, 0.90f, 1.8f, 1.00f, 1.0f, 2.0f, 0.70f, 1.5f, 0.50f, 0.40f, 1.60f, 0.000f, 0.20f, 0.80f, 2.44f },  // 7 SWEEP
    { 0.30f, 0.70f, 0.00f, 0.00f, 0.25f, 0.00f, 0.50f, 1.4f, 3.00f, 0.15f,0.35f,0.00f, 0.3f, 0.90f, 0.30f, 0.00f, 0.000f, 0.30f, 1.00f, 2.94f },  // 8 PLUCK
};

// =============================================================================
// 4/5/6 A JUNO VOICE: DCO -> VCF -> VCA
// =============================================================================
// polyBLEP: rounds off each waveform's jump by a fraction of a sample, so a
// bright note's edges do not fold back as aliasing.
inline float PolyBlep(float t, float dt) {
    if (t < dt)        { const float x = t / dt - 1.0f; return -x * x; }
    if (t > 1.0f - dt) { const float x = (t - 1.0f) / dt + 1.0f; return x * x; }
    return 0.0f;
}
inline float PolySaw(float ph, float dt) { return 2.0f * ph - 1.0f - PolyBlep(ph, dt); }

struct JunoVoice {
    float ph, dt, sub_ph, sub_dt;          // DCO
    float s[4], fb, g, g_target;           // VCF: four one-pole stages and its feedback
    float env, amp, sg, rel_lvl;           // envelope, VCA, steal fade, level when the note ended
    float bloom, drift, drift_t;           // LIFE: cents sharp from the pluck, and the slow wander
    float env0, bloom0;                    // the swing this note started with, and its bloom at that swing
    int   drift_n;                         // blocks until the drift is aimed somewhere new
    uint32_t rng;                          // this voice's own noise, so no two drift alike
    float w, vel, age, glide;
    int   stage;                           // 0 silent, 1 attack, 2 decay, 3 sustain, 4 release
    bool  on, steal;

    void Init(uint32_t seed) {
        rng = seed * 2654435761u + 12345u;
        ph = dt = sub_ph = sub_dt = 0.0f;
        for (int i = 0; i < 4; i++) s[i] = 0.0f;
        fb = 0.0f; g = g_target = 0.1f;
        env = amp = 0.0f; sg = 1.0f; rel_lvl = 0.0f;
        w = 1.0f; vel = 0.0f; age = 0.0f; glide = 110.0f;
        bloom = drift = drift_t = 0.0f; drift_n = 0; env0 = 0.0f; bloom0 = 0.0f;
        stage = 0; on = false; steal = false;
    }

    float Rand() { rng = rng * 1664525u + 1013904223u; return (float)(rng >> 8) * (1.0f / 16777216.0f); }

    // Key on: the DCOs and the filter start from rest, as a voice does when a key goes down
    void Strike() {
        ph = sub_ph = 0.0f;
        bloom = 0.0f; drift = 0.0f; drift_t = 0.0f; drift_n = 0; env0 = 0.0f; bloom0 = 0.0f;
        for (int i = 0; i < 4; i++) s[i] = 0.0f;
        fb = 0.0f; env = 0.0f; stage = 1; age = 0.0f; vel = 0.0f;
    }

    // One sample. pw: pulse width this block, noise: the shared noise source, res: resonance
    inline float Tick(const JunoPatch& P, float pw, float noise, float res) {
        ph += dt; if (ph >= 1.0f) ph -= 1.0f;
        const float saw = PolySaw(ph, dt);
        float x = P.saw * saw;
        if (P.pulse > 0.0f) {                                   // a pulse is two saws, a width apart
            float p2 = ph - pw; if (p2 < 0.0f) p2 += 1.0f;
            x += P.pulse * (saw - PolySaw(p2, dt) - (2.0f * pw - 1.0f));
        }
        if (P.sub > 0.0f) {                                     // the sub octave: a square
            sub_ph += sub_dt; if (sub_ph >= 1.0f) sub_ph -= 1.0f;
            float q2 = sub_ph - 0.5f; if (q2 < 0.0f) q2 += 1.0f;
            x += P.sub * (PolySaw(sub_ph, sub_dt) - PolySaw(q2, sub_dt));
        }
        x += P.noise * noise;
        g += VCF_GLIDE * (g_target - g);                        // 5: cutoff moves smoothly
        const float u = fastTanh(x - res * fb);                 // resonance, soft clipped: it cannot blow up
        s[0] += g * (u    - s[0]);
        s[1] += g * (s[0] - s[1]);
        s[2] += g * (s[1] - s[2]);
        s[3] += g * (s[2] - s[3]);
        fb = s[3];
        return s[3] * amp * sg;                                 // 6
    }

    inline void EnvTick(float a_rate, float d_rate, float sus, float r_rate) {
        switch (stage) {
            case 1: env += a_rate; if (env >= 1.0f) { env = 1.0f; stage = 2; } break;
            case 2: env += d_rate * (sus - env); if (env - sus < 0.002f) { env = sus; stage = 3; } break;
            case 4: env -= r_rate * env; if (env < 0.0004f) { env = 0.0f; stage = 0; } break;
            default: break;
        }
    }
};
JunoVoice voice[POLY_VOICES];
JunoPatch cur_patch = PATCHES[START_PATCH];     // the patch actually sounding, mid-slide

// 7 Chorus: one swept tap, as the BBD chorus was. Mode I is slow and shallow, II faster and deeper.
struct JunoChorus {
    float buf[CHORUS_BUF];
    int   wp;
    float c, s, k;                 // a rotating phasor: a sine without a sinf() per sample
    float mix, mix_target, fade;
    float base, depth, depth_target;

    void Init(float sr) {
        for (int i = 0; i < CHORUS_BUF; i++) buf[i] = 0.0f;
        wp = 0; c = 1.0f; s = 0.0f; k = 2.0f * PI_F * CHORUS_I_HZ / sr;
        mix = mix_target = 0.0f;
        fade = 1.0f / (CHORUS_FADE_MS * 0.001f * sr);
        base = CHORUS_BASE_MS * 0.001f * sr;
        depth = depth_target = CHORUS_I_MS * 0.001f * sr;
    }
    void SetMode(int mode, float sr) {                           // once per block
        const float n = 1.0f / sqrtf(c * c + s * s);             // keep the phasor on the unit circle
        c *= n; s *= n;
        mix_target = (mode == 0) ? 0.0f : CHORUS_MIX;
        const float hz = (mode == 2) ? CHORUS_II_HZ : CHORUS_I_HZ;
        k = 2.0f * PI_F * hz / sr;
        depth_target = ((mode == 2) ? CHORUS_II_MS : CHORUS_I_MS) * 0.001f * sr;
    }
    inline float Process(float x) {
        buf[wp] = x;
        const float cc = c - k * s; s += k * c; c = cc;           // the phasor turns one step
        if (mix < mix_target)      { mix += fade; if (mix > mix_target) mix = mix_target; }
        else if (mix > mix_target) { mix -= fade; if (mix < mix_target) mix = mix_target; }
        depth += 0.0005f * (depth_target - depth);
        float d = base + depth * s;
        if (d < 1.0f) d = 1.0f; else if (d > (float)(CHORUS_BUF - 2)) d = (float)(CHORUS_BUF - 2);
        const int   di = (int)d;
        const float df = d - (float)di;
        int r1 = wp - di;     if (r1 < 0) r1 += CHORUS_BUF;
        int r2 = r1 - 1;      if (r2 < 0) r2 += CHORUS_BUF;
        const float wet = buf[r1] + df * (buf[r2] - buf[r1]);
        wp = (wp + 1 == CHORUS_BUF) ? 0 : wp + 1;
        return x + mix * wet;
    }
};
JunoChorus chorus;

GateDetector  gate_det;
SimpleDcBlock dc_guitar, dc_out;
HiFiGuitar    guitar_lane_comp;
SynthDynamics synth_env;
Touch         touch;
float         duck_env = 0.0f, a_duck_att = 0.0f, a_duck_rel = 0.0f;
float         SEMI_RATIO[25];
uint32_t      noise_seed = 12345u;

float hp_x1 = 0, hp_y1 = 0, lp_y1 = 0;
float hp_a  = 0, lp_a  = 0, lp_b  = 1.0f;
const float gain = 2.0f;

float lfo_phase = 0.0f, arp_phase = 0.0f, lfo_in = 0.0f;
int   arp_step  = 0;

volatile int  juno_patch     = START_PATCH;
volatile int  chorus_mode    = 0;
volatile bool lfo_engaged    = false;
volatile bool arp_on         = false;
volatile bool harmony_on     = false;
volatile bool led2_state     = false;
volatile bool led1_state     = false;
volatile int  blink_count    = 0;
volatile bool blink_request  = false;

// =============================================================================
// 2 THE TRACKER  -  analysis runs in loop(), never in the audio callback
// =============================================================================
float             poly_ring[POLY_N];
volatile int      poly_wpos  = 0;
volatile uint32_t poly_count = 0;      // decimated samples written so far
volatile uint32_t poly_onset = 0;      // poly_count when the gate last opened
volatile bool     poly_gate  = false;
float    poly_re[POLY_N], poly_im[POLY_N];
float    poly_cos[POLY_N / 2], poly_sin[POLY_N / 2];
uint16_t poly_rev[POLY_N];
float    poly_a_hp = 0.0f, poly_b_lp = 1.0f;

// Published to the audio callback.
volatile float poly_freq[POLY_VOICES];
volatile float poly_weight[POLY_VOICES];
volatile bool  poly_on[POLY_VOICES];

volatile float poly_wob[POLY_VOICES];      // cents the tracker's own estimate is moving by, per voice
float    poly_fslow[POLY_VOICES];          // its slow average, to measure that against
int   poly_miss[POLY_VOICES];
float poly_pend_f[POLY_VOICES];
int   poly_pend_n[POLY_VOICES];
bool  poly_pend_seen[POLY_VOICES];

void PolyClear() {
    for (int v = 0; v < POLY_VOICES; v++) {
        poly_on[v] = false; poly_freq[v] = 110.0f; poly_weight[v] = 1.0f;
        poly_miss[v] = 0; poly_pend_n[v] = 0; poly_pend_f[v] = 0.0f;
        poly_wob[v] = 0.0f; poly_fslow[v] = 0.0f;
    }
}

void PolyInit(float sr) {
    for (int i = 0; i < POLY_N; i++) {
        poly_ring[i] = 0.0f;
        int r = 0;
        for (int b = 0; b < POLY_LOG2N; b++) if (i & (1 << b)) r |= 1 << (POLY_LOG2N - 1 - b);
        poly_rev[i] = (uint16_t)r;
    }
    for (int i = 0; i < POLY_N / 2; i++) {
        poly_cos[i] = cosf(2.0f * PI_F * (float)i / (float)POLY_N);
        poly_sin[i] = sinf(2.0f * PI_F * (float)i / (float)POLY_N);
    }
    poly_a_hp = expf(-2.0f * PI_F * POLY_HP_HZ / sr);
    poly_b_lp = 1.0f - expf(-2.0f * PI_F * POLY_LP_HZ / sr);
    PolyClear();
}

// In place, input already in bit-reversed order.
static void PolyFFT() {
    for (int len = 2, step = POLY_N / 2; len <= POLY_N; len <<= 1, step >>= 1) {
        int half = len >> 1;
        for (int i = 0; i < POLY_N; i += len) {
            for (int j = 0, k = 0; j < half; j++, k += step) {
                float wr = poly_cos[k], wi = -poly_sin[k];
                int a = i + j, b = a + half;
                float vr = poly_re[b] * wr - poly_im[b] * wi;
                float vi = poly_re[b] * wi + poly_im[b] * wr;
                poly_re[b] = poly_re[a] - vr; poly_im[b] = poly_im[a] - vi;
                poly_re[a] += vr;             poly_im[a] += vi;
            }
        }
    }
}

// Nearest peak to f, or -1. Peaks are in ascending order.
static int PolyFind(const float* pf, int np, float f) {
    float tol = f * POLY_HARM_TOL;
    const float bin = POLY_SR / (float)POLY_N;
    if (tol < bin) tol = bin;
    int best = -1; float bd = tol;
    for (int i = 0; i < np; i++) {
        if (pf[i] < f - tol) continue;
        if (pf[i] > f + tol) break;
        float d = fabsf(pf[i] - f);
        if (d <= bd) { bd = d; best = i; }
    }
    return best;
}

void PolyAnalyse() {
    static uint32_t last = 0;
    uint32_t c = poly_count;
    if ((uint32_t)(c - last) < POLY_HOP) return;
    last = c;

    if (!poly_gate) { PolyClear(); return; }

    // Only look at what has been played since the gate opened, so the tail
    // of the last chord cannot be read as part of this one.
    uint32_t since = c - poly_onset;
    if (since < POLY_MIN_WIN) return;
    int valid = (since > (uint32_t)POLY_N) ? POLY_N : (int)since;

    // Hann over the valid stretch, generated by rotation.
    int   start = poly_wpos;
    int   skip  = POLY_N - valid;
    float ang = 2.0f * PI_F / (float)valid;
    float cd = cosf(ang), sd = sinf(ang), cr = 1.0f, sr_ = 0.0f;
    for (int i = 0; i < POLY_N; i++) {
        float v = 0.0f;
        if (i >= skip) {
            v = poly_ring[(start + i) & (POLY_N - 1)] * (0.5f - 0.5f * cr);
            float t = cr * cd - sr_ * sd; sr_ = sr_ * cd + cr * sd; cr = t;
        }
        poly_re[poly_rev[i]] = v;
        poly_im[i] = 0.0f;
    }
    PolyFFT();

    const float bin  = POLY_SR / (float)POLY_N;
    const int   k_lo = (int)(0.9f * POLY_FMIN / bin);     // look for peaks from just under the lowest note
    const int   k_hi = (int)(POLY_TOP_HZ / bin);
    const float norm = 4.0f / (float)valid;
    float mx = 0.0f;
    for (int k = 0; k <= k_hi + 1; k++) {
        float m = sqrtf(poly_re[k] * poly_re[k] + poly_im[k] * poly_im[k]) * norm;
        poly_re[k] = m;
        if (k >= k_lo && m > mx) mx = m;
    }
    float thr = mx * POLY_PEAK_REL;
    if (thr < POLY_PEAK_ABS) thr = POLY_PEAK_ABS;

    // Peaks, interpolated on the log magnitude.
    float pf[POLY_PEAKS], ps[POLY_PEAKS];
    int   np = 0;
    for (int k = (k_lo < 1 ? 1 : k_lo); k <= k_hi && np < POLY_PEAKS; k++) {
        float m = poly_re[k];
        if (m < thr || m <= poly_re[k - 1] || m < poly_re[k + 1]) continue;
        float al = logf(poly_re[k - 1] + 1e-12f), be = logf(m), ga = logf(poly_re[k + 1] + 1e-12f);
        float den = al - 2.0f * be + ga;
        float p = (den != 0.0f) ? 0.5f * (al - ga) / den : 0.0f;
        if (p >  0.5f) p =  0.5f;
        if (p < -0.5f) p = -0.5f;
        pf[np] = ((float)k + p) * bin;
        ps[np] = sqrtf(m);            // compressed, so weak strings still count
        np++;
    }

    // Take the candidate whose partials add up to the most, strike its
    // partials out, and go again. A flat sum means the lower of two octave
    // candidates always wins.
    float nf[POLY_VOICES] = { 0 }, ns[POLY_VOICES] = { 0 };
    int   nn = 0;
    while (nn < POLY_VOICES) {
        int best = -1; float bs = 0.0f;
        for (int cnd = 0; cnd < np; cnd++) {
            if (ps[cnd] <= 0.0f || pf[cnd] < POLY_FMIN) continue;
            if (pf[cnd] > POLY_FMAX) break;
            float sum = 0.0f;
            for (int h = 1; h <= POLY_HARMS; h++) {
                float fh = pf[cnd] * (float)h;
                if (fh > POLY_TOP_HZ) break;
                int ix = PolyFind(pf, np, fh);
                if (ix >= 0) sum += ps[ix];
            }
            if (sum > bs) { bs = sum; best = cnd; }
        }
        if (best < 0) break;
        if (nn > 0 && bs < POLY_KEEP_REL * ns[0]) break;
        if (nn > 0 && bs < POLY_NOTE_REL * ns[0]) {
            // Too weak to start a voice, but enough to keep one that is
            // already sounding. Stops a quiet string flickering in and out.
            bool held = false;
            for (int v = 0; v < POLY_VOICES && !held; v++) {
                if (!poly_on[v]) continue;
                float fv = poly_freq[v];
                float r  = pf[best] > fv ? pf[best] / fv : fv / pf[best];
                if (r < POLY_MATCH) held = true;
            }
            if (!held) { ps[best] = 0.0f; continue; }
        }

        // Pitch from the first three partials; the fundamental alone is coarse
        // down low.
        float f0 = pf[best], fw = 0.0f, fa = 0.0f;
        for (int h = 1; h <= 3; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0 && ps[ix] > 0.0f) { fa += ps[ix] * pf[ix] / (float)h; fw += ps[ix]; }
        }
        nf[nn] = (fw > 0.0f) ? fa / fw : f0;
        ns[nn] = bs;
        nn++;
        for (int h = 1; f0 * (float)h <= POLY_TOP_HZ; h++) {
            int ix = PolyFind(pf, np, f0 * (float)h);
            if (ix >= 0) ps[ix] = 0.0f;
        }
    }

    // Hand the notes to the voices.
    bool used[POLY_VOICES];
    for (int n = 0; n < POLY_VOICES; n++) { used[n] = false; poly_pend_seen[n] = false; }

    for (int v = 0; v < POLY_VOICES; v++) {
        if (!poly_on[v]) continue;
        float fv = poly_freq[v];
        int hit = -1; float bd = POLY_MATCH;
        for (int n = 0; n < nn; n++) {
            if (used[n]) continue;
            float r = nf[n] > fv ? nf[n] / fv : fv / nf[n];
            if (r < bd) { bd = r; hit = n; }
        }
        if (hit >= 0) {
            used[hit] = true;
            float w = ns[hit] / ns[0];
            if (valid >= POLY_SETTLE) poly_freq[v] = nf[hit];
            // How far this frame's estimate sits from its own slow average: the wobble
            // the voice has to live with. Read in the callback to size its movement.
            const float lf = logf(nf[hit]) * 1.442695f;
            poly_fslow[v] += POLY_WOB_SLOW * (lf - poly_fslow[v]);
            const float dev = fabsf(1200.0f * (lf - poly_fslow[v]));
            poly_wob[v] += POLY_WOB_AVG * (dev - poly_wob[v]);
            poly_weight[v] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
            poly_miss[v]   = 0;
        } else {
            // A voice sitting on a partial of a note that has just resolved
            // underneath it was never a note: drop it now, not after the hold.
            bool partial = false;
            for (int n = 0; n < nn && !partial; n++) {
                float r = fv / nf[n];
                int   h = (int)(r + 0.5f);
                if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < POLY_HARM_TOL * (float)h) partial = true;
            }
            if (partial || ++poly_miss[v] > POLY_RELEASE) poly_on[v] = false;
        }
    }

    for (int n = 0; n < nn; n++) {
        if (used[n]) continue;
        // A partial of a lower note found this frame (often the 2nd or 3rd,
        // read a little off in a short window) is not a new note.
        bool partial = false;
        for (int m = 0; m < nn && !partial; m++) {
            if (m == n || nf[m] >= nf[n]) continue;
            float r = nf[n] / nf[m];
            int   h = (int)(r + 0.5f);
            float tol = POLY_HARM_TOL * (float)h + 0.5f * POLY_SR / (float)valid / nf[m];
            if (h >= 2 && h <= POLY_HARMS && fabsf(r - (float)h) < tol) partial = true;
        }
        if (partial) continue;
        int slot = -1, empty = -1;
        for (int q = 0; q < POLY_VOICES; q++) {
            if (poly_pend_n[q] == 0) { if (empty < 0) empty = q; continue; }
            float r = nf[n] > poly_pend_f[q] ? nf[n] / poly_pend_f[q] : poly_pend_f[q] / nf[n];
            if (r < POLY_MATCH && !poly_pend_seen[q]) { slot = q; break; }
        }
        if (slot < 0) {
            if (empty < 0) continue;
            slot = empty; poly_pend_n[slot] = 0;
        }
        poly_pend_f[slot] = nf[n];
        poly_pend_seen[slot] = true;
        if (++poly_pend_n[slot] >= POLY_CONFIRM) {
            // The free voice that has faded furthest, so a new note
            // rarely has to cut off one still ringing out.
            int pick = -1; float quiet = 1e9f;
            for (int q = 0; q < POLY_VOICES; q++)
                if (!poly_on[q] && voice[q].amp < quiet) { quiet = voice[q].amp; pick = q; }
            if (pick >= 0) {
                float w = ns[n] / ns[0];
                poly_freq[pick]   = nf[n];
                poly_wob[pick]    = 0.0f;
                poly_fslow[pick]  = logf(nf[n]) * 1.442695f;
                poly_weight[pick] = (w < POLY_WEIGHT_MIN) ? POLY_WEIGHT_MIN : (w > 1.0f ? 1.0f : w);
                poly_miss[pick]   = 0;
                poly_on[pick]     = true;
            }
            poly_pend_n[slot] = 0;
        }
    }
    for (int q = 0; q < POLY_VOICES; q++)
        if (!poly_pend_seen[q]) poly_pend_n[q] = 0;
}

// =============================================================================
// CONTROLS
// =============================================================================
inline float Pot(int k) {
    const float v = terrarium.Knob(k) * (1.0f / KNOB_FULL_SCALE);
    return (v > 1.0f) ? 1.0f : v;
}

// SWITCH_1 / SWITCH_2 scroll: every flip steps to the next option, either way,
// and the list wraps. Where the toggle sits at power-up means nothing.
void Scrolls() {
    static bool last1 = false, last2 = false, started = false;
    const bool s1 = terrarium.Switch(SWITCH_1), s2 = terrarium.Switch(SWITCH_2);
    if (!started) { last1 = s1; last2 = s2; started = true; return; }
    if (s1 != last1) { last1 = s1; juno_patch = (juno_patch + 1) % NUM_PATCHES; blink_count = juno_patch + 1; blink_request = true; }
    if (s2 != last2) { last2 = s2; chorus_mode = (chorus_mode + 1) % 3; blink_count = chorus_mode; blink_request = true; }
}

// FOOTSWITCH_1: tap = arp, hold = harmony.  FOOTSWITCH_2: tap = LFO, hold = momentary LFO.
void Footswitches() {
    static bool f1_was = false, f1_held = false, f2_was = false, f2_held = false, arp_was = false;
    static uint32_t f1_t = 0, f2_t = 0;
    const bool f1 = terrarium.FootswitchPressed(FOOTSWITCH_1);
    const bool f2 = terrarium.FootswitchPressed(FOOTSWITCH_2);
    const uint32_t now = millis();
    if (f1 && !f1_was) { f1_t = now; f1_held = false; }
    if (f1 && !f1_held && now - f1_t >= (uint32_t)HOLD_THRESHOLD_MS) {
        f1_held = true; harmony_on = true; arp_was = arp_on; arp_on = false;
    }
    if (!f1 && f1_was) {
        if (f1_held) { harmony_on = false; arp_on = arp_was; } else arp_on = !arp_on;
        f1_held = false;
    }
    if (f2 && !f2_was) { f2_t = now; f2_held = false; }
    if (f2 && !f2_held && now - f2_t >= (uint32_t)HOLD_THRESHOLD_MS) { f2_held = true; lfo_engaged = true; }
    if (!f2 && f2_was) {
        if (f2_held) lfo_engaged = false; else lfo_engaged = !lfo_engaged;
        f2_held = false;
    }
    f1_was = f1; f2_was = f2;
}

// =============================================================================
// AUDIO
// =============================================================================
void AudioCallback(float** in, float** out, size_t size) {
    terrarium.Process();
    Scrolls();
    Footswitches();

    static float cut_sm = 0.5f, res_sm = 0.0f, touch_sm = 0.5f, envk_sm = 0.5f;
    static float guitar_mix_sm = 0.0f, synth_vol_sm = 0.5f, lfo_amt = 0.0f;
    cut_sm        += 0.05f * (Pot(KNOB_1) - cut_sm);
    guitar_mix_sm += 0.05f * (Pot(KNOB_2) - guitar_mix_sm);
    res_sm        += 0.05f * (Pot(KNOB_3) - res_sm);
    touch_sm      += 0.05f * (Pot(KNOB_4) - touch_sm);
    envk_sm       += 0.05f * (Pot(KNOB_5) - envk_sm);
    synth_vol_sm  += 0.05f * (Pot(KNOB_6) - synth_vol_sm);

    const float blk_s = (float)size / sample_rate;
    cur_patch.GlideTo(PATCHES[juno_patch], 1.0f - expf(-blk_s / (PATCH_GLIDE_MS * 0.001f)));
    const JunoPatch& P = cur_patch;
    const bool  fast   = terrarium.Switch(SWITCH_4);
    guitar_lane_comp.lead = !terrarium.Switch(SWITCH_3);
    chorus.SetMode(chorus_mode, sample_rate);

    static bool arp_reset = false, repick = false;

    // The tracker's voices for this block, lowest pitch first
    float tf[POLY_VOICES], tw[POLY_VOICES];
    bool  ton[POLY_VOICES];
    int   order[POLY_VOICES];
    int   na = 0;
    for (int v = 0; v < POLY_VOICES; v++) {
        ton[v] = poly_on[v]; tf[v] = poly_freq[v]; tw[v] = poly_weight[v];
        order[v] = 0;
    }
    for (int v = 0; v < POLY_VOICES; v++) {
        if (!ton[v]) continue;
        int k = na++;
        while (k > 0 && tf[order[k - 1]] > tf[v]) { order[k] = order[k - 1]; k--; }
        order[k] = v;
    }

    // ---- LFO and arp, once per block ----------------------------------------
    const float lfo_hz = P.lfo_hz * (fast ? LFO_FAST_X : 1.0f);
    lfo_phase += lfo_hz * blk_s; if (lfo_phase >= 1.0f) lfo_phase -= 1.0f;
    const float lfo = (lfo_phase < 0.5f) ? 4.0f * lfo_phase - 1.0f : 3.0f - 4.0f * lfo_phase;   // triangle
    lfo_amt += (blk_s / (LFO_FADE_MS * 0.001f)) * ((lfo_engaged ? 1.0f : 0.0f) - lfo_amt);
    if (lfo_amt < 0.0f) lfo_amt = 0.0f; else if (lfo_amt > 1.0f) lfo_amt = 1.0f;
    lfo_in = lfo * lfo_amt;

    const bool arp_chord = arp_on && na > 1;
    const int  arp_len   = arp_chord ? na : ARP_STEPS;
    if (arp_on) {
        if (arp_reset) { arp_step = 0; arp_phase = 0.0f; }
        arp_phase += ARP_HZ * (fast ? LFO_FAST_X : 1.0f) * blk_s;
        if (arp_phase >= 1.0f) { arp_phase -= 1.0f; arp_step++; }
        if (arp_step >= arp_len) arp_step = 0;
        led1_state = (arp_step == 0 && arp_phase < 0.5f);
    } else {
        led1_state = harmony_on;
    }
    arp_reset = false;

    float pitch_mul = harmony_on ? SEMI_RATIO[HARMONY_SEMITONES] : 1.0f;
    pitch_mul *= 1.0f + P.lfo_pitch * lfo_in;
    if (arp_on && !arp_chord) pitch_mul *= SEMI_RATIO[ARP_PATTERN[arp_step]];

    // ---- envelope rates and the filter's dial, once per block ----------------
    const float a_ms = RateMap(envk_sm, ENV_ATTACK_MIN_MS, ENV_ATTACK_MAX_MS) * P.a;
    const float d_ms = RateMap(envk_sm, ENV_DECAY_MIN_MS,  ENV_DECAY_MAX_MS)  * P.d;
    const float r_ms = RateMap(envk_sm, ENV_REL_MIN_MS,    ENV_REL_MAX_MS)    * P.r;
    const float a_rate = 1.0f / (a_ms * 0.001f * sample_rate);
    const float d_rate = 1.0f - expf(-1.0f / (d_ms * 0.001f * sample_rate));
    const float r_rate = 1.0f - expf(-1.0f / (r_ms * 0.001f * sample_rate));
    const float sus    = P.sus * (ENV_SUS_MIN + (ENV_SUS_MAX - ENV_SUS_MIN) * envk_sm);
    const float res    = VCF_RES_MAX * res_sm + P.res;
    const float cut_oct = VCF_MAX_OCT * cut_sm + P.cut + P.lfo_vcf * lfo_in;
    const float pw      = fminf(0.92f, fmaxf(0.08f, P.pw + 0.4f * P.pwm * lfo_in));
    const float vel_now = touch.Velocity();
    const float env_now = synth_env.env;        // the string's swing, not scaled to how hard you play
    const int   drift_hold = (int)(1.0f / (DRIFT_HZ * blk_s) + 0.5f);     // blocks between new aims
    const float drift_glide = 3.0f / (float)(drift_hold > 1 ? drift_hold : 1);
    const float two_pi_log2e_over_fs = 2.0f * PI_F * 1.442695f / sample_rate;

    for (int v = 0; v < POLY_VOICES; v++) {
        JunoVoice& V = voice[v];
        if (ton[v]) {
            if (!V.on) {
                // A voice still sounding its last note fades out first, so the restart cannot click
                if (V.steal && V.sg <= 0.0f) { V.amp = 0.0f; V.sg = 1.0f; V.steal = false; }
                if (V.amp > VOICE_SILENT) V.steal = true;
                else { V.on = true; V.steal = false; V.sg = 1.0f; V.amp = 0.0f; V.Strike(); }
            } else if (repick) {
                V.stage = 1; V.age = 0.0f; V.vel = 0.0f;        // struck again: a new envelope
            }
        } else if (V.on) {
            V.on = false; V.rel_lvl = synth_env.level; V.stage = 4;    // the note is gone: release
        }
        if (ton[v] && V.on) {
            V.glide = tf[v];
            V.w     = (arp_chord && v != order[arp_step]) ? 0.0f : tw[v];
            if (V.age < TOUCH_CAPTURE_MS * 0.001f) {
                const float vl = vel_now * tw[v];
                if (vl > V.vel) V.vel = vl;
                const float e = env_now * V.w;              // the swing this pluck started with
                if (e > V.env0) {
                    V.env0 = e;
                    float a = e * (1.0f / BLOOM_FULL_LEVEL);
                    if (a > 1.0f) a = 1.0f;
                    V.bloom0 = BLOOM_CENTS * P.life * a * a;
                }
            }
            V.age += blk_s;
        } else {
            if (!ton[v]) V.steal = false;
            if (V.amp < 0.0001f && V.env <= 0.0f) continue;
        }
        // LIFE 1: the pluck's bloom. Its size comes from the swing the note started
        // with, squared, and it settles as that swing dies away - also squared.
        if (V.env0 > 1.0e-4f) {
            float r = env_now * V.w / V.env0;
            if (r > 1.0f) r = 1.0f;
            V.bloom = V.bloom0 * r * r;
        } else V.bloom = 0.0f;
        // LIFE 2: a slow wander, as wide as the wobble the tracker is showing
        float want = DRIFT_K * P.life * poly_wob[v];
        if (want > DRIFT_MAX_CENTS) want = DRIFT_MAX_CENTS;
        if (--V.drift_n <= 0) { V.drift_t = want * (2.0f * V.Rand() - 1.0f); V.drift_n = drift_hold; }
        V.drift += drift_glide * (V.drift_t - V.drift);

        const float f = V.glide * pitch_mul * Exp2f((V.bloom + V.drift) * (1.0f / 1200.0f));
        V.dt     = f / sample_rate;
        V.sub_dt = V.dt / (float)(1 << DCO_SUB_OCT);
        // 5: where this note's filter sits - the dial, the envelope, your pick and the note's pitch
        const float env_d = P.env_vcf * (TOUCH_ENV_MIN + (1.0f - TOUCH_ENV_MIN) * (1.0f - touch_sm + touch_sm * V.vel));
        float oct = cut_oct + env_d * V.env + TOUCH_CUT_OCT * touch_sm * V.vel
                  + P.kybd * (logf(f / 110.0f) * 1.442695f);
        float fc = VCF_MIN_HZ * Exp2f(oct);
        if (fc > VCF_CEIL_HZ) fc = VCF_CEIL_HZ;
        // each of the four stages: g = 1 - exp(-2 pi fp / fs), fp set so the cascade
        // turns over at fc
        V.g_target = 1.0f - Exp2f(-VCF_TUNE * fc * two_pi_log2e_over_fs);
        if (V.g_target > VCF_G_MAX) V.g_target = VCF_G_MAX;
    }
    repick = false;

    const float a_vatt = 1.0f - expf(-1.0f / (VOICE_ATT_MS * 0.001f * sample_rate));
    const float a_vrel = 1.0f - expf(-1.0f / (VOICE_REL_MS * 0.001f * sample_rate));
    const float steal_step = 1.0f / (VOICE_STEAL_MS * 0.001f * sample_rate);
    const float bus_target = ((na > 1 && !arp_chord) ? SYNTH_MIX / sqrtf((float)na) : SYNTH_MIX) * P.trim;

    static float bus_gain = SYNTH_MIX;
    static float p_hx1 = 0, p_hy1 = 0, p_hx2 = 0, p_hy2 = 0, p_l1 = 0, p_l2 = 0;
    static int   p_dec = 0;
    static bool  last_gate = false;

    for (size_t i = 0; i < size; i++) {

        // ---- 0 clean-up -----------------------------------------------------
        const float x    = in[0][i] * gain;
        const float y_hp = hp_a * (hp_y1 + x - hp_x1);
        hp_x1 = x; hp_y1 = y_hp;
        const float y_lp = lp_b * y_hp + lp_a * lp_y1;
        lp_y1 = y_lp;

        // ---- 1 gate and pick detector ---------------------------------------
        const bool gate  = gate_det.Process(y_lp);
        const bool onset = gate && !last_gate;
        last_gate = gate;

        // ---- 2 tracker feed: hum cut, band limit, every 4th sample ----------
        const float h1 = poly_a_hp * (p_hy1 + y_lp - p_hx1); p_hx1 = y_lp; p_hy1 = h1;
        const float h2 = poly_a_hp * (p_hy2 + h1   - p_hx2); p_hx2 = h1;   p_hy2 = h2;
        p_l1 += poly_b_lp * (h2   - p_l1);
        p_l2 += poly_b_lp * (p_l1 - p_l2);
        if (onset) poly_onset = poly_count;
        if (++p_dec >= POLY_DEC) {
            p_dec = 0;
            const int w = poly_wpos;
            poly_ring[w] = p_l2;
            poly_wpos  = (w + 1) & (POLY_N - 1);
            poly_count = poly_count + 1;
        }
        poly_gate = gate;

        // ---- 3 loudness ------------------------------------------------------
        synth_env.Process(y_lp);
        if (touch.Process(y_lp) && gate) { repick = true; poly_onset = poly_count; }
        if (onset) arp_reset = true;
        const float lvl = synth_env.level;

        // ---- 4/5/6 the voices ------------------------------------------------
        noise_seed = noise_seed * 1664525u + 1013904223u;
        const float noise = noise_lp.processLP((float)(int32_t)noise_seed * (1.0f / 2147483648.0f));
        float bus = 0.0f;
        for (int v = 0; v < POLY_VOICES; v++) {
            JunoVoice& V = voice[v];
            V.EnvTick(a_rate, d_rate, sus, r_rate);
            float tgt;
            if (V.on)                tgt = lvl * V.w * (1.0f - P.vca_env + P.vca_env * V.env);
            else if (V.stage == 4)   tgt = V.rel_lvl * V.w * V.env;
            else                     tgt = 0.0f;
            if (tgt <= 0.0f && V.amp < 0.0001f) V.amp = 0.0f;
            else V.amp += (tgt > V.amp ? a_vatt : a_vrel) * (tgt - V.amp);
            if (V.steal && V.sg > 0.0f) { V.sg -= steal_step; if (V.sg < 0.0f) V.sg = 0.0f; }
            if (V.amp * V.sg > 1.0e-6f) bus += V.Tick(P, pw, noise, res);
        }
        bus_gain += 0.002f * (bus_target - bus_gain);
        bus *= bus_gain;

        // ---- 7 chorus, 8 output filters, 9 level ------------------------------
        bus = chorus.Process(bus);
        bus = filt_out_hp.processHP(bus);
        bus = filt_out_lp.processLP(bus);
        const float synth_out = bus * synth_vol_sm * SYNTH_TRIM;

        // ---- 10 guitar lane, 11 duck ------------------------------------------
        float guitar_lane = 0.0f;
        if (guitar_mix_sm > 0.001f) {
            guitar_lane = guitar_lane_comp.Process(y_lp);
            guitar_lane = dc_guitar.Process(guitar_lane);
#if DUCK_ON
            const float sc = fabsf(synth_out);
            duck_env += (sc > duck_env ? a_duck_att : a_duck_rel) * (sc - duck_env);
            guitar_lane *= 1.0f / (1.0f + DUCK_AMOUNT * duck_env);
#endif
        }

        // ---- 12 mix ------------------------------------------------------------
        float final_mix = synth_out + guitar_lane * guitar_mix_sm;
        final_mix = dc_out.Process(final_mix);
        final_mix = fastTanh(final_mix);
        out[0][i] = final_mix;
        out[1][i] = final_mix;
    }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
    DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sample_rate = DAISY.get_samplerate();

    hp_a = expf(-2.0f * PI_F * 20.0f    / sample_rate);
    lp_a = expf(-2.0f * PI_F * 18000.0f / sample_rate);
    lp_b = 1.0f - lp_a;

    for (int i = 0; i < 25; i++) SEMI_RATIO[i] = powf(2.0f, (float)i / 12.0f);

    terrarium.Init();
    terrarium.UseFootswitch1ForBypass(false);     // FOOTSWITCH_1 is the arp, not a bypass
    terrarium.SetEffectOn(false);                 // LED_1 is the arp's, not the bypass's

    gate_det.Init(sample_rate);
    PolyInit(sample_rate);
    for (int v = 0; v < POLY_VOICES; v++) voice[v].Init((uint32_t)(v + 1));
    dc_guitar.Init(sample_rate);
    dc_out.Init(sample_rate);
    a_duck_att = 1.0f - expf(-1.0f / (DUCK_ATT_MS * 0.001f * sample_rate));
    a_duck_rel = 1.0f - expf(-1.0f / (DUCK_REL_MS * 0.001f * sample_rate));

    guitar_lane_comp.Init(sample_rate);
    synth_env.Init(sample_rate);
    touch.Init(sample_rate);
    chorus.Init(sample_rate);

    filt_out_hp.init(); filt_out_hp.set(SYNTH_OUT_HP_HZ, sample_rate);
    filt_out_lp.init(); filt_out_lp.set(SYNTH_OUT_LP_HZ, sample_rate);
    noise_lp.init();    noise_lp.set(DCO_NOISE_LP, sample_rate);

    DAISY.begin(AudioCallback);
}

void loop() {
    PolyAnalyse();        // returns at once unless a hop of new samples is waiting
    terrarium.Poll();

    // LED_2 blinks the patch number after a change (and the chorus mode: 0 blinks = off)
    static uint32_t blink_start = 0;
    static int      blinks = 0;
    const uint32_t now = millis();
    if (blink_request) { blink_request = false; blink_start = now; blinks = blink_count; }
    const uint32_t t = now - blink_start, span = (uint32_t)blinks * 2u * 160u;
    led2_state = (blinks > 0 && t < span) ? ((t / 160u) % 2u == 0u) : false;
    terrarium.SetLed(LED_2, led2_state);
    terrarium.SetLed(LED_1, led1_state);
}
