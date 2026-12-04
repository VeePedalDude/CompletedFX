// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
/**
 * ============================================================================
 * FM GUITAR SYNTH  -  POLYPHONIC, YM2612 STYLE
 * ============================================================================
 *
 * An FFT in loop() finds up to six notes; each gets a four-operator FM voice
 * wired in one of the YM2612's eight algorithms (six channels, like the chip).
 * How hard a note is picked sets how far its modulators are driven, so hard
 * notes are bright and soft ones are close to a sine. A re-pick of a ringing
 * note restarts the brightness contour.
 *
 * KNOBS:
 *   A1 - FM depth         modulation index: CCW near-sine, CW full patch
 *   A2 - Guitar volume    compressed lead voice, summed clean at the output
 *   A3 - Touch            CCW = every note at the A1 depth; CW = depth follows
 *                         picking strength (and each note's share of a chord)
 *   A4 - Rate             vibrato, index LFO and arp speed
 *   A5 - Contour          how long the modulators take to die away after the
 *                         pick: CCW a short blip, CW held for the whole note
 *   A6 - Synth volume
 *
 * SWITCHES:
 *   D10 (SW1) - Vibrato on/off
 *   D9  (SW2) - Delay on/off
 *   D8  (SW3) - Guitar lane voice: off = lead, on = clean
 *   D7  (SW4) - Patch advance (rising edge steps forward):
 *               1 electric piano, 2 slap bass, 3 brass, 4 bell,
 *               5 organ, 6 two-operator (VRC7 style, half-sine modulator)
 *   D26 (SW5) - LFO -> FM depth: tap toggles, hold = momentary
 *   D25 (SW6) - Arp / harmony: tap = arp over the held notes (0/7/12 on
 *               a single note), hold = harmony (a fifth up) momentary
 *
 * LEDS:
 *   D23 - Patch blink confirm, otherwise pulses with the LFO when engaged
 *   D22 - Arp cycle pulse, solid during a harmony hold
 *
 * Guitar conditioning and pitch tracking from the Console Guitar Synth,
 * based on original by John Summers
 * https://www.youtube.com/@johnsummers7121
 * ============================================================================
 */

#include "DaisyDuino.h"
#include <math.h>

// =============================================================================
// PIN DEFINITIONS
// =============================================================================

#define SW1_PIN D10  // Vibrato
#define SW2_PIN D9   // Delay
#define SW3_PIN D8   // Guitar lane: lead / clean
#define SW4_PIN D7   // Patch advance (rising edge advances)
#define SW5_PIN D26  // LFO -> FM depth: tap toggles, hold = momentary
#define SW6_PIN D25  // Arp/harmony: tap = arp toggle, hold = harmony momentary
#define LED_PIN D23  // Patch blink confirm / LFO pulse when engaged
#define ARP_LED_PIN D22  // Arp cycle pulse / harmony solid on

#define DELAY_BUFFER_SIZE 24000
#define DELAY_FADE_MS     10.0f    // the repeats fade in / out this fast when D9 is flipped

// =============================================================================
// FM ENGINE
// =============================================================================
#define FM_OPS              4
#define FM_TABLE_BITS      11       // sine table, linearly interpolated
#define FM_TABLE           (1 << FM_TABLE_BITS)
#define FM_INDEX_MAX        0.8f    // modulator swing in cycles at level 1, A1 full
#define FM_FB_MAX           2.0f    // feedback 7 on the chip is 4 pi = 2 cycles
#define FM_OVERSAMPLE       2       // operators at 96 kHz; 1 = 48 kHz, more fold-back
#define FM_AMP_ATT_MS       3.0f    // a voice coming in
#define FM_AMP_REL_MS     140.0f    // ...and letting go
#define FM_STEAL_MS         3.0f    // a voice still sounding fades out this fast before it takes a new note
#define FM_SILENT           0.003f  // below this level a voice can restart at once
#define FM_MIX              0.8f    // voice bus level; divided by sqrt(voices)
#define FM_OUT_LP_HZ     9000.0f    // output filter, as the console had
#define FM_OUT_HP_HZ       30.0f

// Contour (A5)
#define CONTOUR_MIN_MS     60.0f    // modulator decay, A5 fully CCW
#define CONTOUR_MAX_MS   3000.0f    // ...near fully CW
#define CONTOUR_HOLD        0.96f   // above this the modulators do not decay

// Touch (A3)
#define TOUCH_LO            0.04f   // picking level read as softest
#define TOUCH_HI            0.50f   // ...and as hardest
#define TOUCH_FLOOR         0.06f   // depth left for the softest note at A3 full
#define TOUCH_CAPTURE_MS   20.0f    // how long a new note keeps reading the pick
#define TOUCH_HOLD_MS     150.0f    // peak hold on the pick level
#define PICK_RATIO          1.7f    // jump in level that counts as a new pick
#define PICK_FLOOR          0.01f
#define PICK_HOLDOFF_MS    80.0f

// LFO -> depth (SW5)
#define LFO_DEPTH_FLOOR     0.15f   // depth at the bottom of the sweep

// =============================================================================
// GUITAR LANE (A2)
// =============================================================================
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

// =============================================================================
// SIDECHAIN DUCK
// =============================================================================
#define DUCK_ON             1
#define DUCK_AMOUNT         2.2f    // 0 = off; higher ducks the lane harder
#define DUCK_ATT_MS         5.0f
#define DUCK_REL_MS       150.0f


// =============================================================================
// RATE (A4)
// =============================================================================
#define RATE_VIB_MIN      2.5f    // vibrato, A4 fully CCW
#define RATE_VIB_MAX      9.0f    // ...fully CW
#define RATE_LFO_MIN      0.25f   // depth LFO, A4 fully CCW
#define RATE_LFO_MAX      5.0f
#define RATE_ARP_MIN      6.0f    // arp steps per second, A4 fully CCW
#define RATE_ARP_MAX     60.0f    // ...fully CW (one NTSC frame per step)
#define VIB_DEPTH         0.012f  // about 20 cents each way

#define SYNTH_TRIM        0.75f

// Arp (D25 tap) / harmony (D25 hold)
#define HARMONY_SEMITONES  7
#define ARP_STEPS          3
const int ARP_PATTERN[ARP_STEPS] = { 0, 7, 12 };

#define HOLD_THRESHOLD_MS  250

#define POT_BITS   12
#define POT_MAX    4095.0f

// =============================================================================
// GATE DETECTION
// =============================================================================
#define GATE_ATT_MS      1.0f     // follower attack
#define GATE_REL_MS    120.0f     // follower release
#define GATE_OPEN_THR    0.020f   // level that opens the gate
#define GATE_CLOSE_THR   0.010f   // level that closes it (hysteresis)
#define GATE_MIN_ON_MS  40.0f
#define GATE_GAIN_ATT_MS  5.0f
#define GATE_GAIN_REL_MS 60.0f


// =============================================================================
// DYNAMICS
// =============================================================================
#define ENV_ATT_MS        1.5f    // follower attack
#define ENV_REL_MS      320.0f    // follower release
#define ENV_REF_REL_MS 1500.0f    // reference (playing-level) release
#define ENV_REF_MIN       0.02f   // quietest reference - stops noise blooming
#define ENV_FLOOR         0.002f  // below this the voice is silent

inline float fastTanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

// =============================================================================
// DC BLOCKER
// =============================================================================
struct SimpleDcBlock {
    float x1, y1, r;
    void Init(float sr, float fc = 15.0f) { x1 = y1 = 0.0f; r = expf(-2.0f * PI_F * fc / sr); }
    float Process(float x) { float y = x - x1 + r * y1; x1 = x; y1 = y; return y; }
};

// =============================================================================
// GATE DETECTOR
// =============================================================================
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

// =============================================================================
// POLYPHONIC TRACKER
// =============================================================================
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

struct OnePole {
    float a, b, y;
    void init() { a = 0.0f; b = 1.0f; y = 0.0f; }
    void set(float fc, float fs) { a = expf(-2.0f * PI_F * fc / fs); b = 1.0f - a; }
    float processLP(float x) { y = b * x + a * y; return y; }
    float processHP(float x) { y = b * x + a * y; return x - y; }
};
OnePole filt_out_hp, filt_out_lp;

float sample_rate;

DSY_SDRAM_BSS float delay_buffer[DELAY_BUFFER_SIZE];
int delay_write_pos = 0;

const float gain = 2.0f;
float hp_x1 = 0, hp_y1 = 0, lp_y1 = 0;
float hp_a  = 0, lp_a  = 0, lp_b  = 1.0f;

float vibrato_phase = 0.0f;
float lfo_phase     = 0.0f;
float arp_phase     = 0.0f;
int   arp_step      = 0;

volatile int potA1_raw = 2048;
volatile int potA2_raw = 0;
volatile int potA3_raw = 2048;
volatile int potA4_raw = 2048;
volatile int potA5_raw = 2048;
volatile int potA6_raw = 2048;

volatile bool vibrato_on      = false;
volatile bool delay_on        = false;
volatile bool gtr_clean       = false;
volatile int  fm_patch        = 0;
volatile bool lfo_mod_engaged = false;
volatile bool lfo_led_state   = false;
volatile bool arp_on          = false;
volatile bool harmony_on      = false;
volatile bool arp_led_state   = false;

GateDetector  gate_det;
SimpleDcBlock dc_guitar, dc_out;
float         duck_env = 0.0f, a_duck_att = 0.0f, a_duck_rel = 0.0f;

struct ConsoleDelay {
    int   tap_positions[3];
    float tap_gains[3];
    float feedback;
    int   delay_time;
    bool  active;
    float mix, mix_step;              // 0 = off, 1 = on, ramped so a flip can't click

    void Init(float sr) {
        delay_time         = (int)(sr * 0.125f);
        tap_positions[0]   = delay_time;
        tap_positions[1]   = delay_time * 2;
        tap_positions[2]   = delay_time * 3;
        tap_gains[0]       = 12.0f / 15.0f;
        tap_gains[1]       =  6.0f / 15.0f;
        tap_gains[2]       =  3.0f / 15.0f;
        feedback           = 0.0f;
        active             = false;
        mix                = 0.0f;
        mix_step           = 1.0f / (DELAY_FADE_MS * 0.001f * sr);
    }

    float Process(float in, float* buf, int& wpos) {
        if (active) { mix += mix_step; if (mix > 1.0f) mix = 1.0f; }
        else        { mix -= mix_step; if (mix < 0.0f) mix = 0.0f; }
        if (mix <= 0.0f) {
            buf[wpos] = fastTanh(in) * 0.95f;
            wpos = (wpos + 1) % DELAY_BUFFER_SIZE;
            return in;
        }

        float wet = 0.0f;
        for (int t = 0; t < 3; t++) {
            int r = wpos - tap_positions[t];
            if (r < 0) r += DELAY_BUFFER_SIZE;
            wet += buf[r] * tap_gains[t];
        }

        int fb_read = wpos - delay_time;
        if (fb_read < 0) fb_read += DELAY_BUFFER_SIZE;
        float fb_sample = buf[fb_read] * feedback;

        buf[wpos] = fastTanh(in + fb_sample) * 0.95f;
        wpos = (wpos + 1) % DELAY_BUFFER_SIZE;

        return in + mix * (fastTanh(in + wet) - in);
    }
};

// Exponential knob map
inline float RateMap(float t, float lo, float hi) {
    return lo * powf(hi / lo, t);
}

// =============================================================================
// HI-FI GUITAR LANE
// =============================================================================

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
// DYNAMICS  -  loudness follows the string
// =============================================================================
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

// =============================================================================
// TOUCH  -  how hard, and when, the strings are picked
// =============================================================================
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

// =============================================================================
// FM PATCHES
// =============================================================================
// Operators are numbered as on the chip: 1 has the feedback loop.
//   alg 0: 1>2>3>4          alg 4: (1>2) + (3>4)
//   alg 1: (1+2)>3>4        alg 5: 1>(2,3,4)
//   alg 2: (1+(2>3))>4      alg 6: (1>2) + 3 + 4
//   alg 3: ((1>2)+3)>4      alg 7: 1 + 2 + 3 + 4
//
// mul     frequency multiple, as the chip's MUL (0.5, 1..15)
// cents   detune
// lvl     carrier: output level. modulator: share of the full index
// bright  how much of lvl answers to the depth controls (modulators: all of it)
// dec     contour time against A5 (0 = does not decay)
// sus     level the contour settles to
// trim    patch level, set by measurement so the six sit together

struct FmOp    { float mul, cents, lvl, bright, dec, sus; };
struct FmPatch { uint8_t alg, fb, half; float trim; FmOp op[FM_OPS]; };

#define NUM_PATCHES 6
const FmPatch PATCHES[NUM_PATCHES] = {
    // 1 electric piano: a tine pair and a body pair
    { 4, 2, 0, 1.23f, { { 14.0f,  0.0f, 0.22f, 1.0f, 0.25f, 0.00f },
                       {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f },
                       {  1.0f,  0.0f, 0.55f, 1.0f, 1.00f, 0.25f },
                       {  1.0f,  4.0f, 1.00f, 0.0f, 0.00f, 1.00f } } },
    // 2 slap bass: the serial stack
    { 0, 4, 0, 0.80f, { {  1.0f,  0.0f, 0.55f, 1.0f, 0.60f, 0.30f },
                       {  3.0f,  0.0f, 0.30f, 1.0f, 0.30f, 0.10f },
                       {  1.0f,  0.0f, 0.70f, 1.0f, 0.80f, 0.35f },
                       {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f } } },
    // 3 brass
    { 3, 4, 0, 0.80f, { {  1.0f,  0.0f, 0.55f, 1.0f, 1.00f, 0.60f },
                       {  1.0f,  0.0f, 0.55f, 1.0f, 1.00f, 0.60f },
                       {  2.0f,  3.0f, 0.30f, 1.0f, 0.70f, 0.50f },
                       {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f } } },
    // 4 bell
    { 4, 0, 0, 1.06f, { {  7.0f,  0.0f, 0.60f, 1.0f, 1.00f, 0.00f },
                       {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f },
                       { 11.0f,  0.0f, 0.35f, 1.0f, 0.40f, 0.00f },
                       {  4.0f,  5.0f, 0.40f, 0.6f, 1.50f, 0.00f } } },
    // 5 organ: four drawbars, the upper ones on the depth controls
    { 7, 3, 0, 1.62f, { {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f },
                       {  2.0f,  2.0f, 0.60f, 0.7f, 0.00f, 1.00f },
                       {  3.0f, -2.0f, 0.40f, 0.9f, 0.00f, 1.00f },
                       {  4.0f,  0.0f, 0.30f, 1.0f, 0.50f, 0.30f } } },
    // 6 two operators, half-sine modulator with heavy feedback
    { 4, 4, 1, 0.70f, { {  2.0f,  0.0f, 0.75f, 1.0f, 1.00f, 0.30f },
                       {  1.0f,  0.0f, 1.00f, 0.0f, 0.00f, 1.00f },
                       {  1.0f,  0.0f, 0.00f, 1.0f, 0.00f, 1.00f },
                       {  1.0f,  0.0f, 0.00f, 0.0f, 0.00f, 1.00f } } },
};

// Which operators are heard, per algorithm (bit 0 = operator 1).
const uint8_t FM_CARRIERS[8] = { 0x8, 0x8, 0x8, 0x8, 0xA, 0xE, 0xE, 0xF };

float fm_sin[FM_TABLE + 1];
float fm_norm[NUM_PATCHES];

inline float fmSin(float ph) {
    float x = (ph + 8.0f) * (float)FM_TABLE;     // the bias keeps it positive
    int   i = (int)x;
    float f = x - (float)i;
    i &= FM_TABLE - 1;
    return fm_sin[i] + f * (fm_sin[i + 1] - fm_sin[i]);
}

struct FmVoice {
    float ph[FM_OPS], inc[FM_OPS], L[FM_OPS], Ls[FM_OPS];
    float fb1, fb2, fbd, fbds;
    float amp, w, vel, age, glide, sg;     // sg: fade-out while a sounding voice is handed a new note
    bool  on, steal;

    void Init() {
        for (int o = 0; o < FM_OPS; o++) ph[o] = inc[o] = L[o] = Ls[o] = 0.0f;
        fb1 = fb2 = fbd = fbds = 0.0f;
        amp = 0.0f; w = 1.0f; vel = 0.0f; age = 0.0f; glide = 110.0f; on = false;
        sg = 1.0f; steal = false;
    }

    // One sample of the four operators.
    inline float Tick(uint8_t alg, bool half) {
        for (int o = 0; o < FM_OPS; o++) {
            ph[o] += inc[o]; if (ph[o] >= 1.0f) ph[o] -= 1.0f;
            Ls[o] += 0.02f * (L[o] - Ls[o]);
        }
        fbds += 0.02f * (fbd - fbds);
        float o1 = fmSin(ph[0] + (fb1 + fb2) * 0.5f * fbds);
        if (half && o1 < 0.0f) o1 = 0.0f;
        fb2 = fb1; fb1 = o1;
        const float m1 = o1 * Ls[0];
        float o2, o3, o4;
        switch (alg) {
            case 0:  o2 = fmSin(ph[1] + m1); o3 = fmSin(ph[2] + o2 * Ls[1]);
                     o4 = fmSin(ph[3] + o3 * Ls[2]); return o4 * Ls[3];
            case 1:  o2 = fmSin(ph[1]); o3 = fmSin(ph[2] + m1 + o2 * Ls[1]);
                     o4 = fmSin(ph[3] + o3 * Ls[2]); return o4 * Ls[3];
            case 2:  o2 = fmSin(ph[1]); o3 = fmSin(ph[2] + o2 * Ls[1]);
                     o4 = fmSin(ph[3] + m1 + o3 * Ls[2]); return o4 * Ls[3];
            case 3:  o2 = fmSin(ph[1] + m1); o3 = fmSin(ph[2]);
                     o4 = fmSin(ph[3] + o2 * Ls[1] + o3 * Ls[2]); return o4 * Ls[3];
            case 4:  o2 = fmSin(ph[1] + m1); o3 = fmSin(ph[2]);
                     o4 = fmSin(ph[3] + o3 * Ls[2]); return o2 * Ls[1] + o4 * Ls[3];
            case 5:  o2 = fmSin(ph[1] + m1); o3 = fmSin(ph[2] + m1); o4 = fmSin(ph[3] + m1);
                     return o2 * Ls[1] + o3 * Ls[2] + o4 * Ls[3];
            case 6:  o2 = fmSin(ph[1] + m1); o3 = fmSin(ph[2]); o4 = fmSin(ph[3]);
                     return o2 * Ls[1] + o3 * Ls[2] + o4 * Ls[3];
            default: return m1 + fmSin(ph[1]) * Ls[1] + fmSin(ph[2]) * Ls[2] + fmSin(ph[3]) * Ls[3];
        }
    }
};
FmVoice fm_voice[POLY_VOICES];

float SEMI_RATIO[25];

ConsoleDelay  console_delay;
HiFiGuitar    guitar_lane_comp;
SynthDynamics synth_env;
Touch         touch;

// =============================================================================
// POLYPHONIC TRACKER  -  analysis runs in loop(), never in the audio callback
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

int   poly_miss[POLY_VOICES];
float poly_pend_f[POLY_VOICES];
int   poly_pend_n[POLY_VOICES];
bool  poly_pend_seen[POLY_VOICES];

void PolyClear() {
    for (int v = 0; v < POLY_VOICES; v++) {
        poly_on[v] = false; poly_freq[v] = 110.0f; poly_weight[v] = 1.0f;
        poly_miss[v] = 0; poly_pend_n[v] = 0; poly_pend_f[v] = 0.0f;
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
                if (!poly_on[q] && fm_voice[q].amp < quiet) { quiet = fm_voice[q].amp; pick = q; }
            if (pick >= 0) {
                float w = ns[n] / ns[0];
                poly_freq[pick]   = nf[n];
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


void AudioCallback(float** in, float** out, size_t size) {

    static float synth_vol_sm  = 0.5f;
    static float guitar_mix_sm = 0.0f;
    static float depth_sm      = 0.5f;
    static float touch_sm      = 0.5f;
    static float rate_sm       = 0.5f;
    static float contour_sm    = 0.5f;

    synth_vol_sm  = 0.98f * synth_vol_sm  + 0.02f * (potA6_raw / POT_MAX);
    guitar_mix_sm = 0.98f * guitar_mix_sm + 0.02f * (potA2_raw / POT_MAX);
    depth_sm      = 0.98f * depth_sm      + 0.02f * (potA1_raw / POT_MAX);
    touch_sm      = 0.98f * touch_sm      + 0.02f * (potA3_raw / POT_MAX);
    rate_sm       = 0.98f * rate_sm       + 0.02f * (potA4_raw / POT_MAX);
    contour_sm    = 0.98f * contour_sm    + 0.02f * (potA5_raw / POT_MAX);

    const float blk_s = (float)size / sample_rate;

    const bool v_vibrato_on = vibrato_on;
    const bool v_arp_on     = arp_on;
    const bool v_harmony_on = harmony_on;
    const bool v_lfo_on     = lfo_mod_engaged;
    const int  v_patch      = fm_patch;
    const FmPatch& P        = PATCHES[v_patch];
    guitar_lane_comp.lead   = !gtr_clean;

    static bool arp_reset = false, repick = false;

    // Snapshot the tracker's voices for this block, lowest pitch first.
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

    // ---- LFOs and arp, once per block ---------------------------------------
    vibrato_phase += RateMap(rate_sm, RATE_VIB_MIN, RATE_VIB_MAX) * blk_s;
    if (vibrato_phase >= 1.0f) vibrato_phase -= 1.0f;
    float vib = 1.0f;
    if (v_vibrato_on) {
        float tri = (vibrato_phase < 0.5f) ? 4.0f * vibrato_phase - 1.0f : 3.0f - 4.0f * vibrato_phase;
        vib = 1.0f + VIB_DEPTH * tri;
    }

    lfo_phase += RateMap(rate_sm, RATE_LFO_MIN, RATE_LFO_MAX) * blk_s;
    if (lfo_phase >= 1.0f) lfo_phase -= 1.0f;
    float lfo_depth = 1.0f;
    if (v_lfo_on) {
        float s = sinf(lfo_phase * 2.0f * PI_F);
        lfo_depth = LFO_DEPTH_FLOOR + (1.0f - LFO_DEPTH_FLOOR) * 0.5f * (1.0f + s);
        lfo_led_state = (s >= 0.0f);
    } else {
        lfo_led_state = false;
    }

    const bool arp_chord = v_arp_on && na > 1;      // cycle the held notes
    const int  arp_len   = arp_chord ? na : ARP_STEPS;
    if (v_arp_on) {
        if (arp_reset) { arp_step = 0; arp_phase = 0.0f; }
        arp_phase += RateMap(rate_sm, RATE_ARP_MIN, RATE_ARP_MAX) * blk_s;
        if (arp_phase >= 1.0f) { arp_phase -= 1.0f; arp_step++; }
        if (arp_step >= arp_len) arp_step = 0;
        arp_led_state = (arp_step == 0 && arp_phase < 0.5f);   // once per cycle
    } else {
        arp_led_state = v_harmony_on;
    }
    arp_reset = false;

    float pitch_mul = vib * (v_harmony_on ? SEMI_RATIO[HARMONY_SEMITONES] : 1.0f);
    if (v_arp_on && !arp_chord) pitch_mul *= SEMI_RATIO[ARP_PATTERN[arp_step]];

    // ---- operator levels, once per block ------------------------------------
    const float depth   = depth_sm * sqrtf(depth_sm);              // finer at the bottom
    const bool  hold    = contour_sm >= CONTOUR_HOLD;
    const float tau     = 0.001f * CONTOUR_MIN_MS
                        * powf(CONTOUR_MAX_MS / CONTOUR_MIN_MS, contour_sm / CONTOUR_HOLD);
    const float vel_now = touch.Velocity();
    const float fb_max  = (P.fb > 0) ? FM_FB_MAX * powf(2.0f, (float)P.fb - 7.0f) : 0.0f;
    const uint8_t carriers = FM_CARRIERS[P.alg];
    const float osr = sample_rate * (float)FM_OVERSAMPLE;

    for (int v = 0; v < POLY_VOICES; v++) {
        FmVoice& V = fm_voice[v];
        if (ton[v]) {
            if (!V.on) {
                // Key on: phases restart, as on the chip. A voice still sounding
                // its last note fades out first (FM_STEAL_MS), so the restart
                // can't click.
                if (V.steal && V.sg <= 0.0f) { V.amp = 0.0f; V.sg = 1.0f; V.steal = false; }
                if (V.amp > FM_SILENT) V.steal = true;
                else {
                    V.on = true; V.steal = false; V.sg = 1.0f; V.amp = 0.0f;
                    V.age = 0.0f; V.vel = 0.0f; V.fb1 = V.fb2 = 0.0f;
                    for (int o = 0; o < FM_OPS; o++) V.ph[o] = 0.0f;
                }
            } else if (repick) {               // same note struck again
                V.age = 0.0f; V.vel = 0.0f;
            }
        }
        if (ton[v] && V.on) {
            V.glide = tf[v];
            V.w     = (arp_chord && v != order[arp_step]) ? 0.0f : tw[v];
            if (V.age < TOUCH_CAPTURE_MS * 0.001f) {
                float vl = vel_now * tw[v];
                if (vl > V.vel) V.vel = vl;
            }
            V.age += blk_s;
        } else {
            V.on = false;
            if (!ton[v]) V.steal = false;
            if (V.amp < 0.0001f) continue;
        }

        const float f = V.glide * pitch_mul;
        // Depth for this note: A1, scaled by how hard it was picked (A3).
        const float t  = TOUCH_FLOOR + (1.0f - TOUCH_FLOOR) * V.vel * sqrtf(V.vel);
        const float B  = depth * ((1.0f - touch_sm) + touch_sm * t) * lfo_depth;
        for (int o = 0; o < FM_OPS; o++) {
            const FmOp& op = P.op[o];
            V.inc[o] = f * op.mul * (1.0f + op.cents * 0.00057779f) / osr;
            float e = 1.0f;
            if (!hold && op.dec > 0.0f) e = op.sus + (1.0f - op.sus) * expf(-V.age / (tau * op.dec));
            const float Bo = B * e;
            if (carriers & (1 << o)) V.L[o] = op.lvl * (1.0f - op.bright + op.bright * Bo);
            else                     V.L[o] = op.lvl * Bo * FM_INDEX_MAX;
            if (o == 0) V.fbd = fb_max * (0.25f + 0.75f * Bo);
        }
    }
    repick = false;

    const float a_vatt = 1.0f - expf(-1.0f / (FM_AMP_ATT_MS * 0.001f * sample_rate));
    const float a_vrel = 1.0f - expf(-1.0f / (FM_AMP_REL_MS * 0.001f * sample_rate));
    const float steal_step = 1.0f / (FM_STEAL_MS * 0.001f * sample_rate);
    const float mix_target = ((na > 1 && !arp_chord) ? FM_MIX / sqrtf((float)na) : FM_MIX)
                           * fm_norm[v_patch];
    const bool  p_half = (P.half != 0);

    static float mix_gain  = FM_MIX;
    static float p_hx1 = 0, p_hy1 = 0, p_hx2 = 0, p_hy2 = 0, p_l1 = 0, p_l2 = 0;
    static int   p_dec = 0;
    static bool  last_gate = false;
#if FM_OVERSAMPLE == 2
    static float os_z[7] = { 0 };
#endif

    for (size_t i = 0; i < size; i++) {

        float x    = in[0][i] * gain;
        float y_hp = hp_a * (hp_y1 + x - hp_x1);
        hp_x1 = x;
        hp_y1 = y_hp;
        float y_lp = lp_b * y_hp + lp_a * lp_y1;
        lp_y1 = y_lp;

        bool gate  = gate_det.Process(y_lp);
        bool onset = gate && !last_gate;
        last_gate  = gate;

        // Feed the tracker: hum high pass, band limit, every 4th sample.
        float h1 = poly_a_hp * (p_hy1 + y_lp - p_hx1); p_hx1 = y_lp; p_hy1 = h1;
        float h2 = poly_a_hp * (p_hy2 + h1   - p_hx2); p_hx2 = h1;   p_hy2 = h2;
        p_l1 += poly_b_lp * (h2   - p_l1);
        p_l2 += poly_b_lp * (p_l1 - p_l2);
        if (onset) poly_onset = poly_count;
        if (++p_dec >= POLY_DEC) {
            p_dec = 0;
            int w = poly_wpos;
            poly_ring[w] = p_l2;
            poly_wpos  = (w + 1) & (POLY_N - 1);
            poly_count = poly_count + 1;
        }
        poly_gate = gate;

        synth_env.Process(y_lp);
        if (touch.Process(y_lp) && gate) {
            repick = true;
            poly_onset = poly_count;    // the tracker reads only what was played since this pick
        }
        if (onset) arp_reset = true;
        const float lvl = synth_env.level;

        // FM voices.
        float vamp[POLY_VOICES];
        for (int v = 0; v < POLY_VOICES; v++) {
            FmVoice& V = fm_voice[v];
            float tgt = V.on ? lvl * V.w : 0.0f;
            if (tgt <= 0.0f && V.amp < 0.0001f) V.amp = 0.0f;
            else V.amp += (tgt > V.amp ? a_vatt : a_vrel) * (tgt - V.amp);
            if (V.steal && V.sg > 0.0f) { V.sg -= steal_step; if (V.sg < 0.0f) V.sg = 0.0f; }
            vamp[v] = V.amp * V.sg;
        }
        float bus = 0.0f;
#if FM_OVERSAMPLE == 2
        // Two operator ticks per output sample, then a half-band filter
        // (-1 0 9 16 9 0 -1)/32 takes the top octave off before it folds.
        for (int k = 0; k < 2; k++) {
            float s = 0.0f;
            for (int v = 0; v < POLY_VOICES; v++)
                if (vamp[v] > 0.0f) s += fm_voice[v].Tick(P.alg, p_half) * vamp[v];
            for (int j = 6; j > 0; j--) os_z[j] = os_z[j - 1];
            os_z[0] = s;
        }
        bus = (9.0f * (os_z[2] + os_z[4]) - (os_z[0] + os_z[6])) * (1.0f / 32.0f) + 0.5f * os_z[3];
#else
        for (int v = 0; v < POLY_VOICES; v++)
            if (vamp[v] > 0.0f) bus += fm_voice[v].Tick(P.alg, p_half) * vamp[v];
#endif
        mix_gain += 0.002f * (mix_target - mix_gain);
        bus = filt_out_hp.processHP(bus * mix_gain);
        bus = filt_out_lp.processLP(bus);
        float synth_out = bus * synth_vol_sm * SYNTH_TRIM;

        float guitar_lane = 0.0f;
        if (guitar_mix_sm > 0.001f) {
            guitar_lane = guitar_lane_comp.Process(y_lp);
            guitar_lane = dc_guitar.Process(guitar_lane);
#if DUCK_ON
            // Sidechain: the lane steps back while the synth speaks. Keyed
            // after the synth volume, so turning the synth down also takes
            // the ducking away.
            float sc = fabsf(synth_out);
            duck_env += (sc > duck_env ? a_duck_att : a_duck_rel) * (sc - duck_env);
            guitar_lane *= 1.0f / (1.0f + DUCK_AMOUNT * duck_env);
#endif
        }

        float final_mix = synth_out + guitar_lane * guitar_mix_sm;

        final_mix = console_delay.Process(final_mix, delay_buffer, delay_write_pos);
        final_mix = dc_out.Process(final_mix);
        final_mix = fastTanh(final_mix);

        out[0][i] = final_mix;
        out[1][i] = final_mix;
    }
}

void setup() {
    DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sample_rate = DAISY.get_samplerate();

    hp_a = expf(-2.0f * PI_F * 20.0f    / sample_rate);
    lp_a = expf(-2.0f * PI_F * 18000.0f / sample_rate);
    lp_b = 1.0f - lp_a;

    analogReadResolution(POT_BITS);

    for (int i = 0; i < 25; i++) SEMI_RATIO[i] = powf(2.0f, i / 12.0f);
    for (int i = 0; i <= FM_TABLE; i++) fm_sin[i] = sinf(2.0f * PI_F * (float)i / (float)FM_TABLE);

    // Level each patch by the sum of what its carriers can put out.
    for (int p = 0; p < NUM_PATCHES; p++) {
        float sum = 0.0f;
        for (int o = 0; o < FM_OPS; o++)
            if (FM_CARRIERS[PATCHES[p].alg] & (1 << o)) sum += PATCHES[p].op[o].lvl;
        fm_norm[p] = PATCHES[p].trim / (sum > 0.0f ? sum : 1.0f);
    }

    gate_det.Init(sample_rate);
    PolyInit(sample_rate);
    for (int v = 0; v < POLY_VOICES; v++) fm_voice[v].Init();
    dc_guitar.Init(sample_rate);
    dc_out.Init(sample_rate);
    a_duck_att = 1.0f - expf(-1.0f / (DUCK_ATT_MS * 0.001f * sample_rate));
    a_duck_rel = 1.0f - expf(-1.0f / (DUCK_REL_MS * 0.001f * sample_rate));

    for (int i = 0; i < DELAY_BUFFER_SIZE; i++) delay_buffer[i] = 0.0f;

    console_delay.Init(sample_rate);
    guitar_lane_comp.Init(sample_rate);
    synth_env.Init(sample_rate);
    touch.Init(sample_rate);

    filt_out_hp.init(); filt_out_hp.set(FM_OUT_HP_HZ, sample_rate);
    filt_out_lp.init(); filt_out_lp.set(FM_OUT_LP_HZ, sample_rate);

    pinMode(SW1_PIN, INPUT_PULLUP);
    pinMode(SW2_PIN, INPUT_PULLUP);
    pinMode(SW3_PIN, INPUT_PULLUP);
    pinMode(SW4_PIN, INPUT_PULLUP);
    pinMode(SW5_PIN, INPUT_PULLUP);
    pinMode(SW6_PIN, INPUT_PULLUP);
    pinMode(LED_PIN, OUTPUT);
    pinMode(ARP_LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    digitalWrite(ARP_LED_PIN, LOW);

    DAISY.begin(AudioCallback);
}

enum BlinkState { BLINK_IDLE, BLINK_ON, BLINK_OFF };
static BlinkState blink_state = BLINK_IDLE;
static int        blink_count = 0;
static uint32_t   blink_timer = 0;

const uint32_t BLINK_ON_MS  = 120;
const uint32_t BLINK_OFF_MS = 120;
const uint32_t BLINK_GAP_MS = 400;

void loop() {
    PolyAnalyse();   // returns at once unless a hop of new samples is waiting

    potA1_raw = analogRead(A1);
    potA2_raw = analogRead(A2);
    potA3_raw = analogRead(A3);
    potA4_raw = analogRead(A4);
    potA5_raw = analogRead(A5);
    potA6_raw = analogRead(A6);

    vibrato_on = (digitalRead(SW1_PIN) == LOW);
    delay_on   = (digitalRead(SW2_PIN) == LOW);
    gtr_clean  = ((digitalRead(SW3_PIN) == LOW) == (GTR_CLEAN_ON_LOW != 0));

    console_delay.active = delay_on;

    static bool sw4_last = false;
    bool sw4_now = (digitalRead(SW4_PIN) == LOW);
    if (sw4_now && !sw4_last) {
        fm_patch = (fm_patch + 1) % NUM_PATCHES;
        blink_count = fm_patch + 1;
        blink_timer = millis() + BLINK_GAP_MS;
        blink_state = BLINK_OFF;
        digitalWrite(LED_PIN, LOW);
    }
    sw4_last = sw4_now;

    static bool     sw5_last       = false;
    static bool     sw5_held       = false;
    static bool     sw5_toggled    = false;
    static uint32_t sw5_press_time = 0;

    bool sw5_now = (digitalRead(SW5_PIN) == LOW);

    if (sw5_now && !sw5_last) {
        sw5_press_time = millis();
        sw5_held       = false;
        sw5_toggled    = false;
    }

    if (sw5_now && !sw5_held) {
        if ((millis() - sw5_press_time) >= HOLD_THRESHOLD_MS) {
            sw5_held        = true;
            sw5_toggled     = true;
            lfo_mod_engaged = true;
        }
    }

    if (!sw5_now && sw5_last) {
        if (sw5_held) {
            lfo_mod_engaged = false;
        } else if (!sw5_toggled) {
            lfo_mod_engaged = !lfo_mod_engaged;
        }
        sw5_held    = false;
        sw5_toggled = false;
    }

    sw5_last = sw5_now;

    static bool     sw6_last       = false;
    static bool     sw6_held       = false;
    static bool     sw6_toggled    = false;
    static bool     arp_was_on     = false;
    static uint32_t sw6_press_time = 0;

    bool sw6_now = (digitalRead(SW6_PIN) == LOW);

    if (sw6_now && !sw6_last) {
        sw6_press_time = millis();
        sw6_held       = false;
        sw6_toggled    = false;
    }

    if (sw6_now && !sw6_held) {
        if ((millis() - sw6_press_time) >= HOLD_THRESHOLD_MS) {
            sw6_held     = true;
            sw6_toggled  = true;
            harmony_on   = true;   // momentary harmony
            arp_was_on   = arp_on;
            arp_on       = false;  // arp off while harmony held
        }
    }

    if (!sw6_now && sw6_last) {
        if (sw6_held) {
            harmony_on = false;    // release momentary
            arp_on     = arp_was_on;
        } else if (!sw6_toggled) {
            arp_on = !arp_on;
        }
        sw6_held    = false;
        sw6_toggled = false;
    }

    sw6_last = sw6_now;

    uint32_t now = millis();

    if (blink_state != BLINK_IDLE) {
        switch (blink_state) {
            case BLINK_OFF:
                if (now >= blink_timer) {
                    if (blink_count > 0) {
                        digitalWrite(LED_PIN, HIGH);
                        blink_timer = now + BLINK_ON_MS;
                        blink_state = BLINK_ON;
                    } else {
                        blink_state = BLINK_IDLE;
                        digitalWrite(LED_PIN, lfo_led_state ? HIGH : LOW);
                    }
                }
                break;

            case BLINK_ON:
                if (now >= blink_timer) {
                    digitalWrite(LED_PIN, LOW);
                    blink_count--;
                    blink_timer = now + BLINK_OFF_MS;
                    blink_state = BLINK_OFF;
                }
                break;

            default: break;
        }
    } else {
        digitalWrite(LED_PIN, lfo_led_state ? HIGH : LOW);
    }

    digitalWrite(ARP_LED_PIN, arp_led_state ? HIGH : LOW);
}