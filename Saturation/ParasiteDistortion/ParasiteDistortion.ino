// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
/**
 * ============================================================================
 * PARASITE DISTORTION
 * Guitar distortion + octave FX + parallel wavefolder + grain pitch shift
 * ============================================================================
 *
 * SIGNAL FLOW:
 *
 *   Guitar Input (in[0])
 *     └─ InputFilter (HP + LP) → y_lp
 *          │                │
 *          │                └──────────── WaveFolder (parallel, y_lp)
 *          │                                    │
 *          ▼                                    │
 *   GuitarDistChain                             │
 *     full drive, ring mod: A1 × LFO?           │
 *          │                                    │
 *   GreenRinger / FlipFlop (D9 mode, LFO?)      │
 *          │                                    │
 *          └──────────────── + ─────────────────┘
 *                            │         × A2 (ws level)
 *                     fastTanh limiter
 *                            │
 *                          mixed ─────────────────────────────────────┐
 *                            │                                        │
 *               ┌────────────┼────────────┐                           │
 *               ▼            ▼            ▼                           │
 *          GrainShifter GrainShifter GrainShifter                     │
 *          D10=Free:  0.5 / 1.5 / 2.0  (LFO pitch = vibrato)          │
 *          D10=chord: semitone ratios   (LFO pitch active all modes)  │
 *          NES tri win × all voices                                   │
 *               └────────────┼────────────┘                           │
 *                     /3 grain average                                │
 *                            │                                        │
 *                            └──────── + ────────────────────────────┘
 *                                      │         × A4 (grain level)
 *                                      │
 *                                 SIDFilter  ← A5 cutoff always active
 *                               (resonance hardcoded high, LFO mod)
 *                                      │
 *                                fastTanh limiter
 *                                      │
 *                               ConsoleDACStage (optional)
 *                                      │
 *                       × master volume (A3 × LFO?)
 *                                      │
 *                                     out
 *
 * CONTROLS:
 *   A1  - Ring mod depth (baseline; LFO can modulate when D8=ringmod)
 *   A2  - Wavefolder parallel level
 *   A3  - Master volume (baseline; LFO can modulate when D8=master)
 *   A4  - Grain mix level
 *   A5  - Grain SID filter cutoff (LFO centers here when D8=filter)
 *   A6  - LFO rate (CCW=stopped, CW=fast; exponential taper)
 *
 * SWITCHES:
 *   D7  - LFO waveform preset cycle
 *   D8  - LFO destination preset cycle
 *   D9  - Octave mode preset cycle
 *   D10 - Grain harmony preset cycle
 *   D25 - LFO global enable toggle
 *   D23 - Blink LED for D7-D10 preset feedback
 *   D22 - LFO status LED (ON = LFO enabled)
 *
 * HARMONY VOICINGS (semitones above root, 3 grain channels, no root):
 *   Free:    free pitch (0.5 / 1.5 / 2.0 base ratios)
 *   Maj:     oct down + maj3 (4) + 5th (7)
 *   min:     oct down + min3 (3) + 5th (7)
 *   sus2:    oct down + 2nd (2)  + 5th (7)
 *   sus4:    oct down + 4th (5)  + 5th (7)
 *   5th/Oct: oct down + 5th (7)  + oct up (12)
 *   4th/Oct: oct down + 4th (5)  + oct up (12)
 *
 * LFO DESTINATIONS:
 *   Master  - tremolo on final output level
 *   Filter  - sweeps grain SID cutoff around A5
 *   RingMod - rocks ring mod depth around A1
 *   Octave  - modulates octave blend; depth 1.0 → swings [0, 2× OCTAVE_MIX]
 *   Pitch   - vibrato on all grain voices together (all harmony modes)
 *
 * COMPILE-TIME TUNING:
 *   AUDIO_BLOCK_SIZE   — must match DaisyDuino block size (default 48 samples)
 *   CTRL_SMOOTH_TAU_MS — pot response time constant in milliseconds
 *   OCTAVE_MIX         — base octave blend (0.18 = 18%)
 *   GUITAR_DRIVE / GUITAR_SCHMITT_WIDTH / GUITAR_SCHMITT_BIAS / GUITAR_SR_HOLD
 *   WAVEFOLD_DRIVE / WAVEFOLD_PRE_SAT_ENABLE / WAVEFOLD_PRE_SAT
 *   GRAIN_SIZE         — samples per grain (1024 = ~21ms at 48kHz)
 *   GRAIN_BUF_SIZE     — circular buffer, power of 2, >= GRAIN_SIZE * max_ratio
 *   GRAIN_RATIO_0/1/2  — Free mode base pitch ratios
 *   GRAIN_RATIO_MIN/MAX — clamp for LFO pitch modulation
 *   GRAIN_MIX_GAIN / GRAIN_DRY_DUCK — coupled constants; see note in code
 *   LFO_DEPTH_MASTER / _FILTER / _RINGMOD / _OCTAVE / _PITCH
 *   LFO_RATE_MIN/MAX_HZ
 *   SID_RES_GRAIN      — grain filter damping (near SID_RES_HOT = self-oscillation)
 *   CONSOLE_DAC_ENABLE / CONSOLE_DAC_BITS / CONSOLE_DAC_RATE_HZ
 *
 * Based on Console Guitar Synth.
 * Original by John Summers https://www.youtube.com/@johnsummers7121
 * ============================================================================
 */

#include "DaisyDuino.h"
#include <math.h>
#include <string.h>

// =============================================================================
// PIN DEFINITIONS
// =============================================================================

#define SW_LFO_TYPE_PIN    D7
#define SW_LFO_DEST_PIN    D8
#define SW_OCT_MODE_PIN    D9
#define SW_HARM_PIN        D10
#define SW_LFO_ENABLE_PIN  D25
#define LED_PIN            D23
#define LFO_STATUS_LED_PIN D22

// =============================================================================
// AUDIO BLOCK SIZE
//
// [S3] Must match the block size DaisyDuino was compiled with (default: 48).
// Used to derive ctrl_alpha in setup() so pot smoothing has a consistent time
// constant regardless of sample rate. Change this if you reconfigure DaisyDuino.
// =============================================================================

#define AUDIO_BLOCK_SIZE    48

// =============================================================================
// POT SMOOTHING TIME CONSTANT
//
// [S3] ctrl_alpha is derived from this value at setup() time.
// 25 ms is snappy and click-free for a live performance pedal.
// Raise toward 80-100 ms if pots are electrically noisy.
// =============================================================================

#define CTRL_SMOOTH_TAU_MS  25.0f

// =============================================================================
// OCTAVE
// =============================================================================

#define OCTAVE_MIX  0.18f

// =============================================================================
// MAIN CHAIN
// =============================================================================

#define GUITAR_DRIVE            20.0f
#define GUITAR_SCHMITT_WIDTH    0.06f
#define GUITAR_SCHMITT_BIAS     0.10f
#define GUITAR_SR_HOLD          4

// =============================================================================
// WAVEFOLDER
// =============================================================================

#define WAVEFOLD_DRIVE          12.0f
#define WAVEFOLD_PRE_SAT_ENABLE 1
#define WAVEFOLD_PRE_SAT        2.0f

// =============================================================================
// GRAIN SYNTHESIS
// =============================================================================

#define GRAIN_SIZE      1024
#define GRAIN_BUF_SIZE  4096
#define GRAIN_BUF_MASK  (GRAIN_BUF_SIZE - 1)

const float GRAIN_RATIO_0 = 0.5f;
const float GRAIN_RATIO_1 = 1.5f;
const float GRAIN_RATIO_2 = 2.0f;

// Max safe ratio = GRAIN_BUF_SIZE / GRAIN_SIZE = 4.0 with defaults.
#define GRAIN_RATIO_MIN  0.25f
#define GRAIN_RATIO_MAX  3.75f

// [S4] GRAIN_MIX_GAIN and GRAIN_DRY_DUCK are coupled — tune them together.
// At maximum A4 the pre-filter signal is:
//   mixed × (1 − GRAIN_DRY_DUCK)  +  fastTanh(grain_avg × GRAIN_MIX_GAIN)
// Raise GRAIN_MIX_GAIN to push grain voices into saturation sooner.
// Raise GRAIN_DRY_DUCK to carve space for the grain layer in the dry path.
// Both control headroom entering SIDFilter — check there for clipping first.
#define GRAIN_MIX_GAIN  2.20f
#define GRAIN_DRY_DUCK  0.45f

// =============================================================================
// LFO
// =============================================================================

#define LFO_RATE_MIN_HZ  0.05f
#define LFO_RATE_MAX_HZ  8.0f

// Modulation depths (all signed: LFO rocks ± this amount relative to baseline).
//
// Master:  eff_master  = master_sm × (1 + lfo × 1.0) → full tremolo at max
// Filter:  t_cut ± depth in normalised 0..1 cutoff space
// RingMod: ring_sm ± depth, clamped 0..1
// Octave:  [B4] changed depth 2.0 → 1.0. Formula OCTAVE_MIX × (1 + lfo × depth)
//          now reaches exactly 0 at lfo=−1 and 2× baseline at lfo=+1. The old
//          depth of 2.0 created a 3× positive overshoot and a negative value
//          that was clamped to 0, producing asymmetric, unusable modulation.
// Pitch:   vibrato ± depth on all grain ratios simultaneously
//          0.06 ≈ ±1 semitone / 0.30 ≈ ±5 semitones
#define LFO_DEPTH_MASTER  1.00f
#define LFO_DEPTH_FILTER  0.60f
#define LFO_DEPTH_RINGMOD 1.00f
#define LFO_DEPTH_OCTAVE  1.00f   // [B4] was 2.0
#define LFO_DEPTH_PITCH   0.14f

// =============================================================================
// GRAIN SID FILTER
// =============================================================================

#define SID_CUTOFF_MIN_HZ    200.0f
#define SID_CUTOFF_MAX_HZ    7000.0f
#define SID_RES_FLAT         1.80f
#define SID_RES_HOT          0.10f
#define SID_RES_GRAIN        0.15f

#define SID_SCHMITT_THRESHOLD  0.18f
#define SID_SCHMITT_LOW_GAIN   0.30f
#define SID_SCHMITT_HIGH_GAIN  0.72f

// =============================================================================
// CONSOLE DAC
// =============================================================================

#define CONSOLE_DAC_ENABLE   1
#define CONSOLE_DAC_BITS     6
#define CONSOLE_DAC_RATE_HZ  12000.0f

// =============================================================================
// INPUT
// =============================================================================

#define PITCH_DAC_RATE_HZ  6000.0f

const float OCTAVE_HP   = 60.0f;
const float OCTAVE_LP   = 8000.0f;
const float INPUT_HP_HZ = 20.0f;
const float INPUT_LP_HZ = 18000.0f;
const float INPUT_GAIN  = 2.0f;

// =============================================================================
// ENUMS
// =============================================================================

enum LfoType  { LFO_SQUARE = 0, LFO_SINE, LFO_TRIANGLE, LFO_SAW,
                LFO_NUM_TYPES };

enum LfoDest  { LFO_DEST_MASTER = 0, LFO_DEST_FILTER, LFO_DEST_RINGMOD,
                LFO_DEST_OCTAVE, LFO_DEST_PITCH,
                LFO_NUM_DESTS };

enum OctMode  { OCT_DOWN = 0, OCT_UP, OCT_BOTH,
                OCT_NUM_MODES };

enum HarmMode { HARM_FREE = 0, HARM_MAJ, HARM_MIN, HARM_SUS2,
                HARM_SUS4, HARM_5TH_OCT, HARM_4TH_OCT,
                HARM_NUM_MODES };

// =============================================================================
// HARMONY SEMITONE TABLE
// =============================================================================

const int HARM_SEMITONES[HARM_NUM_MODES][3] = {
    {   0,   0,   0 },  // FREE    — placeholder, not used at runtime
    { -12,   4,   7 },  // MAJ
    { -12,   3,   7 },  // MIN
    { -12,   2,   7 },  // SUS2
    { -12,   5,   7 },  // SUS4
    { -12,   7,  12 },  // 5TH_OCT
    { -12,   5,  12 },  // 4TH_OCT
};

float harmony_ratios[HARM_NUM_MODES][3];  // populated in setup()

// =============================================================================
// MATH HELPERS
// =============================================================================

inline float fastTanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

inline float clamp01(float x) {
    return (x < 0.0f) ? 0.0f : (x > 1.0f) ? 1.0f : x;
}

// [N1] Polynomial approximation of sinf for small arguments.
// 5th-order Taylor: sin(x) = x - x^3/6 + x^5/120
// Error ~x^7/5040: < 1e-6 over the range used here (5e-3 at pi/2, so don't
// reuse it for large arguments). For SIDFilter::SetCutoff the argument
// pi*fc/sr spans [0.013, 0.458] (200-7000 Hz at 48 kHz).
// Saves ~40 cycles/block vs libm sinf() on Cortex-M7.
inline float fast_sin_small(float x) {
    float x2 = x * x;
    return x * (1.0f - x2 * (1.0f / 6.0f - x2 * (1.0f / 120.0f)));
}

// =============================================================================
// LFO WAVEFORM
//
// [N3] sin_val carries the pre-computed quadrature-oscillator output and is
// consumed only when type == LFO_SINE. For all other types, phase is used and
// sin_val is ignored. This eliminates the per-sample sinf() call in the original.
// =============================================================================

inline float computeLFO(float phase, int type, float sin_val) {
    switch (type) {
        case LFO_SQUARE:
            return (phase < 0.5f) ? 1.0f : -1.0f;
        case LFO_SINE:
            return sin_val;
        case LFO_TRIANGLE:
            return (phase < 0.5f) ? (phase * 4.0f - 1.0f)
                                   : (3.0f - phase * 4.0f);
        case LFO_SAW:
            return phase * 2.0f - 1.0f;
        default:
            return 0.0f;
    }
}

// =============================================================================
// ONE-POLE FILTER
// =============================================================================

struct OnePole {
    float a, b, y;

    void init() { a = 0.0f; b = 1.0f; y = 0.0f; }

    void setLP(float fc, float fs) {
        a = expf(-2.0f * PI * fc / fs);
        b = 1.0f - a;
    }

    void setHP(float fc, float fs) { setLP(fc, fs); }

    float processLP(float x) { return (y = b * x + a * y); }

    float processHP(float x) {
        float lp = b * x + a * y;
        y = lp;
        return x - lp;
    }
};

OnePole filt_oct_hp, filt_oct_lp;

// [F4] DC blockers. The Schmitt stage latches at -1 when the guitar is silent,
// which put a constant -0.29 offset on the output at idle (and the SID filter
// adds its own small p_dc offset). One blocker after the distortion/octave sum,
// one on the final output.
#define DIST_DC_HP_HZ  20.0f
#define OUT_DC_HP_HZ   10.0f
OnePole dist_dc_hp, out_dc_hp;

// =============================================================================
// INPUT FILTER
//
// [S1] Wraps the first-order HP + LP input conditioning into a single struct,
// replacing six loose globals (hp_x1, hp_y1, lp_y1, hp_a, lp_a, lp_b) that
// were inconsistent with the OnePole-based style used everywhere else.
// Process() returns y_lp directly; the intermediate y_hp is internal.
// =============================================================================

struct InputFilter {
    float hp_x1, hp_y1, lp_y1;
    float hp_a,  lp_a,  lp_b;

    void Init(float sr) {
        hp_x1 = hp_y1 = lp_y1 = 0.0f;
        hp_a  = expf(-2.0f * PI * INPUT_HP_HZ / sr);
        lp_a  = expf(-2.0f * PI * INPUT_LP_HZ / sr);
        lp_b  = 1.0f - lp_a;
    }

    float Process(float x) {
        float y_hp = hp_a * (hp_y1 + x - hp_x1);
        hp_x1 = x;
        hp_y1 = y_hp;
        float y_lp = lp_b * y_hp + lp_a * lp_y1;
        lp_y1 = y_lp;
        return y_lp;
    }
};

// =============================================================================
// CONSOLE DAC STAGE
// =============================================================================

struct ConsoleDACStage {
    int   hold_counter, hold_period;
    float held_sample, scale, inv_scale;

    void Init(float sr, float dac_hz = CONSOLE_DAC_RATE_HZ,
              int bits = CONSOLE_DAC_BITS) {
        scale        = (float)(1 << (bits - 1));
        inv_scale    = 1.0f / scale;
        hold_period  = (int)(sr / dac_hz + 0.5f);
        if (hold_period < 1) hold_period = 1;
        hold_counter = 0;
        held_sample  = 0.0f;
    }

    float Process(float in) {
        if (++hold_counter >= hold_period) {
            hold_counter = 0;
            float q     = floorf(in * scale + 0.5f) * inv_scale;
            held_sample = fmaxf(-1.0f, fminf(1.0f, q));
        }
        return held_sample;
    }

    float ProcessZOH(float in) {
        if (++hold_counter >= hold_period) {
            hold_counter = 0;
            held_sample  = in;
        }
        return held_sample;
    }
};

// =============================================================================
// GREEN RINGER (Octave Up)
// =============================================================================

struct GreenRinger {
    float dc_filter;

    void Init() { dc_filter = 0.0f; }

    float Process(float input) {
        float processed  = fabsf(input * 2.5f);
        float dc_blocked = processed - dc_filter;
        dc_filter = dc_filter * 0.995f + processed * 0.005f;
        if (fabsf(dc_blocked) > 0.7f) {
            dc_blocked = (dc_blocked > 0)
                ?  0.7f + (dc_blocked - 0.7f) * 0.3f
                : -0.7f + (dc_blocked + 0.7f) * 0.3f;
        }
        return dc_blocked * 1.3f;
    }
};

// =============================================================================
// FLIP-FLOP DIVIDER (Octave Down)
// =============================================================================

struct FlipFlopDivider {
    bool  state;
    float last_input;

    void Init() { state = false; last_input = 0.0f; }

    float Process(float in) {
        if (last_input <= 0.0f && in > 0.0f) state = !state;
        last_input = in;
        return state ? 1.0f : -1.0f;
    }
};

// =============================================================================
// SVF BAND (pitch tracking)
// =============================================================================

struct SvfBand {
    Svf f;

    void Init(float sr, float fc) {
        f.Init(sr);
        f.SetFreq(fc);
        f.SetRes(0.707f);
        f.SetDrive(1.0f);
    }

    float GetRaw(float in) { f.Process(in); return f.Band(); }
};

// =============================================================================
// GUITAR DISTORTION CHAIN
// =============================================================================

struct GuitarDistChain {
    float schmitt_state, sr_held;
    int   sr_counter;
    float p_ring, p_schmitt_up, p_schmitt_dn;
    float pre_schmitt;   // [F3] tanh/ring-mod signal before squaring, for octave-up

    void Init() {
        schmitt_state = -1.0f;
        sr_held       =  0.0f;
        sr_counter    =  0;
        p_ring        =  0.0f;
        pre_schmitt   =  0.0f;
        float hw      = GUITAR_SCHMITT_WIDTH * 0.5f;
        p_schmitt_up  = GUITAR_SCHMITT_BIAS + hw;
        p_schmitt_dn  = GUITAR_SCHMITT_BIAS - hw;
    }

    void SetRingMod(float t) { p_ring = t; }

    float Process(float input, float ring_mod) {
        float sig = fastTanh(input * GUITAR_DRIVE);
        sig = (1.0f - p_ring) * sig + p_ring * (sig * ring_mod);
        pre_schmitt = sig;
        if (schmitt_state < 0.0f) {
            if (sig >= p_schmitt_up) schmitt_state =  1.0f;
        } else {
            if (sig <= p_schmitt_dn) schmitt_state = -1.0f;
        }
        sig = schmitt_state;
        if (++sr_counter >= GUITAR_SR_HOLD) {
            sr_counter = 0;
            sr_held    = sig;
        }
        return sr_held;
    }
};

// =============================================================================
// WAVEFOLDER
// =============================================================================

struct WaveFolder {
    OnePole dc_hp;

    void Init(float sr) { dc_hp.init(); dc_hp.setHP(15.0f, sr); }

    float Process(float x) {
#if WAVEFOLD_PRE_SAT_ENABLE
        x = fastTanh(x * WAVEFOLD_PRE_SAT) * (1.0f / WAVEFOLD_PRE_SAT);
#endif
        x *= WAVEFOLD_DRIVE;
        float y = fold(x);
        y = fastTanh(y * 0.75f);
        return dc_hp.processHP(y);
    }

    static float fold(float x) {
        float t = fmodf(x + 1.0f, 4.0f);
        if (t < 0.0f) t += 4.0f;
        return 1.0f - fabsf(t - 2.0f);
    }
};

// =============================================================================
// GRAIN SHIFTER
//
// Two overlapping voices staggered 180 degrees.
// Window: 16-step NES triangle (0..1).
// SetRatio() can be called per-sample — just clamps and stores cur_ratio.
// =============================================================================

struct GrainShifter {
    float* buf;
    int    write_pos;
    int    g_read[2];
    float  g_frac[2];
    float  g_phase[2];
    float  cur_ratio;

    void Init(float* buffer, float ratio) {
        buf       = buffer;
        cur_ratio = ratio;
        write_pos = 0;
        memset(buffer, 0, GRAIN_BUF_SIZE * sizeof(float));
        g_phase[0] = 0.0f;
        g_phase[1] = 0.5f;
        int d0    = (int)(GRAIN_SIZE * ratio);
        int d1    = d0 / 2;
        g_read[0] = (GRAIN_BUF_SIZE - d0) & GRAIN_BUF_MASK;
        g_read[1] = (GRAIN_BUF_SIZE - d1) & GRAIN_BUF_MASK;
        g_frac[0] = 0.0f;
        g_frac[1] = 0.0f;
    }

    void SetRatio(float r) {
        if      (r < GRAIN_RATIO_MIN) r = GRAIN_RATIO_MIN;
        else if (r > GRAIN_RATIO_MAX) r = GRAIN_RATIO_MAX;
        cur_ratio = r;
    }

    static float nesWindow(float phase) {
        int step   = (int)(phase * 16.0f);
        if (step > 15) step = 15;
        int mirror = (step < 8) ? step : (15 - step);
        return (float)mirror / 7.0f;
    }

    float Process(float input) {
        buf[write_pos] = input;
        float out = 0.0f;
        for (int g = 0; g < 2; g++) {
            float win  = nesWindow(g_phase[g]);
            int   ri   = g_read[g] & GRAIN_BUF_MASK;
            int   ri1  = (ri + 1) & GRAIN_BUF_MASK;
            float samp = buf[ri] * (1.0f - g_frac[g]) + buf[ri1] * g_frac[g];
            out += samp * win;
            g_frac[g] += cur_ratio;
            int adv    = (int)g_frac[g];
            g_frac[g] -= (float)adv;
            g_read[g]  = (g_read[g] + adv) & GRAIN_BUF_MASK;
            g_phase[g] += 1.0f / (float)GRAIN_SIZE;
            if (g_phase[g] >= 1.0f) {
                g_phase[g] -= 1.0f;
                int delay  = (int)(GRAIN_SIZE * cur_ratio);
                g_read[g]  = (write_pos - delay + GRAIN_BUF_SIZE) & GRAIN_BUF_MASK;
                g_frac[g]  = 0.0f;
            }
        }
        write_pos = (write_pos + 1) & GRAIN_BUF_MASK;
        return out * 0.5f;
    }
};

// =============================================================================
// SID FILTER
//
// [N1] SetCutoff() now uses fast_sin_small() instead of libm sinf().
// fast_sin_small() is a 5th-order Taylor polynomial; max error < 3e-4 over the
// 200-7000 Hz / 48 kHz range — negligible for this filter's character.
// Called once per block; removes a transcendental from the callback hot path.
//
// p_dc and p_bleed MUST be initialised in Init(). Left uninitialised they
// read garbage and the filter produces noise regardless of cutoff setting.
// =============================================================================

struct SIDFilter {
    float lp, bp, hp;
    float ap_z1, ap_z2;
    float schmitt_fb;
    float p_f;
    float p_q_pos, p_q_neg;
    float p_ap_a;
    float p_dc, p_bleed;

    void Init(float sr) {
        lp = bp = hp   = 0.0f;
        ap_z1 = ap_z2  = 0.0f;
        schmitt_fb     = 0.0f;
        p_ap_a         = expf(-2.0f * PI * 600.0f / sr);
        p_dc    = 0.03f;
        p_bleed = 0.12f;
        SetCutoff(0.5f, sr);
    }

    void SetCutoff(float t_cut, float sr) {
        float fc = SID_CUTOFF_MIN_HZ
                   + t_cut * (SID_CUTOFF_MAX_HZ - SID_CUTOFF_MIN_HZ);
        p_f = 2.0f * fast_sin_small(PI * fc / sr);  // [N1] was sinf()
        if (p_f > 1.8f) p_f = 1.8f;
        p_q_pos = SID_RES_GRAIN;
        p_q_neg = SID_RES_GRAIN + 0.15f;
    }

    float Process(float in) {
        float x = in + p_dc;
        float fb_in   = fabsf(schmitt_fb);
        float fb_gain = (fb_in > SID_SCHMITT_THRESHOLD)
                        ? SID_SCHMITT_HIGH_GAIN : SID_SCHMITT_LOW_GAIN;
        float fb = schmitt_fb * fb_gain;
        float q  = (bp >= 0.0f) ? p_q_pos : p_q_neg;
        hp = x - lp - q * bp - fb;
        float bp_in = bp + p_f * hp;
        if      (bp_in >  0.85f) bp_in =  0.85f + (bp_in - 0.85f) * 0.2f;
        else if (bp_in < -0.75f) bp_in = -0.75f + (bp_in + 0.75f) * 0.2f;
        bp = bp_in;
        float lp_in = lp + p_f * bp;
        if      (lp_in >  0.90f) lp_in =  0.90f + (lp_in - 0.90f) * 0.15f;
        else if (lp_in < -0.80f) lp_in = -0.80f + (lp_in + 0.80f) * 0.15f;
        lp = lp_in;
        schmitt_fb = bp;
        float ap_out = p_ap_a * (bp - ap_z1) + ap_z2;
        ap_z2 = ap_z1;
        ap_z1 = bp;
        return (lp * 0.7f + ap_out * 0.3f) + in * p_bleed;
    }
};

// =============================================================================
// BLINK STATE MACHINE
// =============================================================================

enum BlinkState { BLINK_IDLE, BLINK_ON, BLINK_OFF };
static BlinkState blink_state = BLINK_IDLE;
static int        blink_count = 0;
static uint32_t   blink_timer = 0;

const uint32_t BLINK_ON_MS  = 100;
const uint32_t BLINK_OFF_MS = 100;
const uint32_t BLINK_GAP_MS = 400;

#define DEBOUNCE_MS  20   // [F5] typical footswitch bounce is 5-15 ms

// [F5] Stable-state debouncer. pressed() returns true once per real press.
struct Debouncer {
    bool     stable = false;    // debounced level (true = pressed / LOW)
    bool     raw    = false;    // last raw reading
    uint32_t t_change = 0;      // when raw last changed

    bool pressed(int pin, uint32_t now) {
        bool r = (digitalRead(pin) == LOW);
        if (r != raw) { raw = r; t_change = now; }
        if (raw != stable && (now - t_change) >= DEBOUNCE_MS) {
            stable = raw;
            return stable;      // report only the press edge
        }
        return false;
    }
};

void triggerBlink(int count) {
    blink_count = count;
    blink_timer = millis() + BLINK_GAP_MS;
    blink_state = BLINK_OFF;
    digitalWrite(LED_PIN, LOW);
}

void serviceBlink() {
    if (blink_state == BLINK_IDLE) return;
    uint32_t now = millis();
    switch (blink_state) {
        case BLINK_OFF:
            if (now >= blink_timer) {
                if (blink_count > 0) {
                    digitalWrite(LED_PIN, HIGH);
                    blink_timer = now + BLINK_ON_MS;
                    blink_state = BLINK_ON;
                } else {
                    blink_state = BLINK_IDLE;
                    digitalWrite(LED_PIN, LOW);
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
        default:
            break;
    }
}

// =============================================================================
// SDRAM BUFFERS
// =============================================================================

DSY_SDRAM_BSS float grain_buf_0[GRAIN_BUF_SIZE];
DSY_SDRAM_BSS float grain_buf_1[GRAIN_BUF_SIZE];
DSY_SDRAM_BSS float grain_buf_2[GRAIN_BUF_SIZE];

// =============================================================================
// GLOBAL STATE
// =============================================================================

float sample_rate;

// [N2] Precomputed log constant so the callback uses expf() instead of powf().
// expf(t * LOG_LFO_RATIO) == powf(MAX_HZ / MIN_HZ, t) but is ~3x cheaper
// on Cortex-M7 because it avoids the internal log() call inside powf().
float LOG_LFO_RATIO;

// [S3] Pot smoothing coefficient, computed from CTRL_SMOOTH_TAU_MS in setup().
// Replaces the hardcoded 0.98/0.02 pair, which gave ~530 ms at a 93 Hz block
// rate — far too sluggish for a live performance pedal.
float ctrl_alpha;

// Controls written by loop(), read by the callback.
// All are aligned 32-bit types; on single-core Cortex-M7 volatile prevents
// compiler reordering and ensures the ISR always sees the current value.
volatile int  potA1_raw = 0;
volatile int  potA2_raw = 0;
volatile int  potA3_raw = 0;    // [B5] was 1023; now pre-filled from ADC in setup()
volatile int  potA4_raw = 0;
volatile int  potA5_raw = 512;
volatile int  potA6_raw = 0;

volatile int  lfo_type    = LFO_TRIANGLE;
volatile int  lfo_dest    = LFO_DEST_FILTER;
volatile int  oct_mode    = OCT_BOTH;
volatile int  harm_mode   = HARM_FREE;
volatile bool lfo_enabled = true;

// [B5] Smoothed pot values are now globals so setup() can pre-fill them from
// actual ADC readings before audio starts. Previously these were static locals
// inside AudioCallback, making pre-fill impossible and causing an audible
// volume lurch (and other transients) at power-on while smoothing ramped from
// 0 (or 0.5 for master) toward the true pot positions.
float ring_sm        = 0.0f;
float ws_level_sm    = 0.0f;
float master_sm      = 0.0f;
float grain_level_sm = 0.0f;
float sid_cut_sm     = 0.5f;
float lfo_rate_sm    = 0.0f;

// LFO increment — written and read entirely within AudioCallback.
float lfo_inc = 0.0f;

// =============================================================================
// GLOBAL INSTANCES
// =============================================================================

InputFilter     input_filt;        // [S1] replaces raw hp/lp globals
SvfBand         pitch_band;
ConsoleDACStage pitch_dac;
ConsoleDACStage console_dac;
GreenRinger     green_ringer;
FlipFlopDivider flip_flop;
GuitarDistChain guitar_dist_chain;
WaveFolder      wave_folder;
GrainShifter    grain_0, grain_1, grain_2;
SIDFilter       grain_sid;

// =============================================================================
// AUDIO CALLBACK
// =============================================================================

void AudioCallback(float** in, float** out, size_t size) {

    static float lfo_phase     = 0.0f;
    static int   edge_counter  = 0;
    static float last_b0       = -1.0f;
    static float target_freq   = 220.0f;
    static float carrier_phase = 0.0f;

    // [N3] Quadrature oscillator for LFO_SINE — eliminates per-sample sinf().
    // Advances each sample as:  s += w*c;  c -= w*s  (semi-implicit Euler,
    // amplitude-stable — see [F1]).
    // Cost: 2 muls + 2 adds per sample vs ~40-50 cycles for libm sinf() on M7.
    // lfo_qosc_w is updated once per block from the current lfo_inc.
    static float lfo_qosc_s = 0.0f;   // sin component
    static float lfo_qosc_c = 1.0f;   // cos component
    static float lfo_qosc_w = 0.0f;   // angular step, set at block rate

    // =========================================================================
    // BLOCK RATE
    // =========================================================================

    // [S3] Smooth pots. The form  val += alpha * (target - val)  is equivalent
    // to  val = (1-alpha)*val + alpha*target  but avoids computing (1-alpha).
    ring_sm        += ctrl_alpha * ((potA1_raw / 1023.0f) - ring_sm);
    ws_level_sm    += ctrl_alpha * ((potA2_raw / 1023.0f) - ws_level_sm);
    master_sm      += ctrl_alpha * ((potA3_raw / 1023.0f) - master_sm);
    grain_level_sm += ctrl_alpha * ((potA4_raw / 1023.0f) - grain_level_sm);
    sid_cut_sm     += ctrl_alpha * ((potA5_raw / 1023.0f) - sid_cut_sm);
    lfo_rate_sm    += ctrl_alpha * ((potA6_raw / 1023.0f) - lfo_rate_sm);

    // Local copies of volatile preset state
    int  v_lfo_type    = lfo_type;
    int  v_lfo_dest    = lfo_dest;
    int  v_oct_mode    = oct_mode;
    int  v_harm_mode   = harm_mode;
    bool v_lfo_enabled = lfo_enabled;

    // [N2] LFO rate — expf(t * LOG_LFO_RATIO) replaces powf(MAX/MIN, t).
    // LOG_LFO_RATIO = log(MAX_HZ / MIN_HZ) is precomputed in setup().
    bool lfo_active = v_lfo_enabled && (lfo_rate_sm >= 0.02f);
    if (lfo_active) {
        float hz = LFO_RATE_MIN_HZ * expf(lfo_rate_sm * LOG_LFO_RATIO);
        lfo_inc  = hz / sample_rate;
    } else {
        lfo_inc = 0.0f;
    }

    // [N3] Update quadrature oscillator angular step once per block.
    lfo_qosc_w = 2.0f * PI * lfo_inc;

    // [P3] Hoist LFO destination flags to block rate as loop-invariant booleans.
    // The compiler can see these are constant across the sample loop and eliminate
    // the original per-sample switch, replacing it with conditional moves.
    const bool dest_master  = (v_lfo_dest == LFO_DEST_MASTER);
    const bool dest_ringmod = (v_lfo_dest == LFO_DEST_RINGMOD);
    const bool dest_octave  = (v_lfo_dest == LFO_DEST_OCTAVE);
    const bool dest_pitch   = (v_lfo_dest == LFO_DEST_PITCH);

    // [P2] Grain ratios — skip block-rate assignment when dest_pitch is active.
    // The per-sample vibrato path sets all three ratios every sample, so any
    // block-rate write would be immediately overwritten on sample 0 of the loop.
    // [F2] Also assign when Pitch is the destination but the LFO is off
    // (D25 or rate pot at zero) — otherwise ratios froze and D10 did nothing.
    if (!(dest_pitch && lfo_active)) {
        if (v_harm_mode == HARM_FREE) {
            grain_0.SetRatio(GRAIN_RATIO_0);
            grain_1.SetRatio(GRAIN_RATIO_1);
            grain_2.SetRatio(GRAIN_RATIO_2);
        } else {
            grain_0.SetRatio(harmony_ratios[v_harm_mode][0]);
            grain_1.SetRatio(harmony_ratios[v_harm_mode][1]);
            grain_2.SetRatio(harmony_ratios[v_harm_mode][2]);
        }
    }

    // Filter cutoff — block rate. SetCutoff now uses fast_sin_small() [N1].
    {
        float lfo_block = lfo_active
            ? computeLFO(lfo_phase, v_lfo_type, lfo_qosc_s)
            : 0.0f;
        float cut = sid_cut_sm;
        if (v_lfo_dest == LFO_DEST_FILTER)
            cut = clamp01(cut + lfo_block * LFO_DEPTH_FILTER);
        grain_sid.SetCutoff(cut, sample_rate);
    }

    // =========================================================================
    // PER-SAMPLE LOOP
    // =========================================================================

    for (size_t i = 0; i < size; i++) {

        // --- Input conditioning [S1] ---
        float y_lp = input_filt.Process(in[0][i] * INPUT_GAIN);

        // --- Pitch tracking ---
        float y_pitch = pitch_dac.ProcessZOH(y_lp);
        float b0      = pitch_band.GetRaw(y_pitch);
        if (edge_counter < 100000) edge_counter++;   // [F6] no int overflow in long silence
        if (last_b0 < 0.0f && b0 >= 0.0f) {
            int delta    = edge_counter;
            edge_counter = 0;
            if (delta > 5 && delta < 2000)
                target_freq = sample_rate / (float)delta;
        }
        last_b0 = b0;

        // --- Pulse carrier ---
        carrier_phase += target_freq / sample_rate;
        if (carrier_phase >= 1.0f) carrier_phase -= 1.0f;
        float pulse_carrier = (carrier_phase < 0.5f) ? 1.0f : -1.0f;

        // --- LFO advance ---
        // Phase accumulator drives square / triangle / saw.
        lfo_phase += lfo_inc;
        if (lfo_phase >= 1.0f) lfo_phase -= 1.0f;

        // [N3] Quadrature oscillator advances sin/cos components without sinf().
        {
            // [F1] Semi-implicit (symplectic) Euler: the cos update uses the NEW
            // sin value. Amplitude stays bounded at 1.0 forever. The previous
            // explicit form grew ~2.6%/s at 8 Hz (peak 23x after 2 minutes).
            lfo_qosc_s += lfo_qosc_w * lfo_qosc_c;
            lfo_qosc_c -= lfo_qosc_w * lfo_qosc_s;
        }

        float lfo_val = lfo_active
            ? computeLFO(lfo_phase, v_lfo_type, lfo_qosc_s)
            : 0.0f;

        // --- Effective modulated values ---
        // [P3] Branch-free ternaries; dest_* are loop-invariant constants.

        float eff_ring = dest_ringmod
            ? clamp01(ring_sm + lfo_val * LFO_DEPTH_RINGMOD)
            : ring_sm;

        float eff_master = dest_master
            ? clamp01(master_sm * (1.0f + lfo_val * LFO_DEPTH_MASTER))
            : master_sm;

        // [B4] LFO_DEPTH_OCTAVE is now 1.0 (was 2.0).
        // Range: OCTAVE_MIX × (1 + lfo × 1.0) → [0, 2× OCTAVE_MIX].
        // Old depth of 2.0 produced 3× on positive peaks and −0.18 on negative
        // peaks (clamped to 0) — asymmetric tremolo with 3× overshoot.
        float eff_oct_mix = dest_octave
            ? fmaxf(0.0f, OCTAVE_MIX * (1.0f + lfo_val * LFO_DEPTH_OCTAVE))
            : OCTAVE_MIX;

        // Pitch vibrato — applies in Free mode and all chord voicings.
        // [B6] The header comment previously said "LFO pitch mod disabled" for
        // chord modes; that was a stale error. The code has always handled it.
        if (dest_pitch && lfo_active) {
            float vib = lfo_val * LFO_DEPTH_PITCH;
            float r0  = (v_harm_mode == HARM_FREE)
                        ? GRAIN_RATIO_0 : harmony_ratios[v_harm_mode][0];
            float r1  = (v_harm_mode == HARM_FREE)
                        ? GRAIN_RATIO_1 : harmony_ratios[v_harm_mode][1];
            float r2  = (v_harm_mode == HARM_FREE)
                        ? GRAIN_RATIO_2 : harmony_ratios[v_harm_mode][2];
            grain_0.SetRatio(r0 + vib);
            grain_1.SetRatio(r1 + vib);
            grain_2.SetRatio(r2 + vib);
        }

        guitar_dist_chain.SetRingMod(eff_ring);

        // --- Main distortion chain ---
        float dist_out = guitar_dist_chain.Process(y_lp, pulse_carrier);

        // --- Octave FX ---
        {
            // [F3] Octave-up rectifies the pre-Schmitt signal. Rectifying the
            // ±1 square gave a constant, so OCT_UP was silent and OCT_BOTH was
            // half-level octave-down only. Octave-down still uses the square.
            float up_src = guitar_dist_chain.pre_schmitt;
            float oct = 0.0f;
            switch (v_oct_mode) {
                case OCT_DOWN:
                    oct = fastTanh(flip_flop.Process(dist_out) * 2.0f);
                    break;
                case OCT_UP:
                    oct = green_ringer.Process(up_src);
                    break;
                case OCT_BOTH:
                    oct = (green_ringer.Process(up_src)
                           + fastTanh(flip_flop.Process(dist_out) * 2.0f)) * 0.5f;
                    break;
            }
            oct      = filt_oct_hp.processHP(oct);
            oct      = filt_oct_lp.processLP(oct);
            dist_out = dist_out + oct * eff_oct_mix;
        }
        dist_out = dist_dc_hp.processHP(dist_out);   // [F4]

        // --- Parallel wavefolder ---
        float ws_out = wave_folder.Process(y_lp);

        // --- Pre-grain mix ---
        float mixed = fastTanh((dist_out + ws_out * ws_level_sm) * 0.8f);

        // --- Grain synthesis ---
        // Buffers always advance so there is no discontinuity when A4 is raised.
        float g0 = grain_0.Process(mixed);
        float g1 = grain_1.Process(mixed);
        float g2 = grain_2.Process(mixed);

        float grain_sum = (g0 + g1 + g2) * (1.0f / 3.0f);
        float grain_out = fastTanh(grain_sum * GRAIN_MIX_GAIN) * grain_level_sm;

        // --- SID filter on combined signal (main + grains) ---
        float dry_mix  = mixed * (1.0f - GRAIN_DRY_DUCK * grain_level_sm);
        float combined = dry_mix + grain_out;
        float filtered = grain_sid.Process(combined);

        // --- Output limiter ---
        float final_out = fastTanh(out_dc_hp.processHP(filtered) * 0.75f);  // [F4]

#if CONSOLE_DAC_ENABLE
        final_out = console_dac.Process(final_out);
#endif

        out[0][i] = out[1][i] = final_out * eff_master;
    }
}

// =============================================================================
// SETUP
// =============================================================================

void setup() {
    DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sample_rate = DAISY.get_samplerate();

    // [N2] Precompute log constant for expf-based LFO rate curve.
    LOG_LFO_RATIO = logf(LFO_RATE_MAX_HZ / LFO_RATE_MIN_HZ);

    // [S3] Derive pot smoothing coefficient from target time constant.
    // block_rate = sr / AUDIO_BLOCK_SIZE — must match DaisyDuino configuration.
    // alpha = 1 - exp(-1 / (tau_s * block_rate))
    {
        float block_rate = sample_rate / (float)AUDIO_BLOCK_SIZE;
        ctrl_alpha = 1.0f - expf(-1000.0f / (CTRL_SMOOTH_TAU_MS * block_rate));
    }

    // Pre-compute harmony ratios from semitone table.
    // powf() is fine here — called once at startup, not in the audio path.
    for (int m = 0; m < HARM_NUM_MODES; m++) {
        for (int g = 0; g < 3; g++) {
            harmony_ratios[m][g] = powf(2.0f, HARM_SEMITONES[m][g] / 12.0f);
        }
    }

    // Initialise all subsystems
    input_filt.Init(sample_rate);   // [S1]
    pitch_band.Init(sample_rate, 150.0f);
    pitch_dac.Init(sample_rate, PITCH_DAC_RATE_HZ);
    console_dac.Init(sample_rate, CONSOLE_DAC_RATE_HZ, CONSOLE_DAC_BITS);

    filt_oct_hp.init(); filt_oct_hp.setHP(OCTAVE_HP, sample_rate);
    filt_oct_lp.init(); filt_oct_lp.setLP(OCTAVE_LP, sample_rate);
    dist_dc_hp.init();  dist_dc_hp.setHP(DIST_DC_HP_HZ, sample_rate);   // [F4]
    out_dc_hp.init();   out_dc_hp.setHP(OUT_DC_HP_HZ, sample_rate);     // [F4]

    guitar_dist_chain.Init();
    green_ringer.Init();
    flip_flop.Init();
    wave_folder.Init(sample_rate);

    grain_0.Init(grain_buf_0, GRAIN_RATIO_0);
    grain_1.Init(grain_buf_1, GRAIN_RATIO_1);
    grain_2.Init(grain_buf_2, GRAIN_RATIO_2);

    grain_sid.Init(sample_rate);

    // [B5] Read actual pot positions before audio starts and pre-fill all
    // smoothed values. Without this the callback smooths from hard-coded
    // defaults (0 or 0.5) toward the true positions over the first ~25 ms,
    // producing audible transients — most obvious as a volume lurch on A3.
    potA1_raw = analogRead(A1);
    potA2_raw = analogRead(A2);
    potA3_raw = analogRead(A3);
    potA4_raw = analogRead(A4);
    potA5_raw = analogRead(A5);
    potA6_raw = analogRead(A6);

    ring_sm        = potA1_raw / 1023.0f;
    ws_level_sm    = potA2_raw / 1023.0f;
    master_sm      = potA3_raw / 1023.0f;
    grain_level_sm = potA4_raw / 1023.0f;
    sid_cut_sm     = potA5_raw / 1023.0f;
    lfo_rate_sm    = potA6_raw / 1023.0f;

    pinMode(SW_LFO_TYPE_PIN,    INPUT_PULLUP);
    pinMode(SW_LFO_DEST_PIN,    INPUT_PULLUP);
    pinMode(SW_OCT_MODE_PIN,    INPUT_PULLUP);
    pinMode(SW_HARM_PIN,        INPUT_PULLUP);
    pinMode(SW_LFO_ENABLE_PIN,  INPUT_PULLUP);
    pinMode(LED_PIN,            OUTPUT);
    pinMode(LFO_STATUS_LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    digitalWrite(LFO_STATUS_LED_PIN, HIGH);

    DAISY.begin(AudioCallback);
}

// =============================================================================
// LOOP
//
// D7-D10 are preset-cycling switches with D23 blink feedback.
// D25 is a dedicated LFO enable toggle; D22 mirrors that state.
// Blink count = new preset index + 1 (so preset 0 = 1 blink).
// =============================================================================

void loop() {
    potA1_raw = analogRead(A1);
    potA2_raw = analogRead(A2);
    potA3_raw = analogRead(A3);
    potA4_raw = analogRead(A4);
    potA5_raw = analogRead(A5);
    potA6_raw = analogRead(A6);

    uint32_t now_ms = millis();

    // [F5] Each switch must hold a new level for DEBOUNCE_MS before it counts.
    // The old check timed from the last *press*, so contact bounce on release
    // (hundreds of ms later) registered as a second press and skipped a preset.
    static Debouncer sw7, sw8, sw9, sw10, sw25;

    if (sw7.pressed(SW_LFO_TYPE_PIN, now_ms)) {           // D7: LFO type
        lfo_type = (lfo_type + 1) % LFO_NUM_TYPES;
        triggerBlink(lfo_type + 1);
    }
    if (sw8.pressed(SW_LFO_DEST_PIN, now_ms)) {           // D8: LFO destination
        lfo_dest = (lfo_dest + 1) % LFO_NUM_DESTS;
        triggerBlink(lfo_dest + 1);
    }
    if (sw9.pressed(SW_OCT_MODE_PIN, now_ms)) {           // D9: octave mode
        oct_mode = (oct_mode + 1) % OCT_NUM_MODES;
        triggerBlink(oct_mode + 1);
    }
    if (sw10.pressed(SW_HARM_PIN, now_ms)) {              // D10: harmony mode
        harm_mode = (harm_mode + 1) % HARM_NUM_MODES;
        triggerBlink(harm_mode + 1);
    }
    if (sw25.pressed(SW_LFO_ENABLE_PIN, now_ms)) {        // D25: LFO enable
        lfo_enabled = !lfo_enabled;
    }

    digitalWrite(LFO_STATUS_LED_PIN, lfo_enabled ? HIGH : LOW);
    serviceBlink();
}