// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
/* NES Grain Shimmer V12 + Freeze
   =============================================================================
   Grain shimmer with parallel octavers, ADSR swell, console-style saturation,
   and hold-to-capture freeze loop (repurposes 5th grain voice).
   
   SIGNAL FLOW:
     Input -> asymSat -> grains -> filter -> tiltMorph -> triSat(feedback)
                      -> mix with dry -> swell ADSR -> sum with sub/oct-up -> limiter
     Freeze captures post-mix signal and loops via the 5th grain voice.
   
   FEATURES:
     - 3 grain voices: octave down, fifth up (doubles as freeze), 2 octaves up
     - Flip-flop sub oscillator with leaky integrator (square -> triangle)
     - Green Ringer style octave-up with NES triangle waveshaper
     - "Violin Bow" ADSR macro for 80s Casio string tones
     - Console saturation: C64 input, NES feedback, SNES sub
     - Efficient peak limiter (no buffer scan)
     - Freeze loop via 5th grain:
         * Hold to capture (length = hold time, 60-500ms)
         * Release to loop indefinitely
         * Hold again while looping → captures NEW loop (old keeps playing)
         * Release → seamlessly switches to new loop
         * Pingpong playback, detune, diffusion, comb+multitap reverb
   
   KNOBS:
     A1 - Gain (pre+post, 16 steps)
     A2 - Tilt (voice balance + tonal pivot)
     A3 - Parallel mix (sub + oct-up levels)
     A4 - LFO/Audio rate (range set by D8 switch)
     A5 - Violin Bow macro (attack/decay/sustain/release)
     A6 - Mix (dry <-> wet)
   
   SWITCHES:
     D7  - LFO target: HIGH = vibrato (pitch), LOW = tilt mod
     D8  - LFO range: HIGH = LFO (0.1-15Hz), LOW = audio rate (15-2000Hz)
     D9  - Swell on: LOW = on
     D10 - Oct-up on: LOW = on
     D25 - Bypass: momentary toggle (press to toggle bypass on/off, 10 ms crossfade)
     D26 - Freeze: hold to capture, release to loop, hold again for new capture
*/

#include "DaisyDuino.h"
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <atomic>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// =============================================================================
// SECTION 1: CONFIGURATION
// =============================================================================
namespace Cfg {
    // -- Hardware pins --
    constexpr uint8_t KNOB_GAIN     = A1;
    constexpr uint8_t KNOB_TILT     = A2;
    constexpr uint8_t KNOB_PARMIX   = A3;
    constexpr uint8_t KNOB_LFO_RATE = A4;
    constexpr uint8_t KNOB_SWELL    = A5;
    constexpr uint8_t KNOB_MIX      = A6;
    constexpr uint8_t SW_VIBRATO    = D7;
    constexpr uint8_t SW_LFO_ON     = D8;
    constexpr uint8_t SW_SWELL_ON   = D9;
    constexpr uint8_t SW_OCTUP_ON   = D10;
    constexpr uint8_t SW_BYPASS     = D25;
    constexpr uint8_t SW_FREEZE     = D26;

    // -- Gain staging --
    constexpr float PRE_GAIN_MIN  = 1.0f;
    constexpr float PRE_GAIN_MAX  = 3.0f;
    constexpr float POST_GAIN_MIN = 0.6f;
    constexpr float POST_GAIN_MAX = 1.8f;

    // -- Grains --
    constexpr float GRAIN_SIZE_MS     = 40.0f;
    constexpr float RATIO_OCTAVE_DOWN = 0.5f;
    constexpr float RATIO_FIFTH_UP    = 1.5f;
    constexpr float RATIO_2OCT_UP     = 4.0f;
    constexpr float FEEDBACK_FIXED    = 0.35f;
    constexpr float FEEDBACK_MAX      = 0.95f;

    // -- LFO --
    constexpr float LFO_SLOW_MIN = 0.1f;
    constexpr float LFO_SLOW_MAX = 15.0f;
    constexpr float LFO_FAST_MIN = 15.0f;
    constexpr float LFO_FAST_MAX = 2000.0f;
    constexpr float VIBRATO_DEPTH = 0.0202f;

    // -- Tilt morph --
    constexpr float TILT_MORPH_AMOUNT = 0.35f;

    // -- Parallel mix --
    constexpr float SUB_MAX_LEVEL = 0.55f;
    constexpr float UP_MAX_LEVEL  = 0.35f;

    // -- Channel timing (ms) --
    constexpr float SUB_DELAY_MS = 2.5f;
    constexpr float UP_DELAY_MS  = 1.2f;

    // -- Swell ADSR --
    constexpr float SWELL_ATK_MIN_MS  = 2.0f;
    constexpr float SWELL_ATK_MAX_MS  = 2500.0f;
    constexpr float SWELL_REL_MIN_MS  = 8.0f;
    constexpr float SWELL_REL_MAX_MS  = 900.0f;
    constexpr float SWELL_DECAY_MS    = 35.0f;
    constexpr float SWELL_SUSTAIN_MAX = 1.00f;
    constexpr float SWELL_SUSTAIN_MIN = 0.75f;
    constexpr float SWELL_ENV_ATK_MS  = 1.5f;
    constexpr float SWELL_ENV_REL_MS  = 120.0f;
    constexpr float SWELL_TRIG_THRESH = 0.02f;
    constexpr float SWELL_RETRIG_THRESH = 0.012f;
    constexpr float SWELL_OFF_CONFIRM_MS = 10.0f;
    constexpr float SWELL_REARM_MS = 20.0f;

    // -- Sub octaver (flip-flop with leaky integrator) --
    constexpr float SUB_DET_LP_HZ    = 600.0f;
    constexpr float SUB_SCHMITT_TH   = 0.030f;
    constexpr float SUB_ENV_ATK_MS   = 2.0f;
    constexpr float SUB_ENV_REL_MS   = 140.0f;
    constexpr float SUB_GATE_OPEN    = 0.020f;
    constexpr float SUB_GATE_RANGE   = 0.060f;
    constexpr float SUB_GATE_ATK_MS  = 3.0f;
    constexpr float SUB_GATE_REL_MS  = 60.0f;
    constexpr float SUB_INTEG_HZ     = 120.0f;  // Leaky integrator cutoff

    // -- Oct-up (Green Ringer with NES waveshaper) --
    constexpr float UP_INPUT_HP_HZ   = 80.0f;
    constexpr float UP_OUTPUT_HP_HZ  = 220.0f;
    constexpr float UP_SMOOTH_LP_HZ  = 4500.0f;
    constexpr float UP_ENV_ATK_MS    = 1.5f;
    constexpr float UP_ENV_REL_MS    = 90.0f;
    constexpr float UP_GATE_OPEN     = 0.020f;
    constexpr float UP_GATE_RANGE    = 0.060f;
    constexpr float UP_GATE_ATK_MS   = 3.0f;
    constexpr float UP_GATE_REL_MS   = 80.0f;

    // -- Limiter --
    constexpr float LIM_THRESHOLD = 0.78f;
    constexpr float LIM_RELEASE_MS = 90.0f;
    constexpr float DC_BLOCK_HZ    = 5.0f;    // Hz. Strips the offset the asymmetric saturation leaves. Safe 2..20

    // -- Footswitches --
    constexpr float BYPASS_FADE_MS  = 10.0f;   // ms crossfade on bypass. Safe 2..50
    constexpr int   DEBOUNCE_READS  = 4;       // stable reads (4 ms apart) before a footswitch counts. Safe 2..8

    // -- Freeze (via 5th grain) --
    constexpr float FREEZE_FADE_MS  = 25.0f;
    constexpr float FREEZE_MIN_MS   = 60.0f;
    constexpr float FREEZE_MAX_MS   = 500.0f;
    constexpr float FREEZE_LEVEL    = 1.0f;
    constexpr float FREEZE_DETUNE   = 0.003f;
    
    // -- Freeze diffusion --
    constexpr float DIFF_AP1_HZ = 170.0f;
    constexpr float DIFF_AP2_HZ = 590.0f;
    constexpr float DIFF_AP3_HZ = 1100.0f;
    constexpr float DIFF_AP4_HZ = 2200.0f;
    
    // -- Freeze reverb --
    constexpr float COMB_DELAY_MS   = 43.0f;
    constexpr float COMB_FEEDBACK   = 0.45f;
    constexpr float COMB_LP_HZ      = 2800.0f;
    constexpr float COMB_MIX        = 0.30f;
    
    constexpr float TAP1_MS = 17.0f;
    constexpr float TAP2_MS = 31.0f;
    constexpr float TAP3_MS = 53.0f;
    constexpr float TAP4_MS = 79.0f;
    constexpr float MULTITAP_MIX = 0.25f;
}

// =============================================================================
// SECTION 2: LOOKUP TABLES
// =============================================================================
const float NES_TRI[32] = {
     0.0f/15,  1.0f/15,  2.0f/15,  3.0f/15,  4.0f/15,  5.0f/15,  6.0f/15,  7.0f/15,
     8.0f/15,  9.0f/15, 10.0f/15, 11.0f/15, 12.0f/15, 13.0f/15, 14.0f/15, 15.0f/15,
    15.0f/15, 14.0f/15, 13.0f/15, 12.0f/15, 11.0f/15, 10.0f/15,  9.0f/15,  8.0f/15,
     7.0f/15,  6.0f/15,  5.0f/15,  4.0f/15,  3.0f/15,  2.0f/15,  1.0f/15,  0.0f/15
};

const float GAIN_STEPS[16] = {
     0.0f/15,  1.0f/15,  2.0f/15,  3.0f/15,  4.0f/15,  5.0f/15,  6.0f/15,  7.0f/15,
     8.0f/15,  9.0f/15, 10.0f/15, 11.0f/15, 12.0f/15, 13.0f/15, 14.0f/15, 15.0f/15
};

// =============================================================================
// SECTION 3: UTILITY FUNCTIONS
// =============================================================================
inline float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

inline float quantize16(float x) {
    int step = (int)(x * 15.99f);
    if (step < 0) step = 0;
    if (step > 15) step = 15;
    return GAIN_STEPS[step];
}

inline float nesTriangleLerp(float phase) {
    float idx = phase * 31.0f;
    int i0 = (int)idx & 31;
    int i1 = (i0 + 1) & 31;
    float frac = idx - (int)idx;
    return NES_TRI[i0] + (NES_TRI[i1] - NES_TRI[i0]) * frac;
}

// NES triangle as a waveshaper transfer function
// Maps amplitude through the 4-bit stepped triangle curve
inline float nesTriangleShape(float x) {
    float ax = fabsf(x);
    // Normalize input to 0..1 range with soft clamp at 1.5
    ax = clampf(ax, 0.0f, 1.5f) / 1.5f;
    // Use rising portion of triangle table (0..0.5) as shaping curve
    // This gives us a 0->1 response with 4-bit stairstepping
    return nesTriangleLerp(ax * 0.5f);
}

inline float triSat(float x) {
    float sign = (x >= 0.0f) ? 1.0f : -1.0f;
    float ax = fabsf(x);
    if (ax <= 0.5f) return x;
    if (ax <= 1.5f) {
        float phase = 0.5f + (ax - 0.5f) * 0.5f;
        return sign * (0.5f + nesTriangleLerp(phase) * 0.5f);
    }
    return sign * 0.95f;
}

inline float softClip(float x) {
    if (x > 1.5f) return 0.935f;
    if (x < -1.5f) return -0.935f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

inline float asymSat(float x) {
    if (x > 0.0f) return x / (1.0f + x * 0.3f);
    else          return x / (1.0f - x * 0.5f);
}

inline float snesSat(float x) {
    float ax = fabsf(x);
    if (ax < 0.5f) return x;
    float over = ax - 0.5f;
    float compressed = 0.5f + over / (1.0f + over * 2.0f);
    return (x >= 0.0f) ? compressed : -compressed;
}

// -- NES Triangle RNG --
// 4-bit LFSR with triangle table feedback for maximum console flavor.
// Statistically terrible, aesthetically perfect for grain jitter.
static uint8_t nesRngState = 7;      // 4-bit: 0-15
static uint8_t nesRngPhase = 0;

inline float randf() {
    // 4-bit LFSR with triangle-derived feedback
    uint8_t tap1 = nesRngState & 1;
    uint8_t tap2 = (nesRngState >> 2) & 1;
    uint8_t triFeedback = (uint8_t)(NES_TRI[nesRngPhase] * 15.0f) & 1;
    uint8_t newBit = tap1 ^ tap2 ^ triFeedback;
    
    nesRngState = ((nesRngState << 1) | newBit) & 0xF;
    nesRngPhase = (nesRngPhase + nesRngState) & 31;
    
    // Output through triangle table for maximum NES energy
    return NES_TRI[(nesRngState * 2 + nesRngPhase) & 31];
}

// =============================================================================
// SECTION 4: FILTER STRUCTS
// =============================================================================
struct LP1 {
    float y, coeff;
    LP1() : y(0.0f), coeff(0.1f) {}
    void set(float fc, float sr) { coeff = 1.0f - expf(-2.0f * (float)M_PI * fc / sr); }
    float process(float in) { y += coeff * (in - y); return y; }
};

struct HP1 {
    float x1, y, a;
    HP1() : x1(0.0f), y(0.0f), a(0.99f) {}
    void set(float fc, float sr) { a = expf(-2.0f * (float)M_PI * fc / sr); }
    float process(float x) {
        float out = a * (y + x - x1);
        x1 = x; y = out;
        return out;
    }
};

struct Allpass1 {
    float a, x1, y1;
    Allpass1() : a(0.0f), x1(0.0f), y1(0.0f) {}
    void set(float fc, float sr) {
        float k = tanf((float)M_PI * fc / sr);
        a = (1.0f - k) / (1.0f + k);
    }
    float process(float x) {
        float y = -a * x + x1 + a * y1;
        x1 = x; y1 = y;
        return y;
    }
};

// =============================================================================
// SECTION 5: INFRASTRUCTURE
// =============================================================================
#define GRAIN_BUF_SIZE 8192
#define GRAIN_BUF_MASK (GRAIN_BUF_SIZE - 1u)

#define FREEZE_BUF_SIZE 24000
#define REVERB_BUF_SIZE 4096

struct TimingDelay {
    static constexpr int MAX_DELAY = 480;
    float buf[MAX_DELAY];
    int idx, delaySamps;

    TimingDelay() : idx(0), delaySamps(0) { memset(buf, 0, sizeof(buf)); }

    void init(float delayMs, float sr) {
        delaySamps = (int)(delayMs * sr / 1000.0f);
        if (delaySamps < 0) delaySamps = 0;
        if (delaySamps >= MAX_DELAY) delaySamps = MAX_DELAY - 1;
        memset(buf, 0, sizeof(buf));
        idx = 0;
    }

    float process(float x) {
        if (delaySamps == 0) return x;
        int readIdx = idx - delaySamps;
        if (readIdx < 0) readIdx += MAX_DELAY;
        float out = buf[readIdx];
        buf[idx] = x;
        if (++idx >= MAX_DELAY) idx = 0;
        return out;
    }
};

struct PeakLimiter {
    float g, peakHold, relCoeff, peakDecay, thr, hardClip;

    PeakLimiter() : g(1.0f), peakHold(0.0f), relCoeff(0.0005f),
                   peakDecay(0.9999f), thr(0.78f), hardClip(0.88f) {}

    void init(float sr, float threshold, float relMs) {
        thr = threshold;
        g = 1.0f;
        peakHold = 0.0f;
        hardClip = threshold + 0.10f;
        peakDecay = 1.0f - (1.0f / (5.0f * 0.001f * sr));
        relCoeff = 1.0f - expf(-1.0f / fmaxf(1.0f, relMs * 0.001f * sr));
    }

    float process(float x) {
        float ax = fabsf(x);
        peakHold = (ax > peakHold) ? ax : peakHold * peakDecay;
        float tg = (peakHold > thr) ? thr / peakHold : 1.0f;
        g = (tg < g) ? tg : g + relCoeff * (tg - g);
        float out = x * g;
        return clampf(out, -hardClip, hardClip);
    }
};

// =============================================================================
// SECTION 6: EFFECTS
// =============================================================================
struct TiltMorph {
    LP1 splitLP;
    float amount;

    TiltMorph() : amount(Cfg::TILT_MORPH_AMOUNT) {}

    void setPivot(float fc, float sr) { splitLP.set(fc, sr); }

    float process(float x, float morph01) {
        morph01 = clampf(morph01, 0.0f, 1.0f);
        float low = splitLP.process(x);
        float high = x - low;
        float lowShelf  = low * (1.0f + amount) + high * (1.0f - amount);
        float highShelf = low * (1.0f - amount) + high * (1.0f + amount);
        return lowShelf + (highShelf - lowShelf) * morph01;
    }
};

struct SwellEffect {
    float envValue, envAttackCoeff, envReleaseCoeff;
    bool gateOn;
    int offCount, offNeeded;
    bool canRetrigger;
    int rearmCount, rearmNeeded;
    enum State { IDLE, ATTACK, DECAY, SUSTAIN, RELEASE } state;
    float gain, atkCoeff, decCoeff, relCoeff, sustainLevel, sr;

    SwellEffect() : envValue(0), envAttackCoeff(0), envReleaseCoeff(0),
        gateOn(false), offCount(0), offNeeded(1), canRetrigger(true),
        rearmCount(0), rearmNeeded(1), state(IDLE), gain(0),
        atkCoeff(0.01f), decCoeff(0.01f), relCoeff(0.01f),
        sustainLevel(1.0f), sr(48000.0f) {}

    void init(float sampleRate) {
        sr = sampleRate;
        envAttackCoeff  = 1.0f - expf(-1.0f / (Cfg::SWELL_ENV_ATK_MS * 0.001f * sr + 1e-9f));
        envReleaseCoeff = 1.0f - expf(-1.0f / (Cfg::SWELL_ENV_REL_MS * 0.001f * sr + 1e-9f));
        envValue = 0.0f;
        offNeeded   = (int)fmaxf(1.0f, Cfg::SWELL_OFF_CONFIRM_MS * sr / 1000.0f);
        rearmNeeded = (int)fmaxf(1.0f, Cfg::SWELL_REARM_MS * sr / 1000.0f);
        gateOn = false; offCount = 0; canRetrigger = true; rearmCount = 0;
        state = IDLE; gain = 0.0f;
    }

    void setMacro(float k) {
        k = clampf(k, 0.0f, 1.0f);
        float atkMs = Cfg::SWELL_ATK_MIN_MS * powf(Cfg::SWELL_ATK_MAX_MS / Cfg::SWELL_ATK_MIN_MS, k);
        atkCoeff = 1.0f - expf(-4.0f / fmaxf(1.0f, atkMs * sr / 1000.0f));
        decCoeff = 1.0f - expf(-4.0f / fmaxf(1.0f, Cfg::SWELL_DECAY_MS * sr / 1000.0f));
        sustainLevel = Cfg::SWELL_SUSTAIN_MAX - (Cfg::SWELL_SUSTAIN_MAX - Cfg::SWELL_SUSTAIN_MIN) * k;
        float relMs = Cfg::SWELL_REL_MIN_MS * powf(Cfg::SWELL_REL_MAX_MS / Cfg::SWELL_REL_MIN_MS, k);
        relCoeff = 1.0f - expf(-4.0f / fmaxf(1.0f, relMs * sr / 1000.0f));
    }

    float process(float audioIn, float detectIn, bool bypass) {
        if (bypass) {
            envValue = 0; gateOn = false; offCount = 0;
            canRetrigger = true; rearmCount = 0; state = IDLE; gain = 0;
            return audioIn;
        }

        float inAbs = fabsf(detectIn);
        envValue += ((inAbs > envValue) ? envAttackCoeff : envReleaseCoeff) * (inAbs - envValue);

        if (!gateOn) {
            if (envValue > Cfg::SWELL_TRIG_THRESH && canRetrigger) {
                gateOn = true; offCount = 0; canRetrigger = false; rearmCount = 0;
                state = ATTACK; gain = 0.0f;
            }
        } else {
            if (envValue < Cfg::SWELL_RETRIG_THRESH) {
                if (++offCount >= offNeeded) {
                    gateOn = false; offCount = 0;
                    if (state != IDLE && state != RELEASE) state = RELEASE;
                }
            } else { offCount = 0; }
        }

        if (!gateOn) { if (++rearmCount >= rearmNeeded) canRetrigger = true; }
        else { rearmCount = 0; }

        switch (state) {
            default:
            case IDLE: gain = 0.0f; break;
            case ATTACK:
                gain += atkCoeff * (1.0f - gain);
                if (gain >= 0.995f) { gain = 1.0f; state = (sustainLevel >= 0.999f) ? SUSTAIN : DECAY; }
                break;
            case DECAY:
                gain += decCoeff * (sustainLevel - gain);
                if (fabsf(gain - sustainLevel) < 0.005f) { gain = sustainLevel; state = SUSTAIN; }
                break;
            case SUSTAIN: gain = sustainLevel; break;
            case RELEASE:
                gain += relCoeff * (0.0f - gain);
                if (gain <= 0.005f) { gain = 0.0f; state = IDLE; }
                break;
        }
        return audioIn * gain;
    }
};

// =============================================================================
// SECTION 7: OCTAVERS
// =============================================================================

// -- Flip-Flop Octave Down with Leaky Integrator --
// Divides frequency by 2 using a flip-flop, then integrates the square wave
// into a triangle-like shape. The "leak" prevents DC buildup.
struct FlipFlopOctDown {
    LP1 detLP;
    LP1 integrator;     // Leaky integrator: square -> triangle
    float env, envA, envR;
    bool schmittState;
    bool flipFlop;
    float gateSm, gateAtk, gateRel;
    float sr;

    FlipFlopOctDown() : env(0), envA(0), envR(0), schmittState(false),
        flipFlop(false), gateSm(0), gateAtk(0.01f), gateRel(0.001f), sr(48000) {}

    void init(float sampleRate) {
        sr = sampleRate;
        detLP.set(Cfg::SUB_DET_LP_HZ, sr);
        
        // Leaky integrator: lower cutoff = more triangular, higher = more square
        // ~120Hz gives nice triangle shape on bass guitar fundamentals
        integrator.set(Cfg::SUB_INTEG_HZ, sr);
        
        envA = 1.0f - expf(-1.0f / (Cfg::SUB_ENV_ATK_MS * 0.001f * sr + 1e-9f));
        envR = 1.0f - expf(-1.0f / (Cfg::SUB_ENV_REL_MS * 0.001f * sr + 1e-9f));
        gateAtk = 1.0f - expf(-1.0f / (Cfg::SUB_GATE_ATK_MS * 0.001f * sr + 1e-9f));
        gateRel = 1.0f - expf(-1.0f / (Cfg::SUB_GATE_REL_MS * 0.001f * sr + 1e-9f));
        env = gateSm = 0;
        schmittState = flipFlop = false;
    }

    float process(float xIn) {
        // Lowpass for cleaner pitch detection
        float d = detLP.process(xIn);
        
        // Envelope follower
        float a = fabsf(d);
        env += ((a > env) ? envA : envR) * (a - env);

        // Schmitt trigger zero-crossing detector
        bool prev = schmittState;
        if (!schmittState) {
            if (d > Cfg::SUB_SCHMITT_TH) schmittState = true;
        } else {
            if (d < -Cfg::SUB_SCHMITT_TH) schmittState = false;
        }

        // Flip-flop toggles on rising edge → divides frequency by 2
        if (!prev && schmittState) {
            flipFlop = !flipFlop;
        }

        // Square wave: +1 or -1
        float sq = flipFlop ? 1.0f : -1.0f;
        
        // Integrate square wave into triangle-like shape
        // The leaky integrator slews the edges into ramps
        float tri = integrator.process(sq);
        
        // Normalize output (integrator reduces amplitude)
        tri *= 2.5f;

        // Envelope gate
        float gateTarget = clampf((env - Cfg::SUB_GATE_OPEN) / (Cfg::SUB_GATE_RANGE + 1e-9f), 0.0f, 1.0f);
        gateSm += ((gateTarget > gateSm) ? gateAtk : gateRel) * (gateTarget - gateSm);

        return tri * gateSm;
    }
};

// -- Green Ringer Style Octave Up with NES Triangle Waveshaper --
// Full-wave rectification doubles the frequency. Using the NES triangle
// table as the shaping curve adds 4-bit stairstepping for console character.
struct GreenRingerOctUp {
    HP1 inputHP;        // Block DC on input
    HP1 outputHP;       // Remove DC from rectified signal
    LP1 smoothLP;       // Smooth the rectified signal slightly
    float env, envA, envR;
    float gateSm, gateAtk, gateRel;
    float sr;

    GreenRingerOctUp() : env(0), envA(0), envR(0),
        gateSm(0), gateAtk(0.01f), gateRel(0.001f), sr(48000) {}

    void init(float sampleRate) {
        sr = sampleRate;
        
        // Input highpass removes any DC before rectification
        inputHP.set(Cfg::UP_INPUT_HP_HZ, sr);
        
        // Output highpass removes DC created by rectification
        // Higher frequency here pulls out more fundamental, making it more "ringy"
        outputHP.set(Cfg::UP_OUTPUT_HP_HZ, sr);
        
        // Gentle smoothing to soften harsh edges
        smoothLP.set(Cfg::UP_SMOOTH_LP_HZ, sr);
        
        // Envelope follower for gating
        envA = 1.0f - expf(-1.0f / (Cfg::UP_ENV_ATK_MS * 0.001f * sr + 1e-9f));
        envR = 1.0f - expf(-1.0f / (Cfg::UP_ENV_REL_MS * 0.001f * sr + 1e-9f));
        gateAtk = 1.0f - expf(-1.0f / (Cfg::UP_GATE_ATK_MS * 0.001f * sr + 1e-9f));
        gateRel = 1.0f - expf(-1.0f / (Cfg::UP_GATE_REL_MS * 0.001f * sr + 1e-9f));
        
        env = gateSm = 0;
    }

    float process(float xIn) {
        // Envelope follower on raw input
        float inAbs = fabsf(xIn);
        env += ((inAbs > env) ? envA : envR) * (inAbs - env);
        
        // Gate calculation
        float gateTarget = clampf((env - Cfg::UP_GATE_OPEN) / (Cfg::UP_GATE_RANGE + 1e-9f), 0.0f, 1.0f);
        gateSm += ((gateTarget > gateSm) ? gateAtk : gateRel) * (gateTarget - gateSm);
        
        // DC block input
        float x = inputHP.process(xIn);
        
        // Full-wave rectification using NES triangle as shaping curve
        // This doubles the frequency (octave up) with 4-bit character
        float rect = nesTriangleShape(x) * 1.4f;
        
        // Remove DC offset created by rectification
        // This also attenuates some fundamental, enhancing the octave-up
        float y = outputHP.process(rect);
        
        // Gentle smoothing
        y = smoothLP.process(y);
        
        // Apply gate and scale
        return y * gateSm * 1.6f;
    }
};

// =============================================================================
// SECTION 8: GRAINS
// =============================================================================
struct Grain {
    float readPos, phase, rate, sizeSamps;
    bool active;

    Grain() : readPos(0), phase(0), rate(1), sizeSamps(1920), active(false) {}

    void trigger(float pos, float r, float size) {
        readPos = pos; phase = 0; rate = r; sizeSamps = size; active = true;
    }

    float process(const float* buf) {
        if (!active) return 0.0f;
        float window = nesTriangleLerp(phase);
        int i0 = (int)readPos & GRAIN_BUF_MASK;
        int i1 = (i0 + 1) & GRAIN_BUF_MASK;
        float frac = readPos - (int)readPos;
        float samp = buf[i0] + (buf[i1] - buf[i0]) * frac;
        samp *= window;
        readPos += rate;
        if (readPos >= (float)GRAIN_BUF_SIZE) readPos -= (float)GRAIN_BUF_SIZE;
        phase += 1.0f / sizeSamps;
        if (phase >= 1.0f) active = false;
        return samp;
    }
};

struct GrainVoice {
    Grain grains[3];
    float baseRate, sizeSamps, triggerInterval, triggerCount, sr;

    void init(float sampleRate, float pitchRatio) {
        sr = sampleRate;
        baseRate = pitchRatio;
        sizeSamps = Cfg::GRAIN_SIZE_MS * sr / 1000.0f;
        triggerInterval = sizeSamps / 2.0f;
        triggerCount = randf() * triggerInterval;
        for (int i = 0; i < 3; i++) grains[i].active = false;
    }

    float process(const float* buf, uint32_t writeIdx, float pitchMod = 0.0f) {
        float modRate = baseRate * (1.0f + pitchMod * Cfg::VIBRATO_DEPTH);
        float out = 0.0f;

        for (int i = 0; i < 3; i++) {
            if (grains[i].active) {
                grains[i].rate = modRate;
                out += grains[i].process(buf);
            }
        }

        if (++triggerCount >= triggerInterval) {
            triggerCount = 0;
            for (int i = 0; i < 3; i++) {
                if (!grains[i].active) {
                    // Start far enough back that a fast grain (rate > 1) never overtakes the write head
                    float offset = fmaxf(sizeSamps * 0.75f, (modRate - 1.0f) * sizeSamps + sizeSamps * 0.25f);
                    float pos = (float)(writeIdx & GRAIN_BUF_MASK) - offset;  // mask first: float loses whole samples past 2^24
                    if (pos < 0) pos += (float)GRAIN_BUF_SIZE;
                    grains[i].trigger(pos, modRate, sizeSamps);
                    break;
                }
            }
        }
        return out * 0.5f;
    }
};

// =============================================================================
// SECTION 8B: FREEZE GRAIN VOICE (replaces 5th when engaged)
// =============================================================================
struct FreezeGrainVoice {
    // Double buffer for seamless re-capture
    float freezeBuf[2][FREEZE_BUF_SIZE];
    int freezeLen[2];        // Length of each buffer
    int playBuf;             // Which buffer is currently playing (0 or 1)
    int captureBuf;          // Which buffer we're capturing to
    int captureIdx;          // Current capture position
    int freezeMinLen;
    int freezeMaxLen;
    
    // State machine
    enum Mode { NORMAL, CAPTURING, FROZEN } mode;
    bool wasLooping;         // True if we started capture from FROZEN state
    bool lastButtonState;
    
    // Pingpong playback with detune
    float phase1, phase2;
    float phaseInc1, phaseInc2;
    float basePhaseInc;
    int dir1, dir2;
    
    // Outgoing loop: keeps playing while it crossfades out under a new capture
    int oldBuf, xfadeLeft, xfadeLen;
    float oldPhase1, oldPhase2, oldInc1, oldInc2;
    int oldDir1, oldDir2;
    
    // Diffusion
    Allpass1 diffAP[4];
    
    // Comb filter
    float combBuf[REVERB_BUF_SIZE];
    int combIdx;
    int combDelay;
    LP1 combLP;
    
    // Multitap
    float tapBuf[REVERB_BUF_SIZE];
    int tapIdx;
    int tap1, tap2, tap3, tap4;
    
    // Envelope
    float env;
    float envCoeff;
    
    float sr;
    
    // Normal grain mode
    Grain grains[3];
    float baseRate, sizeSamps, triggerInterval, triggerCount;

    FreezeGrainVoice() : playBuf(0), captureBuf(1), captureIdx(0),
        freezeMinLen(2880), freezeMaxLen(24000),
        mode(NORMAL), wasLooping(false), lastButtonState(false),
        phase1(0), phase2(0.5f), phaseInc1(0), phaseInc2(0), basePhaseInc(0),
        dir1(1), dir2(1), oldBuf(0), xfadeLeft(0), xfadeLen(1200),
        oldPhase1(0), oldPhase2(0), oldInc1(0), oldInc2(0), oldDir1(1), oldDir2(1), combIdx(0), combDelay(2064), tapIdx(0),
        tap1(816), tap2(1488), tap3(2544), tap4(3792),
        env(0), envCoeff(0.001f), sr(48000),
        baseRate(1.5f), sizeSamps(1920), triggerInterval(960), triggerCount(0) {
        memset(freezeBuf, 0, sizeof(freezeBuf));
        freezeLen[0] = freezeLen[1] = 4800;
        memset(combBuf, 0, sizeof(combBuf));
        memset(tapBuf, 0, sizeof(tapBuf));
    }

    void init(float sampleRate) {
        sr = sampleRate;
        
        freezeMinLen = (int)(Cfg::FREEZE_MIN_MS * sr / 1000.0f);
        freezeMaxLen = (int)(Cfg::FREEZE_MAX_MS * sr / 1000.0f);
        if (freezeMinLen < 256) freezeMinLen = 256;
        if (freezeMaxLen > FREEZE_BUF_SIZE - 1) freezeMaxLen = FREEZE_BUF_SIZE - 1;
        freezeLen[0] = freezeLen[1] = freezeMinLen;
        
        basePhaseInc = 1.0f / (float)freezeLen[playBuf];
        phaseInc1 = basePhaseInc * (1.0f - Cfg::FREEZE_DETUNE);
        phaseInc2 = basePhaseInc * (1.0f + Cfg::FREEZE_DETUNE);
        envCoeff = 1.0f - expf(-1.0f / (Cfg::FREEZE_FADE_MS * 0.001f * sr + 1e-9f));
        xfadeLen = (int)fmaxf(1.0f, Cfg::FREEZE_FADE_MS * sr / 1000.0f);
        xfadeLeft = 0;
        
        diffAP[0].set(Cfg::DIFF_AP1_HZ, sr);
        diffAP[1].set(Cfg::DIFF_AP2_HZ, sr);
        diffAP[2].set(Cfg::DIFF_AP3_HZ, sr);
        diffAP[3].set(Cfg::DIFF_AP4_HZ, sr);
        
        combDelay = (int)(Cfg::COMB_DELAY_MS * sr / 1000.0f);
        if (combDelay >= REVERB_BUF_SIZE) combDelay = REVERB_BUF_SIZE - 1;
        combLP.set(Cfg::COMB_LP_HZ, sr);
        combIdx = 0;
        memset(combBuf, 0, sizeof(combBuf));
        
        tap1 = (int)(Cfg::TAP1_MS * sr / 1000.0f);
        tap2 = (int)(Cfg::TAP2_MS * sr / 1000.0f);
        tap3 = (int)(Cfg::TAP3_MS * sr / 1000.0f);
        tap4 = (int)(Cfg::TAP4_MS * sr / 1000.0f);
        if (tap4 >= REVERB_BUF_SIZE) tap4 = REVERB_BUF_SIZE - 1;
        tapIdx = 0;
        memset(tapBuf, 0, sizeof(tapBuf));
        
        baseRate = Cfg::RATIO_FIFTH_UP;
        sizeSamps = Cfg::GRAIN_SIZE_MS * sr / 1000.0f;
        triggerInterval = sizeSamps / 2.0f;
        triggerCount = randf() * triggerInterval;
        
        phase1 = 0;
        phase2 = 0.5f;
        dir1 = dir2 = 1;
        env = 0;
        mode = NORMAL;
        wasLooping = false;
        lastButtonState = false;
        captureIdx = 0;
        playBuf = 0;
        captureBuf = 1;
        
        for (int i = 0; i < 3; i++) grains[i].active = false;
        memset(freezeBuf, 0, sizeof(freezeBuf));
    }

    void feedPostMix(float mixedSample) {
        if (mode == CAPTURING) {
            if (captureIdx < freezeMaxLen) {
                freezeBuf[captureBuf][captureIdx++] = mixedSample;
            }
        }
    }

    void finalizeCapture() {
        if (captureIdx < freezeMinLen) {
            // Short press: pad with silence (the buffer is no longer cleared on press)
            memset(&freezeBuf[captureBuf][captureIdx], 0, (freezeMinLen - captureIdx) * sizeof(float));
            captureIdx = freezeMinLen;
        }
        freezeLen[captureBuf] = captureIdx;
        
        // Apply fade at boundaries
        int fadeLen = freezeLen[captureBuf] / 8;
        if (fadeLen < 64) fadeLen = 64;
        if (fadeLen > freezeLen[captureBuf] / 2) fadeLen = freezeLen[captureBuf] / 2;
        
        for (int i = 0; i < fadeLen; i++) {
            float fade = (float)i / (float)fadeLen;
            freezeBuf[captureBuf][i] *= fade;
            freezeBuf[captureBuf][freezeLen[captureBuf] - 1 - i] *= fade;
        }
        
        // If a loop is already sounding, keep it playing and crossfade it out
        if (env > 0.001f) {
            oldBuf = playBuf;
            oldPhase1 = phase1; oldPhase2 = phase2;
            oldInc1 = phaseInc1; oldInc2 = phaseInc2;
            oldDir1 = dir1; oldDir2 = dir2;
            xfadeLeft = xfadeLen;
        }
        
        // Swap buffers: captured buffer becomes play buffer
        playBuf = captureBuf;
        captureBuf = 1 - captureBuf;  // Toggle 0<->1
        
        // Update playback rates for new buffer length
        basePhaseInc = 1.0f / (float)freezeLen[playBuf];
        phaseInc1 = basePhaseInc * (1.0f - Cfg::FREEZE_DETUNE);
        phaseInc2 = basePhaseInc * (1.0f + Cfg::FREEZE_DETUNE);
        phase1 = 0;
        phase2 = 0.5f;
        dir1 = 1;
        dir2 = 1;
        // Reverb keeps running so its tail carries across the switch
    }

    inline float readPlay(int buf, float phase) {
        int len = freezeLen[buf];
        float pos = phase * (float)(len - 1);
        int i0 = (int)pos;
        float frac = pos - (float)i0;
        if (i0 >= len - 1) i0 = len - 2;
        if (i0 < 0) i0 = 0;
        return freezeBuf[buf][i0] + (freezeBuf[buf][i0 + 1] - freezeBuf[buf][i0]) * frac;
    }
    
    // Two detuned pingpong heads, each under a raised-cosine weight
    inline float pairOut(int buf, float p1, float p2) {
        float win1 = 0.5f + 0.5f * cosf(p1 * 2.0f * (float)M_PI);
        float win2 = 0.5f + 0.5f * cosf(p2 * 2.0f * (float)M_PI);
        return readPlay(buf, p1) * win1 + readPlay(buf, p2) * win2;
    }
    
    static inline void pingpong(float &p, int &dir, float inc) {
        p += inc * (float)dir;
        if (p >= 1.0f) { p = 1.0f; dir = -1; }
        if (p <= 0.0f) { p = 0.0f; dir = 1; }
    }
    
    inline float readDelay(const float* buf, int wIdx, int delaySamps) {
        int readIdx = wIdx - delaySamps;
        while (readIdx < 0) readIdx += REVERB_BUF_SIZE;
        return buf[readIdx];
    }

    float process(const float* grainBuf, uint32_t writeIdx, bool buttonPressed, float pitchMod = 0.0f) {
        bool risingEdge = buttonPressed && !lastButtonState;
        bool fallingEdge = !buttonPressed && lastButtonState;
        lastButtonState = buttonPressed;

        // State machine transitions
        switch (mode) {
            case NORMAL:
                if (risingEdge) {
                    // Start first capture
                    mode = CAPTURING;
                    wasLooping = false;
                    captureIdx = 0;
                }
                break;
                
            case CAPTURING:
                if (fallingEdge) {
                    // Finish capture, start/continue looping
                    finalizeCapture();
                    mode = FROZEN;
                }
                break;
                
            case FROZEN:
                if (risingEdge) {
                    // Start re-capture (old loop keeps playing)
                    mode = CAPTURING;
                    wasLooping = true;
                    captureIdx = 0;
                }
                break;
        }

        // Determine envelope target
        // Play loop if: FROZEN, or (CAPTURING while wasLooping)
        bool shouldPlayLoop = (mode == FROZEN) || (mode == CAPTURING && wasLooping);
        float envTarget = shouldPlayLoop ? 1.0f : 0.0f;
        env += envCoeff * (envTarget - env);

        // Normal grain processing (fades out when looping)
        float grainOut = 0.0f;
        if (env < 0.999f) {
            float modRate = baseRate * (1.0f + pitchMod * Cfg::VIBRATO_DEPTH);
            
            for (int i = 0; i < 3; i++) {
                if (grains[i].active) {
                    grains[i].rate = modRate;
                    grainOut += grains[i].process(grainBuf);
                }
            }

            if (++triggerCount >= triggerInterval) {
                triggerCount = 0;
                for (int i = 0; i < 3; i++) {
                    if (!grains[i].active) {
                        float offset = sizeSamps * 0.75f;
                        float pos = (float)(writeIdx & GRAIN_BUF_MASK) - offset;  // mask first: float loses whole samples past 2^24
                        if (pos < 0) pos += (float)GRAIN_BUF_SIZE;
                        grains[i].trigger(pos, modRate, sizeSamps);
                        break;
                    }
                }
            }
            grainOut *= 0.5f;
        }

        // Freeze loop processing
        float freezeOut = 0.0f;
        if (env > 0.001f && freezeLen[playBuf] > 0) {
            freezeOut = pairOut(playBuf, phase1, phase2);
            if (xfadeLeft > 0) {
                // Linear crossfade from the outgoing loop to the new one
                float g = (float)xfadeLeft / (float)xfadeLen;
                freezeOut = freezeOut * (1.0f - g) + pairOut(oldBuf, oldPhase1, oldPhase2) * g;
                pingpong(oldPhase1, oldDir1, oldInc1);
                pingpong(oldPhase2, oldDir2, oldInc2);
                xfadeLeft--;
            }
            freezeOut *= 1.2f * Cfg::FREEZE_LEVEL;
            
            freezeOut = diffAP[0].process(freezeOut);
            freezeOut = diffAP[1].process(freezeOut);
            freezeOut = diffAP[2].process(freezeOut);
            freezeOut = diffAP[3].process(freezeOut);
            
            tapBuf[tapIdx] = freezeOut;
            float t1 = readDelay(tapBuf, tapIdx, tap1) * 0.4f;
            float t2 = readDelay(tapBuf, tapIdx, tap2) * 0.3f;
            float t3 = readDelay(tapBuf, tapIdx, tap3) * 0.2f;
            float t4 = readDelay(tapBuf, tapIdx, tap4) * 0.15f;
            float tapOut = t1 + t2 + t3 + t4;
            tapIdx = (tapIdx + 1) % REVERB_BUF_SIZE;
            
            float combRead = readDelay(combBuf, combIdx, combDelay);
            float combFb = combLP.process(combRead) * Cfg::COMB_FEEDBACK;
            combBuf[combIdx] = freezeOut + combFb;
            float combOut = combRead;
            combIdx = (combIdx + 1) % REVERB_BUF_SIZE;
            
            freezeOut = freezeOut * (1.0f - Cfg::MULTITAP_MIX - Cfg::COMB_MIX) 
                      + tapOut * Cfg::MULTITAP_MIX 
                      + combOut * Cfg::COMB_MIX;

            // Advance phases (pingpong)
            pingpong(phase1, dir1, phaseInc1);
            pingpong(phase2, dir2, phaseInc2);
        }

        return grainOut * (1.0f - env) + freezeOut * env;
    }
};

// =============================================================================
// SECTION 9: GLOBALS
// =============================================================================
static DaisyHardware hw;
static float grainBuf[GRAIN_BUF_SIZE];
static uint32_t writeIdx = 0;
static float sr = 48000.0f;

static GrainVoice vOctDown, vOctUp;
static FreezeGrainVoice vFifth;
static LP1 filter, fbFilter;
static TiltMorph tiltMorph;
static SwellEffect swell;

static FlipFlopOctDown subFF;
static HP1 subHP;
static LP1 subLP;
static TimingDelay subDelay;

static GreenRingerOctUp greenRinger;
static HP1 upHP;
static LP1 upLP;
static TimingDelay upDelay;

static PeakLimiter outLim;
static HP1 dcBlock;

static float sGain = 0.5f, sTilt = 0.5f, sParMix = 0.0f;
static float sLFORate = 0.0f, sSwell = 0.5f, sMix = 0.5f;
static float preGain = 1.0f, postGain = 1.0f;
static float smoothMix = 0.5f, smoothPar = 0.0f;   // knob glides (no zipper noise)

static float lfoPhase = 0.0f, lfoValue = 0.0f;
static bool lastVibratoMode = false;
static bool lastAudioRateMode = false;
static float smoothTilt = 0.5f, smoothPitchMod = 0.0f;

static std::atomic<bool> swVibrato{false};
static std::atomic<bool> swAudioRate{false};  // false = LFO, true = audio rate
static std::atomic<bool> swSwellOn{false};
static std::atomic<bool> swOctUpOn{false};
static std::atomic<bool> swBypass{false};
static std::atomic<bool> swFreezeHeld{false};

static bool bypassLatch = false;
static bool lastBypassReading = true;

// Footswitch debounce: a new level only counts after DEBOUNCE_READS identical reads
struct Debounce {
    bool stable = true, last = true;   // HIGH = released (INPUT_PULLUP)
    int count = 0;
    bool update(bool raw) {
        if (raw != last) { last = raw; count = 0; }
        else if (raw != stable && ++count >= Cfg::DEBOUNCE_READS - 1) stable = raw;
        return stable;
    }
};
static Debounce bypassDb, freezeDb;

// =============================================================================
// SECTION 10: AUDIO CALLBACK
// =============================================================================
void AudioCallback(float **in, float **out, size_t size) {
    // Bypass crossfades instead of cutting, and the effect keeps running underneath
    // so engaging it again doesn't restart from stale buffers.
    static float bypassMix = 0.0f;   // 0 = effect, 1 = dry
    float bypassTarget = swBypass.load(std::memory_order_relaxed) ? 1.0f : 0.0f;
    float bypassStep = 1000.0f / (Cfg::BYPASS_FADE_MS * sr);

    bool vibratoMode = swVibrato.load(std::memory_order_relaxed);
    bool audioRateMode = swAudioRate.load(std::memory_order_relaxed);
    bool swellOn = swSwellOn.load(std::memory_order_relaxed);
    bool octUpOn = swOctUpOn.load(std::memory_order_relaxed);
    bool freezeHeld = swFreezeHeld.load(std::memory_order_relaxed);

    if (vibratoMode != lastVibratoMode || audioRateMode != lastAudioRateMode) {
        lfoPhase = 0.0f;
        lastVibratoMode = vibratoMode;
        lastAudioRateMode = audioRateMode;
    }

    float gainNorm = quantize16(sGain);
    float preGainTarget  = lerpf(Cfg::PRE_GAIN_MIN, Cfg::PRE_GAIN_MAX, gainNorm);
    float postGainTarget = lerpf(Cfg::POST_GAIN_MIN, Cfg::POST_GAIN_MAX, gainNorm);

    float feedback = Cfg::FEEDBACK_FIXED * Cfg::FEEDBACK_MAX;

    static float lastSwellKnob = -1.0f;
    if (fabsf(sSwell - lastSwellKnob) > 0.001f) {
        swell.setMacro(sSwell);
        lastSwellKnob = sSwell;
    }

    float lfoPhaseInc = 0.0f;
    {
        float norm = clampf(sLFORate, 0.0f, 1.0f);
        float lfoRate;
        if (audioRateMode) {
            // Audio rate: 15-2000Hz (full knob range)
            lfoRate = Cfg::LFO_FAST_MIN * powf(Cfg::LFO_FAST_MAX / Cfg::LFO_FAST_MIN, norm);
        } else {
            // LFO rate: 0.1-15Hz (full knob range)
            lfoRate = Cfg::LFO_SLOW_MIN * powf(Cfg::LFO_SLOW_MAX / Cfg::LFO_SLOW_MIN, norm);
        }
        lfoPhaseInc = clampf(lfoRate / sr, 0.0f, 0.5f);
    }

    float mainFc = 200.0f + smoothTilt * 4000.0f;
    filter.set(mainFc, sr);
    float pivotFc = 250.0f + sTilt * 2500.0f;
    tiltMorph.setPivot(pivotFc, sr);

    float parTarget = clampf(sParMix, 0.0f, 1.0f);

    const float kSmooth = 0.002f;

    for (size_t n = 0; n < size; n++) {
        float xIn = in[0][n];  // Terrarium is mono: only in[0] is wired
        float detect = xIn;
        // Glide the gain steps and mix knobs so they don't zipper
        preGain   += kSmooth * (preGainTarget - preGain);
        postGain  += kSmooth * (postGainTarget - postGain);
        smoothMix += kSmooth * (sMix - smoothMix);
        smoothPar += kSmooth * (parTarget - smoothPar);
        float mix = smoothMix;
        float subMixAmt = smoothPar * Cfg::SUB_MAX_LEVEL;
        float upMixAmt = smoothPar * Cfg::UP_MAX_LEVEL;

        float x = asymSat(xIn * preGain);
        float dry = x;

        // LFO always runs
        lfoPhase += lfoPhaseInc;
        while (lfoPhase >= 1.0f) lfoPhase -= 1.0f;
        lfoValue = nesTriangleLerp(lfoPhase) * 2.0f - 1.0f;

        float tiltTarget = vibratoMode ? sTilt : clampf(sTilt + lfoValue * 0.4f, 0.0f, 1.0f);
        float pitchModTarget = vibratoMode ? lfoValue : 0.0f;

        smoothTilt += kSmooth * (tiltTarget - smoothTilt);
        smoothPitchMod += kSmooth * (pitchModTarget - smoothPitchMod);

        float lvlOctDown = 1.0f - smoothTilt * 0.7f;
        float lvlFifth = 0.7f;
        float lvlOctUp = smoothTilt * 0.8f;

        float gOctDown = vOctDown.process(grainBuf, writeIdx, smoothPitchMod);
        float gOctUp = vOctUp.process(grainBuf, writeIdx, smoothPitchMod);
        float gFifth = vFifth.process(grainBuf, writeIdx, freezeHeld, smoothPitchMod);

        float wet = gOctDown * lvlOctDown + gFifth * lvlFifth + gOctUp * lvlOctUp;
        
        wet = filter.process(wet);

        float morph01 = vibratoMode ? smoothTilt : nesTriangleLerp(lfoPhase);
        wet = tiltMorph.process(wet, morph01);

        float fb = triSat(fbFilter.process(wet) * feedback);
        grainBuf[writeIdx & GRAIN_BUF_MASK] = softClip(x + fb);
        writeIdx++;

        float yMain = dry * (1.0f - mix) + wet * mix;
        
        vFifth.feedPostMix(yMain);
        
        // A sounding freeze loop holds the swell gate open, so the loop doesn't die when you stop playing
        float swellDetect = (vFifth.env > 0.5f) ? 1.0f : detect;
        yMain = swell.process(yMain, swellDetect, !swellOn);

        // Sub octave (flip-flop with leaky integrator → triangle-ish)
        float sub = subFF.process(xIn);
        sub = subHP.process(sub);
        sub = subLP.process(sub);
        sub = snesSat(sub * 1.1f) * 0.85f;
        sub = subDelay.process(sub);

        // Octave up (Green Ringer with NES triangle waveshaper)
        float up = greenRinger.process(xIn);
        up = upHP.process(up);
        up = upLP.process(up);
        up = softClip(up * 0.9f);
        up = upDelay.process(up);

        float upOut = octUpOn ? up : 0.0f;

        float y = yMain + sub * subMixAmt + upOut * upMixAmt;
        y = dcBlock.process(y);
        y = outLim.process(y * postGain);

        if (bypassMix < bypassTarget) bypassMix = fminf(bypassMix + bypassStep, bypassTarget);
        else if (bypassMix > bypassTarget) bypassMix = fmaxf(bypassMix - bypassStep, bypassTarget);
        y = y + (xIn - y) * bypassMix;

        out[0][n] = y;
        out[1][n] = y;
    }
}

// =============================================================================
// SECTION 11: CONTROLS
// =============================================================================
void UpdateControls() {
    sGain    = analogRead(Cfg::KNOB_GAIN) / 1023.0f;
    sTilt    = analogRead(Cfg::KNOB_TILT) / 1023.0f;
    sParMix  = analogRead(Cfg::KNOB_PARMIX) / 1023.0f;
    sLFORate = analogRead(Cfg::KNOB_LFO_RATE) / 1023.0f;
    sSwell   = analogRead(Cfg::KNOB_SWELL) / 1023.0f;
    sMix     = analogRead(Cfg::KNOB_MIX) / 1023.0f;

    swVibrato.store(digitalRead(Cfg::SW_VIBRATO) == HIGH, std::memory_order_relaxed);
    swAudioRate.store(digitalRead(Cfg::SW_LFO_ON) == LOW, std::memory_order_relaxed);  // LOW = audio rate
    swSwellOn.store(digitalRead(Cfg::SW_SWELL_ON) == LOW, std::memory_order_relaxed);
    swOctUpOn.store(digitalRead(Cfg::SW_OCTUP_ON) == LOW, std::memory_order_relaxed);

    bool bypassReading = bypassDb.update(digitalRead(Cfg::SW_BYPASS));
    if (lastBypassReading == HIGH && bypassReading == LOW) {
        bypassLatch = !bypassLatch;
    }
    lastBypassReading = bypassReading;
    swBypass.store(bypassLatch, std::memory_order_relaxed);

    swFreezeHeld.store(freezeDb.update(digitalRead(Cfg::SW_FREEZE)) == LOW, std::memory_order_relaxed);
}

// =============================================================================
// SECTION 12: SETUP + LOOP
// =============================================================================
void setup() {
    hw = DAISY.init(DAISY_SEED, AUDIO_SR_48K);
    sr = DAISY.AudioSampleRate();

    pinMode(Cfg::SW_VIBRATO, INPUT_PULLUP);
    pinMode(Cfg::SW_LFO_ON, INPUT_PULLUP);
    pinMode(Cfg::SW_SWELL_ON, INPUT_PULLUP);
    pinMode(Cfg::SW_OCTUP_ON, INPUT_PULLUP);
    pinMode(Cfg::SW_BYPASS, INPUT_PULLUP);
    pinMode(Cfg::SW_FREEZE, INPUT_PULLUP);

    memset(grainBuf, 0, sizeof(grainBuf));

    // Initialize mode tracking to match actual switch states
    lastVibratoMode = digitalRead(Cfg::SW_VIBRATO) == HIGH;
    lastAudioRateMode = digitalRead(Cfg::SW_LFO_ON) == LOW;

    vOctDown.init(sr, Cfg::RATIO_OCTAVE_DOWN);
    vFifth.init(sr);
    vOctUp.init(sr, Cfg::RATIO_2OCT_UP);

    filter.set(1200.0f, sr);
    fbFilter.set(2500.0f, sr);
    tiltMorph.setPivot(800.0f, sr);

    swell.init(sr);

    subFF.init(sr);
    subHP.set(35.0f, sr);
    subLP.set(180.0f, sr);
    subDelay.init(Cfg::SUB_DELAY_MS, sr);

    greenRinger.init(sr);
    upHP.set(250.0f, sr);
    upLP.set(5000.0f, sr);
    upDelay.init(Cfg::UP_DELAY_MS, sr);

    outLim.init(sr, Cfg::LIM_THRESHOLD, Cfg::LIM_RELEASE_MS);
    dcBlock.set(Cfg::DC_BLOCK_HZ, sr);

    DAISY.begin(AudioCallback);
}

void loop() {
    UpdateControls();
    delay(4);
}
