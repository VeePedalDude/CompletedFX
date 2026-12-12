// -----------------------------------------------------------------------------
// Created by VeePedalDude - veepedaldude@gmail.com
// Free and open source, shared with the DIY pedal community for the love of the
// craft. I make nothing from it. Questions, ideas, or just want to connect?
// Email me anytime.
// -----------------------------------------------------------------------------
// =============================================================================
// NEURON FUZZ - extreme asymmetric fuzz + wavefolders run by a small neuron cluster
// PedalPCB Terrarium (Daisy Seed), Arduino IDE + DaisyDuino. 48 kHz, mono
// (out[0] mirrored to out[1]). Single file: the Terrarium hardware support is
// pasted in below, no extra headers to keep next to it. No DaisySP types.
//
// CONTROLS - every knob means one thing in every switch position
//   A1 KNOB_1  DRIVE       input into the network. Nothing else.
//   A2 KNOB_2  LOW         low path gain; also sets sub amount when SUB is on
//   A3 KNOB_3  HIGH        high path gain; also sets octave amount when OCTAVE is on
//   A4 KNOB_4  TONE        ladder cutoff - the floor the neurons sweep up from
//   A5 KNOB_5  RESONANCE   resonance. Nothing else. (SW3's voice rides it.)
//   A6 KNOB_6  LEVEL       output, -36..+6 dB
//   SW1 D7  (SWITCH_4)  OCTAVE  grain octave up, amount follows A3
//   SW2 D8  (SWITCH_3)  SUB     grain octave down, amount follows A2
//   SW3 D9  (SWITCH_2)  feedback voice: audio-rate neuron in the ladder's feedback path
//                       (speaks while you play; above ~85% of A5 it keeps buzzing on its own)
//   SW4 D10 (SWITCH_1)  corpus callosum: each hemisphere modulates the other
//   FS1 D25  tap = bypass on/off; hold = momentary change, restored on release
//   FS2 D26  hold = EEG ring modulation: electrodes read a small spiking population whose
//            firing rates follow the network; their pulse trains are the carrier
//   LED_1 D22 effect on        LED_2 D23 gate open (lit while held FS2 too)
//
// SIGNAL FLOW
//   in -> [0 DC block] -> [1 sensors (clean tap)] -> [1b tighten + sensory gain + asym clip]
//      -> [2 split @450 Hz] -> low hemisphere : (low + [5 grain octave down]) x A2 gain
//                                               -> 2x OS asym clip -> fold (+ low spikes) -> LP -> DC block
//                           (each band first through [2b two high-gain stages])
//                           -> high hemisphere: (high crossfaded toward [5 grain octave up]) x A3 gain
//                                               -> 2x OS asym clip -> fold -> fold (+ high spikes) -> HP -> DC block
//      -> [sum] -> [1c attack accent] -> [4 nonlinear 4-pole ladder (+SW3 neuron voice)]
//      -> [6 FS2 EEG ring mod: fuzz x spike-train readout] -> [8a gate keyed from the clean input]
//      -> [8 DC block, level, limiter] -> FS1 bypass -> out
//   Neuron cluster (3 kHz): sensory (hit, sustain), hemisphere motors (low, high),
//   filter (cut, res, drive, fbsat), harmonic (oct, sub, grain), fatigue. Destinations
//   glide at 48 kHz. Two integrate-and-fire spike neurons (one per hemisphere) turn
//   each band into a band-limited pulse train that roughens the folders; their firing
//   rate feeds the fatigue neuron, which backs off drive, folding, spikes and resonance
//   over a phrase and recovers when you rest. SW4 routes low activity -> high
//   fold/bias/drive and high attacks -> low drive (previous-tick values, so reciprocal
//   routes stay deterministic).
//   Stages 1b-2 run at 96 kHz (one shared 2x halfband oversampler); everything else at 48 kHz.
//   Full read/write map: see MOD MAP below and NeuronFuzz_MAP.txt.
//
// HOW TO TWEAK
//   Change values in the TWEAK ZONE only. Each one says its unit and a safe range.
//
// TEST (EARTHLING): ./daisyrig test effects/NeuronFuzz --board terrarium --hw
// =============================================================================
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
// Every number worth changing lives here, grouped by stage, with its unit and a
// safe range. Most of these are also live-writable through the MOD MAP below
// (they are the defaults that the map starts from).
// =============================================================================

// --- Knobs ---------------------------------------------------------------------
const float KNOB_FULL_SCALE   = 1.0f;    // knob reading that counts as "full". 1.0 = standard pots. Safe 0.6..1.0

// --- Rates -----------------------------------------------------------------------
const int   CTRL_TICK         = 16;      // samples per neuron update (16 = 3 kHz). Safe 8..48
const float DEST_GLIDE_MS     = 3.0f;    // ms. Audio-rate smoothing of every modulation destination. Safe 1..20

// --- 0 Input -----------------------------------------------------------------------
const float INPUT_DC_HZ       = 15.0f;   // Hz. Input DC block. Safe 5..30
const float TIGHT_HZ          = 70.0f;   // Hz. Low cut before the first clipper (keeps riffs defined). Safe 30..150

// --- 1 Sensory gain + first clipper ----------------------------------------------
const float ENV_REF           = 0.25f;   // input peak that counts as "full" activity (normal hard picking). Safe 0.05..0.6
const float ENV_FAST_ATK_MS   = 0.5f;    // ms. Fast envelope attack. Safe 0.1..5
const float ENV_FAST_REL_MS   = 25.0f;   // ms. Fast envelope release. Safe 5..100
const float ENV_SLOW_ATK_MS   = 20.0f;   // ms. Slow envelope attack. Safe 10..200
const float ENV_SLOW_REL_MS   = 350.0f;  // ms. Slow envelope release. Safe 100..2000
const float TAP_LOW_HZ        = 250.0f;  // Hz. Low-band sensor tap (lowpass). Safe 100..500
const float TAP_HIGH_HZ       = 1500.0f; // Hz. High-band sensor tap (highpass). Safe 800..4000
const float BAND_ATK_MS       = 2.0f;    // ms. Band envelope attack. Safe 0.5..10
const float BAND_REL_MS       = 80.0f;   // ms. Band envelope release. Safe 20..400
const float BAND_SLOW_MS      = 60.0f;   // ms. Slow high-band envelope (high attack = fast - slow). Safe 20..300
const float S1_GAIN_MIN_DB    = 4.0f;    // dB. First-stage gain at A1 = 0. Safe 0..20
const float S1_GAIN_MAX_DB    = 32.0f;   // dB. First-stage gain at A1 = max. Safe 20..44
const float S1_HIT_DB         = 6.0f;    // dB. Extra gain on a hard pick attack. Safe 0..12
const float S1_SETTLE_DB      = 0.0f;    // dB. Gain the first stage settles down by while a note sustains. Safe 0..9
const float HIT_ACCENT_DB     = 2.0f;    // dB. Level jump after the clippers on a hard attack (so picks register
                                         //     even when everything is saturated). Safe 0..8
const float S1_CLIP           = 0.8f;    // first clipper threshold (before asymmetry). Safe 0.3..1.2
const float S1_ASYM_BASE      = 0.2f;    // 0 = symmetric clip. Safe 0..0.8
const float S1_ASYM_SENSE     = 0.4f;    // extra asymmetry from sustained playing. Safe 0..0.8

// --- 2 Hemispheres ------------------------------------------------------------------
const float XOVER_HZ          = 450.0f;  // Hz. Low/high split. Safe 200..1200
const float LOW_SHELF_LEAK    = 0.3f;    // how much of the highs reach the low hemisphere (0 = none). Safe 0..1
const float HIGH_SHELF_LEAK   = 0.15f;   // how much of the lows reach the high hemisphere. Safe 0..1
const float PATH_GAIN_MIN_DB   = -6.0f;   // dB. A2 / A3 at 0 (drive into each hemisphere). Safe -12..6
const float PATH_GAIN_MAX_DB  = 12.0f;   // dB. A2 / A3 at max. Safe 6..24
const float PATH_RETURN_FLOOR = 0.3f;    // path level at A2 / A3 = 0 (1 = no level change). Safe 0..1
const float LOW_DRIVE_DB      = 4.0f;    // dB. Low hemisphere drive offset on top of A2. Safe -9..9
const float HIGH_DRIVE_DB     = 8.0f;    // dB. High hemisphere drive offset on top of A3. Safe -9..9
const float LOW_MOTOR_DRIVE_DB  = 4.0f;  // dB of drive the low motor neuron can add. Safe 0..9
const float HIGH_MOTOR_DRIVE_DB = 4.0f;  // dB of drive the high motor neuron can add. Safe 0..9
const float LOW_CLIP_POS      = 0.9f;    // low clipper, positive side. Safe 0.3..1.2
const float LOW_CLIP_NEG      = 0.6f;    // low clipper, negative side. Safe 0.3..1.2
const float HIGH_CLIP_POS     = 0.65f;   // high clipper, positive side. Safe 0.3..1.2
const float HIGH_CLIP_NEG     = 0.85f;   // high clipper, negative side. Safe 0.3..1.2
const float LOW_FOLD_MAX      = 2.5f;    // low fold depth at A2 = max (extra gain into the folder). Safe 0..3
const float HIGH_FOLD_MAX     = 3.0f;    // high fold depth at A3 = max. Safe 0..5
const float HIGH_FOLD2_RATIO  = 0.5f;    // second high fold stage depth, fraction of the first. Safe 0..1
const float LOW_MOTOR_FOLD    = 0.5f;    // how far the low motor neuron pushes low folding (x). Safe 0..1.5
const float HIGH_MOTOR_FOLD   = 0.8f;    // how far the high motor neuron pushes high folding (x). Safe 0..1.5
const float LOW_FOLD_BIAS     = 0.08f;   // fold symmetry offset, low. Safe -0.5..0.5
const float HIGH_FOLD_BIAS    = 0.18f;   // fold symmetry offset, high. Safe -0.5..0.5
const float LOW_POST_LP_HZ    = 2800.0f; // Hz. Low hemisphere output lowpass (thick). Safe 1000..6000
const float HIGH_POST_HP_HZ   = 220.0f;  // Hz. High hemisphere output highpass (keeps mud out). Safe 80..600
const float LOW_RETURN        = 0.9f;    // low hemisphere level into the sum. Safe 0..1.5
const float HIGH_RETURN       = 0.7f;    // high hemisphere level into the sum. Safe 0..1.5
const float HEMI_DC_HZ        = 8.0f;    // Hz. DC block after the asymmetric stages. Safe 3..20

// --- 3 Corpus callosum (SW4) ----------------------------------------------------------
const float CC_LH_DRIVE_DB    = 0.0f;    // dB. Low activity -> high drive. Safe -9..9
const float CC_LH_FOLD        = 0.6f;    // low activity -> high fold depth (x). Safe -1..1.5
const float CC_LH_BIAS        = 0.1f;    // low activity -> high fold bias. Safe -0.4..0.4
const float CC_HL_DRIVE_DB    = -4.0f;   // dB. High attacks -> low drive (negative = duck). Safe -9..9
const float CC_HL_FOLD        = 0.0f;    // high activity -> low fold depth (x). Safe -1..1.5
const float CC_HL_BIAS        = 0.0f;    // high activity -> low fold bias. Safe -0.4..0.4

// --- 4 Ladder filter ----------------------------------------------------------------------
const float CUTOFF_MIN_HZ     = 300.0f;  // Hz. A4 at 0. Safe 40..600
const float CUTOFF_MAX_HZ     = 6000.0f;// Hz. A4 at max. Safe 4000..14000
const float CUTOFF_FLOOR_HZ   = 40.0f;   // Hz. Hard floor after all modulation
const float CUTOFF_CEIL_HZ    = 14000.0f;// Hz. Hard ceiling after all modulation
const float FILT_SWEEP_OCT    = 1.0f;    // octaves the cutoff neuron sweeps UP from A4 when you dig in. Safe 0..5
const float RES_MAX           = 3.4f;    // ladder resonance at A5 = max (4 = self-oscillation edge). Safe 0..3.8
const float RES_CAP           = 3.9f;    // hard cap on resonance after modulation. Keep < 4
const float RES_NEURON        = 0.3f;    // how far the resonance neuron scales resonance (x). Safe 0..0.6
const float RES_COMP          = 0.4f;    // passband makeup per unit of resonance. Safe 0..0.6
const float LADDER_DRIVE_DB   = 0.0f;    // dB into the ladder's input saturator. Safe -6..12
const float LADDER_NEURON_DB  = 4.0f;    // dB the drive neuron can add. Safe 0..9
const float FBSAT_BASE        = 1.5f;    // feedback saturation hardness. Safe 0.5..4
const float FBSAT_NEURON      = 1.0f;    // extra hardness from the feedback neuron (x). Safe 0..2
const float FBV_GAIN_MAX      = 1.2f;    // SW3 voice: feedback injection at A5 = max. Capped. Safe 0..1.6
const float FBV_MEMBRANE_HZ   = 1800.0f; // Hz. Voice neuron membrane (leak) rate. Safe 300..6000
const float FBV_STEEP         = 6.0f;    // voice neuron firing steepness. Safe 2..12
const float FBV_HYST          = 0.8f;    // self-excitation (hysteresis). >1/STEEP = bistable. Safe 0..1.2
const float FBV_ADAPT_MS      = 4.0f;    // ms. Adaptation time (sets the voice's own buzz rate). Safe 1..30
const float FBV_ADAPT_AMT     = 1.2f;    // adaptation strength (relaxation). Safe 0..2
const float FBV_INPUT_GAIN    = 4.0f;    // ladder output into the voice neuron. Safe 1..10
const float FBV_GATE_SENS     = 3.0f;    // how quickly playing opens the voice (x fast envelope). Safe 1..10
const float FBV_FREE_RUN      = 0.85f;   // A5 above this lets the voice keep buzzing with no input. Safe 0.6..1

// --- 5 Grain octaves ------------------------------------------------------------------------
// Octave up (x2) and octave down (x0.5) are granular pitch shifters reading the clean input.
// Grains are sized in whole periods when the pitch tracker is confident (cleaner shifts),
// otherwise GRAIN_MS. The grain neuron shapes them: on attacks and heavy spiking it shortens
// the grains, squares off the windows (grit) and sprays the sizes; when tired the grains
// grow long and smooth.
const float GRAIN_MS          = 30.0f;   // ms. Grain length when the pitch isn't tracked. Safe 10..40
const float GRAIN_PERIODS     = 4.0f;    // grain length in whole periods when tracked (the octave-down
                                         // uses an even count so its grains line up). Safe 2..8
const float GRAIN_MIN_MS      = 4.0f;    // ms. Shortest grain. Safe 2..10
const float GRAIN_MAX_MS      = 80.0f;   // ms. Longest grain. Safe 20..100
const float GRAIN_TAPER_SMOOTH = 0.5f;   // window taper at rest (0.5 = Hann, smooth). Safe 0.2..0.5
const float GRAIN_TAPER_GRIT  = 0.03f;   // window taper at full grain-neuron drive (near square = grit). Safe 0.005..0.2
const float GRAIN_SHRINK      = 0.4f;    // grain length scale at full drive (shorter = buzzier). Safe 0.1..1
const float GRAIN_SPRAY       = 0.35f;   // random grain-length spread at full drive (fraction). Safe 0..0.8
const float GRAIN_SCATTER     = 0.8f;    // random grain phase (fraction of a period) at full drive. At rest the
                                         // grains land in phase (clean octave); scattered they grind. Safe 0..1
const float OCT_UP_LO_HZ      = 120.0f;  // Hz. Octave-up input band, highpass. Safe 60..400
const float OCT_UP_HI_HZ      = 2000.0f; // Hz. Octave-up input band, lowpass. Safe 800..5000
const float OCT_DOWN_HI_HZ    = 900.0f;  // Hz. Octave-down input lowpass. Safe 300..2000
const float SUB_TONE_HZ       = 600.0f;  // Hz. Octave-down output lowpass. Safe 200..1500
const float GR_DRIVE          = 1.0f;    // octave-up drive into its soft clip (x A1 drive). Safe 0.2..4
const float GR_RETURN         = 1.0f;   // how far the high hemisphere crossfades to the octave at A3 = max
                                         // (SW1 on; 1 = octave only). Safe 0..1
const float GR_LEVEL          = 1.5f;    // octave signal level into the high clipper. Safe 0.2..2
const float OCT_GATE_SENS     = 5.0f;    // how quickly playing opens the octave (x octave neuron). Safe 1..10
const float OCT_LIFT          = 1.0f;    // high hemisphere level lift as the octave engages (1 = up to x2). Safe 0..2
const float FF_DRIVE          = 1.0f;    // octave-down drive into its soft clip (x A1 drive). Safe 0.2..4
const float FF_RETURN         = 1.5f;    // sub level into the low clipper at A2 = max (SW2 on). Safe 0..2
// Pitch tracker (sizes the grains; its confidence also feeds the sub neuron)
const float FF_TAP_HZ         = 260.0f;  // Hz. Tracker tap lowpass (removes harmonics). Safe 120..500
const float FF_MIN_HZ         = 28.0f;   // Hz. Lowest pitch accepted (7-string low B = 31 Hz). Safe 20..60
const float FF_MAX_HZ         = 420.0f;  // Hz. Highest pitch accepted. Safe 200..800
const float FF_THR_FRAC       = 0.3f;    // hysteresis, fraction of the tap envelope. Safe 0.1..0.6
const float FF_THR_FLOOR      = 0.004f;  // hysteresis floor (blocks noise triggers). Safe 0.001..0.02
const float FF_THR_NEURON     = 0.15f;   // max relative change the cluster may make to the threshold. Safe 0..0.3
const float FF_PERIOD_TOL     = 0.15f;   // period may change this much between cycles and still count. Safe 0.05..0.3
const float FF_HOLDOFF        = 0.75f;   // ignore re-triggers sooner than this x the last period. Safe 0.5..0.9
const float FF_CONF_UP        = 0.25f;   // confidence gained per valid cycle. Safe 0.05..0.5
const float FF_CONF_DOWN      = 0.35f;   // confidence lost per invalid cycle. Safe 0.05..0.6
const float FF_CONF_MS        = 30.0f;   // ms. Confidence smoothing. Safe 5..100

// --- 6 EEG ring modulation (FS2) --------------------------------------------------------------
// A small population of integrate-and-fire neurons ("cortex") fires at rates set by the
// network: low motor, high motor, attacks, and the fuzz's own spike rate. Their pulse trains
// are read by two electrodes as a bipolar montage - each spike seen as the smooth postsynaptic
// potential it causes, the way a real EEG sees it - smoothed like a field potential and
// normalised. That readout is the carrier the fuzz is multiplied by.
const float EEG_REST_HZ       = 90.0f;   // Hz. Firing rate of neuron 0 with the network at rest. Safe 20..200
const float EEG_MAX_HZ        = 1400.0f; // Hz. Neuron 0 at full activity. Safe 300..2400
const float EEG_DETUNE        = 1.27f;   // each further neuron fires this much faster. Safe 1.0..2.0
const float EEG_REFRACT_MS    = 0.3f;    // ms. Dead time after each spike. Safe 0.1..2
const float EEG_PSP_FRAC      = 0.18f;   // postsynaptic potential width, as a fraction of each neuron's
                                         // firing period (wider = smoother, rounder carrier). Safe 0.05..0.5
const float EEG_SYNAPSE       = 0.15f;   // how hard the fuzz spike trains push the membranes
                                         // (higher = the EEG starts locking to the note). Safe 0..1
const float EEG_FATIGUE       = 0.4f;    // fraction of firing rate lost when fully fatigued. Safe 0..0.8
const float EEG_LOW_WEIGHT    = 1.0f;    // low electrode (neurons 0 and 2). Safe 0..2
const float EEG_HIGH_WEIGHT   = 1.0f;    // high electrode (neurons 1 and 3), subtracted. Safe 0..2
const float EEG_LP_HZ         = 1500.0f; // Hz. Field-potential smoothing (two poles). Safe 500..5000
const float EEG_HP_HZ         = 30.0f;   // Hz. Removes the readout's DC. Safe 10..120
const float EEG_AGC_MS        = 60.0f;   // ms. Level normaliser release. Safe 10..300
const float EEG_FLOOR         = 0.02f;   // normaliser floor. Safe 0.005..0.1
const float EEG_DRIVE         = 1.5f;    // soft-clip drive on the normalised carrier. Safe 0.5..4
const float EEG_WET           = 1.0f;    // ring mod depth with FS2 held (1 = no dry fuzz). Safe 0..1
const float EEG_MAKEUP        = 1.4f;    // level makeup for the ring-modded sound. Safe 0.5..3
const float EEG_FADE_MS       = 25.0f;   // ms. FS2 crossfade. Safe 5..100

// --- 2b High-gain stage (in front of the hemispheres) --------------------------------------------
// Each band gets two cascaded gain stages right after the split, the way a high-gain
// distortion pedal is built: an asymmetric first stage, coupling filters, then a harder
// second clipper. The hemisphere clippers and folders then get hit by that richer signal.
const float HG_GAIN1_DB       = 10.0f;   // dB. Stage 1 gain. Safe 0..30
const float HG_ASYM           = 0.25f;   // stage 1 asymmetry (0 = symmetric). Safe 0..0.6
const float HG_COUPLE_HZ      = 120.0f;  // Hz. High band interstage coupling highpass. Safe 30..400
const float HG_LOW_COUPLE_HZ  = 25.0f;   // Hz. Low band interstage coupling (keeps the sub). Safe 15..100
const float HG_SMOOTH_HZ      = 6500.0f; // Hz. Interstage lowpass (tames fizz between the stages). Safe 2000..12000
const float HG_GAIN2_DB       = 8.0f;    // dB. Stage 2 gain. Safe 0..24
const float HG_LOW_DB         = -6.0f;   // dB. Low band gain relative to the high band (less = tighter lows). Safe -18..6
const float FATIGUE_HG_DB     = -4.0f;   // dB off both stages when fully fatigued (it sags). Safe -12..0

// --- 7 Spike layer + fatigue -------------------------------------------------------------------------
const float SPIKE_GAIN        = 8.0f;    // band signal into each spike neuron's membrane (x path gain). Safe 1..12
const float SPIKE_LEAK_MS     = 0.5f;    // ms. Membrane leak. Safe 0.1..3
const float SPIKE_THRESH      = 0.6f;    // firing threshold. Safe 0.2..1.5
const float SPIKE_REFRACT_MS  = 0.35f;   // ms. Dead time after a spike (caps the rate near 2.9 kHz). Safe 0.1..2
const float SPIKE_DECAY_MS    = 0.25f;   // ms. Spike pulse decay. Safe 0.05..2
const float SPIKE_LP_HZ       = 3500.0f; // Hz. Two-pole band limit on the pulse train. Safe 1000..8000
const float SPIKE_MIX_LOW     = 0.9f;   // spike depth into the low folder. Safe 0..1
const float SPIKE_FADE_HI_DB  = -30.0f;  // dBFS input. Spikes fully active above this. Safe -45..-10
const float SPIKE_FADE_LO_DB  = -48.0f;  // dBFS input. Spikes silent below this, so a dying note doesn't
                                         // leave them firing sparsely (audible flutter). Safe -70..-30
const float SPIKE_MIX_HIGH    = 0.9f;   // spike depth into the high folders. Safe 0..1
const float FATIGUE_DEPTH     = 1.0f;    // 0 = fatigue off. Safe 0..1.5
const float FATIGUE_GAIN_DB   = -5.0f;   // dB off the drive when fully fatigued. Safe -12..0
const float FATIGUE_FOLD      = 0.35f;   // fraction of fold depth lost when fully fatigued. Safe 0..1
const float FATIGUE_SPIKE     = 0.5f;    // fraction of spike depth lost when fully fatigued. Safe 0..1
const float FATIGUE_RES       = 0.6f;    // fraction of resonance lost when fully fatigued. Safe 0..1

// --- 8 Output -------------------------------------------------------------------------------------------
const float LEVEL_MIN_DB      = -36.0f;  // dB at A6 = 0
const float LEVEL_MAX_DB      = 6.0f;    // dB at A6 = max
const float OUT_DC_HZ         = 10.0f;   // Hz. Final DC block
const float LIM_THRESH        = 0.89f;   // limiter threshold (-1 dBFS). Safe 0.5..0.95
const float LIM_REL_MS        = 120.0f;  // ms. Limiter release. Safe 20..500
const float LIM_CEIL          = 0.98f;   // absolute output ceiling
// Output gate, keyed from the CLEAN input (before any distortion), so nothing the fuzz does
// itself - ringing, neuron modulation, noise lifted by the gain - can hold it open.
const float GATE_OPEN_DB      = -60.0f;  // dBFS. Lowest opening threshold (quiet rigs). Safe -80..-40
const float GATE_CLOSE_DB     = -66.0f;  // dBFS. Closing threshold at that setting (hysteresis). Safe -86..-46
const float GATE_MARGIN_DB    = 6.0f;    // dB. The gate learns your rig's noise floor (hum, hiss) while you
                                         // are not playing and opens this far above it. Safe 4..20
const float GATE_LEARN_S      = 4.0f;    // s. How slowly the learned floor may rise. Safe 1..20
const float GATE_HOLD_MS      = 60.0f;   // ms. Stays open this long after the input drops. Safe 0..300
const float GATE_ATTACK_MS    = 1.0f;    // ms. Opening speed. Safe 0.1..10
const float GATE_RELEASE_MS   = 120.0f;  // ms. Closing fade. Safe 20..1000
const float GATE_FLOOR_DB     = -120.0f; // dB. How far it closes (-120 = mute). Safe -120..-20

// --- Footswitches / map ---------------------------------------------------------------------------------
const float FS1_HOLD_MS       = 400.0f;  // ms. Hold FS1 longer than this = momentary (restores on release)
const bool  ENABLE_SERIAL_MAP = false;   // true = read/write the MOD MAP over USB serial (115200)

// =============================================================================
// PINS (PedalPCB Terrarium; TerrariumDuino names)
// =============================================================================
// The toggles are numbered by pin: SW1 = D7 ... SW4 = D10.
// TerrariumDuino numbers them the other way (SWITCH_1 = D10), so:
const int SW_OCTAVE   = SWITCH_4;   // SW1 / D7   grain octave up
const int SW_SUB      = SWITCH_3;   // SW2 / D8   grain octave down
const int SW_FB_VOICE = SWITCH_2;   // SW3 / D9   nonlinear filter feedback voice
const int SW_CALLOSUM = SWITCH_1;   // SW4 / D10  corpus callosum modulation
// Knobs: A1 KNOB_1 drive, A2 KNOB_2 low, A3 KNOB_3 high, A4 KNOB_4 tone,
//        A5 KNOB_5 resonance, A6 KNOB_6 level.
// FS1 D25 bypass (tap / hold), FS2 D26 EEG ring mod (hold). LED_1 effect on, LED_2 ring mod.

// =============================================================================
// MOD MAP: readable signals, writable parameters
// =============================================================================
// READABLE (ReadSignal / serial "get"):
//   Signals (updated every CTRL_TICK = 3 kHz from audio-rate sensors):
//     env_raw   0..~4   fast input envelope, linear peak
//     env_fast  0..4    fast envelope / ENV_REF        env_slow  slow envelope / ENV_REF
//     attack    0..4    max(0, env_fast - env_slow)    env_low / env_high  band envelopes / ENV_REF
//     atk_high  0..4    high-band attack               hemi_low / hemi_high  hemisphere output envelopes
//     fb_level  0..1    ladder feedback envelope        ff_conf  0..1 pitch tracking confidence
//     fire_rate 0..1    spike firing rate (fraction of the refractory ceiling)
//     eeg       0..1    EEG readout level (before normalising)
//     eeg_hz    Hz      firing rate of EEG neuron 0 (the population moves together)
//     lim_gr    dB limiter gain reduction (<= 0)
//   Neurons ("<name>.out" -1..1, "<name>.sum" input sum incl. bias), 3 kHz:
//     hit sustain low_motor high_motor cut res drive fbsat oct sub grain fatigue
//   Destinations ("<dest>" effective value after modulation, smoothed at 48 kHz):
//     s1_gain_db s1_clip_pos s1_clip_neg low_drive_db low_fold low_bias high_drive_db
//     high_fold high_bias oct_return sub_return sub_drive ff_thr cutoff_hz res ladder_drive_db
//     fb_sat fb_voice level_db accent
// WRITABLE (WriteParam / serial "set"; clamped to range, applied at the next tick,
// then smoothed at audio rate through the destinations):
//   Every PARAMS[] entry below (name, default = TWEAK ZONE value, min, max).
//   "w.<n>"            connection n weight (sign = polarity), -4..4, 3 kHz
//   "<neuron>.bias"    -2..2         "<neuron>.atk" / ".rel"   ms 0.1..5000, 3 kHz
// =============================================================================

enum SignalId {
  S_ENV_RAW, S_ENV_FAST, S_ENV_SLOW, S_ATTACK, S_ENV_LOW, S_ENV_HIGH, S_ATK_HIGH,
  S_HEMI_LOW, S_HEMI_HIGH, S_FB_LEVEL, S_FF_CONF, S_FIRE_RATE, S_EEG, S_EEG_HZ, S_LIM_GR,
  S_COUNT
};
const char* const SIGNAL_NAMES[S_COUNT] = {
  "env_raw", "env_fast", "env_slow", "attack", "env_low", "env_high", "atk_high",
  "hemi_low", "hemi_high", "fb_level", "ff_conf", "fire_rate", "eeg", "eeg_hz", "lim_gr"
};

enum NeuronId {
  N_HIT, N_SUSTAIN, N_LOW, N_HIGH, N_CUT, N_RES, N_DRIVE, N_FBSAT, N_OCT, N_SUB, N_GRAIN, N_FATIGUE,
  N_COUNT
};
enum Activation { ACT_RELU, ACT_TANH };   // RELU = 0..1 (rest at 0), TANH = -1..1

// source index for a connection: a signal, or a neuron's previous-tick output
#define SRC_N(n) (S_COUNT + (n))

// Writable parameters. Default = TWEAK ZONE value.
enum ParamId {
  P_S1_GAIN_MIN_DB, P_S1_GAIN_MAX_DB, P_S1_HIT_DB, P_S1_SETTLE_DB, P_S1_CLIP, P_S1_ASYM_BASE, P_S1_ASYM_SENSE,
  P_LOW_SHELF_LEAK, P_HIGH_SHELF_LEAK, P_LOW_DRIVE_DB, P_HIGH_DRIVE_DB,
  P_LOW_CLIP_POS, P_LOW_CLIP_NEG, P_HIGH_CLIP_POS, P_HIGH_CLIP_NEG,
  P_LOW_FOLD_MAX, P_HIGH_FOLD_MAX, P_LOW_FOLD_BIAS, P_HIGH_FOLD_BIAS, P_LOW_RETURN, P_HIGH_RETURN,
  P_CC_LH_DRIVE_DB, P_CC_LH_FOLD, P_CC_LH_BIAS, P_CC_HL_DRIVE_DB, P_CC_HL_FOLD, P_CC_HL_BIAS,
  P_GR_RETURN, P_GR_DRIVE, P_FF_RETURN, P_FF_DRIVE,
  P_CUTOFF_OFFSET_OCT, P_RES_MAX, P_LADDER_DRIVE_DB, P_FBSAT_BASE, P_FBV_GAIN_MAX,
  P_HG_GAIN1_DB, P_HG_GAIN2_DB, P_EEG_REST_HZ, P_EEG_MAX_HZ, P_EEG_SYNAPSE,
  P_EEG_LOW_W, P_EEG_HIGH_W, P_EEG_WET, P_SPIKE_MIX_LOW, P_SPIKE_MIX_HIGH, P_SPIKE_GAIN, P_FATIGUE_DEPTH, P_GATE_OPEN_DB,
  P_COUNT
};
struct ParamDef { const char* name; float def, lo, hi; };
const ParamDef PARAMS[P_COUNT] = {
  {"s1_gain_min_db", S1_GAIN_MIN_DB, 0.0f, 20.0f},  {"s1_gain_max_db", S1_GAIN_MAX_DB, 20.0f, 44.0f},
  {"s1_hit_db", S1_HIT_DB, 0.0f, 12.0f},            {"s1_settle_db", S1_SETTLE_DB, 0.0f, 9.0f},
  {"s1_clip", S1_CLIP, 0.3f, 1.2f},                 {"s1_asym_base", S1_ASYM_BASE, 0.0f, 0.8f},
  {"s1_asym_sense", S1_ASYM_SENSE, 0.0f, 0.8f},
  {"low_shelf_leak", LOW_SHELF_LEAK, 0.0f, 1.0f},   {"high_shelf_leak", HIGH_SHELF_LEAK, 0.0f, 1.0f},
  {"low_drive_db", LOW_DRIVE_DB, -9.0f, 9.0f},      {"high_drive_db", HIGH_DRIVE_DB, -9.0f, 9.0f},
  {"low_clip_pos", LOW_CLIP_POS, 0.3f, 1.2f},       {"low_clip_neg", LOW_CLIP_NEG, 0.3f, 1.2f},
  {"high_clip_pos", HIGH_CLIP_POS, 0.3f, 1.2f},     {"high_clip_neg", HIGH_CLIP_NEG, 0.3f, 1.2f},
  {"low_fold_max", LOW_FOLD_MAX, 0.0f, 3.0f},       {"high_fold_max", HIGH_FOLD_MAX, 0.0f, 5.0f},
  {"low_fold_bias", LOW_FOLD_BIAS, -0.5f, 0.5f},    {"high_fold_bias", HIGH_FOLD_BIAS, -0.5f, 0.5f},
  {"low_return", LOW_RETURN, 0.0f, 1.5f},           {"high_return", HIGH_RETURN, 0.0f, 1.5f},
  {"cc_lh_drive_db", CC_LH_DRIVE_DB, -9.0f, 9.0f},  {"cc_lh_fold", CC_LH_FOLD, -1.0f, 1.5f},
  {"cc_lh_bias", CC_LH_BIAS, -0.4f, 0.4f},          {"cc_hl_drive_db", CC_HL_DRIVE_DB, -9.0f, 9.0f},
  {"cc_hl_fold", CC_HL_FOLD, -1.0f, 1.5f},          {"cc_hl_bias", CC_HL_BIAS, -0.4f, 0.4f},
  {"oct_return", GR_RETURN, 0.0f, 1.0f},            {"oct_drive", GR_DRIVE, 0.5f, 6.0f},
  {"sub_return", FF_RETURN, 0.0f, 2.0f},            {"sub_drive", FF_DRIVE, 0.5f, 4.0f},
  {"cutoff_offset_oct", 0.0f, -3.0f, 3.0f},         {"res_max", RES_MAX, 0.0f, 3.8f},
  {"ladder_drive_db", LADDER_DRIVE_DB, -6.0f, 12.0f}, {"fbsat_base", FBSAT_BASE, 0.5f, 4.0f},
  {"fb_voice_max", FBV_GAIN_MAX, 0.0f, 1.6f},
  {"hg_gain1_db", HG_GAIN1_DB, 0.0f, 30.0f},        {"hg_gain2_db", HG_GAIN2_DB, 0.0f, 24.0f},
  {"eeg_rest_hz", EEG_REST_HZ, 20.0f, 200.0f},      {"eeg_max_hz", EEG_MAX_HZ, 300.0f, 2400.0f},
  {"eeg_synapse", EEG_SYNAPSE, 0.0f, 1.0f},         {"eeg_low_w", EEG_LOW_WEIGHT, 0.0f, 2.0f},
  {"eeg_high_w", EEG_HIGH_WEIGHT, 0.0f, 2.0f},      {"eeg_wet", EEG_WET, 0.0f, 1.0f},
  {"spike_mix_low", SPIKE_MIX_LOW, 0.0f, 1.0f},     {"spike_mix_high", SPIKE_MIX_HIGH, 0.0f, 1.0f},
  {"spike_gain", SPIKE_GAIN, 1.0f, 12.0f},          {"fatigue_depth", FATIGUE_DEPTH, 0.0f, 1.5f},
  {"gate_open_db", GATE_OPEN_DB, -90.0f, -30.0f},
};
volatile float param[P_COUNT];

void WriteParam(int id, float v) {
  if (id < 0 || id >= P_COUNT) return;
  param[id] = fminf(PARAMS[id].hi, fmaxf(PARAMS[id].lo, v));
}

// =============================================================================
// MODULES (signal-flow order)
// =============================================================================
float sample_rate = 48000.0f;
float tick_rate = 3000.0f;

// time in ms -> one-pole coefficient at a given update rate
float CoefFromMs(float ms, float rate) { return 1.0f - expf(-1.0f / (fmaxf(ms, 0.01f) * 0.001f * rate)); }
float CoefFromHz(float hz, float rate) { return 1.0f - expf(-TWOPI_F * hz / rate); }
float DbToGain(float db) { return powf(10.0f, db * 0.05f); }
float Clampf(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }
float Lerp(float a, float b, float t) { return a + (b - a) * t; }

// rational tanh: exact at 0, reaches 1 at |x| = 3, cheap and smooth
inline float FastTanh(float x) {
  if (x > 3.0f) return 1.0f;
  if (x < -3.0f) return -1.0f;
  const float x2 = x * x;
  return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}
// sin(2 pi p) for any p (parabolic approximation, ~0.1% error)
inline float FastSin2Pi(float p) {
  p -= floorf(p);
  const float t = p - 0.5f;                       // sin(2 pi p) = -sin(2 pi t)
  float y = 8.0f * t * (1.0f - 2.0f * fabsf(t));
  y = 0.225f * (y * fabsf(y) - y) + y;
  return -y;
}
// sine wavefolder: identity-like inside +-1, folds back beyond it
inline float SineFold(float u) { return FastSin2Pi(u * 0.25f); }
// asymmetric soft clip: different thresholds for each polarity
inline float AsymClip(float x, float tp, float tn, float itp, float itn) {
  return x >= 0.0f ? tp * FastTanh(x * itp) : tn * FastTanh(x * itn);
}

struct PoleFilter {                       // lowpass; HP = x - lowpass
  float z = 0.0f, a = 0.1f;
  void SetHz(float hz) { a = CoefFromHz(hz, sample_rate); }
  float Lp(float x) { z += a * (x - z); return z; }
  float Hp(float x) { return x - Lp(x); }
};

struct StateVarLp {                           // TPT state-variable lowpass (complementary split)
  float ic1 = 0.0f, ic2 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
  void Set(float hz, float q, float rate) {
    const float g = tanf(PI_F * hz / rate), k = 1.0f / q;
    a1 = 1.0f / (1.0f + g * (g + k)); a2 = g * a1; a3 = g * a2;
  }
  float Lp(float x) {
    const float v3 = x - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
    ic1 = 2.0f * v1 - ic1; ic2 = 2.0f * v2 - ic2;
    return v2;
  }
};

struct EnvFollower {                   // peak envelope, separate attack/release
  float env = 0.0f, atk = 0.1f, rel = 0.001f;
  void Init(float atk_ms, float rel_ms) { atk = CoefFromMs(atk_ms, sample_rate); rel = CoefFromMs(rel_ms, sample_rate); }
  float Process(float x) { const float a = fabsf(x); env += (a > env ? atk : rel) * (a - env); return env; }
};

struct Glide {                        // audio-rate glide toward a tick-rate target
  float v = 0.0f, t = 0.0f;
  void Reset(float x) { v = t = x; }
  inline float Step(float c) { v += c * (t - v); return v; }
};

// ---- Neuron: weighted inputs, bias, threshold, curve, attack/release, bounded ----
struct Neuron {
  const char* name;
  float bias, thr, gain;
  uint8_t act;
  float atk_ms, rel_ms;
  float sum, out, ca, cr;
  void SetTimes(float mult) { ca = CoefFromMs(atk_ms * mult, tick_rate); cr = CoefFromMs(rel_ms * mult, tick_rate); }
  void Update(float input_sum) {
    sum = bias + input_sum;
    const float x = gain * (sum - thr);
    const float a = (act == ACT_TANH) ? FastTanh(x) : (x > 0.0f ? FastTanh(x) : 0.0f);
    out += (fabsf(a) > fabsf(out) ? ca : cr) * (a - out);
    out = Clampf(out, -1.0f, 1.0f);
  }
};
//                      name        bias   thr   gain  curve     atk ms  rel ms
Neuron neuron[N_COUNT] = {
  {"hit",        0.0f,  0.05f, 1.5f, ACT_RELU,   0.3f,   60.0f, 0, 0, 0, 0},  // sensory: pick attack
  {"sustain",    0.0f,  0.10f, 1.0f, ACT_RELU,  30.0f,  400.0f, 0, 0, 0, 0},  // sensory: held notes
  {"low_motor",  0.0f,  0.05f, 1.2f, ACT_RELU,   5.0f,  150.0f, 0, 0, 0, 0},  // low hemisphere
  {"high_motor", 0.0f,  0.05f, 1.2f, ACT_RELU,   1.0f,   40.0f, 0, 0, 0, 0},  // high hemisphere
  {"cut",        0.0f,  0.05f, 1.0f, ACT_RELU,   3.0f,  120.0f, 0, 0, 0, 0},  // filter: sweep up from A4
  {"res",        0.2f,  0.00f, 1.0f, ACT_TANH,  10.0f,  200.0f, 0, 0, 0, 0},  // filter: resonance
  {"drive",      0.0f,  0.05f, 1.0f, ACT_RELU,   2.0f,   80.0f, 0, 0, 0, 0},  // filter: input drive
  {"fbsat",      0.0f,  0.02f, 1.5f, ACT_RELU,   5.0f,  100.0f, 0, 0, 0, 0},  // filter: feedback saturation
  {"oct",        0.0f,  0.05f, 1.2f, ACT_RELU,   5.0f,  200.0f, 0, 0, 0, 0},  // harmonic: octave up
  {"sub",        0.0f,  0.10f, 1.5f, ACT_RELU,  20.0f,  250.0f, 0, 0, 0, 0},  // harmonic: sub
  {"grain",      0.0f,  0.10f, 1.2f, ACT_RELU,   2.0f,  150.0f, 0, 0, 0, 0},  // harmonic: grain grit / size
  {"fatigue",    0.0f,  0.15f, 1.5f, ACT_RELU,2500.0f, 3000.0f, 0, 0, 0, 0},  // slow: phrase-length tiredness
};

// ---- Connections (source -> neuron, weight; sign = polarity). Writable as w.<n> ----
struct Conn { uint8_t src, dst; float w; };
const int CONN_COUNT = 22;
Conn conn[CONN_COUNT] = {
  {S_ATTACK,         N_HIT,      2.0f},   // 0  pick attack -> hit
  {S_ENV_SLOW,       N_SUSTAIN,  1.2f},   // 1  slow envelope -> sustain
  {S_ENV_LOW,        N_LOW,      1.5f},   // 2  low band -> low motor
  {SRC_N(N_SUSTAIN), N_LOW,      0.5f},   // 3  sustain -> low motor
  {S_ENV_HIGH,       N_HIGH,     1.0f},   // 4  high band -> high motor
  {S_ATK_HIGH,       N_HIGH,     3.0f},   // 5  high attacks -> high motor
  {S_ENV_FAST,       N_CUT,      0.8f},   // 6  playing level -> cutoff
  {SRC_N(N_SUSTAIN), N_RES,      0.6f},   // 7  sustain -> resonance
  {SRC_N(N_HIT),     N_RES,     -0.8f},   // 8  attacks duck resonance
  {S_ENV_FAST,       N_DRIVE,    1.0f},   // 9  level -> ladder drive
  {S_FB_LEVEL,       N_FBSAT,    1.5f},   // 10 feedback level -> feedback saturation (closed loop)
  {S_ENV_HIGH,       N_OCT,      1.0f},   // 11 high band -> octave return
  {SRC_N(N_HIT),     N_OCT,      0.5f},   // 12 attacks -> octave return
  {S_FF_CONF,        N_SUB,      0.5f},   // 13 tracking confidence -> sub return
  {S_ENV_LOW,        N_SUB,      1.0f},   // 14 low band -> sub return
  {SRC_N(N_HIT),     N_CUT,      0.6f},   // 15 attacks open the filter
  {S_FIRE_RATE,      N_FATIGUE,  1.5f},   // 16 spike firing -> fatigue (counts events, like rev 8)
  {S_ENV_SLOW,       N_FATIGUE,  0.3f},   // 17 sustained playing -> fatigue
  {SRC_N(N_HIT),     N_GRAIN,    1.0f},   // 18 attacks -> short, gritty grains
  {S_FIRE_RATE,      N_GRAIN,    1.0f},   // 19 heavy spiking -> grittier grains
  {S_ATK_HIGH,       N_GRAIN,    0.5f},   // 20 high-band attacks -> grittier grains
  {SRC_N(N_FATIGUE), N_GRAIN,   -0.8f},   // 21 tired -> long, smooth grains
};
volatile bool neuron_times_dirty = true;
float sig[S_COUNT];

float SourceValue(int src, const float* prev_out) { return src < S_COUNT ? sig[src] : prev_out[src - S_COUNT]; }

// Destinations: effective values, set at tick rate, glided at audio rate
enum DestId {
  D_S1_GAIN, D_S1_TP, D_S1_TN, D_LOW_DRIVE, D_LOW_FOLD, D_LOW_BIAS, D_HIGH_DRIVE, D_HIGH_FOLD,
  D_HIGH_BIAS, D_OCT_RET, D_SUB_RET, D_SUB_DRIVE, D_FF_THR, D_LOW_W, D_HIGH_W, D_LADDER_G, D_RES,
  D_LADDER_DRIVE, D_FB_SAT, D_FB_VOICE, D_LEVEL, D_LEAK_L, D_LEAK_H, D_ACCENT,
  D_SPIKE_LOW, D_SPIKE_HIGH, D_SPIKE_GAIN_L, D_SPIKE_GAIN_H, D_HG_G1, D_HG_G2,
  D_COUNT
};
Glide dest[D_COUNT];
float dest_coef = 0.01f;
// readable "effective value" copies in friendly units (tick rate)
float eff_s1_gain_db, eff_low_drive_db, eff_high_drive_db, eff_cutoff_hz, eff_ladder_drive_db, eff_level_db;

// ---- 0 Input conditioning -----------------------------------------------------------
struct InputStage {
  PoleFilter dc;
  void Init() { dc.SetHz(INPUT_DC_HZ); }
  float Process(float x) { return dc.Hp(x); }
};

// ---- 1 Sensors: envelopes and band taps from the CLEAN input (before distortion) ----
struct Sensors {
  EnvFollower fast, slow, low, high, high_slow;
  PoleFilter tap_lp1, tap_lp2, tap_hp;
  float raw = 0.0f;
  void Init() {
    fast.Init(ENV_FAST_ATK_MS, ENV_FAST_REL_MS);
    slow.Init(ENV_SLOW_ATK_MS, ENV_SLOW_REL_MS);
    low.Init(BAND_ATK_MS, BAND_REL_MS);
    high.Init(BAND_ATK_MS, BAND_REL_MS);
    high_slow.Init(BAND_SLOW_MS, BAND_REL_MS);
    tap_lp1.SetHz(TAP_LOW_HZ); tap_lp2.SetHz(TAP_LOW_HZ); tap_hp.SetHz(TAP_HIGH_HZ);
  }
  void Process(float x) {
    raw = fast.Process(x);
    slow.Process(x);
    low.Process(tap_lp2.Lp(tap_lp1.Lp(x)));
    const float h = tap_hp.Hp(x);
    high.Process(h);
    high_slow.Process(h);
  }
  void Publish() {
    const float k = 1.0f / ENV_REF;
    sig[S_ENV_RAW] = raw;
    sig[S_ENV_FAST] = fminf(4.0f, fast.env * k);
    sig[S_ENV_SLOW] = fminf(4.0f, slow.env * k);
    sig[S_ATTACK] = fmaxf(0.0f, sig[S_ENV_FAST] - sig[S_ENV_SLOW]);
    sig[S_ENV_LOW] = fminf(4.0f, low.env * k);
    sig[S_ENV_HIGH] = fminf(4.0f, high.env * k * 2.0f);   // highs are quieter: x2
    sig[S_ATK_HIGH] = fminf(4.0f, fmaxf(0.0f, high.env - high_slow.env) * k * 2.0f);
  }
};

// ---- 1b-2 Nonlinear core, run at 2x (96 kHz) ----
//   1b first clipper -> 2 split -> low / high hemisphere shapers -> band voicing -> weighted sum
//   One upsampler and one downsampler serve both hemispheres (the sum is linear).
const int HB_TAPS = 24;          // nonzero side taps of a 47-tap halfband (Blackman window)
const int HB_CENTER = 11;        // input-rate delay of the centre tap
float hb_coef[HB_TAPS];          // 2 * h, symmetric; sums to 1

void InitHalfband() {
  const int K = 2 * HB_TAPS - 1;  // 47 taps, centre at 23
  float sum = 0.0f;
  for (int m = 0; m < HB_TAPS; m++) {
    const int j = 2 * m;          // even tap index = odd offset from the centre
    const float k = (float)(j - (K / 2));
    const float sinc = sinf(PI_F * k * 0.5f) / (PI_F * k);
    const float w = 0.42f - 0.5f * cosf(TWOPI_F * (float)j / (float)(K - 1))
                  + 0.08f * cosf(2.0f * TWOPI_F * (float)j / (float)(K - 1));
    hb_coef[m] = sinc * w;
    sum += hb_coef[m];
  }
  for (int m = 0; m < HB_TAPS; m++) hb_coef[m] /= sum;
}

struct Oversampler {
  static const int UP_LEN = 32, DN_LEN = 64;
  float up[2 * UP_LEN] = {0};  int up_pos = 0;
  float dn[2 * DN_LEN] = {0};  int dn_pos = 0;
  // one input sample -> two 96 kHz samples (time order: a, b)
  void Up(float x, float& a, float& b) {
    up_pos = (up_pos + 1) & (UP_LEN - 1);
    up[up_pos] = x; up[up_pos + UP_LEN] = x;
    const float* h = &up[up_pos + UP_LEN];     // h[-m] = x[n-m]
    float even = 0.0f;
    for (int m = 0; m < HB_TAPS; m++) even += hb_coef[m] * h[-m];
    a = even; b = h[-HB_CENTER];
  }
  // two 96 kHz samples -> one output sample
  float Down(float a, float b) {
    dn_pos = (dn_pos + 1) & (DN_LEN - 1); dn[dn_pos] = a; dn[dn_pos + DN_LEN] = a;
    dn_pos = (dn_pos + 1) & (DN_LEN - 1); dn[dn_pos] = b; dn[dn_pos + DN_LEN] = b;
    const float* d = &dn[dn_pos + DN_LEN];      // d[-j] = w[2n - j]
    float y = 0.0f;
    for (int m = 0; m < HB_TAPS; m++) y += hb_coef[m] * d[-2 * m];
    return 0.5f * (y + d[-(2 * HB_CENTER + 1)]);
  }
};

struct Hemisphere {              // asymmetric clip + sine fold(s) + band voicing, at 96 kHz
  int stages = 1;
  bool post_is_lp = true;
  float tp = 0.8f, tn = 0.8f, itp = 1.25f, itn = 1.25f, fold2_ratio = 0.0f;
  PoleFilter post, dc;
  EnvFollower activity;
  void Init(int fold_stages, bool lowpass_out, float post_hz, float os_rate) {
    stages = fold_stages; post_is_lp = lowpass_out; fold2_ratio = HIGH_FOLD2_RATIO;
    post.a = CoefFromHz(post_hz, os_rate); dc.a = CoefFromHz(HEMI_DC_HZ, os_rate);
    activity.Init(2.0f, 150.0f);
  }
  void SetClip(float pos, float neg) { tp = pos; tn = neg; itp = 1.0f / pos; itn = 1.0f / neg; }
  inline float Process(float x, float fold, float bias, float spike) {
    float y = AsymClip(x, tp, tn, itp, itn);
    y = SineFold(y * (1.0f + fold) + bias + spike);         // spikes roughen the fold
    if (stages > 1) y = SineFold(y * (1.0f + fold * fold2_ratio) + 0.5f * bias);
    y = post_is_lp ? post.Lp(y) : post.Hp(y);
    return dc.Hp(y);                                         // DC block after asymmetry
  }
};

// ---- 2b High-gain band: two cascaded gain stages with interstage coupling (runs at 96 kHz) ----
struct HighGainBand {
  PoleFilter couple, smooth;
  void Init(float couple_hz, float os_rate) {
    couple.a = CoefFromHz(couple_hz, os_rate);
    smooth.a = CoefFromHz(HG_SMOOTH_HZ, os_rate);
  }
  // second stage: cubic soft knee into a hard ceiling (diode-pair-like)
  static inline float Knee(float x) {
    if (x > 1.0f) return 1.0f;
    if (x < -1.0f) return -1.0f;
    return 1.5f * (x - x * x * x * (1.0f / 3.0f));
  }
  inline float Process(float x, float g1, float g2) {
    float y = FastTanh(g1 * x + HG_ASYM) - FastTanh(HG_ASYM);          // stage 1, asymmetric
    y = smooth.Lp(couple.Hp(y));                                       // interstage coupling
    return Knee(g2 * y * (2.0f / 3.0f));                               // stage 2
  }
};

struct NonlinearCore {
  PoleFilter tight;
  StateVarLp split;
  Oversampler os;
  Hemisphere low, high;
  HighGainBand hg_low, hg_high;
  float itp = 1.0f, itn = 1.0f, hg_low_scale = 0.5f;
  void Init() {
    const float os_rate = 2.0f * sample_rate;
    tight.SetHz(TIGHT_HZ);
    split.Set(XOVER_HZ, 0.7071f, os_rate);
    low.Init(1, true, LOW_POST_LP_HZ, os_rate);
    high.Init(2, false, HIGH_POST_HP_HZ, os_rate);
    hg_low.Init(HG_LOW_COUPLE_HZ, os_rate);
    hg_high.Init(HG_COUPLE_HZ, os_rate);
    hg_low_scale = powf(10.0f, HG_LOW_DB * 0.05f);
  }
  // one 96 kHz step: first clipper, split, both hemispheres, weighted sum
  float sp_lo = 0.0f, sp_hi = 0.0f;               // spike values for this 96 kHz step
  float sub = 0.0f, oct = 0.0f;                   // sub / octave for this 96 kHz step
  inline float Step(float x) {
    const Glide* d = dest;
    const float x1 = AsymClip(x, d[D_S1_TP].v, d[D_S1_TN].v, itp, itn);   // 1b
    const float lo0 = split.Lp(x1), hi0 = x1 - lo0;                                                     // 2
    const float lo = hg_low.Process(lo0, d[D_HG_G1].v * hg_low_scale, d[D_HG_G2].v);                    // 2b
    const float hi = hg_high.Process(hi0, d[D_HG_G1].v, d[D_HG_G2].v);
    // The sub joins the low hemisphere BEFORE its clipper, so it is driven and clipped with
    // the fuzz. The high hemisphere crossfades toward the octave signal (Octavia-style: the
    // rectified octave itself gets fuzzed, so it is not swallowed by the fundamental).
    const float m = d[D_OCT_RET].v;
    const float hi_in = (hi + d[D_LEAK_H].v * lo) * (1.0f - m) + oct * m;
    const float l = low.Process((lo + d[D_LEAK_L].v * hi + sub) * d[D_LOW_DRIVE].v, d[D_LOW_FOLD].v, d[D_LOW_BIAS].v, sp_lo);
    const float h = high.Process(hi_in * d[D_HIGH_DRIVE].v, d[D_HIGH_FOLD].v, d[D_HIGH_BIAS].v, sp_hi);
    low.activity.Process(l); high.activity.Process(h);
    return d[D_LOW_W].v * l + d[D_HIGH_W].v * h;
  }
  float prev_lo = 0.0f, prev_hi = 0.0f, prev_sub = 0.0f, prev_oct = 0.0f;
  // spike_lo / spike_hi: spike-layer values; sub_in / oct_in: harmonic generators (already
  // scaled by their return levels). All four are interpolated across the two 96 kHz steps.
  float Process(float x, float gain, float spike_lo, float spike_hi, float sub_in, float oct_in) {
    float a, b;
    itp = 1.0f / dest[D_S1_TP].v; itn = 1.0f / dest[D_S1_TN].v;
    os.Up(tight.Hp(x) * gain, a, b);
    sp_lo = 0.5f * (prev_lo + spike_lo); sp_hi = 0.5f * (prev_hi + spike_hi);
    sub = 0.5f * (prev_sub + sub_in); oct = 0.5f * (prev_oct + oct_in);
    const float ya = Step(a);
    sp_lo = spike_lo; sp_hi = spike_hi; sub = sub_in; oct = oct_in;
    const float yb = Step(b);
    prev_lo = spike_lo; prev_hi = spike_hi; prev_sub = sub_in; prev_oct = oct_in;
    return os.Down(ya, yb);
  }
};

// ---- 7 Spike layer: integrate-and-fire neuron, band-limited pulse train ----
//   The membrane integrates its band of the (driven) input; crossing the threshold
//   fires a +/- pulse and resets it. Louder playing fires faster, up to the
//   refractory ceiling. Pulses decay in SPIKE_DECAY_MS and pass a two-pole lowpass,
//   so the train is band-limited before it reaches the 96 kHz folders.
struct SpikeNeuron {
  float v = 0.0f, pulse = 0.0f, lp1 = 0.0f, lp2 = 0.0f, train = 0.0f;
  float leak = 0.9f, decay = 0.9f, lp_a = 0.3f;
  int refract = 0, refract_len = 16, fires = 0;
  void Init() {
    leak = 1.0f - CoefFromMs(SPIKE_LEAK_MS, sample_rate);
    decay = 1.0f - CoefFromMs(SPIKE_DECAY_MS, sample_rate);
    lp_a = CoefFromHz(SPIKE_LP_HZ, sample_rate);
    refract_len = (int)(SPIKE_REFRACT_MS * 0.001f * sample_rate) + 1;
  }
  inline float Process(float x, float gain) {
    if (refract > 0) {
      refract--;
    } else {
      v = v * leak + x * gain;
      if (fabsf(v) > SPIKE_THRESH) {                  // fire
        pulse = v > 0.0f ? 1.0f : -1.0f;
        v = 0.0f; refract = refract_len; fires++;
      }
    }
    pulse *= decay;
    lp1 += lp_a * (pulse - lp1);
    lp2 += lp_a * (lp1 - lp2);
    train = lp2 * 2.0f;                               // ~unity peak after the band limit
    return train;
  }
};

struct SpikeLayer {
  PoleFilter split;
  SpikeNeuron low, high;
  float rate = 0.0f;
  void Init() { split.SetHz(XOVER_HZ); low.Init(); high.Init(); }
  void Process(float x, float& out_lo, float& out_hi) {
    const float lo = split.Lp(x), hi = x - lo;
    out_lo = low.Process(lo, dest[D_SPIKE_GAIN_L].v) * dest[D_SPIKE_LOW].v;
    out_hi = high.Process(hi, dest[D_SPIKE_GAIN_H].v) * dest[D_SPIKE_HIGH].v;
  }
  // tick rate: fraction of the refractory ceiling, both neurons (0..1)
  float TakeRate(int samples) {
    const float r = (float)(low.fires + high.fires) * (float)low.refract_len / (2.0f * (float)samples);
    low.fires = high.fires = 0;
    return fminf(1.0f, r);
  }
};

// ---- 5 Grain octaves: two granular pitch shifters on a shared input history ----
const int GRAIN_BUF = 8192;                      // ~170 ms at 48 kHz (power of two)
float grain_buf[GRAIN_BUF];
int grain_w = 0;

inline float GrainRead(float delay) {            // linear interpolation, delay in samples (>= 1)
  const float rp = (float)grain_w - delay;
  const int i0 = (int)floorf(rp);
  const float f = rp - (float)i0;
  const float a = grain_buf[i0 & (GRAIN_BUF - 1)], b = grain_buf[(i0 + 1) & (GRAIN_BUF - 1)];
  return a + f * (b - a);
}
// Tukey window: taper 0.5 = Hann (smooth), near 0 = square (gritty edges)
inline float GrainWindow(float p, float taper) {
  const float e = p < taper ? p : (p > 1.0f - taper ? 1.0f - p : -1.0f);
  if (e < 0.0f) return 1.0f;
  return 0.5f - 0.5f * FastSin2Pi(0.5f * e / taper + 0.25f);
}

uint32_t grain_rng = 22222u;                     // fixed seed: deterministic spray
inline float GrainRand() { grain_rng = grain_rng * 1664525u + 1013904223u; return (float)(grain_rng >> 8) * (1.0f / 16777216.0f); }

struct GrainShifter {
  float ratio = 2.0f;                            // 2 = octave up, 0.5 = octave down
  float len[2] = {960.0f, 960.0f}, t[2] = {0.0f, 480.0f}, d0[2] = {962.0f, 962.0f};
  float tap[2] = {0.5f, 0.5f};                   // each grain keeps the window it started with
  float next_len = 960.0f, taper = 0.5f, spray = 0.0f, scatter = 0.0f, period = 0.0f;
  // grain length (samples), spray, phase scatter and window taper for the NEXT grains;
  // period = 0 if untracked
  void Shape(float length, float spray_amt, float scatter_amt, float window_taper, float tracked_period) {
    next_len = length; spray = spray_amt; scatter = scatter_amt; taper = window_taper; period = tracked_period;
  }
  inline float Delay(int v) const { return d0[v] + (1.0f - ratio) * t[v]; }
  float Process() {
    float sum = 0.0f, wsum = 0.0f;
    for (int v = 0; v < 2; v++) {
      if (t[v] >= len[v]) {                      // grain ends: start a new one
        t[v] -= len[v];
        len[v] = next_len * (1.0f + spray * (GrainRand() - 0.5f));
        tap[v] = taper;
        // start far enough back that the read head never passes the write position
        float start = ratio > 1.0f ? (ratio - 1.0f) * len[v] + 2.0f : 2.0f;
        if (period > 0.0f) {                     // land in phase with the grain already playing
          float diff = fmodf(Delay(1 - v) - start, period);
          if (diff < 0.0f) diff += period;
          start += diff + scatter * period * GrainRand();        // neuron-driven phase scatter = grit
        }
        d0[v] = start;
      }
      const float w = GrainWindow(t[v] / len[v], tap[v]);
      sum += w * GrainRead(Delay(v));
      wsum += w;
      t[v] += 1.0f;
    }
    return sum / fmaxf(wsum, 0.5f);              // partial normalisation: square windows still bite
  }
};

struct GrainOctaves {
  PoleFilter up_hp, up_lp, down_lp1, down_lp2, sub_tone;
  GrainShifter up, down;
  void Init() {
    up_hp.SetHz(OCT_UP_LO_HZ); up_lp.SetHz(OCT_UP_HI_HZ);
    down_lp1.SetHz(OCT_DOWN_HI_HZ); down_lp2.SetHz(OCT_DOWN_HI_HZ); sub_tone.SetHz(SUB_TONE_HZ);
    up.ratio = 2.0f; down.ratio = 0.5f;
    for (int i = 0; i < GRAIN_BUF; i++) grain_buf[i] = 0.0f;
  }
  // tick rate: tracked period (samples, 0 = untracked) and the grain neuron (0..1)
  // Tracked: each grain READS a whole number of input periods, so overlapping grains stay in
  // phase (up-shift reads 2x its length, down-shift 0.5x - hence an even period count there).
  // Shrinking drops whole periods instead of scaling. Untracked: GRAIN_MS, scaled.
  void Shape(int period, float grain) {
    const float lo = GRAIN_MIN_MS * 0.001f * sample_rate, hi = GRAIN_MAX_MS * 0.001f * sample_rate;
    const float shrink = Lerp(1.0f, GRAIN_SHRINK, grain);
    const float taper = Lerp(GRAIN_TAPER_SMOOTH, GRAIN_TAPER_GRIT, grain);
    float len_up, len_dn;
    if (period > 0) {
      const float p = (float)period;
      int n_up = (int)(GRAIN_PERIODS * shrink + 0.5f);
      if (n_up < 1) n_up = 1;
      while (n_up > 1 && (float)n_up * p > hi) n_up--;
      int n_dn = 2 * (int)(GRAIN_PERIODS * shrink * 0.5f + 0.5f);
      if (n_dn < 2) n_dn = 2;
      while (n_dn > 2 && (float)n_dn * p > hi) n_dn -= 2;
      len_up = (float)n_up * p; len_dn = (float)n_dn * p;
    } else {
      len_up = len_dn = Clampf(GRAIN_MS * 0.001f * sample_rate * shrink, lo, hi);
    }
    up.Shape(len_up, GRAIN_SPRAY * grain, GRAIN_SCATTER * grain, taper, (float)period);
    down.Shape(len_dn, GRAIN_SPRAY * grain, GRAIN_SCATTER * grain, taper, (float)period);
  }
  // audio rate: write the clean input, read both shifters
  void Process(float x, float& oct_up, float& oct_down) {
    grain_buf[grain_w & (GRAIN_BUF - 1)] = x;
    grain_w++;
    oct_up = up_lp.Lp(up_hp.Hp(up.Process()));
    oct_down = sub_tone.Lp(down_lp2.Lp(down_lp1.Lp(down.Process())));
  }
};

// ---- 5b Pitch tracker: hysteresis comparator + holdoff + period validation (sizes the grains) ----
struct PitchTracker {
  StateVarLp tap; PoleFilter tap2;
  EnvFollower env;
  bool armed = false;
  float conf = 0.0f, conf_s = 0.0f, conf_coef = 0.001f;
  int count = 0, last_period = 0, min_period = 100, max_period = 2000;
  void Init() {
    tap.Set(FF_TAP_HZ, 0.6f, sample_rate); tap2.SetHz(FF_TAP_HZ);
    env.Init(1.0f, 100.0f);
    min_period = (int)(sample_rate / FF_MAX_HZ);
    max_period = (int)(sample_rate / FF_MIN_HZ);
    conf_coef = CoefFromMs(FF_CONF_MS, sample_rate);
  }
  // the tracked period (samples), or 0 when not confident
  int Period() const { return (conf_s > 0.5f && last_period > 0) ? last_period : 0; }
  void Process(float x, float thr_frac) {
    const float t = tap2.Lp(tap.Lp(x));
    const float e = env.Process(t);
    const float thr = fmaxf(FF_THR_FLOOR, thr_frac * e);
    count++;
    if (count > max_period + max_period / 2) {                 // lost the note
      count = 0; last_period = 0; conf = fmaxf(0.0f, conf - FF_CONF_DOWN);
    }
    conf_s += conf_coef * (conf - conf_s);
    if (!armed && t < -thr) armed = true;
    if (!(armed && t > thr)) return;
    armed = false;                                             // rising crossing through the hysteresis band
    if (last_period > 0 && (float)count < FF_HOLDOFF * (float)last_period) return;   // refractory
    const int period = count;                                  // period validation
    count = 0;
    if (period >= min_period && period <= max_period) {
      if (last_period > 0 && fabsf((float)(period - last_period)) <= FF_PERIOD_TOL * (float)last_period)
        conf += FF_CONF_UP;
      else
        conf -= FF_CONF_DOWN;
      last_period = period;
    } else {
      conf -= FF_CONF_DOWN;
    }
    conf = Clampf(conf, 0.0f, 1.0f);
  }
};

// ---- 4 Ladder: four-pole nonlinear low-pass, saturating feedback, optional neuron voice ----
struct VoiceNeuron {      // audio-rate neuron in the feedback path (SW3)
  float v = 0.0f, out = 0.0f, adapt = 0.0f, a_mem = 0.2f, a_adapt = 0.005f;
  void Init() { a_mem = CoefFromHz(FBV_MEMBRANE_HZ, sample_rate); a_adapt = CoefFromMs(FBV_ADAPT_MS, sample_rate); }
  float Process(float x) {
    v += a_mem * (x * FBV_INPUT_GAIN - v);                          // leaky membrane
    out = FastTanh(FBV_STEEP * (v + FBV_HYST * out - FBV_ADAPT_AMT * adapt));   // fire, with hysteresis
    adapt += a_adapt * (out - adapt);                               // adaptation -> relaxation buzz
    return out;
  }
};

struct Ladder {
  float s1 = 0.0f, s2 = 0.0f, s3 = 0.0f, s4 = 0.0f;
  VoiceNeuron voice;
  EnvFollower fb_env;
  void Init() { voice.Init(); fb_env.Init(1.0f, 80.0f); }
  float Process(float x, float g, float k, float drive, float sat, float voice_gain) {
    float fb = k * FastTanh(sat * s4) / sat;                         // saturating resonance
    if (voice_gain > 0.0001f) fb += voice_gain * voice.Process(s4);  // SW3 voice
    fb_env.Process(fb * 0.25f);
    const float u = FastTanh(drive * (x - fb));
    s1 += g * (u - s1);
    s2 += g * (s1 - s2);
    s3 += g * (s2 - s3);
    s4 += g * (s3 - s4);
    return s4 * (1.0f + RES_COMP * k);
  }
};

// ---- 6 EEG ring modulation: a spiking population read by two electrodes ----
const int EEG_N = 4;                    // neurons 0, 2 under the low electrode; 1, 3 under the high one
struct EegPopulation {
  float v[EEG_N] = {0}, inc[EEG_N] = {0}, inc_step[EEG_N] = {0};
  float psp1[EEG_N] = {0}, psp2[EEG_N] = {0}, psp_a[EEG_N] = {0};
  int refract[EEG_N] = {0};
  int refract_len = 15;
  float rate0 = 0.0f;
  PoleFilter lp1, lp2, hp;
  EnvFollower agc;
  void Init() {
    refract_len = (int)(EEG_REFRACT_MS * 0.001f * sample_rate) + 1;
    lp1.SetHz(EEG_LP_HZ); lp2.SetHz(EEG_LP_HZ); hp.SetHz(EEG_HP_HZ);
    agc.Init(2.0f, EEG_AGC_MS);
    for (int n = 0; n < EEG_N; n++) v[n] = 0.25f * (float)n;    // staggered start
  }
  // tick rate: each neuron's activity (0..1) sets its drive current -> firing rate
  void Tick(const float* activity, float fatigue) {
    float rest = param[P_EEG_REST_HZ];
    const float span = param[P_EEG_MAX_HZ] / param[P_EEG_REST_HZ];
    const float slow = 1.0f - EEG_FATIGUE * fatigue;
    for (int n = 0; n < EEG_N; n++) {
      const float hz = rest * powf(span, Clampf(activity[n], 0.0f, 1.0f)) * slow;
      if (n == 0) rate0 = hz;
      // perfect integrator to threshold 1: drive = rate / sample rate (refractory adds a little)
      inc_step[n] = (hz / sample_rate - inc[n]) / (float)CTRL_TICK;
      psp_a[n] = CoefFromMs(1000.0f * EEG_PSP_FRAC / hz, sample_rate);   // PSP width follows the period
      rest *= EEG_DETUNE;
    }
  }
  // audio rate. syn = the fuzz spike trains reaching the membranes. Returns the carrier.
  float Process(float syn) {
    float lo = 0.0f, hi = 0.0f;
    for (int n = 0; n < EEG_N; n++) {
      inc[n] += inc_step[n];
      if (refract[n] > 0) {
        refract[n]--;
      } else {
        v[n] += inc[n] + param[P_EEG_SYNAPSE] * 0.01f * syn;
        if (v[n] >= 1.0f) { v[n] = 0.0f; psp1[n] += 1.0f; refract[n] = refract_len; }   // fire
        if (v[n] < 0.0f) v[n] = 0.0f;
      }
      // postsynaptic potential (alpha shape): what the electrode actually sees of each spike
      psp1[n] -= psp_a[n] * psp1[n];
      psp2[n] += psp_a[n] * (psp1[n] - psp2[n]);
      if (n & 1) hi += psp2[n]; else lo += psp2[n];
    }
    float x = param[P_EEG_LOW_W] * lo - param[P_EEG_HIGH_W] * hi;         // bipolar montage
    x = hp.Hp(lp2.Lp(lp1.Lp(x)));                                       // field potential
    const float e = agc.Process(x);
    return FastTanh(EEG_DRIVE * x / (e + EEG_FLOOR));                   // normalised, bounded carrier
  }
};

// ---- 8a Output gate: input-keyed, hysteresis, hold, smooth open/close ----
struct InputGate {
  EnvFollower det;
  float gain = 1.0f, atk = 0.1f, rel = 0.001f, floor_gain = 0.0f;
  float noise = 0.0001f, rise = 1.0f;            // learned noise floor (linear peak)
  float level = 0.0f, level_a = 0.001f;          // 300 ms smoothed detector level (no hum ripple)
  int hold = 0, hold_len = 2880;
  bool open = true;
  void Init() {
    det.Init(0.5f, 30.0f);
    atk = CoefFromMs(GATE_ATTACK_MS, sample_rate); rel = CoefFromMs(GATE_RELEASE_MS, sample_rate);
    hold_len = (int)(GATE_HOLD_MS * 0.001f * sample_rate);
    floor_gain = DbToGain(GATE_FLOOR_DB);
    rise = expf(logf(10.0f) / (GATE_LEARN_S * sample_rate));  // x10 (20 dB) per GATE_LEARN_S at most
    noise = DbToGain(GATE_OPEN_DB);                            // start at the lowest threshold
    level = noise; level_a = CoefFromMs(300.0f, sample_rate);
  }
  // x = clean input (DC-blocked); open_lin / close_lin = lowest thresholds; margin = learned-floor margin
  float Process(float x, float open_lin, float close_lin, float margin) {
    const float e = det.Process(x);
    level += level_a * (e - level);
    // noise floor (learned from the smoothed level): drops straight to any quieter reading,
    // creeps up only while the input stays within 20 dB of it (playing never teaches it)
    if (level < noise) noise = level;
    else if (level < noise * 10.0f) noise = fminf(noise * rise, level);
    const float open_thr = fmaxf(open_lin, noise * margin);
    const float close_thr = fmaxf(close_lin, noise * fmaxf(margin * 0.63f, 1.41f));  // >= floor +3 dB
    if (e > open_thr) { open = true; hold = hold_len; }
    else if (e < close_thr) { if (hold > 0) hold--; else open = false; }
    const float target = open ? 1.0f : floor_gain;
    gain += (target > gain ? atk : rel) * (target - gain);
    return gain;
  }
};

// ---- 7/8 Output: DC block, level, limiter ----
struct OutputStage {
  PoleFilter dc;
  float peak = 0.0f, rel = 0.999f, gain = 1.0f;
  void Init() { dc.SetHz(OUT_DC_HZ); rel = expf(-1.0f / (LIM_REL_MS * 0.001f * sample_rate)); }
  float Process(float x, float level) {
    const float y = dc.Hp(x) * level;
    const float a = fabsf(y);
    peak = a > peak ? a : peak * rel;
    gain = peak > LIM_THRESH ? LIM_THRESH / peak : 1.0f;
    return Clampf(y * gain, -LIM_CEIL, LIM_CEIL);
  }
};

InputStage input_stage;
Sensors sensors;
NonlinearCore core;
SpikeLayer spikes;
GrainOctaves grains;
PitchTracker tracker;
Ladder ladder;
InputGate gate;
EegPopulation eeg;
OutputStage output_stage;

// =============================================================================
// CONTROLS: knob/switch -> parameter targets
// =============================================================================
float KnobScaled(int k) { return Clampf(terrarium.Knob(k) / KNOB_FULL_SCALE, 0.0f, 1.0f); }
float DriveDbTarget(float k)  { return Lerp(param[P_S1_GAIN_MIN_DB], param[P_S1_GAIN_MAX_DB], k); }
float PathDbTarget(float k)   { return Lerp(PATH_GAIN_MIN_DB, PATH_GAIN_MAX_DB, k); }
float PathReturn(float k)     { return PATH_RETURN_FLOOR + (1.0f - PATH_RETURN_FLOOR) * fminf(1.0f, 2.0f * k); }
float CutoffTarget(float k)   { return CUTOFF_MIN_HZ * powf(CUTOFF_MAX_HZ / CUTOFF_MIN_HZ, k); }
float ResTarget(float k)      { return param[P_RES_MAX] * k; }
float VoiceTarget(float k)    { return param[P_FBV_GAIN_MAX] * k * k; }
float LevelDbTarget(float k)  { return Lerp(LEVEL_MIN_DB, LEVEL_MAX_DB, k); }

float rm_mix = 0.0f, rm_coef = 0.001f;
float gate_open_lin = 0.001f, gate_close_lin = 0.0005f, gate_margin_lin = 3.16f;
bool effect_on = true, fs1_holding = false;
float fs1_held_ms = 0.0f, block_ms = 1.0f, rate_coef = 0.1f;
int tick_pos = CTRL_TICK;

// One neuron-cluster update: sensors -> neurons -> destinations (3 kHz)
void ControlTick() {
  const bool sw_oct = terrarium.Switch(SW_OCTAVE), sw_sub = terrarium.Switch(SW_SUB);
  const bool sw_voice = terrarium.Switch(SW_FB_VOICE), sw_cc = terrarium.Switch(SW_CALLOSUM);
  if (neuron_times_dirty) {
    for (int n = 0; n < N_COUNT; n++) neuron[n].SetTimes(1.0f);
    neuron_times_dirty = false;
  }
  const float a1 = KnobScaled(KNOB_1), a2 = KnobScaled(KNOB_2), a3 = KnobScaled(KNOB_3);
  const float a4 = KnobScaled(KNOB_4), a5 = KnobScaled(KNOB_5), a6 = KnobScaled(KNOB_6);

  // sensors
  sensors.Publish();
  sig[S_HEMI_LOW] = core.low.activity.env;
  sig[S_HEMI_HIGH] = core.high.activity.env;
  sig[S_FB_LEVEL] = fminf(1.0f, ladder.fb_env.env);
  sig[S_FF_CONF] = tracker.conf_s;
  sig[S_EEG] = fminf(1.0f, eeg.agc.env);
  sig[S_EEG_HZ] = eeg.rate0;
  sig[S_FIRE_RATE] += rate_coef * (spikes.TakeRate(CTRL_TICK) - sig[S_FIRE_RATE]);
  sig[S_LIM_GR] = 20.0f * log10f(fmaxf(output_stage.gain, 1e-4f));

  // neurons: every input reads the previous tick's outputs (stable, deterministic)
  float prev[N_COUNT], acc[N_COUNT];
  for (int n = 0; n < N_COUNT; n++) { prev[n] = neuron[n].out; acc[n] = 0.0f; }
  for (int c = 0; c < CONN_COUNT; c++) acc[conn[c].dst] += conn[c].w * SourceValue(conn[c].src, prev);
  for (int n = 0; n < N_COUNT; n++) neuron[n].Update(acc[n]);

  const float hit = neuron[N_HIT].out, sus = neuron[N_SUSTAIN].out;
  const float lo = neuron[N_LOW].out, hi = neuron[N_HIGH].out;
  const float lo_prev = prev[N_LOW], hi_prev = prev[N_HIGH];    // reciprocal routes: previous tick
  const float cc = sw_cc ? 1.0f : 0.0f;
  const float fat = Clampf(neuron[N_FATIGUE].out * param[P_FATIGUE_DEPTH], 0.0f, 1.0f);

  // 1 A1 drive: sensory gain and first clipper
  eff_s1_gain_db = DriveDbTarget(a1) + param[P_S1_HIT_DB] * hit - param[P_S1_SETTLE_DB] * sus
                 + FATIGUE_GAIN_DB * fat;
  dest[D_S1_GAIN].t = DbToGain(eff_s1_gain_db);
  dest[D_ACCENT].t = DbToGain(HIT_ACCENT_DB * hit);
  const float asym = Clampf(param[P_S1_ASYM_BASE] + param[P_S1_ASYM_SENSE] * sus, 0.0f, 0.9f);
  dest[D_S1_TP].t = param[P_S1_CLIP] * (1.0f - 0.5f * asym);
  dest[D_S1_TN].t = param[P_S1_CLIP] * (1.0f + 0.5f * asym);

  // 2/3 A2 low path, A3 high path, corpus callosum (SW4)
  const float tired = 1.0f - FATIGUE_FOLD * fat;
  eff_low_drive_db = PathDbTarget(a2) + param[P_LOW_DRIVE_DB] + LOW_MOTOR_DRIVE_DB * lo
                   + cc * param[P_CC_HL_DRIVE_DB] * hi_prev;
  eff_high_drive_db = PathDbTarget(a3) + param[P_HIGH_DRIVE_DB] + HIGH_MOTOR_DRIVE_DB * hi
                    + cc * param[P_CC_LH_DRIVE_DB] * lo_prev;
  dest[D_LOW_DRIVE].t = DbToGain(eff_low_drive_db);
  dest[D_HIGH_DRIVE].t = DbToGain(eff_high_drive_db);
  dest[D_LOW_FOLD].t = fmaxf(0.0f, a2 * param[P_LOW_FOLD_MAX] * tired
                             * (1.0f + LOW_MOTOR_FOLD * lo + cc * param[P_CC_HL_FOLD] * hi_prev));
  dest[D_HIGH_FOLD].t = fmaxf(0.0f, a3 * param[P_HIGH_FOLD_MAX] * tired
                              * (1.0f + HIGH_MOTOR_FOLD * hi + cc * param[P_CC_LH_FOLD] * lo_prev));
  dest[D_LOW_BIAS].t = param[P_LOW_FOLD_BIAS] + cc * param[P_CC_HL_BIAS] * hi_prev;
  dest[D_HIGH_BIAS].t = param[P_HIGH_FOLD_BIAS] + cc * param[P_CC_LH_BIAS] * lo_prev;
  core.low.SetClip(param[P_LOW_CLIP_POS], param[P_LOW_CLIP_NEG]);
  core.high.SetClip(param[P_HIGH_CLIP_POS], param[P_HIGH_CLIP_NEG]);
  dest[D_LEAK_L].t = param[P_LOW_SHELF_LEAK];
  dest[D_LEAK_H].t = param[P_HIGH_SHELF_LEAK];
  dest[D_LOW_W].t = param[P_LOW_RETURN] * PathReturn(a2);
  dest[D_HIGH_W].t = param[P_HIGH_RETURN] * PathReturn(a3) * (1.0f + OCT_LIFT * dest[D_OCT_RET].t);

  // 7 spike layer: membrane gain follows drive and path gain; fatigue thins it; it fades out
  //   as your playing falls toward the noise floor (presence), so decays don't sputter
  const float s1g = DbToGain(DriveDbTarget(a1));
  const float in_db = 20.0f * log10f(fmaxf(sig[S_ENV_SLOW] * ENV_REF, 1e-6f));   // slow envelope: no ripple
  const float presence = Clampf((in_db - SPIKE_FADE_LO_DB) / (SPIKE_FADE_HI_DB - SPIKE_FADE_LO_DB), 0.0f, 1.0f);
  dest[D_SPIKE_GAIN_L].t = param[P_SPIKE_GAIN] * s1g * DbToGain(PathDbTarget(a2)) * 0.1f * presence;
  dest[D_SPIKE_GAIN_H].t = param[P_SPIKE_GAIN] * s1g * DbToGain(PathDbTarget(a3)) * 0.1f * presence;
  const float spike_fat = (1.0f - FATIGUE_SPIKE * fat) * presence;
  dest[D_SPIKE_LOW].t = param[P_SPIKE_MIX_LOW] * spike_fat;
  dest[D_SPIKE_HIGH].t = param[P_SPIKE_MIX_HIGH] * spike_fat;

  // 5 harmonic returns: SW1 octave (amount = A3), SW2 sub (amount = A2)
  dest[D_OCT_RET].t = sw_oct ? param[P_GR_RETURN] * a3 * Clampf(OCT_GATE_SENS * neuron[N_OCT].out, 0.0f, 1.0f) : 0.0f;
  dest[D_SUB_RET].t = sw_sub ? param[P_FF_RETURN] * a2 * neuron[N_SUB].out : 0.0f;
  dest[D_SUB_DRIVE].t = param[P_FF_DRIVE] * (1.0f + 0.5f * neuron[N_SUB].out);
  grains.Shape(tracker.Period(), neuron[N_GRAIN].out);
  dest[D_FF_THR].t = FF_THR_FRAC * (1.0f + FF_THR_NEURON * neuron[N_SUB].out);

  // 4 ladder: A4 is the floor, the cut neuron sweeps up from it; A5 resonance
  const float oct = log2f(CutoffTarget(a4)) + param[P_CUTOFF_OFFSET_OCT] + FILT_SWEEP_OCT * neuron[N_CUT].out;
  eff_cutoff_hz = Clampf(exp2f(oct), CUTOFF_FLOOR_HZ, CUTOFF_CEIL_HZ);
  dest[D_LADDER_G].t = CoefFromHz(eff_cutoff_hz, sample_rate);
  dest[D_RES].t = Clampf(ResTarget(a5) * (1.0f + RES_NEURON * neuron[N_RES].out) * (1.0f - FATIGUE_RES * fat),
                         0.0f, RES_CAP);
  eff_ladder_drive_db = param[P_LADDER_DRIVE_DB] + LADDER_NEURON_DB * neuron[N_DRIVE].out;
  dest[D_LADDER_DRIVE].t = DbToGain(eff_ladder_drive_db);
  dest[D_FB_SAT].t = param[P_FBSAT_BASE] * (1.0f + FBSAT_NEURON * neuron[N_FBSAT].out);
  const float voice_gate = fmaxf(fminf(1.0f, sig[S_ENV_FAST] * FBV_GATE_SENS),             // speaks while you play,
                                 Clampf((a5 - FBV_FREE_RUN) / (1.0f - FBV_FREE_RUN), 0.0f, 1.0f)); // free-runs at the top of A5
  dest[D_FB_VOICE].t = sw_voice ? fminf(FBV_GAIN_MAX, VoiceTarget(a5)) * voice_gate * (1.0f - FATIGUE_RES * fat) : 0.0f;

  // 2b high-gain stage (sags with fatigue)
  dest[D_HG_G1].t = DbToGain(param[P_HG_GAIN1_DB] + FATIGUE_HG_DB * fat);
  dest[D_HG_G2].t = DbToGain(param[P_HG_GAIN2_DB] + FATIGUE_HG_DB * fat);

  // 6 EEG population: what each neuron listens to
  const float eeg_act[EEG_N] = {lo, hi, Clampf(0.7f * hit + 0.3f * sus, 0.0f, 1.0f), sig[S_FIRE_RATE]};
  eeg.Tick(eeg_act, fat);

  // 8a gate thresholds (live-writable)
  gate_open_lin = DbToGain(param[P_GATE_OPEN_DB]);
  gate_close_lin = DbToGain(fminf(param[P_GATE_OPEN_DB] - 1.0f, param[P_GATE_OPEN_DB] + GATE_CLOSE_DB - GATE_OPEN_DB));
  gate_margin_lin = DbToGain(GATE_MARGIN_DB);

  // 8 A6 level
  eff_level_db = LevelDbTarget(a6);
  dest[D_LEVEL].t = DbToGain(eff_level_db);
}

// FS1: tap toggles bypass; hold = momentary change, restored on release
void Footswitch1() {
  if (terrarium.FootswitchTapped(FOOTSWITCH_1)) {
    effect_on = !effect_on; fs1_holding = true; fs1_held_ms = 0.0f;
  } else if (fs1_holding) {
    fs1_held_ms += block_ms;
    if (!terrarium.FootswitchPressed(FOOTSWITCH_1)) {
      if (fs1_held_ms >= FS1_HOLD_MS) effect_on = !effect_on;
      fs1_holding = false;
    }
  }
  terrarium.SetEffectOn(effect_on);
}

// =============================================================================
// AUDIO
// =============================================================================
void AudioCallback(float** in, float** out, size_t size) {
  terrarium.Process();
  Footswitch1();
  const float rm_target = terrarium.FootswitchPressed(FOOTSWITCH_2) ? 1.0f : 0.0f;
  // LED_2: lit while the gate is open (shows whether it closes on your rig); FS2 held = always lit
  terrarium.SetLed(LED_2, effect_on && (rm_target > 0.5f || gate.open));

  for (size_t i = 0; i < size; i++) {
    const float dry = in[0][i];
    float x = input_stage.Process(dry);                                        // 0 input DC block
    sensors.Process(x);                                                        // 1 sensors (clean tap)
    if (tick_pos >= CTRL_TICK) { tick_pos = 0; ControlTick(); }                //   neuron cluster
    tick_pos++;
    for (int d = 0; d < D_COUNT; d++) dest[d].Step(dest_coef);                 //   audio-rate glide

    float sp_lo, sp_hi;
    spikes.Process(x, sp_lo, sp_hi);                                           // 7 spike layer
    tracker.Process(x, dest[D_FF_THR].v);                                              // 5b pitch tracker
    float g_up, g_down;
    grains.Process(x, g_up, g_down);                                                   // 5 grain octaves
    const float sub = dest[D_SUB_RET].v * FastTanh(g_down * dest[D_S1_GAIN].v * dest[D_SUB_DRIVE].v);
    const float oct = GR_LEVEL * FastTanh(g_up * dest[D_S1_GAIN].v * param[P_GR_DRIVE]);
    float y = core.Process(x, dest[D_S1_GAIN].v, sp_lo, sp_hi, sub, oct) * dest[D_ACCENT].v;  // 1b-2 core (2x) + accent
    y = ladder.Process(y, dest[D_LADDER_G].v, dest[D_RES].v, dest[D_LADDER_DRIVE].v,
                       dest[D_FB_SAT].v, dest[D_FB_VOICE].v);                  // 4 ladder
    rm_mix += rm_coef * (rm_target - rm_mix);
    const float carrier = eeg.Process(fabsf(spikes.low.train) + fabsf(spikes.high.train));  // 6 EEG readout
    y += rm_mix * param[P_EEG_WET] * (y * carrier * EEG_MAKEUP - y);           // 6 EEG ring mod
    y *= gate.Process(x, gate_open_lin, gate_close_lin, gate_margin_lin);      // 8a input-keyed gate
    y = output_stage.Process(y, dest[D_LEVEL].v);                              // 7/8 output
    out[0][i] = terrarium.Output(dry, y);                                      // FS1 bypass crossfade
    out[1][i] = out[0][i];
  }
}

// =============================================================================
// MOD MAP access (loop() only, never from the audio callback)
// =============================================================================
int FindParam(const char* name) {
  for (int p = 0; p < P_COUNT; p++) if (!strcmp(name, PARAMS[p].name)) return p;
  return -1;
}
const char* const DEST_NAMES[] = {"s1_gain_db", "s1_clip_pos", "s1_clip_neg", "low_drive_db", "low_fold", "low_bias",
  "high_drive_db", "high_fold", "high_bias", "oct_return", "sub_return", "sub_drive", "ff_thr", "cutoff_hz", "res",
  "ladder_drive_db", "fb_sat", "fb_voice", "level_db", "accent"};
// readable value by name; returns false if unknown
bool ReadSignal(const char* name, float& v) {
  for (int s = 0; s < S_COUNT; s++) if (!strcmp(name, SIGNAL_NAMES[s])) { v = sig[s]; return true; }
  const int p = FindParam(name);
  if (p >= 0) { v = param[p]; return true; }
  const float eff[] = {eff_s1_gain_db, dest[D_S1_TP].v, dest[D_S1_TN].v, eff_low_drive_db, dest[D_LOW_FOLD].v,
    dest[D_LOW_BIAS].v, eff_high_drive_db, dest[D_HIGH_FOLD].v, dest[D_HIGH_BIAS].v, dest[D_OCT_RET].v,
    dest[D_SUB_RET].v, dest[D_SUB_DRIVE].v, dest[D_FF_THR].v, eff_cutoff_hz, dest[D_RES].v, eff_ladder_drive_db,
    dest[D_FB_SAT].v, dest[D_FB_VOICE].v, eff_level_db, dest[D_ACCENT].v};
  for (unsigned d = 0; d < sizeof(eff) / sizeof(eff[0]); d++) if (!strcmp(name, DEST_NAMES[d])) { v = eff[d]; return true; }
  if (!strncmp(name, "w.", 2)) { const int c = atoi(name + 2); if (c >= 0 && c < CONN_COUNT) { v = conn[c].w; return true; } }
  const char* dot = strchr(name, '.');
  if (dot) for (int n = 0; n < N_COUNT; n++) {
    if (strncmp(name, neuron[n].name, dot - name) || neuron[n].name[dot - name]) continue;
    if (!strcmp(dot, ".out")) { v = neuron[n].out; return true; }
    if (!strcmp(dot, ".sum")) { v = neuron[n].sum; return true; }
    if (!strcmp(dot, ".bias")) { v = neuron[n].bias; return true; }
    if (!strcmp(dot, ".atk")) { v = neuron[n].atk_ms; return true; }
    if (!strcmp(dot, ".rel")) { v = neuron[n].rel_ms; return true; }
  }
  return false;
}
// writable value by name (bounded); returns false if unknown or read-only
bool WriteByName(const char* name, float v) {
  const int p = FindParam(name);
  if (p >= 0) { WriteParam(p, v); return true; }
  if (!strncmp(name, "w.", 2)) {
    const int c = atoi(name + 2);
    if (c >= 0 && c < CONN_COUNT) { conn[c].w = Clampf(v, -4.0f, 4.0f); return true; }
  }
  const char* dot = strchr(name, '.');
  if (dot) for (int n = 0; n < N_COUNT; n++) {
    if (strncmp(name, neuron[n].name, dot - name) || neuron[n].name[dot - name]) continue;
    if (!strcmp(dot, ".bias")) { neuron[n].bias = Clampf(v, -2.0f, 2.0f); return true; }
    if (!strcmp(dot, ".atk")) { neuron[n].atk_ms = Clampf(v, 0.1f, 5000.0f); neuron_times_dirty = true; return true; }
    if (!strcmp(dot, ".rel")) { neuron[n].rel_ms = Clampf(v, 0.1f, 5000.0f); neuron_times_dirty = true; return true; }
  }
  return false;
}
// serial console: "get NAME", "set NAME VALUE"
char line_buf[64];
int line_len = 0;
void SerialMap() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (line_len < 63) line_buf[line_len++] = (char)ch; continue; }
    line_buf[line_len] = 0; line_len = 0;
    // split "cmd name [value]" in place
    char* cmd = strtok(line_buf, " ");
    char* name = strtok(nullptr, " ");
    char* val = strtok(nullptr, " ");
    if (!cmd || !name) continue;
    float v = 0.0f;
    if (!strcmp(cmd, "set") && val) Serial.println(WriteByName(name, strtof(val, nullptr)) ? "ok" : "unknown");
    else if (!strcmp(cmd, "get")) { if (ReadSignal(name, v)) Serial.println(v, 4); else Serial.println("unknown"); }
  }
}

// =============================================================================
// SETUP / LOOP
// =============================================================================
void setup() {
  DAISY.init(DAISY_SEED, AUDIO_SR_48K);
  sample_rate = DAISY.get_samplerate();
  tick_rate = sample_rate / (float)CTRL_TICK;
  block_ms = 1000.0f * (float)DAISY.AudioBlockSize() / sample_rate;
  terrarium.Init();
  terrarium.UseFootswitch1ForBypass(false);   // FS1 tap/hold handled in Footswitch1()

  for (int p = 0; p < P_COUNT; p++) param[p] = PARAMS[p].def;
  for (int s = 0; s < S_COUNT; s++) sig[s] = 0.0f;
  for (int n = 0; n < N_COUNT; n++) { neuron[n].out = neuron[n].sum = 0.0f; neuron[n].SetTimes(1.0f); }
  dest_coef = CoefFromMs(DEST_GLIDE_MS, sample_rate);
  rate_coef = CoefFromMs(40.0f, tick_rate);                    // firing-rate smoothing
  rm_coef = CoefFromMs(EEG_FADE_MS / 3.0f, sample_rate);

  InitHalfband();
  input_stage.Init();
  sensors.Init();
  core.Init();
  gate.Init();
  spikes.Init();
  eeg.Init();
  grains.Init();
  tracker.Init();
  ladder.Init();
  output_stage.Init();

  ControlTick();                                  // start every destination at its target
  for (int d = 0; d < D_COUNT; d++) dest[d].Reset(dest[d].t);
  for (int i = 0; i < (int)(0.5f * sample_rate); i++) core.Process(0.0f, dest[D_S1_GAIN].v, 0.0f, 0.0f, 0.0f, 0.0f);   // settle DC blocks
  tick_pos = 0;
  if (ENABLE_SERIAL_MAP) Serial.begin(115200);

  DAISY.begin(AudioCallback);
}

void loop() {
  terrarium.Poll();
  if (ENABLE_SERIAL_MAP) SerialMap();
}
