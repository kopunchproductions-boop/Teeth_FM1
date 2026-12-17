/* Prototype of the subtractive voice for the FM-1 synth: DSP only, float, 44.1 kHz, runs on a PC.
 *
 * Oscillators: osc 1 (saw / pulse+PWM / triangle / sine) with unison of 1..5 and detune, the sync master; osc 2
 * (same waves; tuned in semitones or, in RATIO mode, as a fraction of the note), reset by osc 1 when SYNC is on, and the modulator of osc 1: FM (or FM from a separate sine at FM RATIO
 * times the note), AM and RM, each with its own amount, from osc 2's sine or its waveform (see osc_step). Noise (white, pink, brown, bright). Saws, pulses and the jump a sync
 * reset makes are band-limited with a two-sample polyBLEP (the output is one sample late, so both samples
 * around a step can be corrected).
 *
 * CROSS MODULATION (new): osc 1 phase-modulates osc 2 by XM12 cycles and osc 2 phase-modulates osc 1 by XM21,
 * each with the other's value from the previous sample (a loop needs one sample of delay). XSRC 0 uses the
 * sine of the other oscillator's phase (a smooth signal, so the carrier's steps stay where polyBLEP can
 * correct them), XSRC 1 uses its waveform (harsher, and the jumps it makes in the phase alias).
 * OSC_OS runs the oscillator section at 1, 2, 4 or 8 times the rate and filters it down with half-band FIRs.
 * SYNC is ignored while a cross modulation is on, so the two never fight over the phase.
 *
 * Distortion (SOFT, HARD, TUBE, FOLD, FUZZ, RECT, CRUSH, CHEB; drive, mix, optional 2x oversampling).
 * Two filter slots, SERIAL or PARALLEL, each oscillator and the noise sent to either by a balance; the distortion at filter 1's
 * input, filter 2's input or the output (see voice_sample).
 *
 * FILTER 303 (new): a 303-inspired filter, not a circuit model. A four-stage ladder (each stage a zero-delay
 * trapezoidal one-pole) with feedback from the fourth stage through a high-pass (so resonance does not eat the
 * lowest bass much), the output taken after the third stage (18 dB/octave), a soft clip in the loop, a cutoff envelope that
 * only decays (ENVMOD octaves at the start, FDECAY seconds), ACCENT (a louder note with a deeper, shorter
 * sweep and more resonance) and SLIDE (mono: the pitch glides and the envelopes do not restart).
 *
 * VOICES: POLY (4 voices, the oldest stolen) or MONO (one voice, the last note played wins; letting it go returns to the
 * latest note still held). LEGATO (mono): a note played over a held one does not restart the envelopes. GLIDE: the time
 * the pitch takes to cover 95 % of the way to a new note, any interval (0 off); in mono it glides from the note sounding,
 * in poly each new note comes from the last one played. A pattern's own SLIDE flag (303 style) still glides in its own time.
 *
 * Modulation: two ADSR envelopes (ENV1 the amplifier) with curves and loops, two LFOs per voice (drawn shapes, sync,
 * envelope mode, fade), a matrix of 9 sources x 4 destinations, and AGE: one global chaos oscillator (Roessler flow or logistic
 * steps) as a single control on fixed destinations.
 * Granular engine (ENGINE): grains of a sample in place of the oscillators, with its own two filters and distortion.
 * Effects: chorus, delay, reverb, disperser, OTT (three-band upward and downward compression), a 3-band EQ and the final
 * clipper, in any order. Not here yet: the arpeggiator and the sequencer (later). It is written in the plain-float style of Ravel's
 * rv_synth.c so it can move into a fork of it.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

#define FS 44100.0f
#ifdef FMX_FM1                                  /* the FM-1 (single-precision FPU): the few doubles are floats there */
#define DLIT(x) x##f
#else
#define DLIT(x) x
#endif
#define NV 4
#define NU 5
#define OSMAX 8
/* On the FM-1 the busiest code runs from RAM (FMX_HOT: the fast RAM beside the flash driver; FMX_HOT2: the pool's
 * start), not from the flash through its cache; elsewhere these are nothing */
#ifndef FMX_HOT
#define FMX_HOT
#endif
#ifndef FMX_HOT2
#define FMX_HOT2
#endif
/* Code in RAM cannot call the flash directly (too far): what it calls is in RAM too, or reached through a pointer
 * (FMX_FAR); and it copies, clears and compares memory itself (the library's memcpy and the like live in the flash) */
#ifndef FMX_FAR
#define FMX_FAR(fn) fn
#endif
/* fminf and fmaxf inline: on the FM-1 they were calls into the RAM library, a tenth of a voice's time in the routes. A NaN
 * is passed over as the library does (the other value is returned), so a clamp still catches one. */
/* (now the processor's own fmin and fmax: one instruction each, where a float compare costs some 15 cycles on the FM-1) */
static inline __attribute__((always_inline)) float fmn_i(float a, float b) { return __builtin_fminf(a, b); }
static inline __attribute__((always_inline)) float fmx_i(float a, float b) { return __builtin_fmaxf(a, b); }
/* FLOAT TESTS AS INTEGER ONES: on the FM-1 a float lives in an ordinary register, and a float compare costs some 15 cycles
 * where an integer one costs one. Against 0 and 1 the bits alone tell (the same answers as the float compares, NaN aside):
 * x > 0, x != 0, x == 0, x >= 1 */
static inline __attribute__((always_inline)) uint32_t fbits(float x) { union { float f; uint32_t u; } c; c.f = x; return c.u; }
static inline __attribute__((always_inline)) float bitsf(uint32_t u) { union { float f; uint32_t u; } c; c.u = u; return c.f; }
#define FGT0(x) ((int32_t)fbits(x) > 0)
#define FNZ(x) ((fbits(x) << 1) != 0u)
#define FZ(x) ((fbits(x) << 1) == 0u)
#define FGE1(x) ((int32_t)fbits(x) >= 0x3F800000)
/* test17: the likely way through falls straight on (test16's bench: a taken branch 8 cycles, a call and its return 15.5,
 * a load 4, a division 4: what costs is jumps and calls). The same code, only laid out so */
#define LIKELY(c) __builtin_expect(!!(c), 1)
#define UNLIKELY(c) __builtin_expect(!!(c), 0)
#undef fminf
#undef fmaxf
#define fminf fmn_i
#define fmaxf fmx_i
/* bench builds (FMX_BENCH): where a voice's and the effects' time goes, module by module, on one sample in 17 (each mark reads
 * the cycle counter: on every sample it would itself be a part of the load). [0] [1] the cores' voices, [2] the effects;
 * each mark adds the time since the last one to a module. fmx_synth.c sets bn_s, sums and shows them (fmx_ui.c). */
enum { BM_OSC, BM_FIL, BM_DIS, BM_MO, BM_E2, BM_LF, BM_MX, BM_GL, BM_GR, BM_FX1, BM_FX2, BM_EQC, BM_RT, BM_AMP, BM_OH, BM_N };   /* MO E2 LF MX GL: the modulations (the voice's opening, ENV2, the LFOs, the matrix and AGE, the glide); RT: the routed patch; AMP: ENV1 and the output; OH: a mark's own time (two marks with nothing between), taken off the others */
#ifdef FMX_BENCH
static uint32_t bn_m[3][BM_N], bn_n[3][BM_N], bn_t0[3];
static int bn_s[3];
static FMX_HOT2 __attribute__((noinline)) void bm_mark(int c, int k)   /* (one copy, in the pool: the fast RAM is full) */
{
    uint32_t t = FMX_FAR(plat_cycles)();
    if (k >= 0) { bn_m[c][k] += t - bn_t0[c]; bn_n[c][k]++; }
    bn_t0[c] = t;
}
#define BM_START(c) do { if (bn_s[c]) bm_mark(c, -1); } while (0)
#define BM(c, k) do { if (bn_s[c]) bm_mark(c, k); } while (0)
#else
#define BM_START(c) ((void)0)
#define BM(c, k) ((void)0)
#endif
/* tanh inline, as a Pade approximant (7, 6) held to +-1 (within 1e-4 of tanh everywhere, 1e-6 below 3): the saturations in
 * the filters and the shapers called the library's, an expf and a division, several times a sample and a voice */
static FMX_HOT2 __attribute__((noinline)) float tanh_i(float x)   /* (one copy, in the pool: inlined at every use it did not fit) */
{
    float z = x * x, y;
    if (z > 24.72f) return FGT0(x) ? 1.0f : -1.0f;   /* (|x| > 4.97, where the approximant reaches 1) */
    y = x * (135135.0f + z * (17325.0f + z * (378.0f + z))) / (135135.0f + z * (62370.0f + z * (3150.0f + 28.0f * z)));
    return y > 1.0f ? 1.0f : y < -1.0f ? -1.0f : y;
}
/* the same, inline: for the few places where a call a sample is a share worth the room (each copy about 100 B) */
static inline __attribute__((always_inline)) float tanh_a(float x)
{
    float z = x * x, y;
    if (z > 24.72f) return FGT0(x) ? 1.0f : -1.0f;
    y = x * (135135.0f + z * (17325.0f + z * (378.0f + z))) / (135135.0f + z * (62370.0f + z * (3150.0f + 28.0f * z)));
    return y > 1.0f ? 1.0f : y < -1.0f ? -1.0f : y;
}
#undef tanhf
#define tanhf tanh_i
typedef unsigned __attribute__((may_alias)) wa_u;     /* words that may stand for any type (else, with strict aliasing, the
                                                          compiler may drop the stores to a float struct about to be copied) */
static inline __attribute__((always_inline)) void wcpy(void *d, const void *s, unsigned n)
{   /* (volatile: the compiler must not turn the loop back into a call to memcpy) */
    volatile wa_u *a = (volatile wa_u *)d; const volatile wa_u *b = (const volatile wa_u *)s; unsigned i;
    for (i = 0; i < n / 4u; i++) a[i] = b[i];
}
static inline __attribute__((always_inline)) void wzero(void *d, unsigned n)
{
    volatile unsigned char *a = (volatile unsigned char *)d; unsigned i;
    for (i = 0; i < n; i++) a[i] = 0;
}
#define wzero_m(d, c, n) wzero((d), (n))           /* (memset to 0, in RAM code) */
static inline __attribute__((always_inline)) int wneq(const void *x, const void *y, unsigned n)
{
    const volatile wa_u *a = (const volatile wa_u *)x, *b = (const volatile wa_u *)y; unsigned i;
    for (i = 0; i < n / 4u; i++) if (a[i] != b[i]) return 1;
    return 0;
}
#define NDEC 3
#define TWO_PI 6.28318530718f
#define PI_F 3.14159265359f

enum { W_SAW, W_PULSE, W_TRI, W_SINE };
enum { D_OFF, D_SOFT, D_HARD, D_TUBE, D_FOLD, D_FUZZ, D_RECT, D_CRUSH, D_CHEB };   /* SFOLD dropped */
enum { N_WHITE, N_PINK, N_BROWN, N_BRIGHT };
enum { F_OFF, F_303, F_SVF, F_COMB };
enum { CM_FB, CM_FBNEG, CM_FF, CM_FFNEG };
enum { FM_LP, FM_BP, FM_HP, FM_NOTCH, FM_DNOTCH, FM_SCREAM };
enum { DP_PRE, DP_POST, DP_MID };   /* the distortion: at filter 1's input, at the output, at filter 2's input */
enum { RT_SERIAL, RT_PARALLEL };
/* one filter slot's settings (the same names as filter 1's fields in patch_t, without the f) */
typedef struct { int type, mode, slope, cmode; float width, spread, ratio, lev2, damp, cut, res, envmod, decay, drive, hp, hpr, ring; } filt_p;

static int g_blep = 1;                         /* 0: naive oscillators, to compare the aliasing */

/* ------------------------------------------------------------------ LFOs --- */
/* Two LFOs per voice. The shape waves are a cyclic list of up to 8 points (x 0..1 along the cycle, y -1..1), each with
 * the curve of the segment that leaves it (as in the envelopes) or a SMOOTH flag (a half cosine: two smooth points a
 * half cycle apart make an exact sine). Two points at the same x make a jump. SINE, TRIANGLE, SQUARE, SAW and IMPULSE
 * are presets of that list, and every point can be moved, added or taken away (CUSTOM); S&H (a new random value each
 * cycle; SLOPE 0 to 1 turns the step into a glide that takes that much of the cycle) and RANDOM (random values joined
 * smoothly) are not drawn. RATE in Hz (0.01 to 20 000: at audio rate an LFO is a
 * modulation oscillator) or synced to the tempo, 4 bars to 1/96, straight, dotted or triplet. UNIPOLAR maps -1..1 to 0..1.
 * RETRIG: each note starts the LFO at PHASE; off, it runs free (all voices on one clock). ENVELOPE mode: one cycle from
 * the note on, then it holds where the cycle ends. FADE: from the note on the LFO's depth falls to zero over FADE seconds
 * (or a synced length); 0 is off. Every output goes through a 0.7 ms slew (shorter at high rates), so a jump does not click. */
#define LFO_NP 8
enum { LW_SINE, LW_TRI, LW_SQUARE, LW_SAW, LW_IMPULSE, LW_SH, LW_RANDOM, LW_CUSTOM };
enum { LD_STRAIGHT, LD_DOTTED, LD_TRIPLET };
typedef struct { float x, y, c; int smooth; } lpt_t;
typedef struct {
    int wave, np; lpt_t pt[LFO_NP];
    float rate; int sync, div, divmod;
    int bipolar, retrig, envmode; float phase;
    float slope;                                      /* S&H only: 0 a hard step, up to 1 a glide that takes the whole cycle */
    float fade; int fadesync, fadediv, fademod;
} lfo_p;
#define NDIV 10
static const float DIVS[NDIV] = {4.0f, 2.0f, 1.0f, 0.5f, 0.25f, 0.125f, 1.0f / 16.0f, 1.0f / 32.0f, 1.0f / 64.0f, 1.0f / 96.0f};   /* in bars of 4/4 */
static const char *DIVN[NDIV] = {"4 bars", "2 bars", "1 bar", "1/2", "1/4", "1/8", "1/16", "1/32", "1/64", "1/96"};
static float g_bpm = 120.0f;
static double g_time = 0.0;
static float g_lfomul = 1.0f;                        /* the chaos oscillator's hold on every LFO's speed (legacy route) */
static float g_lfomv = 1.0f;                         /* the matrix's, for the LFO being stepped */                          /* seconds since the start of the render: the free-running LFOs' clock */

/* ---- granular engine, core ----
 * A sample (mono, 32 kHz, with a known root note) is played back as many short overlapping grains. Each grain reads
 * a piece of the sample at a rate that follows the key (so the engine is tuned across the keyboard), under a window.
 * Per voice: POS where in the sample the reading starts (0..1) and SCAN how fast that point moves (1 = real time,
 * 0 = frozen, 0.1 = ten times slower: time stretch without changing pitch), SIZE the length of a grain, OVERLAP how many
 * grains sound at once on average (the grain rate follows from the two), SPRAY a random offset of the reading
 * point in ms, JITTER random timing of the grains (0 regular, 1 very irregular), PITCHR a random detune per grain in
 * cents, REV the chance of a grain being played backwards, SHAPE the window (0 Hann, 1 nearly rectangular with short
 * fades), and an envelope with attack and release for the note. Four voices, 24 grains each at most. */
#define GRN 24
#define GSR 32000.0f
typedef struct { float *d; int n; float root; const short *pcm; float sr; } gsample_t;
/* root: MIDI note of the sample's pitch. The samples are floats (d) or, on the instrument, 16-bit in the flash (pcm);
 * sr: their rate (0: GSR) */
static inline __attribute__((always_inline)) float gsr(const gsample_t *s) { return FGT0(s->sr) ? s->sr : GSR; }
typedef struct { float pos, size, overlap, spray, jitter, scan, pitchr, rev, shape, att, rel, gain;
                 filt_p gf1, gf2; int groute; float gbal;          /* the granular engine's own filters: see gran_filter */
                 int gdist; float gdrive, gmix, gdchar; int goversample, gdistpos;   /* and its distortion */
                 int ginv;                                         /* filter 2 first */
                 float posmod; } gran_p;   /* what the matrix adds to the reading point (a fraction of the sample) */

/* ------------------------------------------------------- modulation matrix --- */
/* Nine sources, each with four slots (a destination and an amount from -1 to 1). The sources: ENV1 (the amplifier's envelope,
 * as it was one sample before), ENV2, LFO1, LFO2, VELOCITY (0..1), KEY (the note against C4, one octave = 1/4: an
 * amount of 1 on PITCH adds a semitone per semitone, -1 makes every key play C4; 0.5 on a cutoff makes it follow the keyboard
 * one to one), AFTERTOUCH and MOD WHEEL (0..1, for the whole synth), RANDOM (a new value in -1..1 at every note). An amount of 1
 * moves a destination by its whole span (see MSPAN), except AMP: there the gain follows the source seen as 0..1 (1 - AMOUNT +
 * AMOUNT x source: at 1 the level is the source, at 0.5 it swings between half and full). Destinations that belong
 * to the modulation itself (the LFOs' rates, the envelopes' times, the sustains) take the sum from one sample before, so a
 * source may modulate another, or itself, without a loop. Both engines share the matrix; what does not exist in the engine
 * being played is ignored. The chaos oscillator is not a source: it is AGE, a control of its own (see chaos_eff). */
enum { MS_ENV1, MS_ENV2, MS_LFO1, MS_LFO2, MS_VEL, MS_KEY, MS_AT, MS_MW, MS_RND, MS_M1, MS_M2, MS_M3, MS_M4, NMS };   /* M1..M4: the four MACRO knobs (0..1, saved with the sound) */
enum { MD_NONE, MD_PITCH, MD_PITCH1, MD_PITCH2, MD_PW1, MD_PW2, MD_WAVE, MD_LVL1, MD_LVL2, MD_NOISE,
       MD_FM, MD_AM, MD_RM, MD_XM12, MD_XM21, MD_DETUNE,
       MD_CUT, MD_CUT1, MD_CUT2, MD_RES1, MD_RES2, MD_FBAL, MD_DRIVE, MD_DMIX, MD_AMP,
       MD_LFO1RATE, MD_LFO2RATE, MD_ENV1TIME, MD_ENV2TIME, MD_SUS,
       MD_GPOS, MD_GSCAN, MD_GSIZE, MD_GDENS, MD_GSPRAY, MD_GJITTER, MD_GPRND, MD_GREV,
       MD_F1A, MD_F1B, MD_F1MIX, MD_F2A, MD_F2B, MD_F2MIX, MD_EQLO, MD_EQMID, MD_EQHI, MD_CLIPDRV, NMD };
#define NFXD (NMD - MD_F1A)                     /* the effects' destinations (see fx_mod): global, moved by the newest voice */
/* what an amount of 1 does: semitones; pulse width; level; FM cycles; cents; octaves of cutoff; drive as 2^(5 x); gain 1 + x;
 * (AMP: see above); octaves of rate; envelope times as 2^(4 x); sustain; grain position (a whole sample), scan speed, size and density as
 * 2^(3 x), spray in ms, jitter, pitch random in cents, the chance of backwards grains */
static const float MSPAN[NMD] = {0, 48, 48, 48, 0.45f, 0.45f, 1, 1, 1, 1, 2, 1, 1, 1, 1, 50, 8, 8, 8, 1, 1, 1, 1, 1, 1,
                                 8, 8, 1, 1, 1, 1, 2, 1, 1, 500, 1, 100, 1,
                                 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};   /* (the effects': fractions, worked out in fx_mod) */
typedef struct { int dest; float amt; } mslot_t;
enum { ENG_SUB, ENG_GRAN };

typedef struct {
    int wf1; float pw1; int uni; float detune;               /* detune: cents of the outermost unison voice */
    float ph1, phr1, ph2, phr2;                               /* PHASE (start, 0..1 of a cycle) and PHASE RND (0 every note starts there, 1 free: anywhere) of osc 1 and osc 2 */
    int wf2; float pw2; float semi2, fine2; int o2ratio, rat2;   /* o2ratio 1: osc 2 at the note times RATIOS[rat2] (fine2 still detunes, in cents), semi2 ignored */
    float lvl1, lvl2, noise; int noisetype;
    int sync; float fm, fmratio; int fmsrc, modwave; float am, rm;   /* fm: phase modulation depth in cycles; fmsrc 0 the separate sine, 1 osc 2; modwave 0 osc 2's sine, 1 its waveform */
    float fmkeep;                                             /* FM KEEP 0..1: puts back the fundamental that the FM takes away */
    int modmode;                                              /* the interface's 2 > 1 MOD: 0 FM, 1 AM, 2 RM, one at a time (the engine reads fm, am, rm) */
    float xm12, xm21; int xsrc; int osc_os;                   /* cross modulation depths (cycles), source, oversampling */
    int dist; float drive, mix; int oversample; int distpos;
    int ftype; int fmode, fslope; float fwidth, fspread, fratio, flev2; float dchar, pre_d; int fcmode; float fdamp; float fring; float fcut, fres, fenvmod, fdecay, fdrive, fhp, fhpr, accamt;
    filt_p f2;                                                /* filter 2: its own type and settings */
    int route; float bal1, bal2, baln;                        /* SERIAL or PARALLEL; how much of osc 1, osc 2 and the noise goes to filter 2 (0 all to 1, 1 all to 2) */
    int finv;                                                 /* the filters' order: 0 filter 1 first, 1 filter 2 first */
    int mono, legato; float glide;                            /* MONO/POLY; LEGATO (mono: a note played over a held one does not restart the envelopes); GLIDE: seconds to cover 95 % of the way, 0 off */
    float slide;                                              /* a pattern's own slide flag (303 style): its glide time; for the sequencer later */
    float a, d, s, r;                                         /* ENV1 (the amplifier): seconds, sustain 0..1 */
    float ca1, cd1, cr1; int loop1;                           /* ENV1 curves of A, D, R (-1..1) and loop (ELOOP_*) */
    float a2, d2, s2, r2, ca2, cd2, cr2; int loop2;           /* ENV2, free */
    lfo_p lfo[2];
    mslot_t mx[NMS][4];                                       /* the modulation matrix */
    float at, mw;                                             /* aftertouch and mod wheel, 0..1 */
    float macro[4];                                           /* MACRO 1..4, 0..1: matrix sources like the mod wheel, but part of the sound */
    int engine; const gsample_t *gsmp; gran_p gr;             /* ENG_SUB (the oscillators) or ENG_GRAN (grains of gsmp, set by gr) */
    float age;                                                /* AGE 0..1: the chaos oscillator as one control (see chaos_eff) */
    int ch_mode; float ch_slope;                              /* its character, CH_FLOW or CH_STEPS, and SLOPE for the steps */
    float ch_rate, ch_chaos;                                  /* internal: the chaos's rate and CHAOS when AGE is 0, for its own tests only */
    float wfold;                                              /* the fold of the oscillator section, set by the chaos oscillator's waveform route */
    int fpost;                                                /* test29, POST FX: the filter slot that runs after the effects (FP_F1, FP_F2; FP_OFF: none) */
} patch_t;
/* POST FX (test29): one of the two filters (the granular engine's too) leaves the voices and runs once, in stereo, after the
 * two effects (chain_proc), on what every voice plays together. The voices pass that slot's input straight through and leave
 * its settings, as their routes make them, in pf; the chain's copy follows the newest sounding voice's (as the matrix on the
 * effects does, fx_mod), its cutoff on a straight line over the block, and its own cutoff envelope starts again with each new
 * newest note: one filter played paraphonically. Off: the voices filter as always (bit for bit). */
enum { FP_OFF, FP_F1, FP_F2 };
static const filt_p FP_NONE = {F_OFF};                    /* the slot that went after the effects, as the voices see it */

static void lfo_preset(lfo_p *l, int wave)
{
    static const lpt_t sine[2] = {{0.25f, 1.0f, 0.0f, 1}, {0.75f, -1.0f, 0.0f, 1}};
    static const lpt_t tri[2] = {{0.25f, 1.0f, 0.0f, 0}, {0.75f, -1.0f, 0.0f, 0}};
    static const lpt_t sq[4] = {{0.0f, 1.0f, 0.0f, 0}, {0.5f, 1.0f, 0.0f, 0}, {0.5f, -1.0f, 0.0f, 0}, {1.0f, -1.0f, 0.0f, 0}};
    static const lpt_t saw[2] = {{0.0f, -1.0f, 0.0f, 0}, {1.0f, 1.0f, 0.0f, 0}};
    static const lpt_t imp[3] = {{0.0f, 1.0f, -0.9f, 0}, {0.12f, -1.0f, 0.0f, 0}, {1.0f, -1.0f, 0.0f, 0}};   /* a spike that falls fast */
    const lpt_t *src = NULL; int n = 0;
    l->wave = wave;
    switch (wave) {
    case LW_SINE: src = sine; n = 2; break;
    case LW_TRI: src = tri; n = 2; break;
    case LW_SQUARE: src = sq; n = 4; break;
    case LW_SAW: src = saw; n = 2; break;
    case LW_IMPULSE: src = imp; n = 3; break;
    default: return;                                  /* S&H, RANDOM: no points; CUSTOM keeps what is there */
    }
    memcpy(l->pt, src, (size_t)n * sizeof(lpt_t)); l->np = n;
}

static void lfo_default(lfo_p *l)
{
    memset(l, 0, sizeof *l);
    lfo_preset(l, LW_SINE);
    l->rate = 1.0f; l->bipolar = 1; l->retrig = 1; l->div = 4;
}


/* a route into the first free slot of a source, the amount in the destination's own units (semitones, octaves, FM cycles...; for AMP the depth) */
static void mx_route(patch_t *P, int src, int dest, float units)
{
    int j;
    for (j = 0; j < 4; j++) if (P->mx[src][j].dest == MD_NONE) { P->mx[src][j].dest = dest; P->mx[src][j].amt = dest == MD_AMP ? units : units / MSPAN[dest]; return; }
}

static void patch_default(patch_t *p)
{
    memset(p, 0, sizeof *p);
    p->wf1 = W_SAW; p->pw1 = 0.5f; p->uni = 1; p->detune = 0.0f;
    p->wf2 = W_SAW; p->pw2 = 0.5f; p->rat2 = 5;          /* ratio 1 */
    p->lvl1 = 1.0f; p->fmratio = 1.0f; p->osc_os = 1;
    p->dist = D_OFF; p->drive = 1.0f; p->mix = 1.0f;
    p->ftype = F_OFF; p->fmode = FM_LP; p->fslope = 24; p->fwidth = 2.0f; p->fspread = 2.0f; p->fratio = 0.42f; p->fcmode = CM_FB; p->fdamp = 8000.0f; p->flev2 = 0.4f; p->dchar = 0.5f; p->fcut = 1000.0f; p->fres = 0.5f; p->fenvmod = 0.5f; p->fdecay = 0.3f;
    p->fdrive = 1.0f; p->fhp = 120.0f; p->fhpr = 0.08f; p->accamt = 0.7f; p->slide = 0.06f; p->fring = 0.35f;   /* RING 0.35: the scream's tail follows the note */
    p->a = 0.005f; p->d = 0.2f; p->s = 0.8f; p->r = 0.2f;
    p->ca1 = 0.0f; p->cd1 = -0.8f; p->cr1 = -0.8f;
    p->f2.type = F_OFF; p->f2.mode = FM_LP; p->f2.slope = 24; p->f2.width = 2.0f; p->f2.spread = 2.0f; p->f2.ratio = 0.42f; p->f2.cmode = CM_FB; p->f2.damp = 8000.0f;
    p->f2.lev2 = 0.4f; p->f2.cut = 1000.0f; p->f2.res = 0.5f; p->f2.envmod = 0.0f; p->f2.decay = 0.3f; p->f2.drive = 1.0f; p->f2.hp = 120.0f; p->f2.hpr = 0.08f; p->f2.ring = 0.35f;            /* a straight attack, decay and release that start fast and slow down */
    p->a2 = 0.005f; p->d2 = 0.3f; p->s2 = 0.0f; p->r2 = 0.2f; p->ca2 = 0.0f; p->cd2 = -0.8f; p->cr2 = -0.8f;
    lfo_default(&p->lfo[0]); lfo_default(&p->lfo[1]);
    p->ch_rate = 0.5f; p->ch_chaos = 0.7f;
}

/* ------------------------------------------------------------ helpers --- */
static uint32_t rng_state = 2463534242u;
static inline __attribute__((always_inline)) float rnd01(void)
{
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
    return (float)(rng_state >> 8) * (1.0f / 16777216.0f);
}
/* floorf for the oscillators' phases (|x| far below 2^31): the same value, inline. A libm call on the PC, and the
 * oscillator took seven or more a sample (with emit_crossings' two each call) */
static inline __attribute__((always_inline)) float ffl(float x)
{   /* the nearest whole number (adding 1.5 2^23 rounds the fraction away), less 1 when that is above x: the sign of x - r
     * as 1.0f or 0.0f straight from the bits. No compare and no conversion (each some 15 cycles on the FM-1); exact below 2^22 */
    float r = (x + 12582912.0f) - 12582912.0f;
    return r - bitsf((fbits(x - r) >> 31) * 0x3F800000u);
}
static inline __attribute__((always_inline)) float mtof(float n) { return 440.0f * exp2f((n - 69.0f) / 12.0f); }

static inline __attribute__((always_inline)) float wv(int wf, float p, float pw)      /* the naive wave at phase p in [0,1) */
{
    switch (wf) {
    case W_SAW:   return 2.0f * p - 1.0f;
    case W_PULSE: return p < pw ? 1.0f : -1.0f;
    case W_TRI:   return 1.0f - 4.0f * fabsf(p - 0.5f);
    default:      return sinf(TWO_PI * p);
    }
}

/* One-sample-late band-limiting. A step of size J that happened `since` samples before the current sample
 * (0..1) corrects the current sample by -J/2 (1-since)^2 and the one before it by +J/2 since^2. */
typedef struct { float prev, cur; } bl_t;
static inline __attribute__((always_inline)) void bl_step(bl_t *b, float J, float since)
{
    if (!g_blep) return;
    b->prev += 0.5f * J * since * since;
    b->cur -= 0.5f * J * (1.0f - since) * (1.0f - since);
}
static inline __attribute__((always_inline)) float bl_out(bl_t *b, float x)
{
    float o = b->prev;
    b->prev = b->cur + x;
    b->cur = 0.0f;
    return o;
}

/* The steps a wave makes while its read phase goes from q0 to q1 over the part [t0,t1] of this sample
 * (q is not wrapped: it can cross several integers, and go backwards when the modulation is deep). */
static FMX_HOT void emit_crossings(bl_t *b, int wf, float pw, float q0, float q1, float t0, float t1)
{
    int ne = wf == W_SAW ? 1 : wf == W_PULSE ? 2 : 0, e;
    for (e = 0; e < ne; e++) {
        float off = e ? pw : 0.0f;
        float jup = wf == W_SAW ? -2.0f : (e ? -2.0f : 2.0f);   /* a saw falls at the wrap; a pulse rises there, falls at pw */
        float qa = q0 - off, qb = q1 - off;
        int fa = (int)ffl(qa), fb = (int)ffl(qb), k;
        if (fa == fb) continue;
        if (qb > qa) {
            for (k = fa + 1; k <= fb; k++) {
                float s = ((float)k - qa) / (qb - qa);
                bl_step(b, jup, 1.0f - (t0 + s * (t1 - t0)));
            }
        } else {
            for (k = fa; k > fb; k--) {
                float s = (qa - (float)k) / (qa - qb);
                bl_step(b, -jup, 1.0f - (t0 + s * (t1 - t0)));
            }
        }
    }
}

/* does the phase cross a step of the wave between q0 and q1? (the test emit_crossings starts with, inline: most samples
 * cross none, and the call was then for nothing) */
static inline __attribute__((always_inline)) int has_cross(int wf, float pw, float q0, float q1)
{
    /* (test26b: the whole numbers compared as floats, the same answer: a conversion to int is some 15 cycles on the FM-1) */
    if (wf == W_SAW) return ffl(q0) != ffl(q1);
    if (wf == W_PULSE) return ffl(q0) != ffl(q1) || ffl(q0 - pw) != ffl(q1 - pw);
    return 0;
}
#define EMIT_CROSSINGS(b, wf, pw, q0, q1, t0, t1) do { if (UNLIKELY(has_cross(wf, pw, q0, q1))) emit_crossings(b, wf, pw, q0, q1, t0, t1); } while (0)

/* ---------------------------------------------------------- distortion --- */
static FMX_HOT2 float fold(float u)                      /* triangle fold: 0 at 0, +-1 at +-1, folds back beyond */
{
    float x = 0.25f * u + 0.25f;
    x -= floorf(x);
    return 1.0f - 4.0f * fabsf(x - 0.5f);
}

/* THE OVERSAMPLING's half-band filters, one per 2x level (fmx_halfband.h, tools/fmx/gen_halfband.py): equiripple, 59 taps
 * at level 0 (the step next to the base rate: flat to 19 kHz, -72 dB from 25.1 kHz), 19 and 11 taps above it, where only
 * the audio band has to be kept and what is rejected lies far off. (Before: a 127-tap Blackman half-band at every level.)
 * Polyphase: of a half-band's taps only the even ones and the centre (1/2) are not zero, and the zeros a 2x upsampler
 * stuffs in meet the even taps only; by symmetry a step costs half the even taps in multiplies. The history is kept
 * twice over (x[p..p+31] is always contiguous): no shifting. */
typedef struct { int nh; const float *he; } hbd_t;  /* nh: the even taps (half the length plus a half) */
#include "fmx_halfband.h"
typedef struct { float x[64]; float a[16]; int p, q; } hb_t;   /* (up to 63 taps) */
static inline __attribute__((always_inline)) float hb_even(hb_t *h, const hbd_t *d, float in)
{   /* pushes in, returns the even taps' sum over the history */
    const float *x, *he = d->he;
    float s = 0.0f;
    int m, nh = d->nh;
    h->p = (h->p + 31) & 31;
    h->x[h->p] = h->x[h->p + 32] = in;
    x = h->x + h->p;
    {   /* four sums side by side: one sum waits on the adder's latency at every step; four keep it busy (the
         * filters' taps come in pairs of pairs: nh / 2 is 15, 5 or 3, so the last one or three go alone) */
        float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
        const float *y = x + nh - 1;
        int h2 = nh / 2;
        if (nh == 30) {                               /* level 0 (the one every voice runs): its 15 pairs unrolled, the taps' places fixed */
            const float *z = x + 29;
            s0 = he[0] * (x[0] + z[0]) + he[4] * (x[4] + z[-4]) + he[8] * (x[8] + z[-8]) + he[12] * (x[12] + z[-12]);
            s1 = he[1] * (x[1] + z[-1]) + he[5] * (x[5] + z[-5]) + he[9] * (x[9] + z[-9]) + he[13] * (x[13] + z[-13]);
            s2 = he[2] * (x[2] + z[-2]) + he[6] * (x[6] + z[-6]) + he[10] * (x[10] + z[-10]) + he[14] * (x[14] + z[-14]);
            s3 = he[3] * (x[3] + z[-3]) + he[7] * (x[7] + z[-7]) + he[11] * (x[11] + z[-11]);
            return (s0 + s1) + (s2 + s3);
        }
        for (m = 0; m + 4 <= h2; m += 4) {
            s0 += he[m] * (x[m] + y[-m]);
            s1 += he[m + 1] * (x[m + 1] + y[-m - 1]);
            s2 += he[m + 2] * (x[m + 2] + y[-m - 2]);
            s3 += he[m + 3] * (x[m + 3] + y[-m - 3]);
        }
        for (; m < h2; m++) s0 += he[m] * (x[m] + y[-m]);
        s = (s0 + s1) + (s2 + s3);
    }
    return s;
}
static inline __attribute__((always_inline)) void hb_up_i(hb_t *h, int lvl, float in, float *y0, float *y1)
{   /* 2x up: the two outputs of a zero-stuffed 2*in */
    const hbd_t *d = &HBD[lvl];
    *y0 = 2.0f * hb_even(h, d, in);
    *y1 = h->x[h->p + (d->nh / 2 - 1)];              /* 2 x the centre (1/2), at its delay */
}
static inline __attribute__((always_inline)) float hb_dn_i(hb_t *h, int lvl, float a, float b)
{   /* 2x down: a then b in, one out */
    const hbd_t *d = &HBD[lvl];
    h->q = (h->q + 15) & 15;
    h->a[h->q] = a;
    return 0.5f * h->a[(h->q + d->nh / 2 - 1) & 15] + hb_even(h, d, b);
}
/* (as calls, for the oscillators' and the clipper's levels; the distortion's 2X has them inline: test18) */
static inline FMX_HOT2 void hb_up(hb_t *h, int lvl, float in, float *y0, float *y1) { hb_up_i(h, lvl, in, y0, y1); }
static FMX_HOT float hb_dn(hb_t *h, int lvl, float a, float b) { return hb_dn_i(h, lvl, a, b); }
static void diode_tab_init(void);
/* the unison's level, 1 / sqrt(n), as the division by sqrt(n) it always was: the square roots worked out once, by the same
 * sqrtf (on the FM-1 a sqrtf is three divisions, and osc_step took one every sample) */
static float g_sqn[NU + 1];
static void os_init(void) { int k; diode_tab_init(); for (k = 0; k <= NU; k++) g_sqn[k] = FMX_FAR(sqrtf)((float)k); }   /* (the RAM copy osc_step had inline, through a pointer: called from the flash) */
/* THE GUARD'S RELIEF (fmx_synth.c): when the processor cannot keep up, before a voice is cut (and with one voice left, when
 * none can be), the sound is made cheaper a step at a time, and given back when there is room: the distortions' 2X off,
 * the oscillators' oversampling down to 1X, fewer unison voices, fewer grains at once (g_grmax, with the granular engine). */
static int g_dos_off;                              /* the distortions run at the base rate (the 2X setting kept, and its latency) */
static int g_osc_cap = 8;                          /* the oscillators' oversampling at most */
static int g_uni_cap = 5;                          /* unison voices at most (NU) */
static int g_clip_cap = 4;                         /* the clipper's oversampling at most (its 1X keeps the antiderivative's smoothing) */
static int g_disp_cap = 32;                        /* the disperser's stages at most */
static int g_fx_off;                               /* the last resort: the two effect slots pass the dry sound (EQ and CLIP go on) */
/* ECO (the device's setting, GLOBAL -> MIDI; test 9): a lighter way to the same sounds, a little changed, for when the voices
 * and the effects do not fit: the modulations (both envelopes, the LFOs, the matrix) every ECR samples (the amplifier's
 * envelope on a ramp between, the rest held), the distortions at the base rate (no 2X), the reverb at half the rate (its
 * tail without what is over 10 kHz), the disperser on the middle only (what differs between the sides passes dry). Off:
 * the sound as it always was. */
static int g_eco, g_eco_req;                       /* (the UI sets g_eco_req; each render block takes it, both cores alike) */
#define ECR 4
/* test26, MOD CR: the modulations (ENV2, the LFOs, the matrix; ENV1, the amplifier, stays at every sample) every ECR samples for every sound, not only in ECO,
 * and the matrix's sums and the amplifier's gain on a straight line from one step to the next (ECO held them: a staircase).
 * A quarter of the modulations' cost, for a lag of ECR samples (0.09 ms). 0: every sample, as before test26 (bit for bit). */
#ifndef FMX_MCR_DEF
#define FMX_MCR_DEF 1
#endif
static int g_mcr = FMX_MCR_DEF;
#define MCTL (g_eco | g_mcr)
static const float MCR_RCP[ECR] = {1.0f, 0.5f, 1.0f / 3.0f, 0.25f};   /* 1 / the samples to the next step, this one included */
#define LFOM ((float)(MCTL ? ECR : 1))
/* an LFO under LSLOW Hz (40) a route reads: its shape worked out every LSTEP (8) samples and a straight line between (an LFO
 * step costs some 500 cycles on the FM-1); the line strays from the shape by less than 1/1000 of its depth below 40 Hz */
#define LSTEP 8.0f
#define LSLOW 40.0f                /* the samples an LFO step stands for (only the voices step them) */
static inline __attribute__((always_inline)) void hb_push(hb_t *h, float in) { h->p = (h->p + 31) & 31; h->x[h->p] = h->x[h->p + 32] = in; }
typedef struct {
    hb_t u, d;
    float dry[32]; int dw;                         /* the dry signal, delayed by the oversampling's latency (29 samples) for MIX */
    float wet[32];                                 /* (the guard's 2X off: the result at the base rate, delayed as long, so the latency stays) */
    float dcx, dcy;                                /* the rectifier's output high-pass */
    float x1[3], y1[3];                            /* two DC blockers inside the stateful distortions */
    float lp, hv, hv2, fn1, fn2, fz[8];                        /* op-amp bandwidth state, the diode pair's last solution, the fuzz's two noise states */
    float hold; int cnt;                           /* the crusher's held sample and its counter */
    int ckd; float ckg, ckch, ckfs, ck[12];        /* the shaper's coefficients (shape_coef) for this type, drive, character and rate */
} os_t;

/* A one-pole DC blocker at about 15 Hz, for the stages that make a DC offset. */
static FMX_HOT2 float dcblock(os_t *os, int k, float fsr, float x)
{
    float p = fsr > 60000.0f ? 1.0f - TWO_PI * 15.0f / (2.0f * FS) : 1.0f - TWO_PI * 15.0f / FS, y = x - os->x1[k] + p * os->y1[k];   /* (the two rates it runs at: no division a sample) */
    os->x1[k] = x; os->y1[k] = y;
    return y;
}

/* One triode stage: a grid that clamps softly once it conducts, a plate current that follows the 3/2 power law and
 * cuts off below the bias, inverted, scaled to unit gain for small signals. s0 is the bias (how far above cutoff
 * the grid sits): low = cold, the cutoff side clips and the 2nd harmonic is strong; high = hot, the grid side clips. */
static __attribute__((unused)) float triode(float v, float s0)   /* (the reference: the shapers use triode_k) */
{
    float vg = FGT0(v) ? 0.6f * tanhf(v * (1.0f / 0.6f)) : v;
    float a = vg + s0, ip = FGT0(a) ? a * sqrtf(a) : 0.0f;
    float ip0 = s0 * sqrtf(s0), gain = 1.5f * sqrtf(s0);
    return -(ip - ip0) / gain;
}

/* A pair of silicon diodes to ground behind a resistor, solved for the output voltage (Newton, from the last
 * solution): linear for small signals, then it holds at about 0.6 V with a knee as soft as a real diode's.
 * The curve has no memory, so the firmware can read it from a table. */
static __attribute__((unused)) float diode_pair(float *hv, float vin)   /* (the reference: the shapers use diode_lut) */
{
    const float R = 1000.0f, Is = 2.5e-9f, vt = 0.0494f;
    float v = *hv;
    int i;
    for (i = 0; i < 5; i++) {
        float e = expf(v / vt), f = (vin - v) / R - Is * (e - 1.0f / e), df = -1.0f / R - Is * (e + 1.0f / e) / vt, st = -f / df;
        if (st > 0.15f) st = 0.15f; else if (st < -0.15f) st = -0.15f;
        v += st;
        if (v > 1.0f) v = 1.0f; else if (v < -1.0f) v = -1.0f;
    }
    *hv = v;
    return v;
}

/* THE DIODE PAIR FROM A TABLE (what the shapers use): the curve diode_pair solves, worked out once (bisection, to float
 * precision) at DT_N + 1 points over 0..DT_X volts, read with linear interpolation (within 2.5e-5 of the exact solution,
 * under -85 dB); odd, so the negative side is the positive mirrored; past DT_X the diode's own law, (vin - v) / R = Is e^(v/vt),
 * from the table's last value (within 6e-5). Newton from the last solution cost five expf and ten divisions a call: two calls
 * a sample in HARD and FUZZ, twice that with the oversampling, a quarter of a core for one voice. The table also gives the
 * exact solution where Newton, with its step limit, lagged a fast edge by a sample. */
#define DT_N 1024
#define DT_X 8.0f
#ifdef FMX_RAMBSS
static float g_dtab[DT_N + 2] FMX_RAMBSS;          /* (4 KB: in the main RAM on the FM-1, outside the pool) */
#else
static float g_dtab[DT_N + 2];
#endif
static volatile int g_dtab_ok;
static void diode_tab_init(void)
{
    const float R = 1000.0f, Is = 2.5e-9f, vt = 0.0494f;
    int i, it;
    if (g_dtab_ok) return;
    for (i = 0; i <= DT_N + 1; i++) {
        float vin = DT_X * (float)i / (float)DT_N, lo = 0.0f, hi = vin < 1.0f ? vin : 1.0f;
        for (it = 0; it < 32; it++) {                 /* f(v) = (vin - v) / R - 2 Is sinh(v / vt) falls with v: its root */
            float m = 0.5f * (lo + hi), e = FMX_FAR(expf)(m / vt);   /* (from the flash: the RAM expf through a pointer) */
            if ((vin - m) / R - Is * (e - 1.0f / e) > 0.0f) lo = m; else hi = m;
        }
        g_dtab[i] = 0.5f * (lo + hi);
    }
    g_dtab_ok = 1;
}
static inline FMX_HOT2 float diode_lut(float vin)
{
    float a = fabsf(vin), u, y;
    int i;
    if (!g_dtab_ok) FMX_FAR(diode_tab_init)();       /* (os_init does it at the start; this only for a caller that did not) */
    if (a < DT_X) {
        u = a * ((float)DT_N / DT_X); i = (int)u; u -= (float)i;
        y = g_dtab[i] + u * (g_dtab[i + 1] - g_dtab[i]);
    } else {                                          /* (also a NaN: no table index from it) */
        y = 0.0494f * logf((a - g_dtab[DT_N]) * (1.0f / (1000.0f * 2.5e-9f)));
        if (y > 1.0f) y = 1.0f;                       /* (the Newton's own limit) */
    }
    return vin < 0.0f ? -y : y;
}

/* triode() with what depends on the bias alone worked out beforehand (shape_coef): ip0 = s0^1.5, ig = 1 / (1.5 sqrt(s0)) */
static inline __attribute__((always_inline)) float sqrt_i(float a)   /* a > 0: by the inverse square root, three Newton steps (to float's precision), not the library's call */
{
    union { float f; uint32_t i; } u;
    float r;
    u.f = a; u.i = 0x5f375a86u - (u.i >> 1); r = u.f;
    r *= 1.5f - 0.5f * a * r * r; r *= 1.5f - 0.5f * a * r * r; r *= 1.5f - 0.5f * a * r * r;
    return a * r;
}
static inline FMX_HOT2 float triode_k(float v, float s0, float ip0, float ig)
{
    float vg = FGT0(v) ? 0.6f * tanhf(v * (1.0f / 0.6f)) : v;
    float a = vg + s0, ip = a > 1e-30f ? a * sqrt_i(a) : 0.0f;
    return -(ip - ip0) * ig;
}

/* Chebyshev polynomial of order n of t in [-1, 1], by recurrence. */
static __attribute__((unused)) float cheb_t(int n, float t)
{
    float a = 1.0f, b = t, c;
    int i;
    if (n == 0) return 1.0f;
    for (i = 2; i <= n; i++) { c = 2.0f * t * b - a; a = b; b = c; }
    return b;
}

/* A one-pole low-pass. */
static __attribute__((unused)) float lp1(float *st, float fc, float fsr, float x)   /* (the shapers use lpk, the coefficient worked out beforehand) */
{
    *st += (1.0f - expf(-TWO_PI * fc / fsr)) * (x - *st);
    return *st;
}

/* lp1 with its coefficient (1 - e^(-2 pi fc / fsr)) given */
static inline __attribute__((always_inline)) float lpk(float *st, float a, float x) { *st += a * (x - *st); return *st; }

/* THE SHAPERS' COEFFICIENTS: everything in a shaper that depends only on its type, the drive, the character and the rate
 * (the low-passes' coefficients, the powers of the drive, the triodes' bias terms, CHEB's weights, the crusher's steps),
 * worked out when one of those changes rather than every sample: the patch moves them once a block (or a sample, with the
 * matrix on DRIVE: then it costs what it did). The sound is the same, to the float rounding. */
#ifndef FOLD_BIAS
#define FOLD_BIAS 0.5f                                  /* FOLD: the bias into the first fold at CHAR 1 */
#endif
static FMX_HOT2 void shape_coef(os_t *os, const patch_t *P, float fsr)
{
    float g = P->drive, ch = P->dchar, *c = os->ck;
    int k, n;
    os->ckd = P->dist; os->ckg = g; os->ckch = ch; os->ckfs = fsr;
    switch (P->dist) {
    case D_HARD: {
        float G = 1.0f + (g - 1.0f) * 8.0f, fc = 250000.0f / G > 0.45f * fsr ? 0.45f * fsr : 250000.0f / G, fr = (g - 1.0f) * (1.0f / 29.0f);
        c[0] = 1.0f - expf(-TWO_PI * fc / fsr);       /* the op-amp's bandwidth */
        c[1] = 1.0f - expf(-TWO_PI * 40.0f / fsr);    /* its lower gain below 40 Hz */
        c[2] = 1.0f - expf(-TWO_PI * 1200.0f / fsr);  /* the presence */
        c[3] = G; c[4] = 1.0f + 0.35f * (G - 1.0f); c[5] = 1.0f + (g - 1.0f) * 0.4f; c[6] = fr; c[7] = 0.45f * fr * fr;
        break;
    }
    case D_TUBE: {
        float s0 = 0.4f + 3.0f * ch;
        c[0] = 1.0f - expf(-TWO_PI * 400.0f / fsr);
        c[1] = 1.0f - expf(-TWO_PI * 1200.0f / fsr);
        c[2] = 1.3f * powf(g, 1.2f);
        for (k = 0; k < 3; k++) {                     /* the three stages' biases: s0, s0 + 1, s0 + 0.5 */
            float s = s0 + (k == 0 ? 0.0f : k == 1 ? 1.0f : 0.5f), r = sqrtf(s);
            c[3 + 3 * k] = s; c[4 + 3 * k] = s * r; c[5 + 3 * k] = 1.0f / (1.5f * r);
        }
        break;
    }
    case D_FUZZ: {
        float G1 = 1.0f + (g - 1.0f) * 3.0f, fc = 400000.0f / G1 > 0.45f * fsr ? 0.45f * fsr : 400000.0f / G1;
        c[0] = 1.0f - expf(-TWO_PI * fc / fsr);
        c[1] = 1.0f - expf(-TWO_PI * 450.0f / fsr);
        c[2] = 1.0f - expf(-TWO_PI * 1800.0f / fsr);
        c[3] = G1;
        break;
    }
    case D_FOLD: c[0] = 1.1f * powf(g, 0.9f); c[1] = 1.0f + 0.03f * g; c[2] = FOLD_BIAS * ch * fminf(1.0f, g - 1.0f); c[3] = fold(c[2]); break;
    case D_CHEB: {                                    /* the weights of the odd orders 1..17, normalised */
        float w = logf(g) * (1.0f / 3.4012f), centre = 1.0f + 14.0f * w, norm = 0.0f;
        for (n = 1; n <= 17; n += 2) { float d = ((float)n - centre) * 0.4f; c[n >> 1] = expf(-0.5f * d * d); norm += c[n >> 1]; }
        norm = 1.0f / norm;
        for (k = 0; k < 9; k++) c[k] *= norm;
        break;
    }
    case D_CRUSH: {
        float lg = logf(g) * (1.0f / 3.4012f);
        c[0] = exp2f(10.0f - 8.8f * lg - 1.0f);       /* the levels: bit depth falls from 10 to under 2 */
        c[1] = 1.0f + 1.5f * lg;                      /* up to 2.5 times: the signal reaches full scale */
        c[2] = (float)(1 + (int)(ch * ch * 40.0f));   /* samples held */
        break;
    }
    default: break;
    }
}

/* The shapers. G is the drive (1 to 30), CH the character control (0 to 1) of the ones that have one. fsr is the
 * rate the shaper runs at (the oversampled rate), because some of the stages have memory. */
static inline __attribute__((always_inline)) void shape_chk(os_t *os, const patch_t *P, float fsr)
{   /* the shaper's coefficients, anew when its type, CHARACTER or rate changed, or DRIVE by more than 0.4 % (the matrix on DRIVE
     * moves it every sample: the coefficients follow it by steps of 0.4 %, not a sample at a time) */
    float g = P->drive;
    if (P->dist != os->ckd || P->dchar != os->ckch || fsr != os->ckfs || fabsf(g - os->ckg) > 0.004f * os->ckg) shape_coef(os, P, fsr);
}
static FMX_HOT float shape(os_t *os, const patch_t *P, float x, float fsr)
{
    float g = P->drive, ch = P->dchar, u = g * x, *c = os->ck;
    shape_chk(os, P, fsr);
    switch (P->dist) {
    case D_SOFT: return tanhf(u);
    case D_HARD: {      /* After the ProCo RAT: an op-amp with the gain of the drive whose gain is lower below about 40 Hz (the highs
                         * of the note are driven harder than its fundamental) and a fixed gain-bandwidth product (a higher
                         * gain loses highs), rails at 4.5 V, two diodes to ground, then a second, lighter stage of the same
                         * kind, which sharpens the knee. It goes from clean through crunch to a flat-topped clip as the
                         * drive rises, instead of switching on. */
        /* (shape_coef: c[0] the bandwidth, c[1] 40 Hz, c[2] 1200 Hz; c[3] G, c[4] the gain below 40 Hz, c[5] the second stage's, c[6] fr, c[7] 0.45 fr^2) */
        float lo, w, y, env, bias;
        lo = lpk(&os->fz[0], c[1], x);
        os->lp += c[0] * (0.1f * (c[4] * lo + c[3] * (x - lo)) - os->lp);
        env = os->fz[3] += (fabsf(os->lp) > os->fz[3] ? 0.01f : 0.0005f) * (fabsf(os->lp) - os->fz[3]);
        bias = c[7] * env;                            /* an offset that follows the level of the signal: at the top of the range the first clip is
                                                       * lopsided, the wave turns into a narrow pulse whose width changes with the level of the note */
        w = 4.5f * tanhf((os->lp + bias) * (1.0f / 4.5f));
        y = dcblock(os, 0, fsr, diode_lut(w) * (1.0f / 0.6f));
        y = diode_lut(0.6f * c[5] * y) * (1.0f / 0.6f);
        return y + 2.0f * c[6] * (y - lpk(&os->fz[4], c[2], y));   /* presence: a treble lift after the clip that grows with the drive; a clipper
                                                                    * cannot get any taller than its rails, so the extra bite has to come after it */
    }
    case D_TUBE: {      /* Three triode-like stages with a DC blocker between them: a first, bright and asymmetric (even harmonics), a
                         * second that flips the asymmetry back and adds its own, and a last that clips both ways. CH is the
                         * bias, cold (0) to hot (1). */
        /* (shape_coef: c[0] 400 Hz, c[1] 1200 Hz, c[2] 1.3 g^1.2; c[3..5], c[6..8], c[9..11] each stage's bias, bias^1.5, 1 / gain) */
        float y, xb = x + 0.8f * (x - lpk(&os->fz[0], c[0], x));
        y = triode_k(c[2] * xb, c[3], c[4], c[5]);
        y = dcblock(os, 0, fsr, y);
        y = triode_k((0.8f + 0.12f * g) * y, c[6], c[7], c[8]);
        y = dcblock(os, 1, fsr, y);
        y = triode_k((0.6f + 0.05f * g) * y, c[9], c[10], c[11]);   /* a last, power-stage-like triode: both flanks hit their limits */
        y = dcblock(os, 2, fsr, y) * 1.4f;
        return y + 1.2f * ((g - 1.0f) * (1.0f / 29.0f)) * (y - lpk(&os->fz[4], c[1], y));   /* presence, as in the hard clip */
    }
    case D_FUZZ: {      /* After the Big Muff Pi, with a battery that can sag: two clipping stages in cascade, each an op-amp-like gain
                         * with a pair of diodes in its feedback, a coupling high-pass between them, then the tone control at its
                         * centre: a low-pass and a high-pass of about the same corner added, which scoops the middle out of the
                         * sound, the muff's hollow, sizzling, endlessly sustained character. CH is the battery, 0 fresh to 1 nearly
                         * dead: a dead zone opens around the bias, wandering with a slow noise, so a note that dies away gates and
                         * sputters; and the second stage is biased off centre, adding even harmonics. */
        /* (shape_coef: c[0] the bandwidth, c[1] 450 Hz, c[2] 1800 Hz, c[3] G1) */
        float d, xs, w, y, f;
        os->fn1 += 0.0004f * (rnd01() - 0.5f - os->fn1 * 4.0f);
        os->fn2 += 0.02f * (rnd01() - 0.5f - os->fn2 * 2.0f);
        f = 1.0f + ch * (2.5f * os->fn1 + 0.6f * os->fn2);
        if (f < 0.2f) f = 0.2f; else if (f > 2.0f) f = 2.0f;
        d = (0.0004f + 0.016f * ch * ch) * f;
        xs = x > d ? x - d : x < -d ? x + d : 0.0f;
        os->lp += c[0] * (0.1f * c[3] * xs - os->lp);
        w = 4.5f * tanhf(os->lp * (1.0f / 4.5f));
        y = dcblock(os, 0, fsr, diode_lut(w) * (1.0f / 0.6f));
        y = diode_lut(3.0f * y + 0.25f * ch) * (1.0f / 0.6f);
        w = lpk(&os->fz[1], c[1], y);
        y = 0.5f * w + 0.5f * (y - lpk(&os->fz[2], c[2], y));
        return 2.2f * dcblock(os, 1, fsr, y);
    }
    case D_FOLD: {      /* a triangle folder, twice: the drive enters as a power below one, so the first folds come in early and gently, and the top of the range is as before; the second stage's gain rises a little with the drive.
                         * CHAR is a bias into the first fold (none at 0, the most at 1; it comes in with the drive over its first
                         * octave, so DRIVE 1 is still the dry sound; the DC it makes is taken off). A folder's nature: where the
                         * saw's jump spans one whole period of the fold (4), the jump vanishes and the wave is a triangle, so the
                         * highs dip at one drive (about 2 for a voice at full level: 17 dB) and come back past it. The bias
                         * cannot take that away (any folder's edge passes through nothing at some gain), but it makes the dip
                         * shallower (13 dB at CHAR 0.5) and CHAR moves it along the drive. */
        float y = fold(c[0] * x + c[2]) - c[3];       /* (c[0] 1.1 g^0.9, c[1] 1 + 0.03 g, c[2] the bias, c[3] its own fold) */
        return dcblock(os, 0, fsr, fold(y * c[1]));
    }
    case D_RECT: return 2.0f * fabsf(tanhf(u)) - 1.0f;
    case D_CHEB: {      /* a mix of odd Chebyshev orders of a clipped signal, centred on an order that climbs with the drive:
                         * at 1 it is the signal with a trace of 3rd, at 30 the 11th to 15th dominate */
        /* (shape_coef: c[0..8] the weights of orders 1, 3 .. 17, normalised; the orders by one pass of the recurrence) */
        float t = tanhf(6.0f * x), a = 1.0f, b = t, s = c[0] * t, tt = 2.0f * t, nx;
        int n;
        for (n = 2; n <= 17; n++) {
            nx = tt * b - a; a = b; b = nx;
            if (n & 1) s += c[n >> 1] * b;
        }
        return s;
    }
    default: return x;
    }
}

/* the 2X's two samples through the shaper (dist_proc), y0 then y1 as two calls of shape would make them, in one call: the
 * type's test once, and SOFT and FOLD (the presets' 2X shapers) without a call a sample (test18) */
static FMX_HOT2 void shape2(os_t *os, const patch_t *P, float u0, float u1, float fsr, float *y0, float *y1)
{
    if (P->dist == D_SOFT) {
        float g = P->drive;
        shape_chk(os, P, fsr);
        *y0 = tanhf(g * u0);
        *y1 = tanhf(g * u1);
    } else if (P->dist == D_FOLD) {
        const float *c = os->ck;
        float y;
        shape_chk(os, P, fsr);
        y = fold(c[0] * u0 + c[2]) - c[3];
        *y0 = dcblock(os, 0, fsr, fold(y * c[1]));
        y = fold(c[0] * u1 + c[2]) - c[3];
        *y1 = dcblock(os, 0, fsr, fold(y * c[1]));
    } else {
        *y0 = shape(os, P, u0, fsr);
        *y1 = shape(os, P, u1, fsr);
    }
}

/* The crusher works at the base rate, whatever the oversampling: bit depth falls from 10 to under 2 as the drive rises, and
 * CH sets how far the sample rate falls (held samples). There is no softening and no dither. */
static FMX_HOT2 float crush(os_t *os, const patch_t *P, float x)
{
    const float *c = os->ck;                         /* (shape_coef: c[0] the levels, c[1] the gain, c[2] the samples held) */
    if (P->dist != os->ckd || P->drive != os->ckg || P->dchar != os->ckch || os->ckfs != FS) shape_coef(os, P, FS);
    if (os->cnt <= 0) {
        float v = c[1] * x;                           /* up to 2.5 times: the signal reaches full scale, so the coarse steps break it */
        v = v > 1.0f ? 1.0f : v < -1.0f ? -1.0f : v;
        os->hold = floorf(v * c[0] + 0.5f) / c[0];
        os->cnt = (int)c[2];
    }
    os->cnt--;
    return os->hold;
}

/* DRIVE at its minimum (1) is the dry sound, whatever the type: every shaper colours the sound even at a gain of 1 (a
 * tanh, a triode's bias, a rectifier, a crusher's 10 bits), so the shaped signal comes in with the drive, from nothing at 1
 * to all of MIX at 1.5 and above (the first eighth of the knob). At 1 nothing is worked out (with 2X OS the dry still
 * waits for the oversampling's delay, so the sound does not jump as the drive leaves 1). */
#define DIST_IN 2.0f                                    /* 1 / the drive over which the shaped signal comes in (0.5) */
static FMX_HOT float dist_proc(const patch_t *P, os_t *os, float x)
{
    float y, w = (P->drive - 1.0f) * DIST_IN;
    if (P->dist == D_OFF) return x;
    w = FGE1(w) ? P->mix : FGT0(w) ? w * P->mix : 0.0f;
    if (w <= 0.0f) {                                    /* the dry sound, and nothing to work out */
        if (P->oversample && P->dist != D_CRUSH) { os->dw = (os->dw + 1) & 31; os->dry[os->dw] = x; os->wet[os->dw] = x; x = os->dry[(os->dw - (HBD[0].nh - 1)) & 31]; }
        return x;
    }
    if (P->dist == D_CRUSH) {
        y = crush(os, P, x);
    } else if (!P->oversample) {
        y = shape(os, P, x, FS);
    } else if (g_dos_off || g_eco) {                    /* the guard's relief (and ECO): at the base rate, delayed as the 2X would be; the */
        float o;                                        /* filters' histories kept going, so the 2X comes back without a jump */
        y = shape(os, P, x, FS);
        if (P->dist == D_RECT) { o = y - os->dcx + 0.998f * os->dcy; os->dcx = y; os->dcy = o; y = o; }
        hb_push(&os->u, x);
        os->d.q = (os->d.q + 15) & 15; os->d.a[os->d.q] = y; hb_push(&os->d, y);
        os->dw = (os->dw + 1) & 31;
        os->dry[os->dw] = x;
        os->wet[os->dw] = x + (y - x) * w;
        return os->wet[(os->dw - (HBD[0].nh - 1)) & 31];
    } else {
        float u0, u1, y0, y1;
        hb_up_i(&os->u, 0, x, &u0, &u1);
        shape2(os, P, u0, u1, 2.0f * FS, &y0, &y1);
        y = hb_dn_i(&os->d, 0, y0, y1);
        /* the 2x up and down cost 29 samples (half of each filter's 58 taps at 2x): the dry signal waits as long, or a
         * MIX below 1 would comb the two (a notch at 1.5 kHz; with the 127-tap filters before, at 350 Hz) */
        os->dw = (os->dw + 1) & 31;
        os->dry[os->dw] = x;
        x = os->dry[(os->dw - (HBD[0].nh - 1)) & 31];
        os->wet[os->dw] = x + (y - x) * w;              /* (what the base rate would give if the guard turns the 2X off: near enough to carry on from) */
    }
    if (P->dist == D_RECT) {                       /* a 15 Hz high-pass takes the DC the rectifier makes */
        float o = y - os->dcx + 0.998f * os->dcy;
        os->dcx = y; os->dcy = o; y = o;
    }
    return x + (y - x) * w;
}

/* ------------------------------------------------------------ envelopes --- */
/* Two ADSR envelopes per voice. Each segment has a set length (A, D, R in seconds) and a CURVE from -1 to 1: 0 straight,
 * negative fast at first and slowing down (the analogue feel of a decay), positive slow at first and speeding up. The
 * attack starts from wherever the envelope is (a retrigger does not jump to zero, so it does not click), and so does the
 * release. LOOP: OFF; AD repeats attack and decay (between the sustain level and the top) while the key is held, then
 * releases; ADR repeats the whole cycle without stopping at the sustain: ENV2 goes on looping after the key is let go,
 * as long as the voice sounds; ENV1, which is the voice's volume, finishes its release and ends there, otherwise a
 * note would never stop. */
enum { ELOOP_OFF, ELOOP_AD, ELOOP_ADR };
enum { ES_IDLE, ES_A, ES_D, ES_S, ES_R };
typedef struct { int seg, gate; float x, v, from; float cc, ck, cden; float la, li, ex, em, ei, xl; int en; } env_t;   /* cc, ck, cden: the curve the segment's shape was worked out for;
                                                                    * la, li: a segment's time and its step 1 / (la FS + 1); ex, em, ei, xl, en: see env_shape_e */

static FMX_HOT2 float env_shape(float x, float c)       /* 0..1 to 0..1 */
{
    float k;
    if (c > -0.01f && c < 0.01f) return x;
    if (FGT0(c)) { k = 7.0f * c; return (expf(k * x) - 1.0f) / (expf(k) - 1.0f); }
    k = -7.0f * c;
    return 1.0f - (expf(k * (1.0f - x)) - 1.0f) / (expf(k) - 1.0f);
}
/* the same for an envelope: 1 / (e^k - 1) kept while the curve stays, and the exponential itself carried from sample to
 * sample (x grows by inc a sample, so e^(k x) is multiplied by e^(k inc)): an expf every 16 samples, which also sets it
 * exactly again, and whenever the step, the curve or the segment changes (x not the last one plus inc). An expf costs
 * as much as eighty multiplications on the FM-1. */
static inline FMX_HOT2 float env_shape_e(env_t *e, float x, float c, float inc)
{
    float ks;
    if (c > -0.01f && c < 0.01f) return x;
    if (c != e->cc) { float k = 7.0f * (FGT0(c) ? c : -c); e->cc = c; e->ck = k; e->cden = 1.0f / (expf(k) - 1.0f); e->ei = 0.0f; }
    ks = FGT0(c) ? e->ck : -e->ck;                   /* (the negative curve's e^(k (1 - x)) shrinks by e^(-k inc) a sample) */
    if (inc != e->ei) { e->ei = inc; e->em = expf(ks * inc); e->en = 0; }
    if (--e->en < 0 || x != e->xl + inc) { e->en = 15; e->ex = expf(FGT0(c) ? e->ck * x : e->ck * (1.0f - x)); }
    else e->ex *= e->em;
    e->xl = x;
    if (FGT0(c)) return (e->ex - 1.0f) * e->cden;
    return 1.0f - (e->ex - 1.0f) * e->cden;
}
static inline __attribute__((always_inline)) float env_inc(env_t *e, float t)   /* 1 / (t FS + 1), divided anew only when t changes */
{
    if (t != e->la || !(FGT0(e->li))) { e->la = t; e->li = 1.0f / (t * FS + 1.0f); }
    return e->li;
}

static inline __attribute__((always_inline)) void env_gate(env_t *e, int on)
{
    if (on) { e->gate = 1; e->seg = ES_A; e->x = 0.0f; e->from = e->v; }
    else if (e->seg != ES_IDLE) { e->gate = 0; e->seg = ES_R; e->x = 0.0f; e->from = e->v; }
}

static FMX_HOT float env_step(env_t *e, float a, float d, float s, float r, float ca, float cd, float cr, int loop, int is_amp)
{
    int keep = e->gate || !is_amp;                 /* may an ADR loop go on? */
    float inc;
    if (s < 0.0f) s = 0.0f; else if (s > 1.0f) s = 1.0f;
    switch (e->seg) {
    case ES_A:
        inc = env_inc(e, a); e->x += inc;
        if (FGE1(e->x)) { e->v = 1.0f; e->seg = ES_D; e->x = 0.0f; break; }
        e->v = e->from + (1.0f - e->from) * env_shape_e(e, e->x, ca, inc);
        break;
    case ES_D:
        inc = env_inc(e, d); e->x += inc;
        if (FGE1(e->x)) {
            e->v = s; e->x = 0.0f; e->from = s;
            if (loop == ELOOP_AD && e->gate) e->seg = ES_A;
            else if (loop == ELOOP_ADR && keep) e->seg = ES_R;
            else e->seg = ES_S;
            break;
        }
        e->v = 1.0f - (1.0f - s) * env_shape_e(e, e->x, cd, inc);
        break;
    case ES_S:
        e->v = s;
        break;
    case ES_R:
        inc = env_inc(e, r); e->x += inc;
        if (FGE1(e->x)) {
            e->v = 0.0f; e->x = 0.0f; e->from = 0.0f;
            e->seg = loop == ELOOP_ADR && keep ? ES_A : ES_IDLE;
            break;
        }
        e->v = e->from * (1.0f - env_shape_e(e, e->x, cr, inc));
        break;
    default:
        e->v = 0.0f;
    }
    return e->v;
}

/* ---------------------------------------------------------- chaos oscillator --- */
/* One for the whole synth. Two engines:
 *   FLOW: the Roessler attractor (dx = -y - z, dy = x + a y, dz = b + z (x - c), a = b = 0.2), a deterministic system that
 *         never repeats. CHAOS moves c from 2.5 to 6.5: at 0 a plain periodic swing, then the period doubles (2, 4, 8 turns
 *         before it repeats) and past about 0.45 it is chaotic, wandering, with the occasional lurch. RATE is about one turn
 *         per second at 1 Hz.
 *   STEPS: the logistic map (x -> r x (1 - x)), a new value RATE times a second. CHAOS moves r from 3.2 (two values in
 *          turn) through 4 (about 0.35), 8 ... to chaos past about 0.47, and 4.0 at 1 (no pattern at all). SLOPE glides between the values as in the S&H.
 * Three outputs in -1..1 that move together but not alike: X drives the pitch, Y the waveform, Z the LFOs' speed, and
 * (X + Z)/sqrt2 the sustain. A 0.7 ms slew on all of them, so a step does not click. */
enum { CH_FLOW, CH_STEPS };
typedef struct { double x, y, z; float lg[3], from[3], to[3], ph, out[3], sm[3]; int init; } chaos_t;
static chaos_t g_ch;
static float g_cx = 0.0f, g_cy = 0.0f, g_cz = 0.0f;      /* this sample's outputs */
typedef struct { float cx, cy, cz, lm; } chx_t;          /* the same, as the voices read them (see voice_sample) */
static chx_t g_chx[2] = {{0, 0, 0, 1}, {0, 0, 0, 1}};
#define g_chx0 g_chx[0]

/* AGE: the chaos oscillator as one knob that ages the synth, always on the same four things: the pitch of both oscillators
 * (or of the grains), the waveform (pulse widths and a fold; in the granular engine the grains' jitter), the speed of every
 * LFO, and both sustains. Turning it up deepens all four together (with a gentle start: the depth follows AGE^1.5) and also
 * makes the chaos itself more irregular and a little faster: low, a slow, nearly regular drift, as of an instrument warming
 * up; high, a real instability. At AGE 1: 58 cents, waveform 0.85, one octave of LFO speed, 0.3 of sustain. And the TAPE
 * (see tape_proc) wears out with it. The FLOW / STEPS
 * selector (and SLOPE for the steps) stays. AGE 0 leaves the synth alone. */
typedef struct { float rate, chaos, pitch, wave, lfo, sus; } chaos_eff_t;
static inline __attribute__((always_inline)) void chaos_eff(const patch_t *P, chaos_eff_t *e)
{
    if (FGT0(P->age)) {
        float a = P->age > 1.0f ? 1.0f : P->age, d = a * sqrtf(a);
        e->chaos = 0.3f + 0.7f * a;
        e->rate = P->ch_mode == CH_STEPS ? 2.0f + 8.0f * a : 0.15f + 1.1f * a;
        e->pitch = 58.0f * d; e->wave = 0.85f * d; e->lfo = 1.0f * d; e->sus = 0.21f * d;   /* the sustain takes (X+Z)/sqrt2, which reaches about 1.4: 0.3 at the top */
    } else {
        e->chaos = P->ch_chaos; e->rate = P->ch_rate; e->pitch = 0.0f; e->wave = 0.0f; e->lfo = 0.0f; e->sus = 0.0f;   /* AGE 0: no hold on anything (the rate and CHAOS only for the chaos's own tests) */
    }
}

static inline __attribute__((always_inline)) void ross_step(chaos_t *c, double h, double cc)
{
    double a = DLIT(0.2), b = DLIT(0.2), k1x, k1y, k1z, mx, my, mz;      /* midpoint (2nd-order Runge-Kutta) */
    k1x = -c->y - c->z; k1y = c->x + a * c->y; k1z = b + c->z * (c->x - cc);
    mx = c->x + DLIT(0.5) * h * k1x; my = c->y + DLIT(0.5) * h * k1y; mz = c->z + DLIT(0.5) * h * k1z;
    c->x += h * (-my - mz); c->y += h * (mx + a * my); c->z += h * (b + mz * (mx - cc));
}

static void chaos_reset(chaos_t *c, const patch_t *P)   /* (from the flash: FMX_FAR from the render) */
{
    int i;
    wzero_m(c, 0, sizeof *c);
    c->x = DLIT(1.0); c->y = DLIT(1.0); c->z = DLIT(0.0);
    chaos_eff_t E; chaos_eff(P, &E);
    for (i = 0; i < 6000; i++) ross_step(c, DLIT(0.01), DLIT(2.5) + DLIT(4.0) * E.chaos);   /* onto the attractor first */
    c->lg[0] = 0.4f; c->lg[1] = 0.6f; c->lg[2] = 0.7f;
    for (i = 0; i < 3; i++) c->from[i] = c->to[i] = 0.0f;
    c->init = 1;
}

static FMX_HOT2 void chaos_step(chaos_t *c, const patch_t *P)
{
    float v[3], tau = 0.0007f, k;
    int i;
    chaos_eff_t E;
    chaos_eff(P, &E);
    if (!c->init) FMX_FAR(chaos_reset)(c, P);
    if (P->ch_mode == CH_FLOW) {
        double h = DLIT(5.85) * (double)E.rate / FS, cc = DLIT(2.5) + DLIT(4.0) * (double)E.chaos, amp = DLIT(1.6) * cc + DLIT(0.7);   /* amp: how far X and Y reach at this c */
        ross_step(c, h, cc);
        v[0] = (float)(c->x / amp); v[1] = (float)(c->y / amp); v[2] = (float)(c->z / (DLIT(1.5) * cc + DLIT(2.0))) * 2.0f - 1.0f;
    } else {
        float r = 3.2f + 0.8f * (E.chaos < 0.0f ? 0.0f : E.chaos > 1.0f ? 1.0f : E.chaos), lo = r * r * (4.0f - r) / 16.0f, hi = r / 4.0f, sl = P->ch_slope < 0.0f ? 0.0f : P->ch_slope > 1.0f ? 1.0f : P->ch_slope, u;
        c->ph += E.rate / FS;
        if (FGE1(c->ph)) {
            c->ph -= floorf(c->ph);
            for (i = 0; i < 3; i++) c->from[i] = c->out[i];
            c->lg[2] = c->lg[1]; c->lg[1] = c->lg[0];                 /* Y and Z: the two values before, so the three are the same map seen with a lag */
            c->lg[0] = r * c->lg[0] * (1.0f - c->lg[0]);
            if (c->lg[0] < 1e-4f || c->lg[0] > 0.9999f) c->lg[0] = 0.3f + 0.4f * rnd01();   /* never stuck at 0 */
            for (i = 0; i < 3; i++) c->to[i] = 2.0f * (c->lg[i] - lo) / (hi - lo) - 1.0f;   /* the map's own range at this r, onto -1..1 */
        }
        u = sl <= 0.0f || c->ph >= sl ? 1.0f : 0.5f - 0.5f * cosf(PI_F * c->ph / sl);
        for (i = 0; i < 3; i++) v[i] = c->from[i] + (c->to[i] - c->from[i]) * u;
    }
    {   static float kk;                              /* (the slew's coefficient: worked out once) */
        if (!(FGT0(kk))) kk = 1.0f - expf(-1.0f / (tau * FS));
        k = kk;
    }
    for (i = 0; i < 3; i++) {
        c->out[i] = v[i] < -1.0f ? -1.0f : v[i] > 1.0f ? 1.0f : v[i];
        c->sm[i] += k * (c->out[i] - c->sm[i]);
    }
    g_cx = c->sm[0]; g_cy = c->sm[1]; g_cz = c->sm[2];
    g_lfomul = FNZ(E.lfo) ? exp2f(E.lfo * g_cz) : 1.0f;
    g_chx0.cx = g_cx; g_chx0.cy = g_cy; g_chx0.cz = g_cz; g_chx0.lm = g_lfomul;   /* (what a single core's voices read) */
}

/* ---- LFO runtime ---- */
typedef struct { float ph, age, held, from, prev, next, out, sm, cur; int done, first; unsigned rs; } lfo_t;

static inline __attribute__((always_inline)) float lfo_len(int sync, int div, int mod, float secs)       /* a synced length in seconds, or the free one */
{
    float bars;
    if (!sync) return secs;
    bars = DIVS[div < 0 ? 0 : div >= NDIV ? NDIV - 1 : div] * (mod == LD_DOTTED ? 1.5f : mod == LD_TRIPLET ? 2.0f / 3.0f : 1.0f);
    return bars * 4.0f * 60.0f / g_bpm;
}
static inline __attribute__((always_inline)) float lfo_hz_m(const lfo_p *l, float m)       /* m: what multiplies the rate (the chaos's and the matrix's hold) */
{
    float f = (l->sync ? 1.0f / lfo_len(1, l->div, l->divmod, 0.0f) : l->rate) * m;
    return f < 0.01f ? 0.01f : f > 20000.0f ? 20000.0f : f;
}
static inline __attribute__((always_inline)) float lfo_hz(const lfo_p *l) { return lfo_hz_m(l, g_lfomul * g_lfomv); }
static inline __attribute__((always_inline)) float lfo_rnd(lfo_t *s) { s->rs ^= s->rs << 13; s->rs ^= s->rs >> 17; s->rs ^= s->rs << 5; return (float)(s->rs >> 8) * (1.0f / 8388608.0f) - 1.0f; }

/* the drawn shape at phase ph (0..1); the points need not be sorted by the caller */
static inline __attribute__((always_inline)) int lfo_order(const lfo_p *l, int *ord)      /* the points by x, stable (two at one x keep their order: a jump) */
{
    int n = l->np < 1 ? 0 : l->np > LFO_NP ? LFO_NP : l->np, i, j;
    for (i = 0; i < n; i++) ord[i] = i;
    for (i = 1; i < n; i++) for (j = i; j > 0 && l->pt[ord[j - 1]].x > l->pt[ord[j]].x; j--) { int tmp = ord[j]; ord[j] = ord[j - 1]; ord[j - 1] = tmp; }
    return n;
}
#ifdef FMX_BENCH
#define FMX_HOT_B FMX_HOT2                            /* (bench builds: the marks fill the fast RAM; the pool runs code as fast, test9c) */
#else
#define FMX_HOT_B FMX_HOT
#endif
static FMX_HOT_B float lfo_shape_o(const lfo_p *l, const int *ord, int n, float ph)
{
    int i;
    float x0, x1, y0, y1, t, u;
    if (n == 0) return 0.0f;
    if (n == 1) return l->pt[0].y;
    for (i = n - 1; i >= 0; i--) if (l->pt[ord[i]].x <= ph) break;
    if (i < 0) { i = n - 1; ph += 1.0f; }               /* before the first point: on the segment that wraps round */
    x0 = l->pt[ord[i]].x; y0 = l->pt[ord[i]].y;
    if (i + 1 < n) { x1 = l->pt[ord[i + 1]].x; y1 = l->pt[ord[i + 1]].y; } else { x1 = l->pt[ord[0]].x + 1.0f; y1 = l->pt[ord[0]].y; }
    if (x1 - x0 < 1e-6f) return y1;
    t = (ph - x0) / (x1 - x0);
    if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
    u = l->pt[ord[i]].smooth ? 0.5f - 0.5f * cosf(PI_F * t) : env_shape(t, l->pt[ord[i]].c);
    return y0 + (y1 - y0) * u;
}
/* the drawn shape at phase ph (0..1); the points need not be sorted by the caller */
static FMX_HOT2 float lfo_shape_r(const lfo_p *l, float ph)
{
    int ord[LFO_NP], n = lfo_order(l, ord);
    return lfo_shape_o(l, ord, n, ph);
}
static float lfo_shape(const lfo_p *l, float ph) { return FMX_FAR(lfo_shape_r)(l, ph); }   /* (for the screen, from the flash) */
/* the same for the voices: the order worked out once a render block (g_lfoblk) for each of the patch's LFOs */
static unsigned g_lfoblk = 1;
static FMX_HOT2 float lfo_shape_c(const lfo_p *l, float ph)
{
    static struct { const lfo_p *l; unsigned blk; int n, ord[LFO_NP]; } c[4];
    int k;
    for (k = 0; k < 4 && c[k].l != l; k++) ;
    if (k == 4) { static int next; k = next; next = (next + 1) & 3; c[k].l = l; c[k].blk = 0; }
    if (c[k].blk != g_lfoblk) { c[k].n = lfo_order(l, c[k].ord); c[k].blk = g_lfoblk; }
    return lfo_shape_o(l, c[k].ord, c[k].n, ph);
}

static FMX_HOT2 void lfo_start(lfo_t *s, const lfo_p *l, unsigned seed)
{
    float f = lfo_hz(l);
    s->rs = seed ? seed : 1u;
    if (l->retrig || l->envmode) s->ph = l->phase;
    else { double p = (double)l->phase + g_time * f; s->ph = (float)(p - floor(p)); }
    s->ph -= floorf(s->ph);
    s->age = 0.0f; s->done = 0; s->first = 1;
    s->held = lfo_rnd(s); s->prev = lfo_rnd(s); s->next = lfo_rnd(s); s->from = s->held; s->cur = s->held;
}

static FMX_HOT_B float lfo_step_m(lfo_t *s, const lfo_p *l, float m, float st)   /* st: the samples this step stands for */
{
    float v, f = lfo_hz_m(l, m), fl;
    if (l->wave == LW_SH) {                           /* SLOPE: from the last value to the new one over SLOPE of the cycle, eased in and out */
        float sl = l->slope < 0.0f ? 0.0f : l->slope > 1.0f ? 1.0f : l->slope;
        if (sl <= 0.0f || s->ph >= sl) v = s->held;
        else v = s->from + (s->held - s->from) * (0.5f - 0.5f * cosf(PI_F * s->ph / sl));
        s->cur = v;
    }
    else if (l->wave == LW_RANDOM) v = s->prev + (s->next - s->prev) * (0.5f - 0.5f * cosf(PI_F * s->ph));
    else v = lfo_shape_c(l, s->ph);
    if (!l->bipolar) v = 0.5f * (v + 1.0f);
    if (FGT0(l->fade)) {
        float ft = lfo_len(l->fadesync, l->fadediv, l->fademod, l->fade), g = 1.0f - s->age / ft;
        v *= FGT0(g) ? g : 0.0f;
    }
    s->age += st * (1.0f / FS);
    if (!s->done) {
        s->ph += st * (f / FS);
        if (FGE1(s->ph)) {
            if (l->envmode) { s->ph = 1.0f - 1e-7f; s->done = 1; }    /* one cycle, then hold at its end */
            else {
                fl = floorf(s->ph); s->ph -= fl;
                s->from = s->cur; s->held = lfo_rnd(s); s->prev = s->next; s->next = lfo_rnd(s);   /* a glide starts from where the last one got to */
            }
        }
    }
    {   /* DECLICK: a jump in the shape (square, S&H, a drawn step) slewed over 0.7 ms, or a twentieth of the period at high rates */
        static float k07;                             /* the 0.7 ms slew's coefficient, worked out once */
        float tau = 0.05f / f < 0.0007f ? 0.05f / f : 0.0007f, kk;
        if (!(FGT0(k07))) k07 = 1.0f - expf(-1.0f / (0.0007f * FS));
        kk = tau == 0.0007f ? k07 : 1.0f - expf(-1.0f / (tau * FS));
        if (st != 1.0f) kk = st * kk / (1.0f - kk + st * kk);   /* a step for st samples: the same lag as st steps of one ((1 - k) / k samples) */
        if (s->first) { s->sm = v; s->first = 0; }
        s->sm += kk * (v - s->sm);
    }
    s->out = s->sm;
    return s->sm;
}
static float lfo_step(lfo_t *s, const lfo_p *l) { return lfo_step_m(s, l, g_lfomul * g_lfomv, 1.0f); }
/* an LFO that no route of the matrix reads: only its clock runs (the phase, the fade's age, the random values drawn at each
 * cycle), so it is where it should be the moment a route takes it; its shape and its slew are not worked out (the slew starts
 * again from the shape's value then) */
static inline FMX_HOT2 void lfo_tick(lfo_t *s, const lfo_p *l, float m, float st)
{
    s->age += st * (1.0f / FS);
    s->first = 1;
    if (!s->done) {
        s->ph += st * (lfo_hz_m(l, m) / FS);
        if (FGE1(s->ph)) {
            if (l->envmode) { s->ph = 1.0f - 1e-7f; s->done = 1; }
            else { s->ph -= floorf(s->ph); s->from = s->cur = s->held; s->held = lfo_rnd(s); s->prev = s->next; s->next = lfo_rnd(s); }
        }
    }
}

/* --------------------------------------------------------------- voice --- */


/* one filter slot's state: the 303 (stages, feedback low-pass), the multimode (two integrators per stage), the comb (delay line,
 * write index, allpass and damping states), and the slot's own cutoff envelope */
#define CBN 1200                                /* the comb's line: 27 ms, a cutoff down to 37 Hz (18 Hz on FBNEG) */
#define CBS 21845.0f                            /* its samples are 16-bit, +-1.5 full scale (the feedback's saturation's ceiling) */
#define CR 16                                   /* the control rate: filter coefficients, detunings and the like every 16 samples (2.8 kHz) */
typedef struct { float s[4], lps, fenv; float sv[10][2]; short cb[CBN]; int cbw; float apx, apy, cdl;
                 int cr, cm; float cg, ck, cdm, c[13]; } filt_t;   /* cr: samples to the next coefficients (cm: for which mode); cg, ck, cdm, c: the coefficients */
typedef struct { int on; float pos, inc; int len, age; float amp; float wc, ws, rc, rs, il; int in; } grain_t;   /* wc, ws: the Hann window's phase as a turning pointer (rc, rs: its step), no cosine a sample; il: 1 / len; in: it stays inside the sample all its life (read without the loop's checks) */
typedef struct { grain_t g[GRN]; float timer, scanpos, env; int gate, active, maxactive; float ratio, ratio0; unsigned int rs; filt_t fl[2]; os_t os; int core;
                 float ovl, ovs; uint32_t sck_a, sck_b; float scd, gcd; } gvoice_t;   /* core: which of the two runs it; ovs: 1 / sqrt(OVERLAP) for the OVERLAP ovl;
                                                                                    * gcd: the level made up for the grains the guard holds back, less 1 (gvoice_grains);
                                                                                    * scd: SCAN's step a sample for the SCAN and rate whose bits are sck_a, sck_b */

typedef struct {
    int stage;                                  /* 0 off, 1 attack, 2 decay/sustain, 3 release: follows ENV1 */
    env_t e1, e2;
    lfo_t l[2];
    float lo[2], ld[2], ly[2]; int lk[2], lt[2], e2k;   /* a slow LFO's step every LSTEP samples (lo, ld: the output and its ramp, ly: where the ramp goes, the shape LSTEP samples on; lk: samples to the next); lt, e2k: an unread LFO's, ENV2's tick */
    int evid; unsigned age;
    float f, ft, gt, env;                       /* f: the pitch now; ft: where it is going; gt: the glide time (seconds to 95 %) */
    uint32_t ifk_f, ifk_s; float ifs;           /* f / fs for the f and fs whose bits are ifk_f, ifk_s (osc_step: divided anew only when either changes) */
    float p1[NU], q1p[NU]; bl_t b1[NU];
    float p2, q2p; bl_t b2;
    float keep[NU][4];                          /* FM KEEP: each unison voice's demodulated fundamental (two two-pole low-passes) */
    float pm, pms, m2d, x1, x2;                 /* pm: the separate FM sine; pms: osc 1's master phase (sync); m2d: osc 2's sine, one sample late; x1, x2: what the oscillators hand to the cross modulation */
    float pk[3], brown, wprev;
    int ocr;                                    /* samples to the oscillators' next control step */
    unsigned mxg;                               /* the matrix list its last sums belong to (g_mxgen) */
    float fxm[NFXD];                            /* its sums for the effects' destinations (the newest voice's move them) */
    float o2m, o2d, dtm[NU], kc, ka, kb;        /* osc 2's tuning (o2d: its ramp a sample), the unison's detunings, FM KEEP's settings */
    int eng;                                    /* the engine the note started on (1 granular): the union below holds its state only */
    int core;                                   /* which core runs it (kept across notes) */
    union {                                     /* a sound plays on one engine: the two engines' state shares its memory */
        struct {
            os_t os;
            hb_t dec[NDEC];                     /* the decimators of the oscillator section */
            filt_t fl[2];                       /* the two filter slots */
            hb_t dec2[NDEC];                    /* the decimators of the oscillator section's second bus (filter 2's input) */
        };
        gvoice_t gv;                            /* the granular engine's voice */
    };
    float pre;                                  /* the input level decay (PRE_D), for tests of what a distortion does as a note dies */
    float acc;                                  /* the accent */
    float ob;                                   /* the oscillator section's second bus, this sample */
    float vel, note, rnd;                       /* the note's velocity (0..1), its MIDI number, its random value (-1..1) */
    float mlast[NMD];                           /* the matrix's sums one sample before */
    float accs;                                 /* the accent as the amplifier sees it, slewed over 2 ms (a jump clicked) */
    float last, xf;                             /* the last output, and what is left of a stolen note's last value (a 2 ms fade, no step) */
    float t1, t2, ampg, e1h, e1d;               /* ECO: the modulations' times and gain held, the amplifier's envelope and its ramp */
    float mi[NMD], ai;                          /* MOD CR: the matrix's sums (as mlast, fractions) and the gain on their ramp */
    filt_p pf; float pfacc;                     /* POST FX: the moved slot's settings as this voice's routes leave them, and its accent */
    int mcr;                                    /* ECO: samples to the next modulation step */
} voice_t;

static void gvoice_on(gvoice_t *v, const gsample_t *s, const gran_p *p, float note, unsigned int seed);
/* DENORMALS: a filter, an envelope follower or a feedback loop left to ring down sinks, a second or two after the sound has
 * gone, into numbers so small (under 2^-126) that a floating-point unit may take many times as long on each (on a PC, thirty
 * times: an effects chain that cost a quarter of a core then wanted all of it, with nothing playing, and the FM-1 hung
 * until its watchdog reset it). Ravel flushes its voices' decaying state once a block (rv_math.h, fm_flush_n): so does
 * Teeth now, the voices' filters and shapers here, the effects' in chain_flush. Anything under 2^-50 (about 1e-15, 300 dB
 * down) goes to zero. */
static inline __attribute__((always_inline)) void fl_n(float *p, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        union { float f; unsigned u; } b;
        b.f = p[i];
        if ((b.u & 0x7F800000u) < 0x26800000u) p[i] = 0.0f;
    }
}
_Static_assert(__builtin_offsetof(filt_t, sv) + sizeof(((filt_t *)0)->sv) - __builtin_offsetof(filt_t, s) == 26 * sizeof(float), "filt_flush: s, lps, fenv, sv in a row");
_Static_assert(__builtin_offsetof(os_t, fz) + sizeof(((os_t *)0)->fz) - __builtin_offsetof(os_t, dcx) == 21 * sizeof(float), "os_flush: dcx .. fz in a row");
static void filt_flush(filt_t *f) { fl_n(f->s, 26); f->apx = fabsf(f->apx) < 1e-15f ? 0.0f : f->apx; f->apy = fabsf(f->apy) < 1e-15f ? 0.0f : f->apy; }   /* s[4], lps, fenv, sv[10][2] */
static void os_flush(os_t *o) { fl_n(&o->dcx, 21); }                       /* dcx, dcy, x1[3], y1[3], lp .. fn2, fz[8] */
static void voice_flush(voice_t *v)                /* (once a block, by the core that runs it: from the flash, FMX_FAR) */
{
    if (v->eng) { filt_flush(&v->gv.fl[0]); filt_flush(&v->gv.fl[1]); os_flush(&v->gv.os); }
    else { filt_flush(&v->fl[0]); filt_flush(&v->fl[1]); os_flush(&v->os); fl_n(&v->keep[0][0], NU * 4); fl_n(v->pk, 4); }   /* (pk[3], brown) */
}
static unsigned g_mxrs = 0x2545f491u;                  /* the RANDOM source's own generator, so that it leaves the noise's alone */
static inline __attribute__((always_inline)) float mx_rnd(void) { g_mxrs ^= g_mxrs << 13; g_mxrs ^= g_mxrs >> 17; g_mxrs ^= g_mxrs << 5; return (float)(g_mxrs >> 8) / 8388608.0f - 1.0f; }

static void keep_clean(const patch_t *P, float *ka, float *kb);
static inline __attribute__((always_inline)) float frac1(float x) { return x - floorf(x); }
static FMX_HOT2 void voice_on(voice_t *v, const patch_t *P, float f, float acc)   /* (in the pool: once a note, and the fast RAM is full) */
{
    int k;
    float xf = v->stage ? v->last + v->xf : 0.0f;     /* a voice still sounding is being stolen: carry its value over */
    int core = v->core;
    wzero_m(v, 0, sizeof *v);
    v->xf = xf; v->core = core;
    v->stage = 1; v->f = v->ft = f; v->pre = 1.0f; v->acc = acc; v->accs = acc;   /* a new note starts from silence: no slew needed */
    env_gate(&v->e1, 1); env_gate(&v->e2, 1);
    lfo_start(&v->l[0], &P->lfo[0], 0x9e3779b9u ^ (unsigned)(f * 1000.0f)); lfo_start(&v->l[1], &P->lfo[1], 0x85ebca6bu ^ (unsigned)(f * 777.0f));
    for (k = 0; k < NU; k++) {
        v->p1[k] = FGT0(P->phr1) ? frac1(P->ph1 + P->phr1 * rnd01()) : P->ph1;   /* each unison voice draws its own */
        v->q1p[k] = v->p1[k];
    }
    v->p2 = FGT0(P->phr2) ? frac1(P->ph2 + P->phr2 * rnd01()) : P->ph2;
    v->q2p = v->p2;
    v->pms = v->p1[0];                                /* the sync master starts with osc 1 (exactly so without unison) */
    v->vel = 1.0f; v->note = 69.0f + 12.0f * log2f(f / 440.0f); v->rnd = mx_rnd();
    if (FGT0(P->fmkeep)) {                           /* FM KEEP's measure starts from the clean fundamental, so a note does not start with a doubled one */
        float ka, kb; keep_clean(P, &ka, &kb);
        for (k = 0; k < NU; k++) { v->keep[k][0] = v->keep[k][1] = ka; v->keep[k][2] = v->keep[k][3] = kb; }
    }
    v->eng = P->engine == ENG_GRAN && P->gsmp;
    if (v->eng) gvoice_on(&v->gv, P->gsmp, &P->gr, v->note, 77u + (unsigned)(f * 31.0f));
    else { v->fl[0].fenv = v->fl[1].fenv = 1.0f; }
}

/* a mono note that does not slide: the oscillators keep their phases, the envelopes start again */
static FMX_HOT2 void voice_retrig(voice_t *v, const patch_t *P, float f, float acc)
{
    int k;
    v->stage = 1; v->f = v->ft = f; v->pre = 1.0f; v->acc = acc;   /* the filter keeps its state: zeroing it clicked */
    if (!v->eng) v->fl[0].fenv = v->fl[1].fenv = 1.0f;
    env_gate(&v->e1, 1); env_gate(&v->e2, 1);                                      /* both envelopes restart from where they are */
    for (k = 0; k < 2; k++) if (P->lfo[k].retrig || P->lfo[k].envmode || FGT0(P->lfo[k].fade)) lfo_start(&v->l[k], &P->lfo[k], v->l[k].rs);
    v->note = 69.0f + 12.0f * log2f(f / 440.0f); v->rnd = mx_rnd();
    if (P->engine == ENG_GRAN && P->gsmp) v->gv.ratio = v->gv.ratio0 = exp2f((v->note - P->gsmp->root) / 12.0f);
}

/* glide to a new pitch from where the voice is now: the target, the key (KEY tracking) and the granular engine's root ratio
 * move at once, the pitch itself follows in time gt (0: it jumps) */
static FMX_HOT2 void voice_glide(voice_t *v, const patch_t *P, float from, float f, float gt)
{
    v->ft = f; v->gt = gt; v->f = FGT0(gt) ? from : f;
    v->note = 69.0f + 12.0f * log2f(f / 440.0f);
    if (P->engine == ENG_GRAN && P->gsmp) v->gv.ratio0 = exp2f((v->note - P->gsmp->root) / 12.0f);
}

static FMX_HOT2 void voice_release(voice_t *v)
{
    env_gate(&v->e1, 0); env_gate(&v->e2, 0);
    v->stage = 3;
}

static FMX_HOT2 float noise_gen(voice_t *v, int type)
{
    float w = rnd01() * 2.0f - 1.0f, o;
    switch (type) {
    case N_PINK:
        v->pk[0] = 0.99765f * v->pk[0] + w * 0.0990460f;
        v->pk[1] = 0.96300f * v->pk[1] + w * 0.2965164f;
        v->pk[2] = 0.57000f * v->pk[2] + w * 1.0526913f;
        o = (v->pk[0] + v->pk[1] + v->pk[2] + w * 0.1848f) * 0.3f;
        break;
    case N_BROWN:
        v->brown = (v->brown + 0.02f * w) / 1.02f;
        o = v->brown * 3.5f;
        break;
    case N_BRIGHT:
        o = (w - v->wprev) * 0.5f;
        break;
    default:
        o = w;
    }
    v->wprev = w;
    return o;
}

/* RATIO mode for osc 2: the frequencies an FM patch wants, as fractions of the note. Below 1 for subharmonic AM and RM
 * growls; 1.4 (7:5) and 3.5 (7:2) for bells; whole numbers up to 16 for the classic harmonic FM spectra. */
#define NRAT 27
static const float RATIOS[NRAT] = {0.25f, 1.0f / 3.0f, 0.5f, 2.0f / 3.0f, 0.75f, 1.0f, 1.25f, 4.0f / 3.0f, 1.4f, 1.5f, 2.0f, 2.5f, 3.0f, 3.5f,
                                   4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 9.0f, 10.0f, 11.0f, 12.0f, 13.0f, 14.0f, 15.0f, 16.0f};

static FMX_HOT2 float osc2_mult(const patch_t *P)
{
    if (P->o2ratio) { int r = P->rat2 < 0 ? 0 : P->rat2 >= NRAT ? NRAT - 1 : P->rat2; return RATIOS[r] * exp2f(P->fine2 / 1200.0f); }
    return exp2f((P->semi2 + P->fine2 * 0.01f) / 12.0f);
}

/* osc 1's clean fundamental: a sin + b cos of its phase (for FM KEEP) */
static inline __attribute__((always_inline)) void keep_clean(const patch_t *P, float *ka, float *kb)
{
    *ka = 0.0f; *kb = 0.0f;
    switch (P->wf1) {
    case W_SAW: *ka = -2.0f / PI_F; break;
    case W_PULSE: *ka = 2.0f * (1.0f - cosf(TWO_PI * P->pw1)) / PI_F; *kb = 2.0f * sinf(TWO_PI * P->pw1) / PI_F; break;
    case W_TRI: *kb = -8.0f / (PI_F * PI_F); break;
    default: *ka = 1.0f;
    }
}

/* One step of the oscillator section at sample rate fs (FS times the oversampling).
 *
 * SYNC: osc 1 is the master. A phase that runs at the note's own pitch (the middle of osc 1's unison) resets osc 2
 * each time it wraps, so osc 2 repeats at the note's period whatever its own tuning, and the jump of the reset is
 * band-limited like any other step. As a modulator that is useful: a synced osc 2 detuned or swept still gives FM, AM
 * and RM spectra locked to the note.
 *
 * Osc 2 modulates osc 1 three ways, each with its own amount, usable together. MODWAVE picks what osc 2 hands over:
 * 0 the sine of its phase (clean, little aliasing), 1 its waveform (harsher; the products alias more, OSC_OS helps).
 *   FM  phase modulation of osc 1 by FM cycles (FM 0.5 is an index of pi). FMSRC 1 takes osc 2 as the modulator,
 *       FMSRC 0 the separate sine at FMRATIO times the note (as before).
 *   AM  osc 1 times (1 - AM/2 (1 - m)): at 1 the carrier swings between silence and full level, the sidebands 6 dB under it.
 *   RM  osc 1 times (1 - RM + RM m): at 1 a true ring modulator, the carrier gone, only the sum and difference left.
 * All of osc 1's unison voices are modulated alike. Osc 2 is worked out first (it only needs osc 1's master phase),
 * so the modulations use osc 2 of the same sample; a cross modulation still uses the other's value from the step before. */
static FMX_HOT float osc_step(voice_t *v, const patch_t *P, float fs)
{
    int n = P->uni < 1 ? 1 : P->uni > g_uni_cap ? g_uni_cap : P->uni, k;
    float ifs, d1c;
    if (fbits(v->f) != v->ifk_f || fbits(fs) != v->ifk_s) { v->ifk_f = fbits(v->f); v->ifk_s = fbits(fs); v->ifs = v->f / fs; }
    ifs = v->ifs;                                               /* (the same f / fs, divided only when the pitch or the rate changes:
                                                                 * a division is the slowest of the processor's float steps) */
    d1c = ifs;                                            /* osc 1 at the note: the sync master */
    float d2 = ifs * v->o2m;
    float dm = ifs * P->fmratio, beta = P->fm;
    float o1, o2, sum = 0.0f, p2n, q2, tm = 0.0f, xs = 0.0f, pmn, mod, fmv, s2;
    int wrapped = 0;
    int xon = FGT0(P->xm12) || FGT0(P->xm21);
    int sync_on = P->sync && !xon;                    /* a cross modulation turns the sync off */
    float c2 = P->xm12 * v->x1, c1 = P->xm21 * v->x2; /* the other oscillator's value from the step before */

    /* osc 2's waveform only when something hears it: its level, or a modulation or cross modulation that takes the waveform
     * (its phase always runs, for the sync, the sine and a later turn up). Its steps and band-limiting were a fifth of a plain voice. */
    int use2 = FNZ(P->lvl2) || (P->modwave && (FGT0(P->am) || FGT0(P->rm) || (FNZ(beta) && P->fmsrc))) || (FGT0(P->xm21) && P->xsrc);
    if (FNZ(beta) && !P->fmsrc) { v->pm += dm; v->pm -= ffl(v->pm); }   /* the separate FM sine (only when it is the modulator) */

    /* osc 1's master phase: where it wraps in this sample */
    pmn = v->pms + d1c;
    if (FGE1(pmn)) { pmn -= 1.0f; wrapped = 1; tm = pmn / d1c; }   /* tm: how much of the sample lies after the wrap */
    v->pms = pmn;

    /* osc 2: reset by osc 1 when SYNC is on */
    p2n = v->p2 + d2;
    if (sync_on && wrapped) {
        float tA = 1.0f - tm, pevt = v->p2 + tA * d2, J;
        p2n = tm * d2; q2 = p2n;
        if (use2) {
            EMIT_CROSSINGS(&v->b2, P->wf2, P->pw2, v->q2p, pevt, 0.0f, tA);
            J = wv(P->wf2, 0.0f, P->pw2) - wv(P->wf2, pevt - ffl(pevt), P->pw2);
            bl_step(&v->b2, J, tm);
            EMIT_CROSSINGS(&v->b2, P->wf2, P->pw2, 0.0f, q2, tA, 1.0f);
        }
        v->p2 = p2n; v->q2p = q2;
    } else {
        float fl;
        q2 = p2n + c2;
        if (use2) EMIT_CROSSINGS(&v->b2, P->wf2, P->pw2, v->q2p, q2, 0.0f, 1.0f);
        fl = ffl(p2n);
        v->p2 = p2n - fl; v->q2p = q2 - fl;
    }
    if (use2) o2 = bl_out(&v->b2, wv(P->wf2, q2 - ffl(q2), P->pw2));   /* one sample late, like osc 1's output */
    else { o2 = 0.0f; v->b2.prev = v->b2.cur = 0.0f; }
    {   /* osc 2's sine and the separate FM sine only when something reads them (two sines a sample for nothing, before) */
        int use_mod = FGT0(P->am) || FGT0(P->rm) || (FNZ(beta) && P->fmsrc);
        s2 = (use_mod && !P->modwave) || (FGT0(P->xm21) && !P->xsrc) ? sinf(TWO_PI * q2) : 0.0f;
    }
    mod = P->modwave ? o2 : v->m2d;                   /* the sine, one sample late too, so it lines up with osc 1's output */
    v->m2d = s2;
    fmv = FZ(beta) ? 0.0f : P->fmsrc ? mod : sinf(TWO_PI * v->pm);

    /* FM KEEP: phase modulation takes energy out of osc 1's fundamental, and at some depths all of it (with a sine modulator the
     * carrier crosses zero at FM 0.38): a deep FM on a bass note then goes hollow at once. KEEP swaps the fundamental of each
     * unison voice for the unmodulated one: it measures the fundamental actually there (the voice's output demodulated in phase
     * with its own cycle, through a two-pole low-pass at 8 Hz) and adds KEEP x (clean - measured). It works for any modulator,
     * ratio or mix of FM, AM and RM, and at FM 0 it adds nothing. */
    float ka = v->ka, kb = v->kb, kc = FGT0(P->fmkeep) ? v->kc : 0.0f;

    /* osc 1: unison voices */
    for (k = 0; k < n; k++) {
        float d1 = ifs * v->dtm[k];
        float pnew = v->p1[k] + d1, q0 = v->q1p[k], q1, ok, fl;
        float pold = v->p1[k];
        bl_t *b = &v->b1[k];
        q1 = pnew + beta * fmv + c1;
        EMIT_CROSSINGS(b, P->wf1, P->pw1, q0, q1, 0.0f, 1.0f);
        fl = ffl(pnew);
        v->p1[k] = pnew - fl; v->q1p[k] = q1 - fl;
        ok = bl_out(b, wv(P->wf1, q1 - ffl(q1), P->pw1));
        if (UNLIKELY(FGT0(kc))) {                    /* the output is one sample late: its phase is the one before this step */
            float sn = sinf(TWO_PI * pold), cs = cosf(TWO_PI * pold), *kq = v->keep[k];
            kq[0] += kc * (2.0f * ok * sn - kq[0]); kq[1] += kc * (kq[0] - kq[1]);
            kq[2] += kc * (2.0f * ok * cs - kq[2]); kq[3] += kc * (kq[2] - kq[3]);
            ok += P->fmkeep * ((ka - kq[1]) * sn + (kb - kq[3]) * cs);
        }
        sum += ok;
        if (UNLIKELY(FGT0(P->xm12))) xs += P->xsrc ? ok : sinf(TWO_PI * q1);
    }
    v->x1 = n == 1 ? xs : xs / (float)n;              /* (x / 1 is x: no division for one voice) */
    v->x2 = FGT0(P->xm21) ? (P->xsrc ? o2 : s2) : 0.0f;

    o1 = n == 1 ? sum : sum / g_sqn[n];                /* (sqrt(1) is 1 exactly, on the PC and on the FM-1) */
    if (FGT0(P->am)) o1 *= 1.0f - 0.5f * P->am * (1.0f - mod);
    if (FGT0(P->rm)) o1 *= 1.0f - P->rm + P->rm * mod;
    {   /* two buses: what goes to filter 1 and what goes to filter 2, by each oscillator's balance */
        float y1 = P->lvl1 * o1, y2 = P->lvl2 * o2, A, B;
        A = (1.0f - P->bal1) * y1 + (1.0f - P->bal2) * y2;
        B = P->bal1 * y1 + P->bal2 * y2;
        if (FGT0(P->wfold)) {                        /* the chaos oscillator's waveform route: a fold, at the oversampled rate, on each bus */
            float gn = (1.0f + 3.0f * P->wfold) * (1.0f / 1.5f);
            A = 1.5f * fold(A * gn);
            if (FNZ(B)) B = 1.5f * fold(B * gn);
        }
        v->ob = B;
        return A;
    }
}

/* The oscillator section at n times the rate, cascaded half-band decimators down to the base rate. */
static FMX_HOT float osc_dec(voice_t *v, const patch_t *P, int n, int lvl, float fs)
{
    float a, b, aB, bB;
    int two = FGT0(P->bal1) || FGT0(P->bal2);         /* the second bus is decimated only when something goes to filter 2 */
    if (n <= 1) return osc_step(v, P, fs);
    a = osc_dec(v, P, n / 2, lvl + 1, fs); aB = v->ob;
    b = osc_dec(v, P, n / 2, lvl + 1, fs); bB = v->ob;
    v->ob = two ? hb_dn(&v->dec2[lvl], lvl, aB, bB) : 0.0f;
    return hb_dn(&v->dec[lvl], lvl, a, b);
}

/* ------------------------------------------------------------ filter 303 --- */
static FMX_HOT2 float flt_303(filt_t *f, const filt_p *p, float acc, float x)
{
    float G, G2, G4, k, S, u, y1, y2, y3, y4, hp;
    if (--f->cr < 0 || f->cm != 100) {                                /* the coefficients, at the control rate */
        float oct = p->envmod * 4.0f * (1.0f + 0.5f * acc);
        float fc = p->cut * exp2f(oct * f->fenv);
        float res = p->res * (1.0f + 0.15f * acc), g, dec;
        f->cr = CR - 1; f->cm = 100;
        if (res > 1.0f) res = 1.0f;
        if (fc > 18000.0f) fc = 18000.0f;
        if (fc < 10.0f) fc = 10.0f;
        g = tanf(PI_F * fc / FS);
        G = g / (1.0f + g);
#ifdef K_LEGACY
        k = res * 3.9f;                               /* the first version: 4 is self-oscillation of the linear ladder */
        hp = p->hp;
#else
        {   /* The high-pass in the feedback turns the loop a little ahead, so the phase only reaches -180 degrees
             * above the cutoff, where the ladder has less gain: with a fixed k the resonance was capped, and
             * more so the lower the cutoff. Here the corner of the high-pass follows the cutoff (at most 8 % of
             * it, FHPR) and k is opened up to where the loop would just oscillate (RES 1 = 96 % of that). */
            float x1 = 1.0f, ph, l4;
            int it;
            hp = p->hp < p->hpr * fc ? p->hp : p->hpr * fc;
            for (it = 0; it < 3; it++) {
                ph = atanf(hp / (x1 * fc));
                x1 = tanf(0.25f * (PI_F + ph));
            }
            l4 = 1.0f / ((1.0f + x1 * x1) * (1.0f + x1 * x1));
            k = res * 0.96f * sqrtf(x1 * x1 * fc * fc + hp * hp) / (l4 * x1 * fc);
        }
#endif
        dec = p->decay * (1.0f - 0.6f * acc);
        if (dec < 0.005f) dec = 0.005f;
        f->cg = G; f->ck = k;
        f->c[0] = 1.0f - expf(-TWO_PI * hp / FS);
        f->cdm = expf(-3.0f / (dec * FS));            /* FDECAY: time to fall to 5 % */
    }
    G = f->cg; k = f->ck;
    G2 = G * G; G4 = G2 * G2;
    S = (1.0f - G) * (G2 * G * f->s[0] + G2 * f->s[1] + G * f->s[2] + f->s[3]);
    u = (x - k * (S - f->lps)) / (1.0f + k * G4);     /* the loop solved with no delay, the low-pass of the
                                                         feedback high-pass one sample old */
    u = tanh_a(p->drive * u) / p->drive;            /* a soft clip into the ladder, unity for small signals (test26: inline, a call fewer) */
    y1 = G * u + (1.0f - G) * f->s[0];
    y2 = G * y1 + (1.0f - G) * f->s[1];
    y3 = G * y2 + (1.0f - G) * f->s[2];
    y4 = G * y3 + (1.0f - G) * f->s[3];
    f->s[0] = 2.0f * y1 - f->s[0]; f->s[1] = 2.0f * y2 - f->s[1];
    f->s[2] = 2.0f * y3 - f->s[2]; f->s[3] = 2.0f * y4 - f->s[3];
    f->lps += f->c[0] * (y4 - f->lps);
    f->fenv *= f->cdm;
    return y3;
}

/* ------------------------------------------------------ multimode filter --- */
/* A zero-delay-feedback state variable filter (trapezoidal integrators), LP, BP, HP or notch. The 24 dB slope is
 * two stages in series: a first one with a fixed gentle Q and a second one that carries the resonance. The
 * band-pass integrator is limited softly, so a high resonance rings and then settles at a fixed level instead of
 * growing without bound. RES is exponential in Q: 0 is Q 0.5, 0.5 about Q 7, 1 about Q 100. */
static inline __attribute__((always_inline)) float svf_sat(float x) { return 1.5f * tanh_a(x * (1.0f / 1.5f)); }   /* (test19: inline, a call fewer, two with tanh's, each stage and sample) */

/* a stage's three coefficients for g and k, worked out with the others (test19: the stage did it every sample, a division) */
static FMX_HOT2 __attribute__((noinline)) void svf_k(float *a, float g, float k) { a[0] = 1.0f / (1.0f + g * (g + k)); a[1] = g * a[0]; a[2] = g * a[1]; }
static inline __attribute__((always_inline)) float svf_stage(float *st, int mode, const float *a, float k, float x)   /* (test26: inline: a call a stage was 18 cycles on the FM-1) */
{
    float a1 = a[0], a2 = a[1], a3 = a[2];
    float v3 = x - st[1], v1 = a1 * st[0] + a2 * v3, v2 = st[1] + a2 * st[0] + a3 * v3;
    st[0] = svf_sat(2.0f * v1 - st[0]);
    st[1] = 2.0f * v2 - st[1];
    switch (mode) {
    case FM_LP: return v2;
    case FM_BP: return k * v1;                       /* unity gain at the centre for any Q */
    case FM_HP: return x - k * v1 - v2;
    default:    return x - k * v1;
    }
}

/* One scream resonator: a very high-Q resonator that rings at fc. Its output is brought to a fixed level by a
 * follower and clipped hard, so it turns into a square-ish wave with odd harmonics whatever the level of the
 * note. st: the two integrator states, env: the level follower.
 * RING (0 to 1) sets how far that follower may lift a fading signal. Below 0.7 its floor is raised (up to about the level
 * of a full input at 0), so a dying note is no longer pulled back up to full level: the tail follows the note down while
 * the loud parts still scream. 0.7 is the scream as first made (it holds a release at full level almost to the end). Above
 * 0.7 the resonator's own damping is taken away as well, down to none at 1: it rings on by itself, a feedback howl that
 * outlasts the note for as long as the voice sounds. */
typedef struct { float k0, fl, a1, a2, a3; } scr_c;      /* a scream resonator's coefficients (a1..a3: svf_k's, of its g and k) */
static FMX_HOT2 void scream_coef(scr_c *c, float fc, float res, float ring)
{
    float g = tanf(PI_F * (fc > 18000.0f ? 18000.0f : fc) / FS), k;
    c->k0 = 2.0f * powf(0.0015f, res); k = c->k0;
    c->fl = 1e-4f;
    if (ring < 0.7f) c->fl = 1e-4f * powf(3000.0f, (0.7f - (ring < 0.0f ? 0.0f : ring)) / 0.7f);
    else if (ring > 0.7f) k = c->k0 * (1.0f - (fminf(ring, 1.0f) - 0.7f) / 0.3f);
    svf_k(&c->a1, g, k);
}
static FMX_HOT float scream_res(float st[2], float *env, const scr_c *c, float ring, float x)
{
    const float lim = 1.5f;
    float a1 = c->a1, a2 = c->a2, a3 = c->a3, v3, v1, v2, y, ay;
    if (ring > 0.95f) x += 1e-6f * (rnd01() - 0.5f);   /* a breath of noise, so that an undamped resonator can start on its own (below
                                                       * 0.95 it still dies away, and the follower would lift the breath into a hiss) */
    v3 = x - st[1]; v1 = a1 * st[0] + a2 * v3; v2 = st[1] + a2 * st[0] + a3 * v3;
    st[0] = lim * tanh_a((2.0f * v1 - st[0]) / lim);
    st[1] = 2.0f * v2 - st[1];
    y = v1 * c->k0;                                   /* the band-pass only (scaled as at full damping, so the level does not jump with RING) */
    ay = fabsf(y);
    *env += (ay > *env ? 0.02f : 0.0004f) * (ay - *env);
    return tanhf(8.0f * y / (*env + c->fl));
}

/* The scream: two such resonators in parallel on the same input. The cutoff is the higher one; the lower one sits
 * at RATIO times the cutoff (0.1 to 1; a ratio that is not a simple fraction gives two peaks that do not belong to one
 * harmonic series, a vocal, formant-like character). The two are summed with LEV2 as the level of the higher one
 * and clipped again so that they modulate each other, then a 12 dB low-pass above both. RES sets Q
 * (exponentially, up to Q 330), FDRIVE how hard the input hits the resonators, RING how the resonance holds on. */
static FMX_HOT2 float scream_filter(float st[][2], const scr_c *c, const float *gl, float drive, float lev2, float ring, float x)
{   /* c: the lower resonator's coefficients, then the higher one's; gl: the low-pass above both */
    float y1, y2, y;
    x = 0.3f * tanhf(drive * x);
    y1 = scream_res(st[0], &st[2][0], &c[0], ring, x);
    y2 = scream_res(st[3], &st[2][1], &c[1], ring, x);
    y = tanhf(0.9f * (y1 + lev2 * y2));
    return svf_stage(st[1], FM_LP, gl, 1.0f, y);   /* (gl: the low-pass's svf_k) */
}

static FMX_HOT2 void notch_coef(float *gl, float *gh, float fc, float width)
{
    float R = exp2f(0.5f * width);
    *gl = tanf(PI_F * (fc / R < 10.0f ? 10.0f : fc / R > 18000.0f ? 18000.0f : fc / R) / FS);
    *gh = tanf(PI_F * (fc * R < 10.0f ? 10.0f : fc * R > 18000.0f ? 18000.0f : fc * R) / FS);
}
/* (test26: svf_stage's low-pass and high-pass written out here, the same sums in the same order: the FM-1 measured a call
 * at 18 cycles and a turn of a loop at 7, and the double notch at 24 dB made eight of each a sample) */
static inline __attribute__((always_inline)) float svf_lp_i(float *st, float a1, float a2, float a3, float x)
{
    float v3 = x - st[1], v1 = a1 * st[0] + a2 * v3, v2 = st[1] + a2 * st[0] + a3 * v3;
    st[0] = svf_sat(2.0f * v1 - st[0]);
    st[1] = 2.0f * v2 - st[1];
    return v2;
}
static inline __attribute__((always_inline)) float svf_hp_i(float *st, float a1, float a2, float a3, float k, float x)
{
    float v3 = x - st[1], v1 = a1 * st[0] + a2 * v3, v2 = st[1] + a2 * st[0] + a3 * v3;
    st[0] = svf_sat(2.0f * v1 - st[0]);
    st[1] = 2.0f * v2 - st[1];
    return x - k * v1 - v2;
}
static FMX_HOT2 float notch_band(float st[][2], const float *al, const float *ah, float kk, int n, float x)
{   /* al, ah: the low-pass's and the high-pass's svf_k */
    float yl, yh, l1 = al[0], l2 = al[1], l3 = al[2], h1 = ah[0], h2 = ah[1], h3 = ah[2];
    yl = svf_lp_i(st[0], l1, l2, l3, x);
    yh = svf_hp_i(st[2], h1, h2, h3, kk, x);
    if (n > 1) {
        yl = svf_lp_i(st[1], l1, l2, l3, yl);
        yh = svf_hp_i(st[3], h1, h2, h3, kk, yh);
    }
    return yl + yh;
}

/* The multimode's coefficients for its mode (test19: each stage's svf_k here, not its division every sample; c holds only
 * what the sample reads):
 *   SCREAM: the two resonators (scr_c, 5 each), then the low-pass's svf_k (its corner an octave over the cutoff)
 *   NOTCH, DNOTCH: the damping, then each band's low-pass and high-pass svf_k
 *   BP: the peak's amount, then the high-pass's, the low-pass's and the peak's svf_k
 *   the others: the gentle first stage's svf_k and the resonant one's */
static FMX_HOT2 __attribute__((noinline)) void svf_coef(filt_t *f, const filt_p *p, float fc)
{
    float *c = f->c;
    if (p->mode == FM_SCREAM) {
        float top = fc * 2.0f;
        scream_coef((scr_c *)&c[0], fc * p->ratio, p->res, p->ring);
        scream_coef((scr_c *)&c[5], fc, p->res, p->ring);
        svf_k(&c[10], tanf(PI_F * (top > 18000.0f ? 18000.0f : top) / FS), 1.0f);
    } else if (p->mode == FM_NOTCH || p->mode == FM_DNOTCH) {
        float gl, gh;
        c[0] = 1.414f * powf(0.15f, p->res);
        if (p->mode == FM_NOTCH) { notch_coef(&gl, &gh, fc, p->width); svf_k(&c[1], gl, c[0]); svf_k(&c[4], gh, c[0]); }
        else {
            float sp = exp2f(0.5f * p->spread);
            notch_coef(&gl, &gh, fc / sp, p->width); svf_k(&c[1], gl, c[0]); svf_k(&c[4], gh, c[0]);
            notch_coef(&gl, &gh, fc * sp, p->width); svf_k(&c[7], gl, c[0]); svf_k(&c[10], gh, c[0]);
        }
    } else if (p->mode == FM_BP) {
        float h = exp2f(-0.5f * p->width), l = exp2f(0.5f * p->width);
        svf_k(&c[1], tanf(PI_F * (fc * h < 10.0f ? 10.0f : fc * h) / FS), 1.414f);
        svf_k(&c[4], tanf(PI_F * (fc * l > 18000.0f ? 18000.0f : fc * l) / FS), 1.414f);
        c[0] = 0.5f / f->ck - 0.25f;
        svf_k(&c[7], f->cg, f->ck);
    } else { svf_k(&c[0], f->cg, 1.2f); svf_k(&c[3], f->cg, f->ck); }
}
static FMX_HOT2 float flt_svf(filt_t *f, const filt_p *p, float x)   /* (test26: in the pool, with its stages inline: the fast RAM is full) */
{
    float k, y;
    if (--f->cr < 0 || f->cm != p->mode) {           /* the coefficients, at the control rate (and at once for a new mode) */
        float fc = p->cut * exp2f(p->envmod * 4.0f * f->fenv);
        f->cr = CR - 1; f->cm = p->mode;
        if (fc > 18000.0f) fc = 18000.0f;
        if (fc < 10.0f) fc = 10.0f;
        f->cg = tanf(PI_F * fc / FS);
        f->ck = 2.0f * powf(0.005f, p->res);
        f->cdm = expf(-3.0f / (p->decay * FS + 1.0f));
        FMX_FAR(svf_coef)(f, p, fc);
    }
    k = f->ck;
    x = tanh_a(p->drive * x) / p->drive;
    if (p->mode == FM_SCREAM) {
        y = scream_filter(f->sv, (const scr_c *)&f->c[0], &f->c[10], p->drive, p->lev2, p->ring, x);
        f->fenv *= f->cdm;
        return y;
    }
    if (p->mode == FM_NOTCH || p->mode == FM_DNOTCH) {
        /* A low-pass and a high-pass in parallel, FWIDTH octaves apart around the centre: the low-pass corner
         * below the centre, the high-pass corner above it, so what lies between them is rejected. Each flank is
         * 12 or 24 dB/oct, and the deeper the flank, the deeper the dip in the middle. RES lowers the damping
         * of the two edge filters, which puts a peak at each edge of the rejected band. The double notch is two
         * of these in series, their centres FSPREAD octaves apart around the cutoff. */
        int n = p->slope >= 24 ? 2 : 1;
        y = notch_band(f->sv, &f->c[1], &f->c[4], f->c[0], n, x);
        if (p->mode == FM_DNOTCH) y = notch_band(f->sv + 4, &f->c[7], &f->c[10], f->c[0], n, y);
        f->fenv *= f->cdm;
        return y;
    }
    if (p->mode == FM_BP) {    /* a high-pass and a low-pass in series, FWIDTH octaves apart around the centre,
                                 * each flank 12 or 24 dB/oct; the resonance is a peaking band-pass at the centre */
        int n = p->slope >= 24 ? 2 : 1, i;
        y = x;
        for (i = 0; i < n; i++) y = svf_stage(f->sv[i], FM_HP, &f->c[1], 1.414f, y);
        for (i = 0; i < n; i++) y = svf_stage(f->sv[2 + i], FM_LP, &f->c[4], 1.414f, y);
        if (FGT0(f->c[0])) y += f->c[0] * svf_stage(f->sv[4], FM_BP, &f->c[7], k, y);
        f->fenv *= f->cdm;
        return y;
    }
    if (p->slope >= 24) {
        y = svf_stage(f->sv[0], p->mode, &f->c[0], 1.2f, x);
        y = svf_stage(f->sv[1], p->mode, &f->c[3], k, y);
    } else {
        y = svf_stage(f->sv[1], p->mode, &f->c[3], k, x);
    }
    f->fenv *= f->cdm;
    return y;
}

/* ------------------------------------------------------------ comb filter --- */
/* A comb filter on a fractional delay line (a first-order allpass interpolates, so the pitch stays true
 * and the highs are not dulled). The cutoff is the frequency of the lowest peak above DC:
 *   FB    feedback, positive: peaks at the cutoff and all its multiples, a resonator tuned to a pitch;
 *   FBNEG feedback, negative: peaks at the odd multiples only, hollow, an octave lower in feel (the delay is
 *         twice as long as FB for the same cutoff);
 *   FF    feedforward, positive: peaks at the multiples, notches halfway between, a flanger's comb;
 *   FFNEG feedforward, negative: notches at the multiples (and at DC), peaks between.
 * RES is the amount (feedback up to 0.99, feedforward up to 1). FDAMP is a low-pass in the feedback loop that makes
 * the highs die away first (a string). The loop's own delay, the damping filter's included, is taken out of the
 * delay line so the peak lands on the cutoff. The output is scaled to keep the level of noise about the same. */
static inline FMX_HOT2 short cb_q(float v)              /* to 16 bits, rounded, held to +-1.5 */
{
    v *= CBS;
    v = v > 32767.0f ? 32767.0f : v < -32767.0f ? -32767.0f : v;
    return (short)(v + (v < 0.0f ? -0.5f : 0.5f));
}
static FMX_HOT2 float flt_comb(filt_t *f, const filt_p *p, float x)
{
    float fc = p->cut * exp2f(p->envmod * 4.0f * f->fenv), g, a, lf, D, Dl, d, aa, s, y;
    int mode = p->cmode, neg = (mode == CM_FBNEG || mode == CM_FFNEG), fb = (mode == CM_FB || mode == CM_FBNEG), N, rd;
    if (--f->cr < 0 || f->cm != 200 + mode) {      /* the damping, the loop gain and the level, at the control rate */
        f->cr = CR - 1; f->cm = 200 + mode;
        g = p->res * (fb ? 0.99f : 1.0f);
        a = 1.0f - expf(-TWO_PI * p->damp / FS);
        f->cg = g; f->c[0] = a; f->c[1] = fb ? (1.0f - a) / a : 0.0f;
        f->c[2] = fb ? sqrtf(1.0f - g * g) : 1.0f / sqrtf(1.0f + g * g);
        f->cdm = expf(-3.0f / (p->decay * FS + 1.0f));
    }
    g = f->cg; a = f->c[0]; lf = f->c[1];
    if (fc < 20.0f) fc = 20.0f;
    D = FS / fc * (neg ? 0.5f : 1.0f);
    Dl = D - lf;
    if (Dl < 2.0f) Dl = 2.0f;
    if (Dl > (float)(CBN - 10)) Dl = (float)(CBN - 10);
    N = (int)floorf(Dl - 0.5f);
    d = Dl - (float)N;
    aa = (1.0f - d) / (1.0f + d);
    rd = f->cbw - N; if (rd < 0) rd += CBN;
    s = (float)f->cb[rd] * (1.0f / CBS);
    y = aa * s + f->apx - aa * f->apy;
    f->apx = s; f->apy = y;
    if (fb) {
        f->cdl += a * (y - f->cdl);
        y = x + (neg ? -g : g) * f->cdl;
        f->cb[f->cbw] = cb_q(1.5f * tanhf(y * (1.0f / 1.5f)));
    } else {
        f->cb[f->cbw] = cb_q(x);
        y = x + (neg ? -g : g) * y;
    }
    f->cbw = f->cbw + 1 >= CBN ? 0 : f->cbw + 1;
    f->fenv *= f->cdm;
    return y * f->c[2];
}

/* ------------------------------------------------------- granular engine --- */
static FMX_HOT2 float grnd(gvoice_t *v) { v->rs ^= v->rs << 13; v->rs ^= v->rs >> 17; v->rs ^= v->rs << 5; return (float)(v->rs >> 8) / 8388608.0f - 1.0f; }

static FMX_HOT2 float gread(const gsample_t *s, float pos)       /* cubic Hermite read, looped */
{
    int i = (int)floorf(pos), n = s->n;
    float f = pos - (float)i, a, b, c, d;
    int i0, i2, i3;
    if (i < 0 || i >= n) { i %= n; if (i < 0) i += n; }   /* a division only when the position has left the sample */
    i0 = i ? i - 1 : n - 1; i2 = i + 1 < n ? i + 1 : i + 1 - n; i3 = i + 2 < n ? i + 2 : i + 2 - n;
    if (s->pcm) { a = (float)s->pcm[i0]; b = (float)s->pcm[i]; c = (float)s->pcm[i2]; d = (float)s->pcm[i3]; }
    else { a = s->d[i0]; b = s->d[i]; c = s->d[i2]; d = s->d[i3]; }
    b += 0.5f * f * (c - a + f * (2.0f * a - 5.0f * b + 4.0f * c - d + f * (3.0f * (b - c) + d - a)));
    return s->pcm ? b * (1.0f / 32768.0f) : b;
}

static FMX_HOT2 void gvoice_on(gvoice_t *v, const gsample_t *s, const gran_p *p, float note, unsigned int seed)
{
    int k;
    for (k = 0; k < GRN; k++) v->g[k].on = 0;
    v->active = 0;
    v->ratio = v->ratio0 = exp2f((note - s->root) / 12.0f);
    v->scanpos = p->pos * (float)s->n; v->timer = 0.0f; v->gate = 1; v->env = 0.0f; v->rs = seed ? seed : 1u;
    v->maxactive = 0; v->ovl = 0.0f;
    wzero(v->fl, sizeof v->fl); v->fl[0].fenv = v->fl[1].fenv = 1.0f;   /* the filters start clean, their own cutoff envelopes from the top */
    v->gcd = 0.0f;                                    /* (the guard's make-up level, gvoice_grains: from nothing) */
    wzero(&v->os, sizeof v->os);
}

/* THE GRANULAR ENGINE'S FILTERS: two slots of their own, each OFF or the multimode filter in any of its modes (LP, BP, HP,
 * notch, double notch), the scream or (test28) the comb; no 303. They work on the sum of the grains (one filter per slot per voice,
 * whatever the number of grains). GBAL sends that sum to filter 2 (0 all to filter 1, 1 all to filter 2); GROUTE SERIAL or
 * PARALLEL as in the subtractive engine: in series what is sent to filter 2 skips filter 1, in parallel the two outputs add.
 * AND ITS DISTORTION: the subtractive's eight (GDIST, GDRIVE, GMIX, GDCHAR, GOVERSAMPLE), at the same three places (GDISTPOS):
 * filter 1's input (PRE), filter 2's input (MID: in series between the two, in parallel on filter 2's branch only), the output
 * (POST). Distortion before filtering, as in the subtractive, is the grains' sum, not each grain. */
static FMX_HOT2 float gran_dist(gvoice_t *v, const gran_p *p, float x)
{
    static patch_t DD[2];                             /* the subtractive's distortion reads its settings from a patch (one a core) */
    patch_t *D = &DD[v->core & 1];
    D->dist = p->gdist; D->drive = p->gdrive; D->mix = p->gmix; D->dchar = p->gdchar; D->oversample = p->goversample;
    return dist_proc(D, &v->os, x);
}
static FMX_HOT2 float gran_filter(gvoice_t *v, const gran_p *p, float x, int skip)
{   /* skip: the slot gone after the effects (POST FX), passed straight through */   /* (the same places as the subtractive's: PRE before both filters, MID between them in series, POST after both;
     * GINV puts filter 2 first) */
    float A, B, ya;
    const filt_p *fa, *fb;
    filt_t *sa, *sb;
    int d = p->gdist != D_OFF, par = p->groute == RT_PARALLEL, dp = p->gdistpos == DP_MID && par ? DP_PRE : p->gdistpos;
    if (p->gf1.type == F_OFF && p->gf2.type == F_OFF && !d) return x;
    if (d && dp == DP_PRE) x = gran_dist(v, p, x);
    A = (1.0f - p->gbal) * x; B = p->gbal * x;
    if (p->ginv) { float t = A; A = B; B = t; fa = &p->gf2; sa = &v->fl[1]; fb = &p->gf1; sb = &v->fl[0]; }
    else { fa = &p->gf1; sa = &v->fl[0]; fb = &p->gf2; sb = &v->fl[1]; }
    if (UNLIKELY(skip)) { const filt_p *mv = skip == FP_F1 ? &p->gf1 : &p->gf2; if (fa == mv) fa = &FP_NONE; else fb = &FP_NONE; }
    ya = fa->type == F_SVF ? flt_svf(sa, fa, A) : fa->type == F_COMB ? flt_comb(sa, fa, A) : A;
    if (!par) {
        x = ya + B;
        if (d && dp == DP_MID) x = gran_dist(v, p, x);
        x = fb->type == F_SVF ? flt_svf(sb, fb, x) : fb->type == F_COMB ? flt_comb(sb, fb, x) : x;
    } else x = ya + (fb->type == F_SVF ? flt_svf(sb, fb, B) : fb->type == F_COMB ? flt_comb(sb, fb, B) : B);
    if (d && dp == DP_POST) x = gran_dist(v, p, x);
    return x;
}
static void gfilt_default(filt_p *f)
{   /* the subtractive's filter 2 defaults, as a multimode low-pass, with the input drive at 0.5: the grain sum stays clean */
    memset(f, 0, sizeof *f);
    f->type = F_OFF; f->mode = FM_LP; f->slope = 24; f->width = 2.0f; f->spread = 2.0f; f->ratio = 0.42f; f->lev2 = 0.4f; f->damp = 8000.0f;
    f->cut = 1000.0f; f->res = 0.5f; f->envmod = 0.0f; f->decay = 0.3f; f->drive = 0.5f; f->hp = 120.0f; f->hpr = 0.08f; f->ring = 0.35f;
}

/* The grains that sound are kept together at the start of the list (g[0..active-1]): a grain that ends takes the last one's
 * place. Walking all 24 places and skipping the silent ones was a quarter of a dense cloud's time. g_grmax: how many grains
 * a voice may have at once (the guard lowers it before it cuts a voice). */
static int g_grmax = GRN;
/* the grains' sum for a sample (gvoice_grains): one loop round a grain, the way a grain that goes on falls straight back to
 * the top (test18: the old loop took three jumps there); shaped: a constant, so the window's SHAPE is tested once a sample */
static inline __attribute__((always_inline)) float grains_mix(gvoice_t *v, const gsample_t *s, const gran_p *p, const int shaped)
{
    const float shp = p->shape, fade = 0.5f - 0.45f * shp, ifade = 1.0f / fade;   /* (SHAPE's fades: worked out once a sample, not once a grain) */
    const short *pcm = s->pcm;
    grain_t *g = v->g, *ge = v->g + v->active, *gc = v->g + (g_grmax < GRN ? g_grmax : GRN);
    float out = 0.0f;
    while (g < ge) {
        float ph, w;
        w = 0.5f - 0.5f * g->wc;                                    /* Hann */
        { float c = g->wc * g->rc - g->ws * g->rs; g->ws = g->wc * g->rs + g->ws * g->rc; g->wc = c; }
        if (shaped) {                                              /* toward a trapezoid with short fades */
            float tz, sx, z;
            ph = (float)g->age * g->il;
            tz = ph < fade ? ph * ifade : (ph > 1.0f - fade ? (1.0f - ph) * ifade : 1.0f);
            /* 0.5 - 0.5 cos(pi tz) = 0.5 + 0.5 sin(pi (tz - 1/2)), the sine by its series to the 9th power (within 4e-6):
             * a cosine a grain and a sample was most of a dense cloud's time */
            sx = PI_F * (tz - 0.5f); z = sx * sx;
            tz = 0.5f + 0.5f * sx * (1.0f + z * (-1.0f / 6.0f + z * (1.0f / 120.0f + z * (-1.0f / 5040.0f + z * (1.0f / 362880.0f)))));
            w = (1.0f - shp) * w + shp * tz;
        }
        if (LIKELY(g->in && pcm)) {                                 /* inside the sample: the same cubic read, without the loop's checks */
            int i = (int)g->pos;
            const short *q = pcm + i;
            float f = g->pos - (float)i, a = (float)q[-1], b = (float)q[0], c = (float)q[1], d = (float)q[2];
            b += 0.5f * f * (c - a + f * (2.0f * a - 5.0f * b + 4.0f * c - d + f * (3.0f * (b - c) + d - a)));
            out += w * g->amp * (1.0f / 32768.0f) * b;
        } else out += w * g->amp * gread(s, g->pos);
        g->pos += g->inc; g->age++;
        if (UNLIKELY(g >= gc)) g->amp -= 1.0f / 256.0f;                 /* over the guard's cap (fmx_synth.c): it fades out in 6 ms */
        if (UNLIKELY(g->age >= g->len || g->amp <= 0.0f)) {             /* it ends: the last grain takes its place (and is worked on next) */
            g->on = 0;
            if (g != --ge) { *g = *ge; ge->on = 0; }
            continue;
        }
        g++;
    }
    v->active = (int)(ge - v->g);
    return out;
}
/* (each its own function: inside the voice's, the compiler made the two loops one again, and short of registers) */
static FMX_HOT2 __attribute__((noinline)) float grains_mix0(gvoice_t *v, const gsample_t *s, const gran_p *p) { return grains_mix(v, s, p, 0); }
static FMX_HOT2 __attribute__((noinline)) float grains_mix1(gvoice_t *v, const gsample_t *s, const gran_p *p) { return grains_mix(v, s, p, 1); }
static FMX_HOT2 __attribute__((noinline)) float gr_makeup(gvoice_t *v, const gran_p *p, float out)   /* (gvoice_grains, under the guard's cap) */
{
    float n = p->overlap < (float)GRN ? p->overlap : (float)GRN, t = n > (float)g_grmax ? sqrtf(n / (float)g_grmax) - 1.0f : 0.0f;
    v->gcd += 0.002f * (t - v->gcd);
    if (t == 0.0f && fabsf(v->gcd) < 1e-4f) v->gcd = 0.0f;
    return out * (1.0f + v->gcd);
}
static FMX_HOT float gvoice_grains(gvoice_t *v, const gsample_t *s, const gran_p *p, int spawn)
{
    int k, na = 0;
    float out = 0.0f, len = p->size * 0.001f * FS;
    float sr = gsr(s);
    if (fbits(p->scan) != v->sck_a || fbits(sr) != v->sck_b) { v->sck_a = fbits(p->scan); v->sck_b = fbits(sr); v->scd = p->scan * sr / FS; }
    v->scanpos += v->scd;                             /* (the same step, divided only when SCAN or the rate changes) */
    if (v->scanpos >= (float)s->n) v->scanpos -= (float)s->n;
    v->timer -= 1.0f;
    if (v->timer <= 0.0f && spawn) {
        float period = len / p->overlap;
        k = v->active;
        if (k < GRN && k < g_grmax) {
            grain_t *g = &v->g[k];
            v->active = k + 1;
            int rv = (grnd(v) * 0.5f + 0.5f) < p->rev;
            float cents = p->pitchr * grnd(v), inc = sr / FS * v->ratio * exp2f(cents / 1200.0f);
            float start = v->scanpos + p->posmod * (float)s->n + p->spray * 0.001f * sr * grnd(v);   /* POS's modulation moves where each new grain starts */
            g->on = 1; g->age = 0; g->len = (int)len; g->amp = 1.0f;
            g->il = 1.0f / (float)(g->len > 0 ? g->len : 1);
            g->wc = 1.0f; g->ws = 0.0f; g->rc = cosf(TWO_PI * g->il); g->rs = sinf(TWO_PI * g->il);
            if (rv) { g->inc = -inc; g->pos = start + inc * len; } else { g->inc = inc; g->pos = start; }
            { float e = g->pos + g->inc * (float)g->len, lo = fmn_i(g->pos, e), hi = fmx_i(g->pos, e);
              g->in = FGE1(lo) && hi < (float)(s->n - 3); }
        }
        v->timer += period * (1.0f + p->jitter * 0.9f * grnd(v));
        if (v->timer < 1.0f) v->timer = 1.0f;
    }
    na = v->active;                                   /* (each grain is worked on once a sample: those that sound now) */
    out = FGT0(p->shape) ? grains_mix1(v, s, p) : grains_mix0(v, s, p);   /* (two loops: SHAPE's test not made a grain) */
    if (na > v->maxactive) v->maxactive = na;
    if (p->overlap != v->ovl) { v->ovl = p->overlap; v->ovs = 1.0f / sqrtf(p->overlap); }   /* (a square root and a division a sample, before) */
    out *= p->gain * v->ovs;
    /* test19: with fewer grains than OVERLAP asks for (the guard's cap), the cloud's level as with them all (grains that do not
     * line up add as their power: the square root of how many are missing), over about 10 ms: the cap thinned the sound and
     * also lowered it, and a cap that came and went was heard as a tremolo. Nothing of this while the guard lets every grain sound. */
    if (UNLIKELY(g_grmax < GRN || v->gcd != 0.0f)) out = gr_makeup(v, p, out);
    return out;
}

/* the granular voice on its own (the engine's first prototype, and the tests): its own attack and release */
static float gvoice_proc(gvoice_t *v, const gsample_t *s, const gran_p *p)
{
    float out = gvoice_grains(v, s, p, v->gate || v->env > 1e-3f);   /* grains go on being born through the release, so it fades the sound */
    { float tgt = v->gate ? 1.0f : 0.0f, c = v->gate ? 1.0f / (p->att * FS + 1.0f) : 1.0f / (p->rel * FS + 1.0f);
      v->env += (tgt - v->env) * c * 3.0f; if (v->env > 1.0f) v->env = 1.0f; }
    out = gran_filter(v, p, out, 0);
    return out * v->env;
}

/* two synthetic samples to work with until real ones are loaded: a choir-like vowel pad and a struck metal bell */
#ifndef PAD_SEC
#define PAD_SEC 4.0f
#endif
static gsample_t gsample_pad(void)
{
    gsample_t s = {0}; int n = (int)(PAD_SEC * GSR), i, h;
    s.n = n; s.root = 57.0f; s.d = calloc((size_t)n, sizeof(float));
    for (h = 1; h < 36; h++) {
        float f = 220.0f * (float)h, ph0 = (float)h * 1.7f, ph = 0.0f;
        for (i = 0; i < n; i++) {
            float t = (float)i / GSR, vib = 1.0f + 0.004f * sinf(TWO_PI * 5.2f * t), m = (float)i / (float)n;   /* ah to oo and back, once over the sample */
            float v1 = 700.0f - 300.0f * sinf(3.14159265f * m), v2 = 1100.0f - 600.0f * sinf(3.14159265f * m);
            float env = expf(-powf((f - v1) / 200.0f, 2.0f)) + 0.7f * expf(-powf((f - v2) / 250.0f, 2.0f)) + 0.15f * expf(-f / 2500.0f);
            ph += TWO_PI * f * vib / GSR;
            s.d[i] += sinf(ph + ph0) * env / (float)h * 2.0f;
        }
    }
    { float pk = 0.0f; for (i = 0; i < n; i++) if (fabsf(s.d[i]) > pk) pk = fabsf(s.d[i]); for (i = 0; i < n; i++) s.d[i] *= 0.8f / pk; }
    /* a 50 ms fade at both ends so that the loop point is silent */
    for (i = 0; i < 1600; i++) { float g = 0.5f - 0.5f * cosf(3.14159265f * (float)i / 1600.0f); s.d[i] *= g; s.d[n - 1 - i] *= g; }
    return s;
}

/* a mono 16-bit wav at 32 kHz as a granular sample; ROOT is the MIDI note it is tuned to, SKIP seconds are dropped from the start */
static gsample_t gsample_load(const char *path, float root, float skip)
{
    gsample_t s = {0, 0, root};
    FILE *f = fopen(path, "rb");
    unsigned char hd[44];
    int n, i, k;
    short *tmp;
    float pk = 0.0f;
    if (!f) return s;
    if (fread(hd, 1, 44, f) != 44) { fclose(f); return s; }
    fseek(f, 0, SEEK_END); n = (int)((ftell(f) - 44) / 2); fseek(f, 44, SEEK_SET);
    tmp = malloc((size_t)n * sizeof(short));
    if (fread(tmp, 2, (size_t)n, f) != (size_t)n) { fclose(f); free(tmp); return s; }
    fclose(f);
    k = (int)(skip * GSR);
    s.n = n - k; s.d = malloc((size_t)s.n * sizeof(float));
    for (i = 0; i < s.n; i++) { s.d[i] = (float)tmp[i + k] / 32768.0f; if (fabsf(s.d[i]) > pk) pk = fabsf(s.d[i]); }
    for (i = 0; i < s.n; i++) s.d[i] *= 0.8f / pk;
    for (i = 0; i < 1600; i++) { float g = 0.5f - 0.5f * cosf(3.14159265f * (float)i / 1600.0f); s.d[i] *= g; s.d[s.n - 1 - i] *= g; }   /* silent loop point */
    free(tmp);
    return s;
}


/* ------------------------------------------------------------ filter slots --- */
static FMX_HOT2 void filt_from_patch(filt_p *o, const patch_t *P)       /* filter 1's settings live in the patch's own f... fields */
{
    o->type = P->ftype; o->mode = P->fmode; o->slope = P->fslope; o->cmode = P->fcmode; o->width = P->fwidth; o->spread = P->fspread;
    o->ratio = P->fratio; o->lev2 = P->flev2; o->damp = P->fdamp; o->cut = P->fcut; o->res = P->fres; o->envmod = P->fenvmod;
    o->decay = P->fdecay; o->drive = P->fdrive; o->hp = P->fhp; o->hpr = P->fhpr; o->ring = P->fring;
}
static FMX_HOT float filt_run(filt_t *f, const filt_p *p, float acc, float x)
{
    switch (p->type) {
    case F_303: return flt_303(f, p, acc, x);
    case F_SVF: return flt_svf(f, p, x);
    case F_COMB: return flt_comb(f, p, x);
    default: return x;                                           /* OFF: straight through */
    }
}
/* filter 1 on its own, as the tests call it */
static float filt303(voice_t *v, const patch_t *P, float x) { filt_p q; filt_from_patch(&q, P); return flt_303(&v->fl[0], &q, v->acc, x); }
static float filt_svf(voice_t *v, const patch_t *P, float x) { filt_p q; filt_from_patch(&q, P); return flt_svf(&v->fl[0], &q, x); }
static float filt_comb(voice_t *v, const patch_t *P, float x) { filt_p q; filt_from_patch(&q, P); return flt_comb(&v->fl[0], &q, x); }

/* The routed copy of the patch: copied whole once a render block (q_stale), and afterwards only the fields the routes
 * change are reset from the patch before each voice's sample: a 1.4 KB copy per voice and sample was half the FM-1's time. */
static patch_t Qs[2];                                 /* one a core */
static int q_stale = 3;
static const void *q_own[2];                          /* the voice whose routes the core's copy holds (MOD CR) */                               /* a bit a core */
/* g_chx: what the voices read of the chaos oscillator this sample, one a core (the two cores run their voices on the same
 * samples at the same time, from values worked out for the whole block beforehand; on one core chaos_step sets [0]) */
/* The matrix's slots in use, listed once a render block (with q_stale): the voices walk only these, with the
 * amounts already scaled; the per-sample walk over all 52 slots and the division of each sum were a fifth of the FM-1. */
typedef struct { unsigned char k, d, amp, bip; float a, as; } mxe_t;
static mxe_t mxl[NMS * 4];
static int mxn, mx_on, mx_stale = 1;
static const patch_t *mx_src;
/* The destinations in use: the sums are zeroed only there (g_md holds zeros elsewhere); a voice's last sums at the others
 * are cleared once a block (g_mxgen). */
static unsigned char mx_used[NMD], mx_dl[NMD];
static int mx_dn, mx_fx;                              /* mx_fx: some slot goes to an effect */
static int mx_lfo, mx_e2;                                    /* the LFOs some slot reads (bit 0 LFO 1, bit 1 LFO 2): the others only tick */
static int mx_grp;                                    /* the groups of destinations some slot goes to (1 oscillators, 2 filters, 4 drive): the others' sums are not applied */
static unsigned g_mxgen;
static float g_mdc[2][NMD];
static chaos_eff_t g_ce;                              /* AGE's depths for the patch: once a block too */
static inline __attribute__((always_inline)) float e2z(float x) { return FNZ(x) ? exp2f(x) : 1.0f; }   /* 2^x, without the call for no modulation */
static FMX_HOT2 void mx_prepare(const patch_t *P0)
{
    int k, j;
    mxn = 0; mx_on = 0; mx_src = P0; mx_stale = 0; mx_dn = 0; mx_fx = 0; mx_lfo = 0; mx_e2 = 0; mx_grp = 0; g_mxgen++;
    wzero(mx_used, sizeof mx_used); wzero(g_mdc, sizeof g_mdc);
    chaos_eff(P0, &g_ce);
    for (k = 0; k < NMS; k++)
        for (j = 0; j < 4; j++) {
            const mslot_t *m = &P0->mx[k][j];
            mxe_t *e = &mxl[mxn];
            if (m->dest == MD_NONE || FZ(m->amt)) continue;
            mx_on = 1;
            if (m->dest != MD_AMP && !(m->dest > MD_NONE && m->dest < NMD)) continue;
            e->k = (unsigned char)k; e->d = (unsigned char)m->dest; e->amp = m->dest == MD_AMP;
            e->bip = k == MS_KEY || k == MS_RND || ((k == MS_LFO1 || k == MS_LFO2) && P0->lfo[k - MS_LFO1].bipolar);
            e->a = m->amt; e->as = e->amp ? 0.0f : m->amt * MSPAN[m->dest];
            if (!e->amp && !mx_used[e->d]) { mx_used[e->d] = 1; mx_dl[mx_dn++] = e->d; }
            if (e->d >= MD_F1A) mx_fx = 1;
            if (k == MS_LFO1) mx_lfo |= 1; else if (k == MS_LFO2) mx_lfo |= 2; else if (k == MS_ENV2) mx_e2 = 1;
            switch (e->amp ? MD_NONE : e->d) {
            case MD_PW1: case MD_PW2: case MD_WAVE: case MD_LVL1: case MD_LVL2: case MD_NOISE: case MD_AM: case MD_RM:
            case MD_XM12: case MD_XM21: case MD_DETUNE: mx_grp |= 1; break;
            case MD_CUT1: case MD_CUT2: case MD_RES1: case MD_RES2: case MD_FBAL: mx_grp |= 2; break;
            case MD_DRIVE: case MD_DMIX: mx_grp |= 4; break;
            default: break;
            }
            mxn++;
        }
}
static const patch_t *q_src[2];
/* the groups of fields a sample's routes change (m); those changed since the whole copy (q_dm) are put back each sample, the
 * rest are left alone (a field read costs several cycles on the FM-1) */
enum { QG_W = 1, QG_1 = 2, QG_2 = 4, QG_4 = 8, QG_G = 16 };
static int q_dm[2];
static FMX_HOT2 void q_fresh(patch_t *Q, const patch_t *P0, int core, int m)
{
    if ((q_stale >> core & 1) || P0 != q_src[core]) { wcpy(Q, P0, sizeof *Q); q_stale &= ~(1 << core); q_src[core] = P0; q_dm[core] = m; return; }
    m = q_dm[core] |= m;
    Q->fcut = P0->fcut; Q->f2.cut = P0->f2.cut;
    Q->fine2 = P0->fine2; Q->semi2 = P0->semi2; Q->fm = P0->fm;
    if (m & QG_G) {                     /* (only what the routes change: a whole copy a sample was a tenth of a granular voice) */
        gran_p *g = &Q->gr; const gran_p *h = &P0->gr;
        g->posmod = h->posmod; g->scan = h->scan; g->size = h->size; g->overlap = h->overlap; g->spray = h->spray; g->jitter = h->jitter;
        g->pitchr = h->pitchr; g->rev = h->rev; g->gf1.cut = h->gf1.cut; g->gf2.cut = h->gf2.cut; g->gf1.res = h->gf1.res; g->gf2.res = h->gf2.res;
        g->gbal = h->gbal; g->gdrive = h->gdrive; g->gmix = h->gmix;
    }
    if (m & QG_W) { Q->pw1 = P0->pw1; Q->pw2 = P0->pw2; Q->wfold = P0->wfold; }
    if (m & QG_1) {
        Q->lvl1 = P0->lvl1; Q->lvl2 = P0->lvl2; Q->noise = P0->noise; Q->am = P0->am; Q->rm = P0->rm;
        Q->xm12 = P0->xm12; Q->xm21 = P0->xm21; Q->detune = P0->detune;
    }
    if (m & QG_2) { Q->f2.res = P0->f2.res; Q->fres = P0->fres; Q->bal1 = P0->bal1; Q->bal2 = P0->bal2; Q->baln = P0->baln; }
    if (m & QG_4) { Q->drive = P0->drive; Q->mix = P0->mix; }
}
static FMX_HOT float voice_sample(voice_t *v, const patch_t *P0)
{
    int os = P0->osc_os < 2 ? 1 : P0->osc_os < 4 ? 2 : P0->osc_os < 8 ? 4 : 8;
    if (os > g_osc_cap) os = g_osc_cap;               /* (the guard's relief) */
    float x, out, e1, e2;
    int core = v->core & 1;
    const chx_t *X = &g_chx[core];
    patch_t *Qp = &Qs[core];
#define Q (*Qp)
    const patch_t *P = P0;
    float lv[2], cut = 0.0f, pit = 0.0f, pit2 = 0.0f, fmx = 0.0f, ampg = 1.0f, fsave = v->f;
    float *md = g_mdc[core], t1 = 1.0f, t2 = 1.0f, smod = 0.0f;
    int k, j, routed, mxon = 0, gran = P0->engine == ENG_GRAN && P0->gsmp, ctl = 1, snap = 0;
    const float *ml = v->mlast;
    chaos_eff_t CE;
    if (gran != v->eng) {                             /* the engine changed under the note: its state is the other engine's; the note ends (2 ms fade) */
        v->xf += v->last; v->last = 0.0f; v->stage = 0;
        return v->xf;
    }

    BM_START(core);
    if (mx_stale || P0 != mx_src) mx_prepare(P0);
    mxon = mx_on; CE = g_ce;
    if (MCTL) { if (--v->mcr < 0) v->mcr = ECR - 1; else ctl = 0; }   /* ECO, MOD CR: the modulations on one sample in ECR */
    if (mxon) {
        if (v->mxg != g_mxgen) {
            snap = !v->mxg;                           /* (a note's first sample: MOD CR's ramp starts where the sums are) */
            for (k = 0; k < NMD; k++) if (!mx_used[k]) v->mlast[k] = v->mi[k] = 0.0f;
            v->mxg = g_mxgen;
            if (snap) { ctl = 1; v->mcr = ECR - 1; }  /* (only then a step out of turn: the list is made anew every block, and a step at each
                                                       * block's start made ECO's envelopes and LFOs run 1/16 fast, test26) */
        }
        if (ctl) { v->t1 = e2z(4.0f * ml[MD_ENV1TIME]); v->t2 = e2z(4.0f * ml[MD_ENV2TIME]); }
        t1 = v->t1; t2 = v->t2; smod = ml[MD_SUS];
    }   /* the modulation's own settings: last sample's sums */

    BM(core, BM_MO);
    if (!ctl) {                                       /* ECO, between the steps: the matrix's sums as the last step left them */
        if (mxon) {                                   /* (MOD CR: on their ramp to the last step's) */
            float r = MCR_RCP[v->mcr];
            for (j = 0; j < mx_dn; j++) { int d = mx_dl[j]; v->mi[d] += r * (v->mlast[d] - v->mi[d]); md[d] = MSPAN[d] * v->mi[d]; }
            ampg = v->ai += r * (v->ampg - v->ai);
            pit += md[MD_PITCH] + md[MD_PITCH1]; pit2 += md[MD_PITCH2] - md[MD_PITCH1];
            cut += md[MD_CUT]; fmx += md[MD_FM];
        }
        pit += CE.pitch * 0.01f * X->cx;
    } else {
        float chs = CE.sus * 0.70710678f * (X->cx + X->cz) + smod;   /* AGE and the matrix on both sustains */
        float es = MCTL ? 1.0f / ECR : 1.0f;          /* (ECO, MOD CR: a step is ECR samples' worth) */
        if (mx_e2) e2 = env_step(&v->e2, P0->a2 * t2 * es, P0->d2 * t2 * es, P0->s2 + chs, P0->r2 * t2 * es, P0->ca2, P0->cd2, P0->cr2, P0->loop2, 0);
        else if (--v->e2k < 0) {                      /* no route reads ENV2: a step for 16 (only so it is about where it should be when one does) */
            es *= 1.0f / 16.0f; v->e2k = 15;
            e2 = env_step(&v->e2, P0->a2 * t2 * es, P0->d2 * t2 * es, P0->s2 + chs, P0->r2 * t2 * es, P0->ca2, P0->cd2, P0->cr2, P0->loop2, 0);
        } else e2 = 0.0f;
        BM(core, BM_E2);
        for (k = 0; k < 2; k++) {
            const lfo_p *l = &P0->lfo[k];
            float m = X->lm * (mxon ? e2z(8.0f * ml[k ? MD_LFO2RATE : MD_LFO1RATE]) : 1.0f);
            if (!(mx_lfo >> k & 1)) {                 /* nothing reads it: its clock, a step for 16 */
                v->lk[k] = 0; lv[k] = 0.0f;
                if (--v->lt[k] < 0) { v->lt[k] = 15; lfo_tick(&v->l[k], l, m, 16.0f * LFOM); }
            } else if (v->lk[k] > 0) { v->lk[k]--; lv[k] = v->lo[k] += v->ld[k]; }   /* a slow one between its steps: the ramp */
            else if (lfo_hz_m(l, m) * LFOM < LSLOW) {   /* slow: its shape every LSTEP samples, a straight line between */
                if (v->l[k].first) v->ly[k] = lfo_step_m(&v->l[k], l, m, LSTEP * LFOM);   /* (from its start, or after an unread stretch: the shape now) */
                v->lo[k] = v->ly[k];                  /* the shape now (worked out a step ago, LSTEP samples ahead: no lag) */
                v->ly[k] = lfo_step_m(&v->l[k], l, m, LSTEP * LFOM);
                v->ld[k] = (v->ly[k] - v->lo[k]) * (1.0f / LSTEP);
                v->lk[k] = (int)LSTEP - 1; lv[k] = v->lo[k];
            } else { lv[k] = v->lo[k] = v->ly[k] = lfo_step_m(&v->l[k], l, m, LFOM); v->lk[k] = 0; }
        }
        BM(core, BM_LF);
        pit += CE.pitch * 0.01f * X->cx;               /* AGE: cents */

        if (mxon) {                                   /* THE MATRIX: the sources, then the sums */
            float src[NMS];
            for (j = 0; j < mx_dn; j++) md[mx_dl[j]] = v->mlast[mx_dl[j]] = 0.0f;   /* the sums, and the last sums as fractions of each destination's span */
            src[MS_ENV1] = v->env; src[MS_ENV2] = e2; src[MS_LFO1] = lv[0]; src[MS_LFO2] = lv[1];
            src[MS_VEL] = v->vel; src[MS_KEY] = (v->note - 60.0f) / 48.0f; src[MS_AT] = P0->at; src[MS_MW] = P0->mw; src[MS_RND] = v->rnd;
            src[MS_M1] = P0->macro[0]; src[MS_M2] = P0->macro[1]; src[MS_M3] = P0->macro[2]; src[MS_M4] = P0->macro[3];
            for (j = 0; j < mxn; j++) {
                const mxe_t *e = &mxl[j];
                float sv = src[e->k];
                if (e->amp) {                         /* AMP: the gain follows the source, seen as 0..1 (bipolar ones mapped), by AMOUNT: 1 - amt + amt u */
                    float u = e->bip ? 0.5f * (sv + 1.0f) : sv;
                    ampg *= fminf(fmaxf(1.0f + e->a * (u - 1.0f), 0.0f), 2.0f);
                } else { md[e->d] += e->as * sv; v->mlast[e->d] += e->a * sv; }
            }
            if (mx_fx) for (j = 0; j < NFXD; j++) v->fxm[j] = md[MD_F1A + j];
            if (MCTL) {                               /* MOD CR: a quarter of the way from the last step's sums to these (all of it on a note's first) */
                float r = snap ? 1.0f : MCR_RCP[v->mcr];
                for (j = 0; j < mx_dn; j++) { int d = mx_dl[j]; v->mi[d] += r * (v->mlast[d] - v->mi[d]); md[d] = MSPAN[d] * v->mi[d]; }
                v->ampg = ampg; ampg = v->ai += r * (ampg - v->ai);
            }
            pit += md[MD_PITCH] + md[MD_PITCH1]; pit2 += md[MD_PITCH2] - md[MD_PITCH1];
            cut += md[MD_CUT]; fmx += md[MD_FM];
            if (!MCTL) v->ampg = ampg;
        }
    }
    BM(core, BM_MX);
    routed = FNZ(cut) || FNZ(pit2) || FNZ(fmx) || FGT0(CE.wave) || mxon;
    /* MOD CR (test26b): between the steps the routed copy this voice made at its last sample is still there when no other voice
     * on this core has made its own since (one voice a core: two notes on two cores), and the patch is the same: it is used as
     * it is, so what the routes reach moves in steps of ECR samples (the filters and the tunings read it every 16 anyway) */
    if (routed && MCTL && !ctl && q_own[core] == v && !(q_stale >> core & 1) && q_src[core] == P0) { P = &Q; routed = 0; }
    if (routed) {
        q_own[core] = v;                                     /* every route lands in a per-voice copy of the patch */
        {   int qm = 0;
            float ec = e2z(cut);
            if (gran) { if (FGT0(CE.wave) || mxon) qm = QG_G; }
            else {
                if (FGT0(CE.wave)) qm |= QG_W;
                if (mxon) qm |= (mx_grp & 1 ? QG_W | QG_1 : 0) | (mx_grp & 2 ? QG_2 : 0) | (mx_grp & 4 ? QG_4 : 0);
            }
            q_fresh(Qp, P0, core, qm);
            Q.fcut *= ec; Q.f2.cut *= ec;
        }
        if (Q.o2ratio) Q.fine2 += 100.0f * pit2; else Q.semi2 += pit2;
        Q.fm += fmx;
        if (FGT0(CE.wave) && gran) Q.gr.jitter = fminf(1.0f, Q.gr.jitter + CE.wave * fabsf(X->cy));   /* AGE, granular: the grains stumble */
        if (FGT0(CE.wave) && !gran) {                /* AGE, waveform: the pulse widths swing, and a fold comes in on the positive side */
            float w = CE.wave;
            Q.pw1 = fminf(0.95f, fmaxf(0.05f, Q.pw1 + 0.45f * w * X->cy));
            Q.pw2 = fminf(0.95f, fmaxf(0.05f, Q.pw2 + 0.45f * w * X->cy));
            Q.wfold = w * (FGT0(X->cy) ? X->cy : 0.0f);
        }
        if (mxon && !gran) {                          /* (the oscillators', filters' and drive's: the granular engine has its own, below;
                                                       * only the groups some slot goes to: the others' sums are all 0) */
            if (mx_grp & 1) {
                float w = md[MD_WAVE];
                Q.pw1 = fminf(0.95f, fmaxf(0.05f, Q.pw1 + md[MD_PW1] + 0.45f * w));
                Q.pw2 = fminf(0.95f, fmaxf(0.05f, Q.pw2 + md[MD_PW2] + 0.45f * w));
                if (FGT0(w)) Q.wfold = fminf(1.0f, Q.wfold + w);
                Q.lvl1 = fmaxf(0.0f, Q.lvl1 + md[MD_LVL1]); Q.lvl2 = fmaxf(0.0f, Q.lvl2 + md[MD_LVL2]); Q.noise = fmaxf(0.0f, Q.noise + md[MD_NOISE]);
                Q.am = fminf(fmaxf(Q.am + md[MD_AM], 0.0f), 1.0f); Q.rm = fminf(fmaxf(Q.rm + md[MD_RM], 0.0f), 1.0f);
                Q.xm12 = fmaxf(0.0f, Q.xm12 + md[MD_XM12]); Q.xm21 = fmaxf(0.0f, Q.xm21 + md[MD_XM21]);
                Q.detune = fmaxf(0.0f, Q.detune + md[MD_DETUNE]);
            }
            if (mx_grp & 2) {
                Q.fcut *= e2z(md[MD_CUT1]); Q.f2.cut *= e2z(md[MD_CUT2]);
                Q.fres = fminf(fmaxf(Q.fres + md[MD_RES1], 0.0f), 1.0f); Q.f2.res = fminf(fmaxf(Q.f2.res + md[MD_RES2], 0.0f), 1.0f);
                Q.bal1 = fminf(fmaxf(Q.bal1 + md[MD_FBAL], 0.0f), 1.0f); Q.bal2 = fminf(fmaxf(Q.bal2 + md[MD_FBAL], 0.0f), 1.0f); Q.baln = fminf(fmaxf(Q.baln + md[MD_FBAL], 0.0f), 1.0f);
            }
            if (mx_grp & 4) { Q.drive = fminf(fmaxf(Q.drive * e2z(5.0f * md[MD_DRIVE]), 1.0f), 30.0f); Q.mix = fminf(fmaxf(Q.mix + md[MD_DMIX], 0.0f), 1.0f); }
        }
        if (mxon && gran) {
            {                               /* the granular engine's destinations, and the filter and drive ones on its own section */
                gran_p *g = &Q.gr;
                g->posmod = md[MD_GPOS];
                g->scan += md[MD_GSCAN];
                g->size = fminf(fmaxf(g->size * e2z(3.0f * md[MD_GSIZE]), 5.0f), 1000.0f);
                g->overlap = fminf(fmaxf(g->overlap * e2z(3.0f * md[MD_GDENS]), 0.5f), 16.0f);
                g->spray = fmaxf(0.0f, g->spray + md[MD_GSPRAY]); g->jitter = fminf(fmaxf(g->jitter + md[MD_GJITTER], 0.0f), 1.0f);
                g->pitchr = fmaxf(0.0f, g->pitchr + md[MD_GPRND]); g->rev = fminf(fmaxf(g->rev + md[MD_GREV], 0.0f), 1.0f);
                g->gf1.cut *= e2z(cut + md[MD_CUT1]); g->gf2.cut *= e2z(cut + md[MD_CUT2]);
                g->gf1.res = fminf(fmaxf(g->gf1.res + md[MD_RES1], 0.0f), 1.0f); g->gf2.res = fminf(fmaxf(g->gf2.res + md[MD_RES2], 0.0f), 1.0f);
                g->gbal = fminf(fmaxf(g->gbal + md[MD_FBAL], 0.0f), 1.0f);
                g->gdrive = fminf(fmaxf(g->gdrive * e2z(5.0f * md[MD_DRIVE]), 1.0f), 30.0f); g->gmix = fminf(fmaxf(g->gmix + md[MD_DMIX], 0.0f), 1.0f);
            }
        }
        P = &Q;
    }
    BM(core, BM_RT);
#undef Q
    if (v->ft != v->f) {                              /* slide: an exponential glide in pitch (before the modulation, which is undone after) */
        v->f *= powf(v->ft / v->f, 1.0f - expf(-3.0f / (v->gt * FS + 1.0f)));
        if (fabsf(v->f / v->ft - 1.0f) < 1e-4f) v->f = v->ft;
    }
    BM(core, BM_GL);
    if (gran) {   /* THE GRANULAR ENGINE: grains of the sample instead of the oscillators, through its own filters and distortion;
                   * grains are born as long as the voice sounds (ENV1 is its amplifier); the pitch modulation reaches the grains
                   * born from now on (each grain keeps the pitch it was born with) */
        gvoice_t *g = &v->gv;
        g->core = core;
        g->ratio = g->ratio0 * (v->f / v->ft) * (FNZ(pit) ? exp2f(pit / 12.0f) : 1.0f);
        x = gvoice_grains(g, P->gsmp, &P->gr, v->e1.seg != ES_IDLE);
        if (UNLIKELY(P->fpost)) { v->pf = P->fpost == FP_F1 ? P->gr.gf1 : P->gr.gf2; v->pfacc = 0.0f; }
        x = gran_filter(g, &P->gr, x, P->fpost);
        BM(core, BM_GR);
    } else {
        if (--v->ocr < 0) {                           /* the oscillators' tunings, at the control rate (osc 2's on a ramp) */
            int n = P->uni < 1 ? 1 : P->uni > g_uni_cap ? g_uni_cap : P->uni;
            float t = osc2_mult(P);
            v->ocr = CR - 1;
            if (v->o2m <= 0.0f) { v->o2m = t; v->o2d = 0.0f; } else v->o2d = (t - v->o2m) * (1.0f / CR);
            for (k = 0; k < NU; k++) v->dtm[k] = n == 1 || k >= n ? 1.0f : exp2f(P->detune * (-1.0f + 2.0f * (float)k / (float)(n - 1)) / 1200.0f);
            if (FGT0(P->fmkeep)) { v->kc = 1.0f - expf(-TWO_PI * 8.0f / (FS * (float)os)); keep_clean(P, &v->ka, &v->kb); }
        }
        fsave = v->f;
        if (FNZ(pit)) v->f *= exp2f(pit / 12.0f);  /* the pitch of both oscillators, for this sample only */
        x = osc_dec(v, P, os, 0, FS * (float)os);
        v->f = fsave;
        BM(core, BM_OSC);
        v->o2m += v->o2d;
        {   /* THE FILTER SECTION. Two buses come in: A (to filter 1) and B (to filter 2), each source sent by its balance.
             * SERIAL:   A -> F1 -> (+ B) -> F2 -> out      (what is sent to filter 2 skips filter 1)
             * PARALLEL: A -> F1 -> +-> out, B -> F2 -> +
             * FINV (the order) puts filter 2 first: SERIAL B -> F2 -> (+ A) -> F1, what is sent to filter 1 skipping filter 2.
             * The distortion sits before both filters (PRE: on the two buses' sum, shared out again between them in the
             * proportion the balances send), between them (MID, in series only: at the second filter's input) or after both
             * (POST). In parallel there is no between: MID plays as PRE. A filter set to OFF passes its input straight
             * through, so a serial pair with filter 2 off is the single filter as before. */
            float B = v->ob, nz, *ba, *bb;
            const filt_p *fa, *fb;
            filt_t *sa, *sb;
            filt_p f1;
            int par = P->route == RT_PARALLEL, dp = P->distpos == DP_MID && par ? DP_PRE : P->distpos;
            if (FGT0(P->noise)) { nz = P->noise * noise_gen(v, P->noisetype); x += (1.0f - P->baln) * nz; B += P->baln * nz; }
            if (FGT0(P->pre_d)) { x *= v->pre; B *= v->pre; v->pre *= expf(-4.6f / (P->pre_d * FS)); }   /* -40 dB after PRE_D seconds */
            if (P->ftype != F_OFF) filt_from_patch(&f1, P); else f1.type = F_OFF;   /* (filter 1 off: only its type is read) */
            if (P->dist != D_OFF && dp == DP_PRE) {
                float d, g = 0.0f;
                BM(core, BM_FIL); d = dist_proc(P, &v->os, x + B); BM(core, BM_DIS);
                if (FGT0(P->bal1) || FGT0(P->bal2) || FGT0(P->baln)) {   /* the share for filter 2: the balances by the sources' levels */
                    float l1 = P->lvl1, l2 = P->lvl2, ln = P->noise, t = l1 + l2 + ln;
                    g = t > 1e-6f ? (l1 * P->bal1 + l2 * P->bal2 + ln * P->baln) / t : 0.0f;
                }
                x = d * (1.0f - g); B = d * g;
            }
            if (P->finv) { fa = &P->f2; sa = &v->fl[1]; ba = &B; fb = &f1; sb = &v->fl[0]; bb = &x; }
            else { fa = &f1; sa = &v->fl[0]; ba = &x; fb = &P->f2; sb = &v->fl[1]; bb = &B; }
            if (UNLIKELY(P->fpost)) {                 /* POST FX: the slot after the effects passes its input through here */
                const filt_p *mv = P->fpost == FP_F1 ? &f1 : &P->f2;
                if (mv->type != F_OFF) v->pf = *mv; else v->pf.type = F_OFF;
                v->pfacc = v->acc;
                if (fa == mv) fa = &FP_NONE; else fb = &FP_NONE;
            }
            if (!par) {
                float y = filt_run(sa, fa, v->acc, *ba) + *bb;
                if (P->dist != D_OFF && dp == DP_MID) { BM(core, BM_FIL); y = dist_proc(P, &v->os, y); BM(core, BM_DIS); }
                x = filt_run(sb, fb, v->acc, y);
            } else {
                float y1 = fa->type == F_OFF && *ba == 0.0f ? 0.0f : filt_run(sa, fa, v->acc, *ba);
                float y2 = fb->type == F_OFF && *bb == 0.0f ? 0.0f : filt_run(sb, fb, v->acc, *bb);
                x = y1 + y2;
            }
            if (P->dist != D_OFF && dp == DP_POST) { BM(core, BM_FIL); x = dist_proc(P, &v->os, x); BM(core, BM_DIS); }
            BM(core, BM_FIL);
        }
    }

    /* ENV1: the amplifier (ECO: a step every ECR samples, and a ramp to it, one step behind) */
    if (!g_eco) { e1 = env_step(&v->e1, P->a * t1, P->d * t1, P->s + CE.sus * 0.70710678f * (X->cx + X->cz) + smod, P->r * t1, P->ca1, P->cd1, P->cr1, P->loop1, 1); v->e1h = e1; v->e1d = 0.0f; }
    else {   /* (from where the envelope is: ECO switched on under a note does not dip) */
        if (ctl) {
            float es = t1 * (1.0f / ECR);
            v->e1d = (env_step(&v->e1, P->a * es, P->d * es, P->s + CE.sus * 0.70710678f * (X->cx + X->cz) + smod, P->r * es, P->ca1, P->cd1, P->cr1, P->loop1, 1) - v->e1h) * (1.0f / ECR);
        }
        e1 = v->e1h += v->e1d;
        if (e1 < 0.0f) e1 = v->e1h = 0.0f;
    }
    v->env = e1;
    v->stage = v->e1.seg == ES_IDLE ? 0 : !v->e1.gate ? 3 : v->e1.seg == ES_A ? 1 : 2;
    v->accs += 0.0111f * (v->acc - v->accs);
    out = x * e1 * ampg * (1.0f + 0.6f * v->accs);
    v->last = out;
    if (FNZ(v->xf)) { out += v->xf; v->xf *= 0.9887f; if (fabsf(v->xf) < 1e-6f) v->xf = 0.0f; }   /* 2 ms */
    BM(core, BM_AMP);
    return out;
}

/* AGE's TAPE: the synth's sound (the voices' sum, worked on at the level the standard MASTER of -12 dB gives it, before the effects) as on a tape that wears out as AGE rises: a saturation
 * that follows an S (drive 1 + 5 s(AGE), s the smoothstep: gentle at first, quickest in the middle) and leans to one side (even harmonics), a loss of highs (two poles from 20 kHz down to about
 * 4.3 kHz at AGE 1), hiss (up to about -48 dB of full scale), and dropouts: when the chaos's Z output (which rises in rare,
 * unforeseeable spikes) is high, the level sags, by up to 70 % at AGE 1, over 8 ms in and 40 ms out. The saturation is scaled
 * back to unity gain for small signals, so AGE does not just make things louder. */
typedef struct { float l1, l2, hp, hx, drop; unsigned rs; float age, tb, k; } tape_t;   /* age, tb, k: what follows from AGE alone, kept while it stays */
static FMX_HOT2 float tape_proc(tape_t *t, float age, float x)
{
    float a = age > 1.0f ? 1.0f : age, a2 = a * a, ad = a * a * (3.0f - 2.0f * a), g = 1.0f + 5.0f * ad, b = 0.12f * ad, tb, y, k, nz, dz, c;   /* the saturation follows an S of AGE (smoothstep): gentle at first, quickest in the middle, easing into the top */
    static float cu, cd;                              /* the dropouts' two slews */
    if (a <= 0.0f) return x;
    if (age != t->age) {
        float fc = 20000.0f * exp2f(-2.2f * a);
        t->age = age; t->tb = tanhf(g * b); t->k = 1.0f - expf(-TWO_PI * fc / FS);   /* the highs going */
    }
    if (!(FGT0(cu))) { cu = 1.0f - expf(-1.0f / (0.008f * FS)); cd = 1.0f - expf(-1.0f / (0.040f * FS)); }
    tb = t->tb; k = t->k;
    y = (tanhf(g * (x + b)) - tb) / (g * (1.0f - tb * tb));                 /* saturation, leaning (even harmonics), unity small-signal gain */
    t->l1 += k * (y - t->l1); t->l2 += k * (t->l1 - t->l2); y = t->l2;
    t->rs ^= t->rs << 13; t->rs ^= t->rs >> 17; t->rs ^= t->rs << 5; nz = (float)(t->rs >> 8) / 8388608.0f - 1.0f;
    t->hp = 0.9f * (t->hp + nz - t->hx); t->hx = nz;                          /* hiss: white noise, its lows taken off */
    y += 0.004f * a2 * t->hp;
    dz = g_cz > 0.55f ? (g_cz - 0.55f) / 0.45f : 0.0f;                        /* dropouts, from the chaos's spikes */
    c = dz > t->drop ? cu : cd;
    t->drop += c * (dz - t->drop);
    return y * (1.0f - 0.7f * a2 * t->drop);
}

/* -------------------------------------------------------------- render --- */
typedef struct { float t, dur, freq; int acc, slide; float vel; } ev_t;   /* vel 0 means 1 (unset) */
typedef void (*autom_fn)(patch_t *, float);

static float *render(patch_t *P, const ev_t *ev, int nev, float total, autom_fn au, int *nout)
{
    int N = (int)(total * FS), i, j, k;
    float *out = calloc((size_t)N, sizeof(float));
    voice_t *vs = calloc(NV, sizeof(voice_t));
    int *state = calloc((size_t)nev, sizeof(int)), *vid = calloc((size_t)nev, sizeof(int));
    unsigned age = 0;
    float lastf = 0.0f;
    tape_t tp;
    memset(&tp, 0, sizeof tp); tp.rs = 0x1234567u;
    for (i = 0; i < N; i++) {
        float t = (float)i / FS, acc = 0.0f;
        g_time = (double)i / FS;
        if (i == 0) chaos_reset(&g_ch, P);
        chaos_step(&g_ch, P);
        if ((i & 31) == 0 && au) au(P, t);
        if ((i & 31) == 0) { q_stale = 3; mx_stale = 1; }   /* a block's start, as on the instrument (fmx_synth.c): the routed copy anew */
        for (j = 0; j < nev; j++) {
            if (state[j] == 0 && t >= ev[j].t) {
                float na = ev[j].acc ? P->accamt : 0.0f;
                int pick = -1;
                unsigned oldest = 0xffffffffu;
                state[j] = 1;
                if (P->mono) {   /* MONO: one voice, the last note played wins; LEGATO: over a held note nothing restarts; GLIDE: the pitch travels */
                    voice_t *m = &vs[0];
                    float from = m->f;
                    vid[j] = 0;
                    if (m->e1.gate && (P->legato || ev[j].slide)) {   /* a held note: glide into the new one, nothing restarts */
                        voice_glide(m, P, from, ev[j].freq, ev[j].slide ? P->slide : P->glide);
                        m->acc = na; m->evid = j;
                    } else {
                        if (m->age == 0) { voice_on(m, P, ev[j].freq, na); m->age = ++age; }
                        else { voice_retrig(m, P, ev[j].freq, na); if (FGT0(P->glide)) voice_glide(m, P, from, ev[j].freq, P->glide); }
                        m->vel = FGT0(ev[j].vel) ? ev[j].vel : 1.0f;
                        m->evid = j;
                    }
                } else {
                    for (k = 0; k < NV; k++) if (vs[k].stage == 0) { pick = k; break; }
                    if (pick < 0) for (k = 0; k < NV; k++) if (vs[k].age < oldest) { oldest = vs[k].age; pick = k; }
                    voice_on(&vs[pick], P, ev[j].freq, na);
                    vs[pick].vel = FGT0(ev[j].vel) ? ev[j].vel : 1.0f;
                    vs[pick].evid = j; vs[pick].age = ++age; vid[j] = pick;
                    if (FGT0(P->glide) && FGT0(lastf)) voice_glide(&vs[pick], P, lastf, ev[j].freq, P->glide);   /* POLY GLIDE: each new note comes from the last one played */
                }
                lastf = ev[j].freq;
            }
            if (state[j] == 1 && t >= ev[j].t + ev[j].dur) {
                state[j] = 2;
                if (vs[vid[j]].evid == j && vs[vid[j]].stage != 0) {
                    int back = -1;
                    if (P->mono) for (k = 0; k < nev; k++) if (state[k] == 1 && (back < 0 || ev[k].t > ev[back].t)) back = k;   /* a note still held: the latest one */
                    if (back < 0) voice_release(&vs[vid[j]]);
                    else {   /* MONO: back to the note still held, gliding; LEGATO keeps the envelopes, otherwise they start again */
                        voice_t *m = &vs[0];
                        float from = m->f;
                        if (!P->legato) voice_retrig(m, P, ev[back].freq, ev[back].acc ? P->accamt : 0.0f);
                        voice_glide(m, P, from, ev[back].freq, P->glide);
                        m->evid = back;
                    }
                }
            }
        }
        for (k = 0; k < NV; k++)
            if (vs[k].stage) acc += voice_sample(&vs[k], P);
            else if (FNZ(vs[k].xf)) { acc += vs[k].xf; vs[k].xf *= 0.9887f; if (fabsf(vs[k].xf) < 1e-6f) vs[k].xf = 0.0f; }
        if (FGT0(P->age)) acc = 4.0f * tape_proc(&tp, P->age, 0.25f * acc);   /* AGE's tape, at the master's -12 dB */
        out[i] = acc;
    }
    free(vs); free(state); free(vid);
    *nout = N;
    return out;
}

static void write_wav(const char *path, const float *x, int n, float peak_to)
{
    FILE *f = fopen(path, "wb");
    int i, rate = 44100, bytes = n * 2, byterate = rate * 2;
    short ba = 2, bits = 16, fmt = 1, ch = 1;
    int fmtlen = 16;
    float pk = 0.0f, g;
    unsigned char hdr[44];
    if (!f) { perror(path); return; }
    for (i = 0; i < n; i++) if (fabsf(x[i]) > pk) pk = fabsf(x[i]);
    g = FGT0(peak_to) && FGT0(pk) ? peak_to / pk : 1.0f;
    memcpy(hdr, "RIFF", 4); { int v = 36 + bytes; memcpy(hdr + 4, &v, 4); }
    memcpy(hdr + 8, "WAVEfmt ", 8); memcpy(hdr + 16, &fmtlen, 4); memcpy(hdr + 20, &fmt, 2); memcpy(hdr + 22, &ch, 2);
    memcpy(hdr + 24, &rate, 4); memcpy(hdr + 28, &byterate, 4); memcpy(hdr + 32, &ba, 2); memcpy(hdr + 34, &bits, 2);
    memcpy(hdr + 36, "data", 4); memcpy(hdr + 40, &bytes, 4);
    fwrite(hdr, 1, 44, f);
    for (i = 0; i < n; i++) {
        float v = x[i] * g;
        short s = (short)lrintf(v > 1.0f ? 32767.0f : v < -1.0f ? -32767.0f : v * 32767.0f);
        fwrite(&s, 2, 1, f);
    }
    fclose(f);
}

/* ------------------------------------------------------------- tests --- */
static float *tone(patch_t *P, float freq, float secs, autom_fn au, int *n)
{
    ev_t e = {0.0f, secs, freq, 0, 0};
    return render(P, &e, 1, secs + 0.05f, au, n);
}

static void test_tone(const char *path, patch_t *P, float freq, float secs, autom_fn au)
{
    int n;
    float *x = tone(P, freq, secs, au, &n);
    write_wav(path, x, n, 0.0f);                       /* raw level, no normalising: the analysis wants the real numbers */
    free(x);
}

static int same(const float *a, const float *b, int n) { return memcmp(a, b, (size_t)n * sizeof(float)) == 0; }

static void run_tests(const char *dir)
{
    patch_t P;
    char path[512];
    int mode;
    for (mode = 0; mode < 2; mode++) {                 /* the aliasing of a bare saw at 2 kHz, naive and band-limited */
        g_blep = mode;
        patch_default(&P); P.a = 0.001f; P.s = 1.0f; P.lvl1 = 0.5f;
        snprintf(path, sizeof path, "%s/t_saw2k_%s.wav", dir, mode ? "blep" : "naive");
        test_tone(path, &P, 2000.0f, 1.0f, NULL);
    }
    for (mode = 0; mode < 2; mode++) {                 /* sync at a high pitch: osc 1 (1 kHz) resets osc 2 at 1498 Hz, naive and band-limited, osc 2 heard */
        g_blep = mode;
        patch_default(&P); P.a = 0.001f; P.s = 1.0f; P.lvl1 = 0.0f; P.sync = 1; P.semi2 = 7.0f; P.lvl2 = 0.5f;
        snprintf(path, sizeof path, "%s/t_sync1k_%s.wav", dir, mode ? "blep" : "naive");
        test_tone(path, &P, 1000.0f, 1.0f, NULL);
    }
    g_blep = 1;
    for (mode = 0; mode < 2; mode++) {                 /* sync direction at 110 Hz: osc 2 at +7 semitones (164.8 Hz) heard, sync on and off */
        patch_default(&P); P.a = 0.001f; P.s = 1.0f; P.lvl1 = 0.0f; P.sync = mode; P.semi2 = 7.0f; P.lvl2 = 0.5f;
        snprintf(path, sizeof path, "%s/t_syncdir_%s.wav", dir, mode ? "on" : "off");
        test_tone(path, &P, 110.0f, 1.0f, NULL);
    }
    for (mode = 0; mode < 2; mode++) {                 /* a 3 kHz sine into HARD, drive 10, without and with 2x oversampling */
        patch_default(&P); P.a = 0.001f; P.s = 1.0f; P.wf1 = W_SINE; P.lvl1 = 0.4f;
        P.dist = D_HARD; P.drive = 10.0f; P.oversample = mode;
        snprintf(path, sizeof path, "%s/t_hard3k_%s.wav", dir, mode ? "os2x" : "os1x");
        test_tone(path, &P, 3000.0f, 1.0f, NULL);
    }
    {   /* every distortion, every wave, unison 5 + sync + FM + noise + cross modulation: finite and bounded */
        int d, w, bad = 0, xm;
        float maxv = 0.0f;
        for (xm = 0; xm < 2; xm++)
            for (d = D_SOFT; d <= D_CHEB; d++)
                for (w = W_SAW; w <= W_SINE; w++) {
                    ev_t e = {0.0f, 0.3f, 220.0f, 0, 0};
                    int n, i;
                    float *x;
                    patch_default(&P); P.wf1 = w; P.wf2 = (w + 1) & 3; P.uni = 5; P.detune = 30.0f; P.sync = 1; P.semi2 = 5.0f;
                    P.fm = 1.2f; P.fmratio = 2.0f; P.noise = 0.2f; P.noisetype = N_PINK; P.lvl2 = 0.4f;
                    P.dist = d; P.drive = 12.0f; P.mix = 1.0f; P.oversample = 1; P.phr1 = P.phr2 = 1.0f;
                    if (xm) { P.xm12 = 0.6f; P.xm21 = 0.6f; P.xsrc = d & 1; P.osc_os = 2; }
                    else { P.fmsrc = 1; P.modwave = w & 1; P.am = 0.7f; P.rm = 0.8f; }   /* the modulations from osc 2, with sync */
                    x = render(&P, &e, 1, 0.5f, NULL, &n);
                    for (i = 0; i < n; i++) {
                        if (!isfinite(x[i])) bad++;
                        if (fabsf(x[i]) > maxv) maxv = fabsf(x[i]);
                    }
                    free(x);
                }
        printf("sweep of 4 waves x 8 distortions x (sync + FM/AM/RM from osc 2, cross modulation): non-finite samples %d, max |x| %.3f\n", bad, maxv);
    }
}

/* Cross modulation: direction, sync, and the aliasing against the oversampling. */
static void run_xtests(const char *dir)
{
    patch_t P;
    char path[512];
    int n, n2, os, src, d;
    float *a, *b;
    float f1 = 1000.0f;

    /* directions: f1 = 1000 Hz, osc 2 a fifth up. Whatever a cross modulation does to the oscillator that
     * does not receive it must be nothing at all, bit for bit. */
    patch_default(&P); P.semi2 = 7.0f; P.lvl1 = 0.0f; P.lvl2 = 1.0f; P.a = 0.001f; P.s = 1.0f;
    a = tone(&P, f1, 0.3f, NULL, &n);                         /* osc 2 alone, no cross modulation */
    P.xm21 = 0.8f;
    b = tone(&P, f1, 0.3f, NULL, &n2);
    printf("direction: osc 2 heard, osc 2 -> osc 1 only (osc 2 must not change): %s\n", same(a, b, n) ? "identical" : "DIFFERENT");
    free(b);
    P.xm21 = 0.0f; P.xm12 = 0.8f;
    b = tone(&P, f1, 0.3f, NULL, &n2);
    printf("direction: osc 2 heard, osc 1 -> osc 2 only (osc 2 must change):    %s\n", same(a, b, n) ? "IDENTICAL" : "different");
    free(a); free(b);
    patch_default(&P); P.semi2 = 7.0f; P.lvl1 = 1.0f; P.lvl2 = 0.0f; P.a = 0.001f; P.s = 1.0f;
    a = tone(&P, f1, 0.3f, NULL, &n);
    P.xm12 = 0.8f;
    b = tone(&P, f1, 0.3f, NULL, &n2);
    printf("direction: osc 1 heard, osc 1 -> osc 2 only (osc 1 must not change): %s\n", same(a, b, n) ? "identical" : "DIFFERENT");
    free(b);
    P.xm12 = 0.0f; P.xm21 = 0.8f;
    b = tone(&P, f1, 0.3f, NULL, &n2);
    printf("direction: osc 1 heard, osc 2 -> osc 1 only (osc 1 must change):    %s\n", same(a, b, n) ? "IDENTICAL" : "different");
    free(a); free(b);

    /* sync is ignored while a cross modulation is on */
    patch_default(&P); P.semi2 = 7.0f; P.lvl2 = 0.5f; P.a = 0.001f; P.s = 1.0f; P.xm12 = 0.3f; P.xm21 = 0.2f;
    a = tone(&P, 220.0f, 0.3f, NULL, &n);
    P.sync = 1;
    b = tone(&P, 220.0f, 0.3f, NULL, &n2);
    printf("sync on with a cross modulation on equals sync off: %s\n", same(a, b, n) ? "identical" : "DIFFERENT");
    free(a); free(b);

    /* aliasing: 1000 Hz both oscillators, so the sound repeats at 1000 Hz and everything else is aliasing */
    for (d = 0; d < 3; d++)                                    /* 0: osc 1 -> osc 2 (hear osc 2), 1: osc 2 -> osc 1 (hear osc 1), 2: both */
        for (src = 0; src < 2; src++)
            for (os = 1; os <= OSMAX; os *= 2) {
                if (d == 2 && src == 1) continue;
                patch_default(&P); P.a = 0.001f; P.s = 1.0f; P.osc_os = os; P.xsrc = src;
                P.lvl1 = d == 1 ? 0.5f : d == 2 ? 0.5f : 0.0f; P.lvl2 = d == 0 ? 0.5f : 0.0f;
                if (d == 0) P.xm12 = 0.8f;
                if (d == 1) P.xm21 = 0.8f;
                if (d == 2) { P.xm12 = 0.15f; P.xm21 = 0.15f; }
                snprintf(path, sizeof path, "%s/t_x%d_s%d_os%d.wav", dir, d, src, os);
                test_tone(path, &P, f1, 1.0f, NULL);
            }
}


/* FM, AM and RM from osc 2, and the new sync direction: measured on sines, against what the textbook says. */
static double line_amp(const float *y, int s0, int n, double f)
{
    double re = 0.0, im = 0.0; int i;
    for (i = s0; i < s0 + n; i++) { double w = 0.5 - 0.5 * cos(6.283185307179586 * (i - s0) / (n - 1)), ph = 6.283185307179586 * f * i / 44100.0; re += w * y[i] * cos(ph); im += w * y[i] * sin(ph); }
    return 4.0 * sqrt(re * re + im * im) / n;               /* amplitude of a sine at f (Hann window, gain 1/2) */
}

static void run_mtests(const char *dir)
{
    patch_t P;
    int n, n2, i, k, os, w;
    float *a, *b;
    char path[512];
    const float f1 = 1000.0f, semi = 12.0f * log2f(230.0f / 1000.0f);   /* osc 2 at 230 Hz: an inharmonic ratio, so every line stands alone */
    (void)path;
    /* sync: osc 1 at 441 Hz (a period of exactly 100 samples) resets osc 2 at +7 semitones; osc 2 heard */
    for (k = 0; k < 2; k++) {
        double e = 0.0, d = 0.0;
        patch_default(&P); P.lvl1 = 0.0f; P.lvl2 = 0.5f; P.semi2 = 7.0f; P.sync = k; P.a = 0.001f; P.s = 1.0f;
        a = tone(&P, 441.0f, 0.5f, NULL, &n);
        for (i = 4410; i < 20000; i++) { d += (double)(a[i] - a[i + 100]) * (a[i] - a[i + 100]); e += (double)a[i] * a[i]; }
        printf("sync %s: osc 2 heard, does it repeat at osc 1's period (100 samples)? difference %.1f dB\n", k ? "on " : "off", 10.0 * log10(d / e + 1e-20));
        free(a);
    }
    patch_default(&P); P.lvl1 = 1.0f; P.lvl2 = 0.0f; P.semi2 = 7.0f; P.a = 0.001f; P.s = 1.0f;
    a = tone(&P, 441.0f, 0.3f, NULL, &n); P.sync = 1; b = tone(&P, 441.0f, 0.3f, NULL, &n2);
    printf("sync on leaves osc 1 alone (osc 1 heard): %s\n", same(a, b, n) ? "identical" : "DIFFERENT"); free(a); free(b);


    /* RATIO mode: osc 2 heard alone (a sine) at the note times each ratio, the measured pitch against the expected */
    {
        static const int pick[6] = {2, 8, 10, 13, 17, 26};
        int r;
        printf("RATIO mode, note 220 Hz, osc 2 (sine) heard: ratio, expected Hz, measured Hz\n ");
        for (r = 0; r < 6; r++) {
            double best = 0.0, bf = 0.0, f, ex;
            patch_default(&P); P.wf2 = W_SINE; P.lvl1 = 0.0f; P.lvl2 = 1.0f; P.o2ratio = 1; P.rat2 = pick[r]; P.a = 0.001f; P.s = 1.0f;
            ex = 220.0 * RATIOS[pick[r]];
            a = tone(&P, 220.0f, 1.2f, NULL, &n);
            for (f = ex * 0.99; f <= ex * 1.01; f += ex * 0.0002) { double m = line_amp(a, 22050, 22050, f); if (m > best) { best = m; bf = f; } }
            printf("  %.3f: %.1f / %.1f", RATIOS[pick[r]], ex, bf);
            free(a);
        }
        printf("\n");
    }
    /* FM: sine carrier at 1 kHz, osc 2 (sine) at 230 Hz; the lines at 1000 + k 230 must follow the Bessel functions */
    printf("FM from osc 2 (MODWAVE sine), carrier 1 kHz, modulator 230 Hz: line at 1000 + k 230 Hz, measured | Bessel |Jk(index)|\n");
    for (w = 0; w < 3; w++) {
        float depth = w == 0 ? 0.2f : w == 1 ? 0.5f : 1.0f;
        double I = 6.283185307179586 * depth, J0;
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.semi2 = semi; P.lvl1 = 1.0f; P.fmsrc = 1; P.fm = depth; P.a = 0.001f; P.s = 1.0f;
        a = tone(&P, f1, 1.2f, NULL, &n);
        J0 = line_amp(a, 22050, 22050, f1);
        printf("  FM %.1f (index %.2f):", depth, I);
        for (k = 0; k <= 3; k++) printf("  k=%d %.3f|%.3f", k, line_amp(a, 22050, 22050, f1 + 230.0 * k), fabs(jn(k, I)));
        printf("   (k=0 line %.3f)\n", J0);
        free(a);
    }
    /* AM and RM: the carrier and the first sidebands */
    for (w = 0; w < 2; w++) {
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.semi2 = semi; P.lvl1 = 1.0f; P.a = 0.001f; P.s = 1.0f;
        if (w) P.rm = 1.0f; else P.am = 1.0f;
        a = tone(&P, f1, 1.2f, NULL, &n);
        printf("%s 1, carrier 1 kHz, modulator 230 Hz: carrier %.4f, lower sideband %.4f, upper %.4f   (expected %s)\n", w ? "RM" : "AM",
               line_amp(a, 22050, 22050, f1), line_amp(a, 22050, 22050, f1 - 230.0), line_amp(a, 22050, 22050, f1 + 230.0), w ? "0, 0.5, 0.5" : "0.5, 0.25, 0.25");
        free(a);
    }
    /* aliasing: a saw carrier at 1 kHz, osc 2 at the same pitch, so every right line is a harmonic of 1 kHz and every alias
     * lands on a multiple of 100 Hz in between (44100 = 44.1 kHz): the strongest of those below 15 kHz, in dB re the fundamental */
    printf("aliasing, saw carrier 1 kHz, saw osc 2 at 1 kHz: strongest alias below 15 kHz (dB re the fundamental), OSC_OS 1 / 2 / 4 / 8\n");
    for (w = -1; w < 6; w++) {
        static const char *nm7[7] = {"no modulation       ", "FM 0.3, MODWAVE sine", "FM 0.3, MODWAVE wave", "AM 1,   MODWAVE sine", "AM 1,   MODWAVE wave", "RM 1,   MODWAVE sine", "RM 1,   MODWAVE wave"};
        printf("  %s:", nm7[w + 1]);
        for (os = 1; os <= 8; os *= 2) {
            double fund, worst = 0.0; int j;
            patch_default(&P); P.lvl1 = 0.5f; P.osc_os = os; P.modwave = w > 0 ? (w & 1) == 0 : 0; P.fmsrc = 1; P.a = 0.001f; P.s = 1.0f;
            if (w >= 0) P.modwave = w & 1;
            if (w < 0) ; else if (w < 2) P.fm = 0.3f; else if (w < 4) P.am = 1.0f; else P.rm = 1.0f;
            a = tone(&P, f1, 1.2f, NULL, &n);
            fund = line_amp(a, 22050, 22050, 1000.0);
            for (j = 1; j < 150; j++) {
                double m;
                if (j % 10 == 0) continue;
                m = line_amp(a, 22050, 22050, 100.0 * j);
                if (m > worst) worst = m;
            }
            {   /* RM takes the fundamental away: then the reference is the strongest harmonic */
                int h; double best = fund;
                for (h = 2; h < 15; h++) { double m = line_amp(a, 22050, 22050, 1000.0 * h); if (m > best) best = m; }
                fund = best;
            }
            printf("  %6.1f", 20.0 * log10(worst / fund + 1e-12));
            free(a);
        }
        printf("\n");
    }
}


/* The envelopes on their own: segment timing, the curves, the two loops, and what a retrigger or a release does mid-way. */
static void run_etests(const char *dir)
{
    env_t e;
    int i, N;
    float t, v, prev, mx;
    (void)dir;
    /* timing: A 0.1, D 0.2, S 0.5, key held 1 s, R 0.3 */
    memset(&e, 0, sizeof e); env_gate(&e, 1);
    printf("ADSR A 0.1 D 0.2 S 0.5 R 0.3, key up at 1.0 s, curves 0 / -0.8 / -0.8: value at");
    N = (int)(1.6f * FS);
    for (i = 0; i < N; i++) {
        if (i == (int)(1.0f * FS)) env_gate(&e, 0);
        v = env_step(&e, 0.1f, 0.2f, 0.5f, 0.3f, 0.0f, -0.8f, -0.8f, ELOOP_OFF, 1);
        t = (float)(i + 1) / FS;
        if (i + 1 == (int)(0.05f * FS) || i + 1 == (int)(0.1f * FS) || i + 1 == (int)(0.2f * FS) || i + 1 == (int)(0.3f * FS) || i + 1 == (int)(1.15f * FS) || i + 1 == (int)(1.3f * FS) + 2)
            printf("  %.2f s: %.3f", t, v);
    }
    printf("  | over at the end: %s\n", e.seg == ES_IDLE ? "yes" : "NO");
    printf("curves, the value halfway through a rising segment (0 to 1), CURVE -1 -0.5 0 0.5 1:");
    { static const float c[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}; for (i = 0; i < 5; i++) printf(" %.3f", env_shape(0.5f, c[i])); }
    printf("\n");
    /* loops: the time between tops */
    {
        int lp, amp;
        for (lp = ELOOP_AD; lp <= ELOOP_ADR; lp++)
            for (amp = 0; amp < 2; amp++) {
                int tops = 0, after = 0; float last = -1.0f, sum = 0.0f, lo = 1.0f; int was = 0;
                memset(&e, 0, sizeof e); env_gate(&e, 1);
                N = (int)(3.0f * FS);
                for (i = 0; i < N; i++) {
                    if (i == (int)(1.5f * FS)) env_gate(&e, 0);
                    v = env_step(&e, 0.05f, 0.1f, 0.2f, 0.12f, 0.0f, -0.8f, -0.8f, lp, amp);
                    if (v >= 0.9999f && !was) { t = (float)i / FS; if (last >= 0.0f && t < 1.5f) { sum += t - last; tops++; } if (t > 1.6f) after++; last = t; }
                    was = v >= 0.9999f;
                    if (i > (int)(0.2f * FS) && i < (int)(1.5f * FS) && v < lo) lo = v;
                }
                printf("loop %s, %s: a top every %.3f s while held (expected %.3f), lowest point %.2f, tops after the key is up: %d, over: %s\n",
                       lp == ELOOP_AD ? "AD " : "ADR", amp ? "ENV1 (amp)" : "ENV2      ", tops ? sum / tops : 0.0f, lp == ELOOP_AD ? 0.15f : 0.27f, lo, after, e.seg == ES_IDLE ? "yes" : "no");
            }
    }
    /* continuity: a retrigger in the middle of the decay, a release in the middle of the attack */
    memset(&e, 0, sizeof e); env_gate(&e, 1); prev = 0.0f; mx = 0.0f;
    for (i = 0; i < (int)(1.0f * FS); i++) {
        if (i == (int)(0.15f * FS)) env_gate(&e, 1);
        if (i == (int)(0.17f * FS)) env_gate(&e, 0);
        v = env_step(&e, 0.05f, 0.3f, 0.3f, 0.2f, -0.5f, -0.8f, -0.8f, ELOOP_OFF, 1);
        if (i > 0 && fabsf(v - prev) > mx) mx = fabsf(v - prev);
        prev = v;
    }
    printf("retrigger mid-decay, then release mid-attack: largest step between two samples %.5f (an attack of 50 ms climbs %.5f per sample)\n", mx, 1.0f / (0.05f * FS));
}


/* The LFOs on their own. */
static void run_ltests(const char *dir)
{
    lfo_p l; lfo_t st;
    int i, w, N;
    float v, mx;
    static const char *wn[7] = {"sine", "triangle", "square", "saw", "impulse", "S&H", "random"};
    (void)dir;
    printf("LFO shapes, 1 Hz, bipolar: the value at phase 0, 1/8, 2/8 ... 7/8\n");
    for (w = 0; w < 7; w++) {
        lfo_default(&l); lfo_preset(&l, w); l.wave = w; l.rate = 1.0f;
        lfo_start(&st, &l, 12345u);
        printf("  %-9s", wn[w]);
        for (i = 0; i < (int)FS; i++) { v = lfo_step(&st, &l); if (i % (int)(FS / 8) == 0 && i < (int)FS - 10) printf(" %+6.3f", v); }
        printf("\n");
    }
    lfo_default(&l); mx = 0.0f;
    for (i = 0; i < 44100; i++) { float ph = (float)i / 44100.0f; v = lfo_shape(&l, ph); if (fabsf(v - sinf(TWO_PI * ph)) > mx) mx = fabsf(v - sinf(TWO_PI * ph)); }
    printf("the sine shape against sin(): largest difference %.2e\n", mx);
    lfo_default(&l); lfo_preset(&l, LW_SQUARE); l.rate = 1.0f; lfo_start(&st, &l, 1u); mx = 0.0f;
    { float pv = 0.0f; for (i = 0; i < 44100; i++) { v = lfo_step(&st, &l); if (i && fabsf(v - pv) > mx) mx = fabsf(v - pv); pv = v; } }
    printf("the declick: a square's jump of 2 at 1 Hz, the largest step between two samples %.3f (it takes about %.1f ms)\n", mx, 0.7f * 3.0f);
    /* rates: cycles counted over 8 s at 120 BPM */
    {
        static const int dv[6] = {0, 2, 4, 4, 4, 9};
        static const int md[6] = {LD_STRAIGHT, LD_STRAIGHT, LD_STRAIGHT, LD_DOTTED, LD_TRIPLET, LD_STRAIGHT};
        static const char *mn[3] = {"", " dotted", " triplet"};
        printf("synced at 120 BPM, cycles counted over 8 s, and the rate in Hz (expected):");
        for (w = 0; w < 6; w++) {
            int c = 0; float prev = 0.0f;
            lfo_default(&l); lfo_preset(&l, LW_SAW); l.sync = 1; l.div = dv[w]; l.divmod = md[w];
            lfo_start(&st, &l, 1u);
            N = (int)(8.0f * FS);
            for (i = 0; i < N; i++) { float ph0 = st.ph; lfo_step(&st, &l); if (st.ph < ph0) c++; (void)prev; }
            printf("\n  %s%s: %d cycles, %.4f Hz (%.4f)", DIVN[dv[w]], mn[md[w]], c, lfo_hz(&l), 1.0f / (DIVS[dv[w]] * (md[w] == LD_DOTTED ? 1.5f : md[w] == LD_TRIPLET ? 2.0f / 3.0f : 1.0f) * 2.0f));
        }
        printf("\n");
        lfo_default(&l); l.rate = 20000.0f;
        { int c = 0; lfo_start(&st, &l, 1u); for (i = 0; i < 44100; i++) { float ph0 = st.ph; lfo_step(&st, &l); if (st.ph < ph0) c++; } printf("  20 kHz free: %d cycles in 1 s\n", c); }
    }
    /* S&H SLOPE: at 1 Hz, the value 0, 0.1, 0.25, 0.5, 0.9 s into the second cycle, for SLOPE 0, 0.25, 0.5, 1 */
    {
        static const float sl[4] = {0.0f, 0.25f, 0.5f, 1.0f};
        int q;
        printf("S&H SLOPE at 1 Hz, the value 0.002 0.1 0.25 0.5 0.9 s into a cycle, gliding from the last value to the new one\n");
        for (q = 0; q < 4; q++) {
            float a0 = 0.0f, a1 = 0.0f;
            lfo_default(&l); l.wave = LW_SH; l.rate = 1.0f; l.slope = sl[q]; lfo_start(&st, &l, 777u);
            printf("  SLOPE %.2f:", sl[q]);
            for (i = 0; i < (int)(2.0f * FS); i++) {
                v = lfo_step(&st, &l);
                if (i == (int)FS - 1) a0 = v;
                if (i == (int)(1.002f * FS) || i == (int)(1.1f * FS) || i == (int)(1.25f * FS) || i == (int)(1.5f * FS) || i == (int)(1.9f * FS)) printf(" %+.3f", v);
                if (i == (int)(1.99f * FS)) a1 = v;
            }
            printf("   (from %+.3f to %+.3f)\n", a0, a1);
        }
    }
    /* envelope mode, fade, unipolar */
    lfo_default(&l); lfo_preset(&l, LW_SAW); l.envmode = 1; l.rate = 2.0f; lfo_start(&st, &l, 1u);
    printf("envelope mode, saw at 2 Hz: value at 0.1 0.25 0.45 0.6 1.0 2.0 s:");
    for (i = 0; i < (int)(2.0f * FS); i++) { v = lfo_step(&st, &l); if (i + 1 == (int)(0.1f * FS) || i + 1 == (int)(0.25f * FS) || i + 1 == (int)(0.45f * FS) || i + 1 == (int)(0.6f * FS) || i + 1 == (int)(1.0f * FS) || i + 1 == (int)(2.0f * FS)) printf(" %+.3f", v); }
    printf("\n");
    lfo_default(&l); lfo_preset(&l, LW_SQUARE); l.rate = 4.0f; l.fade = 1.0f; lfo_start(&st, &l, 1u);
    printf("fade 1 s, square at 4 Hz: depth in the middle of its flat parts, at 0.06 0.31 0.56 0.81 1.06 s (expected 0.94 0.69 0.44 0.19 0):");
    for (i = 0; i < (int)(1.6f * FS); i++) { v = lfo_step(&st, &l); if (i == (int)(0.0625f * FS) || i == (int)(0.3125f * FS) || i == (int)(0.5625f * FS) || i == (int)(0.8125f * FS) || i == (int)(1.0625f * FS)) printf(" %.3f", fabsf(v)); }
    printf("\n");
    lfo_default(&l); l.bipolar = 0; lfo_start(&st, &l, 1u); { float lo = 9, hi = -9; for (i = 0; i < 44100; i++) { v = lfo_step(&st, &l); lo = fminf(lo, v); hi = fmaxf(hi, v); } printf("unipolar sine: %.3f to %.3f\n", lo, hi); }
    /* a custom shape: 8 points given out of order, with a jump and curves */
    {
        static const lpt_t cu[8] = {{0.5f, -1.0f, 0.0f, 0}, {0.0f, 1.0f, -0.8f, 0}, {0.25f, 0.0f, 0.0f, 0}, {0.5f, 0.6f, 0.0f, 1}, {0.75f, 0.6f, 0.8f, 0},
                                    {0.875f, -0.3f, 0.0f, 0}, {0.25f, 0.5f, 0.0f, 0}, {1.0f, -0.3f, 0.0f, 0}};
        lfo_default(&l); l.wave = LW_CUSTOM; memcpy(l.pt, cu, sizeof cu); l.np = 8; lfo_start(&st, &l, 1u);
        printf("custom, 8 points (two jumps, at 0.25 and 0.5), the value at 0 .. 15/16:");
        for (i = 0; i < 16; i++) printf(" %+.2f", lfo_shape(&l, (float)i / 16.0f));
        printf("\n");
    }
    /* retrigger against free running: the phase at two note ons 0.37 s apart, rate 1 Hz, PHASE 0.25 */
    {
        patch_t P; voice_t *a = calloc(1, sizeof *a), *b = calloc(1, sizeof *b); int r;
        for (r = 0; r < 2; r++) {
            patch_default(&P); P.lfo[0].retrig = r ? 0 : 1; P.lfo[0].phase = 0.25f;
            g_time = 0.0; voice_on(a, &P, 220.0f, 0.0f);
            g_time = 0.37; voice_on(b, &P, 330.0f, 0.0f);
            printf("RETRIG %s: phase at the first note %.3f, at the second %.3f\n", r ? "off" : "on ", a->l[0].ph, b->l[0].ph);
        }
        free(a); free(b); g_time = 0.0;
    }
}


/* The chaos oscillator on its own: how many different peaks (FLOW) or values (STEPS) it settles into as CHAOS rises, and its speed. */
static void run_chtests(const char *dir)
{
    patch_t P;
    int m, q, i, N;
    static const float cs[7] = {0.0f, 0.1f, 0.3f, 0.38f, 0.44f, 0.6f, 1.0f};
    (void)dir;
    for (m = 0; m < 2; m++) {
        printf("%s: distinct %s over the last 64 (1 = periodic, 2, 4, 8 = doubled, many = chaotic), and the rate\n", m ? "STEPS (logistic map)" : "FLOW (Roessler)", m ? "values" : "peak heights of X");
        for (q = 0; q < 7; q++) {
            float pk[4096], prev2 = 0.0f, prev1 = 0.0f, mn = 9.0f, mx = -9.0f; int np = 0, d = 0, j, k, turns = 0; float pph = 0.0f;
            patch_default(&P); P.ch_mode = m; P.ch_chaos = cs[q]; P.ch_rate = m ? 10.0f : 4.0f;
            chaos_reset(&g_ch, &P);
            N = (int)(60.0f * FS);
            for (i = 0; i < N; i++) {
                chaos_step(&g_ch, &P);
                if (m == 0) {
                    float x = (float)g_ch.x;
                    if (i > 2 && prev1 > prev2 && prev1 >= x && np < 4096) pk[np++] = prev1;
                    if (i > 2 && prev1 > prev2 && prev1 >= x) turns++;
                    prev2 = prev1; prev1 = x;
                } else {
                    if (g_ch.ph < pph && np < 4096) pk[np++] = g_ch.lg[0];
                    pph = g_ch.ph;
                }
                if (g_cx < mn) mn = g_cx;
                if (g_cx > mx) mx = g_cx;
            }
            for (j = np - 64; j < np; j++) { int dup = 0; for (k = np - 64; k < j; k++) if (fabsf(pk[k] - pk[j]) < 0.01f * (m ? 1.0f : 10.0f)) dup = 1; if (!dup) d++; }
            printf("  CHAOS %.2f: %2d distinct   X from %+.2f to %+.2f   %s %.2f per second (RATE %.0f)\n", cs[q], d, mn, mx, m ? "values" : "turns", (float)(m ? np : turns) / 60.0f, P.ch_rate);
        }
    }
    g_lfomul = 1.0f;
}


/* The filter section's routing: identities that must hold exactly, the responses of a few pairs, and where the distortion sits. */
static float *route_tone(patch_t *P, float freq, int *n) { ev_t e = {0.0f, 0.6f, freq, 0, 0}; return render(P, &e, 1, 0.6f, NULL, n); }
static float route_gain_db(const patch_t *P0, float freq)
{   /* a sine through the section (osc 1 a sine, no envelope shaping), the level against the same with both filters off */
    patch_t P = *P0, R;
    int n, i;
    float *a, *b;
    double ea = 0, eb = 0;
    P.wf1 = W_SINE; P.lvl1 = 0.2f; P.a = 0.001f; P.s = 1.0f;
    R = P; R.ftype = F_OFF; R.f2.type = F_OFF; R.route = RT_SERIAL; R.distpos = DP_PRE; R.dist = D_OFF;
    a = route_tone(&P, freq, &n); b = route_tone(&R, freq, &n);
    for (i = n / 2; i < n; i++) { ea += (double)a[i] * a[i]; eb += (double)b[i] * b[i]; }
    free(a); free(b);
    return (float)(10.0 * log10(ea / eb + 1e-20));
}
static void run_rotests(const char *dir)
{
    patch_t P, Q;
    int n, n2, k;
    float *a, *b;
    (void)dir;
    /* identities */
    patch_default(&P); P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 800.0f; P.fres = 0.6f; P.fenvmod = 0.0f; P.lvl2 = 0.5f; P.semi2 = 7.0f;
    P.f2.type = F_SVF; P.f2.mode = FM_HP; P.f2.cut = 2000.0f; P.f2.res = 0.5f;
    Q = P; Q.route = RT_PARALLEL;
    {   patch_t R = P; R.f2.type = F_OFF; a = route_tone(&R, 220.0f, &n); }
    b = route_tone(&Q, 220.0f, &n2);
    printf("parallel, everything to filter 1, filter 2 on: equals filter 1 alone: %s\n", same(a, b, n) ? "identical" : "DIFFERENT"); free(a); free(b);
    {   patch_t R = P, T = P; R.bal1 = 1.0f; R.bal2 = 1.0f; T.ftype = F_OFF; T.bal1 = 0.0f; T.bal2 = 0.0f;   /* serial, all to filter 2 = filter 2 alone */
        a = route_tone(&R, 220.0f, &n); b = route_tone(&T, 220.0f, &n2);
        { double e = 0, d = 0; int i; for (i = 0; i < n; i++) { e += (double)b[i] * b[i]; d += (double)(a[i] - b[i]) * (a[i] - b[i]); }
          printf("serial, everything sent to filter 2: equals filter 2 alone: difference %.1f dB\n", 10.0 * log10(d / e + 1e-30)); }
        free(a); free(b); }
    /* responses: LP 2 kHz then HP 500 Hz in series (a band-pass); LP 500 Hz and HP 2 kHz in parallel, each half the signal (a band-stop) */
    {
        static const float fr[7] = {100, 250, 500, 1000, 2000, 4000, 8000};
        int i, r;
        for (r = 0; r < 2; r++) {
            patch_default(&P); P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = r ? 500.0f : 2000.0f; P.fres = 0.0f; P.fenvmod = 0.0f; P.fdrive = 0.1f;
            P.f2.type = F_SVF; P.f2.mode = FM_HP; P.f2.slope = 24; P.f2.cut = r ? 2000.0f : 500.0f; P.f2.res = 0.0f; P.f2.drive = 0.1f;
            P.route = r ? RT_PARALLEL : RT_SERIAL; P.bal1 = r ? 0.5f : 0.0f;
            printf("%s: gain in dB at 100 250 500 1k 2k 4k 8k Hz:", r ? "parallel LP 500 + HP 2k, osc 1 half to each" : "serial LP 2k -> HP 500                    ");
            for (i = 0; i < 7; i++) printf(" %6.1f", route_gain_db(&P, fr[i]));
            printf("\n");
        }
    }
    /* the distortion's three places: a hard clip, drive 8, on a serial LP 300 Hz -> (filter 2 off); then on parallel branches */
    {
        static const char *pn[3] = {"PRE (filter 1's input)", "POST (output)", "MID (filter 2's input)"};
        for (k = 0; k < 3; k++) {
            double eh = 0, e = 0; int i, h;
            patch_default(&P); P.wf1 = W_SINE; P.lvl1 = 0.5f; P.a = 0.001f; P.s = 1.0f;
            P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 300.0f; P.fres = 0.0f; P.fenvmod = 0.0f; P.fdrive = 0.1f;
            P.dist = D_HARD; P.drive = 8.0f; P.mix = 1.0f; P.oversample = 1; P.distpos = k == 0 ? DP_PRE : k == 1 ? DP_POST : DP_MID;
            a = route_tone(&P, 110.0f, &n);
            for (i = n / 2; i < n; i++) e += (double)a[i] * a[i];
            for (h = 3; h <= 15; h += 2) { double am = line_amp(a, n / 2, n / 2, 110.0 * h); eh += 0.5 * am * am; }
            printf("serial LP 300 Hz, hard clip %s: odd harmonics 3 to 15 are %.1f dB of the output\n", pn[k], 10.0 * log10(eh / (e / (n / 2)) + 1e-20));
            free(a);
        }
        /* parallel: osc 1 (220 Hz sine) to filter 1, osc 2 (a fifth up) to filter 2, both filters off, the clip at MID: only osc 2 is clipped */
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.semi2 = 7.0f; P.lvl1 = 0.5f; P.lvl2 = 0.5f; P.a = 0.001f; P.s = 1.0f;
        P.route = RT_PARALLEL; P.bal1 = 0.0f; P.bal2 = 1.0f; P.f2.type = F_OFF;
        P.dist = D_HARD; P.drive = 8.0f; P.mix = 1.0f; P.oversample = 1; P.distpos = DP_MID;
        a = route_tone(&P, 220.0f, &n);
        printf("parallel, osc 1 to filter 1 and osc 2 to filter 2, clip at MID: osc 1's 3rd harmonic %.1f dB, osc 2's 3rd harmonic %.1f dB (re its fundamental)\n",
               20.0 * log10(line_amp(a, n / 2, n / 2, 660.0) / line_amp(a, n / 2, n / 2, 220.0) + 1e-9),
               20.0 * log10(line_amp(a, n / 2, n / 2, 3.0 * 220.0 * exp2(7.0 / 12.0)) / line_amp(a, n / 2, n / 2, 220.0 * exp2(7.0 / 12.0)) + 1e-9));
        free(a);
    }
}


/* The modulation matrix, and the granular engine inside the voice. */
static float pitch_of(const float *a, int s0, int n, float lo, float hi)
{   /* the strongest line between lo and hi, to 0.1 Hz */
    float f, best = 0.0f, bf = lo;
    for (f = lo; f <= hi; f += 0.1f * (f / 200.0f > 1.0f ? f / 200.0f : 1.0f)) { double m = line_amp(a, s0, n, f); if (m > best) { best = (float)m; bf = f; } }
    return bf;
}
static void run_mxtests(const char *dir)
{
    patch_t P;
    int n, n2, i, k;
    float *a, *b;
    (void)dir;
    /* 2. KEY -> PITCH -1: every key plays C4; KEY -> PITCH +1: twice the spread */
    {
        static const float keys[3] = {48, 60, 72};
        for (k = 0; k < 2; k++) {
            printf("KEY -> PITCH %+d: notes C3 C4 C5 sound at", k ? 1 : -1);
            for (i = 0; i < 3; i++) {
                ev_t e = {0.0f, 0.6f, mtof(keys[i]), 0, 0, 0};
                patch_default(&P); P.wf1 = W_SINE; P.a = 0.001f; P.s = 1.0f;
                P.mx[MS_KEY][0].dest = MD_PITCH; P.mx[MS_KEY][0].amt = k ? 1.0f : -1.0f;
                a = render(&P, &e, 1, 0.6f, NULL, &n);
                printf(" %.1f Hz", pitch_of(a, 8820, 16384, 60.0f, 1500.0f));
                free(a);
            }
            printf("   (expected %s)\n", k ? "65.4 261.6 1046.5" : "261.6 261.6 261.6");
        }
    }
    /* 3. VEL -> AMP 1: the level follows the velocity */
    {
        static const float vv[3] = {1.0f, 0.5f, 0.25f};
        printf("VEL -> AMP 1, velocities 1 0.5 0.25: levels");
        for (i = 0; i < 3; i++) {
            ev_t e = {0.0f, 0.5f, 220.0f, 0, 0, vv[i]}; double en = 0; int q;
            patch_default(&P); P.wf1 = W_SINE; P.a = 0.001f; P.s = 1.0f;
            P.mx[MS_VEL][0].dest = MD_AMP; P.mx[MS_VEL][0].amt = 1.0f;
            a = render(&P, &e, 1, 0.5f, NULL, &n);
            for (q = 4410; q < 17640; q++) en += (double)a[q] * a[q];
            printf(" %.1f dB", 10 * log10(en / 13230.0 / 0.5));   /* a sine of peak 1 has a power of 0.5 */
            free(a);
        }
        printf("   (expected 0 -6.0 -12.0)\n");
    }
    /* 4. ENV2 -> LFO1 RATE: an LFO at 2 Hz pushed up 3 octaves by ENV2's attack of 2 s: its rate at the start and the end */
    {
        voice_t *v = calloc(1, sizeof *v); int c0 = 0, c1 = 0; float pp = 0.0f;
        patch_default(&P); P.lfo[0].rate = 2.0f; P.a2 = 2.0f; P.d2 = 0.1f; P.s2 = 1.0f; P.ca2 = 0.0f;
        P.mx[MS_ENV2][0].dest = MD_LFO1RATE; P.mx[MS_ENV2][0].amt = 3.0f / 8.0f;
        voice_on(v, &P, 220.0f, 0.0f);
        for (i = 0; i < (int)(3.0f * FS); i++) { voice_sample(v, &P); if (v->l[0].ph < pp) { if (i < (int)(0.5f * FS)) c0++; else if (i >= (int)(2.5f * FS)) c1++; } pp = v->l[0].ph; }
        printf("ENV2 (attack 2 s) -> LFO1 RATE 3 octaves: LFO1 at %.1f Hz in the first half second, %.1f Hz once ENV2 is up (expected about 2 and 16)\n", c0 / 0.5f, c1 / 0.5f);
        free(v);
    }
    /* 5. RANDOM -> PITCH2: a different offset at every note */
    {
        voice_t *v = calloc(1, sizeof *v);
        patch_default(&P); P.mx[MS_RND][0].dest = MD_PITCH2; P.mx[MS_RND][0].amt = 0.25f;
        printf("RANDOM -> PITCH2 0.25 (up to 12 semitones): the offsets of five notes:");
        for (k = 0; k < 5; k++) { voice_on(v, &P, 220.0f, 0.0f); printf(" %+.2f", 12.0f * v->rnd); }
        printf(" semitones\n");
        free(v);
    }
    /* 6. the granular engine in the voice: pitch, release, and LFO1 -> GPOS */
    {
        gsample_t t = {0}; int N = 32000;
        static const gran_p clean = {0.0f, 400.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.8f, 1.0f};
        ev_t e = {0.0f, 1.0f, mtof(64), 0, 0, 0};
        double h = 0, r1 = 0, r2 = 0;
        t.n = N; t.root = 57.0f; t.d = malloc((size_t)N * sizeof(float));
        for (i = 0; i < N; i++) t.d[i] = sinf(TWO_PI * 220.0f * (float)i / GSR);
        patch_default(&P); P.engine = ENG_GRAN; P.gsmp = &t; P.gr = clean; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.a = 0.01f; P.s = 1.0f; P.r = 0.5f;
        a = render(&P, &e, 1, 2.0f, NULL, &n);
        for (i = (int)(0.5f * FS); i < (int)(1.0f * FS); i++) h += (double)a[i] * a[i];
        for (i = (int)(1.2f * FS); i < (int)(1.3f * FS); i++) r1 += (double)a[i] * a[i];
        for (i = (int)(1.6f * FS); i < (int)(1.7f * FS); i++) r2 += (double)a[i] * a[i];
        printf("granular engine in the voice, key E4 from a 220 Hz sine at A3: %.1f Hz (expected 329.6); ENV1 release 0.5 s: %.1f dB at +0.25 s, %s at +0.65 s\n",
               pitch_of(a, (int)(0.3f * FS), 16384, 200.0f, 500.0f), 10 * log10(r1 / 0.1 / (h / 0.5) + 1e-20), r2 == 0.0 ? "silent" : "still sounding");
        free(a);
        /* LFO1 -> GPOS on a sample that is a sweep: the pitch heard moves with the reading point */
        for (i = 0; i < N; i++) t.d[i] = sinf(TWO_PI * (200.0f * (float)i / GSR + 300.0f * 0.5f * ((float)i / GSR) * ((float)i / GSR)));   /* 200 Hz rising to 500 Hz over the second */
        P.gr.size = 80.0f; P.gr.overlap = 2.0f; P.gr.pos = 0.5f;
        e.freq = mtof(57); e.dur = 2.0f;
        b = render(&P, &e, 1, 2.0f, NULL, &n2);
        P.lfo[0].rate = 0.5f; P.lfo[0].phase = 0.25f; P.mx[MS_LFO1][0].dest = MD_GPOS; P.mx[MS_LFO1][0].amt = 0.4f;
        a = render(&P, &e, 1, 2.0f, NULL, &n);
        printf("LFO1 -> GPOS 0.4 on a rising sweep: the pitch at 0.1 s %.0f Hz and at 1.0 s %.0f Hz (without the LFO %.0f and %.0f)\n",
               pitch_of(a, (int)(0.05f * FS), 4096, 150.0f, 600.0f), pitch_of(a, (int)(0.95f * FS), 4096, 150.0f, 600.0f),
               pitch_of(b, (int)(0.05f * FS), 4096, 150.0f, 600.0f), pitch_of(b, (int)(0.95f * FS), 4096, 150.0f, 600.0f));
        free(a); free(b); free(t.d);
    }
}


/* AGE: what it does to the four destinations, and to the chaos's character, at a few settings */
static void run_agetests(const char *dir)
{
    patch_t P;
    int m, q, i, N = (int)(40.0f * FS);
    static const float ages[5] = {0.1f, 0.3f, 0.5f, 0.75f, 1.0f};
    (void)dir;
    for (m = 0; m < 2; m++) {
        printf("AGE, %s: over 40 s, the pitch swing (cents), waveform (pulse width swing), LFO speed (octaves), sustain swing, and the chaos's distinct %s\n", m ? "STEPS" : "FLOW", m ? "values" : "peaks");
        for (q = 0; q < 5; q++) {
            float pmn = 1e9f, pmx = -1e9f, wmx = 0.0f, lmn = 9.0f, lmx = -9.0f, smn = 9.0f, smx = -9.0f, pk[4096], p1 = 0.0f, p2 = 0.0f, pph = 0.0f;
            int np = 0, d = 0, j, k;
            chaos_eff_t E;
            patch_default(&P); P.age = ages[q]; P.ch_mode = m; chaos_eff(&P, &E);
            chaos_reset(&g_ch, &P);
            for (i = 0; i < N; i++) {
                float pc, sv;
                chaos_step(&g_ch, &P);
                pc = E.pitch * g_cx; sv = E.sus * 0.70710678f * (g_cx + g_cz);
                pmn = fminf(pmn, pc); pmx = fmaxf(pmx, pc); wmx = fmaxf(wmx, fabsf(0.45f * E.wave * g_cy));
                lmn = fminf(lmn, log2f(g_lfomul)); lmx = fmaxf(lmx, log2f(g_lfomul)); smn = fminf(smn, sv); smx = fmaxf(smx, sv);
                if (m == 0) { float x = (float)g_ch.x; if (i > 2 && p1 > p2 && p1 >= x && np < 4096) pk[np++] = p1; p2 = p1; p1 = x; }
                else { if (g_ch.ph < pph && np < 4096) pk[np++] = g_ch.lg[0]; pph = g_ch.ph; }
            }
            for (j = (np > 64 ? np - 64 : 0); j < np; j++) { int dup = 0; for (k = (np > 64 ? np - 64 : 0); k < j; k++) if (fabsf(pk[k] - pk[j]) < (m ? 0.01f : 0.1f)) dup = 1; if (!dup) d++; }
            printf("  AGE %.2f: pitch %+5.1f..%+5.1f   pulse width +-%.2f   LFO speed %+.2f..%+.2f oct   sustain %+.2f..%+.2f   rate %.2f Hz, %2d distinct\n",
                   ages[q], pmn, pmx, wmx, lmn, lmx, smn, smx, E.rate, d);
        }
    }
    g_lfomul = 1.0f;
}


/* FM KEEP: a saw at 55 Hz, osc 2 a sine at 2:1, the FM swept 0 to 1 cycle over 6 s: the fundamental's level, KEEP 0 and 1 */
static void au_fmsweep(patch_t *P, float t) { P->fm = t / 6.0f; }
static void run_keeptests(const char *dir)
{
    patch_t P;
    int k, q, n, w;
    (void)dir;
    for (w = 0; w < 3; w++)
        for (k = 0; k < 2; k++) {
            ev_t e = {0.0f, 6.0f, 55.0f, 0, 0, 0};
            float *a;
            patch_default(&P); P.wf2 = w == 1 ? W_SAW : W_SINE; P.modwave = w == 1; P.fmsrc = 1; P.o2ratio = 1; P.rat2 = w == 2 ? 9 : 10; P.osc_os = 2; P.a = 0.003f; P.s = 1.0f;
            P.fmkeep = k ? 1.0f : 0.0f;
            a = render(&P, &e, 1, 6.0f, au_fmsweep, &n);
            printf("modulator %s, KEEP %d: the fundamental (dB against FM 0) at FM", w == 0 ? "sine 2:1  " : w == 1 ? "saw 2:1   " : "sine 1.5:1", k);
            { double ref = line_amp(a, 0, 4096, 55.0);
              for (q = 1; q <= 9; q++) { int s0 = (int)((float)q * 0.6f * FS) - 4096; printf(" %.1f: %+5.1f", q * 0.1f, 20.0 * log10(line_amp(a, s0, 8192, 55.0) / ref + 1e-9)); } }
            printf("\n");
            free(a);
        }
}


/* AGE's tape on its own: harmonics of a sine, the loss of highs, the hiss, the dropouts */
static void run_tapetests(const char *dir)
{
    static const float ages[6] = {0.1f, 0.3f, 0.5f, 0.6f, 0.75f, 1.0f};
    int q, i, N = (int)(20.0f * FS);
    patch_t P;
    (void)dir;
    printf("AGE's tape, a 220 Hz sine at -12 dBFS peak (the master's level): 2nd and 3rd harmonics, gain at 10 kHz, hiss, and the dropouts over 20 s\n");
    for (q = 0; q < 6; q++) {
        tape_t t; float *y = malloc((size_t)N * sizeof(float)), lo = 1.0f; double h1, h2, h3, eh = 0; int drops = 0, in = 0;
        memset(&t, 0, sizeof t); t.rs = 1u;
        patch_default(&P); P.age = ages[q]; chaos_reset(&g_ch, &P);
        for (i = 0; i < N; i++) { chaos_step(&g_ch, &P); y[i] = tape_proc(&t, P.age, 0.25f * (float)sin(6.283185307179586 * 220.0 * i / 44100.0)); }
        h1 = line_amp(y, 44100, 44100, 220.0); h2 = line_amp(y, 44100, 44100, 440.0); h3 = line_amp(y, 44100, 44100, 660.0);
        for (i = 0; i < N; i++) { float g = 1.0f - 0.7f * P.age * P.age * t.drop; (void)g; }
        {   /* the dropouts: the envelope of the output in 10 ms windows, how often it dips more than 3 dB */
            int W = 441, nw = N / W, w; double ref = 0;
            for (w = 0; w < nw; w++) { double e = 0; int j; for (j = w * W; j < w * W + W; j++) e += (double)y[j] * y[j]; e /= W; if (w == 100) ref = e; if (w > 100 && e < 0.5 * ref) { if (!in) drops++; in = 1; } else in = 0; if (w > 100) lo = fminf(lo, (float)(e / ref)); }
        }
        {   /* the gain at 10 kHz and the hiss, from a second run on a 10 kHz sine and on silence */
            tape_t t2; double e1 = 0, e2 = 0, es = 0;
            memset(&t2, 0, sizeof t2); t2.rs = 1u;
            for (i = 0; i < 44100; i++) { float x = 0.02f * (float)sin(6.283185307179586 * 10000.0 * i / 44100.0), o = tape_proc(&t2, P.age, x); if (i > 4410) { e1 += (double)x * x; e2 += (double)o * o; } }
            memset(&t2, 0, sizeof t2); t2.rs = 1u; g_cz = 0.0f;
            for (i = 0; i < 44100; i++) { float o = tape_proc(&t2, P.age, 0.0f); es += (double)o * o; }
            printf("  AGE %.2f: 2nd %6.1f dB, 3rd %6.1f dB, 10 kHz %+6.1f dB, hiss %6.1f dBFS, %2d dropouts, the deepest to %+5.1f dB\n", ages[q],
                   20 * log10(h2 / h1 + 1e-9), 20 * log10(h3 / h1 + 1e-9), 10 * log10(e2 / e1), 10 * log10(es / 44100 + 1e-20) + 3.0, drops, 10 * log10(lo + 1e-9));
        }
        (void)eh; free(y);
    }
}

/* The 303 filter: its response, its stability, and the slide and accent. */
static float filt_gain_db(const patch_t *P0, float freq)
{
    patch_t P = *P0;
    voice_t *v = calloc(1, sizeof *v);
    int N = 44100, i;
    double si = 0.0, so = 0.0;
    v->fl[0].fenv = 0.0f;                                   /* no envelope: the cutoff stays where it is set */
    for (i = 0; i < N; i++) {
        float x = (float)(0.002 * sin(2.0 * 3.14159265358979 * (double)freq * (double)i / 44100.0)), y;
        y = filt303(v, &P, x);
        if (i >= N / 2) { si += (double)x * x; so += (double)y * y; }
    }
    free(v);
    return (float)(10.0 * log10(so / si));
}

static float filt_gain_db_n(const patch_t *P0, float freq, int N)
{
    patch_t P = *P0;
    voice_t *v = calloc(1, sizeof *v);
    int i;
    double si = 0.0, so = 0.0;
    v->fl[0].fenv = 0.0f;
    for (i = 0; i < N; i++) {
        float x = (float)(0.002 * sin(2.0 * 3.14159265358979 * (double)freq * (double)i / 44100.0)), y;
        y = filt303(v, &P, x);
        if (i >= N / 2) { si += (double)x * x; so += (double)y * y; }
    }
    free(v);
    return (float)(10.0 * log10(so / si));
}

/* The multimode filter: responses of the four modes at both slopes, then stability. */
static float svf_gain_db(const patch_t *P0, float freq)
{
    patch_t P = *P0;
    voice_t *v = calloc(1, sizeof *v);
    int N = 24000, i;
    double si = 0.0, so = 0.0;
    for (i = 0; i < N; i++) {
        float x = (float)(0.002 * sin(2.0 * 3.14159265358979 * (double)freq * (double)i / 44100.0)), y;
        y = filt_svf(v, &P, x);
        if (i >= N / 2) { si += (double)x * x; so += (double)y * y; }
    }
    free(v);
    return (float)(10.0 * log10(so / si + 1e-20));
}

static void run_stests(const char *dir)
{
    static const char *mn[4] = {"LP", "BP", "HP", "NOTCH"};
    static const float fr[] = {125, 250, 500, 1000, 2000, 4000, 8000};
    static const float rs[] = {0.0f, 0.5f, 0.8f};
    int m, sl, r, i, bad = 0;
    patch_t P;
    float mx = 0.0f;
    voice_t *v;
    (void)dir;
    printf("multimode filter, cutoff 1000 Hz, gain in dB at 125 250 500 1000 2000 4000 8000 Hz | peak over 700-1400 Hz\n");
    for (m = 0; m < 4; m++)
        for (sl = 12; sl <= 24; sl += 12)
            for (r = 0; r < 3; r++) {
                float pk = -999.0f, f;
                patch_default(&P); P.ftype = F_SVF; P.fmode = m; P.fslope = sl; P.fcut = 1000.0f; P.fenvmod = 0.0f; P.fres = rs[r];
                printf("  %-5s %2d dB/oct res %.1f:", mn[m], sl, rs[r]);
                for (i = 0; i < 7; i++) printf(" %6.1f", svf_gain_db(&P, fr[i]));
                for (f = 700.0f; f <= 1400.0f; f *= 1.04f) { float g = svf_gain_db(&P, f); if (g > pk) pk = g; }
                printf(" | %+5.1f\n", pk);
            }
    printf("band-pass (HP + LP in series), centre 1000 Hz, gain at 125 250 500 1000 2000 4000 8000 Hz | -3 dB points\n");
    {
        static const float wd[] = {0.6f, 1.5f, 2.5f};
        int w;
        for (w = 0; w < 3; w++)
            for (sl = 12; sl <= 24; sl += 12)
                for (r = 0; r < 3; r += 2) {
                    float f, lo = 0.0f, hi = 0.0f, pk = -999.0f;
                    patch_default(&P); P.ftype = F_SVF; P.fmode = FM_BP; P.fslope = sl; P.fwidth = wd[w]; P.fcut = 1000.0f; P.fenvmod = 0.0f; P.fres = rs[r];
                    printf("  width %.1f oct %2d dB/oct res %.1f:", wd[w], sl, rs[r]);
                    for (i = 0; i < 7; i++) printf(" %6.1f", svf_gain_db(&P, fr[i]));
                    for (f = 40.0f; f < 16000.0f; f *= 1.04f) { float g = svf_gain_db(&P, f); if (g > pk) pk = g; }
                    for (f = 40.0f; f < 16000.0f; f *= 1.04f) if (svf_gain_db(&P, f) > pk - 3.0f) { if (FZ(lo)) lo = f; hi = f; }
                    printf(" | peak %+5.1f, -3 dB %.0f-%.0f Hz\n", pk, lo, hi);
                }
    }
    printf("notch (LP and HP in parallel), centre 1000 Hz, gain at 125 250 500 1000 2000 4000 8000 Hz | -3 dB edges, peak\n");
    {
        static const float wd[] = {1.0f, 2.0f, 3.0f};
        int w;
        for (w = 0; w < 3; w++)
            for (sl = 12; sl <= 24; sl += 12)
                for (r = 0; r < 3; r += 2) {
                    float f, lo = 0.0f, hi = 0.0f, pk = -999.0f;
                    patch_default(&P); P.ftype = F_SVF; P.fmode = FM_NOTCH; P.fslope = sl; P.fwidth = wd[w]; P.fcut = 1000.0f; P.fenvmod = 0.0f; P.fres = rs[r];
                    printf("  width %.1f oct %2d dB/oct res %.1f:", wd[w], sl, rs[r]);
                    for (i = 0; i < 7; i++) printf(" %6.1f", svf_gain_db(&P, fr[i]));
                    for (f = 40.0f; f < 16000.0f; f *= 1.04f) { float g = svf_gain_db(&P, f); if (g > pk) pk = g; }
                    for (f = 40.0f; f < 1000.0f; f *= 1.04f) if (svf_gain_db(&P, f) < -3.0f) { lo = f; break; }
                    for (f = 16000.0f; f > 1000.0f; f /= 1.04f) if (svf_gain_db(&P, f) < -3.0f) { hi = f; break; }
                    printf(" | -3 dB %.0f-%.0f Hz, peak %+.1f\n", lo, hi, pk);
                }
    }
    printf("double notch, centre 1000 Hz, spread 2 oct (notches at 500 and 2000 Hz), width 1.5 oct, 24 dB/oct, RES 0: gain at 125 250 500 1000 2000 4000 8000 Hz\n");
    {
        static const float sp[] = {1.0f, 2.0f, 3.0f};
        int q;
        for (q = 0; q < 3; q++) {
            patch_default(&P); P.ftype = F_SVF; P.fmode = FM_DNOTCH; P.fslope = 24; P.fwidth = 1.5f; P.fspread = sp[q]; P.fcut = 1000.0f; P.fenvmod = 0.0f; P.fres = 0.0f;
            printf("  spread %.0f oct:", sp[q]);
            for (i = 0; i < 7; i++) printf(" %6.1f", svf_gain_db(&P, fr[i]));
            printf("\n");
        }
    }
    patch_default(&P); P.ftype = F_SVF; P.fres = 1.0f; P.fdrive = 3.0f; P.fenvmod = 0.0f;
    v = calloc(1, sizeof *v);
    for (m = 0; m < 5; m++)
        for (sl = 12; sl <= 24; sl += 12)
            for (i = 0; i < 400000; i++) {
                float fc = 20.0f * powf(900.0f, (float)(i % 40000) / 40000.0f), y;
                P.fmode = m; P.fslope = sl; P.fcut = fc;
                y = filt_svf(v, &P, 0.5f * (rnd01() - 0.5f));
                if (!isfinite(y)) bad++;
                if (fabsf(y) > mx) mx = fabsf(y);
            }
    free(v);
    printf("stability, res 1, drive 3, noise in, cutoff sweeping 20 Hz to 18 kHz: non-finite %d, max |y| %.2f\n", bad, mx);
}


/* The scream: what it does to noise, to a saw, and how the level behaves. */
static void run_sctests(const char *dir)
{
    static const float rs[] = {0.3f, 0.6f, 0.9f};
    static const float fcs[] = {200.0f, 1000.0f, 4000.0f};
    int r, f, i, n = 88200 * 2;
    patch_t P;
    voice_t *v;
    float *x = malloc((size_t)n * sizeof(float));
    char path[512];
    for (f = 0; f < 3; f++)
        for (r = 0; r < 3; r++) {
            double e = 0.0, ph = 0.0; float pk = 0.0f;
            patch_default(&P); P.ftype = F_SVF; P.fmode = FM_SCREAM; P.fcut = fcs[f]; P.fenvmod = 0.0f; P.fres = rs[r]; P.fdrive = 4.0f; P.fratio = 0.42f;
            v = calloc(1, sizeof *v);
            for (i = 0; i < n; i++) {
                float in = 0.25f * (rnd01() - 0.5f), y;
                (void)ph;
                y = filt_svf(v, &P, in);
                x[i] = y; if (fabsf(y) > pk) pk = fabsf(y);
                if (i > n / 2) e += (double)y * y;
            }
            free(v);
            printf("scream, noise in, cutoff %4.0f Hz, res %.1f: rms %.3f, peak %.2f\n", fcs[f], rs[r], sqrt(e / (n / 2)), pk);
            snprintf(path, sizeof path, "%s/t_scream_%d_%d.wav", dir, (int)fcs[f], (int)(rs[r] * 10));
            write_wav(path, x, n, 0.8f);
        }
    free(x);
}

/* The comb: where its peaks land, and how deep the valleys are, measured with sines. */
static float comb_gain_db(const patch_t *P0, float freq)
{
    patch_t P = *P0;
    voice_t *v = calloc(1, sizeof *v);
    int N = 44100, i;
    double si = 0.0, so = 0.0;
    for (i = 0; i < N; i++) {
        float x = (float)(0.002 * sin(2.0 * 3.14159265358979 * (double)freq * (double)i / 44100.0)), y;
        y = filt_comb(v, &P, x);
        if (i >= N / 2) { si += (double)x * x; so += (double)y * y; }
    }
    free(v);
    return (float)(10.0 * log10(so / si + 1e-20));
}

static void run_ctests(const char *dir)
{
    static const char *nm[4] = {"FB", "FBNEG", "FF", "FFNEG"};
    static const float fcs[] = {110.0f, 440.0f, 1000.0f, 3000.0f};
    int m, f;
    patch_t P;
    (void)dir;
    printf("comb: the lowest peak above DC against the cutoff (cents), its height, and the valley after it, in dB\n");
    for (m = 0; m < 4; m++)
        for (f = 0; f < 4; f++) {
            float fr, g, pk = -999.0f, pf = 0.0f, valley;
            patch_default(&P); P.ftype = F_COMB; P.fcmode = m; P.fcut = fcs[f]; P.fenvmod = 0.0f; P.fres = m < 2 ? 0.9f : 0.8f; P.fdamp = 12000.0f;
            for (fr = fcs[f] * 0.85f; fr <= fcs[f] * 1.15f; fr *= 1.002f) { g = comb_gain_db(&P, fr); if (g > pk) { pk = g; pf = fr; } }
            valley = comb_gain_db(&P, fcs[f] * ((m == 1 || m == 3) ? 2.0f : 1.5f));
            printf("  %-5s cutoff %5.0f Hz: peak at %7.1f Hz (%+5.1f cents), %+5.1f dB, valley %+6.1f dB\n", nm[m], fcs[f], pf, 1200.0 * log2(pf / fcs[f]), pk, valley);
        }
}

/* The distortions on a sine: one second of each at a few drives, written as plain wav files for the analysis script. */
static void run_dtests(const char *dir)
{
    static const char *nm[8] = {"soft", "hard", "tube", "fold", "fuzz", "rect", "crush", "cheb"};
    static const int ty[8] = {D_SOFT, D_HARD, D_TUBE, D_FOLD, D_FUZZ, D_RECT, D_CRUSH, D_CHEB};
    static const float dr[6] = {1.0f, 2.0f, 4.0f, 8.0f, 16.0f, 30.0f};
    int m, d, i;
    patch_t P;
    float *x = malloc(44100 * sizeof(float));
    char path[512];
    for (m = 0; m < 8; m++)
        for (d = 0; d < 6; d++) {
            os_t *os = calloc(1, sizeof *os);
            patch_default(&P); P.dist = ty[m]; P.drive = dr[d]; P.mix = 1.0f; P.oversample = 1; P.dchar = m == 4 ? 0.6f : 0.5f;
            for (i = 0; i < 44100; i++) x[i] = dist_proc(&P, os, (float)(0.5 * sin(2.0 * 3.14159265358979 * 220.0 * (double)i / 44100.0)));
            free(os);
            snprintf(path, sizeof path, "%s/d_%s_%d.wav", dir, nm[m], (int)dr[d]);
            write_wav(path, x, 44100, 0.0f);
        }
    free(x);
}

/* The fuzz on a decaying sine: the level of the output against the level of the input, for a fresh and a starved battery. */
static void run_ftests2(void)
{
    static const float cs[4] = {0.0f, 0.4f, 0.7f, 0.95f};
    int c, k, i, n = 44100 * 2;
    printf("fuzz (drive 8) on a 220 Hz sine decaying from 0.5 to 0.002 over 2 s: output rms (dB re the loudest) in 100 ms windows, at input levels\n");
    printf("  input level (peak):");
    for (k = 0; k < 8; k++) printf(" %7.3f", 0.5 * exp(-log(250.0) * (0.1 + 0.25 * k) / 2.0));
    printf("\n");
    for (c = 0; c < 4; c++) {
        patch_t P;
        os_t *os = calloc(1, sizeof *os);
        double e[8] = {0}, mx = 0.0;
        patch_default(&P); P.dist = D_FUZZ; P.drive = 8.0f; P.mix = 1.0f; P.oversample = 1; P.dchar = cs[c];
        for (i = 0; i < n; i++) {
            double t = (double)i / 44100.0, a = 0.5 * exp(-log(250.0) * t / 2.0);
            float y = dist_proc(&P, os, (float)(a * sin(2.0 * 3.14159265358979 * 220.0 * t)));
            int w = (int)((t - 0.05) / 0.25);
            if (w >= 0 && w < 8 && t >= 0.05 + 0.25 * w && t < 0.15 + 0.25 * w) e[w] += (double)y * y;
        }
        for (k = 0; k < 8; k++) { e[k] = sqrt(e[k] / 4410.0); if (e[k] > mx) mx = e[k]; }
        printf("  starve %.2f:        ", cs[c]);
        for (k = 0; k < 8; k++) printf(" %7.1f", 20.0 * log10(e[k] / mx + 1e-9));
        printf("\n");
        free(os);
    }
}

/* How hard the resonance works: the peak over the passband against the cutoff, and a held note for listening. */
static void run_rtests(const char *dir)
{
    static const float fcs[] = {200.0f, 400.0f, 1000.0f, 3000.0f};
    static const float rs[] = {0.8f, 0.9f, 1.0f};
    patch_t P;
    int a, b, i, mode;
    printf("resonance peak over the passband (dB), and the passband gain at cutoff/8, for three settings of RES\n");
    for (a = 0; a < 4; a++) {
        printf("  cutoff %4.0f Hz:", fcs[a]);
        for (b = 0; b < 3; b++) {
            float fc = fcs[a], pass, pk = -999.0f, pkf = fc, g;
            patch_default(&P); P.fcut = fc; P.fenvmod = 0.0f; P.fres = rs[b];
            pass = filt_gain_db_n(&P, fc / 8.0f, 88200);
            for (i = 0; i <= 40; i++) {
                float f = fc * (0.9f + 0.01f * (float)i);
                g = filt_gain_db_n(&P, f, 88200);
                if (g > pk) { pk = g; pkf = f; }
            }
            { float c = pkf; for (i = -10; i <= 10; i++) { float f = c * (1.0f + 0.001f * (float)i); g = filt_gain_db_n(&P, f, 88200); if (g > pk) { pk = g; pkf = f; } } }
            printf("  res %.1f: %+5.1f (passband %+5.1f, at %.0f Hz)", rs[b], pk - pass, pass, pkf);
        }
        printf("\n");
    }
    {   /* the price of the resonance: the bass. FHPR is how far up the feedback high-pass may sit, as a share of the cutoff */
        static const float hr[] = {0.08f, 0.2f, 0.5f, 100.0f};
        printf("bass against resonance, cutoff 300 Hz, RES 0.9: gain at 55 Hz and 110 Hz, resonance peak over the passband\n");
        for (a = 0; a < 4; a++) {
            float pass, pk = -999.0f, g;
            patch_default(&P); P.fcut = 300.0f; P.fenvmod = 0.0f; P.fres = 0.9f; P.fhpr = hr[a];
            pass = filt_gain_db_n(&P, 37.5f, 88200);
            for (i = 0; i <= 40; i++) { g = filt_gain_db_n(&P, 300.0f * (0.9f + 0.01f * (float)i), 88200); if (g > pk) pk = g; }
            printf("  FHPR %5.2f: 55 Hz %+5.1f dB, 110 Hz %+5.1f dB, peak over passband %+5.1f dB\n", hr[a],
                   filt_gain_db_n(&P, 55.0f, 88200), filt_gain_db_n(&P, 110.0f, 88200), pk - pass);
        }
    }
    for (mode = 0; mode < 2; mode++) {              /* a held A1 through the filter at 400 Hz, drive 1.5, as in the demo */
        ev_t e = {0.0f, 1.5f, 55.0f, 0, 0};
        int n;
        float *x;
        char path[512];
        patch_default(&P); P.mono = 1; P.ftype = F_303; P.fcut = 400.0f; P.fenvmod = 0.0f; P.fres = mode ? 0.9f : 0.8f; P.fdrive = 1.5f;
        P.a = 0.002f; P.s = 1.0f;
        x = render(&P, &e, 1, 1.7f, NULL, &n);
        snprintf(path, sizeof path, "%s/t_held_res%d.wav", dir, mode ? 90 : 80);
        write_wav(path, x, n, 0.0f);
        free(x);
    }
}

static void run_ftests(const char *dir)
{
    patch_t P;
    static const float fr[] = {100, 250, 500, 1000, 2000, 4000, 8000};
    static const float rs[] = {0.0f, 0.5f, 0.9f, 1.0f};
    int i, r;
    float pk, pkf;
    patch_default(&P); P.fcut = 1000.0f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
    printf("303 filter, cutoff 1000 Hz, gain in dB at 100 250 500 1000 2000 4000 8000 Hz, then the peak and where it is\n");
    for (r = 0; r < 4; r++) {
        P.fres = rs[r];
        printf("  res %.1f:", rs[r]);
        for (i = 0; i < 7; i++) printf(" %6.1f", filt_gain_db(&P, fr[i]));
        pk = -999.0f; pkf = 0.0f;
        for (i = 300; i <= 2500; i += 10) {
            float g = filt_gain_db(&P, (float)i);
            if (g > pk) { pk = g; pkf = (float)i; }
        }
        printf("   | peak %.1f dB at %.0f Hz\n", pk, pkf);
    }
    P.fres = 0.9f; P.fhp = 0.0f;
    printf("  res 0.9 without the feedback high-pass: 40 Hz %.1f dB, 100 Hz %.1f dB, 250 Hz %.1f dB\n", filt_gain_db(&P, 40.0f), filt_gain_db(&P, 100.0f), filt_gain_db(&P, 250.0f));
    P.fhp = 120.0f;
    printf("  res 0.9 with it (120 Hz):                40 Hz %.1f dB, 100 Hz %.1f dB, 250 Hz %.1f dB\n", filt_gain_db(&P, 40.0f), filt_gain_db(&P, 100.0f), filt_gain_db(&P, 250.0f));

    {   /* stability: full resonance, drive 3, loud noise, the cutoff swept across the range, with and without accent */
        int N = 88200, bad = 0, acc;
        float mx = 0.0f;
        for (acc = 0; acc < 2; acc++) {
            voice_t *v = calloc(1, sizeof *v);
            patch_default(&P); P.fres = 1.0f; P.fdrive = 3.0f; P.fenvmod = 0.0f;
            v->acc = acc ? 1.0f : 0.0f;
            for (i = 0; i < N; i++) {
                float t = (float)i / (float)N, y;
                P.fcut = 20.0f * powf(900.0f, t);
                v->fl[0].fenv = 0.0f;
                y = filt303(v, &P, rnd01() * 2.0f - 1.0f);
                if (!isfinite(y)) bad++;
                if (fabsf(y) > mx) mx = fabsf(y);
            }
            free(v);
        }
        printf("stability, res 1, drive 3, noise in, cutoff 20 Hz to 18 kHz: non-finite %d, max |y| %.3f\n", bad, mx);
    }

    {   /* slide: the pitch must glide and the filter envelope must not restart; accent must open it further */
        int mode;
        for (mode = 0; mode < 2; mode++) {                      /* sine, no filter: the glide */
            ev_t e[2] = {{0.0f, 0.47f, 55.0f, 0, 0}, {0.45f, 0.5f, 110.0f, 0, 1}};
            int n;
            float *x;
            patch_default(&P); P.wf1 = W_SINE; P.mono = 1; P.slide = 0.06f; P.a = 0.002f; P.s = 1.0f; P.r = 0.02f;
            e[1].slide = mode;
            x = render(&P, e, 2, 1.0f, NULL, &n);
            { char path[512]; snprintf(path, sizeof path, "%s/t_glide_%s.wav", dir, mode ? "slide" : "jump"); write_wav(path, x, n, 0.0f); }
            free(x);
        }
        for (mode = 0; mode < 2; mode++) {                      /* saw through the filter: the envelope */
            ev_t e[2] = {{0.0f, 0.47f, 55.0f, 0, 0}, {0.45f, 0.5f, 55.0f, 0, 1}};
            int n;
            float *x;
            patch_default(&P); P.mono = 1; P.ftype = F_303; P.fcut = 300.0f; P.fres = 0.3f; P.fenvmod = 1.0f; P.fdecay = 0.4f;
            P.a = 0.002f; P.s = 1.0f; P.r = 0.02f;
            e[1].slide = mode;
            x = render(&P, e, 2, 1.0f, NULL, &n);
            { char path[512]; snprintf(path, sizeof path, "%s/t_env_%s.wav", dir, mode ? "slide" : "retrig"); write_wav(path, x, n, 0.0f); }
            free(x);
        }
        for (mode = 0; mode < 2; mode++) {                      /* accent on and off */
            ev_t e[1] = {{0.0f, 0.6f, 55.0f, 0, 0}};
            int n;
            float *x;
            patch_default(&P); P.mono = 1; P.ftype = F_303; P.fcut = 300.0f; P.fres = 0.5f; P.fenvmod = 0.5f; P.fdecay = 0.5f;
            P.a = 0.002f; P.s = 1.0f; P.r = 0.02f; P.accamt = 1.0f;
            e[0].acc = mode;
            x = render(&P, e, 1, 0.8f, NULL, &n);
            { char path[512]; snprintf(path, sizeof path, "%s/t_acc_%s.wav", dir, mode ? "on" : "off"); write_wav(path, x, n, 0.0f); }
            free(x);
        }
    }
}

/* -------------------------------------------------------------- demos --- */
static void au_bass(patch_t *P, float t)
{
    P->semi2 = 4.0f + 14.0f * (0.5f - 0.5f * cosf(TWO_PI * t / 6.0f));
    P->drive = 5.0f + 4.0f * sinf(TWO_PI * t / 3.0f);
}
static void au_lead(patch_t *P, float t) { P->detune = 10.0f + 30.0f * (t / 4.5f > 1.0f ? 1.0f : t / 4.5f); }
static void au_fm(patch_t *P, float t) { P->fm = 1.6f * (0.5f - 0.5f * cosf(TWO_PI * t / 5.0f)); P->drive = 2.0f + 3.0f * (t / 5.0f); }
static void au_pwm(patch_t *P, float t) { P->pw1 = 0.3f + 0.25f * sinf(TWO_PI * t / 4.0f); P->pw2 = 0.3f + 0.25f * sinf(TWO_PI * t / 5.3f + 1.0f); }
static void au_sweep(patch_t *P, float t) { P->fcut = 150.0f * exp2f(5.2f * t / 5.0f); }
static void au_sweep_hi(patch_t *P, float t) { P->fcut = 360.0f * exp2f(5.2f * t / 5.0f); }   /* the scream: the cutoff is its higher peak */
static void au_combbass(patch_t *P, float t) { P->fcut = 110.0f * exp2f(2.0f * t / 5.0f); }   /* from A2 up two octaves, through the harmonics of the note */
static void au_dist30(patch_t *P, float t) { float x = t < 3.3f ? t / 3.3f : (t - 3.3f) / 3.3f; P->drive = powf(30.0f, x); }   /* 1 to 30 */
static void au_acid(patch_t *P, float t) { P->fcut = 220.0f * exp2f(3.0f * t / 7.5f); }
static void au_xmod(patch_t *P, float t) { float x = 0.5f * t / 6.0f; P->xm12 = x; P->xm21 = 0.6f * x; }

static void demo_rms(const char *dir, const char *name, patch_t *P, const ev_t *ev, int nev, float total, autom_fn au)
{
    char path[512];
    int n, i;
    float *x = render(P, ev, nev, total, au, &n), pk = 0.0f, rms = 0.0f, sc;
    for (i = 0; i < n; i++) { if (fabsf(x[i]) > pk) pk = fabsf(x[i]); rms += x[i] * x[i]; }
    rms = sqrtf(rms / (float)n);
    sc = 0.18f / rms;
    if (pk * sc > 0.95f) sc = 0.95f / pk;
    printf("%-14s raw peak %.2f, rms %.3f, scaled by %.2f to rms %.3f\n", name, pk, rms, sc, rms * sc);
    for (i = 0; i < n; i++) x[i] *= sc;
    snprintf(path, sizeof path, "%s/%s.wav", dir, name);
    write_wav(path, x, n, 0.0f);
    free(x);
}

static void demo(const char *dir, const char *name, patch_t *P, const ev_t *ev, int nev, float total, autom_fn au)
{
    char path[512];
    int n, i;
    float *x = render(P, ev, nev, total, au, &n), pk = 0.0f, rms = 0.0f;
    for (i = 0; i < n; i++) { if (fabsf(x[i]) > pk) pk = fabsf(x[i]); rms += x[i] * x[i]; }
    printf("%-10s raw peak %.2f, rms %.3f, normalised to 0.8 peak\n", name, pk, sqrtf(rms / (float)n));
    snprintf(path, sizeof path, "%s/%s.wav", dir, name);
    write_wav(path, x, n, 0.8f);
    free(x);
}

typedef struct { int note, acc, slide; } step_t;

static int build_acid(const step_t *pat, int ns, int reps, float step, float gate, ev_t *ev)
{
    int n = 0, r, i;
    for (r = 0; r < reps; r++)
        for (i = 0; i < ns; i++) {
            if (pat[i].note < 0) continue;
            ev[n].t = (float)(r * ns + i) * step; ev[n].freq = mtof((float)pat[i].note);
            ev[n].acc = pat[i].acc; ev[n].slide = pat[i].slide; ev[n].dur = gate * step;
            n++;
        }
    for (i = 0; i + 1 < n; i++)                               /* the note before a slide holds until the next begins */
        if (ev[i + 1].slide) { float need = ev[i + 1].t - ev[i].t + 0.02f; if (need > ev[i].dur) ev[i].dur = need; }
    return n;
}

static void run_demos(const char *dir)
{
    patch_t P;
    {   /* bass: osc 2 saw heard, reset by osc 1 and swept upward, hard distortion */
        static const float notes[8] = {28, 28, 31, 28, 33, 28, 35, 38};
        ev_t ev[8];
        int i;
        memset(ev, 0, sizeof ev);
        for (i = 0; i < 8; i++) { ev[i].t = 0.7f * (float)i; ev[i].dur = 0.6f; ev[i].freq = mtof(notes[i]); }
        patch_default(&P); P.sync = 1; P.lvl1 = 0.0f; P.lvl2 = 1.0f; P.dist = D_HARD; P.oversample = 1; P.mix = 0.8f;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.7f; P.r = 0.15f;
        demo(dir, "bass_sync", &P, ev, 8, 6.0f, au_bass);
    }
    {   /* lead: unison of 5, detune opening, soft saturation */
        static const float notes[8] = {57, 60, 64, 67, 64, 60, 57, 55};
        ev_t ev[8];
        int i;
        memset(ev, 0, sizeof ev);
        for (i = 0; i < 8; i++) { ev[i].t = 0.5f * (float)i; ev[i].dur = 0.45f; ev[i].freq = mtof(notes[i]); }
        patch_default(&P); P.uni = 5; P.phr1 = P.phr2 = 1.0f; P.dist = D_SOFT; P.drive = 4.0f; P.mix = 0.7f; P.oversample = 1;
        P.a = 0.01f; P.d = 0.2f; P.s = 0.8f; P.r = 0.3f;
        demo(dir, "lead_unison", &P, ev, 8, 4.5f, au_lead);
    }
    {   /* growl: FM from a sine modulator at twice the note, swept, then folded */
        ev_t ev[1] = {{0.0f, 4.6f, 0.0f, 0, 0}};
        ev[0].freq = mtof(38);
        patch_default(&P); P.fmratio = 2.0f; P.dist = D_FOLD; P.oversample = 1; P.mix = 1.0f; P.a = 0.05f; P.s = 1.0f; P.r = 0.3f;
        demo(dir, "fm_growl", &P, ev, 1, 5.0f, au_fm);
    }
    {   /* chord of four: pulse waves with PWM moving, a second pulse an octave up, a little fold */
        static const float notes[4] = {45, 52, 57, 60};
        ev_t ev[4];
        int i;
        memset(ev, 0, sizeof ev);
        for (i = 0; i < 4; i++) { ev[i].t = 0.0f; ev[i].dur = 5.2f; ev[i].freq = mtof(notes[i]); }
        patch_default(&P); P.wf1 = W_PULSE; P.wf2 = W_PULSE; P.semi2 = 12.0f; P.lvl1 = 0.7f; P.lvl2 = 0.4f;
        P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.dist = D_FOLD; P.drive = 1.6f; P.mix = 0.5f; P.oversample = 1;
        P.a = 0.4f; P.d = 0.5f; P.s = 0.9f; P.r = 0.8f;
        demo(dir, "pwm_chord", &P, ev, 4, 6.0f, au_pwm);
    }
    {   /* acid line: 303-style, 128 BPM, saw, resonant filter, accents and slides, the cutoff opened by hand over four bars */
        static const step_t pat[16] = {
            {33, 1, 0}, {33, 0, 0}, {45, 0, 0}, {33, 0, 0}, {36, 0, 0}, {-1, 0, 0}, {33, 1, 0}, {38, 0, 1},
            {33, 0, 0}, {45, 1, 0}, {-1, 0, 0}, {33, 0, 0}, {40, 1, 1}, {38, 0, 1}, {33, 0, 0}, {45, 1, 0}};
        ev_t ev[80];
        int n;
        memset(ev, 0, sizeof ev);
        n = build_acid(pat, 16, 4, 60.0f / 128.0f / 4.0f, 0.55f, ev);
        patch_default(&P); P.mono = 1; P.wf1 = W_SAW; P.ftype = F_303; P.fcut = 220.0f; P.fres = 0.9f; P.fenvmod = 0.6f;
        P.fdecay = 0.35f; P.fdrive = 1.5f; P.accamt = 0.8f; P.slide = 0.06f;
        P.dist = D_SOFT; P.drive = 2.0f; P.mix = 0.4f; P.oversample = 1; P.distpos = DP_POST;
        P.a = 0.003f; P.d = 0.1f; P.s = 1.0f; P.r = 0.02f;
        demo(dir, "acid_303", &P, ev, n, 8.0f, au_acid);
        /* extreme variant: resonance almost at self-oscillation, hard clip after, loop drive kept low so the resonance is not squashed */
        P.fres = 0.97f; P.fenvmod = 0.9f; P.fdecay = 0.25f; P.fdrive = 1.5f; P.accamt = 1.0f;
        P.dist = D_HARD; P.drive = 6.0f; P.mix = 0.7f; P.oversample = 2;
        demo(dir, "acid_303_extreme", &P, ev, n, 8.0f, au_acid);
    }
    {   /* the multimode filter: a held chord of detuned saws, the cutoff swept up over five seconds */
        static const char *nm[4] = {"svf_lp24", "svf_bp", "svf_hp", "svf_notch"};
        ev_t ev[4];
        int m, i;
        for (m = 0; m < 4; m++) {
            for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
            patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = m; P.fslope = (m == 0 || m == 3) ? 24 : 12;
            P.fres = m == 3 ? 0.0f : 0.7f; P.fwidth = 2.0f; P.fenvmod = 0.0f; P.fdrive = 1.5f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
            demo(dir, nm[m], &P, ev, 4, 5.2f, au_sweep);
        }
    }
    {   /* the band-pass: wide with steep flanks, and narrow */
        ev_t ev[4];
        int m, i;
        for (m = 0; m < 2; m++) {
            for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
            patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_BP; P.fslope = 24;
            P.fwidth = m ? 0.6f : 2.5f; P.fres = m ? 0.6f : 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.5f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
            demo(dir, m ? "svf_bp_narrow" : "svf_bp_wide", &P, ev, 4, 5.2f, au_sweep);
        }
    }
    {   /* the wide notch, 24 dB flanks, three octaves, with a little edge resonance */
        ev_t ev[4];
        int i;
        for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
        patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_NOTCH; P.fslope = 24;
        P.fwidth = 3.0f; P.fres = 0.4f; P.fenvmod = 0.0f; P.fdrive = 1.5f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
        demo(dir, "svf_notch_wide", &P, ev, 4, 5.2f, au_sweep);
    }
    {   /* the double notch: two bands of one octave, three octaves apart, swept; and a closer, wider pair */
        ev_t ev[4];
        int m, i;
        for (m = 0; m < 2; m++) {
            for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
            patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_DNOTCH; P.fslope = 24;
            P.fwidth = m ? 2.0f : 1.5f; P.fspread = m ? 2.5f : 3.0f; P.fres = m ? 0.3f : 0.0f; P.fenvmod = 0.0f; P.fdrive = 1.5f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
            demo(dir, m ? "svf_dnotch_close" : "svf_dnotch", &P, ev, 4, 5.2f, au_sweep);
        }
    }
    {   /* the scream: a saw chord and a single low note, cutoff swept, the resonator ringing and clipped */
        ev_t ev[4];
        int m, i;
        for (m = 0; m < 2; m++) {
            for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(m ? 33.0f : nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
            patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_SCREAM; P.fres = m ? 0.8f : 0.8f; P.fratio = m ? 0.32f : 0.42f;
            P.fenvmod = 0.0f; P.fdrive = 2.0f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
            demo(dir, m ? "svf_scream_bass" : "svf_scream", &P, ev, m ? 1 : 4, 5.2f, au_sweep_hi);
        }
    }
    {   /* the comb: a resonator swept over a saw chord, a flanger-like feedforward sweep, and a bass note whose comb climbs the harmonics */
        ev_t ev[4];
        int m, i;
        for (m = 0; m < 3; m++) {
            for (i = 0; i < 4; i++) { static const float nt[4] = {45, 52, 57, 60}; ev[i].t = 0.1f; ev[i].dur = 4.6f; ev[i].freq = mtof(m == 2 ? 33.0f : nt[i]); ev[i].acc = 0; ev[i].slide = 0; }
            patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_COMB; P.fenvmod = 0.0f; P.a = 0.05f; P.s = 1.0f; P.r = 0.2f;
            P.fcmode = m == 1 ? CM_FF : CM_FB; P.fres = m == 1 ? 1.0f : m == 0 ? 0.92f : 0.97f; P.fdamp = m == 0 ? 5000.0f : 9000.0f;
            if (m == 2) P.uni = 1;
            demo(dir, m == 0 ? "comb_fb" : m == 1 ? "comb_ff" : "comb_bass", &P, ev, m == 2 ? 1 : 4, 5.2f, m == 2 ? au_combbass : au_sweep);
        }
    }
    {   /* the distortions after a 24 dB low-pass at 500 Hz, a note and then a chord with a slow release, same rms. First the drive 1 to 30
         * in each (sweep), then with the drive fixed and the input level dying away over 2.5 s (decay) to hear how they break up */
        static const char *nm[9] = {"soft", "hard", "tube", "fold", "fuzz", "rect", "crush", "cheb", "fuzzdead"};
        static const int ty[9] = {D_SOFT, D_HARD, D_TUBE, D_FOLD, D_FUZZ, D_RECT, D_CRUSH, D_CHEB, D_FUZZ};
        static const float nt[4] = {45, 52, 57, 60};
        ev_t ev[5];
        int m, i, pass;
        char name[64];
        for (pass = 0; pass < 2; pass++) {
            float t2 = pass ? 3.9f : 3.4f, dur = pass ? 2.6f : 2.2f;
            ev[0].t = 0.1f; ev[0].dur = dur; ev[0].freq = mtof(45.0f); ev[0].acc = 0; ev[0].slide = 0;
            for (i = 0; i < 4; i++) { ev[1 + i].t = t2; ev[1 + i].dur = dur; ev[1 + i].freq = mtof(nt[i]); ev[1 + i].acc = 0; ev[1 + i].slide = 0; }
            for (m = 0; m < 9; m++) {
                if (pass && (m == 0 || m == 5 || m == 7 || m == 3)) continue;
                patch_default(&P); P.phr1 = P.phr2 = 1.0f; P.a = 0.01f; P.s = 1.0f; P.r = 0.8f; P.lvl1 = 0.5f;
                P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 500.0f; P.fres = 0.3f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
                P.dist = ty[m]; P.drive = pass ? (m == 6 ? 5.0f : 8.0f) : 1.0f; P.mix = 1.0f; P.oversample = 1; P.distpos = DP_POST;
                P.dchar = m == 4 ? 0.6f : m == 8 ? 0.95f : m == 6 ? 0.2f : 0.5f;
                if (pass) P.pre_d = 2.5f;
                snprintf(name, sizeof name, "%s_%s", pass ? "decay" : "distv4", nm[m]);
                demo_rms(dir, name, &P, ev, 5, pass ? 7.4f : 6.6f, pass ? NULL : au_dist30);
            }
        }
    }
    {   /* cross modulation: a bass line, the depth growing over six seconds, oscillator section at 4x */
        static const float notes[3] = {33, 29, 28};
        static const float ts[3] = {0.0f, 3.0f, 4.5f}, du[3] = {2.95f, 1.45f, 1.45f};
        ev_t ev[3];
        int i;
        memset(ev, 0, sizeof ev);
        for (i = 0; i < 3; i++) { ev[i].t = ts[i]; ev[i].dur = du[i]; ev[i].freq = mtof(notes[i]); }
        patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SAW; P.semi2 = 7.03f; P.lvl1 = 0.7f; P.lvl2 = 0.5f;
        P.osc_os = 2; P.xsrc = 0; P.dist = D_SOFT; P.drive = 3.0f; P.mix = 0.5f; P.oversample = 1;
        P.a = 0.01f; P.d = 0.2f; P.s = 0.9f; P.r = 0.3f;
        demo(dir, "xmod_bass", &P, ev, 3, 6.0f, au_xmod);
    }
}


/* FM, AM and RM demos: each a short line or a held note with one amount swept, all at the same rms. */
static void au_fm2(patch_t *P, float t) { P->fm = 1.2f * (t < 5.0f ? t / 5.0f : 1.0f); }
static void au_fm2sync(patch_t *P, float t) { P->semi2 = 24.0f * (0.5f - 0.5f * cosf(TWO_PI * t / 6.0f)); }
static void au_am2(patch_t *P, float t) { P->am = t < 3.0f ? t / 3.0f : 1.0f; P->semi2 = -12.0f + (t < 3.0f ? 0.0f : 7.0f * (t - 3.0f) / 3.0f); }
static void au_rm2(patch_t *P, float t) { P->rm = t < 2.0f ? t / 2.0f : 1.0f; P->semi2 = 6.7f + 1.5f * sinf(TWO_PI * t / 7.0f); }
static void au_combo(patch_t *P, float t) { P->fm = 0.25f + 0.25f * sinf(TWO_PI * t / 3.0f); P->semi2 = 12.0f + 7.0f * (0.5f - 0.5f * cosf(TWO_PI * t / 4.0f)); }

static void run_mdemos(const char *dir)
{
    patch_t P;
    static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
    ev_t ev[8];
    int i;
    memset(ev, 0, sizeof ev);
    for (i = 0; i < 8; i++) { ev[i].t = 0.75f * (float)i; ev[i].dur = 0.65f; ev[i].freq = mtof(bass[i]); }
    /* 1, 2: FM from osc 2 an octave up, the amount rising 0 to 1.2 over five seconds: with osc 2's sine, then with its saw */
    patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SAW; P.semi2 = 12.0f; P.lvl1 = 1.0f; P.fmsrc = 1; P.modwave = 0; P.osc_os = 2;
    P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.1f;
    demo_rms(dir, "fm_osc2_sine", &P, ev, 8, 6.2f, au_fm2);
    P.modwave = 1; P.osc_os = 4;
    demo_rms(dir, "fm_osc2_wave", &P, ev, 8, 6.2f, au_fm2);
    /* 3: osc 2 reset by osc 1 and swept over two octaves while it modulates osc 1 (FM 0.4, its sine): the sync sweep, through the carrier */
    patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SINE; P.sync = 1; P.lvl1 = 1.0f; P.fmsrc = 1; P.fm = 0.4f; P.osc_os = 4;
    P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.1f;
    demo_rms(dir, "fm_sync_sweep", &P, ev, 8, 6.2f, au_fm2sync);
    /* 4: AM, a held low note, osc 2 an octave under (a growl an octave down), then osc 2 climbing a fifth */
    {   ev_t e[1] = {{0.1f, 5.8f, 0.0f, 0, 0}};
        e[0].freq = mtof(40);
        patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SAW; P.lvl1 = 1.0f; P.modwave = 1; P.osc_os = 4; P.a = 0.01f; P.s = 1.0f; P.r = 0.2f;
        demo_rms(dir, "am_growl", &P, e, 1, 6.2f, au_am2);
    }
    /* 5: RM, a chord of triangles, osc 2 at an inharmonic +6.7 semitones that wanders a little: bells, metal */
    {   static const float nt[4] = {57, 60, 64, 69};
        ev_t e[4];
        for (i = 0; i < 4; i++) { e[i].t = 0.1f; e[i].dur = 5.0f; e[i].freq = mtof(nt[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.phr1 = P.phr2 = 1.0f; P.wf1 = W_TRI; P.wf2 = W_SINE; P.lvl1 = 1.0f; P.modwave = 0; P.osc_os = 2; P.a = 0.005f; P.d = 1.5f; P.s = 0.5f; P.r = 0.8f;
        demo_rms(dir, "rm_metal", &P, e, 4, 6.2f, au_rm2);
    }
    /* 6: all three at once on the bass line, osc 2 synced and moving, through the hard clip: the aggressive end */
    patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_PULSE; P.pw2 = 0.3f; P.sync = 1; P.lvl1 = 1.0f; P.fmsrc = 1; P.modwave = 1;
    P.am = 0.4f; P.rm = 0.5f; P.osc_os = 4;
    P.dist = D_HARD; P.drive = 5.0f; P.mix = 0.8f; P.oversample = 1; P.distpos = DP_POST;
    P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2500.0f; P.fres = 0.3f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
    P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.1f;
    demo_rms(dir, "fm_am_rm_combo", &P, ev, 8, 6.2f, au_combo);
}

/* RATIO demos */
static void au_ratsteps(patch_t *P, float t) { static const int st[6] = {5, 10, 12, 14, 15, 17}; int i = (int)(t / 1.0f); P->rat2 = st[i < 0 ? 0 : i > 5 ? 5 : i]; }
static void run_rdemos(const char *dir)
{
    patch_t P;
    int i;
    {   /* one held note, sine into sine, FM 0.5, the ratio stepping each second through 1 2 3 4 5 7 */
        ev_t e[1] = {{0.05f, 5.9f, 0.0f, 0, 0}};
        e[0].freq = mtof(45);
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.lvl1 = 1.0f; P.o2ratio = 1; P.fmsrc = 1; P.fm = 0.5f; P.osc_os = 2;
        P.a = 0.005f; P.s = 1.0f; P.r = 0.1f;
        demo_rms(dir, "fm_ratio_steps", &P, e, 1, 6.1f, au_ratsteps);
    }
    {   /* bells: a chord, sine into sine at 7:5 (1.4), FM 0.6, a long decay */
        static const float nt[8] = {64, 67, 71, 76, 62, 66, 69, 74};
        ev_t e[8];
        for (i = 0; i < 8; i++) { e[i].t = 0.1f + (i < 4 ? 0.0f : 3.0f) + 0.08f * (float)(i & 3); e[i].dur = 0.3f; e[i].freq = mtof(nt[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.lvl1 = 1.0f; P.o2ratio = 1; P.rat2 = 8; P.fmsrc = 1; P.fm = 0.6f; P.osc_os = 2;
        P.a = 0.002f; P.d = 2.5f; P.s = 0.0f; P.r = 2.5f;
        demo_rms(dir, "fm_ratio_bell", &P, e, 8, 6.2f, NULL);
    }
    {   /* bass: saw carrier, osc 2 a sine at 1:1, FM 0.35, then the same at 1:2 (osc 2 an octave under) in a second file, hard clip */
        static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
        ev_t e[8];
        memset(e, 0, sizeof e);
        for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.65f; e[i].freq = mtof(bass[i]); }
        patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SINE; P.lvl1 = 1.0f; P.o2ratio = 1; P.rat2 = 5; P.fmsrc = 1; P.fm = 0.35f; P.osc_os = 2;
        P.dist = D_HARD; P.drive = 4.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.1f;
        demo_rms(dir, "fm_ratio_bass_1to1", &P, e, 8, 6.2f, NULL);
        P.rat2 = 2;
        demo_rms(dir, "fm_ratio_bass_1to2", &P, e, 8, 6.2f, NULL);
    }
}

/* Envelope demos, all at the same rms. */
static void au_ecurve(patch_t *P, float t) { float c = t < 2.0f ? -1.0f : t < 4.0f ? 0.0f : 1.0f; P->cd1 = c; P->cr1 = c; }
static void run_edemos(const char *dir)
{
    patch_t P;
    int i;
    static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
    ev_t ev[12];
    memset(ev, 0, sizeof ev);
    {   /* 1: the decay curve, four plucks each: -1 (falls fast and lingers), 0 (straight), +1 (holds and drops) */
        static const float nt[12] = {57, 60, 64, 67, 57, 60, 64, 67, 57, 60, 64, 67};
        for (i = 0; i < 12; i++) { ev[i].t = 0.05f + 0.5f * (float)i; ev[i].dur = 0.45f; ev[i].freq = mtof(nt[i]); }
        patch_default(&P); P.uni = 2; P.detune = 8.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2500.0f; P.fres = 0.2f; P.fenvmod = 0.0f;
        P.a = 0.002f; P.d = 0.45f; P.s = 0.0f; P.r = 0.3f;
        demo_rms(dir, "env_curves", &P, ev, 12, 6.2f, au_ecurve);
    }
    for (i = 0; i < 8; i++) { ev[i].t = 0.75f * (float)i; ev[i].dur = 0.6f; ev[i].freq = mtof(bass[i]); }
    {   /* 2: ENV2 on the cutoff of a 24 dB low-pass, 4 octaves, a fast decay to nothing */
        patch_default(&P); P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 150.0f; P.fres = 0.6f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.a2 = 0.002f; P.d2 = 0.25f; P.s2 = 0.0f; P.r2 = 0.2f; P.cd2 = -0.8f; mx_route(&P, MS_ENV2, MD_CUT, 4.0f);
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        demo_rms(dir, "env2_filter", &P, ev, 8, 6.2f, NULL);
    }
    {   /* 3: ENV2 looping A-D on the cutoff of a held chord: a rhythm about 4.5 times a second, sustain 0.2 as the floor */
        static const float nt[4] = {45, 52, 57, 60};
        ev_t e[4];
        for (i = 0; i < 4; i++) { e[i].t = 0.1f; e[i].dur = 4.6f; e[i].freq = mtof(nt[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 300.0f; P.fres = 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.a2 = 0.02f; P.d2 = 0.2f; P.s2 = 0.2f; P.r2 = 0.5f; P.cd2 = -0.6f; P.loop2 = ELOOP_AD; mx_route(&P, MS_ENV2, MD_CUT, 3.5f);
        P.a = 0.05f; P.s = 1.0f; P.r = 1.0f;
        demo_rms(dir, "env2_loop_ad", &P, e, 4, 6.2f, NULL);
    }
    {   /* 4: ENV2 looping A-D-R on the FM of a sine (osc 2 at 2:1); the key goes up at 2.5 s, and ENV2 keeps going through a 3 s release */
        ev_t e[1] = {{0.1f, 2.4f, 0.0f, 0, 0}};
        e[0].freq = mtof(45);
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.o2ratio = 1; P.rat2 = 10; P.fmsrc = 1; P.fm = 0.05f; P.osc_os = 2;
        P.a2 = 0.15f; P.d2 = 0.1f; P.s2 = 0.4f; P.r2 = 0.35f; P.ca2 = 0.6f; P.cr2 = -0.5f; P.loop2 = ELOOP_ADR; mx_route(&P, MS_ENV2, MD_FM, 0.9f);
        P.a = 0.01f; P.s = 1.0f; P.r = 3.0f; P.cr1 = -0.3f;
        demo_rms(dir, "env2_loop_adr_fm", &P, e, 1, 6.2f, NULL);
    }
    {   /* 5: ENV1 looping A-D-R: a held chord chopped into a stutter; when the keys go up the loop ends with its release */
        static const float nt[4] = {45, 52, 57, 64};
        ev_t e[8];
        for (i = 0; i < 8; i++) { e[i].t = i < 4 ? 0.1f : 3.2f; e[i].dur = 2.6f; e[i].freq = mtof(nt[i & 3] - (i < 4 ? 0 : 2)); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2000.0f; P.fres = 0.2f; P.fenvmod = 0.0f;
        P.a = 0.004f; P.d = 0.06f; P.s = 0.5f; P.r = 0.07f; P.cd1 = -0.5f; P.cr1 = -0.8f; P.loop1 = ELOOP_ADR;
        demo_rms(dir, "env1_loop_adr", &P, e, 8, 6.2f, NULL);
    }
    {   /* 6: ENV2 on osc 2's pitch, osc 2 synced to osc 1 and heard: +24 semitones falling in 0.15 s on every note, the sync "zap" */
        patch_default(&P); P.sync = 1; P.lvl1 = 0.3f; P.lvl2 = 0.8f; P.osc_os = 2;
        P.a2 = 0.001f; P.d2 = 0.15f; P.s2 = 0.0f; P.r2 = 0.1f; P.cd2 = -0.7f; mx_route(&P, MS_ENV2, MD_PITCH2, 24.0f);
        P.dist = D_HARD; P.drive = 3.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        demo_rms(dir, "env2_sync_zap", &P, ev, 8, 6.2f, NULL);
    }
}

/* LFO demos, all at the same rms. */
static void au_lshapes(patch_t *P, float t) { int w = (int)(t / 1.0f); if (w > 6) w = 6; if (P->lfo[0].wave != w) { lfo_preset(&P->lfo[0], w); P->lfo[0].wave = w; } }
static void au_lwob(patch_t *P, float t) { static const int dv[4] = {5, 5, 6, 4}, md[4] = {LD_STRAIGHT, LD_TRIPLET, LD_STRAIGHT, LD_DOTTED}; int k = (int)(t / (60.0f / 140.0f * 4.0f)); if (k > 3) k = 3; P->lfo[0].div = dv[k]; P->lfo[0].divmod = md[k]; }
static void au_lsh(patch_t *P, float t) { P->lfo[0].wave = t < 3.1f ? LW_SH : LW_RANDOM; }
static void au_lslope(patch_t *P, float t) { P->lfo[0].slope = t < 2.0f ? 0.0f : t < 4.0f ? 0.4f : 1.0f; }
static void run_ldemos(const char *dir)
{
    patch_t P;
    int i;
    static const float ch[4] = {45, 52, 57, 60};
    ev_t e[8];
    {   /* 1: the seven shapes in turn, one second each, at 3 Hz on the cutoff of a held chord (3 octaves) */
        for (i = 0; i < 4; i++) { e[i].t = 0.0f; e[i].dur = 7.0f; e[i].freq = mtof(ch[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 250.0f; P.fres = 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.lfo[0].rate = 3.0f; P.lfo[0].bipolar = 0; mx_route(&P, MS_LFO1 + 0, MD_CUT, 3.0f); P.lfo[0].retrig = 0;
        P.a = 0.02f; P.s = 1.0f; P.r = 0.2f;
        demo_rms(dir, "lfo_shapes", &P, e, 4, 7.2f, au_lshapes);
    }
    {   /* 2: a wobble bass at 140 BPM, synced: a bar each of 1/8, 1/8 triplet, 1/16 and 1/4 dotted, sine on a resonant low-pass */
        static const float b[4] = {29, 29, 32, 27};
        g_bpm = 140.0f;
        for (i = 0; i < 4; i++) { e[i].t = (float)i * 60.0f / 140.0f * 4.0f; e[i].dur = 60.0f / 140.0f * 4.0f - 0.02f; e[i].freq = mtof(b[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.wf2 = W_SAW; P.semi2 = 0.07f; P.lvl2 = 0.8f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 120.0f; P.fres = 0.65f; P.fenvmod = 0.0f; P.fdrive = 1.5f;
        P.lfo[0].sync = 1; P.lfo[0].bipolar = 0; mx_route(&P, MS_LFO1 + 0, MD_CUT, 4.5f); P.lfo[0].phase = 0.75f;   /* starts closed */
        P.dist = D_TUBE; P.drive = 4.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST;
        P.a = 0.003f; P.s = 1.0f; P.r = 0.05f;
        demo_rms(dir, "lfo_wobble_sync", &P, e, 4, 4.0f * 60.0f / 140.0f * 4.0f + 0.1f, au_lwob);
        g_bpm = 120.0f;
    }
    {   /* 3: a drawn 8-point shape on the amplifier, synced to a bar at 120 BPM: a gate pattern with curved tails */
        static const lpt_t gate[8] = {{0.0f, 1.0f, -0.6f, 0}, {0.18f, -1.0f, 0.0f, 0}, {0.25f, 1.0f, -0.6f, 0}, {0.43f, -1.0f, 0.0f, 0},
                                      {0.5f, 1.0f, 0.0f, 0}, {0.69f, 0.6f, -0.8f, 0}, {0.75f, -1.0f, 0.0f, 0}, {0.875f, 1.0f, -0.9f, 0}};
        for (i = 0; i < 4; i++) { e[i].t = 0.0f; e[i].dur = 6.0f; e[i].freq = mtof(ch[i] + 12.0f); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.uni = 4; P.detune = 18.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 12; P.fcut = 3500.0f; P.fres = 0.1f; P.fenvmod = 0.0f;
        P.lfo[0].wave = LW_CUSTOM; memcpy(P.lfo[0].pt, gate, sizeof gate); P.lfo[0].np = 8; P.lfo[0].sync = 1; P.lfo[0].div = 3; mx_route(&P, MS_LFO1 + 0, MD_AMP, 1.0f);   /* 1/2: two gate patterns a bar */
        P.a = 0.005f; P.s = 1.0f; P.r = 0.3f;
        demo_rms(dir, "lfo_custom_gate", &P, e, 4, 6.2f, NULL);
    }
    {   /* 4: envelope mode: one cycle of a drawn rise-and-fall on the FM of each note, 0.6 s, then held */
        static const lpt_t sw[3] = {{0.0f, -1.0f, 0.7f, 0}, {0.3f, 1.0f, -0.7f, 0}, {1.0f, -0.6f, 0.0f, 0}};
        static const float nt[6] = {45, 48, 52, 45, 43, 40};
        for (i = 0; i < 6; i++) { e[i].t = 0.05f + 1.0f * (float)i; e[i].dur = 0.9f; e[i].freq = mtof(nt[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.wf1 = W_SINE; P.wf2 = W_SINE; P.o2ratio = 1; P.rat2 = 12; P.fmsrc = 1; P.fm = 0.35f; P.osc_os = 2;
        P.lfo[0].wave = LW_CUSTOM; memcpy(P.lfo[0].pt, sw, sizeof sw); P.lfo[0].np = 3; P.lfo[0].envmode = 1; P.lfo[0].rate = 1.0f / 0.6f; mx_route(&P, MS_LFO1 + 0, MD_FM, 0.35f);
        P.a = 0.005f; P.d = 0.5f; P.s = 0.6f; P.r = 0.08f;
        demo_rms(dir, "lfo_envmode_fm", &P, e, 6, 6.1f, NULL);
    }
    {   /* 5: fade: a deep vibrato (a semitone) that dies away over 0.8 s on each note of a slow line */
        static const float nt[5] = {64, 67, 69, 67, 62};
        for (i = 0; i < 5; i++) { e[i].t = 0.05f + 1.2f * (float)i; e[i].dur = 1.1f; e[i].freq = mtof(nt[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.wf1 = W_SAW; P.uni = 2; P.detune = 6.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2200.0f; P.fres = 0.2f; P.fenvmod = 0.0f;
        P.lfo[0].rate = 6.0f; mx_route(&P, MS_LFO1 + 0, MD_PITCH, 1.0f); P.lfo[0].fade = 0.8f;
        P.a = 0.01f; P.s = 1.0f; P.r = 0.15f;
        demo_rms(dir, "lfo_fade_vibrato", &P, e, 5, 6.2f, NULL);
    }
    {   /* 6: audio rate: LFO 1 a sine at 1.5 times the note's A (165 Hz) on the cutoff, 2 octaves; LFO 2 at 40 Hz S&H on osc 2's pitch */
        ev_t f1[1] = {{0.05f, 5.8f, 0.0f, 0, 0}};
        f1[0].freq = mtof(33);
        patch_default(&P); P.lvl2 = 0.6f; P.semi2 = 12.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 12; P.fcut = 700.0f; P.fres = 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.lfo[0].rate = 82.5f; mx_route(&P, MS_LFO1 + 0, MD_CUT, 2.0f);
        P.lfo[1].wave = LW_SH; P.lfo[1].rate = 40.0f; mx_route(&P, MS_LFO1 + 1, MD_PITCH2, 7.0f);
        P.a = 0.01f; P.s = 1.0f; P.r = 0.2f;
        demo_rms(dir, "lfo_audio_rate", &P, f1, 1, 6.1f, NULL);
    }
    {   /* 7: S&H for three seconds, then RANDOM (the same random values joined smoothly), synced to 1/16 on cutoff and resonance-heavy filter */
        for (i = 0; i < 4; i++) { e[i].t = 0.0f; e[i].dur = 6.0f; e[i].freq = mtof(ch[i]); e[i].acc = 0; e[i].slide = 0; }
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_BP; P.fslope = 12; P.fwidth = 1.0f; P.fcut = 800.0f; P.fres = 0.6f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.lfo[0].wave = LW_SH; P.lfo[0].sync = 1; P.lfo[0].div = 6; mx_route(&P, MS_LFO1 + 0, MD_CUT, 2.0f); P.lfo[0].retrig = 0;
        P.a = 0.02f; P.s = 1.0f; P.r = 0.2f;
        demo_rms(dir, "lfo_sh_random", &P, e, 4, 6.2f, au_lsh);
        /* 8: the same S&H, two seconds each at SLOPE 0, 0.4 and 1 */
        demo_rms(dir, "lfo_sh_slope", &P, e, 4, 6.2f, au_lslope);
    }
}


/* Routing demos, all at the same rms. */
static void au_rsweep(patch_t *P, float t) { P->fcut = 200.0f * exp2f(4.0f * t / 6.0f); }
static void au_rxfade(patch_t *P, float t) { float x = t < 0.5f ? 0.0f : t > 5.5f ? 1.0f : (t - 0.5f) / 5.0f; P->bal1 = x; P->bal2 = x; }
static void au_rvowel(patch_t *P, float t) { float x = 0.5f - 0.5f * cosf(TWO_PI * t / 3.0f); P->fcut = 700.0f * exp2f(-0.6f * x); P->f2.cut = 1800.0f * exp2f(0.5f * x); }
static void run_rodemos(const char *dir)
{
    patch_t P;
    int i, k;
    static const float ch[4] = {45, 52, 57, 60}, bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
    ev_t e[80];
    memset(e, 0, sizeof e);
    for (i = 0; i < 4; i++) { e[i].t = 0.05f; e[i].dur = 5.9f; e[i].freq = mtof(ch[i]); }
    {   /* 1: SERIAL, a 24 dB low-pass swept up into a comb resonator tuned to A2: the chord rings at A as the filter opens */
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fres = 0.4f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.f2.type = F_COMB; P.f2.cmode = CM_FB; P.f2.cut = 110.0f; P.f2.res = 0.9f; P.f2.damp = 6000.0f;
        P.a = 0.05f; P.s = 1.0f; P.r = 0.3f;
        demo_rms(dir, "route_serial_lp_comb", &P, e, 4, 6.2f, au_rsweep);
    }
    {   /* 2: PARALLEL, the acid line: osc 1 (saw) through the 303 filter, osc 2 (square, an octave up) through the scream */
        static const step_t pat[16] = {
            {33, 1, 0}, {33, 0, 0}, {45, 0, 0}, {33, 0, 0}, {36, 0, 0}, {-1, 0, 0}, {33, 1, 0}, {38, 0, 1},
            {33, 0, 0}, {45, 1, 0}, {-1, 0, 0}, {33, 0, 0}, {40, 1, 1}, {38, 0, 1}, {33, 0, 0}, {45, 1, 0}};
        int ne = build_acid(pat, 16, 3, 60.0f / 128.0f / 4.0f, 0.55f, e);
        patch_default(&P); P.mono = 1; P.wf1 = W_SAW; P.wf2 = W_PULSE; P.semi2 = 12.0f; P.lvl2 = 0.5f;
        P.route = RT_PARALLEL; P.bal1 = 0.0f; P.bal2 = 1.0f;
        P.ftype = F_303; P.fcut = 300.0f; P.fres = 0.88f; P.fenvmod = 0.6f; P.fdecay = 0.3f; P.fdrive = 1.5f; P.accamt = 0.8f; P.slide = 0.06f;
        P.f2.type = F_SVF; P.f2.mode = FM_SCREAM; P.f2.cut = 1400.0f; P.f2.res = 0.75f; P.f2.ratio = 0.42f; P.f2.lev2 = 0.5f; P.f2.drive = 2.0f; P.f2.envmod = 0.4f; P.f2.decay = 0.25f;
        P.a = 0.003f; P.d = 0.1f; P.s = 1.0f; P.r = 0.02f;
        demo_rms(dir, "route_parallel_acid_scream", &P, e, ne, 6.2f, NULL);
        memset(e, 0, sizeof e);
    }
    for (i = 0; i < 4; i++) { e[i].t = 0.05f; e[i].dur = 5.9f; e[i].freq = mtof(ch[i] - 12.0f); }
    {   /* 3: PARALLEL, two narrow band-passes on half the signal each, as two formants that move apart and back (a vowel) */
        patch_default(&P); P.uni = 2; P.detune = 6.0f; P.phr1 = P.phr2 = 1.0f; P.lvl2 = 0.6f; P.wf2 = W_SAW; P.semi2 = 0.1f;
        P.route = RT_PARALLEL; P.bal1 = 0.5f; P.bal2 = 0.5f;
        P.ftype = F_SVF; P.fmode = FM_BP; P.fslope = 12; P.fwidth = 0.5f; P.fres = 0.6f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.f2 = (filt_p){F_SVF, FM_BP, 12, CM_FB, 0.5f, 2.0f, 0.42f, 0.4f, 8000.0f, 1800.0f, 0.6f, 0.0f, 0.3f, 1.0f, 120.0f, 0.08f};
        P.a = 0.05f; P.s = 1.0f; P.r = 0.3f;
        demo_rms(dir, "route_parallel_formants", &P, e, 4, 6.2f, au_rvowel);
    }
    {   /* 4: PARALLEL, the crossfader: both oscillators moved from filter 1 (a resonant low-pass) to filter 2 (a comb, feedback negative) over five seconds */
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f; P.lvl2 = 0.5f; P.semi2 = 12.0f;
        P.route = RT_PARALLEL;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 500.0f; P.fres = 0.6f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.f2.type = F_COMB; P.f2.cmode = CM_FBNEG; P.f2.cut = 220.0f; P.f2.res = 0.85f; P.f2.damp = 7000.0f;
        P.a = 0.05f; P.s = 1.0f; P.r = 0.3f;
        demo_rms(dir, "route_crossfade", &P, e, 4, 6.2f, au_rxfade);
    }
    /* 5-7: the distortion's three places, SERIAL low-pass 900 Hz -> notch at 2 kHz, hard clip drive 6, on a bass line */
    memset(e, 0, sizeof e);
    for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.65f; e[i].freq = mtof(bass[i]); }
    for (k = 0; k < 3; k++) {
        static const char *nm[3] = {"route_dist_pre", "route_dist_mid", "route_dist_post"};
        patch_default(&P); P.lvl2 = 0.7f; P.semi2 = 0.1f;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 900.0f; P.fres = 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.f2 = (filt_p){F_SVF, FM_NOTCH, 24, CM_FB, 1.2f, 2.0f, 0.42f, 0.4f, 8000.0f, 2000.0f, 0.3f, 0.0f, 0.3f, 1.0f, 120.0f, 0.08f};
        P.dist = D_HARD; P.drive = 6.0f; P.mix = 1.0f; P.oversample = 1; P.distpos = k == 0 ? DP_PRE : k == 1 ? DP_MID : DP_POST;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        demo_rms(dir, nm[k], &P, e, 8, 6.2f, NULL);
    }
}

/* Matrix demos, both engines, all at the same rms. */
static void au_mw(patch_t *P, float t) { P->mw = t < 0.5f ? 0.0f : t > 5.5f ? 1.0f : (t - 0.5f) / 5.0f; }
static void run_mxdemos(const char *dir)
{
    patch_t P;
    int i;
    ev_t e[16];
    static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
    static gsample_t pad;
    memset(e, 0, sizeof e);
    pad = gsample_load("sample32.wav", 55.0f, 0.35f);
    if (!pad.d) { pad = gsample_pad(); printf("(no sample32.wav: the synthetic vowel pad)\n"); }
    {   /* 1: plucks over three octaves with the velocity rising and falling: VEL -> CUT1 and AMP, KEY -> CUT 0.5 (the cutoff follows the keyboard) */
        static const float nt[16] = {45, 52, 57, 64, 69, 76, 81, 76, 69, 64, 57, 52, 45, 57, 69, 81};
        for (i = 0; i < 16; i++) { e[i].t = 0.05f + 0.37f * (float)i; e[i].dur = 0.3f; e[i].freq = mtof(nt[i]); e[i].vel = 0.25f + 0.75f * (0.5f - 0.5f * cosf(TWO_PI * (float)i / 8.0f)); }
        patch_default(&P); P.uni = 2; P.detune = 7.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 300.0f; P.fres = 0.35f; P.fenvmod = 0.0f;
        P.a = 0.002f; P.d = 0.35f; P.s = 0.0f; P.r = 0.2f;
        P.mx[MS_VEL][0] = (mslot_t){MD_CUT1, 0.45f}; P.mx[MS_VEL][1] = (mslot_t){MD_AMP, 0.8f}; P.mx[MS_KEY][0] = (mslot_t){MD_CUT, 0.5f};
        demo_rms(dir, "mx_vel_key", &P, e, 16, 6.2f, NULL);
    }
    memset(e, 0, sizeof e);
    for (i = 0; i < 4; i++) { e[i].t = 1.5f * (float)i; e[i].dur = 1.4f; e[i].freq = mtof(bass[i * 2]); }
    {   /* 2: a wobble whose LFO1 starts at 1 Hz and speeds up three octaves on every note as ENV2 rises over 1.2 s */
        patch_default(&P); P.lvl2 = 0.7f; P.semi2 = 0.08f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 120.0f; P.fres = 0.6f; P.fenvmod = 0.0f; P.fdrive = 1.5f;
        P.lfo[0].rate = 1.0f; P.lfo[0].bipolar = 0; P.lfo[0].phase = 0.75f;
        P.a2 = 1.2f; P.d2 = 0.1f; P.s2 = 1.0f; P.r2 = 0.2f; P.ca2 = 0.4f;
        P.mx[MS_LFO1][0] = (mslot_t){MD_CUT, 0.55f}; P.mx[MS_ENV2][0] = (mslot_t){MD_LFO1RATE, 0.375f};
        P.dist = D_TUBE; P.drive = 4.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST;
        P.a = 0.003f; P.s = 1.0f; P.r = 0.05f;
        demo_rms(dir, "mx_env2_speeds_lfo1", &P, e, 4, 6.1f, NULL);
    }
    memset(e, 0, sizeof e);
    for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.6f; e[i].freq = mtof(bass[i]); }
    {   /* 3: RANDOM per note on osc 2's pitch (a few semitones), the FM and the cutoff: every note a different colour */
        patch_default(&P); P.wf2 = W_SINE; P.fmsrc = 1; P.fm = 0.25f; P.semi2 = 12.0f; P.osc_os = 2;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 900.0f; P.fres = 0.4f; P.fenvmod = 0.0f;
        P.mx[MS_RND][0] = (mslot_t){MD_PITCH2, 0.1f}; P.mx[MS_RND][1] = (mslot_t){MD_FM, 0.15f}; P.mx[MS_RND][2] = (mslot_t){MD_CUT, 0.15f};
        P.a = 0.003f; P.d = 0.3f; P.s = 0.7f; P.r = 0.08f;
        demo_rms(dir, "mx_random_per_note", &P, e, 8, 6.2f, NULL);
    }
    {   /* 4: the mod wheel pushed from 0 to 1 over five seconds: more FM, more drive, a faster LFO1 vibrato */
        patch_default(&P); P.wf2 = W_SINE; P.fmsrc = 1; P.o2ratio = 1; P.rat2 = 10; P.osc_os = 2;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2500.0f; P.fres = 0.3f; P.fenvmod = 0.0f;
        P.dist = D_HARD; P.drive = 1.0f; P.mix = 0.8f; P.oversample = 1; P.distpos = DP_POST;
        P.lfo[0].rate = 2.0f;
        P.mx[MS_MW][0] = (mslot_t){MD_FM, 0.17f}; P.mx[MS_MW][1] = (mslot_t){MD_DRIVE, 0.6f}; P.mx[MS_MW][2] = (mslot_t){MD_LFO1RATE, 0.25f};   /* FM up to 0.34 cycles: under the first null of the fundamental (0.38), so the sweep stays smooth */
        P.mx[MS_LFO1][0] = (mslot_t){MD_PITCH, 0.004f};
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        demo_rms(dir, "mx_modwheel", &P, e, 8, 6.2f, au_mw);
    }
    memset(e, 0, sizeof e);
    {   /* 5: the granular engine, a chord: LFO1 slowly moves the reading point, LFO2 (S&H with slope) the pitch randomness,
         * ENV2 shrinks the grains over the note, the mod wheel opens its low-pass */
        static const float nt[4] = {52, 57, 60, 64};
        static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
        for (i = 0; i < 4; i++) { e[i].t = 0.05f; e[i].dur = 4.8f; e[i].freq = mtof(nt[i]); }
        patch_default(&P); P.engine = ENG_GRAN; P.gsmp = &pad; P.gr = padf; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.gr.gf1.type = F_SVF; P.gr.gf1.cut = 500.0f; P.gr.gf1.res = 0.4f;
        P.lfo[0].rate = 0.2f; P.lfo[1].wave = LW_SH; P.lfo[1].rate = 3.0f; P.lfo[1].slope = 0.5f;
        P.a2 = 0.01f; P.d2 = 4.0f; P.s2 = 0.0f; P.r2 = 0.5f; P.cd2 = 0.0f;
        P.mx[MS_LFO1][0] = (mslot_t){MD_GPOS, 0.3f}; P.mx[MS_LFO2][0] = (mslot_t){MD_GPRND, 0.3f};
        P.mx[MS_ENV2][0] = (mslot_t){MD_GSIZE, 0.8f}; P.mx[MS_MW][0] = (mslot_t){MD_CUT1, 0.6f};
        P.a = 0.4f; P.s = 1.0f; P.r = 1.0f;
        demo_rms(dir, "mx_gran_pad", &P, e, 4, 6.2f, au_mw);
    }
    {   /* 6: the granular engine, glitch: LFO2's S&H on spray, density and cutoff, RANDOM per note on the reading point, AGE 0.7 (steps) */
        static const gran_p glit = {0.0f, 40.0f, 2.0f, 200.0f, 0.6f, 0.3f, 20.0f, 0.3f, 0.6f, 0.01f, 0.3f, 1.0f};
        static const float nt[6] = {52, 55, 57, 52, 60, 59};
        for (i = 0; i < 6; i++) { e[i].t = 0.05f + 1.0f * (float)i; e[i].dur = 0.8f; e[i].freq = mtof(nt[i]); }
        patch_default(&P); P.engine = ENG_GRAN; P.gsmp = &pad; P.gr = glit; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.gr.gf1.type = F_SVF; P.gr.gf1.mode = FM_BP; P.gr.gf1.slope = 12; P.gr.gf1.width = 1.5f; P.gr.gf1.cut = 1200.0f; P.gr.gf1.res = 0.4f;
        P.lfo[1].wave = LW_SH; P.lfo[1].rate = 9.0f; P.lfo[1].slope = 0.2f;   /* the glitch's steps now from LFO2's S&H through the matrix */
        P.mx[MS_LFO2][0] = (mslot_t){MD_GSPRAY, 0.4f}; P.mx[MS_LFO2][1] = (mslot_t){MD_GDENS, 0.5f}; P.mx[MS_LFO2][2] = (mslot_t){MD_CUT1, 0.25f};
        P.mx[MS_RND][0] = (mslot_t){MD_GPOS, 0.5f};
        P.age = 0.7f; P.ch_mode = CH_STEPS;                                     /* and AGE on top, stepping */
        P.a = 0.005f; P.d = 0.3f; P.s = 0.7f; P.r = 0.2f;
        demo_rms(dir, "mx_gran_glitch_age", &P, e, 6, 6.2f, NULL);
    }
    free(pad.d);
}

/* AGE demos, all at the same rms */
static void au_age(patch_t *P, float t) { P->age = t / 7.5f > 1.0f ? 1.0f : t / 7.5f; }
static void run_agedemos(const char *dir)
{
    patch_t P;
    int i, k;
    ev_t e[8];
    static const float ch[4] = {45, 52, 57, 64};
    static gsample_t pad;
    memset(e, 0, sizeof e);
    pad = gsample_load("sample32.wav", 55.0f, 0.35f);
    if (!pad.d) { pad = gsample_pad(); printf("(no sample32.wav: the synthetic vowel pad)\n"); }
    for (i = 0; i < 8; i++) { e[i].t = i < 4 ? 0.05f : 3.1f; e[i].dur = 2.9f; e[i].freq = mtof(ch[i & 3] - (i < 4 ? 0 : 3)); }
    for (k = 0; k < 4; k++) {   /* 1-4: the same pad (pulse and saw, a slow LFO on the cutoff, sustain 0.7) at AGE 0, 0.3, 0.6, 1 */
        static const float ag[4] = {0.0f, 0.3f, 0.6f, 1.0f};
        static const char *nm[4] = {"age_000", "age_030", "age_060", "age_100"};
        patch_default(&P); P.wf1 = W_PULSE; P.wf2 = W_SAW; P.lvl1 = 0.7f; P.lvl2 = 0.4f; P.semi2 = 12.03f; P.phr1 = P.phr2 = 1.0f; P.osc_os = 2;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 1400.0f; P.fres = 0.25f; P.fenvmod = 0.0f;
        P.lfo[0].rate = 0.5f; P.mx[MS_LFO1][0] = (mslot_t){MD_CUT, 0.08f};
        P.age = ag[k]; P.ch_mode = CH_FLOW;
        P.a = 0.15f; P.d = 0.5f; P.s = 0.7f; P.r = 0.6f;
        demo_rms(dir, nm[k], &P, e, 8, 6.4f, NULL);
    }
    {   /* 5: the same pad, AGE swept from 0 to 1 over 7.5 s (longer chords) */
        ev_t e2[8];
        memset(e2, 0, sizeof e2);
        for (i = 0; i < 8; i++) { e2[i].t = i < 4 ? 0.05f : 4.05f; e2[i].dur = 3.9f; e2[i].freq = mtof(ch[i & 3] - (i < 4 ? 0 : 3)); }
        demo_rms(dir, "age_sweep_0_to_1", &P, e2, 8, 8.4f, au_age);
    }
    {   /* 6: STEPS: a bass line at AGE 0.6, the steps gliding a little (SLOPE 0.3) */
        static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
        memset(e, 0, sizeof e);
        for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.65f; e[i].freq = mtof(bass[i]); }
        patch_default(&P); P.wf1 = W_PULSE; P.lvl2 = 0.6f; P.semi2 = 0.1f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 700.0f; P.fres = 0.5f; P.fenvmod = 0.0f;
        P.age = 0.6f; P.ch_mode = CH_STEPS; P.ch_slope = 0.3f;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.6f; P.r = 0.08f;
        demo_rms(dir, "age_steps_bass", &P, e, 8, 6.2f, NULL);
    }
    {   /* 7: the granular pad at AGE 0.7: the pitch drifts, the grains stumble, the sustain breathes */
        static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
        memset(e, 0, sizeof e);
        for (i = 0; i < 4; i++) { e[i].t = 0.05f; e[i].dur = 5.0f; e[i].freq = mtof(ch[i] + 7.0f); }
        patch_default(&P); P.engine = ENG_GRAN; P.gsmp = &pad; P.gr = padf; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.age = 0.7f; P.a = 0.4f; P.d = 0.5f; P.s = 0.7f; P.r = 0.8f;
        demo_rms(dir, "age_gran_pad_070", &P, e, 4, 6.2f, NULL);
    }
    free(pad.d);
}

/* FM KEEP demos: a bass line, the FM swept 0 to 1.2 cycles by the mod wheel, KEEP 0 and KEEP 1 (same rms) */
static void run_keepdemos(const char *dir)
{
    patch_t P;
    int i, k;
    ev_t e[8];
    static const float bass[8] = {33, 33, 36, 33, 31, 33, 38, 36};
    memset(e, 0, sizeof e);
    for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.65f; e[i].freq = mtof(bass[i]); }
    for (k = 0; k < 2; k++) {
        patch_default(&P); P.wf2 = W_SINE; P.fmsrc = 1; P.o2ratio = 1; P.rat2 = 10; P.osc_os = 2;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2500.0f; P.fres = 0.3f; P.fenvmod = 0.0f;
        P.dist = D_HARD; P.drive = 1.0f; P.mix = 0.8f; P.oversample = 1; P.distpos = DP_POST;
        P.mx[MS_MW][0] = (mslot_t){MD_FM, 0.6f}; P.mx[MS_MW][1] = (mslot_t){MD_DRIVE, 0.6f};
        P.fmkeep = k ? 1.0f : 0.0f;
        P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        demo_rms(dir, k ? "fmkeep_1_deep_fm" : "fmkeep_0_deep_fm", &P, e, 8, 6.2f, au_mw);
    }
}

/* ============================================================= OSC PHASE === */
static void run_phasetests(const char *dir)
{
    patch_t P; voice_t *v = calloc(1, sizeof *v); int k, i, n; float *x;
    static const float rr[4] = {0.0f, 0.25f, 0.5f, 1.0f};
    (void)dir;
    printf("PHASE / PHASE RND: where osc 1 (3 unison voices) and osc 2 start, over 2000 notes\n");
    for (k = 0; k < 4; k++) {
        float lo = 2, hi = -1, lo2 = 2, hi2 = -1; double m = 0;
        patch_default(&P); P.uni = 3; P.ph1 = 0.3f; P.phr1 = rr[k]; P.ph2 = 0.6f; P.phr2 = rr[k];
        for (i = 0; i < 2000; i++) {
            float d, d2; int u;
            voice_on(v, &P, 220.0f, 0.0f);
            for (u = 0; u < 3; u++) { d = frac1(v->p1[u] - 0.3f); if (d < lo) lo = d; if (d > hi) hi = d; m += d; }
            d2 = frac1(v->p2 - 0.6f); if (d2 < lo2) lo2 = d2; if (d2 > hi2) hi2 = d2;
        }
        printf("  RND %.2f: osc 1 starts at PHASE 0.30 + %.3f..%.3f (mean %.3f), osc 2 at PHASE 0.60 + %.3f..%.3f\n", rr[k], lo, hi, m / 6000.0, lo2, hi2);
    }
    /* the start is heard: a sine at PHASE 0.25 starts at its peak (under a 1 ms attack), at 0 from zero; at RND 1 every note starts elsewhere */
    patch_default(&P); P.wf1 = W_SINE; P.lvl2 = 0.0f; P.a = 0.001f; P.s = 1.0f; P.r = 0.01f;
    {
        static const float ph[2] = {0.0f, 0.25f}; int j;
        for (j = 0; j < 2; j++) {
            ev_t e[3]; float s0[3];
            memset(e, 0, sizeof e);
            for (i = 0; i < 3; i++) { e[i].t = 0.1f * (float)i; e[i].dur = 0.05f; e[i].freq = 100.0f; }
            P.ph1 = ph[j]; P.phr1 = 0.0f;
            x = render(&P, e, 3, 0.35f, NULL, &n);
            for (i = 0; i < 3; i++) s0[i] = x[(int)(0.1f * i * FS) + 50] / fminf(1.0f, 50.0f / (0.001f * FS));   /* 50 samples in, past the attack */
            printf("  sine at 100 Hz, PHASE %.2f RND 0: three notes start at %+.2f %+.2f %+.2f (sin at 50 samples: %+.2f)\n", ph[j], s0[0], s0[1], s0[2], sinf(TWO_PI * (ph[j] + 100.0f * 50.0f / FS)));
            free(x);
        }
    }
    free(v);
}

static void run_phasedemos(const char *dir)
{
    patch_t P; int i, k; ev_t e[16];
    static const float b[16] = {36, 36, 48, 36, 39, 36, 43, 36, 36, 36, 48, 36, 41, 39, 43, 36};
    memset(e, 0, sizeof e);
    for (i = 0; i < 16; i++) { e[i].t = 0.05f + 0.15f * (float)i; e[i].dur = 0.11f; e[i].freq = mtof(b[i]); }
    for (k = 0; k < 3; k++) {   /* a short bass: the same attack every note, free, and halfway */
        static const char *nm[3] = {"phase_rnd_000", "phase_rnd_050", "phase_rnd_100"};
        static const float r[3] = {0.0f, 0.5f, 1.0f};
        patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_SAW; P.semi2 = -12.0f; P.lvl2 = 0.7f; P.uni = 2; P.detune = 8.0f;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 500.0f; P.fres = 0.3f; P.fenvmod = 0.0f;
        P.a = 0.001f; P.d = 0.12f; P.s = 0.0f; P.r = 0.03f;
        P.a2 = 0.001f; P.d2 = 0.08f; P.s2 = 0.0f; mx_route(&P, MS_ENV2, MD_CUT, 3.0f);
        P.phr1 = P.phr2 = r[k];
        demo_rms(dir, nm[k], &P, e, 16, 2.6f, NULL);
    }
    for (k = 0; k < 4; k++) {   /* a sine thump: PHASE 0 starts from zero, PHASE 0.25 from the peak; an amp attack of 0.5 ms clicks, 2 ms is clean */
        static const char *nm[4] = {"phase_start_000_att05", "phase_start_025_att05", "phase_start_000_att2", "phase_start_025_att2"};
        patch_default(&P); P.wf1 = W_SINE; P.lvl2 = 0.0f; P.a = k < 2 ? 0.0005f : 0.002f; P.d = 0.25f; P.s = 0.0f; P.r = 0.05f;
        P.a2 = 0.0f; P.d2 = 0.05f; P.s2 = 0.0f; mx_route(&P, MS_ENV2, MD_PITCH, 24.0f);   /* the pitch starts at the top and falls */
        P.ph1 = k & 1 ? 0.25f : 0.0f;
        for (i = 0; i < 8; i++) { e[i].t = 0.05f + 0.3f * (float)i; e[i].dur = 0.2f; e[i].freq = mtof(33); }
        demo_rms(dir, nm[k], &P, e, 8, 2.6f, NULL);
    }
}

/* ===================================================== MONO / LEGATO / GLIDE === */
static void glide_patch(patch_t *P, int mono, int legato, float glide)
{
    patch_default(P); P->wf1 = W_SINE; P->lvl2 = 0.0f; P->noise = 0.0f; P->ftype = F_OFF; P->dist = D_OFF;
    P->mono = mono; P->legato = legato; P->glide = glide;
    P->a = 0.003f; P->d = 0.15f; P->s = 0.3f; P->r = 0.03f; P->cd1 = 0.0f;   /* decays to 0.3: a restart shows as a jump back to full level */
}

/* the pitch (Hz) and the level around time t, from zero crossings over a short window */
static void probe(const float *x, int n, float t, float win, float *hz, float *lvl)
{
    int a = (int)(t * FS), b = (int)((t + win) * FS), i, c = 0; float first = -1, last = -1; double e = 0;
    if (b > n) b = n;
    for (i = a + 1; i < b; i++) {
        e += (double)x[i] * x[i];
        if (x[i - 1] < 0.0f && x[i] >= 0.0f) { float fr = (float)(i - 1) + x[i - 1] / (x[i - 1] - x[i]); if (first < 0) first = fr; last = fr; c++; }
    }
    *hz = c > 1 ? (float)(c - 1) * FS / (last - first) : 0.0f;
    *lvl = (float)sqrt(e / (b - a)) * 1.41421356f;
}

static void run_glidetests(const char *dir)
{
    patch_t P; int n; float *x, hz, lv, hz2, lv2;
    ev_t e[4];
    (void)dir;
    memset(e, 0, sizeof e);
    /* A3 held 0.0-1.2 s, E4 played over it at 0.5 s and let go at 0.9 s: back to A3 */
    e[0].t = 0.0f; e[0].dur = 1.2f; e[0].freq = 220.0f;
    e[1].t = 0.5f; e[1].dur = 0.4f; e[1].freq = mtof(64);
    {
        static const char *nm[4] = {"mono, no legato, no glide", "mono, LEGATO, no glide", "mono, no legato, GLIDE 0.1 s", "mono, LEGATO, GLIDE 0.1 s"};
        int k;
        printf("A3 held, E4 (329.6 Hz) played over it at 0.5 s and released at 0.9 s, A3 still held. Sine, ENV1 decays to 0.3.\n");
        for (k = 0; k < 4; k++) {
            glide_patch(&P, 1, k & 1, k & 2 ? 0.1f : 0.0f);
            x = render(&P, e, 2, 1.4f, NULL, &n);
            probe(x, n, 0.40f, 0.05f, &hz, &lv);
            printf("  %-30s before: %5.1f Hz lvl %.2f |", nm[k], hz, lv);
            probe(x, n, 0.51f, 0.02f, &hz, &lv); probe(x, n, 0.80f, 0.05f, &hz2, &lv2);
            printf(" +10 ms: %5.1f Hz lvl %.2f | E4 settled: %5.1f Hz lvl %.2f |", hz, lv, hz2, lv2);
            probe(x, n, 1.05f, 0.05f, &hz2, &lv2);
            printf(" back: %5.1f Hz lvl %.2f\n", hz2, lv2);
            free(x);
        }
    }
    {   /* the glide time: 95 % of the way (in semitones) at GLIDE seconds */
        static const float gt[3] = {0.05f, 0.2f, 1.0f};
        int k;
        printf("GLIDE time, A3 -> A4 legato: semitones covered at the GLIDE time (expected 95 %% = 11.4)\n ");
        for (k = 0; k < 3; k++) {
            glide_patch(&P, 1, 1, gt[k]); P.s = 1.0f;
            e[0].t = 0.0f; e[0].dur = 2.5f; e[0].freq = 220.0f; e[1].t = 0.3f; e[1].dur = 2.0f; e[1].freq = 440.0f;
            x = render(&P, e, 2, 2.6f, NULL, &n);
            probe(x, n, 0.3f + gt[k] - 0.006f, 0.012f, &hz, &lv);
            printf(" %.2f s: %.2f st", gt[k], 12.0f * log2f(hz / 220.0f));
            free(x);
        }
        printf("\n");
    }
    {   /* poly glide: a single note A3, then a new note E4 on a second voice slides up from A3; A3 keeps its own pitch */
        glide_patch(&P, 0, 0, 0.2f); P.s = 1.0f;
        e[0].t = 0.0f; e[0].dur = 0.4f; e[0].freq = 220.0f; e[1].t = 0.6f; e[1].dur = 0.8f; e[1].freq = mtof(64);
        x = render(&P, e, 2, 1.6f, NULL, &n);
        probe(x, n, 0.605f, 0.012f, &hz, &lv); probe(x, n, 1.0f, 0.05f, &hz2, &lv2);
        printf("POLY GLIDE 0.2 s: the new note E4 starts at %.1f Hz (from the last one, A3) and settles at %.1f Hz\n", hz, hz2);
        free(x);
        glide_patch(&P, 0, 0, 0.0f); P.s = 1.0f;
        x = render(&P, e, 2, 1.6f, NULL, &n);
        probe(x, n, 0.605f, 0.012f, &hz, &lv);
        printf("POLY, GLIDE 0: E4 starts at %.1f Hz\n", hz);
        free(x);
    }
    {   /* the granular engine glides too: a 220 Hz sine as the sample, root A3 */
        gsample_t t = {0}; int N = 32000, i;
        static const gran_p clean = {0.0f, 400.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.8f, 1.0f};
        t.n = N; t.root = 57.0f; t.d = malloc((size_t)N * sizeof(float));
        for (i = 0; i < N; i++) t.d[i] = sinf(TWO_PI * 220.0f * (float)i / GSR);
        glide_patch(&P, 1, 1, 0.3f); P.s = 1.0f; P.engine = ENG_GRAN; P.gsmp = &t; P.gr = clean; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.gr.size = 40.0f; P.gr.overlap = 6.0f; P.gr.jitter = 1.0f;   /* short grains, irregular (regular ones would comb the spectrum at the grain rate): each one keeps the pitch it was born with, so the glide shows within a grain's length */
        e[0].t = 0.0f; e[0].dur = 2.0f; e[0].freq = 220.0f; e[1].t = 0.8f; e[1].dur = 1.2f; e[1].freq = 440.0f;
        x = render(&P, e, 2, 2.2f, NULL, &n);
        {
            double c[7]; int m; static const float tt[7] = {0.6f, 0.82f, 0.87f, 0.92f, 0.97f, 1.05f, 1.6f};
            for (m = 0; m < 7; m++) {   /* the strongest frequency near the window, by correlation with 220..440 Hz */
                float best = 0, bf = 0, f;
                for (f = 200.0f; f <= 460.0f; f += 1.0f) {
                    double re = 0, im = 0; int a = (int)(tt[m] * FS), j;
                    for (j = 0; j < 1024; j++) { float w = 0.5f - 0.5f * cosf(TWO_PI * j / 1024.0f); re += w * x[a + j] * cos(TWO_PI * f * j / FS); im += w * x[a + j] * sin(TWO_PI * f * j / FS); }
                    if (re * re + im * im > best) { best = (float)(re * re + im * im); bf = f; }
                }
                c[m] = bf;
            }
            printf("granular (40 ms grains), LEGATO + GLIDE 0.3 s, A3 -> A4 at 0.8 s (the strongest line):");
            for (m = 0; m < 7; m++) printf(" %.2f s %.0f Hz%s", tt[m], c[m], m < 6 ? "," : "\n");
        }
        free(x); free(t.d);
    }
}

static void run_glidedemos(const char *dir)
{
    patch_t P; int i, k;
    ev_t e[16];
    static const float line[8] = {45, 48, 52, 55, 57, 55, 52, 48};
    memset(e, 0, sizeof e);
    /* a played lead line, the notes overlapping a little (as fingers do) */
    for (i = 0; i < 8; i++) { e[i].t = 0.05f + 0.4f * (float)i; e[i].dur = 0.45f; e[i].freq = mtof(line[i] + 12); }
    e[7].dur = 1.0f;
    for (k = 0; k < 4; k++) {
        static const char *nm[4] = {"glide_mono_retrig", "glide_mono_legato", "glide_mono_retrig_glide", "glide_mono_legato_glide"};
        patch_default(&P); P.wf1 = W_SAW; P.wf2 = W_PULSE; P.semi2 = 0.07f; P.lvl2 = 0.6f; P.phr1 = P.phr2 = 1.0f;
        P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 900.0f; P.fres = 0.35f; P.fenvmod = 0.0f;
        P.a = 0.004f; P.d = 0.25f; P.s = 0.55f; P.r = 0.12f;
        P.a2 = 0.002f; P.d2 = 0.3f; P.s2 = 0.15f; P.r2 = 0.2f; mx_route(&P, MS_ENV2, MD_CUT, 3.0f);
        P.mono = 1; P.legato = k & 1; P.glide = k & 2 ? 0.12f : 0.0f;
        demo_rms(dir, nm[k], &P, e, 8, 4.2f, NULL);
    }
    {   /* poly glide: chords, each new note sliding from the last one played */
        static const float ch[3][4] = {{45, 52, 57, 60}, {43, 50, 55, 59}, {41, 48, 53, 57}};
        int c;
        for (c = 0; c < 3; c++) for (i = 0; i < 4; i++) { e[4 * c + i].t = 0.05f + 1.4f * (float)c + 0.01f * (float)i; e[4 * c + i].dur = 1.3f; e[4 * c + i].freq = mtof(ch[c][i]); }
        for (k = 0; k < 2; k++) {
            patch_default(&P); P.wf1 = W_SAW; P.uni = 2; P.detune = 8.0f; P.lvl2 = 0.0f; P.phr1 = P.phr2 = 1.0f;
            P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 12; P.fcut = 1800.0f; P.fres = 0.2f; P.fenvmod = 0.0f;
            P.a = 0.05f; P.d = 0.5f; P.s = 0.8f; P.r = 0.4f;
            P.glide = k ? 0.25f : 0.0f;
            demo_rms(dir, k ? "glide_poly_025" : "glide_poly_off", &P, e, 12, 4.8f, NULL);
        }
    }
    {   /* the granular engine, mono legato with a long glide: a drone that bends between notes */
        static gsample_t pad; static const float nt[4] = {45, 52, 50, 57};
        static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
        if (!pad.d) pad = gsample_pad();
        for (i = 0; i < 4; i++) { e[i].t = 0.05f + 1.5f * (float)i; e[i].dur = i == 3 ? 2.0f : 1.6f; e[i].freq = mtof(nt[i]); }
        patch_default(&P); P.engine = ENG_GRAN; P.gsmp = &pad; P.gr = padf; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
        P.a = 0.3f; P.d = 0.5f; P.s = 0.9f; P.r = 0.8f;
        P.mono = 1; P.legato = 1; P.glide = 0.6f;
        demo_rms(dir, "glide_gran_legato", &P, e, 4, 7.0f, NULL);
    }
}

/* ===================================================================== effects === */
/* Every effect takes a stereo pair and gives a stereo pair, so they can sit in a chain; the voices are summed to mono
 * before them, which is how the 4 voices reach the effects section. */
static void write_wav_st(const char *path, const float *l, const float *r, int n, float peak_to)
{
    FILE *f = fopen(path, "wb");
    int i, rate = 44100, ch = 2, bytes = n * 4, byterate = rate * 4, fmtlen = 16, riff = 36 + bytes;
    short ba = 4, bits = 16, fmt = 1, chs = 2;
    float pk = 0.0f, g;
    unsigned char hdr[44];
    (void)ch;
    if (!f) { perror(path); return; }
    for (i = 0; i < n; i++) { if (fabsf(l[i]) > pk) pk = fabsf(l[i]); if (fabsf(r[i]) > pk) pk = fabsf(r[i]); }
    g = FGT0(peak_to) && FGT0(pk) ? peak_to / pk : 1.0f;
    memcpy(hdr, "RIFF", 4); memcpy(hdr + 4, &riff, 4);
    memcpy(hdr + 8, "WAVEfmt ", 8); memcpy(hdr + 16, &fmtlen, 4); memcpy(hdr + 20, &fmt, 2); memcpy(hdr + 22, &chs, 2);
    memcpy(hdr + 24, &rate, 4); memcpy(hdr + 28, &byterate, 4); memcpy(hdr + 32, &ba, 2); memcpy(hdr + 34, &bits, 2);
    memcpy(hdr + 36, "data", 4); memcpy(hdr + 40, &bytes, 4);
    fwrite(hdr, 1, 44, f);
    for (i = 0; i < n; i++) {
        float v[2] = {l[i] * g, r[i] * g};
        int k;
        for (k = 0; k < 2; k++) {
            short sv = (short)lrintf(v[k] > 1.0f ? 32767.0f : v[k] < -1.0f ? -32767.0f : v[k] * 32767.0f);
            fwrite(&sv, 2, 1, f);
        }
    }
    fclose(f);
}

/* A delay line read with a cubic (Catmull-Rom) interpolation, d samples back, d between 1 and size - 3. The newest
 * sample is at index w. */
#define DLN 4096
static inline FMX_HOT2 float dl_read(const float *b, int w, float d)
{
    int i0 = (int)d;
    float f = d - (float)i0, t = 1.0f - f;
    float p0 = b[(w - i0 - 2) & (DLN - 1)], p1 = b[(w - i0 - 1) & (DLN - 1)], p2 = b[(w - i0) & (DLN - 1)], p3 = b[(w - i0 + 1) & (DLN - 1)];
    float c1 = 0.5f * (p2 - p0), c2 = p0 - 2.5f * p1 + 2.0f * p2 - 0.5f * p3, c3 = 0.5f * (p3 - p0) + 1.5f * (p1 - p2);
    return ((c3 * t + c2) * t + c1) * t + p1;
}

/* ---- chorus ----
 * 1 to 4 voices per side, each a tap of a short delay line whose delay is swung by a sine LFO, the voices' LFOs a
 * fraction of a cycle apart, the right side's LFO moved by SPREAD times half the spacing between the voices (0: both sides alike, 1: as far from the left as the voices are from each other). FAST is
 * a second, faster, shallower LFO added to the first (the ensemble shimmer of a string machine); TONE is a low-pass on
 * the wet signal, taking the top off what comes back (what the old bucket-brigade chips did). */
typedef struct { float rate, depth, delay, spread, mix, fast, fastrate, tone; int voices; } chorus_p;
typedef struct { float buf[2][DLN]; int w; float ph, fph, lp[2]; float lv[2][4], ld[2][4]; int cr; float ltone, ka; } chorus_t;   /* lv, ld: the voices' sweeps on a ramp, a target every CR samples */

static FMX_HOT2 void chorus_proc(chorus_t *c, const chorus_p *p, float inl, float inr, float *outl, float *outr)
{
    float in[2] = {inl, inr}, o[2];
    int ch, v, n = p->voices < 1 ? 1 : p->voices > 4 ? 4 : p->voices;
    static const float nrm[5] = {1.0f, 1.0f, 0.70710678f, 0.57735027f, 0.5f};   /* 1 / sqrt(voices) */
    float a, norm = nrm[n], dsm = FS * 0.001f;
    if (p->tone != c->ltone || FZ(c->ka)) { c->ltone = p->tone; c->ka = 1.0f - expf(-TWO_PI * p->tone / FS); }   /* (not an expf a sample) */
    a = c->ka;
    c->w = (c->w + 1) & (DLN - 1);
    c->buf[0][c->w] = inl; c->buf[1][c->w] = inr;
    if (--c->cr < 0) {
        c->cr = CR - 1;
        for (ch = 0; ch < 2; ch++)
            for (v = 0; v < n; v++) {
                float ph = c->ph + (float)CR * p->rate / FS + (float)v / (float)n + (float)ch * 0.5f * p->spread / (float)n;
                float fp = c->fph + (float)CR * p->fastrate / FS + 0.37f * (float)v + 0.21f * (float)ch;
                float t = (sinf(TWO_PI * (ph - floorf(ph))) + p->fast * sinf(TWO_PI * (fp - floorf(fp)))) / (1.0f + p->fast);
                c->ld[ch][v] = (t - c->lv[ch][v]) * (1.0f / CR);
            }
    }
    for (ch = 0; ch < 2; ch++) {
        float wet = 0.0f;
        for (v = 0; v < n; v++) {
            float lfo = (c->lv[ch][v] += c->ld[ch][v]);
            float d = dsm * (p->delay + p->depth * lfo);
            if (d < 2.0f) d = 2.0f;
            wet += dl_read(c->buf[ch], c->w, d);
        }
        wet *= norm;
        c->lp[ch] += a * (wet - c->lp[ch]);
        o[ch] = (1.0f - p->mix) * in[ch] + p->mix * c->lp[ch];
    }
    c->ph += p->rate / FS; c->ph -= floorf(c->ph);
    c->fph += p->fastrate / FS; c->fph -= floorf(c->fph);
    *outl = o[0]; *outr = o[1];
}

/* The source for the effect demos: two held chords of detuned saws through a low-pass, a few seconds each. */
static float *fx_source(int *n)
{
    patch_t P;
    ev_t ev[8];
    static const float c1[4] = {45, 52, 57, 60}, c2[4] = {41, 48, 53, 57};
    int i;
    memset(ev, 0, sizeof ev);
    for (i = 0; i < 4; i++) {
        ev[i].t = 0.1f; ev[i].dur = 3.2f; ev[i].freq = mtof(c1[i]);
        ev[4 + i].t = 3.6f; ev[4 + i].dur = 3.2f; ev[4 + i].freq = mtof(c2[i]);
    }
    patch_default(&P); P.uni = 3; P.detune = 9.0f; P.phr1 = P.phr2 = 1.0f; P.lvl1 = 0.6f;
    P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 1600.0f; P.fres = 0.15f; P.fenvmod = 0.0f; P.fdrive = 0.1f;   /* the filter's own input drive off: at 1 it soft-clipped the chord */
    P.a = 0.25f; P.s = 1.0f; P.r = 1.0f;
    return render(&P, ev, 8, 8.4f, NULL, n);
}

static void stereo_stats(const char *name, const float *dry, const float *l, const float *r, int n)
{
    double sl = 0.0, sr = 0.0, slr = 0.0, sd = 0.0;
    int i;
    for (i = n / 4; i < n; i++) { sl += (double)l[i] * l[i]; sr += (double)r[i] * r[i]; slr += (double)l[i] * r[i]; sd += (double)dry[i] * dry[i]; }
    printf("  %-18s rms L %.3f R %.3f (dry %.3f), L/R correlation %.2f\n", name, sqrt(sl / (n - n / 4)), sqrt(sr / (n - n / 4)), sqrt(sd / (n - n / 4)), slr / sqrt(sl * sr + 1e-30));
}

static void run_fxchorus(const char *dir)
{
    static const char *nm[4] = {"chorus_classic", "chorus_ensemble", "chorus_deep", "chorus_wide"};
    static const chorus_p pr[4] = {
        {0.8f, 2.5f, 14.0f, 0.5f, 0.5f, 0.0f, 0.0f, 9000.0f, 2},      /* classic: two voices, gentle */
        {0.35f, 3.5f, 16.0f, 0.7f, 0.6f, 0.08f, 5.5f, 7000.0f, 3},     /* ensemble: three voices, a slow sweep and a fast shimmer */
        {0.25f, 7.0f, 20.0f, 1.0f, 0.7f, 0.0f, 0.0f, 6000.0f, 4},      /* deep: wide, slow, four voices */
        {1.6f, 1.5f, 9.0f, 1.0f, 0.5f, 0.0f, 0.0f, 12000.0f, 2}};      /* wide: fast, shallow, the two sides opposed */
    int n, i, k;
    float *src = fx_source(&n), *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float));
    char path[512];
    printf("chorus: pitch swing of the LFO (cents, peak) and the stereo picture\n");
    snprintf(path, sizeof path, "%s/chorus_dry.wav", dir);
    write_wav_st(path, src, src, n, 0.8f);
    for (k = 0; k < 4; k++) {
        chorus_t *c = calloc(1, sizeof *c);
        float dev = 1200.0f * log2f(1.0f + 0.001f * pr[k].depth * TWO_PI * pr[k].rate / (1.0f + pr[k].fast) + 0.001f * pr[k].depth * pr[k].fast * TWO_PI * pr[k].fastrate / (1.0f + pr[k].fast));
        for (i = 0; i < n; i++) chorus_proc(c, &pr[k], src[i], src[i], &l[i], &r[i]);
        free(c);
        printf("  %-18s depth %.1f ms, rate %.2f Hz, %d voices: up to %.0f cents of pitch swing\n", nm[k], pr[k].depth, pr[k].rate, pr[k].voices, dev);
        stereo_stats(nm[k], src, l, r, n);
        snprintf(path, sizeof path, "%s/%s.wav", dir, nm[k]);
        write_wav_st(path, l, r, n, 0.8f);
    }
    free(src); free(l); free(r);
}


/* ---- delay ----
 * One long delay line per side, read with a cubic interpolation at a time that follows its control with a slew (so a
 * change of time slides the pitch of the echoes, as on tape). The signal fed back is high-passed (the bass does not pile
 * up), low-passed (each repeat duller than the last) and saturated (tape, tube). CROSS sends each side's feedback to the
 * other side and the input to the left only: 0 is two independent delays, 1 is a ping-pong (PPBAL evens out its two sides). WOB (a swing in milliseconds) and FLUT (an amount from 0 to 1,
 * with its own rate) are a slow and a fast wobble of the delay time (the wow and the flutter of a tape). MIX is the level of the echoes added to
 * the dry signal. Time in milliseconds, up to 1400. */
/* The delay line: 16-bit, +-2 full scale; as long as memory allows, up to DLMAX samples a side (0.74 s): a second delay,
 * when the first has taken the room, gets a shorter one rather than none. */
#define DLMAX 32768
#define DLS 16383.0f
static inline FMX_HOT2 short dl_q(float v)
{
    v *= DLS;
    v = v > 32767.0f ? 32767.0f : v < -32767.0f ? -32767.0f : v;
    return (short)(v + (v < 0.0f ? -0.5f : 0.5f));
}
typedef struct { float tl, tr, fb, cross, damp, hp, sat, wob, wobrate, flut, flutrate, mix; int ppbal; } delay_p;   /* ppbal: even out a ping-pong's sides */
typedef struct { int n, w; float tsm[2], lp[2], hpl[2], ph1, ph2; int cr; float al, ah, mv, md, lfb, lcr, ppk; short buf[]; } delay_t;   /* cr, al, ah, mv, md: the filters and the wobble at the control rate */   /* buf: n samples a side, left then right */
/* the effects' states: on the FM-1 from their slot's own end of the arena (fmx_libc.c, fmx_slot_calloc), freed all at once
 * when the slot's effect changes; elsewhere the heap */
#ifdef FMX_ARENA
void *fmx_slot_calloc(int k, size_t n);
void fmx_slot_reset(int k);
static int g_fx_side;                                /* the slot taking its state now (0, 1) */
#define FX_CALLOC(n, sz) fmx_slot_calloc(g_fx_side, (size_t)(n) * (size_t)(sz))
#else
#define FX_CALLOC(n, sz) calloc((n), (sz))
#endif
static delay_t *delay_new(void)
{
    int n;
    for (n = DLMAX; n >= 4096; n >>= 1) {
        delay_t *dl = FX_CALLOC(1, sizeof *dl + 2u * (size_t)n * sizeof(short));
        if (dl) { dl->n = n; return dl; }
    }
    return 0;
}
static inline FMX_HOT2 float dl_read16(const short *b, int w, float d, int mask)
{   /* dl_readm on a 16-bit line */
    int i0 = (int)d;
    float f = d - (float)i0, t = 1.0f - f;
    float p0 = (float)b[(w - i0 - 2) & mask], p1 = (float)b[(w - i0 - 1) & mask], p2 = (float)b[(w - i0) & mask], p3 = (float)b[(w - i0 + 1) & mask];
    float c1 = 0.5f * (p2 - p0), c2 = p0 - 2.5f * p1 + 2.0f * p2 - 0.5f * p3, c3 = 0.5f * (p3 - p0) + 1.5f * (p1 - p2);
    return (((c3 * t + c2) * t + c1) * t + p1) * (1.0f / DLS);
}

static inline float dl_readm(const float *b, int w, float d, int mask)
{
    int i0 = (int)d;
    float f = d - (float)i0, t = 1.0f - f;
    float p0 = b[(w - i0 - 2) & mask], p1 = b[(w - i0 - 1) & mask], p2 = b[(w - i0) & mask], p3 = b[(w - i0 + 1) & mask];
    float c1 = 0.5f * (p2 - p0), c2 = p0 - 2.5f * p1 + 2.0f * p2 - 0.5f * p3, c3 = 0.5f * (p3 - p0) + 1.5f * (p1 - p2);
    return ((c3 * t + c2) * t + c1) * t + p1;
}

static FMX_HOT void delay_proc(delay_t *dl, const delay_p *p, float inl, float inr, float *outl, float *outr)
{
    float in[2] = {inl, inr}, tap[2], fbs[2], o[2], tg[2] = {p->tl, p->tr};
    float al, ah, mono = 0.5f * (inl + inr), mod;
    int c;
    if (--dl->cr < 0) {                               /* the filters, and the wobble's next point (a ramp to it) */
        float t = (p->wob * sinf(TWO_PI * (dl->ph1 + (float)CR * p->wobrate / FS)) + 0.5f * p->flut * p->flut * sinf(TWO_PI * (dl->ph2 + (float)CR * p->flutrate / FS))) * FS * 0.001f;   /* FLUT is an amount from 0 to 1: 0.4 is 0.08 ms of swing, 1 is 0.5 ms */
        dl->cr = CR - 1;
        dl->al = 1.0f - expf(-TWO_PI * p->damp / FS); dl->ah = 1.0f - expf(-TWO_PI * p->hp / FS);
        dl->md = (t - dl->mv) * (1.0f / CR);
    }
    al = dl->al; ah = dl->ah; mod = (dl->mv += dl->md);
    dl->w = (dl->w + 1) & (dl->n - 1);
    for (c = 0; c < 2; c++) {
        float d;
        dl->tsm[c] += 0.0008f * (tg[c] * FS * 0.001f - dl->tsm[c]);
        d = dl->tsm[c] + (c ? -mod : mod);
        if (d < 4.0f) d = 4.0f; else if (d > (float)(dl->n - 8)) d = (float)(dl->n - 8);
        tap[c] = dl_read16(dl->buf + c * dl->n, dl->w - 1, d, dl->n - 1);
    }
    for (c = 0; c < 2; c++) {
        float src = (1.0f - p->cross) * tap[c] + p->cross * tap[1 - c], y;
        dl->lp[c] += al * (src - dl->lp[c]);
        dl->hpl[c] += ah * (dl->lp[c] - dl->hpl[c]);
        y = dl->lp[c] - dl->hpl[c];                                     /* high-passed and low-passed */
        if (FGT0(p->sat)) y = tanhf(p->sat * y) / p->sat;
        fbs[c] = p->fb * y;
    }
    dl->buf[dl->w] = dl_q(((1.0f - p->cross) * in[0] + p->cross * mono) + fbs[0]);
    dl->buf[dl->n + dl->w] = dl_q(((1.0f - p->cross) * in[1]) + fbs[1]);
    if (p->ppbal && FGT0(p->cross) && p->fb > 0.01f) {   /* PING-PONG BALANCE: the first echo is on the left and each crossing loses FB, so
                                                          * the left echoes ran 1/FB louder than the right ones; sqrt(FB) off the left and onto
                                                          * the right makes each left-right pair of echoes equal */
        float k;
        if (p->fb != dl->lfb || p->cross != dl->lcr || FZ(dl->ppk)) { dl->lfb = p->fb; dl->lcr = p->cross; dl->ppk = powf(p->fb, 0.5f * p->cross); }   /* (not a powf a sample) */
        k = dl->ppk;
        tap[0] *= k; tap[1] *= fminf(1.0f / k, 4.0f);
    }
    for (c = 0; c < 2; c++) o[c] = in[c] + p->mix * tap[c];
    dl->ph1 += p->wobrate / FS; dl->ph1 -= floorf(dl->ph1);
    dl->ph2 += p->flutrate / FS; dl->ph2 -= floorf(dl->ph2);
    *outl = o[0]; *outr = o[1];
}

/* The source for the delay demos: a short saw pluck line, 8th notes at 120 BPM, then silence to hear the tails. */
static float *fx_source_plucks(int *n)
{
    patch_t P;
    ev_t ev[16];
    static const float nt[16] = {57, 60, 64, 67, 69, 67, 64, 60, 57, 60, 64, 72, 69, 67, 64, 60};
    int i;
    memset(ev, 0, sizeof ev);
    for (i = 0; i < 16; i++) { ev[i].t = 0.1f + 0.25f * (float)i; ev[i].dur = 0.12f; ev[i].freq = mtof(nt[i]); }
    patch_default(&P); P.mono = 0; P.uni = 2; P.detune = 6.0f; P.phr1 = P.phr2 = 1.0f; P.lvl1 = 0.5f;
    P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2200.0f; P.fres = 0.25f; P.fenvmod = 0.0f; P.fdrive = 0.1f;
    P.a = 0.003f; P.d = 0.18f; P.s = 0.0f; P.r = 0.06f;
    return render(&P, ev, 16, 10.0f, NULL, n);
}

/* A 30 ms burst of 1 kHz through the delay: the level of each echo against the burst, in the window round its expected
 * time, on each side (with CROSS the echoes alternate sides, so the times are multiples of the left time). */
static void delay_echoes(const char *name, const delay_p *p)
{
    delay_t *dl = delay_new();
    int n = 44100 * 6, i, k;
    float *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float)), bp = 0.0f;
    for (i = 0; i < n; i++) {
        float in = i < 1323 ? (float)(0.4 * sin(2.0 * 3.14159265358979 * 1000.0 * i / 44100.0)) : 0.0f;
        delay_proc(dl, p, in, in, &l[i], &r[i]);
        if (i < 1323 && fabsf(in) > bp) bp = fabsf(in);
    }
    printf("  %-14s", name);
    for (k = 1; k <= 6; k++) {
        float tl = (float)k * p->tl * 0.001f * FS, tr = (float)(p->cross > 0.5f ? k : k) * (p->cross > 0.5f ? p->tl : p->tr) * 0.001f * FS, ml = 0.0f, mr = 0.0f;
        int j, a0 = (int)tl - 1800, a1 = (int)tl + 2700, b0 = (int)tr - 1800, b1 = (int)tr + 2700;
        for (j = a0; j < a1 && j < n; j++) if (j > 1400 && fabsf(l[j] - (j < 1323 ? 0.0f : 0.0f)) > ml) ml = fabsf(l[j]);
        for (j = b0; j < b1 && j < n; j++) if (j > 1400 && fabsf(r[j]) > mr) mr = fabsf(r[j]);
        printf(" %d: L %+5.1f R %+5.1f |", k, 20.0f * log10f(ml / bp + 1e-9f), 20.0f * log10f(mr / bp + 1e-9f));
    }
    printf(" dB, echoes 1 to 6\n");
    free(l); free(r); free(dl);
}

static void run_fxdelay(const char *dir)
{
    static const char *nm[4] = {"delay_stereo", "delay_pingpong", "delay_tape", "delay_dub"};
    static const delay_p pr[4] = {
        {375.0f, 500.0f, 0.45f, 0.0f, 5500.0f, 120.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.45f},         /* L dotted 8th, R quarter, at 120 BPM */
        {250.0f, 250.0f, 0.58f, 1.0f, 6500.0f, 150.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f},          /* ping-pong, 8th notes */
        {300.0f, 300.0f, 0.68f, 0.0f, 3200.0f, 180.0f, 1.8f, 0.5f, 0.6f, 0.4f, 6.3f, 0.5f},         /* tape: wow, flutter, saturation, duller each time */
        {750.0f, 750.0f, 0.82f, 0.35f, 2400.0f, 300.0f, 1.4f, 0.2f, 0.4f, 0.0f, 0.0f, 0.55f}};       /* dub: dotted quarter, long, the time swept at the end */
    int n, i, k;
    float *src = fx_source_plucks(&n), *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float));
    char path[512];
    printf("delay: a 1 kHz burst, the level of each echo against it, left and right (in the ping-pong the echoes alternate, so the other side is the sum of the leaks)\n");
    for (k = 0; k < 4; k++) delay_echoes(nm[k], &pr[k]);
    printf("  memory: the line holds up to 1.4 s per side; as 16-bit samples that is %.0f KB for both sides (the prototype uses float: %.0f KB)\n", 2.0 * 1.4 * 44100 * 2 / 1024.0, 2.0 * 1.4 * 44100 * 4 / 1024.0);
    snprintf(path, sizeof path, "%s/delay_dry.wav", dir);
    write_wav_st(path, src, src, n, 0.8f);
    for (k = 0; k < 4; k++) {
        delay_t *dl = delay_new();
        delay_p p = pr[k];
        for (i = 0; i < n; i++) {
            float t = (float)i / FS;
            if (k == 3 && t > 5.5f) { float x = (t - 5.5f) / 2.0f; if (x > 1.0f) x = 1.0f; p.tl = p.tr = 750.0f * (1.0f - 0.65f * x); }   /* the time pulled down: the echoes climb in pitch */
            delay_proc(dl, &p, src[i], src[i], &l[i], &r[i]);
        }
        free(dl);
        stereo_stats(nm[k], src, l, r, n);
        snprintf(path, sizeof path, "%s/%s.wav", dir, nm[k]);
        write_wav_st(path, l, r, n, 0.8f);
    }
    free(src); free(l); free(r);
}


/* ---- reverb ----
 * A feedback delay network of eight delay lines: what comes out of the lines is mixed by an orthogonal (Hadamard)
 * matrix, so no energy is lost in the mixing and the echoes thicken quickly, and fed back to the lines with a gain that
 * gives the chosen RT60 for each line's length, through a low-pass (the highs die away sooner, DAMP) and a
 * high-pass (LOWCUT, no mud). The input goes through a predelay and four allpass diffusers first; each line is read
 * at a delay that a slow LFO moves a fraction of a millisecond (MOD), which keeps the tail from ringing on fixed
 * modes. The left and right outputs come from different lines, WIDTH blends them toward the middle. SIZE scales
 * every line (small = room, large = hall). The output is the wet signal only, for use as a send. */
#define RVN 4096                                /* the reverb's lines: 93 ms, SIZE up to 1.2; 16-bit, like the delay's */
typedef struct { float rt60, size, pre, damp, lowcut, diff, mod, width; } reverb_p;
typedef struct { short line[8][RVN]; short pre[8192]; short ap[4][1024]; int w, pw, apw[4]; float lp[8], lo[8], ph[8]; reverb_p last; int init; float g[8], comp, ad, ah; float mv[8], mdv[8]; int mcr;
                 float fsl, dsz[8]; int eh, em; float ex, ol, orr, xg; } reverb_t;   /* fsl: the rate the settings were worked out for; dsz: the lines' lengths; eh..orr: ECO's half rate */   /* g, comp, ad, ah: worked out when the settings change */

static FMX_HOT void reverb_run(reverb_t *rv, const reverb_p *p, float x, float *wl, float *wr, float fs)
{
    static const float base[8] = {29.7f, 37.1f, 41.1f, 43.7f, 53.3f, 59.9f, 67.7f, 73.9f};
    static const int apl[4] = {225, 341, 441, 556};
    static const float sg[8] = {1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, -1.0f};
    float tap[8], y[8], l = 0.0f, r = 0.0f, m, sd, size = fminf(p->size, 1.2f), ad, ah;
    int i, k, pd = (int)(p->pre * fs * 0.001f), ah2 = fs < FS;
    if (!rv->init || rv->fsl != fs || wneq(&rv->last, p, sizeof *p)) {   /* the settings changed: the filters, the loop gains */
        float comp, wc = TWO_PI * 1000.0f / fs, c = cosf(wc), sn = sinf(wc), dr, di, er, ei, lpm, hr, hi;
        ad = 1.0f - expf(-TWO_PI * p->damp / fs); ah = 1.0f - expf(-TWO_PI * p->lowcut / fs);
        /* the damping and low-cut filters sit inside the loop, so they shorten the decay of the mids too:
         * the gain is raised by what they take away at 1 kHz, so that RT60 is the decay of the mids */
        dr = 1.0f - (1.0f - ad) * c; di = (1.0f - ad) * sn;      /* 1 - (1-a) e^-jw */
        er = 1.0f - (1.0f - ah) * c; ei = (1.0f - ah) * sn;
        lpm = ad / sqrtf(dr * dr + di * di);
        hr = 1.0f - ah * er / (er * er + ei * ei); hi = ah * ei / (er * er + ei * ei);  /* 1 - H_lo */
        comp = 1.0f / (lpm * sqrtf(hr * hr + hi * hi));
        for (i = 0; i < 8; i++)
            rv->g[i] = powf(10.0f, -3.0f * (base[i] * size * 0.001f) / ((1.55f - 0.5f * fmaxf(0.0f, size - 1.4f)) * p->rt60)) * comp;
        for (i = 0; i < 8; i++) rv->dsz[i] = base[i] * size * fs * 0.001f;
        rv->comp = comp; rv->ad = ad; rv->ah = ah; wcpy(&rv->last, p, sizeof *p); rv->init = 1; rv->fsl = fs;
    }
    ad = rv->ad; ah = rv->ah;
    rv->pw = (rv->pw + 1) & 8191;
    rv->pre[rv->pw] = dl_q(x);
    x = (float)rv->pre[(rv->pw - (pd > 8000 ? 8000 : pd)) & 8191] * (1.0f / DLS);
    for (k = 0; k < 4; k++) {                    /* four allpass diffusers in series */
        int idx = (rv->apw[k] + 1) & 1023, rd = (idx - (apl[k] >> ah2)) & 1023;   /* (half the rate: half the samples, the same time) */
        float d = (float)rv->ap[k][rd] * (1.0f / DLS), v = x - p->diff * d;
        rv->ap[k][idx] = dl_q(v); rv->apw[k] = idx;
        x = d + p->diff * v;
    }
    rv->w = (rv->w + 1) & (RVN - 1);
    if (--rv->mcr < 0) {                             /* the lines' slow sways (0.1 to 0.4 Hz): a target every CR samples, a ramp between */
        rv->mcr = CR - 1;
        for (i = 0; i < 8; i++) {
            float t;
            rv->ph[i] += (float)CR * (0.11f + 0.037f * (float)i) / fs; rv->ph[i] -= floorf(rv->ph[i]);   /* (the sways' phases: here, once a step) */
            t = p->mod * 0.0006f * fs * sinf(TWO_PI * rv->ph[i]);
            rv->mdv[i] = (t - rv->mv[i]) * (1.0f / CR);
        }
    }
    for (i = 0; i < 8; i++) {
        float d = rv->dsz[i], mod = (rv->mv[i] += rv->mdv[i]);
        tap[i] = dl_read16(rv->line[i], rv->w - 1, d + mod > 4.0f ? d + mod : 4.0f, RVN - 1);
        y[i] = tap[i];
    }
    /* the Hadamard mix (fast Walsh-Hadamard, 8 points), scaled to keep the energy */
    for (k = 1; k < 8; k <<= 1)
        for (i = 0; i < 8; i += k << 1) {
            int j;
            for (j = i; j < i + k; j++) { float a = y[j], b = y[j + k]; y[j] = a + b; y[j + k] = a - b; }
        }
    for (i = 0; i < 8; i++) {
        float v = y[i] * 0.35355339f;
        rv->lp[i] += ad * (v - rv->lp[i]);
        rv->lo[i] += ah * (rv->lp[i] - rv->lo[i]);
        v = rv->lp[i] - rv->lo[i];
        rv->line[i][rv->w] = dl_q(0.35f * sg[i] * x + rv->g[i] * v);
        if (i & 1) r += sg[i] * tap[i]; else l += sg[i] * tap[i];
    }
    l *= 0.5f; r *= 0.5f;
    m = 0.5f * (l + r); sd = 0.5f * (l - r);
    *wl = m + p->width * sd; *wr = m - p->width * sd;
}

/* the reverb as the chain runs it: at the full rate, or (ECO) at half of it, on the mean of two samples, and the output
 * halfway between two steps on the step's sample, the step itself on the next: the tail loses what is over 10 kHz, and costs half */
static FMX_HOT void reverb_proc(reverb_t *rv, const reverb_p *p, float inl, float inr, float *wl, float *wr)
{
    float x = 0.5f * (inl + inr);
    int want = g_eco != 0;
    /* ECO switched under a tail: the lines hold the other rate's samples (read at once, a jump): the reverb fades out over
     * 5 ms the old way, goes on the new one and fades in (a new reverb starts silent: its first 5 ms out are 0 anyway) */
    if (want != rv->em) { if ((rv->xg -= 1.0f / 220.0f) <= 0.0f) { rv->xg = 0.0f; rv->em = want; } }
    else if (rv->xg < 1.0f) { rv->xg += 1.0f / 220.0f; if (rv->xg > 1.0f) rv->xg = 1.0f; }
    if (!rv->em) { reverb_run(rv, p, x, wl, wr, FS); rv->ol = *wl; rv->orr = *wr; rv->ex = x; }
    else if ((rv->eh ^= 1)) {
        float nl, nr;
        reverb_run(rv, p, 0.5f * (x + rv->ex), &nl, &nr, 0.5f * FS);
        *wl = 0.5f * (rv->ol + nl); *wr = 0.5f * (rv->orr + nr);
        rv->ol = nl; rv->orr = nr;
    } else { rv->ex = x; *wl = rv->ol; *wr = rv->orr; }
    if (rv->xg < 1.0f) { *wl *= rv->xg; *wr *= rv->xg; }
}

/* The reverb's impulse response, analysed by the script that follows: written as a wav file, stereo, no scaling. */
static void reverb_ir(const char *dir, const char *name, const reverb_p *p, float secs)
{
    reverb_t *rv = calloc(1, sizeof *rv);
    int n = (int)(secs * FS), i;
    float *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float));
    char path[512];
    for (i = 0; i < n; i++) reverb_proc(rv, p, i == 0 ? 0.5f : 0.0f, i == 0 ? 0.5f : 0.0f, &l[i], &r[i]);
    snprintf(path, sizeof path, "%s/ir_%s.wav", dir, name);
    write_wav_st(path, l, r, n, 0.0f);
    free(rv); free(l); free(r);
}

static void run_fxreverb(const char *dir)
{
    static const char *nm[7] = {"reverb_room", "reverb_plate", "reverb_hall", "reverb_huge", "reverb_hall_pad", "reverb_room_min", "reverb_plate_min"};
    static const reverb_p pr[7] = {
        {0.9f, 0.6f, 5.0f, 5200.0f, 120.0f, 0.75f, 0.9f, 0.8f},      /* room: longer lines, more modulation, a little darker to smooth the ringing */
        {2.2f, 0.8f, 0.0f, 11000.0f, 150.0f, 0.75f, 0.35f, 1.0f},     /* plate: dense and bright */
        {3.8f, 1.4f, 28.0f, 7500.0f, 100.0f, 0.7f, 0.5f, 1.0f},      /* hall */
        {11.0f, 2.0f, 45.0f, 5200.0f, 90.0f, 0.72f, 0.7f, 1.0f},      /* huge */
        {3.8f, 1.4f, 28.0f, 7500.0f, 100.0f, 0.7f, 0.5f, 1.0f},      /* the hall again, on the chords */
        {0.9f, 0.15f, 2.0f, 8000.0f, 120.0f, 0.7f, 0.3f, 0.8f},      /* room at minimum size: tight and metallic */
        {2.2f, 0.15f, 0.0f, 12000.0f, 150.0f, 0.75f, 0.2f, 1.0f}};   /* plate at minimum size */
    static const float mixv[7] = {0.35f, 0.35f, 0.4f, 0.45f, 0.4f, 0.35f, 0.35f};
    int n, n2, i, k;
    float *src = fx_source_plucks(&n), *srcp = fx_source(&n2), *l, *r;
    char path[512];
    snprintf(path, sizeof path, "%s/reverb_dry.wav", dir);
    write_wav_st(path, src, src, n, 0.8f);
    for (k = 0; k < 7; k++) {
        reverb_t *rv = calloc(1, sizeof *rv);
        const float *in = k == 4 ? srcp : src;
        int nn = k == 4 ? n2 : n;
        float wl, wr;
        l = malloc((size_t)nn * sizeof(float)); r = malloc((size_t)nn * sizeof(float));
        for (i = 0; i < nn; i++) { reverb_proc(rv, &pr[k], in[i], in[i], &wl, &wr); l[i] = in[i] + mixv[k] * wl; r[i] = in[i] + mixv[k] * wr; }
        free(rv);
        stereo_stats(nm[k], in, l, r, nn);
        snprintf(path, sizeof path, "%s/%s.wav", dir, nm[k]);
        write_wav_st(path, l, r, nn, 0.8f);
        if (k != 4) reverb_ir(dir, nm[k] + 7, &pr[k], k == 3 ? 14.0f : 8.0f);
        free(l); free(r);
    }
    free(src); free(srcp);
}


/* ---- disperser ----
 * A chain of second-order allpass filters (mono). Each one leaves the level of every frequency alone and delays the
 * frequencies around its own centre more than the others; with many stages in a row the highs arrive before or after
 * the lows by a measurable time, and a click turns into a falling "zap" or chirp (a sound the other effects cannot make).
 * FREQ is the centre of the chain, PINCH how the stages are placed around it (0 spread evenly over about +-3 octaves,
 * 1 all bunched on FREQ, where the delay is largest), STAGES how many (1 to 32), WIDTH the Q of each stage (a low Q gives
 * a gentle, wide delay, a high Q a narrow, longer one), LFO and RATE sweep FREQ by an amount in octaves, MIX blends with the dry. */
#define DPN 32
typedef struct { float freq, pinch, stages, width, lfo, rate, mix; } disperser_p;
typedef struct { float z1[DPN], z2[DPN], ph; float c1[DPN], c2[DPN]; int cnt; float e3[DPN], lpinch; int ln; float lfc, lw; int mono; } disperser_t;   /* e3: each stage's place, 2^(3v), kept while STAGES and PINCH stay */   /* c1, c2: the allpasses' a1, a2, worked out every 16 samples */

static FMX_HOT2 void disperser_coef(disperser_t *d, const disperser_p *p, int n)
{   /* the coefficients: every 16 samples (the sweep's LFO is slow) */
    int k;
    if (--d->cnt >= 0) return;
    d->cnt = 15;
    if (n != d->ln || p->pinch != d->lpinch) {        /* where the stages sit: only when STAGES or PINCH change */
        for (k = 0; k < n; k++) {
            float u = n > 1 ? 2.0f * ((float)k + 0.5f) / (float)n - 1.0f : 0.0f;
            float v = (u < 0 ? -1.0f : 1.0f) * powf(fabsf(u), 1.0f + 5.0f * p->pinch);   /* pinch bunches toward 0 */
            d->e3[k] = exp2f(3.0f * v);
        }
        d->ln = n; d->lpinch = p->pinch; d->lfc = 0.0f;   /* (the stages moved: the coefficients anew) */
    }
    {
        float fc = FNZ(p->lfo) ? p->freq * exp2f(p->lfo * sinf(TWO_PI * d->ph)) : p->freq;
        if (fc == d->lfc && p->width == d->lw && FGT0(d->lfc)) return;   /* (no sweep, nothing moved: the same coefficients) */
        d->lfc = fc; d->lw = p->width;
        for (k = 0; k < n; k++) {
            float f = fc * d->e3[k], w0, al, a0i;
            if (f > 0.45f * FS) f = 0.45f * FS;
            if (f < 20.0f) f = 20.0f;
            w0 = TWO_PI * f / FS; al = sinf(w0) / (2.0f * p->width);
            a0i = 1.0f / (1.0f + al);
            d->c1[k] = -2.0f * cosf(w0) * a0i; d->c2[k] = (1.0f - al) * a0i;
        }
    }
}
static inline __attribute__((always_inline)) int disp_n(const disperser_p *p) { int n = (int)p->stages, m = g_disp_cap < DPN ? g_disp_cap : DPN; return n < 1 ? 1 : n > m ? m : n; }
static FMX_HOT2 float disperser_run(disperser_t *d, const disperser_t *c, const disperser_p *p, int n, float in)
{   /* d's allpasses with c's coefficients (both sides share the left's) */
    int k;
    float x = in;
    for (k = 0; k < n; k++) {                         /* allpass: b0 = a2, b1 = a1, b2 = 1 */
        float a1 = c->c1[k], a2 = c->c2[k], y = a2 * x + d->z1[k];
        d->z1[k] = a1 * (x - y) + d->z2[k];
        d->z2[k] = x - a2 * y;
        x = y;
    }
    return (1.0f - p->mix) * in + p->mix * x;
}
static FMX_HOT2 float disperser_proc(disperser_t *d, const disperser_p *p, float in)
{
    int n = disp_n(p);
    disperser_coef(d, p, n);
    d->ph += p->rate / FS; d->ph -= floorf(d->ph);
    return disperser_run(d, d, p, n, in);
}

/* a drum loop on 120 BPM: kick, snare, hats. Every hit opens over 1 ms and closes with a fade (no clicks of its own); the
 * hat is noise high-passed twice (a hiss, not a tick), the snare noise a little darker. */
static float *fx_source_drums(int *n)
{
    int N = (int)(8.0f * FS), i, b;
    float *x = calloc((size_t)N, sizeof(float));
    unsigned int rs = 12345u;
    for (b = 0; b < 32; b++) {                     /* eighth notes, 16 per 4 s, twice */
        int t0 = (int)((float)b * 0.25f * FS);
        float h1 = 0.0f, h2 = 0.0f, hx1 = 0.0f, hx2 = 0.0f, sl = 0.0f;
        for (i = 0; i < (int)(0.45f * FS) && t0 + i < N; i++) {
            float t = (float)i / FS, at = t < 0.001f ? t / 0.001f : 1.0f;
            float fo = t < 0.35f ? 1.0f : 0.5f + 0.5f * cosf(PI_F * (t - 0.35f) / 0.1f);
            float nz;
            if (b % 4 == 0) {                      /* kick: a sine falling from 140 to 50 Hz */
                float ph = TWO_PI * (50.0f * t + 90.0f * 0.03f * (1.0f - expf(-t / 0.03f)));
                x[t0 + i] += 0.9f * sinf(ph) * expf(-t / 0.12f) * at * fo;
            }
            rs = rs * 1664525u + 1013904223u; nz = (float)(rs >> 8) / 8388608.0f - 1.0f;
            if (b % 4 == 2) {                      /* snare: noise, a little darker, plus a tone */
                sl += 0.5f * (nz - sl);
                x[t0 + i] += (0.6f * sl * expf(-t / 0.08f) + 0.3f * sinf(TWO_PI * 190.0f * t) * expf(-t / 0.05f)) * at * fo;
            }
            if (t < 0.09f) {                       /* hat on every eighth: noise through two high-passes near 7 kHz */
                float y1 = 0.6f * (h1 + nz - hx1), y2;
                hx1 = nz; h1 = y1;
                y2 = 0.6f * (h2 + y1 - hx2); hx2 = y1; h2 = y2;
                x[t0 + i] += 0.25f * y2 * expf(-t / 0.02f) * at * (t < 0.07f ? 1.0f : 0.5f + 0.5f * cosf(PI_F * (t - 0.07f) / 0.02f));
            }
        }
    }
    *n = N;
    return x;
}

static void run_fxdisperser(const char *dir)
{
    static const char *nm[4] = {"disperser_subtle", "disperser_zap", "disperser_laser", "disperser_pluck"};
    /* freq pinch stages width lfo rate mix */
    static const disperser_p pr[4] = {
        {1500.0f, 0.5f, 6.0f, 0.7f, 0.0f, 0.0f, 0.5f},          /* subtle: a little phase smear, lively transients */
        {700.0f, 0.45f, 32.0f, 1.6f, 0.0f, 0.0f, 1.0f},         /* zap: the full chain, bunched around 700 Hz with a narrow Q */
        {500.0f, 0.4f, 28.0f, 2.2f, 1.2f, 0.25f, 1.0f},         /* laser: the same, narrower, with the centre swept */
        {900.0f, 0.4f, 28.0f, 1.8f, 0.0f, 0.0f, 1.0f}};         /* on the plucks */
    int n, n2, i, k;
    float *drums = fx_source_drums(&n), *pl = fx_source_plucks(&n2);
    char path[512];
    snprintf(path, sizeof path, "%s/disperser_dry.wav", dir);
    write_wav_st(path, drums, drums, n, 0.8f);
    snprintf(path, sizeof path, "%s/disperser_dry_plucks.wav", dir);
    write_wav_st(path, pl, pl, n2, 0.8f);
    for (k = 0; k < 4; k++) {
        const float *in = k == 3 ? pl : drums;
        int nn = k == 3 ? n2 : n;
        disperser_t *dd = calloc(1, sizeof *dd);
        float *y = malloc((size_t)nn * sizeof(float));
        for (i = 0; i < nn; i++) y[i] = disperser_proc(dd, &pr[k], in[i]);
        stereo_stats(nm[k], in, y, y, nn);
        snprintf(path, sizeof path, "%s/%s.wav", dir, nm[k]);
        write_wav_st(path, y, y, nn, 0.8f);
        free(dd); free(y);
    }
    free(drums); free(pl);
}



static void run_gran(const char *dir)
{
    /* pos size overlap spray jitter scan pitchr rev shape att rel gain */
    static const gran_p pr[6] = {
        {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f},        /* pad: long dense grains, frozen at one point */
        {0.05f, 200.0f, 8.0f, 20.0f, 0.2f, 0.35f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f},      /* pad moving: the reading point crawls through the sample */
        {0.3f, 90.0f, 4.0f, 120.0f, 0.5f, 0.1f, 15.0f, 0.1f, 0.2f, 0.1f, 0.6f, 1.0f},       /* texture: medium grains with spray */
        {0.0f, 40.0f, 2.0f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 0.2f, 1.0f},      /* glitch: short, few, irregular, some backwards */
        {0.1f, 60.0f, 3.0f, 200.0f, 0.9f, 0.3f, 50.0f, 0.4f, 0.8f, 0.005f, 0.15f, 1.0f},    /* glitch, a little longer and more backwards */
        {0.0f, 120.0f, 6.0f, 0.0f, 0.0f, 0.2f, 0.0f, 0.0f, 0.0f, 0.2f, 0.8f, 1.0f}};        /* clean: no randomness at all */
    static const float chord[4] = {52.0f, 57.0f, 60.0f, 64.0f};   /* E3 A3 C4 E4: A minor over E, near the voice's own range */
    static const char *nm[6] = {"gran_pad_freeze", "gran_pad_scan", "gran_texture", "gran_glitch", "gran_glitch2", "gran_clean"};
    gsample_t pad = gsample_load("sample32.wav", 55.0f, 0.35f), bell = pad;
    if (!pad.d) { pad = gsample_pad(); bell = pad; }
    int k, v, i, N = (int)(5.0f * FS);
    char path[512];
    for (k = 0; k < 6; k++) {
        const gsample_t *smp = &pad; (void)bell;
        gvoice_t vo[4];
        float *y = calloc((size_t)N, sizeof(float)), pk = 0.0f, mx = 0.0f, prev = 0.0f;
        int bad = 0, ma = 0;
        for (v = 0; v < 4; v++) gvoice_on(&vo[v], smp, &pr[k], chord[v], 77u + (unsigned)v * 31u);
        for (i = 0; i < N; i++) {
            float o = 0.0f;
            if (i == (int)(3.2f * FS)) for (v = 0; v < 4; v++) vo[v].gate = 0;
            for (v = 0; v < 4; v++) o += gvoice_proc(&vo[v], smp, &pr[k]);
            y[i] = o;
            if (!isfinite(o)) bad++;
            if (fabsf(o) > pk) pk = fabsf(o);
            if (fabsf(o - prev) > mx) mx = fabsf(o - prev);
            prev = o;
        }
        for (v = 0; v < 4; v++) if (vo[v].maxactive > ma) ma = vo[v].maxactive;
        printf("  %-18s peak %.2f, max step %.3f, non-finite %d, most grains at once per voice %d\n", nm[k], pk, mx, bad, ma);
        snprintf(path, sizeof path, "%s/%s.wav", dir, nm[k]);
        write_wav_st(path, y, y, N, 0.8f);
        free(y);
    }
    /* pitch test: a sine sample with root 57 (220 Hz), played from key 64 (329.6 Hz), and from key 45 (110 Hz) */
    { gsample_t t = {0}; gran_p q = pr[5]; int n = 32000, j; float freqs[2] = {64.0f, 45.0f};
      t.n = n; t.root = 57.0f; t.d = malloc((size_t)n * sizeof(float));
      for (j = 0; j < n; j++) t.d[j] = sinf(TWO_PI * 220.0f * (float)j / GSR);
      q.jitter = 0.0f; q.spray = 0.0f; q.pitchr = 0.0f; q.scan = 0.0f; q.shape = 0.0f; q.size = 400.0f; q.overlap = 1.0f;   /* one grain at a time, so that no grain-rate sidebands blur the measure */
      for (k = 0; k < 2; k++) {
          gvoice_t g; int M = (int)(2.0f * FS), c = 0; float *y = malloc((size_t)M * sizeof(float)); float last = 0.0f; int first = -1, lastz = -1;
          gvoice_on(&g, &t, &q, freqs[k], 3u);
          for (j = 0; j < M; j++) y[j] = gvoice_proc(&g, &t, &q);
          { float best = 0.0f, bf = 0.0f, f; double e0 = 0; (void)last; (void)first; (void)lastz; (void)c; (void)e0;
            for (f = 60.0f; f < 600.0f; f += 0.25f) {            /* a slow scan of the spectrum between 60 and 600 Hz */
                double re = 0, im = 0;
                for (j = (int)(0.5f * FS); j < M; j += 2) { re += y[j] * cos(6.2831853 * f * j / FS); im += y[j] * sin(6.2831853 * f * j / FS); }
                if (re * re + im * im > best) { best = (float)(re * re + im * im); bf = f; }
            }
            printf("  pitch test, key %.0f: measured %.2f Hz, expected %.2f\n", freqs[k], bf, 220.0f * exp2f((freqs[k] - 57.0f) / 12.0f)); }
          free(y);
      }
      free(t.d); }
    free(pad.d);
}


/* ---- OTT ----
 * A three-band compressor that pushes in both directions at once, after the well-known OTT preset: each band is
 * squashed down above one threshold (DOWN) and lifted up below a lower one (UP), so quiet detail, tails and noise come
 * up and loud peaks go down, and the three bands end up at similar, dense levels: the hyped, "in your face" sound.
 * The bands are split with Linkwitz-Riley crossovers (4th order, XLO and XHI, 88 Hz and 2.5 kHz by default); the low
 * band goes through the allpass of the high crossover so the three add back flat when nothing is compressed. The two
 * sides share their detection (stereo linked). DEPTH scales all the gain changes, the per-band make-up included, so 0 is
 * a clean bypass and 1 the full effect; TIME scales the attack and release times (0.1 to 10); DOWN (0 to 1) and UP (0 to
 * 2) set how much of each half is used, 1 being the classic preset and UP 2 about twice as dense; GLO, GMID, GHI are band levels (dB) after the compression, OUT the output level (dB).
 * The thresholds, ratios, times and make-up gains are fixed, close to the classic preset, so the controls stay few. */
typedef struct { float b0, b1, b2, a1, a2; } bq_c;
typedef struct { float z1, z2; } bq_s;

static FMX_HOT2 bq_c bq_make(int type, float f, float q)              /* 0 low-pass, 1 high-pass, 2 allpass */
{
    float w = TWO_PI * f / FS, c = cosf(w), al = sinf(w) / (2.0f * q), a0 = 1.0f + al;
    bq_c k;
    if (type == 0)      { k.b0 = 0.5f * (1.0f - c); k.b1 = 1.0f - c; k.b2 = k.b0; }
    else if (type == 1) { k.b0 = 0.5f * (1.0f + c); k.b1 = -(1.0f + c); k.b2 = k.b0; }
    else                { k.b0 = 1.0f - al; k.b1 = -2.0f * c; k.b2 = 1.0f + al; }
    k.a1 = -2.0f * c; k.a2 = 1.0f - al;
    k.b0 /= a0; k.b1 /= a0; k.b2 /= a0; k.a1 /= a0; k.a2 /= a0;
    return k;
}
static inline FMX_HOT2 float bq_run(const bq_c *k, bq_s *s, float x)
{
    float y = k->b0 * x + s->z1;
    s->z1 = k->b1 * x - k->a1 * y + s->z2;
    s->z2 = k->b2 * x - k->a2 * y;
    return y;
}

typedef struct { float depth, time, up, down, xlo, xhi, glo, gmid, ghi, out, punch; } ott_p;
/* LOOKAHEAD: the bands are heard 1.5 ms late (66 samples) while the detectors hear them at once, and the gain each band
 * gets is the lowest gain asked for over the next 66 samples, averaged over 66 samples: a drop starts 1.5 ms before the
 * hit that calls for it and is complete, smoothly, as the hit comes out. Memory: 3 bands x 2 sides x 66 samples of audio
 * and 2 x 66 gains per band, about 2.4 KB as floats. The whole effect is 1.5 ms late. */
#define OTT_LA 66
typedef struct { bq_c lp1, hp1, lp2, hp2, ap2; bq_s s[2][9]; float pw[3], pk[3], pkc[3], g[3], g2[3], gr[3], xlo, xhi; int cnt; float gl[3], gl0[3];
                 float gh[3][OTT_LA], box[3][OTT_LA], bsum[3], dl[2][3][OTT_LA]; int li, linit;
                 float qv[3][OTT_LA]; unsigned qt[3][OTT_LA]; int qh[3], qn[3]; unsigned tick;   /* the running minimum: a queue of rising values */
                 float cts, kpw[3], kpk[3], kca[3], kcr[3]; float lout, og; int mono; } ott_t;   /* the followers' and the gains' coefficients, kept while TIME stays; OUT's gain; mono: how long both sides have been alike */

static FMX_HOT2 void ott_set(ott_t *o, float xlo, float xhi)
{
    o->lp1 = bq_make(0, xlo, 0.70710678f); o->hp1 = bq_make(1, xlo, 0.70710678f);
    o->lp2 = bq_make(0, xhi, 0.70710678f); o->hp2 = bq_make(1, xhi, 0.70710678f);
    o->ap2 = bq_make(2, xhi, 0.70710678f);
    o->xlo = xlo; o->xhi = xhi;
}

/* The control path. Each band's level is its power (both sides summed) averaged over 40, 20 and 10 ms (RMS, so it does
 * not ride the waveform as a peak follower does, which made a held chord gritty); from that level the gain the curve
 * asks for is worked out in dB, and the applied gain moves toward it through two smoothing stages with the band's
 * attack (when it must fall) or release (when it may rise). PUNCH: a peak follower beside the RMS (instant rise, the
 * band's release) is read 12 dB down, which on a held sound sits below the RMS and does nothing; after a silence it
 * jumps at the first sample of a hit, and the gain is held to at most PUNCH dB above what that level asks for, so the lift
 * built up in the silence cannot throw the hit 30 dB over everything else. UP and DOWN go up to 2, past the classic
 * preset: UP scales the lift and raises its ceiling (24 dB, 36 at UP 2), DOWN lowers the downward thresholds by 12 dB per unit and
 * raises the make-up as much, so more of the sound is squashed flat without louder input ever coming out quieter.
 * The gains are worked out every 8 samples and ramped between (affordable on the firmware), at once when a peak jumps. */
#define OTT_BLK 8
static FMX_HOT2 float ott_curve(const ott_p *p, int k, float L)
{
    static const float tdn[3] = {-33.8f, -30.2f, -35.5f};       /* downward thresholds, dBFS rms: low, mid, high */
    static const float tup[3] = {-40.8f, -41.8f, -40.8f};       /* upward thresholds */
    const float sdn = 1.0f - 1.0f / 66.7f, sup = 1.0f - 1.0f / 4.17f;
    float ua = p->up > 1.0f ? 1.0f : p->up, ex = p->up > 1.0f ? 0.5f * (p->up > 2.0f ? 1.0f : p->up - 1.0f) : 0.0f;
    float tu = tup[k] + ex * (tdn[k] - 1.0f - tup[k]);          /* past 1 the upward threshold climbs to 1 dB under the downward one */
    float su = sup + ex * 0.98f * (1.0f - sup);                 /* and its ratio goes from 4.17:1 toward infinity */
    float maxup = 24.0f + 6.0f * ex, t = 0.0f, dn = p->down > 1.0f ? 1.0f : p->down;
    if (L > tdn[k]) t -= dn * (L - tdn[k]) * sdn;
    if (L < tu) { float u = ua * (tu - L) * su; t += u > maxup ? maxup : u; }
    return t;
}

static FMX_HOT2 void ott_ctrl(ott_t *o, const ott_p *p, int jump)
{
    static const float att[3] = {47.8f, 22.4f, 13.5f};          /* ms */
    static const float rel[3] = {282.0f, 282.0f, 132.0f};       /* ms */
    static const float mk[3] = {10.3f, 5.7f, 10.3f};            /* make-up, dB */
    float bg[3] = {p->glo, p->gmid, p->ghi}, ts = p->time < 0.1f ? 0.1f : p->time, mkx = 0.0f;
    int k;
    for (k = 0; k < 3; k++) {
        float t = ott_curve(p, k, 10.0f * log10f(o->pw[k] + 1e-14f));
        float tc = ott_curve(p, k, 20.0f * log10f(o->pk[k] + 1e-7f) - 12.0f) + (p->punch < 0.0f ? 0.0f : p->punch > 6.0f ? 6.0f : p->punch);   /* PUNCH ceiling */
        float ca = o->kca[k], cr = o->kcr[k];                     /* (worked out in ott_proc when TIME moves) */
        o->g[k] += (t < o->g[k] ? ca : cr) * (t - o->g[k]);
        o->g2[k] += (o->g[k] < o->g2[k] ? ca : cr) * (o->g[k] - o->g2[k]);
        if (o->g[k] > tc) o->g[k] = tc;
        if (o->g2[k] > tc) o->g2[k] = tc;
        o->gr[k] = p->depth * (o->g2[k] + mk[k] + mkx) + bg[k];
        o->gl0[k] = jump ? exp2f(o->gr[k] * 0.16609640f) : o->gl[k];   /* on a jump the ramp is skipped */
        o->gl[k] = exp2f(o->gr[k] * 0.16609640f);
        o->pkc[k] = o->pk[k];
    }
}

static FMX_HOT void ott_proc(ott_t *o, const ott_p *p, float inl, float inr, float *outl, float *outr)
{
    static const float rms_ms[3] = {40.0f, 20.0f, 10.0f};       /* averaging of the power, per band */
    static const float rel[3] = {282.0f, 282.0f, 132.0f};
    float in[2] = {inl, inr}, b[2][3], og, gl[3], fr, ts = p->time < 0.1f ? 0.1f : p->time;
    int c, k, jump = 0, nc;
    if (o->xlo != p->xlo || o->xhi != p->xhi) ott_set(o, p->xlo, p->xhi);
    if (p->out != o->lout || FZ(o->og)) { o->lout = p->out; o->og = exp2f(p->out * 0.16609640f); }
    og = o->og;
    /* MONO: the voices' sum is mono, and so is what an EQ, a clipper or a disperser make of it: with both sides alike for 2048
     * samples (46 ms, the crossovers' memory long gone), the left's bands serve both, and the right's state takes the left's
     * when the two part again (a third of the effect's time, the half of it that is the band split) */
    if (inl == inr) { if (o->mono < 2048) o->mono++; }
    else {
        if (o->mono >= 2048) { wcpy(o->s[1], o->s[0], sizeof o->s[0]); wcpy(o->dl[1], o->dl[0], sizeof o->dl[0]); }
        o->mono = 0;
    }
    nc = o->mono >= 2048 ? 1 : 2;
    for (c = 0; c < nc; c++) {
        bq_s *s = o->s[c];
        float x = in[c], lo, r;
        lo = bq_run(&o->lp1, &s[1], bq_run(&o->lp1, &s[0], x));
        r = bq_run(&o->hp1, &s[3], bq_run(&o->hp1, &s[2], x));
        b[c][1] = bq_run(&o->lp2, &s[5], bq_run(&o->lp2, &s[4], r));
        b[c][2] = bq_run(&o->hp2, &s[7], bq_run(&o->hp2, &s[6], r));
        b[c][0] = bq_run(&o->ap2, &s[8], lo);
    }
    if (nc == 1) { b[1][0] = b[0][0]; b[1][1] = b[0][1]; b[1][2] = b[0][2]; }
    if (ts != o->cts) {                                          /* (the followers' coefficients: only when TIME moves) */
        static const float att[3] = {47.8f, 22.4f, 13.5f};      /* (ott_ctrl's gains: ms) */
        for (k = 0; k < 3; k++) {
            o->kpw[k] = 1.0f - expf(-1000.0f / (rms_ms[k] * FS)); o->kpk[k] = 1.0f - expf(-1000.0f / (rel[k] * ts * FS));
            o->kca[k] = 1.0f - expf(-1000.0f * OTT_BLK / (0.5f * att[k] * ts * FS));     /* two stages of half the time each */
            o->kcr[k] = 1.0f - expf(-1000.0f * OTT_BLK / (0.5f * rel[k] * ts * FS));
        }
        o->cts = ts;
    }
    for (k = 0; k < 3; k++) {
        float pw = 0.5f * (b[0][k] * b[0][k] + b[1][k] * b[1][k]), a = fmaxf(fabsf(b[0][k]), fabsf(b[1][k]));
        o->pw[k] += o->kpw[k] * (2.0f * pw - o->pw[k]);   /* x2: a sine's rms reads as its level */
        if (a > o->pk[k]) o->pk[k] = a; else o->pk[k] += o->kpk[k] * (a - o->pk[k]);
        if (o->pk[k] > 2.0f * o->pkc[k] + 1e-4f) jump = 1;      /* a peak 6 dB over the last update: update now */
    }
    if (o->cnt == 0 || jump) { ott_ctrl(o, p, jump); o->cnt = 0; }
    fr = (float)(o->cnt + 1) / (float)OTT_BLK;
    if (!o->linit) {                                             /* start with the ring full of the first gain, not of zeros */
        int j;
        for (k = 0; k < 3; k++) {
            for (j = 0; j < OTT_LA; j++) { o->gh[k][j] = o->gl[k]; o->box[k][j] = o->gl[k]; }
            o->bsum[k] = o->gl[k] * OTT_LA;
            o->qh[k] = 0; o->qn[k] = 1; o->qv[k][0] = o->gl[k]; o->qt[k][0] = o->tick - 1u;   /* (as if the window were full of it) */
        }
        o->linit = 1;
    }
    for (k = 0; k < 3; k++) {
        float gt = o->gl0[k] + fr * (o->gl[k] - o->gl0[k]), mn;
        int j;
        o->gh[k][o->li] = gt;
        {   /* the lowest over the window: a queue of rising values (each value leaves when a lower one comes, or when it is
             * OTT_LA samples old), the same minimum as a search over the window, a step or two a sample instead of 66 */
            int h = o->qh[k], n = o->qn[k];
            while (n > 0 && o->tick - o->qt[k][h] >= (unsigned)OTT_LA) { h = (h + 1) % OTT_LA; n--; }   /* (the old leave first: room for the new) */
            while (n > 0 && o->qv[k][(h + n - 1) % OTT_LA] >= gt) n--;
            o->qv[k][(h + n) % OTT_LA] = gt; o->qt[k][(h + n) % OTT_LA] = o->tick; n++;
            o->qh[k] = h; o->qn[k] = n;
            mn = o->qv[k][h];
            (void)j;
        }
        o->bsum[k] += mn - o->box[k][o->li];
        o->box[k][o->li] = mn;
        gl[k] = o->bsum[k] * (1.0f / OTT_LA);
        for (c = 0; c < nc; c++) { float d = o->dl[c][k][o->li]; o->dl[c][k][o->li] = b[c][k]; b[c][k] = d; }   /* the audio, 66 samples late */
        if (nc == 1) b[1][k] = b[0][k];
    }
    o->li = (o->li + 1) % OTT_LA; o->tick++;
    o->cnt = (o->cnt + 1) % OTT_BLK;
    *outl = og * (gl[0] * b[0][0] + gl[1] * b[0][1] + gl[2] * b[0][2]);
    *outr = og * (gl[0] * b[1][0] + gl[1] * b[1][1] + gl[2] * b[1][2]);
}

static void ott_default(ott_p *p)
{
    p->depth = 1.0f; p->time = 1.0f; p->up = 1.0f; p->down = 1.0f; p->xlo = 88.0f; p->xhi = 2500.0f;
    p->glo = 0.0f; p->gmid = 0.0f; p->ghi = 0.0f; p->out = 0.0f; p->punch = 0.0f;   /* PUNCH 0 is the standard */
}

/* the acid line of the demos, as a source */
static float *fx_source_acid(int *n)
{
    static const step_t pat[16] = {
        {33, 1, 0}, {33, 0, 0}, {45, 0, 0}, {33, 0, 0}, {36, 0, 0}, {-1, 0, 0}, {33, 1, 0}, {38, 0, 1},
        {33, 0, 0}, {45, 1, 0}, {-1, 0, 0}, {33, 0, 0}, {40, 1, 1}, {38, 0, 1}, {33, 0, 0}, {45, 1, 0}};
    ev_t ev[80];
    patch_t P;
    int ne;
    memset(ev, 0, sizeof ev);
    ne = build_acid(pat, 16, 4, 60.0f / 128.0f / 4.0f, 0.55f, ev);
    patch_default(&P); P.mono = 1; P.wf1 = W_SAW; P.ftype = F_303; P.fcut = 220.0f; P.fres = 0.9f; P.fenvmod = 0.6f;
    P.fdecay = 0.35f; P.fdrive = 1.5f; P.accamt = 0.8f; P.slide = 0.06f;
    P.dist = D_HARD; P.drive = 4.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST;
    P.a = 0.003f; P.d = 0.1f; P.s = 1.0f; P.r = 0.02f;
    return render(&P, ev, ne, 8.0f, au_acid, n);
}

/* written at the same rms (0.18), unless that would clip, so the dry and the processed files compare by ear */
static void write_rms_st(const char *path, float *l, float *r, int n)
{
    double e = 0.0; float pk = 0.0f, sc; int i;
    for (i = 0; i < n; i++) { e += 0.5 * ((double)l[i] * l[i] + (double)r[i] * r[i]); pk = fmaxf(pk, fmaxf(fabsf(l[i]), fabsf(r[i]))); }
    sc = 0.18f / (float)sqrt(e / n + 1e-20);
    if (pk * sc > 0.95f) sc = 0.95f / pk;
    printf("    %-28s rms %.3f after scaling%s\n", path, (float)sqrt(e / n) * sc, pk * sc >= 0.949f ? " (held down by its peak)" : "");
    for (i = 0; i < n; i++) { l[i] *= sc; r[i] *= sc; }
    write_wav_st(path, l, r, n, 0.0f);
}

static float ott_sine_out_db(const ott_p *p, float freq, float lev_db)
{
    ott_t *o = calloc(1, sizeof *o);
    int N = (int)(1.5f * FS), i;
    double si = 0.0, so = 0.0;
    float a = powf(10.0f, lev_db / 20.0f) * 1.41421356f, l, r;
    for (i = 0; i < N; i++) {
        float x = a * (float)sin(6.283185307179586 * (double)freq * (double)i / 44100.0);   /* double phase: a float one is noisy at large i */
        ott_proc(o, p, x, x, &l, &r);
        if (i > N * 2 / 3) { si += (double)x * x; so += (double)l * l; }
    }
    free(o);
    (void)si;
    return (float)(10.0 * log10(so / (N - N * 2 / 3 - 1) + 1e-20));
}

/* steady sines through the OTT: harmonic distortion (energy away from the input frequency, dB re the output) */
static void ott_thd(void)
{
    static const float fr[4] = {55.0f, 110.0f, 700.0f, 6000.0f};
    static const float lv[3] = {-30.0f, -15.0f, -3.0f};
    int a, b, i, N = 3 * 44100;
    ott_p p; ott_default(&p);
    printf("OTT DEPTH 1, steady sine: distortion (all energy not at the input frequency, dB re the output) at input peak -30 / -15 / -3 dBFS\n");
    for (a = 0; a < 4; a++) {
        printf("  %5.0f Hz:", fr[a]);
        for (b = 0; b < 3; b++) {
            ott_t *o = calloc(1, sizeof *o);
            float amp = powf(10.0f, lv[b] / 20.0f), l, r;
            double re = 0, im = 0, e = 0; int M = 0;
            for (i = 0; i < N; i++) {
                float x = amp * (float)sin(6.283185307179586 * fr[a] * (double)i / 44100.0);
                ott_proc(o, &p, x, x, &l, &r);
                if (i >= 2 * 44100) { double ph = 6.283185307 * fr[a] * i / 44100.0; re += l * cos(ph); im += l * sin(ph); e += (double)l * l; M++; }
            }
            { double fund = 2.0 * (re * re + im * im) / M / M; printf("  %6.1f", 10.0 * log10((e / M - fund) / (e / M) + 1e-12)); }
            free(o);
        }
        printf("\n");
    }
}

static void run_fxott(const char *dir)
{
    ott_p p;
    int i, k;
    char path[512];
    /* 1. the crossover alone: with DEPTH 0 the bands must add back to a flat response */
    {
        static const float fr[] = {30, 60, 88, 150, 400, 1000, 2500, 5000, 10000, 16000};
        float worst = 0.0f;
        ott_default(&p); p.depth = 0.0f;
        printf("OTT, DEPTH 0 (crossover only): gain in dB at 30 60 88 150 400 1k 2.5k 5k 10k 16k Hz\n ");
        for (i = 0; i < 10; i++) { float g = ott_sine_out_db(&p, fr[i], -12.0f) + 12.0f; printf(" %+5.2f", g); if (fabsf(g) > worst) worst = fabsf(g); }
        printf("   (worst %.2f dB)\n", worst);
    }
    /* 2. the static curve: a steady sine in each band, the level out against the level in */
    {
        static const float bf[3] = {50.0f, 700.0f, 6000.0f};
        static const char *bn[3] = {"low  (50 Hz)", "mid  (700 Hz)", "high (6 kHz)"};
        printf("OTT, DEPTH 1: output level (dBFS rms) for a sine at input rms -60 -50 -40 -30 -20 -10 0 dBFS\n");
        for (k = 0; k < 3; k++) {
            ott_default(&p);
            printf("  %-14s", bn[k]);
            for (i = 0; i <= 6; i++) printf(" %6.1f", ott_sine_out_db(&p, bf[k], -60.0f + 10.0f * (float)i));
            printf("\n");
        }
        for (k = 0; k < 2; k++) {
            ott_default(&p); p.up = k ? 2.0f : 1.5f;
            printf("  mid, UP %.1f    ", p.up);
            for (i = 0; i <= 6; i++) printf(" %6.1f", ott_sine_out_db(&p, 700.0f, -60.0f + 10.0f * (float)i));
            printf("\n");
        }
        ott_default(&p); p.up = 2.0f;
        printf("  6k,  UP 2.0    ");
        for (i = 0; i <= 6; i++) printf(" %6.1f", ott_sine_out_db(&p, 6000.0f, -60.0f + 10.0f * (float)i));
        printf("\n");
        ott_default(&p); p.depth = 0.5f;
        printf("  mid, DEPTH 0.5");
        for (i = 0; i <= 6; i++) printf(" %6.1f", ott_sine_out_db(&p, 700.0f, -60.0f + 10.0f * (float)i));
        printf("\n");
    }
    /* 3. stability: loud noise, every control at an end */
    {
        ott_t *o = calloc(1, sizeof *o);
        int bad = 0; float mx = 0.0f, l, r;
        ott_default(&p); p.time = 0.1f; p.glo = 12.0f; p.ghi = 12.0f;
        for (i = 0; i < 88200; i++) { ott_proc(o, &p, 2.0f * (rnd01() - 0.5f), 2.0f * (rnd01() - 0.5f), &l, &r); if (!isfinite(l) || !isfinite(r)) bad++; mx = fmaxf(mx, fabsf(l)); }
        for (i = 0; i < 88200; i++) { ott_proc(o, &p, 0.0f, 0.0f, &l, &r); if (!isfinite(l)) bad++; }
        printf("OTT stability, loud noise then silence, TIME 0.1, low and high +12 dB: non-finite %d, max |y| %.2f\n", bad, mx);
        free(o);
    }
    /* 4. the demos: each source dry, at the classic setting, and pushed (UP 2, TIME 0.75); every file at the same rms */
    {
        static const char *sn[4] = {"chords", "drums", "plucks", "acid"};
        static const char *pn[3] = {"dry", "100", "max"};
        (void)write_rms_st;
        printf("OTT demos (same rms for all):\n");
        for (k = 0; k < 4; k++) {
            int n, pass;
            float *src = k == 0 ? fx_source(&n) : k == 1 ? fx_source_drums(&n) : k == 2 ? fx_source_plucks(&n) : fx_source_acid(&n), pk = 0.0f;
            float *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float));
            for (i = 0; i < n; i++) pk = fmaxf(pk, fabsf(src[i]));
            for (i = 0; i < n; i++) src[i] *= 0.5f / pk;                 /* into the OTT at -6 dBFS peak */
            {
                float *L[3], *R[3], rmsv[3], pkv[3], tgt = 1e9f;
                for (pass = 0; pass < 3; pass++) {
                    ott_t *o = calloc(1, sizeof *o);
                    double e = 0.0;
                    L[pass] = malloc((size_t)n * sizeof(float)); R[pass] = malloc((size_t)n * sizeof(float)); pkv[pass] = 0.0f;
                    ott_default(&p);
                    if (pass == 0) p.depth = 0.0f;
                    if (pass == 2) { p.up = 2.0f; p.time = 0.75f; }
                    for (i = 0; i < n; i++) {
                        ott_proc(o, &p, src[i], src[i], &L[pass][i], &R[pass][i]);
                        e += 0.5 * ((double)L[pass][i] * L[pass][i] + (double)R[pass][i] * R[pass][i]);
                        pkv[pass] = fmaxf(pkv[pass], fmaxf(fabsf(L[pass][i]), fabsf(R[pass][i])));
                    }
                    free(o);
                    rmsv[pass] = (float)sqrt(e / n);
                    if (0.95f * rmsv[pass] / pkv[pass] < tgt) tgt = 0.95f * rmsv[pass] / pkv[pass];   /* the loudest rms all three reach without clipping */
                }
                if (tgt > 0.18f) tgt = 0.18f;
                for (pass = 0; pass < 3; pass++) {
                    float sc = tgt / rmsv[pass];
                    for (i = 0; i < n; i++) { L[pass][i] *= sc; R[pass][i] *= sc; }
                    snprintf(path, sizeof path, "%s/ott_%s_%s.wav", dir, sn[k], pn[pass]);
                    write_wav_st(path, L[pass], R[pass], n, 0.0f);
                    printf("    %-14s %-4s rms %.3f, crest %.1f dB\n", sn[k], pn[pass], tgt, 20.0f * log10f(pkv[pass] / rmsv[pass]));
                    free(L[pass]); free(R[pass]);
                }
            }
            free(src); free(l); free(r);
        }
    }
}

static void ott_imd(void)
{   /* a steady chord of sines, A3 E4 A4 C#5 (no beating): everything at other frequencies is intermodulation */
    static const double f[4] = {220.0, 330.0, 440.0, 555.0};
    int i, N = 4 * 44100, h, k; ott_p p;
    for (k = 0; k < 2; k++) {
        ott_t *o = calloc(1, sizeof *o);
        float *y = malloc(N * sizeof(float)), l, r;
        ott_default(&p); p.depth = k ? 1.0f : 0.5f;
        for (i = 0; i < N; i++) { double t = i / 44100.0, x = 0; for (h = 0; h < 4; h++) x += sin(6.283185307179586 * f[h] * t); ott_proc(o, &p, (float)(0.2 * x), (float)(0.2 * x), &l, &r); y[i] = l; }
        { int M = 2 * 44100, s0 = N - M; double e = 0, ein = 0;
          for (i = s0; i < N; i++) e += (double)y[i] * y[i];
          for (h = 0; h < 4; h++) { double re = 0, im = 0; for (i = s0; i < N; i++) { double ph = 6.283185307179586 * f[h] * i / 44100.0; re += y[i] * cos(ph); im += y[i] * sin(ph); } ein += 2.0 * (re * re + im * im) / M; }
          printf("  steady 4-note sine chord, DEPTH %.1f: intermodulation %.1f dB re the output\n", p.depth, 10 * log10((e - ein) / e + 1e-12)); }
        free(o); free(y);
    }
}

/* ---- EQ, 3 bands ----
 * A low shelf, a peak and a high shelf (the usual biquads, after R. Bristow-Johnson's cookbook), stereo. Each band: frequency and
 * gain (-18 to +18 dB); the peak also Q (0.3 to 8); the shelves have a fixed slope of 1 (no bump). The coefficients are worked
 * out again only when a setting changes. */
typedef struct { float lf, lg, mf, mg, mq, hf, hg; } eq_p;
typedef struct { bq_c c[3]; bq_s s[2][3]; eq_p last; int init; } eq_t;

static FMX_HOT2 bq_c bq_shelf(int high, float f, float gdb)
{
    float A = powf(10.0f, gdb / 40.0f), w = TWO_PI * f / FS, cw = cosf(w), al = sinf(w) * 0.70710678f, sq = 2.0f * sqrtf(A) * al, a0;
    bq_c k;
    if (!high) {
        k.b0 = A * ((A + 1.0f) - (A - 1.0f) * cw + sq); k.b1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cw); k.b2 = A * ((A + 1.0f) - (A - 1.0f) * cw - sq);
        a0 = (A + 1.0f) + (A - 1.0f) * cw + sq; k.a1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cw); k.a2 = (A + 1.0f) + (A - 1.0f) * cw - sq;
    } else {
        k.b0 = A * ((A + 1.0f) + (A - 1.0f) * cw + sq); k.b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cw); k.b2 = A * ((A + 1.0f) + (A - 1.0f) * cw - sq);
        a0 = (A + 1.0f) - (A - 1.0f) * cw + sq; k.a1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cw); k.a2 = (A + 1.0f) - (A - 1.0f) * cw - sq;
    }
    k.b0 /= a0; k.b1 /= a0; k.b2 /= a0; k.a1 /= a0; k.a2 /= a0;
    return k;
}
static FMX_HOT2 bq_c bq_peak(float f, float gdb, float q)
{
    float A = powf(10.0f, gdb / 40.0f), w = TWO_PI * f / FS, cw = cosf(w), al = sinf(w) / (2.0f * q), a0 = 1.0f + al / A;
    bq_c k;
    k.b0 = (1.0f + al * A) / a0; k.b1 = -2.0f * cw / a0; k.b2 = (1.0f - al * A) / a0; k.a1 = -2.0f * cw / a0; k.a2 = (1.0f - al / A) / a0;
    return k;
}
static FMX_HOT void eq_proc(eq_t *e, const eq_p *p, float inl, float inr, float *outl, float *outr)
{
    float x[2] = {inl, inr};
    int c, k;
    if (!e->init || wneq(&e->last, p, sizeof *p)) {
        float lf = fminf(fmaxf(p->lf, 20.0f), 2000.0f), mf = fminf(fmaxf(p->mf, 40.0f), 16000.0f), hf = fminf(fmaxf(p->hf, 500.0f), 18000.0f);
        float q = fminf(fmaxf(p->mq, 0.3f), 8.0f);
        bq_c t0 = bq_shelf(0, lf, fminf(fmaxf(p->lg, -18.0f), 18.0f)), t1 = bq_peak(mf, fminf(fmaxf(p->mg, -18.0f), 18.0f), q), t2 = bq_shelf(1, hf, fminf(fmaxf(p->hg, -18.0f), 18.0f));
        wcpy(&e->c[0], &t0, sizeof t0); wcpy(&e->c[1], &t1, sizeof t1); wcpy(&e->c[2], &t2, sizeof t2);
        wcpy(&e->last, p, sizeof *p); e->init = 1;
    }
    for (c = 0; c < 2; c++) for (k = 0; k < 3; k++) x[c] = bq_run(&e->c[k], &e->s[c][k], x[c]);
    *outl = x[0]; *outr = x[1];
}
static void eq_default(eq_p *p) { p->lf = 120.0f; p->lg = 0.0f; p->mf = 1000.0f; p->mg = 0.0f; p->mq = 0.7f; p->hf = 6000.0f; p->hg = 0.0f; }

/* ---- clipper ----
 * The last stage of the chain: DRIVE (0 to +24 dB) into a clip at CEILING (-12 to 0 dB). KNEE 0 is a hard corner; up to 1 the
 * corner is rounded over a band of up to half the ceiling (a parabola, so the curve has no kink). It runs at 1, 2 or 4 times the
 * rate (OS), which takes most of the aliasing a hard corner makes away. The filter that brings the rate back down rings a little
 * above the ceiling (about 0.8 dB); with TRUE PEAK on, the oversampled clip works 0.9 dB under the ceiling so that the ringing
 * stays under it, and a plain clip at the ceiling catches what is left (rarely anything: a clip at the base rate brings the
 * aliasing of a hard corner back, so it should not be what does the work). */
typedef struct { float drive, ceiling, knee; int os, truepeak; } clip_p;
typedef struct { hb_t up[2][2], dn[2][2]; long nsafe, nover;
                 float ld, lc, lk; int los, ltp, osn; float g, c, ci, w;   /* the settings last seen, and what follows from them (no powf a sample) */
                 float ax[2], aF[2];                                       /* the antiderivative's last input and value, each side */
                 int mono; } clip_t;                                       /* how long the two sides have had the same input (32: the left's work serves both) */

/* THE CURVE'S ANTIDERIVATIVE (first-order antiderivative anti-aliasing): instead of the curve at each sample, its mean over
 * the straight line from the last input to this one, (F(x1) - F(x0)) / (x1 - x0). A hard corner then makes far less aliasing
 * at the same rate (about what twice the rate did), for a division a sample, and the result never passes the ceiling. Half
 * a sample late. F of the curve below: a^2/2 under the knee, a^2/2 - d^3/(12w) in it (d from its start), then c a less a
 * constant. */
static inline FMX_HOT2 float clip_F(float x, float c, float w)
{
    float a = fabsf(x), d;
    if (a <= c - w) return 0.5f * a * a;
    if (a < c + w) { d = a - (c - w); return 0.5f * a * a - d * d * d / (12.0f * w); }
    return c * (a - c - w) + 0.5f * (c + w) * (c + w) - (2.0f / 3.0f) * w * w;
}
static inline FMX_HOT2 float clip_curve_w(float x, float c, float w)
{
    float a = fabsf(x), y;
    if (a <= c - w) y = a;
    else if (a >= c + w) y = c;
    else { float d = a - (c - w); y = a - d * d / (4.0f * w); }
    return x < 0.0f ? -y : y;
}
static inline FMX_HOT2 float clip_curve(float x, float c, float knee) { return clip_curve_w(x, c, 0.5f * c * (knee < 0.0f ? 0.0f : knee > 1.0f ? 1.0f : knee)); }
static inline FMX_HOT2 float clip_aa(clip_t *cl, int ch, float x)
{
    float x0 = cl->ax[ch], F1 = clip_F(x, cl->ci, cl->w), dx = x - x0, y;
    if (fabsf(dx) > 1e-3f) y = (F1 - cl->aF[ch]) / dx;
    else y = clip_curve_w(0.5f * (x + x0), cl->ci, cl->w);
    cl->ax[ch] = x; cl->aF[ch] = F1;
    return y;
}
static FMX_HOT2 float clip_os(clip_t *cl, int ch, int lvl, int n, float x)
{   /* x at the rate of this level, n the oversampling still to do below it */
    float a, b, u0, u1;
    if (n <= 1) return clip_aa(cl, ch, x);
    hb_up(&cl->up[ch][lvl], lvl, x, &u0, &u1);
    a = clip_os(cl, ch, lvl + 1, n / 2, u0);
    b = clip_os(cl, ch, lvl + 1, n / 2, u1);
    return hb_dn(&cl->dn[ch][lvl], lvl, a, b);
}
/* the clip's settings, worked out when they change (they move once a block at most, with the matrix on CLIP DRIVE) */
static void clip_set(clip_t *cl, const clip_p *p, int os)   /* (from the flash: FMX_FAR) */
{
    cl->ld = p->drive; cl->lc = p->ceiling; cl->lk = p->knee; cl->los = os; cl->ltp = p->truepeak;
    cl->g = FMX_FAR(powf)(10.0f, fminf(fmaxf(p->drive, 0.0f), 24.0f) / 20.0f);    /* (the RAM's powf, from the flash: through a pointer) */
    cl->c = FMX_FAR(powf)(10.0f, fminf(fmaxf(p->ceiling, -12.0f), 0.0f) / 20.0f);
    cl->ci = p->truepeak && os > 1 ? cl->c * 0.9016f : cl->c;   /* TRUE PEAK: the oversampled clip works 0.9 dB under the ceiling, so the
                                                                 * downsampling filter's ringing (about +0.8 dB) stays under it */
    cl->w = 0.5f * cl->ci * (p->knee < 0.0f ? 0.0f : p->knee > 1.0f ? 1.0f : p->knee);
    if (os != cl->osn) { wzero(cl->up, sizeof cl->up); wzero(cl->dn, sizeof cl->dn); cl->osn = os; cl->mono = 0; }   /* (another rate: fresh filters) */
}
/* OS: 1X is the antiderivative at the base rate (less aliasing than the plain 2X was); 2X and 4X oversample around it (2X
 * with it aliases less than the plain 4X did, at a third of its cost: the default now). The guard's relief takes it to 1X. Mono in
 * (the effects before it left both sides alike, as the voices' sum is): the left's work serves both, and the right's filters
 * take the left's state as soon as the two part. */
static FMX_HOT2 void clip_proc(clip_t *cl, const clip_p *p, float inl, float inr, float *outl, float *outr)
{
    int os = p->os >= 4 ? 4 : p->os >= 2 ? 2 : 1, k;
    float y[2], g, lim;
    if (os > g_clip_cap) os = g_clip_cap;
    if (p->drive != cl->ld || p->ceiling != cl->lc || p->knee != cl->lk || os != cl->los || p->truepeak != cl->ltp) FMX_FAR(clip_set)(cl, p, os);
    g = cl->g; lim = cl->ci * (1.0f - 0.5f * p->knee);
    if (inl == inr && cl->mono >= 32) {               /* both sides alike for 32 samples: their filters' histories are the same, */
        y[0] = y[1] = clip_os(cl, 0, 0, os, g * inl); /* so the left's work serves both (the right's is not kept meanwhile) */
        cl->nover += 2 * (fabsf(g * inl) > lim);
    } else {
        if (inl != inr) {
            if (cl->mono >= 32) {                     /* the two part: the right takes up where the left is */
                wcpy(cl->up[1], cl->up[0], sizeof cl->up[0]); wcpy(cl->dn[1], cl->dn[0], sizeof cl->dn[0]);
                cl->ax[1] = cl->ax[0]; cl->aF[1] = cl->aF[0];
            }
            cl->mono = 0;
        } else cl->mono++;
        y[0] = clip_os(cl, 0, 0, os, g * inl); y[1] = clip_os(cl, 1, 0, os, g * inr);
        cl->nover += (fabsf(g * inl) > lim) + (fabsf(g * inr) > lim);   /* samples into the bend */
    }
    if (p->truepeak) {                                /* and a plain clip at the ceiling as a safety net, which should hardly ever act */
        float c = cl->c;
        for (k = 0; k < 2; k++) if (fabsf(y[k]) > c) { y[k] = FGT0(y[k]) ? c : -c; cl->nsafe++; }
    }
    *outl = y[0]; *outr = y[1];
}
static void clip_default(clip_p *p) { p->drive = 0.0f; p->ceiling = 0.0f; p->knee = 0.0f; p->os = 2; p->truepeak = 1; }

/* writes a set of stereo takes of one source at one rms, the loudest all of them reach without clipping */
static void write_set(const char *dir, const char *const *names, float **L, float **R, int k, int n)
{
    float tgt = 0.18f, pk[16], rm[16];
    int j, i;
    char path[512];
    for (j = 0; j < k; j++) {
        double e = 0.0; pk[j] = 0.0f;
        for (i = 0; i < n; i++) { e += 0.5 * ((double)L[j][i] * L[j][i] + (double)R[j][i] * R[j][i]); pk[j] = fmaxf(pk[j], fmaxf(fabsf(L[j][i]), fabsf(R[j][i]))); }
        rm[j] = (float)sqrt(e / n);
        if (0.95f * rm[j] / pk[j] < tgt) tgt = 0.95f * rm[j] / pk[j];
    }
    for (j = 0; j < k; j++) {
        float sc = tgt / rm[j];
        for (i = 0; i < n; i++) { L[j][i] *= sc; R[j][i] *= sc; }
        snprintf(path, sizeof path, "%s/%s.wav", dir, names[j]);
        write_wav_st(path, L[j], R[j], n, 0.0f);
        printf("    %-24s rms %.3f, crest %.1f dB\n", names[j], tgt, 20.0f * log10f(pk[j] / rm[j]));
    }
}

static float eq_gain_db(const eq_p *p, float f)
{
    eq_t *e = calloc(1, sizeof *e);
    int i, N = 22050; double si = 0, so = 0; float l, r;
    for (i = 0; i < N; i++) { float x = (float)(0.1 * sin(6.283185307179586 * f * i / 44100.0)); eq_proc(e, p, x, x, &l, &r); if (i > N / 2) { si += (double)x * x; so += (double)l * l; } }
    free(e);
    return (float)(10.0 * log10(so / si));
}

static void run_fxeqclip(const char *dir)
{
    eq_p e; clip_p c;
    int i, k, n;
    static const float fr[9] = {30, 60, 120, 300, 800, 2000, 5000, 10000, 16000};
    printf("EQ, gain in dB at 30 60 120 300 800 2k 5k 10k 16k Hz\n");
    eq_default(&e);
    printf("  all flat:                          "); for (i = 0; i < 9; i++) printf(" %+6.2f", eq_gain_db(&e, fr[i])); printf("\n");
    eq_default(&e); e.lg = 9.0f;
    printf("  low shelf 120 Hz +9:               "); for (i = 0; i < 9; i++) printf(" %+6.2f", eq_gain_db(&e, fr[i])); printf("\n");
    eq_default(&e); e.mf = 800.0f; e.mg = -12.0f; e.mq = 2.0f;
    printf("  peak 800 Hz -12, Q 2:              "); for (i = 0; i < 9; i++) printf(" %+6.2f", eq_gain_db(&e, fr[i])); printf("\n");
    eq_default(&e); e.hg = -18.0f;
    printf("  high shelf 6 kHz -18:              "); for (i = 0; i < 9; i++) printf(" %+6.2f", eq_gain_db(&e, fr[i])); printf("\n");
    eq_default(&e); e.lg = 6.0f; e.mf = 2000.0f; e.mg = 8.0f; e.mq = 1.0f; e.hg = -6.0f;
    printf("  low +6, peak 2k +8 Q 1, high -6:   "); for (i = 0; i < 9; i++) printf(" %+6.2f", eq_gain_db(&e, fr[i])); printf("\n");

    /* clipper: the static curve, the ceiling, and the aliasing of a 3 kHz sine driven 12 dB over the ceiling */
    clip_default(&c);
    printf("clipper curve, ceiling 1: input 0.5 0.8 0.95 1.0 1.05 1.2 2.0 ->");
    { static const float xs[7] = {0.5f, 0.8f, 0.95f, 1.0f, 1.05f, 1.2f, 2.0f}; int q;
      for (q = 0; q < 2; q++) { printf(q ? "\n                          KNEE 1:" : "\n                          KNEE 0:"); for (i = 0; i < 7; i++) printf(" %.3f", clip_curve(xs[i], 1.0f, q ? 1.0f : 0.0f)); } }
    printf("\nclipper on a 3 kHz sine 12 dB over a -3 dB ceiling: strongest alias below 15 kHz (dB re the fundamental), and the highest sample\n");
    for (k = 0; k < 6; k++) {
        static const int os[6] = {1, 2, 4, 1, 2, 4}; int tp = k < 3 ? 1 : 0;
        clip_t *cl = calloc(1, sizeof *cl); float *y = malloc(44100 * sizeof(float)), l, r, mx = 0.0f; double fund, worst = 0.0; int j;
        clip_default(&c); c.drive = 12.0f; c.ceiling = -3.0f; c.os = os[k]; c.truepeak = tp;
        for (i = 0; i < 44100; i++) { float x = (float)(0.7079 * sin(6.283185307179586 * 3000.0 * i / 44100.0)); clip_proc(cl, &c, x, x, &l, &r); y[i] = l; if (i > 1000) mx = fmaxf(mx, fabsf(l)); }
        fund = line_amp(y, 22050, 22050, 3000.0);
        for (j = 1; j < 150; j++) { double f = 100.0 * j, m; if (fabs(fmod(f, 3000.0)) < 1.0) continue; m = line_amp(y, 22050, 22050, f); if (m > worst) worst = m; }
        printf("  OS %d, TRUE PEAK %s: alias %6.1f dB, highest sample %.3f (the ceiling is %.3f), safety clip acted on %ld samples\n", os[k], tp ? "on " : "off", 20.0 * log10(worst / fund + 1e-12), mx, powf(10.0f, -3.0f / 20.0f), cl->nsafe);
        free(cl); free(y);
    }

    /* demos */
    {
        float *src, *L[6], *R[6];
        int j, nn;
        printf("EQ and clipper demos (same rms within each set):\n");
        /* EQ on the chords: flat, shelves (low +9 at 120, high +8 at 6k, mid -10 at 800 Q 1.5), and a narrow +15 peak swept 200 Hz to 6 kHz */
        src = fx_source(&n);
        for (j = 0; j < 3; j++) {
            eq_t *eq = calloc(1, sizeof *eq); float l, r;
            L[j] = malloc((size_t)n * sizeof(float)); R[j] = malloc((size_t)n * sizeof(float));
            eq_default(&e);
            if (j == 1) { e.lg = 9.0f; e.mf = 800.0f; e.mg = -10.0f; e.mq = 1.5f; e.hg = 8.0f; }
            for (i = 0; i < n; i++) {
                if (j == 2 && (i & 63) == 0) { e.mf = 200.0f * powf(30.0f, (float)i / (float)n); e.mg = 15.0f; e.mq = 5.0f; }
                eq_proc(eq, &e, src[i], src[i], &l, &r); L[j][i] = l; R[j][i] = r;
            }
            free(eq);
        }
        { static const char *nm[3] = {"eq_flat", "eq_shelves_mid_cut", "eq_peak_sweep"}; write_set(dir, nm, L, R, 3, n); }
        for (j = 0; j < 3; j++) { free(L[j]); free(R[j]); }
        free(src);
        /* clipper on the drums: dry, +6, +12, +12 with KNEE 1 (all OS 4, ceiling -1) */
        src = fx_source_drums(&n);
        { float pk = 0; for (i = 0; i < n; i++) pk = fmaxf(pk, fabsf(src[i])); for (i = 0; i < n; i++) src[i] *= 0.89f / pk; }
        for (j = 0; j < 4; j++) {
            clip_t *cl = calloc(1, sizeof *cl); float l, r;
            L[j] = malloc((size_t)n * sizeof(float)); R[j] = malloc((size_t)n * sizeof(float));
            clip_default(&c); c.ceiling = -1.0f; c.drive = j == 0 ? 0.0f : j == 1 ? 6.0f : 12.0f; c.knee = j == 3 ? 1.0f : 0.0f;
            for (i = 0; i < n; i++) { clip_proc(cl, &c, src[i], src[i], &l, &r); L[j][i] = l; R[j][i] = r; }
            if (cl->nsafe) printf("    (take %d: the safety clip acted on %ld of %d samples)\n", j, cl->nsafe, 2 * n);
            free(cl);
        }
        { static const char *nm[4] = {"clip_drums_0db", "clip_drums_6db", "clip_drums_12db", "clip_drums_12db_knee"}; write_set(dir, nm, L, R, 4, n); }
        for (j = 0; j < 4; j++) { free(L[j]); free(R[j]); }
        free(src);
        /* clipper on the acid line, +18 dB: OS 1 against OS 4 (the aliasing of a hard corner on a bright sound) */
        src = fx_source_acid(&nn); n = nn;
        { float pk = 0; for (i = 0; i < n; i++) pk = fmaxf(pk, fabsf(src[i])); for (i = 0; i < n; i++) src[i] *= 0.89f / pk; }
        for (j = 0; j < 3; j++) {
            clip_t *cl = calloc(1, sizeof *cl); float l, r;
            L[j] = malloc((size_t)n * sizeof(float)); R[j] = malloc((size_t)n * sizeof(float));
            clip_default(&c); c.ceiling = -1.0f; c.drive = j == 0 ? 0.0f : 18.0f; c.os = j == 1 ? 1 : 4;
            for (i = 0; i < n; i++) { clip_proc(cl, &c, src[i], src[i], &l, &r); L[j][i] = l; R[j][i] = r; }
            if (cl->nsafe) printf("    (take %d: the safety clip acted on %ld of %d samples)\n", j, cl->nsafe, 2 * n);
            free(cl);
        }
        { static const char *nm[3] = {"clip_acid_0db", "clip_acid_18db_os1", "clip_acid_18db_os4"}; write_set(dir, nm, L, R, 3, n); }
        for (j = 0; j < 3; j++) { free(L[j]); free(R[j]); }
        free(src);
    }
}

/* =============================================================== effects chain === */
/* After the voices (summed, mono, made stereo) come four modules: FX1, FX2, EQ and CLIP, in any order (ORDER, one of the 24
 * permutations). Each FX slot holds one effect: OFF, CHORUS, DELAY, REVERB, DISPERSER or OTT, with its own settings
 * (the reverb, which gives only its wet signal, gets a MIX: dry + MIX x wet). The two slots run SERIAL (one after the other, in
 * the order) or PARALLEL: then they are one block, placed where the first of the two stands in the order, both fed the same
 * signal, and what comes out is the dry signal once plus what each effect adds (y1 + y2 - dry), so an effect sounds as strong
 * as it does alone and the dry is not doubled. The OTT is 1.5 ms late (its look-ahead) and its crossovers turn the phase
 * round 88 Hz and 2.5 kHz: in PARALLEL the dry and the other slot get the same delay and the same two allpasses, so the
 * block hears one signal and nothing combs. EQ and CLIP can each be switched off. The disperser runs on each side alike (mono:
 * it does not widen). MASTER (dB) sets the level of the voices' sum going in: four voices of a unison chord reach well over
 * full scale, so the synth's own setting is -12 dB, and the clipper is left to catch peaks instead of flattening everything. */
enum { FX_OFF, FX_CHORUS, FX_DELAY, FX_REVERB, FX_DISPERSER, FX_OTT, FX_N };
enum { FXR_SERIAL, FXR_PARALLEL };
enum { MOD_FX1, MOD_FX2, MOD_EQ, MOD_CLIP };
typedef struct {
    int type;
    chorus_p ch; delay_p dl; reverb_p rv; float rvmix; disperser_p dp; ott_p ot;
} fxslot_p;
typedef struct { fxslot_p fx[2]; int route, order, eq_on, clip_on; eq_p eq; clip_p clip; float master; } chain_p;   /* master: dB, the voices' sum into the chain */
typedef struct {
    int type;
    chorus_t *ch; delay_t *dl; reverb_t *rv; disperser_t *dp[2]; ott_t *ot;
} fxslot_t;
typedef struct { fxslot_t fx[2]; eq_t eq; clip_t clip; float lat[3][2][OTT_LA]; int li; bq_s ap[3][2][2];
                 filt_t pf[2]; } chain_t;      /* pf: POST FX's filter, left and right (test29) */
/* POST FX's settings this block (fx_mod's pf_mod sets them; the cutoff on its ramp: PF_dc a sample), its accent, on or not */
static filt_p PF_p;
static float PF_acc, PF_dc, PF_in = 1.0f, PF_out = 1.0f;   /* PF_in, PF_out: back to the voices' level and down again (the filters
                                                            * saturate: at MASTER's -12 dB the same filter rang otherwise, 3.6 dB louder) */
static int PF_on;
static FMX_HOT2 __attribute__((noinline)) void postf_run(chain_t *c, float *l, float *r)
{
    PF_p.cut += PF_dc;
    *l = filt_run(&c->pf[0], &PF_p, PF_acc, *l * PF_in) * PF_out;
    *r = filt_run(&c->pf[1], &PF_p, PF_acc, *r * PF_in) * PF_out;
}
#ifdef FMX_ARENA
static const fxslot_t *g_fx_slot2;                   /* the synth's second slot (set with the chain): its state from the arena's top */
#endif

static void fxslot_default(fxslot_p *p)
{
    static const chorus_p ch = {0.35f, 3.5f, 16.0f, 0.7f, 0.6f, 0.08f, 5.5f, 7000.0f, 3};                     /* the "ensemble" chorus */
    static const delay_p dl = {375.0f, 500.0f, 0.45f, 0.0f, 5500.0f, 120.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.45f};  /* the stereo delay */
    static const reverb_p rv = {3.8f, 1.4f, 28.0f, 7500.0f, 100.0f, 0.7f, 0.5f, 1.0f};                          /* the hall */
    static const disperser_p dp = {700.0f, 0.45f, 32.0f, 1.6f, 0.0f, 0.0f, 1.0f};                               /* the "zap" */
    memset(p, 0, sizeof *p);
    p->ch = ch; p->dl = dl; p->rv = rv; p->rvmix = 0.35f; p->dp = dp; ott_default(&p->ot);
}
static void chain_default(chain_p *c)
{
    fxslot_default(&c->fx[0]); fxslot_default(&c->fx[1]);
    c->route = FXR_SERIAL; c->order = 0; c->eq_on = 0; c->clip_on = 0; c->master = 0.0f;
    eq_default(&c->eq); clip_default(&c->clip);
    c->fx[0].dl.ppbal = c->fx[1].dl.ppbal = 1;
}
/* ORDER 0..23: the permutations of FX1 FX2 EQ CLIP in lexicographic order (0 is FX1 FX2 EQ CLIP, 23 is CLIP EQ FX2 FX1) */
static inline __attribute__((always_inline)) void chain_order(int idx, int out[4])
{
    int pool[4] = {MOD_FX1, MOD_FX2, MOD_EQ, MOD_CLIP}, n = 4, i, f, k;
    static const int fact[4] = {6, 2, 1, 1};
    idx = idx < 0 ? 0 : idx > 23 ? 23 : idx;
    for (i = 0; i < 4; i++) {
        f = idx / fact[i]; idx %= fact[i];
        out[i] = pool[f];
        for (k = f; k < n - 1; k++) pool[k] = pool[k + 1];
        n--;
    }
}
/* the same orders packed two bits a module (the first lowest), for the chain's sample loop: chain_order's divisions and shifts
 * were about 150 instructions a sample on the second core (test 7 bench) */
static const uint8_t CHAIN_ORD[24] = {228, 180, 216, 120, 156, 108, 225, 177, 201, 57, 141, 45, 210, 114, 198, 54, 78, 30, 147, 99, 135, 39, 75, 27};
static FMX_HOT2 int fxslot_latency(const fxslot_p *p) { return p->type == FX_OTT ? OTT_LA : 0; }

static void fxslot_new(fxslot_t *s, const fxslot_p *p)   /* a new effect in the slot: its own fresh state */
{
#ifdef FMX_ARENA
    g_fx_side = s == g_fx_slot2;
    fmx_slot_reset(g_fx_side);                       /* (the slot's old state, all of it, gone at once) */
#else
    free(s->ch); free(s->dl); free(s->rv); free(s->dp[0]); free(s->dp[1]); free(s->ot);
#endif
    memset(s, 0, sizeof *s);
    s->type = p->type;
    switch (p->type) {
    case FX_CHORUS: s->ch = FX_CALLOC(1, sizeof *s->ch); break;
    case FX_DELAY: s->dl = delay_new(); break;
    case FX_REVERB: s->rv = FX_CALLOC(1, sizeof *s->rv); break;
    case FX_DISPERSER: s->dp[0] = FX_CALLOC(1, sizeof *s->dp[0]); s->dp[1] = FX_CALLOC(1, sizeof *s->dp[1]); break;
    case FX_OTT: s->ot = FX_CALLOC(1, sizeof *s->ot); break;
    }
}
static FMX_HOT void fxslot_run(fxslot_t *s, const fxslot_p *p, float inl, float inr, float *outl, float *outr)
{
    if (s->type != p->type) FMX_FAR(fxslot_new)(s, p);
    if (g_fx_off) { *outl = inl; *outr = inr; return; }   /* (the guard's last resort: see fmx_synth.c) */
    if (!(s->ch || s->dl || s->rv || (s->dp[0] && s->dp[1]) || s->ot)) { *outl = inl; *outr = inr; return; }   /* no memory for it: dry */
    switch (p->type) {
    case FX_CHORUS: chorus_proc(s->ch, &p->ch, inl, inr, outl, outr); break;
    case FX_DELAY: delay_proc(s->dl, &p->dl, inl, inr, outl, outr); break;
    case FX_REVERB: { float wl, wr; reverb_proc(s->rv, &p->rv, inl, inr, &wl, &wr); *outl = inl + p->rvmix * wl; *outr = inr + p->rvmix * wr; } break;
    case FX_DISPERSER: {
        /* MONO (as the OTT): both sides alike for 2048 samples, the left's allpasses serve both, and the right's take the left's
         * state when they part (test 9: half the disperser's time on the voices' sum alone). ECO: the middle through the
         * allpasses, what differs between the sides dry, at any time (and the right side's state follows the left's) */
        disperser_t *a = s->dp[0], *b = s->dp[1];
        if (g_eco) { float m = 0.5f * (inl + inr), d = 0.5f * (inl - inr), y = disperser_proc(a, &p->dp, m); *outl = y + d; *outr = y - d; b->mono = 2048; break; }
        if (inl == inr) { if (b->mono < 2048) b->mono++; }
        else { if (b->mono >= 2048) { wcpy(b->z1, a->z1, sizeof a->z1); wcpy(b->z2, a->z2, sizeof a->z2); } b->mono = 0; }
        *outl = disperser_proc(a, &p->dp, inl);
        *outr = b->mono >= 2048 ? *outl : disperser_run(b, a, &p->dp, disp_n(&p->dp), inr);
    } break;
    case FX_OTT: ott_proc(s->ot, &p->ot, inl, inr, outl, outr); break;
    default: *outl = inl; *outr = inr;
    }
}

/* the effects' decaying state, flushed before it reaches the denormals (see fl_n): once a block, from fx_run */
static void chain_flush(chain_t *c)                /* (from the flash: FMX_FAR) */
{
    int k;
    for (k = 0; k < 2; k++) {
        fxslot_t *s = &c->fx[k];
        if (s->ch) fl_n(s->ch->lp, 2);
        if (s->dl) { fl_n(s->dl->lp, 2); fl_n(s->dl->hpl, 2); }
        if (s->rv) { fl_n(s->rv->lp, 8); fl_n(s->rv->lo, 8); }
        if (s->dp[0]) { fl_n(s->dp[0]->z1, DPN); fl_n(s->dp[0]->z2, DPN); }
        if (s->dp[1]) { fl_n(s->dp[1]->z1, DPN); fl_n(s->dp[1]->z2, DPN); }
        if (s->ot) { fl_n(&s->ot->s[0][0].z1, 2 * 9 * 2); fl_n(s->ot->pw, 3); fl_n(s->ot->pk, 3); fl_n(&s->ot->dl[0][0][0], 2 * 3 * OTT_LA); }
    }
    fl_n(&c->eq.s[0][0].z1, 2 * 3 * 2);
    fl_n(&c->ap[0][0][0].z1, 3 * 2 * 2 * 2);
    for (k = 0; k < 2; k++) { filt_t *f = &c->pf[k]; fl_n(f->s, 4); fl_n(&f->lps, 1); fl_n(&f->sv[0][0], 20); fl_n(&f->apx, 3); }
}
static inline FMX_HOT2 float lat_line(chain_t *c, int k, int ch, float x, int d)
{   /* a delay of d samples (0..OTT_LA) on line k; the write index moves once per sample in chain_proc */
    float y;
    if (d <= 0) return x;
    y = c->lat[k][ch][(c->li + OTT_LA - d) % OTT_LA];
    c->lat[k][ch][c->li] = x;
    return y;
}

static FMX_HOT void chain_proc(chain_t *c, const chain_p *p, float inl, float inr, float *outl, float *outr)
{
    int i, done_fx = 0, nfx = 0;
    unsigned oc = CHAIN_ORD[(unsigned)p->order < 24u ? p->order : p->order < 0 ? 0 : 23];
    float l = inl, r = inr;
    BM_START(2);
    for (i = 0; i < 4; i++, oc >>= 2) {
        int m = (int)(oc & 3u);
        if (m == MOD_EQ) { if (p->eq_on) { eq_proc(&c->eq, &p->eq, l, r, &l, &r); BM(2, BM_EQC); } }
        else if (m == MOD_CLIP) { if (p->clip_on) { clip_proc(&c->clip, &p->clip, l, r, &l, &r); BM(2, BM_EQC); } }
        else if (p->route == FXR_SERIAL) {
            int k = m == MOD_FX1 ? 0 : 1;
            fxslot_run(&c->fx[k], &p->fx[k], l, r, &l, &r); BM(2, BM_FX1 + k);
            if (++nfx == 2 && UNLIKELY(PF_on)) { postf_run(c, &l, &r); BM(2, BM_FIL); }   /* POST FX: after the second effect */
        }
        else if (!done_fx) {                          /* PARALLEL: the block, where the first FX stands */
            /* out = base + (y1 - what slot 1 was fed) + (y2 - what slot 2 was fed). With no OTT in the block, both slots and the
             * base are the plain dry. With an OTT, whose output is 1.5 ms late and whose crossovers leave two allpasses (at XLO and
             * XHI) on the dry, the other slot and the base get the dry through the same allpasses and the same delay: the whole
             * block then hears one signal, and its only trace on the dry is an even phase turn, which is not heard. */
            float y[2][2], fed[2][2], base[2], in[2] = {l, r};
            int la[2] = {fxslot_latency(&p->fx[0]), fxslot_latency(&p->fx[1])}, L = la[0] > la[1] ? la[0] : la[1], k, ch;
            int ko = p->fx[0].type == FX_OTT ? 0 : p->fx[1].type == FX_OTT ? 1 : -1;
            for (ch = 0; ch < 2; ch++) {
                float x = in[ch];
                if (ko >= 0) {
                    bq_c a1 = bq_make(2, p->fx[ko].ot.xlo, 0.70710678f), a2 = bq_make(2, p->fx[ko].ot.xhi, 0.70710678f);
                    x = bq_run(&a2, &c->ap[0][ch][1], bq_run(&a1, &c->ap[0][ch][0], x));
                }
                base[ch] = lat_line(c, 0, ch, x, L);   /* the dry as the block hears it */
            }
            for (k = 0; k < 2; k++) {
                if (p->fx[k].type == FX_OTT) {        /* an OTT takes the plain dry; what it was "fed", for the difference, is the dry as it hears it */
                    fxslot_run(&c->fx[k], &p->fx[k], l, r, &y[k][0], &y[k][1]);
                    for (ch = 0; ch < 2; ch++) {
                        bq_c a1 = bq_make(2, p->fx[k].ot.xlo, 0.70710678f), a2 = bq_make(2, p->fx[k].ot.xhi, 0.70710678f);
                        fed[k][ch] = lat_line(c, 1 + k, ch, bq_run(&a2, &c->ap[1 + k][ch][1], bq_run(&a1, &c->ap[1 + k][ch][0], in[ch])), L);
                    }
                } else {                              /* any other slot is fed the base */
                    fed[k][0] = base[0]; fed[k][1] = base[1];
                    fxslot_run(&c->fx[k], &p->fx[k], base[0], base[1], &y[k][0], &y[k][1]);
                }
            }
            l = base[0] + (y[0][0] - fed[0][0]) + (y[1][0] - fed[1][0]);
            r = base[1] + (y[0][1] - fed[0][1]) + (y[1][1] - fed[1][1]);
            done_fx = 1;
            BM(2, BM_FX1);
            if (UNLIKELY(PF_on)) { postf_run(c, &l, &r); BM(2, BM_FIL); }   /* POST FX: after the two effects' block */
        }
    }
    c->li = (c->li + 1) % OTT_LA;
    *outl = l; *outr = r;
}
static void chain_free(chain_t *c)
{
    int k;
    for (k = 0; k < 2; k++) { fxslot_t *s = &c->fx[k]; free(s->ch); free(s->dl); free(s->rv); free(s->dp[0]); free(s->dp[1]); free(s->ot); }
    free(c);
}
/* the synth, then the chain: a stereo render */
static void render_chain(patch_t *P, const chain_p *C, const ev_t *ev, int nev, float total, autom_fn au, float **L, float **R, int *n)
{
    float *x = render(P, ev, nev, total, au, n);
    chain_t *c = calloc(1, sizeof *c);
    int i;
    *L = malloc((size_t)*n * sizeof(float)); *R = malloc((size_t)*n * sizeof(float));
    float g = powf(10.0f, C->master / 20.0f);
    long over = 0;
    for (i = 0; i < *n; i++) chain_proc(c, C, g * x[i], g * x[i], &(*L)[i], &(*R)[i]);
    over = c->clip.nover;
    if (C->clip_on) printf("    (the clipper worked on %.2f %% of the samples)\n", 100.0 * (double)over / (2.0 * (double)*n));
    chain_free(c); free(x);
}

static void run_fxchain(const char *dir)
{
    chain_p C;
    int i, n, ord[4];
    /* the 24 orders */
    printf("ORDER: ");
    for (i = 0; i < 24; i++) { static const char *mn[4] = {"F1", "F2", "EQ", "CL"}; chain_order(i, ord); printf("%d=%s-%s-%s-%s%s", i, mn[ord[0]], mn[ord[1]], mn[ord[2]], mn[ord[3]], i % 6 == 5 ? "\n       " : "  "); }
    printf("\n");
    /* identities on the drums */
    {
        float *src = fx_source_drums(&n), *l = malloc((size_t)n * sizeof(float)), *r = malloc((size_t)n * sizeof(float)), *l2 = malloc((size_t)n * sizeof(float)), *r2 = malloc((size_t)n * sizeof(float));
        chain_t *c; double e, d; int k;
        chain_default(&C);
        c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &l[i], &r[i]); chain_free(c);
        printf("everything off: the output equals the input: %s\n", same(src, l, n) ? "identical" : "DIFFERENT");
        /* parallel with slot 2 off = slot 1 alone, serial */
        for (k = 0; k < 2; k++) {
            chain_default(&C); C.fx[0].type = k ? FX_OTT : FX_CHORUS;
            c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &l[i], &r[i]); chain_free(c);
            C.route = FXR_PARALLEL;
            c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &l2[i], &r2[i]); chain_free(c);
            e = d = 0; for (i = 0; i < n; i++) { e += (double)l[i] * l[i]; d += (double)(l[i] - l2[i]) * (l[i] - l2[i]); }
            printf("PARALLEL with slot 2 off equals slot 1 alone (%s): difference %.1f dB\n", k ? "OTT, 1.5 ms late" : "chorus", 10 * log10(d / e + 1e-30));
        }
        /* parallel: a chorus next to an OTT at DEPTH 0 = the OTT at DEPTH 0 then the chorus, in series (the delay and the phase matched, no comb) */
        chain_default(&C); C.fx[0].type = FX_OTT; C.fx[0].ot.depth = 0.0f; C.fx[1].type = FX_CHORUS;
        c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &l[i], &r[i]); chain_free(c);
        C.route = FXR_PARALLEL; C.fx[0].type = FX_CHORUS; C.fx[1].type = FX_OTT; C.fx[1].ot.depth = 0.0f;
        c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &l2[i], &r2[i]); chain_free(c);
        e = d = 0; for (i = 0; i < n; i++) { e += (double)l[i] * l[i]; d += (double)(l[i] - l2[i]) * (l[i] - l2[i]); }
        printf("PARALLEL chorus + OTT at DEPTH 0 = SERIAL OTT at DEPTH 0 then chorus: difference %.1f dB\n", 10 * log10(d / e + 1e-30));
        /* and the parallel block's dry: with both slots off but one an OTT at DEPTH 0, is the magnitude flat? a sine sweep */
        {
            static const float fq[6] = {50, 88, 300, 2500, 6000, 12000}; int q;
            printf("PARALLEL OTT (DEPTH 0) + OFF, gain at 50 88 300 2.5k 6k 12k Hz:");
            for (q = 0; q < 6; q++) {
                chain_t *c2 = calloc(1, sizeof *c2); double si = 0, so = 0; float lo, ro;
                chain_default(&C); C.route = FXR_PARALLEL; C.fx[0].type = FX_OTT; C.fx[0].ot.depth = 0.0f;
                for (i = 0; i < 22050; i++) { float x = (float)(0.1 * sin(6.283185307179586 * fq[q] * i / 44100.0)); chain_proc(c2, &C, x, x, &lo, &ro); if (i > 11025) { si += (double)x * x; so += (double)lo * lo; } }
                printf(" %+.2f", 10.0 * log10(so / si)); chain_free(c2);
            }
            printf(" dB\n");
        }
        /* order: EQ (+12 dB high shelf) before or after the clip (ceiling -3) */
        for (k = 0; k < 2; k++) {
            float mx = 0.0f;
            chain_default(&C); C.eq_on = 1; C.clip_on = 1; C.eq.hg = 12.0f; C.eq.hf = 3000.0f; C.clip.ceiling = -3.0f; C.clip.drive = 6.0f;
            C.order = k ? 1 : 0;                      /* 0: F1 F2 EQ CL; 1: F1 F2 CL EQ */
            c = calloc(1, sizeof *c); for (i = 0; i < n; i++) { chain_proc(c, &C, src[i], src[i], &l[i], &r[i]); mx = fmaxf(mx, fabsf(l[i])); } chain_free(c);
            printf("EQ high shelf +12 and clip at -3 dB, %s: highest sample %.3f (the ceiling is 0.708)\n", k ? "clip then EQ" : "EQ then clip", mx);
        }

        /* ping-pong: a click, the level of the echoes on each side over 4 s, without and with PPBAL */
        {
            int q;
            for (q = 0; q < 2; q++) {
                delay_t *dl = delay_new(); delay_p p = {250.0f, 250.0f, 0.58f, 1.0f, 6500.0f, 150.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, q};
                double el = 0, er = 0; float lo, ro;
                for (i = 0; i < 4 * 44100; i++) { float x = i < 200 ? (float)sin(6.283185307 * 1000.0 * i / 44100.0) : 0.0f; delay_proc(dl, &p, x, x, &lo, &ro); if (i >= 200) { el += (double)lo * lo; er += (double)ro * ro; } }
                printf("ping-pong, FB 0.58, PPBAL %s: the echoes' energy, left against right %+.1f dB\n", q ? "on " : "off", 10.0 * log10(el / er));
                free(dl);
            }
        }
        free(src); free(l); free(r); free(l2); free(r2);
    }
    /* demos: the synth through the chain, at the synth's MASTER of -12 dB */
    {
        patch_t P; float *L[4], *R[4]; ev_t e[80]; int j;
        static const float ch[4] = {45, 52, 57, 60}, bass[8] = {33, 33, 36, 33, 31, 33, 38, 36}, pl[16] = {57, 60, 64, 67, 69, 67, 64, 60, 57, 60, 64, 72, 69, 67, 64, 60};
        printf("chain demos:\n");
        /* 1: a pluck line, SERIAL: delay (ping-pong) -> reverb (plate) -> EQ (a little low cut, air) -> clip */
        memset(e, 0, sizeof e);
        for (i = 0; i < 16; i++) { e[i].t = 0.1f + 0.25f * (float)i; e[i].dur = 0.12f; e[i].freq = mtof(pl[i]); }
        patch_default(&P); P.uni = 2; P.detune = 6.0f; P.phr1 = P.phr2 = 1.0f; P.lvl1 = 0.5f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 2200.0f; P.fres = 0.25f; P.fenvmod = 0.0f; P.fdrive = 0.1f;
        P.a = 0.003f; P.d = 0.18f; P.s = 0.0f; P.r = 0.06f;
        chain_default(&C); C.master = -12.0f; C.fx[0].type = FX_DELAY; C.fx[0].dl = (delay_p){250.0f, 250.0f, 0.58f, 1.0f, 6500.0f, 150.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 1};
        C.fx[1].type = FX_REVERB; C.fx[1].rv = (reverb_p){2.2f, 0.8f, 0.0f, 11000.0f, 150.0f, 0.75f, 0.35f, 1.0f}; C.fx[1].rvmix = 0.3f;
        C.eq_on = 1; C.eq.lf = 150.0f; C.eq.lg = -4.0f; C.eq.hf = 8000.0f; C.eq.hg = 3.0f; C.clip_on = 1; C.clip.ceiling = -1.0f; C.clip.drive = 3.0f;
        render_chain(&P, &C, e, 16, 8.0f, NULL, &L[0], &R[0], &n);
        { static const char *nm[1] = {"chain_serial_delay_reverb"}; write_set(dir, nm, L, R, 1, n); }
        free(L[0]); free(R[0]);
        /* 2: chords, PARALLEL chorus + reverb (each as strong as alone), then EQ and clip */
        memset(e, 0, sizeof e);
        for (i = 0; i < 4; i++) { e[i].t = 0.05f; e[i].dur = 3.0f; e[i].freq = mtof(ch[i]); e[4 + i].t = 3.3f; e[4 + i].dur = 3.0f; e[4 + i].freq = mtof(ch[i] - 4.0f); }
        patch_default(&P); P.uni = 3; P.detune = 10.0f; P.phr1 = P.phr2 = 1.0f; P.lvl1 = 0.6f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 1800.0f; P.fres = 0.2f; P.fenvmod = 0.0f; P.fdrive = 0.1f;
        P.a = 0.2f; P.s = 1.0f; P.r = 1.0f;
        chain_default(&C); C.master = -12.0f; C.route = FXR_PARALLEL; C.fx[0].type = FX_CHORUS; C.fx[1].type = FX_REVERB; C.fx[1].rvmix = 0.4f;
        C.eq_on = 1; C.eq.mf = 400.0f; C.eq.mg = -3.0f; C.eq.mq = 1.0f; C.clip_on = 1; C.clip.ceiling = -1.0f;
        render_chain(&P, &C, e, 8, 8.4f, NULL, &L[0], &R[0], &n);
        { static const char *nm[1] = {"chain_parallel_chorus_reverb"}; write_set(dir, nm, L, R, 1, n); }
        free(L[0]); free(R[0]);
        /* 3, 4: an aggressive bass, EQ (low +6, high shelf +10 at 3 kHz) then clip (12 dB over the master), against clip then EQ: same rms */
        memset(e, 0, sizeof e);
        for (i = 0; i < 8; i++) { e[i].t = 0.75f * (float)i; e[i].dur = 0.65f; e[i].freq = mtof(bass[i]); }
        patch_default(&P); P.lvl2 = 0.7f; P.semi2 = 0.1f; P.ftype = F_SVF; P.fmode = FM_LP; P.fslope = 24; P.fcut = 1500.0f; P.fres = 0.5f; P.fenvmod = 0.0f; P.fdrive = 1.0f;
        P.dist = D_TUBE; P.drive = 3.0f; P.mix = 0.6f; P.oversample = 1; P.distpos = DP_POST; P.a = 0.003f; P.d = 0.3f; P.s = 0.8f; P.r = 0.08f;
        for (j = 0; j < 2; j++) {
            chain_default(&C); C.master = -12.0f; C.eq_on = 1; C.clip_on = 1; C.eq.lg = 6.0f; C.eq.hf = 3000.0f; C.eq.hg = 10.0f; C.clip.drive = 24.0f; C.clip.ceiling = -1.0f;   /* +24: the -12 of the master, and 12 into the clip */
            C.order = j ? 1 : 0;
            render_chain(&P, &C, e, 8, 6.2f, NULL, &L[j], &R[j], &n);
        }
        { static const char *nm[2] = {"chain_bass_eq_then_clip", "chain_bass_clip_then_eq"}; write_set(dir, nm, L, R, 2, n); }
        for (j = 0; j < 2; j++) { free(L[j]); free(R[j]); }
        /* 5: the acid line, OTT first, then the clip, then a dub delay, then EQ (the ORDER that puts them so) */
        {
            static const step_t pat[16] = {
                {33, 1, 0}, {33, 0, 0}, {45, 0, 0}, {33, 0, 0}, {36, 0, 0}, {-1, 0, 0}, {33, 1, 0}, {38, 0, 1},
                {33, 0, 0}, {45, 1, 0}, {-1, 0, 0}, {33, 0, 0}, {40, 1, 1}, {38, 0, 1}, {33, 0, 0}, {45, 1, 0}};
            int ne;
            memset(e, 0, sizeof e);
            ne = build_acid(pat, 16, 4, 60.0f / 128.0f / 4.0f, 0.55f, e);
            patch_default(&P); P.mono = 1; P.wf1 = W_SAW; P.ftype = F_303; P.fcut = 220.0f; P.fres = 0.9f; P.fenvmod = 0.6f; P.fdecay = 0.35f; P.fdrive = 1.5f; P.accamt = 0.8f; P.slide = 0.06f;
            P.dist = D_SOFT; P.drive = 2.0f; P.mix = 0.4f; P.oversample = 1; P.distpos = DP_POST; P.a = 0.003f; P.d = 0.1f; P.s = 1.0f; P.r = 0.02f;
            chain_default(&C); C.master = -12.0f; C.fx[0].type = FX_OTT; C.fx[1].type = FX_DELAY;
            C.fx[1].dl = (delay_p){351.5f, 351.5f, 0.6f, 0.35f, 2400.0f, 300.0f, 1.4f, 0.2f, 0.4f, 0.0f, 0.0f, 0.45f, 1};   /* a dotted eighth at 128 BPM */
            C.clip_on = 1; C.clip.drive = 4.0f; C.clip.ceiling = -1.0f; C.eq_on = 1; C.eq.lg = 3.0f; C.eq.hg = -3.0f;
            { int q; for (q = 0; q < 24; q++) { chain_order(q, ord); if (ord[0] == MOD_FX1 && ord[1] == MOD_CLIP && ord[2] == MOD_FX2 && ord[3] == MOD_EQ) C.order = q; } }
            render_chain(&P, &C, e, ne, 9.0f, au_acid, &L[0], &R[0], &n);
            printf("    (acid: ORDER %d = OTT, clip, delay, EQ)\n", C.order);
            { static const char *nm[1] = {"chain_acid_ott_clip_delay_eq"}; write_set(dir, nm, L, R, 1, n); }
            free(L[0]); free(R[0]);
        }
        /* 6: the drums, PARALLEL OTT + room reverb (the OTT's 1.5 ms matched), then the clip */
        {
            float *src = fx_source_drums(&n), pk = 0.0f; chain_t *c;
            for (i = 0; i < n; i++) pk = fmaxf(pk, fabsf(src[i]));
            for (i = 0; i < n; i++) src[i] *= 0.5f / pk;
            chain_default(&C); C.master = -12.0f; C.route = FXR_PARALLEL; C.fx[0].type = FX_OTT; C.fx[1].type = FX_REVERB;
            C.fx[1].rv = (reverb_p){0.9f, 0.6f, 5.0f, 5200.0f, 120.0f, 0.75f, 0.9f, 0.8f}; C.fx[1].rvmix = 0.4f;
            C.clip_on = 1; C.clip.drive = 6.0f; C.clip.ceiling = -1.0f;
            L[0] = malloc((size_t)n * sizeof(float)); R[0] = malloc((size_t)n * sizeof(float));
            c = calloc(1, sizeof *c); for (i = 0; i < n; i++) chain_proc(c, &C, src[i], src[i], &L[0][i], &R[0][i]);
            printf("    (the clipper worked on %.2f %% of the samples)\n", 100.0 * (double)c->clip.nover / (2.0 * (double)n)); chain_free(c);
            { static const char *nm[1] = {"chain_drums_parallel_ott_reverb"}; write_set(dir, nm, L, R, 1, n); }
            free(L[0]); free(R[0]); free(src);
        }
    }
}

/* The granular engine's filters: tests and demos. */
typedef void (*gautom_fn)(gran_p *, float);
static float *render_gran(const gran_p *p0, const gsample_t *smp, const float *notes, int nn, float secs, float release_at, gautom_fn au)
{
    gran_p p = *p0;
    gvoice_t vo[4];
    int N = (int)(secs * FS), i, v;
    float *y = calloc((size_t)N, sizeof(float));
    for (v = 0; v < nn; v++) gvoice_on(&vo[v], smp, &p, notes[v], 77u + (unsigned)v * 31u);
    for (i = 0; i < N; i++) {
        float o = 0.0f;
        if (au && (i & 31) == 0) au(&p, (float)i / FS);
        if (i == (int)(release_at * FS)) for (v = 0; v < nn; v++) vo[v].gate = 0;
        for (v = 0; v < nn; v++) o += gvoice_proc(&vo[v], smp, &p);
        y[i] = o;
    }
    return y;
}
static void au_gf_lp(gran_p *p, float t) { p->gf1.cut = 150.0f * exp2f(5.3f * (t < 5.0f ? t : 5.0f) / 5.0f); }
static void au_gf_scream(gran_p *p, float t) { p->gf1.cut = 400.0f * exp2f(3.0f * (0.5f - 0.5f * cosf(TWO_PI * t / 5.0f))); }
static void au_gf_formant(gran_p *p, float t) { float x = 0.5f - 0.5f * cosf(TWO_PI * t / 2.5f); p->gf1.cut = 750.0f * exp2f(-0.7f * x); p->gf2.cut = 1300.0f * exp2f(0.6f * x); }
static void au_gf_dnotch(gran_p *p, float t) { p->gf2.cut = 300.0f * exp2f(4.0f * t / 5.0f); }

static void run_gftests(const char *dir)
{
    static const gran_p clean = {0.0f, 400.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.8f, 1.0f};
    gsample_t t = {0};
    gran_p p;
    int j, k, n = 32000;
    static const float keys[6] = {45, 57, 69, 81, 93, 105};      /* 110 220 440 880 1760 3520 Hz from a 220 Hz sine at root 57 */
    (void)dir;
    t.n = n; t.root = 57.0f; t.d = malloc((size_t)n * sizeof(float));
    for (j = 0; j < n; j++) t.d[j] = sinf(TWO_PI * 220.0f * (float)j / GSR);
    for (k = 0; k < 3; k++) {
        printf("%s: level against the filters off at 110 220 440 880 1760 3520 Hz:", k == 0 ? "LP 24 dB at 500 Hz, filter 1      " : k == 1 ? "PARALLEL LP 300 + HP 3k, GBAL 0.5" : "SERIAL, GBAL 1, filter 2 HP 1 kHz");
        for (j = 0; j < 6; j++) {
            float *a, *b, note = keys[j]; double ea = 0, eb = 0; int i, N = (int)(1.0f * FS);
            p = clean; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.res = 0.0f; p.gf2.res = 0.0f;
            b = render_gran(&p, &t, &note, 1, 1.0f, 9.0f, NULL);
            if (k == 0) { p.gf1.type = F_SVF; p.gf1.cut = 500.0f; }
            if (k == 1) { p.groute = RT_PARALLEL; p.gbal = 0.5f; p.gf1.type = F_SVF; p.gf1.cut = 300.0f; p.gf2.type = F_SVF; p.gf2.mode = FM_HP; p.gf2.cut = 3000.0f; }
            if (k == 2) { p.gbal = 1.0f; p.gf1.type = F_SVF; p.gf1.cut = 100.0f; p.gf2.type = F_SVF; p.gf2.mode = FM_HP; p.gf2.cut = 1000.0f; }   /* filter 1 (LP 100) must be skipped */
            a = render_gran(&p, &t, &note, 1, 1.0f, 9.0f, NULL);
            for (i = N / 2; i < N; i++) { ea += (double)a[i] * a[i]; eb += (double)b[i] * b[i]; }
            printf(" %+6.1f", 10.0 * log10(ea / eb + 1e-20));
            free(a); free(b);
        }
        printf(" dB\n");
    }
    {   /* serial, everything to filter 2: identical to filter 2 alone */
        float note = 69.0f, *a, *b;
        p = clean; gfilt_default(&p.gf1); gfilt_default(&p.gf2);
        p.gf2.type = F_SVF; p.gf2.mode = FM_BP; p.gf2.cut = 600.0f;
        b = render_gran(&p, &t, &note, 1, 0.5f, 9.0f, NULL);
        p.gbal = 1.0f; p.gf1.type = F_SVF; p.gf1.mode = FM_LP; p.gf1.cut = 100.0f;
        a = render_gran(&p, &t, &note, 1, 0.5f, 9.0f, NULL);
        printf("SERIAL, all to filter 2: equals filter 2 alone: %s\n", same(a, b, (int)(0.5f * FS)) ? "identical" : "DIFFERENT");
        free(a); free(b);
    }
    {   /* the scream at full resonance and drive on the synthetic pad: finite, bounded */
        gsample_t pad = gsample_pad(); static const float ch[4] = {52, 57, 60, 64}; float *a, mx = 0.0f; int i, bad = 0, N = (int)(3.0f * FS);
        static const gran_p glitch = {0.0f, 40.0f, 2.0f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 0.2f, 1.0f};
        p = glitch; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.type = F_SVF; p.gf1.mode = FM_SCREAM; p.gf1.res = 1.0f; p.gf1.drive = 6.0f; p.gf1.cut = 2000.0f;
        a = render_gran(&p, &pad, ch, 4, 3.0f, 2.0f, au_gf_scream);
        for (i = 0; i < N; i++) { if (!isfinite(a[i])) bad++; mx = fmaxf(mx, fabsf(a[i])); }
        printf("scream, RES 1, drive 6, glitch grains, 4 voices: non-finite %d, max |y| %.2f\n", bad, mx);
        free(a); free(pad.d);
    }
    free(t.d);
}

static void run_gfdemos(const char *dir)
{
    /* pos size overlap spray jitter scan pitchr rev shape att rel gain */
    static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
    static const gran_p pads = {0.05f, 200.0f, 8.0f, 20.0f, 0.2f, 0.35f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
    static const gran_p tex = {0.3f, 90.0f, 4.0f, 120.0f, 0.5f, 0.1f, 15.0f, 0.1f, 0.2f, 0.1f, 0.6f, 1.0f};
    static const gran_p glit = {0.0f, 40.0f, 2.0f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 0.2f, 1.0f};
    static const float chord[4] = {52.0f, 57.0f, 60.0f, 64.0f};
    gsample_t smp = gsample_load("sample32.wav", 55.0f, 0.35f);
    gran_p p;
    float *L[5], *R[5];
    int k, i, N = (int)(5.5f * FS);
    if (!smp.d) { smp = gsample_pad(); printf("(no sample32.wav: the synthetic vowel pad)\n"); }
    for (k = 0; k < 5; k++) {
        switch (k) {
        case 0: p = padf; gfilt_default(&p.gf1); gfilt_default(&p.gf2); break;                                       /* dry */
        case 1: p = padf; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.type = F_SVF; p.gf1.res = 0.65f; break;  /* LP 24 swept up */
        case 2: p = tex; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.type = F_SVF; p.gf1.mode = FM_SCREAM; p.gf1.res = 0.8f; p.gf1.drive = 2.0f; p.gf1.ratio = 0.42f; break;
        case 3: p = pads; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.groute = RT_PARALLEL; p.gbal = 0.5f;
                p.gf1.type = F_SVF; p.gf1.mode = FM_BP; p.gf1.slope = 12; p.gf1.width = 0.5f; p.gf1.res = 0.6f;
                p.gf2 = p.gf1; break;                                                                                 /* two formants */
        default: p = glit; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.type = F_SVF; p.gf1.mode = FM_HP; p.gf1.slope = 12; p.gf1.cut = 200.0f; p.gf1.res = 0.3f;
                p.gf2.type = F_SVF; p.gf2.mode = FM_DNOTCH; p.gf2.width = 1.0f; p.gf2.spread = 2.0f; p.gf2.res = 0.4f; break;  /* HP then a moving double notch */
        }
        R[k] = render_gran(&p, &smp, chord, 4, 5.5f, 4.0f, k == 1 ? au_gf_lp : k == 2 ? au_gf_scream : k == 3 ? au_gf_formant : k == 4 ? au_gf_dnotch : NULL);
        L[k] = malloc((size_t)N * sizeof(float));
        for (i = 0; i < N; i++) L[k][i] = R[k][i];
    }
    { static const char *nm[5] = {"gran_f_dry", "gran_f_lp_sweep", "gran_f_scream_texture", "gran_f_parallel_formants", "gran_f_glitch_hp_dnotch"}; write_set(dir, nm, L, R, 5, N); }
    for (k = 0; k < 5; k++) { free(L[k]); free(R[k]); }
    free(smp.d);
}

/* The granular engine's distortion: the three places, every type for stability, and demos. */
static void run_gdtests(const char *dir)
{
    static const gran_p clean = {0.0f, 400.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 0.8f, 1.0f};
    gsample_t t = {0}, pad;
    gran_p p;
    int j, k, n = 32000, i;
    static const char *pn[3] = {"PRE", "POST", "MID"};
    (void)dir;
    t.n = n; t.root = 57.0f; t.d = malloc((size_t)n * sizeof(float));
    for (j = 0; j < n; j++) t.d[j] = sinf(TWO_PI * 220.0f * (float)j / GSR);
    /* a 110 Hz sine (key 45) through a hard clip, drive 8, and a 24 dB low-pass at 300 Hz in filter 1 (filter 2 off): odd harmonics */
    for (k = 0; k < 3; k++) {
        float note = 45.0f, *a; double e = 0, eh = 0; int N = (int)FS, h;
        p = clean; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf1.type = F_SVF; p.gf1.cut = 300.0f; p.gf1.res = 0.0f; p.gf1.drive = 0.1f;
        p.gdist = D_HARD; p.gdrive = 8.0f; p.gmix = 1.0f; p.goversample = 1; p.gdistpos = k == 0 ? DP_PRE : k == 1 ? DP_POST : DP_MID;
        a = render_gran(&p, &t, &note, 1, 1.0f, 9.0f, NULL);
        for (i = N / 2; i < N; i++) e += (double)a[i] * a[i];
        for (h = 3; h <= 15; h += 2) { double am = line_amp(a, N / 2, N / 2, 110.0 * h); eh += 0.5 * am * am; }
        printf("grain sine 110 Hz, hard clip at %s, LP 300 Hz: odd harmonics 3 to 15 are %.1f dB of the output\n", pn[k], 10.0 * log10(eh / (e / (N / 2)) + 1e-20));
        free(a);
    }
    /* all eight types, drive 30, at each place, on glitch grains of the pad, 4 voices, the scream in filter 2 */
    {
        static const gran_p glitch = {0.0f, 40.0f, 2.0f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 0.2f, 1.0f};
        static const float ch[4] = {52, 57, 60, 64};
        int d, q, bad = 0; float mx = 0.0f;
        pad = gsample_pad();
        for (d = D_SOFT; d <= D_CHEB; d++)
            for (q = 0; q < 3; q++) {
                float *a; int N = (int)(1.0f * FS);
                p = glitch; gfilt_default(&p.gf1); gfilt_default(&p.gf2); p.gf2.type = F_SVF; p.gf2.mode = FM_SCREAM; p.gf2.res = 0.9f; p.gf2.cut = 1500.0f; p.gbal = 0.5f; p.groute = q & 1;
                p.gdist = d; p.gdrive = 30.0f; p.gmix = 1.0f; p.gdchar = 0.7f; p.goversample = 1; p.gdistpos = q;
                a = render_gran(&p, &pad, ch, 4, 1.0f, 0.7f, NULL);
                for (i = 0; i < N; i++) { if (!isfinite(a[i])) bad++; mx = fmaxf(mx, fabsf(a[i])); }
                free(a);
            }
        printf("8 types x 3 places, drive 30, 4 voices of glitch grains: non-finite %d, max |y| %.2f\n", bad, mx);
        free(pad.d);
    }
    free(t.d);
}

static void au_gd_fold(gran_p *p, float t) { p->gdrive = 1.0f + 7.0f * (t < 4.0f ? t / 4.0f : 1.0f); }
static void run_gddemos(const char *dir)
{
    static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
    static const gran_p tex = {0.3f, 90.0f, 4.0f, 120.0f, 0.5f, 0.1f, 15.0f, 0.1f, 0.2f, 0.1f, 0.6f, 1.0f};
    static const gran_p glit = {0.0f, 40.0f, 2.0f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 0.2f, 1.0f};
    static const float chord[4] = {52.0f, 57.0f, 60.0f, 64.0f}, low[4] = {40.0f, 45.0f, 48.0f, 52.0f};
    gsample_t smp = gsample_load("sample32.wav", 55.0f, 0.35f);
    gran_p p;
    float *L[5], *R[5];
    int k, i, N = (int)(5.5f * FS);
    if (!smp.d) { smp = gsample_pad(); printf("(no sample32.wav: the synthetic vowel pad)\n"); }
    for (k = 0; k < 5; k++) {
        const float *nts = chord;
        switch (k) {
        case 0: p = padf; gfilt_default(&p.gf1); gfilt_default(&p.gf2); break;                                                   /* dry */
        case 1: p = padf; gfilt_default(&p.gf1); gfilt_default(&p.gf2); nts = low;                                               /* tube into a low-pass: a warm, dense drone */
                p.gdist = D_TUBE; p.gdrive = 8.0f; p.gmix = 1.0f; p.gdchar = 0.4f; p.goversample = 1; p.gdistpos = DP_PRE;
                p.gf1.type = F_SVF; p.gf1.cut = 1800.0f; p.gf1.res = 0.3f; break;
        case 2: p = padf; gfilt_default(&p.gf1); gfilt_default(&p.gf2);                                                          /* fold at the output, the drive rising */
                p.gdist = D_FOLD; p.gmix = 1.0f; p.goversample = 1; p.gdistpos = DP_POST;
                p.gf1.type = F_SVF; p.gf1.cut = 2500.0f; p.gf1.res = 0.2f; break;
        case 3: p = glit; gfilt_default(&p.gf1); gfilt_default(&p.gf2);                                                          /* crushed glitch grains */
                p.gdist = D_CRUSH; p.gdrive = 6.0f; p.gmix = 1.0f; p.gdchar = 0.35f; p.gdistpos = DP_POST;
                p.gf1.type = F_SVF; p.gf1.mode = FM_HP; p.gf1.slope = 12; p.gf1.cut = 150.0f; p.gf1.res = 0.2f; break;
        default: p = tex; gfilt_default(&p.gf1); gfilt_default(&p.gf2); nts = low;                                               /* fuzz between a band-pass and the scream, in series */
                p.gdist = D_FUZZ; p.gdrive = 8.0f; p.gmix = 1.0f; p.gdchar = 0.6f; p.goversample = 1; p.gdistpos = DP_MID;
                p.gf1.type = F_SVF; p.gf1.mode = FM_BP; p.gf1.slope = 12; p.gf1.width = 1.5f; p.gf1.cut = 600.0f; p.gf1.res = 0.4f;
                p.gf2.type = F_SVF; p.gf2.mode = FM_SCREAM; p.gf2.cut = 1200.0f; p.gf2.res = 0.7f; p.gf2.drive = 1.0f; break;
        }
        R[k] = render_gran(&p, &smp, nts, 4, 5.5f, 4.0f, k == 2 ? au_gd_fold : NULL);
        L[k] = malloc((size_t)N * sizeof(float));
        for (i = 0; i < N; i++) L[k][i] = R[k][i];
    }
    { static const char *nm[5] = {"gran_d_dry", "gran_d_tube_lp_drone", "gran_d_fold_rising", "gran_d_crush_glitch", "gran_d_fuzz_between_bp_scream"}; write_set(dir, nm, L, R, 5, N); }
    for (k = 0; k < 5; k++) { free(L[k]); free(R[k]); }
    free(smp.d);
}

/* The scream's RING on sparse glitch grains: the gaps and the release, at 0, 0.35 (the standard), 0.7 (as first made) and 1 (a howl). */
static void run_ringdemos(const char *dir)
{
    static const gran_p glit = {0.0f, 40.0f, 1.5f, 350.0f, 0.8f, 0.5f, 30.0f, 0.3f, 0.7f, 0.01f, 1.5f, 1.0f};
    static const float chord[4] = {52.0f, 57.0f, 60.0f, 64.0f};
    static const float rings[4] = {0.0f, 0.35f, 0.7f, 1.0f};
    gsample_t smp = gsample_load("sample32.wav", 55.0f, 0.35f);
    gran_p p;
    float *L[5], *R[5];
    int k, i, N = (int)(5.5f * FS);
    if (!smp.d) { smp = gsample_pad(); printf("(no sample32.wav: the synthetic vowel pad)\n"); }
    for (k = 0; k < 5; k++) {
        p = glit; gfilt_default(&p.gf1); gfilt_default(&p.gf2);
        if (k > 0) { p.gf1.type = F_SVF; p.gf1.mode = FM_SCREAM; p.gf1.cut = 1200.0f; p.gf1.res = 0.8f; p.gf1.drive = 2.0f; p.gf1.ring = rings[k - 1]; }
        R[k] = render_gran(&p, &smp, chord, 4, 5.5f, 3.0f, NULL);
        L[k] = malloc((size_t)N * sizeof(float));
        for (i = 0; i < N; i++) L[k][i] = R[k][i];
    }
    { static const char *nm[5] = {"scream_ring_nofilter", "scream_ring_0", "scream_ring_035", "scream_ring_070", "scream_ring_100"}; write_set(dir, nm, L, R, 5, N); }
    for (k = 0; k < 5; k++) { free(L[k]); free(R[k]); }
    free(smp.d);
}

int main(int argc, char **argv)
{
    const char *cmd = argc > 1 ? argv[1] : "demos", *dir = argc > 2 ? argv[2] : ".";
    os_init();
    if (!strcmp(cmd, "tests")) run_tests(dir);
    else if (!strcmp(cmd, "xtests")) run_xtests(dir);
    else if (!strcmp(cmd, "mtests")) run_mtests(dir);
    else if (!strcmp(cmd, "etests")) run_etests(dir);
    else if (!strcmp(cmd, "ltests")) run_ltests(dir);
    else if (!strcmp(cmd, "chtests")) run_chtests(dir);
    else if (!strcmp(cmd, "rotests")) run_rotests(dir);
    else if (!strcmp(cmd, "mxtests")) run_mxtests(dir);
    else if (!strcmp(cmd, "agetests")) run_agetests(dir);
    else if (!strcmp(cmd, "agedemos")) run_agedemos(dir);
    else if (!strcmp(cmd, "keeptests")) run_keeptests(dir);
    else if (!strcmp(cmd, "tapetests")) run_tapetests(dir);
    else if (!strcmp(cmd, "keepdemos")) run_keepdemos(dir);
    else if (!strcmp(cmd, "glidetests")) run_glidetests(dir);
    else if (!strcmp(cmd, "phasetests")) run_phasetests(dir);
    else if (!strcmp(cmd, "phasedemos")) run_phasedemos(dir);
    else if (!strcmp(cmd, "glidedemos")) run_glidedemos(dir);
    else if (!strcmp(cmd, "mxdemos")) run_mxdemos(dir);
    else if (!strcmp(cmd, "rodemos")) run_rodemos(dir);
    else if (!strcmp(cmd, "edemos")) run_edemos(dir);
    else if (!strcmp(cmd, "ldemos")) run_ldemos(dir);
    else if (!strcmp(cmd, "mdemos")) run_mdemos(dir);
    else if (!strcmp(cmd, "rdemos")) run_rdemos(dir);
    else if (!strcmp(cmd, "ftests")) run_ftests(dir);
    else if (!strcmp(cmd, "rtests")) run_rtests(dir);
    else if (!strcmp(cmd, "stests")) run_stests(dir);
    else if (!strcmp(cmd, "sctests")) run_sctests(dir);
    else if (!strcmp(cmd, "ctests")) run_ctests(dir);
    else if (!strcmp(cmd, "dtests")) { run_dtests(dir); run_ftests2(); }
    else if (!strcmp(cmd, "fxchorus")) run_fxchorus(dir);
    else if (!strcmp(cmd, "fxdelay")) run_fxdelay(dir);
    else if (!strcmp(cmd, "fxreverb")) run_fxreverb(dir);
    else if (!strcmp(cmd, "fxdisperser")) run_fxdisperser(dir);
    else if (!strcmp(cmd, "gran")) run_gran(dir);
    else if (!strcmp(cmd, "gftests")) run_gftests(dir);
    else if (!strcmp(cmd, "gfdemos")) run_gfdemos(dir);
    else if (!strcmp(cmd, "gdtests")) run_gdtests(dir);
    else if (!strcmp(cmd, "gddemos")) run_gddemos(dir);
    else if (!strcmp(cmd, "ringdemos")) run_ringdemos(dir);
    else if (!strcmp(cmd, "fxott")) run_fxott(dir);
    else if (!strcmp(cmd, "fxeqclip")) run_fxeqclip(dir);
    else if (!strcmp(cmd, "fxchain")) run_fxchain(dir);
    else if (!strcmp(cmd, "ottthd")) ott_thd();
    else if (!strcmp(cmd, "ottimd")) ott_imd();
    else run_demos(dir);
    return 0;
}
