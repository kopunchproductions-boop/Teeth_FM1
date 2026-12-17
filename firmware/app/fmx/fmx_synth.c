/* SPDX-License-Identifier: GPL-3.0-only */
/* The synth in real time: the PC prototype's DSP (proto.c, included as it is, its tests and main left unused),
 * driven by notes instead of a list of events. Four voices (or one in MONO), the global chaos oscillator (AGE),
 * the tape, then the effects chain, stereo out.
 *
 * Note handling follows proto.c's render(): POLY steals the oldest voice, MONO keeps a stack of held notes (the
 * last one wins, letting it go returns to the latest still held), LEGATO and GLIDE as there. */
#define main static fmx_proto_main          /* (the prototype's command line: not used here, so it and its tests are not compiled in) */
#include "proto.c"
#undef main
#include "fmx_samples.h"

#ifdef FMX_FM1
#define FMX_DT (1.0f / FS)
#else
#define FMX_DT (1.0 / FS)
#endif
#ifdef FMX_BENCH
static uint32_t bn_voice, bn_chain, bn_frames, bn_voice_s, bn_chain_s, bn_frames_s, bn_resets, bn_notes;
static uint32_t bn_ms[BM_N], bn_ns[BM_N], bn_ctr;               /* the modules' time (proto.c: bn_m), on one sample in 17, over the last second; bn_ns: how many times each was measured */
/* one sample in 17, each core counting its own: not 16, which is the control rate's period (the filters' coefficients, the
 * oscillators' tunings, every 16 samples) and ECO's (4): test 9 measured the same phase of it each time, the costly sample
 * or the cheap one, and a module could read more than the whole core */
static int bn_cd[3];
#define BN_S(c, i) ((void)(i), bn_s[c] = --bn_cd[c] < 0 ? (bn_cd[c] = 16, 1) : 0)
#else
#define BN_S(c, i) ((void)0)
#endif
static patch_t P;                           /* the sound being played */
static chain_p C;                           /* the effects chain */
static chain_t *CH;
static int pf_key = -1;                              /* POST FX: the filter's type, mode and slot it was set up for (pf_mod) */
static unsigned pf_age;                              /* (the newest note it followed) */
static voice_t VS[NV];
/* THE GUARD: the render may not take the whole processor, or the screen and the watchdog wait (the FM-1 then hangs,
 * then restarts). Each render is timed; when its recent average passes 88 % (or one render 98 %) and more than one voice
 * sounds, the voices are cut to one fewer (the oldest of the busier core ends with a 2 ms fade), and a new note then takes
 * the oldest voice instead of a free one; under 75 %, one more voice is allowed every quarter second. One voice is never
 * cut. */
static int g_vlim = NV;                     /* the voices allowed now (0: the last step, a single voice too heavy for the processor) */
static int g_eco_g;                         /* the guard's ECO, when one voice and no effects are still too much */
static int g_settle;                        /* samples before the guard takes another step */
static int g_backoff;                       /* the guard's overloads since the sound was loaded (8 at most): the room it waits for grows */
static float g_load, g_lavg;                /* the last render's share of its time, and its recent average */
static float g_lprev;                       /* the render's before it */
static uint32_t g_since_on = 0xffffffu;     /* samples since the last note started (its set-up and attack cost more for a while) */
static uint32_t g_calm;                     /* samples rendered under 60 % since the last cut */
static uint32_t g_over;                     /* samples of a lasting overload, notes starting or not (the sequencer, the arpeggiator) */
static unsigned v_age;
static float v_lastf;
static tape_t TP;
static gsample_t SMPS[FMX_NSMP];                     /* the granular samples: 16-bit tables in the firmware (fmx_samples.h) */
#define smp_voice SMPS[0]
#define smp_pad SMPS[FMX_NSMP > 1 ? 1 : 0]                  /* (test27: the PAD sample is gone; GRAN DRONE takes the second, PIANO) */
static int smp_index(const gsample_t *g) { int k = (int)(g - SMPS); return k >= 0 && k < FMX_NSMP ? k : 0; }
static int held[32], nheld;                 /* the notes held, oldest first (MONO goes back to them; POLY gives them a voice again) */
static float heldv[32];                     /* (their velocities) */
static float fx_peak, fx_load;              /* the output's peak (for the meter), and a mark of activity */

static inline __attribute__((always_inline)) int voice_note(const voice_t *v) { return v->evid; }

static void synth_all_off_r(void)                  /* (from the flash: FMX_FAR; seldom) */
{
    int k;
    for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].stage != 3) voice_release(&VS[k]);
    nheld = 0;
}
/* THE UI AND THE AUDIO. On the FM-1 the audio interrupt breaks into the UI's loop at any moment, and the second core
 * works on the voices during it: so the UI never touches a voice. Its notes go through a queue that the render empties
 * at the start of each block (EV_*), the keys are read by the render itself (rv_render), and what rebuilds the whole sound
 * (a preset, the engine) is done under a HOLD: the render stops (silence) until the UI is done. */
enum { EV_ON, EV_OFF, EV_ALLOFF };
typedef struct { unsigned char type, note, acc, slide; float vel; } nev_t;
static nev_t evq[64];
static volatile unsigned evw, evr;               /* written by the UI, read by the render */
static volatile int g_hold, g_held, g_rendering;  /* the hold: asked (UI), granted (render); the render has run at all */
static void ev_push(int type, int note, float vel, int acc, int slide)
{
    nev_t *e = &evq[evw & 63u];
    if (evw - evr >= 64u) return;                 /* (full: the note is lost rather than the queue) */
    e->type = (unsigned char)type; e->note = (unsigned char)note; e->acc = (unsigned char)acc; e->slide = (unsigned char)slide; e->vel = vel;
    evw = evw + 1u;
}
static void synth_all_off(void) { ev_push(EV_ALLOFF, 0, 0.0f, 0, 0); }
static void synth_all_off_now(void) { FMX_FAR(synth_all_off_r)(); }

static void synth_hard_reset_do(void)       /* a new sound: everything starts clean (with the render stopped, or from it) */
{
#ifdef FMX_BENCH
    bn_resets++;
#endif
    int k;
    memset(VS, 0, sizeof VS);
    for (k = 0; k < NV; k++) VS[k].core = k & 1;      /* the voices alternate between the cores (a free voice is taken lowest first) */
#ifndef FMX_ARENA                                     /* (on the FM-1 the states are the slots' own: fmx_heap_release below) */
    for (k = 0; k < 2; k++) { fxslot_t *s = &CH->fx[k]; free(s->ch); free(s->dl); free(s->rv); free(s->dp[0]); free(s->dp[1]); free(s->ot); }
#endif
    memset(CH, 0, sizeof *CH);
    pf_key = -1; PF_on = 0;
#ifdef FMX_ARENA
    fmx_heap_release();                                /* (every effect's state is free: the arena whole again, see fmx_libc.c) */
#endif
    memset(&TP, 0, sizeof TP); TP.rs = 0x1234567u;
    FMX_FAR(chaos_reset)(&g_ch, &P);
    nheld = 0; v_lastf = 0.0f;
    g_vlim = NV; g_grmax = GRN; g_lavg = 0.0f; g_calm = 0;   /* a new sound starts with every voice (and grain) allowed: the limit was the last sound's */
    g_dos_off = 0; g_osc_cap = 8; g_uni_cap = NU; g_backoff = 0; g_settle = 0;
    g_clip_cap = 4; g_disp_cap = DPN; g_fx_off = 0; g_eco_g = 0;
}

static FMX_HOT2 void held_remove(int note)
{
    int i, j;
    for (i = 0; i < nheld; i++) if (held[i] == note) { for (j = i; j + 1 < nheld; j++) { held[j] = held[j + 1]; heldv[j] = heldv[j + 1]; } nheld--; i--; }
}

/* a note: velocity 0..1, accent 0/1, slide (a pattern's own glide, mono) */
/* THE CORES' SHARE: a new voice goes to the core with less work, by what was measured: the effects' cost (on the second
 * core) and a voice's, both smoothed over the blocks (plat_par_cycles; with no clock, the effects count as one voice) */
static float g_cfx = 0.0f, g_cvo = 0.0f;           /* cycles a sample: the effects; one sounding voice */
static int core_pick(int skip)
{
    int k;
    float n0 = 0.0f, n1 = 0.0f, u = 1.0f;
    for (k = 0; k < NV; k++) if (k != skip && VS[k].stage) { if (VS[k].core) n1 += 1.0f; else n0 += 1.0f; }
    if (FGT0(g_cvo)) { u = g_cfx / g_cvo; if (u > (float)NV) u = (float)NV; }
    return n1 + u < n0 ? 1 : 0;
}
static FMX_HOT2 void synth_note_on_r(int note, float vel, int accent, int slide)
{
    if (!g_vlim) return;                          /* (the guard's last step: no voice at all for now, see synth_render) */
#ifdef FMX_BENCH
    bn_notes++;
#endif
    g_since_on = 0;
    float f = mtof((float)note), na = accent ? P.accamt : 0.0f;
    int k;
    if (P.mono) {
        voice_t *m = &VS[0];
        float from = m->f;
        held_remove(note);
        if (nheld < 32) { heldv[nheld] = vel; held[nheld++] = note; }
        if (m->e1.gate && (P.legato || slide)) {              /* a held note: glide into the new one, nothing restarts */
            voice_glide(m, &P, from, f, slide ? P.slide : P.glide);
            m->acc = na;
        } else {
            if (m->age == 0 || m->stage == 0) { voice_on(m, &P, f, na); m->age = ++v_age; }
            else { voice_retrig(m, &P, f, na); if (FGT0(P.glide)) voice_glide(m, &P, from, f, P.glide); }
            m->vel = vel;
        }
        m->evid = note;
    } else {
        int pick = -1;
        unsigned oldest = 0xffffffffu;
        int on = 0;
        held_remove(note);
        if (nheld < 32) { heldv[nheld] = vel; held[nheld++] = note; }
        for (k = 0; k < NV; k++) on += VS[k].stage != 0;
        if (on < g_vlim) for (k = 0; k < NV; k++) if (VS[k].stage == 0) { pick = k; break; }   /* a free voice (its core is chosen below) */
        /* no free voice: one in its release (the quietest by its envelope), else the oldest held */
        if (pick < 0) { float lo = 2.0f; for (k = 0; k < NV; k++) if (VS[k].stage == 3 && VS[k].env < lo) { lo = VS[k].env; pick = k; } }
        if (pick < 0) for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].age < oldest) { oldest = VS[k].age; pick = k; }
        if (pick < 0) pick = 0;
        VS[pick].core = core_pick(pick);
        voice_on(&VS[pick], &P, f, na);
        VS[pick].vel = vel; VS[pick].evid = note; VS[pick].age = ++v_age;
        if (FGT0(P.glide) && FGT0(v_lastf)) voice_glide(&VS[pick], &P, v_lastf, f, P.glide);
    }
    v_lastf = f;
}
static void synth_note_on(int note, float vel, int accent, int slide) { ev_push(EV_ON, note, vel, accent, slide); }   /* (from the UI: queued) */
static void synth_note_on_now(int note, float vel, int accent, int slide) { FMX_FAR(synth_note_on_r)(note, vel, accent, slide); }   /* (from the render: at once) */

/* A key still held whose voice was taken (more keys than voices, or fewer voices allowed by the guard) gets one again when a
 * key is let go, the latest such key first: the voice just let go, or a free one (test 6: three keys on FM GROWL, two
 * sounding, and letting one of those go left one). (From the flash: FMX_FAR.) */
static void note_return(void)
{
    int k;
    for (k = nheld - 1; k >= 0; k--) {
        int j, has = 0;
        for (j = 0; j < NV; j++) if (VS[j].stage && VS[j].stage != 3 && voice_note(&VS[j]) == held[k]) { has = 1; break; }
        if (!has) { FMX_FAR(synth_note_on_r)(held[k], heldv[k], 0, 0); break; }
    }
}
static FMX_HOT2 void synth_note_off_r(int note)
{
    int k;
    if (P.mono) {
        voice_t *m = &VS[0];
        held_remove(note);
        if (voice_note(m) != note || m->stage == 0) return;
        if (nheld == 0) voice_release(m);
        else {                                                /* back to the latest note still held */
            int back = held[nheld - 1];
            float from = m->f, f = mtof((float)back);
            if (!P.legato) voice_retrig(m, &P, f, 0.0f);
            voice_glide(m, &P, from, f, P.glide);
            m->evid = back;
        }
        return;
    }
    held_remove(note);
    for (k = 0; k < NV; k++)
        if (VS[k].stage && VS[k].stage != 3 && voice_note(&VS[k]) == note) voice_release(&VS[k]);
    if (nheld > 0) FMX_FAR(note_return)();
}
static void synth_note_off(int note) { ev_push(EV_OFF, note, 0.0f, 0, 0); }
static void synth_note_off_now(int note) { FMX_FAR(synth_note_off_r)(note); }
static int hold_depth;
static void audio_hold(int on);
static void synth_hard_reset(void) { audio_hold(1); synth_hard_reset_do(); audio_hold(0); }   /* (from the UI) */
static void audio_hold(int on)                    /* (UI) on: wait until the render has stopped; off: let it go on */
{
#if defined(FMX_FM1) && !defined(FMX_ONE_THREAD)
    if (on) {
        if (hold_depth++ == 0 && g_rendering) {
            uint32_t t = plat_ms(), n = 0;
            g_held = 0; g_hold = 1;
            while (!g_held && (uint32_t)(plat_ms() - t) < 100u && ++n < 50000000u) ;   /* (a render comes within 12 ms) */
        }
    } else if (hold_depth > 0 && --hold_depth == 0) g_hold = 0;
#else
    (void)on;                                     /* (one thread: nothing runs beside the UI) */
#endif
}

static int synth_voices_on(void)
{
    int k, n = 0;
    for (k = 0; k < NV; k++) n += VS[k].stage != 0;
    return n;
}

/* the voice sample (16-bit, in flash on the FM-1) as the floats the engine reads, with the prototype's
 * loader's treatment: normalised to 0.8 and faded in and out over 50 ms, so the loop point is silent */
static void synth_init(void)
{
    os_init();
    {
        int k;
        for (k = 0; k < FMX_NSMP; k++) { SMPS[k].pcm = FMX_SMP[k].pcm; SMPS[k].n = FMX_SMP[k].n; SMPS[k].root = FMX_SMP[k].root; SMPS[k].sr = FMX_SMP[k].sr; }
    }
    CH = calloc(1, sizeof *CH);
#ifdef FMX_ARENA
    fmx_heap_mark();                                   /* (the chain stays; above it, the effects' states come and go) */
    g_fx_slot2 = &CH->fx[1];
#endif
    { int k; for (k = 0; k < NV; k++) VS[k].core = k & 1; }
    patch_default(&P);
    chain_default(&C);
    C.master = -12.0f;                                    /* the synth's own level into the chain (proto.c: four unison voices go well over) */
    P.gsmp = &smp_voice;
    synth_hard_reset();
}

/* frames of stereo audio, as Ravel's platform takes it: 24-bit in int32 */
/* bench builds (FMX_BENCH): the processor's cycles spent on the voices (with the chaos and the tape) and on the
 * effects chain, averaged, for the screen (fmx_ui.c) */
#ifdef FMX_BENCH
#define BN_NOW() FMX_FAR(plat_cycles)()
#else
#define BN_NOW() 0u
#endif

/* frames of stereo audio, as Ravel's platform takes it: 24-bit in int32. In two passes, 64 frames at a time:
 * the voices into a buffer, then the effects chain over it (the same samples as one pass: nothing comes back
 * from the chain to the voices), so each part's code stays in the cache while it runs */
/* THE TWO CORES: the voices alternate between them (VS[0], VS[2] here, VS[1], VS[3] on the second core). A block of up to
 * 64 samples: first, here, what every voice reads and must find the same on both cores (the chaos oscillator's values for
 * each sample, the matrix list, the LFOs' point order, AGE's depths); then the second core is handed its voices and this
 * one runs its own at the same time; it waits for the other, adds the two, and runs the tape and the effects alone.
 * Without a second core (the emulator in the browser, a unit where it fails) this core runs both halves, one after the
 * other: the same samples either way. */
static float ch_v[64][4];                   /* the chaos's cx, cy, cz and the LFO speed hold, sample by sample */
static float vmix[2][64];                   /* each core's voices, summed */
static int vblk_n;
static int g_cores2;                        /* the second core is on */
static volatile int g_core_lost;            /* it failed during play (and is held until power-off): 1 for the UI to say so */
/* THE EFFECTS, one block late, on the second core: the voices' sum goes into a ring (fx_in) and the effects take it 64
 * samples (1.45 ms) later, so the second core works on the block before while both cores make this one. The same delay
 * on one core, so the sound does not depend on it. */
#define FXD 64
static float fx_in[128];
static int fx_w;                            /* where this block's voices go in the ring */
static int32_t *fx_out;                     /* where the effects write (the block's output) */
static float fx_pk;                         /* the effects' peak this block */
static volatile int fx_bad;                 /* the chain made a NaN: the sound is reset after the block */
#ifdef FMX_BENCH
static uint32_t bn_c1;                      /* the second core's work this block */
#endif
#ifdef FMX_BENCH
/* THE PROCESSOR'S OWN COSTS, a fourth time (bench: once at the start, the least of 8 tries; the bench page's fifth screen).
 * test14 (K() after each step, four steps a turn, the empty loop taken off) measured: a turn of a loop 8 cycles, an addition
 * or a multiplication 2, fmin 1, a pick by a float or an integer compare 2.8, an int to float and back 2. Here what is left
 * to know: LOOP again (the reference, cycles a turn), then in tenths of a cycle a step: ADD (as test14, to compare), CALL (a
 * call to an empty function and its return), a load whose address is the load before's (the time until its value can be
 * used) from each memory the voices read: LD POOL (the voices' and the patch's state), LD RAM (the main RAM), LD FLASH
 * (constant tables, through the cache); LD x4: four loads side by side, nothing waiting on them (what one costs then). */
#define BN_K(v) __asm__ volatile("" : "+r"(v))
#ifndef FMX_RAMBSS
#define FMX_RAMBSS
#endif
static uint32_t bn_cal[7], bn_cal2[5];                     /* bn_cal2 (test16, the sixth screen): DIV, SQRT, LD STACK, EXPF, SINF */
static volatile float bn_vf[2] = {1.0001f, 0.9999f};
static void *bn_lpool[8];                                   /* (the app's own: in the pool on the FM-1) */
static void *bn_lram[8] FMX_RAMBSS;                         /* (the main RAM) */
static const void *const bn_lflash[8] = {&bn_lflash[0], &bn_lflash[1], &bn_lflash[2], &bn_lflash[3], &bn_lflash[4], &bn_lflash[5], &bn_lflash[6], &bn_lflash[7]};
static void *volatile bn_sink;
static __attribute__((noinline)) int bn_id(int x) { BN_K(x); return x; }
static void bn_calibrate(void)
{
    uint32_t t, b[7], c[5], k;
    int r, i, q;
    float x, y;
    void *pa;
    for (k = 0; k < 8; k++) { bn_lpool[k] = &bn_lpool[k]; bn_lram[k] = &bn_lram[k]; }
    for (k = 0; k < 7; k++) b[k] = 0xffffffffu;
    for (k = 0; k < 5; k++) c[k] = 0xffffffffu;
    for (r = 0; r < 8; r++) {
        y = bn_vf[1];
        x = bn_vf[0]; t = plat_cycles(); for (i = 0; i < 64; i++) { BN_K(x); } t = plat_cycles() - t; if (t < b[0]) b[0] = t; bn_vf[0] = x;
        x = bn_vf[0]; t = plat_cycles(); for (i = 0; i < 64; i++) { x = x + y; BN_K(x); x = x + y; BN_K(x); x = x + y; BN_K(x); x = x + y; BN_K(x); }
        t = plat_cycles() - t; if (t < b[1]) b[1] = t; bn_vf[0] = x;
        q = r; t = plat_cycles(); for (i = 0; i < 64; i++) { q = bn_id(q); q = bn_id(q); q = bn_id(q); q = bn_id(q); }
        t = plat_cycles() - t; if (t < b[2]) b[2] = t; bn_vf[1] = y + (float)(q & 1) * 1e-9f;
#define BN_CHAIN(arr, slot) do { pa = (void *)&arr[r & 7]; t = plat_cycles(); \
            for (i = 0; i < 64; i++) { pa = *(void *const *)pa; BN_K(pa); pa = *(void *const *)pa; BN_K(pa); pa = *(void *const *)pa; BN_K(pa); pa = *(void *const *)pa; BN_K(pa); } \
            t = plat_cycles() - t; if (t < b[slot]) b[slot] = t; bn_sink = pa; } while (0)
        BN_CHAIN(bn_lpool, 3);
        BN_CHAIN(bn_lram, 4);
        BN_CHAIN(bn_lflash, 5);
#undef BN_CHAIN
        {   void *const *pp = (void *const *)bn_lpool; void *c0, *c1, *c2, *c3;
            t = plat_cycles();
            for (i = 0; i < 64; i++) { BN_K(pp); c0 = pp[0]; c1 = pp[1]; c2 = pp[2]; c3 = pp[3]; BN_K(c0); BN_K(c1); BN_K(c2); BN_K(c3); }
            t = plat_cycles() - t; if (t < b[6]) b[6] = t; bn_sink = c0;
        }
        /* test16: a float division and a square root, each waiting on the one before (osc_step took six divisions a
         * sample: f / fs, x / n and sum / sqrtf(n), the sqrtf itself three divisions); a load from the stack, where the
         * compiler puts what does not fit in the registers (osc_dec reads some thirty a sample back); expf and sinf as
         * the voices call them (SQRT, EXPF and SINF are calls: CALL on the fifth screen is in them) */
        x = bn_vf[0]; t = plat_cycles(); for (i = 0; i < 64; i++) { x = x / y; BN_K(x); x = x / y; BN_K(x); x = x / y; BN_K(x); x = x / y; BN_K(x); }
        t = plat_cycles() - t; if (t < c[0]) c[0] = t; bn_vf[0] = x;
        x = bn_vf[0] + 1.0f; t = plat_cycles(); for (i = 0; i < 64; i++) { x = FMX_FAR(sqrtf)(x); BN_K(x); x = FMX_FAR(sqrtf)(x); BN_K(x); x = FMX_FAR(sqrtf)(x); BN_K(x); x = FMX_FAR(sqrtf)(x); BN_K(x); }
        t = plat_cycles() - t; if (t < c[1]) c[1] = t; bn_vf[1] = y + x * 1e-12f;
        {   void *volatile st[8]; void *sp_;
            for (k = 0; k < 8; k++) st[k] = (void *)&st[(k + 1) & 7];
            sp_ = (void *)&st[r & 7]; t = plat_cycles();
            for (i = 0; i < 64; i++) { sp_ = *(void *volatile *)sp_; BN_K(sp_); sp_ = *(void *volatile *)sp_; BN_K(sp_); sp_ = *(void *volatile *)sp_; BN_K(sp_); sp_ = *(void *volatile *)sp_; BN_K(sp_); }
            t = plat_cycles() - t; if (t < c[2]) c[2] = t; bn_sink = sp_;
        }
        x = 0.001f * bn_vf[0]; t = plat_cycles(); for (i = 0; i < 64; i++) { x = 0.25f * FMX_FAR(expf)(x); BN_K(x); x = 0.25f * FMX_FAR(expf)(x); BN_K(x); x = 0.25f * FMX_FAR(expf)(x); BN_K(x); x = 0.25f * FMX_FAR(expf)(x); BN_K(x); }
        t = plat_cycles() - t; if (t < c[3]) c[3] = t; bn_sink = (void *)(uintptr_t)(x > 0.0f);
        x = 0.001f * bn_vf[0]; t = plat_cycles(); for (i = 0; i < 64; i++) { x = 0.5f * FMX_FAR(sinf)(x); BN_K(x); x = 0.5f * FMX_FAR(sinf)(x); BN_K(x); x = 0.5f * FMX_FAR(sinf)(x); BN_K(x); x = 0.5f * FMX_FAR(sinf)(x); BN_K(x); }
        t = plat_cycles() - t; if (t < c[4]) c[4] = t; bn_sink = (void *)(uintptr_t)(x > 0.0f);
    }
    bn_cal[0] = (b[0] + 32u) / 64u;                                     /* LOOP: cycles a turn */
    for (k = 1; k < 7; k++)                                             /* the rest: tenths of a cycle a step (4 steps a turn) */
        bn_cal[k] = b[k] > b[0] ? ((b[k] - b[0]) * 10u + 128u) / 256u : 0u;
    for (k = 0; k < 5; k++)                                             /* the sixth screen: the same, tenths of a cycle a step; EXPF and SINF with
                                                                         * their multiplication (2 cycles) */
        bn_cal2[k] = c[k] > b[0] ? ((c[k] - b[0]) * 10u + 128u) / 256u : 0u;
}
/* (test9c measured the processor's own costs once at the start, in cycles: a float division 12, a multiplication 1, expf 84;
 * code in the fast RAM, the pool and the flash alike; a load each address from the last 9, plain or main RAM. Taken out
 * since: what the voices cost more here than on a PC is the loads and expf.) */
#endif
static FMX_HOT void voices_run(int core)
{
    int i, k, n = vblk_n;
    chx_t *X = &g_chx[core];
    for (k = 0; k < NV; k++) if (VS[k].core == core && VS[k].stage) FMX_FAR(voice_flush)(&VS[k]);   /* (the denormals: see fl_n) */
    for (i = 0; i < n; i++) {
        float acc = 0.0f;
        X->cx = ch_v[i][0]; X->cy = ch_v[i][1]; X->cz = ch_v[i][2]; X->lm = ch_v[i][3];
        BN_S(core, i);
        for (k = 0; k < NV; k++)
            if (VS[k].core != core) continue;
            else if (VS[k].stage) acc += voice_sample(&VS[k], &P);
            else if (FNZ(VS[k].xf)) { acc += VS[k].xf; VS[k].xf *= 0.9887f; if (fabsf(VS[k].xf) < 1e-6f) VS[k].xf = 0.0f; }
        vmix[core][i] = acc;
    }
}
/* THE MATRIX ON THE EFFECTS: one chain for all the voices, so the newest sounding voice's sums move it (with none sounding,
 * the global sources alone: the macros, the wheel, aftertouch), once a block, on a copy of the chain's settings. For each
 * slot A and B are its first two controls, by type: CHORUS rate (4 octaves) and depth (3 octaves); DELAY both times
 * (2 octaves) and feedback; REVERB decay (3 octaves) and size (1 octave); DISPERSE frequency (4 octaves) and pinch;
 * OTT depth and upward (x2); MIX its mix (OTT: depth again). EQ: +-18 dB on each band; CLIP: +24 dB of drive. */
static chain_p Cm;                                   /* the chain's settings as the effects hear them this block */
static inline __attribute__((always_inline)) float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static FMX_HOT2 void fx_mod(void)
{
    float f[NFXD];
    int k, j, nv = -1;
    unsigned newest = 0;
    wcpy(&Cm, &C, sizeof C);
    if (!mx_fx) return;
    for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].age >= newest) { newest = VS[k].age; nv = k; }
    if (nv >= 0) for (j = 0; j < NFXD; j++) f[j] = VS[nv].fxm[j];
    else {
        for (j = 0; j < NFXD; j++) f[j] = 0.0f;
        for (j = 0; j < mxn; j++) {
            const mxe_t *e = &mxl[j];
            float sv = e->k == MS_AT ? P.at : e->k == MS_MW ? P.mw : e->k >= MS_M1 && e->k <= MS_M4 ? P.macro[e->k - MS_M1] : 0.0f;
            if (!e->amp && e->d >= MD_F1A) f[e->d - MD_F1A] += e->a * sv;
        }
    }
    for (k = 0; k < 2; k++) {
        fxslot_p *q = &Cm.fx[k];
        float a = f[3 * k], b = f[3 * k + 1], m = f[3 * k + 2];
        if (FZ(a) && FZ(b) && FZ(m)) continue;
        switch (q->type) {
        case FX_CHORUS: q->ch.rate = clampf(q->ch.rate * exp2f(4.0f * a), 0.05f, 8.0f); q->ch.depth = clampf(q->ch.depth * exp2f(3.0f * b), 0.2f, 10.0f); q->ch.mix = clampf(q->ch.mix + m, 0.0f, 1.0f); break;
        case FX_DELAY: { float g = exp2f(2.0f * a); q->dl.tl = clampf(q->dl.tl * g, 10.0f, 740.0f); q->dl.tr = clampf(q->dl.tr * g, 10.0f, 740.0f);
                         q->dl.fb = clampf(q->dl.fb + b, 0.0f, 0.98f); q->dl.mix = clampf(q->dl.mix + m, 0.0f, 1.0f); } break;
        case FX_REVERB: q->rv.rt60 = clampf(q->rv.rt60 * exp2f(3.0f * a), 0.2f, 20.0f); q->rv.size = clampf(q->rv.size * exp2f(b), 0.2f, 1.2f); q->rvmix = clampf(q->rvmix + m, 0.0f, 1.0f); break;
        case FX_DISPERSER: q->dp.freq = clampf(q->dp.freq * exp2f(4.0f * a), 50.0f, 8000.0f); q->dp.pinch = clampf(q->dp.pinch + b, 0.0f, 1.0f); q->dp.mix = clampf(q->dp.mix + m, 0.0f, 1.0f); break;
        case FX_OTT: q->ot.depth = clampf(q->ot.depth + a + m, 0.0f, 1.0f); q->ot.up = clampf(q->ot.up + 2.0f * b, 0.0f, 2.0f); break;
        }
    }
    Cm.eq.lg = clampf(Cm.eq.lg + 18.0f * f[MD_EQLO - MD_F1A], -18.0f, 18.0f);
    Cm.eq.mg = clampf(Cm.eq.mg + 18.0f * f[MD_EQMID - MD_F1A], -18.0f, 18.0f);
    Cm.eq.hg = clampf(Cm.eq.hg + 18.0f * f[MD_EQHI - MD_F1A], -18.0f, 18.0f);
    Cm.clip.drive = clampf(Cm.clip.drive + 24.0f * f[MD_CLIPDRV - MD_F1A], 0.0f, 24.0f);
}
/* POST FX (test29): the moved filter's settings for this block. The type and mode are the patch's (no route changes them); the
 * values the newest sounding voice's (its routes, its accent), or the patch's with none sounding; the cutoff on a straight
 * line from where the last block left it. A new newest note starts the filter's own envelope again; another type, mode or
 * slot starts the filter clean. */
static FMX_HOT2 void pf_mod(int n)
{
    int k, nv = -1, key, gran = P.engine == ENG_GRAN && P.gsmp;
    unsigned newest = 0;
    filt_p q;
    if (!P.fpost) { PF_on = 0; pf_key = -1; return; }
    if (gran) q = P.fpost == FP_F1 ? P.gr.gf1 : P.gr.gf2;
    else if (P.fpost == FP_F1) filt_from_patch(&q, &P);
    else q = P.f2;
    for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].age >= newest) { newest = VS[k].age; nv = k; }
    if (nv >= 0 && VS[nv].eng == gran && VS[nv].pf.type == q.type) q = VS[nv].pf;
    PF_acc = nv >= 0 ? VS[nv].pfacc : 0.0f;
    key = q.type | q.mode << 4 | (q.type == F_COMB ? q.cmode : 0) << 8 | P.fpost << 12 | gran << 14;
    if (key != pf_key) {
        memset(CH->pf, 0, sizeof CH->pf); CH->pf[0].fenv = CH->pf[1].fenv = 1.0f;
        PF_p = q; PF_dc = 0.0f; pf_key = key; pf_age = newest;
    } else {
        float c0 = PF_p.cut;
        if (nv >= 0 && newest != pf_age) { pf_age = newest; CH->pf[0].fenv = CH->pf[1].fenv = 1.0f; }
        PF_p = q; PF_p.cut = c0; PF_dc = (q.cut - c0) / (float)(n > 0 ? n : 1);
    }
    PF_out = powf(10.0f, C.master / 20.0f); PF_in = 1.0f / PF_out;   /* (the chain hears the voices MASTER dB down: the filter, as they did) */
    PF_on = q.type != F_OFF;
}
static FMX_HOT void fx_run(void)                    /* the effects on the voices of FXD samples ago */
{
    int i, n = vblk_n, r = (fx_w - FXD) & 127;
    float pk = 0.0f;
    fx_mod();
    pf_mod(n);
    FMX_FAR(chain_flush)(CH);                                /* (the denormals: see fl_n) */
    for (i = 0; i < n; i++) { float *x = &fx_in[(r + i) & 127]; if (fabsf(*x) < 1e-15f) *x = 0.0f; }   /* (a voice's or the tape's last whisper: silence) */
    /* nothing in the chain (no effect, no EQ, no clipper, none being taken away): the dry as it is, with no cost (test 8 bench:
     * the empty chain was 10 % of the second core) */
    int dry = !Cm.eq_on && !Cm.clip_on && Cm.fx[0].type == FX_OFF && Cm.fx[1].type == FX_OFF && CH->fx[0].type == FX_OFF && CH->fx[1].type == FX_OFF && !PF_on;
    for (i = 0; i < n; i++) {
        float l, r2, x = fx_in[(r + i) & 127];
        BN_S(2, i);
        if (dry) l = r2 = x; else chain_proc(CH, &Cm, x, x, &l, &r2);
        if (!(l == l) || !(r2 == r2)) { l = r2 = 0.0f; fx_bad = 1; }
        l = l > 1.0f ? 1.0f : l < -1.0f ? -1.0f : l;
        r2 = r2 > 1.0f ? 1.0f : r2 < -1.0f ? -1.0f : r2;
        if (fabsf(l) > pk) pk = fabsf(l);
        fx_out[2 * i] = (int32_t)(l * 8388607.0f);
        fx_out[2 * i + 1] = (int32_t)(r2 * 8388607.0f);
    }
    fx_pk = pk;
}
static uint32_t c1_fx, c1_vo;                /* the second core's effects and voices this block (the clock's cycles) */
static FMX_HOT void core1_job(uint32_t arg)
{
#ifdef FMX_BENCH
    uint32_t t = BN_NOW();
#endif
    uint32_t a = FMX_FAR(plat_par_cycles)(), b;
    (void)arg;
    fx_run();
    b = FMX_FAR(plat_par_cycles)();
    voices_run(1);
    c1_fx = b - a; c1_vo = FMX_FAR(plat_par_cycles)() - b;
#ifdef FMX_BENCH
    bn_c1 = BN_NOW() - t;
#endif
}

static FMX_HOT void guard_cut(void)          /* fewer voices than now sound: the ones in their release first (the quietest), then the oldest
                                              * held, with a 2 ms fade. Never the newest: it is the note just played (test 5 could cut it
                                              * when it went to the busier core, and a key played over a held one then seemed not to sound). */
{
    int k, on = 0, newest = -1;
    unsigned na = 0;
    for (k = 0; k < NV; k++) if (VS[k].stage) { on++; if (VS[k].age >= na) { na = VS[k].age; newest = k; } }
    while (on > g_vlim && on > 1) {
        int pick = -1; unsigned oldest = 0xffffffffu; float lo = 2.0f;
        for (k = 0; k < NV; k++) if (k != newest && VS[k].stage == 3 && VS[k].env < lo) { lo = VS[k].env; pick = k; }
        if (pick < 0) for (k = 0; k < NV; k++) if (k != newest && VS[k].stage && VS[k].age < oldest) { oldest = VS[k].age; pick = k; }
        if (pick < 0) break;
        VS[pick].xf += VS[pick].last; VS[pick].last = 0.0f; VS[pick].stage = 0;
        on--;
    }
}
/* The relief, a step at a time (proto.c: g_dos_off, g_osc_cap, g_uni_cap, g_grmax), before voices are cut, so a heavy sound
 * keeps its notes and a single voice that is too heavy for a core (unison 5 with oversampled oscillators, two filters
 * and a distortion at 2X: more than a core) cannot hold the processor until the unit resets. 1: a step was taken. */
static int guard_relieve_fx(void)                  /* the effects' share, cheaper: the clipper at 1X, the disperser with half its stages */
{
    int k;
    if (C.clip_on && C.clip.os > 1 && g_clip_cap > 1) { g_clip_cap = 1; return 1; }
    for (k = 0; k < 2; k++)
        if (C.fx[k].type == FX_DISPERSER && g_disp_cap > 8 && (int)C.fx[k].dp.stages > 8) { g_disp_cap = g_disp_cap > DPN ? DPN / 2 : g_disp_cap / 2; return 1; }
    return 0;
}
static int guard_relieve(int on)
{
    if (on == 0) return FMX_FAR(guard_relieve_fx)();   /* nothing sounds: only the effects can be made cheaper */
    if (P.engine == ENG_GRAN && P.gsmp) {
        /* test19: a voice in its release goes first (the quietest; never the note just played), then the cloud thins by a
         * quarter at a time (24, 18, 13, 9, 6, 4 at once). Test18 thinned every voice's cloud first, by a third: a note played
         * over another's release took GRAIN PAD down to 4 grains a voice, for a few percent (its load is mostly the effects),
         * and so few grains came and went in lumps, a tremolo. */
        int k;
        if (on > 1) for (k = 0; k < NV; k++) if (VS[k].stage == 3) { g_vlim = on - 1; FMX_FAR(guard_cut)(); return 1; }
        if (g_grmax > 4) { g_grmax = g_grmax * 3 / 4; if (g_grmax < 4) g_grmax = 4; return 1; }
        if (P.gr.gdist != D_OFF && P.gr.goversample && !g_dos_off) { g_dos_off = 1; return 1; }
        return FMX_FAR(guard_relieve_fx)();
    }
    if (P.dist != D_OFF && P.oversample && !g_dos_off) { g_dos_off = 1; return 1; }
    if (P.osc_os >= 2 && g_osc_cap > 1) { g_osc_cap = 1; return 1; }
    {   /* unison: one fewer at a time, down to two while several notes sound (a voice is cut before a lead loses its width), to one alone */
        int u = P.uni < g_uni_cap ? P.uni : g_uni_cap;
        if (u > (on > 1 ? 2 : 1)) { g_uni_cap = u - 1; return 1; }
    }
    return FMX_FAR(guard_relieve_fx)();
}
static __attribute__((noinline)) void guard_restore(void)                     /* the other way: the voices first, then what was made cheaper, last taken first */
{
    if (!g_vlim) g_vlim = 1;
    else if (g_eco_g) g_eco_g = 0;
    else if (g_fx_off) g_fx_off = 0;
    else if (g_vlim < NV) {
        g_vlim++;
        /* a key still held whose voice was cut gets it back, if a voice's cost fits in the room there is now (test 8: three keys
         * on FM GROWL, one cut, and it stayed silent until a key was let go). Not when it would not fit: it would be cut again */
        if (nheld > 0 && g_lavg + g_cvo * 44100.0f / (float)FMX_FAR(plat_cycles_hz)() < 0.8f) note_return();
    }
    else if (g_disp_cap < DPN) g_disp_cap *= 2;
    else if (g_clip_cap < 4) g_clip_cap = 4;
    else if (g_uni_cap < NU) g_uni_cap++;
    else if (g_osc_cap < 8) g_osc_cap = 8;
    else if (g_dos_off) g_dos_off = 0;
    else if (g_grmax < GRN) {   /* the grains back only if the load, were it all theirs and grew with them, would stay under the
                                 * restore's own 72 % (or under half): test18 gave them back a quarter second after the cap, the
                                 * load rose past the limit again, and the cloud thinned and thickened over and over */
        int n = g_grmax + 3 > GRN ? GRN : g_grmax + 3;
        if (g_lavg < 0.5f || g_lavg * (float)n < 0.72f * (float)g_grmax) g_grmax = n;
    }
}
static FMX_HOT void synth_render_(int32_t *out, int frames);
static void (*volatile g_clk)(int);               /* the sequencer's and arpeggiator's clock (fmx_seq.c), before each piece of a block */
static void (*volatile g_post)(int32_t *, int);   /* the metronome (fmx_seq.c), into each piece's output */
/* The guard's clock is the time that passes (plat_par_cycles: TIMER4 on the FM-1, 24 MHz scaled to 360), not core 0's
 * cycle counter: that counter is not verified on the hardware (fm1_perf.h), and were it to count faster than the clock it
 * would read a light load as a heavy one (test 3: even INIT held at two voices). The time that passes is what the deadline is in. */
static FMX_HOT void synth_render(int32_t *out, int frames)
{
    uint32_t t = FMX_FAR(plat_par_cycles)(), dt;
    int k, on = 0;
    g_rendering = 1;
    if (g_hold) {                                 /* the UI is rebuilding the sound: silence, nothing touched */
        for (k = 0; k < 2 * frames; k++) out[k] = 0;
        g_held = 1;
        return;
    }
    while (evr != evw) {                          /* the UI's notes, in order */
        const nev_t *e = &evq[evr & 63u];
        if (e->type == EV_ON) synth_note_on_r(e->note, e->vel, e->acc, e->slide);
        else if (e->type == EV_OFF) synth_note_off_r(e->note);
        else FMX_FAR(synth_all_off_r)();
        evr = evr + 1u;
    }
    synth_render_(out, frames);
    dt = FMX_FAR(plat_par_cycles)() - t;
    if (!t && !dt) return;                          /* (no cycle count here: no guard) */
    g_lprev = g_load;
    g_load = (float)dt / ((float)frames * ((float)FMX_FAR(plat_cycles_hz)() / 44100.0f));
    g_lavg += 0.15f * (g_load - g_lavg);            /* (over about seven renders, 40 ms: one busy render, a note starting, is not a trend) */
    for (k = 0; k < NV; k++) on += VS[k].stage != 0;
    if (g_since_on < 0xffffffu) g_since_on += (uint32_t)frames;
#ifdef FMX_NOGUARD
    return;                                         /* (a bench build that measures the whole load: nothing is cut) */
#endif
    if (g_settle > 0) g_settle -= frames;
    /* Too much: the average over 40 ms past 85 %, or one render past 140 % (the FM-1's SAFE buffer gives a render two halves'
     * time when the one before was quick: a single render over its own time is no dropout, and the start of a note, its
     * filters and envelopes set up, often is one; test 5 cut a voice on it, and two notes then held at one). A step of relief
     * once the last one has had 40 ms to tell (unless a render overran badly): cheaper first, then one voice fewer (never the
     * one just played), and with nothing left to give and the load still past it, the effects pass the dry sound until there
     * is room (an overloaded FM-1 stops reading its keys and redrawing, then resets). */
    if (g_load > 1.4f || g_lavg > 0.85f) {
        /* lasting: this render and the one before both heavy, and the average too. An effect switched on (its memory, its
         * coefficients) or a note starting is one slow render: test 6 bypassed every effect on it, with no note playing */
        int lasting = g_lavg > 0.85f && g_load > 0.9f && g_lprev > 0.9f;
        g_calm = 0;
        g_over += (uint32_t)frames;                 /* (until there is room again: its own reset of the average does not end it) */
        if (g_settle <= 0 || g_load > 1.8f) {
            g_lavg = 0.75f; g_settle = 1764;
            if (g_backoff < 3) g_backoff++;          /* (each time, the room has to last a little longer before anything comes back) */
            /* Only cheaper in the 100 ms after a note starts: its set-up is a passing cost, and test 6 cut a voice or
             * bypassed the effects on it (a reverb that came in a second after each note). A load that lasts past it is real. */
            /* (but notes that start all the time, a sequence or an arpeggio of 1/16 and quicker, would keep it from ever
             * acting: test 23 froze, then reset. An overload that has lasted 300 ms is real, whatever starts) */
            if (!FMX_FAR(guard_relieve)(on) && lasting && (g_since_on > 4410u || g_over > 13230u)) {
                if (on > 1) { g_vlim = on - 1; guard_cut(); }
                else if (!g_fx_off) g_fx_off = 1;
                else if (!g_eco_g && !g_eco_req) g_eco_g = 1;
                else if (on) {                      /* one voice alone, cheaper in every way, is still more than the processor: */
                    for (k = 0; k < NV; k++) if (VS[k].stage) { VS[k].xf += VS[k].last; VS[k].last = 0.0f; VS[k].stage = 0; }
                    g_vlim = 0;                     /* silence (its 2 ms fade) and no new note until there is room, rather than a
                                                     * hang the watchdog ends with a reset (test 23: a sequence at 1/16 on it) */
                }
            }
        }
    } else if (g_lavg < 0.72f) {                    /* room again: a step back every quarter second (a little longer after overloads) */
        g_calm += (uint32_t)frames; g_over = 0;
        if (g_calm > 11025u * (1u + (uint32_t)g_backoff)) {
            FMX_FAR(guard_restore)(); g_calm = 0;
            if (g_vlim == NV && !g_fx_off && g_backoff > 0) g_backoff--;   /* (and the overloads are forgotten, a step at a time) */
        }
    } else g_calm = 0;
}
static uint32_t c0_vo;
/* and while they sound: a voice moves to the other core when one core's work (smoothed) is more than a voice's above the
 * other's, at most once in 32 blocks (46 ms). Between blocks, so nothing of it is heard: a voice's state is all its own, and
 * what a core keeps for its voices (the routed patch, the chaos) is the same on both. A voice that grows (grains born after
 * its note) or a long release can leave the first choice uneven: this evens it. */
static float g_l0, g_l1;                    /* each core's work, cycles a sample, smoothed */
static int g_even_wait;
static void core_even(float l0, float l1)
{
    int k, n0 = 0, n1 = 0, from, pick = -1;
    float d, cv;
    g_l0 += 0.03f * (l0 - g_l0); g_l1 += 0.03f * (l1 - g_l1);   /* (over about 50 ms: grains come in bursts) */
    if (g_even_wait > 0) { g_even_wait--; return; }
    for (k = 0; k < NV; k++) if (VS[k].stage) { if (VS[k].core) n1++; else n0++; }
    from = g_l0 > g_l1 ? 0 : 1;
    d = from ? g_l1 - g_l0 : g_l0 - g_l1;
    if ((from ? n1 : n0) == 0) return;
    cv = (from ? g_l1 - g_cfx : g_l0) / (float)(from ? n1 : n0);   /* a voice on the busier core */
    if (cv <= 0.0f || d < 1.1f * cv) return;                      /* (moving it would not lower the busier one: within a voice) */
    { unsigned newest = 0; for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].core == from && VS[k].age >= newest) { newest = VS[k].age; pick = k; } }
    if (pick < 0) return;
    VS[pick].core = !from;
    if (from) { g_l1 -= cv; g_l0 += cv; } else { g_l0 -= cv; g_l1 += cv; }
    g_even_wait = 32;
}
static FMX_HOT void synth_render_(int32_t *out, int frames)
{
    float g = powf(10.0f, C.master / 20.0f), pk = fx_peak;
    while (frames > 0) {
        int n = frames > 64 ? 64 : frames, i, par = 0;
        uint32_t t0 = BN_NOW();
        if (g_clk) g_clk(n);                        /* (its notes start here, between two pieces: neither core is at work) */
#ifdef FMX_BENCH
        bn_s[0] = 1; bm_mark(0, -1); bm_mark(0, BM_OH); bn_s[0] = 0;   /* (a mark's own time, once a block) */
#endif
        q_stale = 3; g_lfoblk++; g_eco = g_eco_req | g_eco_g;   /* (ECO: the UI's setting, or the guard's, the same for both cores all the block) */                    /* the routed patch copies and the LFOs' point order: anew once a block */
        mx_prepare(&P);                             /* the matrix list and AGE's depths, before either core needs them */
        lfo_shape_c(&P.lfo[0], 0.0f); lfo_shape_c(&P.lfo[1], 0.0f);   /* (the point order, filled here, only read by the voices) */
        if (FGT0(P.age)) for (i = 0; i < n; i++) {
            g_time += FMX_DT;
            chaos_step(&g_ch, &P);
            ch_v[i][0] = g_cx; ch_v[i][1] = g_cy; ch_v[i][2] = g_cz; ch_v[i][3] = g_lfomul;
        } else {                                    /* AGE 0: nothing reads the chaos (its depths are all 0, the tape is off), so it */
            g_cx = g_cy = g_cz = 0.0f; g_lfomul = 1.0f;   /* waits where it is: 10 % of a core for nothing on the FM-1 (test 7 bench) */
            g_chx0.cx = g_chx0.cy = g_chx0.cz = 0.0f; g_chx0.lm = 1.0f;
            for (i = 0; i < n; i++) { g_time += FMX_DT; ch_v[i][0] = ch_v[i][1] = ch_v[i][2] = 0.0f; ch_v[i][3] = 1.0f; }
        }
        vblk_n = n; fx_out = out;
#ifdef FMX_FM1
        if (g_cores2) {
            FMX_FAR(plat_par_sync)();
            if (FMX_FAR(plat_par_run)(core1_job, 0)) par = 1; else { g_cores2 = 0; g_core_lost = 1; }
        }
#endif
        { uint32_t a = FMX_FAR(plat_par_cycles)(); voices_run(0); c0_vo = FMX_FAR(plat_par_cycles)() - a; }
#ifdef FMX_FM1
        if (par && FMX_FAR(plat_par_wait)() < 0) { par = 0; g_cores2 = 0; g_core_lost = 1; }   /* it failed (and is off now): its work here, from now on (half the voices fit) */
        if (par) FMX_FAR(plat_par_sync)();
#endif
        if (!par) core1_job(0);
        {                                           /* the cores' share: what the effects and a voice cost (a sample) */
            int nv = 0;
            for (i = 0; i < NV; i++) nv += VS[i].stage != 0;
            float cf = (float)c1_fx / (float)n, cv = nv ? (float)(c0_vo + c1_vo) / (float)(n * nv) : 0.0f;
            g_cfx += FGT0(g_cfx) ? 0.05f * (cf - g_cfx) : cf;         /* (the first measure as it is: not grown from zero) */
            if (nv) g_cvo += FGT0(g_cvo) ? 0.05f * (cv - g_cvo) : cv;
            FMX_FAR(core_even)((float)c0_vo / (float)n, (float)(c1_vo + c1_fx) / (float)n);
        }
        for (i = 0; i < n; i++) {                   /* the voices of both cores, the tape: into the ring for the effects */
            float acc = vmix[0][i] + vmix[1][i];
            g_cz = ch_v[i][2];                      /* (the tape's dropouts follow the chaos's Z) */
            if (FGT0(P.age)) acc = 4.0f * tape_proc(&TP, P.age, 0.25f * acc);
            if (!(acc == acc) || acc > 1e6f || acc < -1e6f) {     /* never let a blown-up voice through: reset the sound */
                acc = 0.0f; FMX_FAR(synth_hard_reset_do)();
            }
            fx_in[(fx_w + i) & 127] = g * acc;
        }
        fl_n(&TP.l1, 2); fl_n(&TP.drop, 1);       /* (the tape's low-passes and dropout: see fl_n) */
        fx_w = (fx_w + n) & 127;
        if (fx_bad) { fx_bad = 0; FMX_FAR(synth_hard_reset_do)(); }
        if (fx_pk > pk) pk = fx_pk;
#ifdef FMX_BENCH
        bn_voice += BN_NOW() - t0; bn_chain += bn_c1; bn_frames += (uint32_t)n;
        bn_ctr += (uint32_t)n;
        if (bn_frames >= 44100u) {
            bn_voice_s = bn_voice; bn_chain_s = bn_chain; bn_frames_s = bn_frames; bn_voice = bn_chain = bn_frames = 0;
            {   /* each module's time less its marks' own (BM_OH: the mean of a mark with nothing measured) */
                uint32_t oh = bn_n[0][BM_OH] ? bn_m[0][BM_OH] / bn_n[0][BM_OH] : 0u;
                for (i = 0; i < BM_N; i++) {
                    uint32_t m = bn_m[0][i] + bn_m[1][i] + bn_m[2][i], c = (bn_n[0][i] + bn_n[1][i] + bn_n[2][i]) * oh;
                    bn_ms[i] = i == BM_OH ? oh : m > c ? m - c : 0u; bn_ns[i] = bn_n[0][i] + bn_n[1][i] + bn_n[2][i];
                    bn_m[0][i] = bn_m[1][i] = bn_m[2][i] = 0; bn_n[0][i] = bn_n[1][i] = bn_n[2][i] = 0;
                }
            }
        }
#else
        (void)t0;
#endif
        if (g_post) g_post(out, n);
        out += 2 * n; frames -= n;
    }
    fx_peak = pk * 0.995f;
}
