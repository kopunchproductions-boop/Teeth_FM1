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
#endif
static patch_t P;                           /* the sound being played */
static chain_p C;                           /* the effects chain */
static chain_t *CH;
static voice_t VS[NV];
/* THE GUARD: the render may not take the whole processor, or the screen and the watchdog wait (the FM-1 then hangs,
 * then restarts). Each render is timed; when its recent average passes 88 % (or one render 98 %) and more than one voice
 * sounds, the voices are cut to one fewer (the oldest of the busier core ends with a 2 ms fade), and a new note then takes
 * the oldest voice instead of a free one; under 75 %, one more voice is allowed every quarter second. One voice is never
 * cut. */
static int g_vlim = NV;                     /* the voices allowed now */
static float g_load, g_lavg;                /* the last render's share of its time, and its recent average */
static uint32_t g_calm;                     /* samples rendered under 60 % since the last cut */
static unsigned v_age;
static float v_lastf;
static tape_t TP;
static gsample_t SMPS[FMX_NSMP];                     /* the granular samples: 16-bit tables in the firmware (fmx_samples.h) */
#define smp_voice SMPS[0]
#define smp_pad SMPS[FMX_NSMP > 1 ? 1 : 0]
static int smp_index(const gsample_t *g) { int k = (int)(g - SMPS); return k >= 0 && k < FMX_NSMP ? k : 0; }
static int held[32], nheld;                 /* MONO: the notes held, oldest first */
static float fx_peak, fx_load;              /* the output's peak (for the meter), and a mark of activity */

static inline __attribute__((always_inline)) int voice_note(const voice_t *v) { return v->evid; }

static FMX_HOT2 void synth_all_off_r(void)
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
    for (k = 0; k < 2; k++) { fxslot_t *s = &CH->fx[k]; free(s->ch); free(s->dl); free(s->rv); free(s->dp[0]); free(s->dp[1]); free(s->ot); }
    memset(CH, 0, sizeof *CH);
    memset(&TP, 0, sizeof TP); TP.rs = 0x1234567u;
    FMX_FAR(chaos_reset)(&g_ch, &P);
    nheld = 0; v_lastf = 0.0f;
    g_vlim = NV; g_lavg = 0.0f; g_calm = 0;           /* a new sound starts with every voice allowed: the limit was the last sound's */
}

static FMX_HOT2 void held_remove(int note)
{
    int i, j;
    for (i = 0; i < nheld; i++) if (held[i] == note) { for (j = i; j + 1 < nheld; j++) held[j] = held[j + 1]; nheld--; i--; }
}

/* a note: velocity 0..1, accent 0/1, slide (a pattern's own glide, mono) */
static FMX_HOT2 void synth_note_on_r(int note, float vel, int accent, int slide)
{
#ifdef FMX_BENCH
    bn_notes++;
#endif
    float f = mtof((float)note), na = accent ? P.accamt : 0.0f;
    int k;
    if (P.mono) {
        voice_t *m = &VS[0];
        float from = m->f;
        held_remove(note);
        if (nheld < 32) held[nheld++] = note;
        if (m->e1.gate && (P.legato || slide)) {              /* a held note: glide into the new one, nothing restarts */
            voice_glide(m, &P, from, f, slide ? P.slide : P.glide);
            m->acc = na;
        } else {
            if (m->age == 0 || m->stage == 0) { voice_on(m, &P, f, na); m->age = ++v_age; }
            else { voice_retrig(m, &P, f, na); if (P.glide > 0.0f) voice_glide(m, &P, from, f, P.glide); }
            m->vel = vel;
        }
        m->evid = note;
    } else {
        int pick = -1;
        unsigned oldest = 0xffffffffu;
        int on = 0;
        for (k = 0; k < NV; k++) on += VS[k].stage != 0;
        if (on < g_vlim) {                                    /* a free voice on the core with fewer sounding (the second core also has the effects: on a tie, the first) */
            int c0 = 0, c1 = 0, want;
            for (k = 0; k < NV; k++) if (VS[k].stage) { if (VS[k].core) c1++; else c0++; }
            want = c1 < c0 ? 1 : 0;
            for (k = 0; k < NV; k++) if (VS[k].stage == 0 && VS[k].core == want) { pick = k; break; }
            if (pick < 0) for (k = 0; k < NV; k++) if (VS[k].stage == 0) { pick = k; break; }
        }
        if (pick < 0) for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].age < oldest) { oldest = VS[k].age; pick = k; }
        if (pick < 0) pick = 0;
        voice_on(&VS[pick], &P, f, na);
        VS[pick].vel = vel; VS[pick].evid = note; VS[pick].age = ++v_age;
        if (P.glide > 0.0f && v_lastf > 0.0f) voice_glide(&VS[pick], &P, v_lastf, f, P.glide);
    }
    v_lastf = f;
}
static void synth_note_on(int note, float vel, int accent, int slide) { ev_push(EV_ON, note, vel, accent, slide); }   /* (from the UI: queued) */
static void synth_note_on_now(int note, float vel, int accent, int slide) { FMX_FAR(synth_note_on_r)(note, vel, accent, slide); }   /* (from the render: at once) */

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
    for (k = 0; k < NV; k++)
        if (VS[k].stage && VS[k].stage != 3 && voice_note(&VS[k]) == note) voice_release(&VS[k]);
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
static FMX_HOT void voices_run(int core)
{
    int i, k, n = vblk_n;
    chx_t *X = &g_chx[core];
    for (i = 0; i < n; i++) {
        float acc = 0.0f;
        X->cx = ch_v[i][0]; X->cy = ch_v[i][1]; X->cz = ch_v[i][2]; X->lm = ch_v[i][3];
        for (k = core; k < NV; k += 2)
            if (VS[k].stage) acc += voice_sample(&VS[k], &P);
            else if (VS[k].xf != 0.0f) { acc += VS[k].xf; VS[k].xf *= 0.9887f; if (fabsf(VS[k].xf) < 1e-6f) VS[k].xf = 0.0f; }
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
        if (a == 0.0f && b == 0.0f && m == 0.0f) continue;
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
static FMX_HOT void fx_run(void)                    /* the effects on the voices of FXD samples ago */
{
    int i, n = vblk_n, r = (fx_w - FXD) & 127;
    float pk = 0.0f;
    fx_mod();
    for (i = 0; i < n; i++) {
        float l, r2, x = fx_in[(r + i) & 127];
        chain_proc(CH, &Cm, x, x, &l, &r2);
        if (!(l == l) || !(r2 == r2)) { l = r2 = 0.0f; fx_bad = 1; }
        l = l > 1.0f ? 1.0f : l < -1.0f ? -1.0f : l;
        r2 = r2 > 1.0f ? 1.0f : r2 < -1.0f ? -1.0f : r2;
        if (fabsf(l) > pk) pk = fabsf(l);
        fx_out[2 * i] = (int32_t)(l * 8388607.0f);
        fx_out[2 * i + 1] = (int32_t)(r2 * 8388607.0f);
    }
    fx_pk = pk;
}
static FMX_HOT void core1_job(uint32_t arg)
{
#ifdef FMX_BENCH
    uint32_t t = BN_NOW();
#endif
    (void)arg;
    fx_run();
    voices_run(1);
#ifdef FMX_BENCH
    bn_c1 = BN_NOW() - t;
#endif
}

static FMX_HOT void guard_cut(void)          /* fewer voices than now sound: the oldest go, with a 2 ms fade */
{
    int k, on = 0;
    for (k = 0; k < NV; k++) on += VS[k].stage != 0;
    while (on > g_vlim) {
        int pick = -1, c0 = 0, c1 = 0, from; unsigned oldest = 0xffffffffu;
        for (k = 0; k < NV; k++) if (VS[k].stage) { if (VS[k].core) c1++; else c0++; }
        from = c1 >= c0 ? 1 : 0;                      /* from the busier core (the second has the effects too) */
        for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].core == from && VS[k].age < oldest) { oldest = VS[k].age; pick = k; }
        if (pick < 0) break;
        VS[pick].xf += VS[pick].last; VS[pick].last = 0.0f; VS[pick].stage = 0;
        on--;
    }
}
static FMX_HOT void synth_render_(int32_t *out, int frames);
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
        else synth_all_off_r();
        evr = evr + 1u;
    }
    synth_render_(out, frames);
    dt = FMX_FAR(plat_par_cycles)() - t;
    if (!t && !dt) return;                          /* (no cycle count here: no guard) */
    g_load = (float)dt / ((float)frames * ((float)FMX_FAR(plat_cycles_hz)() / 44100.0f));
    g_lavg += 0.25f * (g_load - g_lavg);            /* (over about four renders, 25 ms: one busy render is not a trend) */
    for (k = 0; k < NV; k++) on += VS[k].stage != 0;
    if (on > 1 && (g_load > 0.98f || g_lavg > 0.88f)) {   /* too much (or this very render nearly overran): one voice fewer */
        g_calm = 0; g_vlim = on - 1; guard_cut(); g_lavg = 0.8f;
    } else if (g_lavg < 0.75f) {                    /* room again: one more voice every quarter second */
        g_calm += (uint32_t)frames;
        if (g_calm > 11025u && g_vlim < NV) { g_vlim++; g_calm = 0; }
    } else g_calm = 0;
}
static FMX_HOT void synth_render_(int32_t *out, int frames)
{
    float g = powf(10.0f, C.master / 20.0f), pk = fx_peak;
    while (frames > 0) {
        int n = frames > 64 ? 64 : frames, i, par = 0;
        uint32_t t0 = BN_NOW();
        q_stale = 3; g_lfoblk++;                    /* the routed patch copies and the LFOs' point order: anew once a block */
        mx_prepare(&P);                             /* the matrix list and AGE's depths, before either core needs them */
        lfo_shape_c(&P.lfo[0], 0.0f); lfo_shape_c(&P.lfo[1], 0.0f);   /* (the point order, filled here, only read by the voices) */
        for (i = 0; i < n; i++) {
            g_time += FMX_DT;
            chaos_step(&g_ch, &P);
            ch_v[i][0] = g_cx; ch_v[i][1] = g_cy; ch_v[i][2] = g_cz; ch_v[i][3] = g_lfomul;
        }
        vblk_n = n; fx_out = out;
#ifdef FMX_FM1
        if (g_cores2) {
            FMX_FAR(plat_par_sync)();
            if (FMX_FAR(plat_par_run)(core1_job, 0)) par = 1; else { g_cores2 = 0; g_core_lost = 1; }
        }
#endif
        voices_run(0);
#ifdef FMX_FM1
        if (par && FMX_FAR(plat_par_wait)() < 0) { par = 0; g_cores2 = 0; g_core_lost = 1; }   /* it failed (and is off now): its work here, from now on (half the voices fit) */
        if (par) FMX_FAR(plat_par_sync)();
#endif
        if (!par) core1_job(0);
        for (i = 0; i < n; i++) {                   /* the voices of both cores, the tape: into the ring for the effects */
            float acc = vmix[0][i] + vmix[1][i];
            g_cz = ch_v[i][2];                      /* (the tape's dropouts follow the chaos's Z) */
            if (P.age > 0.0f) acc = 4.0f * tape_proc(&TP, P.age, 0.25f * acc);
            if (!(acc == acc) || acc > 1e6f || acc < -1e6f) {     /* never let a blown-up voice through: reset the sound */
                acc = 0.0f; FMX_FAR(synth_hard_reset_do)();
            }
            fx_in[(fx_w + i) & 127] = g * acc;
        }
        fx_w = (fx_w + n) & 127;
        if (fx_bad) { fx_bad = 0; FMX_FAR(synth_hard_reset_do)(); }
        if (fx_pk > pk) pk = fx_pk;
#ifdef FMX_BENCH
        bn_voice += BN_NOW() - t0; bn_chain += bn_c1; bn_frames += (uint32_t)n;
        if (bn_frames >= 22050u) { bn_voice_s = bn_voice; bn_chain_s = bn_chain; bn_frames_s = bn_frames; bn_voice = bn_chain = bn_frames = 0; }
#else
        (void)t0;
#endif
        out += 2 * n; frames -= n;
    }
    fx_peak = pk * 0.995f;
}
