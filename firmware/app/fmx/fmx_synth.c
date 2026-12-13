/* SPDX-License-Identifier: GPL-3.0-only */
/* The synth in real time: the PC prototype's DSP (proto.c, included as it is, its tests and main left unused),
 * driven by notes instead of a list of events. Four voices (or one in MONO), the global chaos oscillator (AGE),
 * the tape, then the effects chain, stereo out.
 *
 * Note handling follows proto.c's render(): POLY steals the oldest voice, MONO keeps a stack of held notes (the
 * last one wins, letting it go returns to the latest still held), LEGATO and GLIDE as there. */
#define main fmx_proto_main                 /* (the prototype's command line: not used here) */
#include "proto.c"
#undef main
#include "fmx_voice_sample.h"

static patch_t P;                           /* the sound being played */
static chain_p C;                           /* the effects chain */
static chain_t *CH;
static voice_t VS[NV];
static unsigned v_age;
static float v_lastf;
static tape_t TP;
static gsample_t smp_voice, smp_pad;
static int held[32], nheld;                 /* MONO: the notes held, oldest first */
static float fx_peak, fx_load;              /* the output's peak (for the meter), and a mark of activity */

static int voice_note(const voice_t *v) { return v->evid; }

static void synth_all_off(void)
{
    int k;
    for (k = 0; k < NV; k++) if (VS[k].stage && VS[k].stage != 3) voice_release(&VS[k]);
    nheld = 0;
}

static void synth_hard_reset(void)          /* a new sound: everything starts clean */
{
    int k;
    memset(VS, 0, sizeof VS);
    for (k = 0; k < 2; k++) { fxslot_t *s = &CH->fx[k]; free(s->ch); free(s->dl); free(s->rv); free(s->dp[0]); free(s->dp[1]); free(s->ot); }
    memset(CH, 0, sizeof *CH);
    memset(&TP, 0, sizeof TP); TP.rs = 0x1234567u;
    chaos_reset(&g_ch, &P);
    nheld = 0; v_lastf = 0.0f;
}

static void held_remove(int note)
{
    int i, j;
    for (i = 0; i < nheld; i++) if (held[i] == note) { for (j = i; j + 1 < nheld; j++) held[j] = held[j + 1]; nheld--; i--; }
}

/* a note: velocity 0..1, accent 0/1, slide (a pattern's own glide, mono) */
static void synth_note_on(int note, float vel, int accent, int slide)
{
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
        for (k = 0; k < NV; k++) if (VS[k].stage == 0) { pick = k; break; }
        if (pick < 0) for (k = 0; k < NV; k++) if (VS[k].age < oldest) { oldest = VS[k].age; pick = k; }
        voice_on(&VS[pick], &P, f, na);
        VS[pick].vel = vel; VS[pick].evid = note; VS[pick].age = ++v_age;
        if (P.glide > 0.0f && v_lastf > 0.0f) voice_glide(&VS[pick], &P, v_lastf, f, P.glide);
    }
    v_lastf = f;
}

static void synth_note_off(int note)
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

static int synth_voices_on(void)
{
    int k, n = 0;
    for (k = 0; k < NV; k++) n += VS[k].stage != 0;
    return n;
}

/* the voice sample (16-bit, in flash on the FM-1) as the floats the engine reads, with the prototype's
 * loader's treatment: normalised to 0.8 and faded in and out over 50 ms, so the loop point is silent */
static gsample_t smp_from_pcm(const int16_t *pcm, int n, float root)
{
    gsample_t s;
    int i;
    float pk = 0.0f;
    s.n = n; s.root = root; s.d = malloc((size_t)n * sizeof(float));
    for (i = 0; i < n; i++) { s.d[i] = (float)pcm[i] / 32768.0f; if (fabsf(s.d[i]) > pk) pk = fabsf(s.d[i]); }
    for (i = 0; i < n; i++) s.d[i] *= 0.8f / pk;
    for (i = 0; i < 1600; i++) { float g = 0.5f - 0.5f * cosf(3.14159265f * (float)i / 1600.0f); s.d[i] *= g; s.d[n - 1 - i] *= g; }
    return s;
}

static void synth_init(void)
{
    os_init();
    smp_voice = smp_from_pcm(fmx_voice_pcm, FMX_VOICE_N, FMX_VOICE_ROOT);
    smp_pad = gsample_pad();
    CH = calloc(1, sizeof *CH);
    patch_default(&P);
    chain_default(&C);
    C.master = -12.0f;                                    /* the synth's own level into the chain (proto.c: four unison voices go well over) */
    P.gsmp = &smp_voice;
    synth_hard_reset();
}

/* frames of stereo audio, as Ravel's platform takes it: 24-bit in int32 */
static void synth_render(int32_t *out, int frames)
{
    int i, k;
    float g = powf(10.0f, C.master / 20.0f), pk = fx_peak;
    for (i = 0; i < frames; i++) {
        float acc = 0.0f, l, r;
        g_time += 1.0 / FS;
        chaos_step(&g_ch, &P);
        for (k = 0; k < NV; k++)
            if (VS[k].stage) acc += voice_sample(&VS[k], &P);
            else if (VS[k].xf != 0.0f) { acc += VS[k].xf; VS[k].xf *= 0.9887f; if (fabsf(VS[k].xf) < 1e-6f) VS[k].xf = 0.0f; }
        if (P.age > 0.0f) acc = 4.0f * tape_proc(&TP, P.age, 0.25f * acc);
        if (!(acc == acc) || acc > 1e6f || acc < -1e6f) {     /* never let a blown-up voice through: reset the sound */
            acc = 0.0f; synth_hard_reset();
        }
        chain_proc(CH, &C, g * acc, g * acc, &l, &r);
        if (!(l == l) || !(r == r)) { l = r = 0.0f; synth_hard_reset(); }
        l = l > 1.0f ? 1.0f : l < -1.0f ? -1.0f : l;
        r = r > 1.0f ? 1.0f : r < -1.0f ? -1.0f : r;
        if (fabsf(l) > pk) pk = fabsf(l);
        out[2 * i] = (int32_t)(l * 8388607.0f);
        out[2 * i + 1] = (int32_t)(r * 8388607.0f);
    }
    fx_peak = pk * 0.995f;
}
