/* SPDX-License-Identifier: GPL-3.0-only */
/* The step sequencer (up to 128 steps of up to 4 notes) and the arpeggiator, saved with the sound.
 *
 * Both run in the render: sq_clock is called before each 64-frame piece of a block (synth_render_), so a step lands
 * within 1.5 ms of its time. The notes played (the panel's keys, MIDI IN) come in through sq_in_on / sq_in_off: to the
 * arpeggiator when it is on, to the voices otherwise, and to the recorder when REC is on. The UI never plays a note
 * itself: what it asks (play, stop, a rest in step recording, MIDI clock) goes through a small queue the render empties.
 *
 * Time is counted in quarter notes (sq_q), at TEMPO, or at the MIDI clock's when one comes in (24 a quarter; START,
 * STOP and CONTINUE start and stop the sequencer). A rate is a fraction of a quarter; SWING delays every second step:
 * 50 % straight, 66 % triplet feel, 100 % almost onto the next step.
 *
 * RECORDING (REC): stopped, the notes played together (a chord) are written on the selected step and the next is
 * selected (SEQ: a rest); playing, each note is written on the nearest step (velocity, and its length as the step's
 * LEN), the notes of one pass on one step together. With the arpeggiator on, playing, what it plays is recorded (not
 * the keys): its notes on the nearest steps, the steps it passes silent made rests. */
#define SQ_N 128
#define SQ_P 4                                                      /* notes a step */
enum { SF_SLIDE = 1, SF_ACC = 2 };
typedef struct { int8_t n[SQ_P]; uint8_t vel, fl, len; } sqstep_t;  /* n[0] -1: a rest (the notes from n[0] on); len: how
                                                                     * long its notes sound, SQ_LEN's index (a note value,
                                                                     * whatever the rate: as on Elektron's machines) */
#define SQ_NLEN 22
static const float SQ_LEN[SQ_NLEN] = {                              /* quarters: 1/128 .. 8 whole notes (. dotted) */
    0.03125f, 0.0625f, 1.0f / 12.0f, 0.125f, 1.0f / 6.0f, 0.25f, 1.0f / 3.0f, 0.375f, 0.5f, 2.0f / 3.0f, 0.75f,
    1.0f, 1.5f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 8.0f, 12.0f, 16.0f, 32.0f};
#define SQ_LEN_DEF 3                                                /* 1/32: half a step of 1/16 */
static int sq_len_of(float q)                                       /* the nearest length to q quarters (by ratio) */
{
    int k, b = 0;
    float best = 1e9f;
    for (k = 0; k < SQ_NLEN; k++) { float r = q > SQ_LEN[k] ? q / SQ_LEN[k] : SQ_LEN[k] / (q > 1e-6f ? q : 1e-6f); if (r < best) { best = r; b = k; } }
    return b;
}
static int st_cnt(const sqstep_t *s) { int k = 0; while (k < SQ_P && s->n[k] >= 0) k++; return k; }
static void st_clear(sqstep_t *s) { int k; for (k = 0; k < SQ_P; k++) s->n[k] = -1; }
static void st_add(sqstep_t *s, int note)
{
    int k, c = st_cnt(s);
    for (k = 0; k < c; k++) if (s->n[k] == note) return;
    if (c == SQ_P) c = SQ_P - 1;                                    /* (full: the last one gives way) */
    s->n[c] = (int8_t)note;
}
typedef struct {
    sqstep_t st[SQ_N];
    int len, rate, swing;                                           /* steps; rate: SQ_RATE's index; swing 50..100 % */
    int a_on, a_mode, a_rate, a_gate, a_swing, a_prob;              /* the arpeggiator */
} sq_t;
static sq_t SQ;
enum { AM_UP, AM_DOWN, AM_UPDOWN, AM_DOWNUP, AM_RANDOM, AM_N };
#define SQ_NRATE 9
static const float SQ_RATE[SQ_NRATE] = {1.0f, 2.0f / 3.0f, 0.5f, 1.0f / 3.0f, 0.25f, 1.0f / 6.0f, 0.125f, 1.0f / 12.0f, 0.0625f};   /* quarters */

static void sq_default(void)        /* a new sound's pattern: 16 steps of 1/16 (accents and slides), the arpeggiator off */
{
    static const int8_t N[16] = {0, 0, 12, 0, 3, -1, 15, 3, 7, 0, 10, 12, 0, -1, 5, -2};
    static const uint8_t A[16] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1};
    static const uint8_t S[16] = {0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, 0, 1};
    int k;
    memset(&SQ, 0, sizeof SQ);
    for (k = 0; k < SQ_N; k++) { st_clear(&SQ.st[k]); SQ.st[k].vel = 100; SQ.st[k].len = SQ_LEN_DEF; }
    for (k = 0; k < 16; k++) {
        sqstep_t *s = &SQ.st[k];
        if (N[k] == -1 && !S[k]) continue;
        s->n[0] = (int8_t)(36 + N[k]); s->vel = A[k] ? 127 : 102; s->fl = (uint8_t)((A[k] ? SF_ACC : 0) | (S[k] ? SF_SLIDE : 0));
    }
    SQ.len = 16; SQ.rate = 4; SQ.swing = 50;
    SQ.a_mode = AM_UP; SQ.a_rate = 4; SQ.a_gate = 50; SQ.a_swing = 50; SQ.a_prob = 100;
}

/* the settings saved with the sound (fmx_store.c), and kept in their ranges whatever a file holds */
#define SQ_NI 9
static const char *const SQ_KEY[SQ_NI] = {"sqlen", "sqrate", "sqswing", "arpon", "arpmode", "arprate", "arpgate", "arpswing", "arpprob"};
static int *const SQ_INT[SQ_NI] = {&SQ.len, &SQ.rate, &SQ.swing, &SQ.a_on, &SQ.a_mode, &SQ.a_rate, &SQ.a_gate, &SQ.a_swing, &SQ.a_prob};
static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
static void sq_fix(void)
{
    static const int LO[SQ_NI] = {1, 0, 50, 0, 0, 0, 1, 50, 0}, HI[SQ_NI] = {SQ_N, SQ_NRATE - 1, 100, 1, AM_N - 1, SQ_NRATE - 1, 150, 100, 100};
    int k;
    for (k = 0; k < SQ_NI; k++) *SQ_INT[k] = clampi(*SQ_INT[k], LO[k], HI[k]);
    for (k = 0; k < SQ_N; k++) {
        sqstep_t *t = &SQ.st[k];
        int8_t m[SQ_P]; int j, c = 0;
        for (j = 0; j < SQ_P; j++) if (t->n[j] >= 0) m[c++] = t->n[j];   /* (the notes packed from n[0]) */
        for (j = 0; j < SQ_P; j++) t->n[j] = j < c ? m[j] : -1;
        t->vel = (uint8_t)clampi(t->vel, 1, 127); t->len = (uint8_t)clampi(t->len, 0, SQ_NLEN - 1); t->fl &= SF_SLIDE | SF_ACC;
    }
}

#ifdef FMX_SQ_TRACE                                 /* (tests: the notes the sequencer and arpeggiator send, in a ring read from a RAM dump) */
static volatile uint32_t sq_tr[256]; static volatile uint32_t sq_trn;
static uint32_t sq_samp;
#define SQ_TR(on, n, v) (sq_tr[sq_trn++ & 255u] = sq_samp << 12 | (uint32_t)(on) << 11 | (uint32_t)((v) & 7) << 8 | (uint32_t)(n & 255))
static void tr_on(int n, float v, int a, int s) { SQ_TR(1, n, (int)(v * 7.0f)); synth_note_on_now(n, v, a, s); }
static void tr_off(int n) { SQ_TR(0, n, 0); synth_note_off_now(n); }
#define synth_note_on_now tr_on
#define synth_note_off_now tr_off
#endif
/* ---- the UI's requests, for the render */
enum { IQ_ON, IQ_OFF, IQ_PLAY, IQ_STOP, IQ_REST, IQ_CLK, IQ_START, IQ_CONT, IQ_XSTOP, IQ_PANIC, IQ_CLEAR };
typedef struct { uint8_t type, note, vel; int32_t arg; } iqev_t;
static iqev_t iq[64];
static volatile unsigned iqw, iqr;
static void iq_push(int type, int note, int vel, int32_t arg)
{
    iqev_t *e = &iq[iqw & 63u];
    if (iqw - iqr >= 64u) return;
    e->type = (uint8_t)type; e->note = (uint8_t)note; e->vel = (uint8_t)vel; e->arg = arg;
    iqw = iqw + 1u;
}

/* ---- the state (the render's; the UI reads it to draw) */
static volatile int sq_play, sq_rec, sq_pos = -1, sq_sel;   /* playing; recording; the step sounding; the step selected (STEP) */
static float sq_q;                                   /* now, in quarters (from 0 to SQ_WRAP) */
#ifndef FMX_SQ_TRACE
static uint32_t sq_samp;                             /* samples rendered */
#endif
#define SQ_WRAP 64.0f
typedef struct { int8_t note; float t; } sqoff_t;    /* a note to end at time t */
#define NOFF 32                                      /* (4 notes, long ones: several steps of them sounding) */
typedef struct {
    float org, next;                                 /* the grid's origin; the next step's time */
    int k;                                           /* the next step's number (its parity: swing) */
    sqoff_t off[NOFF];
} sqplayer_t;
static sqplayer_t ps, pa;                            /* the sequencer's, the arpeggiator's */
static int ps_hold = -1;                             /* the sequencer's note held into a slide */
static int8_t ah[16]; static uint8_t av[16]; static int an;   /* the arpeggiator's notes held, in the order played */
static int8_t ap[32]; static int apn, ai, a_dirty, a_was, a_run;
static uint32_t sq_rs = 0x9e3779b9u;
static uint32_t sq_rand(void) { sq_rs ^= sq_rs << 13; sq_rs ^= sq_rs >> 17; sq_rs ^= sq_rs << 5; return sq_rs; }
/* the MIDI clock */
static int32_t ck_tick = -1;                         /* clocks since START (24 a quarter) */
static uint32_t ck_last, ck_seen = 0x80000000u;      /* the last clock's time (samples); when one came last */
static float ck_per;                                 /* samples between clocks, smoothed */
static int ck_wait;                                  /* START: the next clock is the first step */
static int ext_on(void) { return sq_samp - ck_seen < 22050u && ck_per > 0.0f; }
/* recording */
typedef struct { int8_t note; uint8_t idx; float t; } rchold_t;   /* a key held, recorded: its step, when it began (live) */
static rchold_t rc_h[8]; static int rc_n;
static int rc_step;                                  /* step by step: the step the chord held goes on */
static uint16_t rc_stamp[SQ_N];                      /* live: the pass (step number) a step was last written on */

static float step_time(const sqplayer_t *p, int k, float d, int swing)
{
    float t = p->org + (float)k * d;
    if (k & 1) { float s = (2.0f * (float)swing / 100.0f - 1.0f) * d; t += s < 0.95f * d ? s : 0.95f * d; }
    return t;
}
static void off_add(sqplayer_t *p, int note, float t)
{
    int k, j = 0;
    for (k = 0; k < NOFF; k++) if (p->off[k].note == note) { p->off[k].t = t; return; }
    for (k = 0; k < NOFF; k++) if (p->off[k].note < 0) { j = k; break; } else if (p->off[k].t < p->off[j].t) j = k;
    if (p->off[j].note >= 0) synth_note_off_now(p->off[j].note);      /* (no room: the earliest ends now) */
    p->off[j].note = (int8_t)note; p->off[j].t = t;
}
static void off_cancel(sqplayer_t *p, int note) { int k; for (k = 0; k < NOFF; k++) if (p->off[k].note == note) p->off[k].note = -1; }
static void off_all(sqplayer_t *p) { int k; for (k = 0; k < NOFF; k++) if (p->off[k].note >= 0) { synth_note_off_now(p->off[k].note); p->off[k].note = -1; } }
static void player_reset(sqplayer_t *p) { int k; memset(p, 0, sizeof *p); for (k = 0; k < NOFF; k++) p->off[k].note = -1; }

static void rec_live(int note, int vel, int acc, float t, float lq);
/* ---- the arpeggiator */
static void arp_build(void)
{
    int8_t s[16];
    int m = an, i, j;
    memcpy(s, ah, (size_t)m);
    for (i = 1; i < m; i++) { int8_t v = s[i]; for (j = i; j > 0 && s[j - 1] > v; j--) s[j] = s[j - 1]; s[j] = v; }
    apn = 0;
    switch (SQ.a_mode) {
    default:
    case AM_UP: for (i = 0; i < m; i++) ap[apn++] = s[i]; break;
    case AM_DOWN: for (i = m - 1; i >= 0; i--) ap[apn++] = s[i]; break;
    case AM_UPDOWN: for (i = 0; i < m; i++) ap[apn++] = s[i]; for (i = m - 2; i > 0; i--) ap[apn++] = s[i]; break;
    case AM_DOWNUP: for (i = m - 1; i >= 0; i--) ap[apn++] = s[i]; for (i = 1; i < m - 1; i++) ap[apn++] = s[i]; break;
    case AM_RANDOM:                                   /* RANDOM ONCE: shuffled when the notes held change, then repeated */
        for (i = 0; i < m; i++) ap[apn++] = s[i];
        for (i = m - 1; i > 0; i--) { int8_t v; j = (int)(sq_rand() % (uint32_t)(i + 1)); v = ap[i]; ap[i] = ap[j]; ap[j] = v; }
        break;
    }
    if (apn) ai %= apn;
    a_dirty = 0;
}
static int arp_vel(int note) { int k; for (k = 0; k < an; k++) if (ah[k] == note) return av[k]; return 100; }
static void arp_add(int note, int vel)
{
    int k;
    for (k = 0; k < an; k++) if (ah[k] == note) return;
    if (an >= 16) return;
    ah[an] = (int8_t)note; av[an] = (uint8_t)vel; an++; a_dirty = 1;
    if (an == 1 && !a_run) {                           /* the first note: the arpeggio starts */
        float d = SQ_RATE[SQ.a_rate];
        a_run = 1; ai = 0;
        if (sq_play || ext_on()) {                     /* on the sequencer's grid (or the clock's): from its next step */
            pa.org = sq_play ? ps.org : 0.0f;
            pa.k = (int)ceilf((sq_q - pa.org) / d - 0.001f); if (pa.k < 0) pa.k = 0;
        } else { pa.org = sq_q; pa.k = 0; }
        pa.next = step_time(&pa, pa.k, d, SQ.a_swing);
    }
}
static void arp_remove(int note)
{
    int k, j;
    for (k = 0; k < an; k++) if (ah[k] == note) { for (j = k; j + 1 < an; j++) { ah[j] = ah[j + 1]; av[j] = av[j + 1]; } an--; a_dirty = 1; break; }
    if (!an) a_run = 0;
}
static void arp_step(void)
{
    float d = SQ_RATE[SQ.a_rate], t = pa.next;
    pa.k++;
    pa.next = step_time(&pa, pa.k, d, SQ.a_swing);
    if (a_dirty) arp_build();
    if (!apn) return;
    {
        int n = ap[ai % apn];
        ai = (ai + 1) % apn;
        if (SQ.a_prob < 100 && (int)(sq_rand() % 100u) >= SQ.a_prob) return;   /* PROBABILITY: this step is silent */
        off_cancel(&pa, n);
        synth_note_on_now(n, (float)arp_vel(n) / 127.0f, 0, 0);
        off_add(&pa, n, t + d * (float)SQ.a_gate / 100.0f);
        if (sq_rec && sq_play) rec_live(n, arp_vel(n), 0, t, d * (float)SQ.a_gate / 100.0f);   /* recording the arpeggio */
    }
}

/* ---- the sequencer */
static void seq_stop(void)
{
    off_all(&ps);
    if (ps_hold >= 0) { synth_note_off_now(ps_hold); ps_hold = -1; }
    sq_play = 0; sq_pos = -1;
}
static void seq_start(int at_once)
{
    seq_stop();
    player_reset(&ps);
    memset(rc_stamp, 0xff, sizeof rc_stamp);
    ps.org = at_once || !ext_on() ? sq_q : ceilf(sq_q - 0.001f);   /* with the MIDI clock: from the next beat */
    ps.k = 0; ps.next = ps.org;
    sq_play = 1;
}
static void seq_step(void)
{
    float d = SQ_RATE[SQ.rate], t = ps.next;
    int len = SQ.len < 1 ? 1 : SQ.len > SQ_N ? SQ_N : SQ.len, kk = ps.k, i = kk % len, c, j;
    sqstep_t *s = &SQ.st[i];
    const sqstep_t *nx = &SQ.st[(i + 1) % len];
    ps.k++;
    ps.next = step_time(&ps, ps.k, d, SQ.swing);
    sq_pos = i;
    if (sq_rec) {
        if (rc_stamp[i] == (uint16_t)kk) return;       /* written on this pass already: it sounded as it was played */
        if (SQ.a_on && a_run) { st_clear(s); s->fl = 0; if (ps_hold >= 0) { synth_note_off_now(ps_hold); ps_hold = -1; } return; }   /* (the arpeggio recorded: a rest where it plays nothing) */
    }
    c = st_cnt(s);
    if (!c) { if (ps_hold >= 0) { synth_note_off_now(ps_hold); ps_hold = -1; } return; }
    if (c == 1) {                                      /* one note: it can slide from the one before, or into the next */
        int n = s->n[0], sl = (s->fl & SF_SLIDE) && ps_hold >= 0, prev = ps_hold;
        if (prev >= 0 && !sl) { synth_note_off_now(prev); prev = -1; }
        off_cancel(&ps, n);
        synth_note_on_now(n, (float)s->vel / 127.0f, (s->fl & SF_ACC) != 0, sl);
        if (prev >= 0 && prev != n) synth_note_off_now(prev);
        ps_hold = -1;
        if (st_cnt(nx) == 1 && (nx->fl & SF_SLIDE)) ps_hold = n;   /* the next one slides from it: held until then */
        else off_add(&ps, n, t + SQ_LEN[s->len]);
        return;
    }
    if (ps_hold >= 0) { synth_note_off_now(ps_hold); ps_hold = -1; }
    for (j = 0; j < c; j++) {                          /* a chord */
        off_cancel(&ps, s->n[j]);
        synth_note_on_now(s->n[j], (float)s->vel / 127.0f, (s->fl & SF_ACC) != 0, 0);
        off_add(&ps, s->n[j], t + SQ_LEN[s->len]);
    }
}

/* ---- the notes played */
static int sq_nearest(float t, int *kk)               /* live: the step nearest time t (its number, kk; its index) */
{
    float d = SQ_RATE[SQ.rate];
    int len = SQ.len < 1 ? 1 : SQ.len > SQ_N ? SQ_N : SQ.len, k = ps.k - 1;
    if (k < 0) k = 0;
    if (t - step_time(&ps, k, d, SQ.swing) > 0.5f * d) k++;
    *kk = k;
    return k % len;
}
static void rec_live(int note, int vel, int acc, float t, float lq)   /* lq: how long, quarters; < 0 when the key's release sets it */
{
    int kk, i = sq_nearest(t, &kk);
    sqstep_t *s = &SQ.st[i];
    vel = vel < 1 ? 1 : vel > 127 ? 127 : vel;
    if (rc_stamp[i] != (uint16_t)kk) {                 /* the first note of this pass here: what the step held goes */
        rc_stamp[i] = (uint16_t)kk;
        st_clear(s); s->vel = (uint8_t)vel; s->fl = acc ? SF_ACC : 0; s->len = 0;
    } else if (vel > s->vel) s->vel = (uint8_t)vel;
    st_add(s, note);
    if (lq >= 0.0f) { int g = sq_len_of(lq); if (g > s->len) s->len = (uint8_t)g; }
    else if (rc_n < 8) { rc_h[rc_n].note = (int8_t)note; rc_h[rc_n].idx = (uint8_t)i; rc_h[rc_n].t = t; rc_n++; }
}
static void rec_on(int note, int vel, int acc)
{
    int len = SQ.len < 1 ? 1 : SQ.len > SQ_N ? SQ_N : SQ.len;
    sqstep_t *s;
    if (sq_play) {                                     /* live (the arpeggiator on: what it plays is recorded instead) */
        if (!SQ.a_on) rec_live(note, vel, acc, sq_q, -1.0f);
        return;
    }
    vel = vel < 1 ? 1 : vel > 127 ? 127 : vel;
    if (!rc_n) {                                       /* step by step: a new chord on the selected step, then the next */
        rc_step = sq_sel < 0 || sq_sel >= len ? 0 : sq_sel;
        sq_sel = (rc_step + 1) % len;
        s = &SQ.st[rc_step];
        st_clear(s); s->vel = (uint8_t)vel; s->fl = acc ? SF_ACC : 0; s->len = (uint8_t)sq_len_of(0.5f * SQ_RATE[SQ.rate]);
    } else { s = &SQ.st[rc_step]; if (vel > s->vel) s->vel = (uint8_t)vel; }
    st_add(s, note);
    if (rc_n < 8) { rc_h[rc_n].note = (int8_t)note; rc_h[rc_n].idx = (uint8_t)rc_step; rc_h[rc_n].t = -1.0f; rc_n++; }
}
static void rec_off(int note)
{
    int k;
    for (k = 0; k < rc_n; k++) if (rc_h[k].note == note) break;
    if (k == rc_n) return;
    if (rc_h[k].t >= 0.0f && sq_play) {                /* live: the step's LEN, how long the note was held (the longest of a chord) */
        float l = sq_q - rc_h[k].t;
        sqstep_t *s = &SQ.st[rc_h[k].idx];
        int g;
        if (l < 0.0f) l += SQ_WRAP;
        g = sq_len_of(l);
        if (g > s->len) s->len = (uint8_t)g;
    }
    rc_h[k] = rc_h[--rc_n];
}
static void sq_in_on(int note, int vel, int acc)
{
    if (sq_rec) rec_on(note, vel, acc);
    if (SQ.a_on) arp_add(note, vel);
    else synth_note_on_now(note, (float)vel / 127.0f, acc, 0);
}
static void sq_in_off(int note)
{
    rec_off(note);                                     /* (REC turned off with a key held: the key is let go of all the same) */
    if (SQ.a_on) arp_remove(note);
    else synth_note_off_now(note);
}

static void sq_wrap(void)
{
    int k;
    sq_q -= SQ_WRAP; ps.org -= SQ_WRAP; ps.next -= SQ_WRAP; pa.org -= SQ_WRAP; pa.next -= SQ_WRAP;
    for (k = 0; k < rc_n; k++) if (rc_h[k].t >= 0.0f) rc_h[k].t -= SQ_WRAP;
    for (k = 0; k < NOFF; k++) { ps.off[k].t -= SQ_WRAP; pa.off[k].t -= SQ_WRAP; }
}
static void ck_clock(int32_t age)
{
    uint32_t t = sq_samp - (uint32_t)(age > 0 ? age : 0), dt = t - ck_last;
    int was = sq_samp - ck_seen < 22050u;
    if (!was) ck_tick = (int32_t)(sq_q * 24.0f) - 1;   /* a clock again after none: it counts on from where the time is */
    if (was && dt >= 300u && dt <= 6000u) ck_per = ck_per > 0.0f ? ck_per + 0.15f * ((float)dt - ck_per) : (float)dt;
    ck_last = t; ck_seen = sq_samp;
    if (ck_per <= 0.0f) return;
    ck_tick++;
    if (ck_wait) {                                     /* START: this clock is the first step */
        ck_wait = 0; ck_tick = 0;
        sq_q = (float)(sq_samp - t) / (24.0f * ck_per);
        seq_start(1); ps.org = ps.next = 0.0f;
        return;
    }
    if (ck_tick >= 24 * (int)SQ_WRAP) { ck_tick -= 24 * (int)SQ_WRAP; sq_wrap(); }
    {   /* where the clock says we are: drawn towards it */
        float qt = (float)ck_tick / 24.0f + (float)(sq_samp - t) / (24.0f * ck_per), e = qt - sq_q;
        if (e > 0.5f * SQ_WRAP) e -= SQ_WRAP; else if (e < -0.5f * SQ_WRAP) e += SQ_WRAP;
        sq_q += e > 0.25f || e < -0.25f ? e : 0.5f * e;
    }
    {   /* TEMPO follows the clock (the synced LFOs and delays with it) */
        float b = 44100.0f * 60.0f / (24.0f * ck_per);
        if (b >= 20.0f && b <= 300.0f && (b - g_bpm > 0.3f || g_bpm - b > 0.3f)) g_bpm += 0.25f * (b - g_bpm);
    }
}

/* ---- the metronome (CLICK: OFF, REC: while recording, ON: while playing): a click each quarter from the sequence's
 * start, higher on the first of four; mixed into the output after each piece (sq_post), nothing added when silent */
enum { MT_OFF, MT_REC, MT_ON, MT_N };
static int mt_mode = MT_REC, mt_lvl = 50;             /* (the device's settings: fmx_store.c prefs) */
static int mt_at = -1, mt_left;                       /* a click starting this piece at frame mt_at; samples left */
static float mt_c, mt_s, mt_cr, mt_sr, mt_a;
static void mt_check(float q1, int n)
{
    float b, tb;
    mt_at = -1;
    if (!sq_play || ck_wait || mt_mode == MT_OFF || (mt_mode == MT_REC && !sq_rec) || q1 <= sq_q) return;
    b = ceilf(sq_q - ps.org); tb = ps.org + b;
    if (b < 0.0f || tb >= q1) return;
    mt_at = (int)((tb - sq_q) / (q1 - sq_q) * (float)n); if (mt_at >= n) mt_at = n - 1;
    {   int acc = ((int)b & 3) == 0;
        float w = 6.2831853f * (acc ? 2000.0f : 1000.0f) / 44100.0f;
        mt_cr = cosf(w); mt_sr = sinf(w);
    }
}
static void sq_post(int32_t *o, int n)
{
    int i = 0;
    if (mt_at >= 0) { i = mt_at; mt_at = -1; mt_c = 1.0f; mt_s = 0.0f; mt_a = (float)mt_lvl * (0.25f * 8388607.0f / 100.0f); mt_left = 1800; }
    else if (mt_left <= 0) return;
    for (; i < n && mt_left > 0; i++, mt_left--) {
        float c = mt_c * mt_cr - mt_s * mt_sr, s = mt_s * mt_cr + mt_c * mt_sr;
        int32_t v = (int32_t)(mt_a * s), l = o[2 * i] + v, r = o[2 * i + 1] + v;
        mt_c = c; mt_s = s; mt_a *= 0.9965f;              /* (about 6.5 ms to fall by e: 40 ms to silence) */
        o[2 * i] = l > 8388607 ? 8388607 : l < -8388607 ? -8388607 : l;
        o[2 * i + 1] = r > 8388607 ? 8388607 : r < -8388607 ? -8388607 : r;
    }
}

/* the render's clock: before each piece of a block (n frames) */
static void sq_clock(int n)
{
    int guard;
    while (iqr != iqw) {
        const iqev_t *e = &iq[iqr & 63u];
        switch (e->type) {
        case IQ_ON: sq_in_on(e->note, e->vel, e->vel >= 120); break;
        case IQ_OFF: sq_in_off(e->note); break;
        case IQ_PLAY: seq_start(0); break;
        case IQ_STOP: seq_stop(); break;
        case IQ_REST: if (sq_rec && !sq_play) { int len = SQ.len < 1 ? 1 : SQ.len; int i = sq_sel < 0 || sq_sel >= len ? 0 : sq_sel; st_clear(&SQ.st[i]); sq_sel = (i + 1) % len; } break;
        case IQ_CLEAR: {                               /* CLEAR: every step a rest (here, not in the UI: the recorder writes them) */
            int i;
            for (i = 0; i < SQ_N; i++) { st_clear(&SQ.st[i]); SQ.st[i].vel = 100; SQ.st[i].len = SQ_LEN_DEF; SQ.st[i].fl = 0; }
            memset(rc_stamp, 0xff, sizeof rc_stamp); rc_n = 0; sq_sel = 0;
            if (ps_hold >= 0) { synth_note_off_now(ps_hold); ps_hold = -1; }
            break;
        }
        case IQ_CLK: ck_clock(e->arg); break;
        case IQ_START: ck_wait = 1; ck_tick = -1; seq_stop(); break;
        case IQ_CONT:                                  /* CONTINUE: on from the next step of the grid it had */
            if (!sq_play) { float d = SQ_RATE[SQ.rate]; sq_play = 1; ps.k = (int)ceilf((sq_q - ps.org) / d - 0.001f); if (ps.k < 0) ps.k = 0; ps.next = step_time(&ps, ps.k, d, SQ.swing); }
            break;
        case IQ_XSTOP: ck_wait = 0; seq_stop(); break;
        case IQ_PANIC: if (e->arg) seq_stop(); off_all(&pa); an = 0; a_run = 0; a_dirty = 1; synth_all_off_now(); break;
        }
        iqr = iqr + 1u;
    }
    if (SQ.a_on != a_was) {                            /* the arpeggiator switched: what it or the keys held ends */
        a_was = SQ.a_on;
        off_all(&pa); an = 0; a_run = 0; a_dirty = 1;
        synth_all_off_now();
        if (ps_hold >= 0) ps_hold = -1;
    }
    {
        float q1 = sq_q + (float)n * (ext_on() ? 1.0f / (24.0f * ck_per) : g_bpm / (60.0f * 44100.0f));
        if (ck_wait) q1 = sq_q;                        /* (waiting for START's first clock) */
        mt_check(q1, n);                               /* (from where the time is: before steps that start it) */
        for (guard = 0; guard < 64; guard++) {         /* everything due before the piece ends, in time order */
            float tm = q1;
            int kind = 0, k;
            sqplayer_t *pl[2] = {&ps, &pa};
            for (k = 0; k < 2; k++) {
                int j;
                for (j = 0; j < NOFF; j++) if (pl[k]->off[j].note >= 0 && pl[k]->off[j].t < tm) { tm = pl[k]->off[j].t; kind = 10 + k * NOFF + j; }
            }
            if (sq_play && ps.next < tm) { tm = ps.next; kind = 1; }
            if (a_run && pa.next < tm) { tm = pa.next; kind = 2; }
            if (!kind) break;
            if (kind == 1) seq_step();
            else if (kind == 2) arp_step();
            else { sqoff_t *o = &pl[(kind - 10) / NOFF]->off[(kind - 10) % NOFF]; synth_note_off_now(o->note); o->note = -1; }
        }
        sq_q = q1;
        if (!ext_on() && sq_q >= SQ_WRAP) sq_wrap();
        if (ext_on() && sq_q >= 2.0f * SQ_WRAP) sq_wrap();   /* (the clock wraps it; this only if clocks are lost) */
    }
    sq_samp += (uint32_t)n;
}
static void sq_reset(void)          /* (ravel_start) */
{
    player_reset(&ps); player_reset(&pa);
    an = 0; a_run = 0; a_dirty = 1; a_was = SQ.a_on; ps_hold = -1; sq_play = 0; sq_pos = -1; rc_n = 0;
    memset(rc_stamp, 0xff, sizeof rc_stamp);
}
