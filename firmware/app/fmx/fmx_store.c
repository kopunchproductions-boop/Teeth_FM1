/* SPDX-License-Identifier: GPL-3.0-only */
/* Saving sounds. A user sound is a short text, one setting a line (name=value: floats as their 32 bits in hex, so
 * they come back exactly, whole numbers in decimal), in one of the 48 project slots of Ravel's storage (32 KB each
 * on the FM-1, a sound takes about 9). Settings are found by name (fmx_fields.h, generated from the structs), so a
 * sound saved now still loads after the synth gains or loses a setting: what is missing keeps the INIT value.
 *
 *   FMX 1
 *   name=ACID LINE
 *   sample=0
 *   bpm=42f00000
 *   wf1=0
 *   pw1=3f000000
 *   ...
 *
 * The device's own settings (MIDI channel, program change, the preset CC) are kept apart (plat_prefs). */
#include "fmx_fields.h"

#define NUSER 48                        /* user sounds U01..U48: project slots 1..48 */
#define NAME_LEN 12
#define STORE_MAX (12u * 1024u)                /* a sound is about 8.5 KB of text */

static char user_name[NUSER][NAME_LEN + 1];
static uint8_t user_used[NUSER];
#ifndef FMX_RAMBSS
#define FMX_RAMBSS
#endif
static char store_buf[STORE_MAX] FMX_RAMBSS;    /* (test19: in the main RAM on the FM-1, as the menus' tables: the pool is the sound's, and its code) */

static int put_s(char *b, int n, int max, const char *s) { while (*s && n < max - 1) b[n++] = *s++; return n; }
static int put_u(char *b, int n, int max, uint32_t v, int hex)
{
    char t[12]; int k = 0;
    do { uint32_t d = hex ? v & 15u : v % 10u; t[k++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); v = hex ? v >> 4 : v / 10u; } while (v || (hex && k < 8));
    while (k && n < max - 1) b[n++] = t[--k];
    return n;
}
static int put_i(char *b, int n, int max, int v) { if (v < 0) { if (n < max - 1) b[n++] = '-'; v = -v; } return put_u(b, n, max, (uint32_t)v, 0); }

/* the sound being played (P, C) as text; returns its length */
static int sound_encode(const char *name, char *b, int max)
{
    int n = 0, k;
    n = put_s(b, n, max, "FMX 1\nname=");
    n = put_s(b, n, max, name);
    n = put_s(b, n, max, "\nsample=");
    n = put_i(b, n, max, smp_index(P.gsmp));
    n = put_s(b, n, max, "\nbpm=");
    { union { float f; uint32_t u; } v = {g_bpm}; n = put_u(b, n, max, v.u, 1); }
    for (k = 0; k < SQ_NI; k++) { n = put_s(b, n, max, "\n"); n = put_s(b, n, max, SQ_KEY[k]); n = put_s(b, n, max, "="); n = put_i(b, n, max, *SQ_INT[k]); }
    n = put_s(b, n, max, "\nsq3=");                 /* the steps up to the last with a note: its four notes (ff: none), then
                                                      * velocity, flags (two hex digits each) and LEN (four: SQ_LEN's index) */
    {
        int last = SQ_N;
        while (last > 0 && SQ.st[last - 1].n[0] < 0) last--;
        for (k = 0; k < last; k++) {
            const sqstep_t *t = &SQ.st[k];
            n = put_u(b, n, max, (uint32_t)(uint8_t)t->n[0] << 24 | (uint32_t)(uint8_t)t->n[1] << 16 | (uint32_t)(uint8_t)t->n[2] << 8 | (uint8_t)t->n[3], 1);
            n = put_u(b, n, max, (uint32_t)t->vel << 24 | (uint32_t)t->fl << 16 | t->len, 1);
        }
    }
    for (k = 0; k < FMX_NFIELDS; k++) {
        const fmx_field_t *f = &FMX_FIELDS[k];
        const uint8_t *p = (const uint8_t *)(f->chain ? (const void *)&C : (const void *)&P) + f->off;
        n = put_s(b, n, max, "\n");
        n = put_s(b, n, max, f->key);
        n = put_s(b, n, max, "=");
        if (f->isint) { int v; memcpy(&v, p, 4); n = put_i(b, n, max, v); }
        else { uint32_t v; memcpy(&v, p, 4); n = put_u(b, n, max, v, 1); }
    }
    n = put_s(b, n, max, "\n");
    return n < max - 1 ? n : -1;           /* (did not fit) */
}

static uint32_t get_hex(const char *s, const char *e) { uint32_t v = 0; for (; s < e; s++) { int c = *s; v = v << 4 | (uint32_t)(c >= 'a' ? c - 'a' + 10 : c >= 'A' ? c - 'A' + 10 : c - '0'); } return v; }
static int get_int(const char *s, const char *e) { int neg = s < e && *s == '-', v = 0; for (s += neg; s < e && *s >= '0' && *s <= '9'; s++) v = v * 10 + (*s - '0'); return neg ? -v : v; }
static int key_is(const char *k, const char *s, const char *e) { for (; s < e && *k; s++, k++) if (*s != *k) return 0; return s == e && !*k; }

/* text -> the sound (P, C), on top of whatever they hold (the caller starts from INIT); the name into name.
 * 0, or -1 if it is not a sound */
static int sound_decode(const char *b, int len, char *name)
{
    const char *p = b, *end = b + len;
    int hint = 0;                          /* (the fields come in the table's order: look there first) */
    if (len < 6 || memcmp(b, "FMX 1\n", 6)) return -1;
    while (p < end) {
        const char *ln = p, *eq, *le;
        while (p < end && *p != '\n') p++;
        le = p; p++;
        for (eq = ln; eq < le && *eq != '='; eq++) ;
        if (eq >= le) continue;
        if (key_is("name", ln, eq)) { int i = 0; const char *s; for (s = eq + 1; s < le && i < NAME_LEN; s++) name[i++] = *s; name[i] = 0; continue; }
        if (key_is("sample", ln, eq)) { int k = get_int(eq + 1, le); P.gsmp = &SMPS[k < 0 || k >= FMX_NSMP ? 0 : k]; continue; }
        if (key_is("sq3", ln, eq) || key_is("sq2", ln, eq) || key_is("sq", ln, eq)) {
            /* (sq: test 20 and 21's, 32 mono steps of 8 hex digits; sq2: test 22's, a gate in % of a step: the length
             * nearest, at the rate read before it) */
            const char *q = eq + 1; int k, two = eq - ln == 3, three = two && ln[2] == '3', w = two ? 16 : 8;
            float d = SQ_RATE[SQ.rate >= 0 && SQ.rate < SQ_NRATE ? SQ.rate : 4] / 100.0f;
            for (k = 0; k < SQ_N; k++) { st_clear(&SQ.st[k]); SQ.st[k].vel = 100; SQ.st[k].len = SQ_LEN_DEF; SQ.st[k].fl = 0; }
            for (k = 0; k < SQ_N && q + w <= le; k++, q += w) {
                uint32_t v = get_hex(q, q + 8); sqstep_t *t = &SQ.st[k];
                if (two) {
                    uint32_t u = get_hex(q + 8, q + 16);
                    t->n[0] = (int8_t)(uint8_t)(v >> 24); t->n[1] = (int8_t)(uint8_t)(v >> 16); t->n[2] = (int8_t)(uint8_t)(v >> 8); t->n[3] = (int8_t)(uint8_t)v;
                    t->vel = (uint8_t)(u >> 24); t->fl = (uint8_t)(u >> 16);
                    t->len = (uint8_t)(three ? (u & 0xffffu) : (uint32_t)sq_len_of(d * (float)(u & 0xffffu)));
                } else { t->n[0] = (int8_t)(uint8_t)(v >> 24); t->vel = (uint8_t)(v >> 16); t->len = (uint8_t)sq_len_of(d * (float)((v >> 8) & 255u)); t->fl = (uint8_t)v; }
            }
            continue;
        }
        { int k, hit = 0; for (k = 0; k < SQ_NI; k++) if (key_is(SQ_KEY[k], ln, eq)) { *SQ_INT[k] = get_int(eq + 1, le); hit = 1; break; } if (hit) continue; }
        if (key_is("bpm", ln, eq)) { union { uint32_t u; float f; } v = {get_hex(eq + 1, le)}; if (v.f >= 20.0f && v.f <= 300.0f) g_bpm = v.f; continue; }
        {
            int k, i;
            for (i = 0; i < FMX_NFIELDS; i++) {
                k = (hint + i) % FMX_NFIELDS;
                if (key_is(FMX_FIELDS[k].key, ln, eq)) {
                    const fmx_field_t *f = &FMX_FIELDS[k];
                    uint8_t *d = (uint8_t *)(f->chain ? (void *)&C : (void *)&P) + f->off;
                    if (f->isint) { int v = get_int(eq + 1, le); memcpy(d, &v, 4); }
                    else { union { uint32_t u; float f; } v = {get_hex(eq + 1, le)}; if (v.f == v.f) memcpy(d, &v.f, 4); }
                    hint = k + 1;
                    break;
                }
            }
        }
    }
    sq_fix();
    return 0;
}

static int user_slot(int u) { return PLAT_PROJ(u); }

static void user_scan(void)               /* which user slots hold a sound, and their names */
{
    int u, n;
    for (u = 0; u < NUSER; u++) {
        user_used[u] = 0; user_name[u][0] = 0;
        n = plat_load(user_slot(u), store_buf, 64);
        if (n >= 6 && !memcmp(store_buf, "FMX 1\nname=", 11)) {
            int i = 0, j;
            for (j = 11; j < 64 && j < n && store_buf[j] != '\n' && i < NAME_LEN; j++) user_name[u][i++] = store_buf[j];
            user_name[u][i] = 0;
            user_used[u] = 1;
        }
    }
}

static int user_save(int u, const char *name)
{
    int n = sound_encode(name, store_buf, (int)sizeof store_buf);
    if (u < 0 || u >= NUSER || n < 0 || plat_save(user_slot(u), store_buf, (uint32_t)n)) return -1;
    memcpy(user_name[u], name, NAME_LEN + 1); user_used[u] = 1;
    return 0;
}

static int user_load(int u, char *name)    /* onto INIT (the caller has set it) */
{
    int n = u >= 0 && u < NUSER ? plat_load(user_slot(u), store_buf, sizeof store_buf) : -1;
    if (n < 0) return -1;
    return sound_decode(store_buf, n < (int)sizeof store_buf ? n : (int)sizeof store_buf, name);
}

/* ---- the device's settings */
typedef struct { uint8_t magic, ch, prg, pcc, eco, click, clvl, mcr; } prefs_t;   /* ch 0 omni, 1..16; prg: program change on; pcc 0 off, 1..127; eco: ECO (proto.c); the metronome (fmx_seq.c) */
static prefs_t PR = {0xF1, 0, 1, 0, 0, MT_REC, 50, 1};
static int pr_ch, pr_prg = 1, pr_pcc, pr_eco, pr_mcr = 1;   /* (as ints, for the controls) */
static uint32_t prefs_due;                 /* a setting changed: saved a moment later (the flash is not written at every detent) */
static void prefs_load(void)
{
    prefs_t t;
    int n = plat_prefs_load(&t, sizeof t);
    if (n >= 4 && t.magic == 0xF1) { if (n < 5) t.eco = 0; if (n < 7) { t.click = MT_REC; t.clvl = 50; } if (n < 8) t.mcr = 1; PR = t; }   /* (before test 26 no LIGHT MOD: on) */   /* (before test 9 no ECO: off; before test 21 no metronome) */
    pr_ch = PR.ch; pr_prg = PR.prg; pr_pcc = PR.pcc; pr_eco = PR.eco != 0;
    mt_mode = PR.click < MT_N ? PR.click : MT_REC; mt_lvl = PR.clvl <= 100 ? PR.clvl : 50;
    pr_mcr = PR.mcr != 0;
    g_eco_req = pr_eco; g_mcr = pr_mcr;
}
static void prefs_save(void)
{
    PR.magic = 0xF1; PR.ch = (uint8_t)pr_ch; PR.prg = (uint8_t)pr_prg; PR.pcc = (uint8_t)pr_pcc; PR.eco = (uint8_t)(pr_eco != 0);
    PR.click = (uint8_t)mt_mode; PR.clvl = (uint8_t)mt_lvl; PR.mcr = (uint8_t)(pr_mcr != 0);
    plat_prefs_save(&PR, sizeof PR);
}
