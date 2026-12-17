/* SPDX-License-Identifier: GPL-3.0-only */
/* The synth's interface on the FM-1: pages of four controls (KNOB 1-4, left to right as on the panel), drawn with the
 * material panel (gui/gui.c), and the buttons that move between them.
 *
 *   SELECT       a page's rows: the top row, the row below it, the second row (and its own lower row)
 *   ALGO         every page in turn (the sequencer's pages: its section of 32 steps; SEQ again, the next page)
 *   EDIT         oscillators (or grains)     SCL       filters and drive
 *   ENV          envelopes                   LFO       LFOs
 *   ARP          the arpeggiator (held: on/off)            FX        effects, EQ, clipper
 *   SEQ          the sequencer (held: everything off)      LFO       LFOs and the modulation matrix
 *   GLO          voice, tempo, AGE, master   HOME      the first page
 *   PRESET       the sounds                  OCT- OCT+ octave
 *   PLAY         the sequencer: play / stop  REC       record into it (stopped: step by step, SEQ a rest;
 *                                                      playing: live); held while a knob turns: MIDI learn;
 *                                                      held, PLAY: the metronome on/off (SEQ: METRONOME)
 *
 * A section's button pressed again goes to its next page. Continuous controls show their value for a moment while
 * turned; selectors always show theirs; on/off parameters are lit buttons, A/B and A/B/C ones toggle switches. */
#include "gui.h"
#include "gui_meter.h"

/* ================================================================== parameters */
enum { PK_LIN, PK_LOG, PK_SQR, PK_INT, PK_ENUM, PK_BOOL, PK_TOG };
enum { U_NONE, U_HZ, U_S, U_MS, U_PCT, U_ST, U_CT, U_DB, U_X, U_OCT, U_CYC, U_BPM, U_PLAIN };

typedef struct par par_t;
struct par {
    const char *name;
    uint8_t kind, unit, bi, n;           /* n: entries of an enum, positions of a toggle (2, 3) */
    float *f; int *i;                     /* the value (one of the two) */
    float lo, hi;
    const char *const *names;
    const int *map;                       /* enum / toggle position -> stored value (0: the position itself) */
    int (*geti)(const par_t *);           /* custom selectors (the filter type, the matrix...) */
    void (*seti)(const par_t *, int);
    float (*getf)(const par_t *);
    void (*setf)(const par_t *, float);
    void *ctx;
    void (*text)(const par_t *, char *, int);   /* a value shown its own way */
    uint8_t uionly;                       /* moves what the screen shows, not the sound (no "edited" mark) */
};

#define POOL_N 352                              /* (pool_check counts what is in use) */
#ifndef FMX_RAMBSS
#define FMX_RAMBSS
#endif
static par_t pool[POOL_N] FMX_RAMBSS;            /* (on the FM-1 in the main RAM: the pool is the sound's) */
static int npool;
static par_t *np(const char *name, int kind) { par_t *p = &pool[npool < POOL_N - 1 ? npool++ : npool]; memset(p, 0, sizeof *p); p->name = name; p->kind = (uint8_t)kind; return p; }
static par_t *pF(const char *nm, float *v, float lo, float hi, int kind, int unit) { par_t *p = np(nm, kind); p->f = v; p->lo = lo; p->hi = hi; p->unit = (uint8_t)unit; p->bi = lo < 0.0f && hi > 0.0f; return p; }
static par_t *pI(const char *nm, int *iv, float *fv, int lo, int hi, int unit) { par_t *p = np(nm, PK_INT); p->i = iv; p->f = fv; p->lo = (float)lo; p->hi = (float)hi; p->unit = (uint8_t)unit; p->bi = lo < 0 && hi > 0; return p; }
static par_t *pE(const char *nm, int *iv, const char *const *names, int n, const int *map) { par_t *p = np(nm, PK_ENUM); p->i = iv; p->names = names; p->n = (uint8_t)n; p->map = map; return p; }
static par_t *pB(const char *nm, int *iv) { par_t *p = np(nm, PK_BOOL); p->i = iv; return p; }
static par_t *pT(const char *nm, int *iv, const char *const *names, int n, const int *map) { par_t *p = np(nm, PK_TOG); p->i = iv; p->names = names; p->n = (uint8_t)n; p->map = map; return p; }

static int par_pos(const par_t *p)                   /* an enum's or toggle's position */
{
    int v, k;
    if (p->geti) return p->geti(p);
    v = *p->i;
    if (!p->map) return v;
    for (k = 0; k < p->n; k++) if (p->map[k] == v) return k;
    return 0;
}
static void par_set_pos(const par_t *p, int k)
{
    if (k < 0) k = 0;
    if (k >= p->n) k = p->n - 1;
    if (p->seti) p->seti(p, k);
    else *p->i = p->map ? p->map[k] : k;
}
static float par_get(const par_t *p)                 /* (an enum with its own selector has no pointer to read: on the FM-1 a NULL read faults) */
{
    if (p->getf) return p->getf(p);
    if (p->f) return *p->f;
    if (p->geti) return (float)p->geti(p);
    return p->i ? (float)*p->i : 0.0f;
}
static void par_put(const par_t *p, float v)
{
    if (v < p->lo) v = p->lo;
    if (v > p->hi) v = p->hi;
    if (p->setf) p->setf(p, v);
    else if (p->kind == PK_INT) { if (p->i) *p->i = (int)lrintf(v); else *p->f = (float)lrintf(v); }
    else *p->f = v;
}
static float par_01(const par_t *p)                   /* where the knob points, 0..1 */
{
    float v = par_get(p);
    switch (p->kind) {
    case PK_LOG: return logf(fmaxf(v, p->lo) / p->lo) / logf(p->hi / p->lo);
    case PK_SQR: return sqrtf(fmaxf(v - p->lo, 0.0f) / (p->hi - p->lo));
    case PK_ENUM: return p->n > 1 ? (float)par_pos(p) / (float)(p->n - 1) : 0.0f;
    default: return (v - p->lo) / (p->hi - p->lo);
    }
}
static void par_from01(const par_t *p, float u)
{
    u = u < 0.0f ? 0.0f : u > 1.0f ? 1.0f : u;
    switch (p->kind) {
    case PK_LOG: par_put(p, p->lo * expf(u * logf(p->hi / p->lo))); break;
    case PK_SQR: par_put(p, p->lo + u * u * (p->hi - p->lo)); break;
    default: par_put(p, p->lo + u * (p->hi - p->lo)); break;
    }
}
/* detents from an encoder: continuous controls move 1/128 of their range a detent (faster when turned fast),
 * whole numbers and selectors one step */
static void par_turn(const par_t *p, int d)
{
    if (!d) return;
    if (p->kind == PK_TOG) { par_set_pos(p, par_pos(p) + (d > 0 ? 1 : -1)); return; }
    if (p->kind == PK_ENUM) { par_set_pos(p, par_pos(p) + d); return; }   /* (every detent a step, however fast) */
    if (p->kind == PK_BOOL) { if (p->seti) p->seti(p, d > 0); else *p->i = d > 0; return; }
    if (p->kind == PK_INT) { par_put(p, par_get(p) + (float)d); return; }
    {
        int a = d < 0 ? -d : d;
        float step = (float)d * (a >= 4 ? 3.0f : a >= 2 ? 1.5f : 1.0f) / 128.0f;
        par_from01(p, par_01(p) + step);
    }
}

/* one float into text: fmt holds literal text and one %f with an optional + and .N (and %%). Worked in float and
 * integers only: on the FM-1 the FPU is single precision, and printf's %f takes a double */
static void fmtf(char *b, size_t n, const char *fmt, float v)
{
    size_t o = 0;
    for (; *fmt && o + 1 < n; fmt++) {
        int plus = 0, prec = 6;
        if (*fmt != '%') { b[o++] = *fmt; continue; }
        fmt++;
        if (*fmt == '%') { b[o++] = '%'; continue; }
        if (*fmt == '+') { plus = 1; fmt++; }
        if (*fmt == '.') { fmt++; prec = 0; while (*fmt >= '0' && *fmt <= '9') prec = prec * 10 + (*fmt++ - '0'); }
        if (prec > 4) prec = 4;
        {
            static const int P10[5] = {1, 10, 100, 1000, 10000};
            char t[16];
            int k = 0, neg = v < 0.0f, d;
            float a = neg ? -v : v;
            uint32_t q;
            if (a > 4.0e5f) a = 4.0e5f;
            q = (uint32_t)lrintf(a * (float)P10[prec]);
            if (q == 0) neg = 0;
            for (d = 0; d < prec; d++) { t[k++] = (char)('0' + q % 10u); q /= 10u; }
            if (prec) t[k++] = '.';
            do { t[k++] = (char)('0' + q % 10u); q /= 10u; } while (q);
            if (neg) t[k++] = '-'; else if (plus) t[k++] = '+';
            while (k && o + 1 < n) b[o++] = t[--k];
        }
        /* (fmt now points at the f) */
    }
    if (n) b[o < n ? o : n - 1] = 0;
}
static int par_bool(const par_t *p) { return p->geti ? p->geti(p) : *p->i != 0; }
static void par_text(const par_t *p, char *b, int n)
{
    float v;
    if (p->text) { p->text(p, b, n); return; }
    if (p->kind == PK_ENUM || p->kind == PK_TOG) { int k = par_pos(p); snprintf(b, (size_t)n, "%s", p->names && k < p->n ? p->names[k] : "?"); return; }
    if (p->kind == PK_BOOL) { snprintf(b, (size_t)n, "%s", par_bool(p) ? "ON" : "OFF"); return; }
    v = par_get(p);
    switch (p->unit) {
    case U_HZ: if (v < 1.0f) fmtf(b, (size_t)n, "%.2f Hz", v); else if (v < 100.0f) fmtf(b, (size_t)n, "%.1f Hz", v); else if (v < 1000.0f) fmtf(b, (size_t)n, "%.0f Hz", v); else fmtf(b, (size_t)n, "%.2f kHz", v / 1000.0f); break;
    case U_S: if (v < 0.01f) fmtf(b, (size_t)n, "%.1f ms", v * 1000.0f); else if (v < 1.0f) fmtf(b, (size_t)n, "%.0f ms", v * 1000.0f); else fmtf(b, (size_t)n, "%.2f s", v); break;
    case U_MS: fmtf(b, (size_t)n, v < 10.0f ? "%.1f ms" : "%.0f ms", v); break;
    case U_PCT: fmtf(b, (size_t)n, "%.0f %%", v * 100.0f); break;
    case U_ST: fmtf(b, (size_t)n, "%+.0f st", v); break;
    case U_CT: fmtf(b, (size_t)n, p->bi ? "%+.0f ct" : "%.0f ct", v); break;
    case U_DB: fmtf(b, (size_t)n, "%+.1f dB", v); break;
    case U_X: fmtf(b, (size_t)n, "x%.2f", v); break;
    case U_OCT: fmtf(b, (size_t)n, "%+.2f oct", v); break;
    case U_CYC: fmtf(b, (size_t)n, "%.2f", v); break;
    case U_BPM: fmtf(b, (size_t)n, "%.0f BPM", v); break;
    case U_PLAIN: fmtf(b, (size_t)n, "%.0f", v); break;
    default: fmtf(b, (size_t)n, p->bi ? "%+.2f" : "%.2f", v); break;
    }
}

/* ================================================================== the names */
static const char *const N_WAVE[] = {"SAW", "PULSE", "TRI", "SINE"};
static const char *const N_NOISE[] = {"WHITE", "PINK", "BROWN", "BRIGHT"};
static const char *const N_OS[] = {"1X", "2X", "4X", "8X"};
static const int M_OS[] = {1, 2, 4, 8};
static const char *const N_DIST[] = {"OFF", "SOFT", "HARD", "TUBE", "FOLD", "FUZZ", "RECT", "CRUSH", "CHEB"};
static const char *const N_SERPAR[] = {"SER", "PAR"};
static const char *const N_SINEWAVE[] = {"SINE", "WAVE"};
static const char *const N_FMSRC[] = {"SINE", "OSC 2"};
static const char *const N_SEMIRAT[] = {"SEMI", "RATIO"};
static const char *const N_POLY[] = {"POLY", "MONO"};
static const char *const N_ENGINE[] = {"SUB", "GRAN"};
static const char *const N_HZBPM[] = {"HZ", "BPM"};
static const char *const N_UNIBI[] = {"UNI", "BI"};
static const int M_UNIBI[] = {0, 1};
static const char *const N_DIVMOD[] = {"STR", "DOT", "TRI"};
static const char *const N_LOOP[] = {"OFF", "A-D", "A-D-R"};
static const char *const N_CHAOS[] = {"FLOW", "STEPS"};
static const char *const N_SLOPE[] = {"12 dB", "24 dB"};
static const int M_SLOPE[] = {12, 24};
static const char *const N_CMODE[] = {"FB +", "FB -", "FF +", "FF -"};
static const char *const N_LFOW[] = {"SINE", "TRI", "SQUARE", "SAW", "IMPULSE", "S&H", "RANDOM", "CUSTOM"};
static const char *const N_FX[] = {"OFF", "CHORUS", "DELAY", "REVERB", "DISPERSE", "OTT"};
static const char *const N_CLOS[] = {"1X", "2X", "4X"};
static const int M_CLOS[] = {1, 2, 4};
static const char *N_SAMPLE[FMX_NSMP];                /* the samples' names, from fmx_samples.h (filled at the start) */
static const char *const N_RATIO[NRAT] = {"1/4", "1/3", "1/2", "2/3", "3/4", "1", "5/4", "4/3", "7/5", "3/2", "2", "5/2", "3", "7/2",
                                          "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14", "15", "16"};
static const char *const N_MSRC[NMS] = {"ENV 1", "ENV 2", "LFO 1", "LFO 2", "VELO", "KEY", "AFTERT", "MODWHL", "RANDOM", "MACRO 1", "MACRO 2", "MACRO 3", "MACRO 4"};
static const char *const N_MDST[NMD] = {"OFF", "PITCH", "PITCH 1", "PITCH 2", "PW 1", "PW 2", "WAVE", "LEVEL 1", "LEVEL 2", "NOISE",
                                        "FM", "AM", "RM", "XM 1>2", "XM 2>1", "DETUNE", "CUTOFF", "CUT 1", "CUT 2", "RES 1", "RES 2",
                                        "F BAL", "DRIVE", "D MIX", "AMP", "LFO1 RT", "LFO2 RT", "ENV1 T", "ENV2 T", "SUSTAIN",
                                        "G POS", "G SCAN", "G SIZE", "G DENS", "G SPRAY", "G JITTER", "G P.RND", "G REV",
                                        "FX1 A", "FX1 B", "FX1 MIX", "FX2 A", "FX2 B", "FX2 MIX", "EQ LOW", "EQ MID", "EQ HIGH", "CLIP DRV"};
/* a destination's name: an effect slot's A and B are named after what they move in the effect it holds now */
static const char *dest_name(int d)
{
    static const char *const A[6] = {"A", "RATE", "TIME", "DECAY", "FREQ", "DEPTH"}, *const B[6] = {"B", "DEPTH", "FEEDBK", "SIZE", "PINCH", "UP"};
    static char b[2][12];
    int k;
    if (d < MD_F1A || d > MD_F2B || d == MD_F1MIX) return d >= 0 && d < NMD ? N_MDST[d] : "?";
    k = d >= MD_F2A;
    {
        int t = C.fx[k].type < 0 || C.fx[k].type > 5 ? 0 : C.fx[k].type, isb = (d - (k ? MD_F2A : MD_F1A)) == 1;
        snprintf(b[isb], sizeof b[0], "FX%d %s", k + 1, isb ? B[t] : A[t]);
        return b[isb];
    }
}
/* the destinations of the engine not in use are passed over (and shown dim where a slot still has one) */
static int dest_ok(int d)
{
    int sub_only = (d >= MD_PITCH1 && d <= MD_DETUNE), gran_only = (d >= MD_GPOS && d <= MD_GREV);
    return P.engine == ENG_GRAN ? !sub_only : !gran_only;
}
static const char *const N_DIVS[NDIV] = {"4 BARS", "2 BARS", "1 BAR", "1/2", "1/4", "1/8", "1/16", "1/32", "1/64", "1/96"};

/* ================================================================== filters: one type selector for type and mode */
typedef struct { int *type, *mode, *slope, *cmode; float *width, *spread, *ratio, *lev2, *damp, *cut, *res, *envmod, *decay, *drive, *hp, *ring; int gran; } fref_t;
static fref_t FR[4];                                  /* filter 1, filter 2, the granular engine's two */
enum { FT_OFF, FT_ACID, FT_LP, FT_BP, FT_HP, FT_NOTCH, FT_DNOTCH, FT_SCREAM, FT_COMB, FT_N };
static const char *const N_FT[FT_N] = {"OFF", "ACID", "LP", "BP", "HP", "NOTCH", "2 NOTCH", "SCREAM", "COMB"};
#define GFT_N 8                                      /* the granular engine's filter types (test28: COMB too) */
static const char *const N_GFT[GFT_N] = {"OFF", "LP", "BP", "HP", "NOTCH", "2 NOTCH", "SCREAM", "COMB"};
static const int GFT_TO_FT[GFT_N] = {FT_OFF, FT_LP, FT_BP, FT_HP, FT_NOTCH, FT_DNOTCH, FT_SCREAM, FT_COMB};
static int ft_of(const fref_t *r)
{
    if (*r->type == F_OFF) return FT_OFF;
    if (*r->type == F_303) return FT_ACID;
    if (*r->type == F_COMB) return FT_COMB;
    switch (*r->mode) { case FM_BP: return FT_BP; case FM_HP: return FT_HP; case FM_NOTCH: return FT_NOTCH; case FM_DNOTCH: return FT_DNOTCH; case FM_SCREAM: return FT_SCREAM; default: return FT_LP; }
}
static void ft_set(fref_t *r, int ft)
{
    static const int modes[FT_N] = {0, 0, FM_LP, FM_BP, FM_HP, FM_NOTCH, FM_DNOTCH, FM_SCREAM, 0};
    *r->type = ft == FT_OFF ? F_OFF : ft == FT_ACID ? F_303 : ft == FT_COMB ? F_COMB : F_SVF;
    if (*r->type == F_SVF) *r->mode = modes[ft];
}
static int ft_geti(const par_t *p)
{
    fref_t *r = p->ctx; int ft = ft_of(r), k;
    if (!r->gran) return ft;
    for (k = 0; k < GFT_N; k++) if (GFT_TO_FT[k] == ft) return k;
    return 0;
}
static void ft_seti(const par_t *p, int k) { fref_t *r = p->ctx; ft_set(r, r->gran ? GFT_TO_FT[k] : k); }

/* ================================================================== custom controls */
static void lfo_wave_seti(const par_t *p, int k)
{   /* CUSTOM keeps the points as they are (the last shape, edited or not) */
    lfo_p *l = p->ctx;
    if (k == LW_CUSTOM) { if (l->np < 2) lfo_preset(l, LW_SINE); l->wave = LW_CUSTOM; }
    else if (k == LW_SH || k == LW_RANDOM) l->wave = k;
    else lfo_preset(l, k);
}

/* ---- the points of an LFO's shape: one is selected, X Y CURVE SMOOTH act on it, POINTS adds or takes away.
 * The list is kept in order of x (two points at one x: a jump, in the order they were); any change makes the
 * wave CUSTOM. */
static int ui_lpt[2];
static lfo_p *lp_of(const par_t *p) { return p->ctx; }
static int lp_k(const lfo_p *l) { return l == &P.lfo[1]; }
static lpt_t *lp_sel(lfo_p *l) { int k = lp_k(l); if (ui_lpt[k] >= l->np) ui_lpt[k] = l->np - 1; if (ui_lpt[k] < 0) ui_lpt[k] = 0; return &l->pt[ui_lpt[k]]; }
static void lp_custom(lfo_p *l) { if (l->np < 2) lfo_preset(l, LW_SINE); l->wave = LW_CUSTOM; }
static void lp_sort(lfo_p *l)                         /* insertion sort by x, the selection follows its point */
{
    int i, j, *sel = &ui_lpt[lp_k(l)];
    for (i = 1; i < l->np; i++)
        for (j = i; j > 0 && l->pt[j - 1].x > l->pt[j].x; j--) {
            lpt_t t = l->pt[j]; l->pt[j] = l->pt[j - 1]; l->pt[j - 1] = t;
            if (*sel == j) *sel = j - 1; else if (*sel == j - 1) *sel = j;
        }
}
static float lp_point_getf(const par_t *p) { lfo_p *l = lp_of(p); lp_sel(l); return (float)(ui_lpt[lp_k(l)] + 1); }
static void lp_point_setf(const par_t *p, float v) { lfo_p *l = lp_of(p); int k = (int)lrintf(v) - 1; ui_lpt[lp_k(l)] = k < 0 ? 0 : k >= l->np ? l->np - 1 : k; }
static void lp_point_text(const par_t *p, char *b, int n) { lfo_p *l = lp_of(p); lp_sel(l); snprintf(b, (size_t)n, "%d / %d", ui_lpt[lp_k(l)] + 1, l->np); }
static float lp_x_getf(const par_t *p) { return lp_sel(lp_of(p))->x; }
static void lp_x_setf(const par_t *p, float v) { lfo_p *l = lp_of(p); lp_custom(l); lp_sel(l)->x = v; lp_sort(l); }
static float lp_y_getf(const par_t *p) { return lp_sel(lp_of(p))->y; }
static void lp_y_setf(const par_t *p, float v) { lfo_p *l = lp_of(p); lp_custom(l); lp_sel(l)->y = v; }
static float lp_c_getf(const par_t *p) { return lp_sel(lp_of(p))->c; }
static void lp_c_setf(const par_t *p, float v) { lfo_p *l = lp_of(p); lp_custom(l); lp_sel(l)->c = v; }
static int lp_smooth_geti(const par_t *p) { return lp_sel(lp_of(p))->smooth != 0; }
static void lp_smooth_seti(const par_t *p, int on) { lfo_p *l = lp_of(p); lp_custom(l); lp_sel(l)->smooth = on; }
static float lp_np_getf(const par_t *p) { return (float)lp_of(p)->np; }
static void lp_np_setf(const par_t *p, float v)
{
    lfo_p *l = lp_of(p);
    int want = (int)lrintf(v), k = lp_k(l);
    lp_custom(l);
    while (l->np < want && l->np < LFO_NP) {          /* a new point in the middle of the widest gap, on the curve */
        int i, at = 0;
        float best = -1.0f, x;
        for (i = 0; i < l->np; i++) {
            float x0 = l->pt[i].x, x1 = i + 1 < l->np ? l->pt[i + 1].x : l->pt[0].x + 1.0f;
            if (x1 - x0 > best) { best = x1 - x0; at = i; }
        }
        x = l->pt[at].x + best * 0.5f;
        if (x >= 1.0f) x -= 1.0f;
        l->pt[l->np] = (lpt_t){x, lfo_shape(l, x), 0.0f, 0};
        ui_lpt[k] = l->np++;
        lp_sort(l);
    }
    while (l->np > want && l->np > 2) {               /* the selected point goes */
        int i, s = ui_lpt[k];
        for (i = s; i + 1 < l->np; i++) l->pt[i] = l->pt[i + 1];
        l->np--;
        if (ui_lpt[k] >= l->np) ui_lpt[k] = l->np - 1;
    }
}
static int lfo_wave_geti(const par_t *p) { return ((lfo_p *)p->ctx)->wave; }
static void engine_seti(const par_t *p, int k);
/* 2 > 1 MOD: FM, AM or RM, one at a time; AMOUNT is the depth of the one chosen (the other two held at 0). The
 * amount carries over a change of mode, by where the knob points. */
static float *mod_field(int m) { return m == 1 ? &P.am : m == 2 ? &P.rm : &P.fm; }
static float mod_u(int m) { float v = *mod_field(m); return m == 0 ? sqrtf(fmaxf(v, 0.0f) / 4.0f) : v; }
static void mod_put(int m, float u) { *mod_field(m) = m == 0 ? 4.0f * u * u : u; }
static int modmode_geti(const par_t *p) { return P.modmode >= 0 && P.modmode < 3 ? P.modmode : 0; }
static void modmode_seti(const par_t *p, int k)
{
    float u = mod_u(modmode_geti(p));
    P.fm = P.am = P.rm = 0.0f;
    P.modmode = k;
    mod_put(k, u);
}
static float modamt_getf(const par_t *p) { return mod_u(modmode_geti(p)); }
static void modamt_setf(const par_t *p, float u) { mod_put(modmode_geti(p), u); }
static void modamt_text(const par_t *p, char *b, int n) { int m = modmode_geti(p); if (m == 0) fmtf(b, (size_t)n, "%.2f cyc", P.fm); else fmtf(b, (size_t)n, "%.0f %%", *mod_field(m) * 100.0f); }
static void mod_fix(void)                           /* a sound from before: the mode is the one with a depth, the others go */
{
    int m = P.modmode >= 0 && P.modmode < 3 ? P.modmode : 0;
    if (*mod_field(m) == 0.0f) m = P.fm != 0.0f ? 0 : P.am != 0.0f ? 1 : P.rm != 0.0f ? 2 : m;
    { float keep = *mod_field(m); P.fm = P.am = P.rm = 0.0f; *mod_field(m) = keep; }
    P.modmode = m;
}
static const char *const N_MODMODE[3] = {"FM", "AM", "RM"};
static int smp_geti(const par_t *p) { return smp_index(P.gsmp); }
static void smp_seti(const par_t *p, int k) { synth_all_off(); P.gsmp = &SMPS[k < 0 ? 0 : k >= FMX_NSMP ? FMX_NSMP - 1 : k]; }
static int ui_msrc, ui_mslot;                         /* the matrix page: which source and which of its four slots */
static int mx_dest_geti(const par_t *p) { return P.mx[ui_msrc][ui_mslot].dest; }
static void mx_dest_seti(const par_t *p, int k)
{
    int cur = P.mx[ui_msrc][ui_mslot].dest, dir = k >= cur ? 1 : -1;
    while (k > 0 && k < NMD && !dest_ok(k)) k += dir;
    if (k < 0 || k >= NMD) return;
    P.mx[ui_msrc][ui_mslot].dest = k;
}
static void mx_dest_text(const par_t *p, char *b, int n) { snprintf(b, (size_t)n, "%s", dest_name(P.mx[ui_msrc][ui_mslot].dest)); }
static float mx_amt_getf(const par_t *p) { return P.mx[ui_msrc][ui_mslot].amt; }
static void mx_amt_setf(const par_t *p, float v) { P.mx[ui_msrc][ui_mslot].amt = v; }
static float bpm_getf(const par_t *p) { return g_bpm; }
static void bpm_setf(const par_t *p, float v) { g_bpm = v; }
static int fxtype_geti(const par_t *p) { return ((fxslot_p *)p->ctx)->type; }
/* Each effect in one slot only (a second delay or reverb would not fit in the FM-1's memory): the other slot's effect is
 * stepped over, in the direction of the turn; at an end, the type stays. */
static void fxtype_seti(const par_t *p, int k)
{
    fxslot_p *s = (fxslot_p *)p->ctx;
    int other = (s == &C.fx[0] ? C.fx[1] : C.fx[0]).type, dir = k >= s->type ? 1 : -1;
    if (k != FX_OFF && k == other) k += dir;
    if (k < 0 || k >= FX_N) return;
    s->type = k;
}
static void fx_fix(void)                            /* a sound from before: the same effect in both slots, the second goes */
{
    if (C.fx[0].type != FX_OFF && C.fx[0].type == C.fx[1].type) C.fx[1].type = FX_OFF;
}

/* ================================================================== pages */
enum { G_OSC, G_FILT, G_ENV, G_LFO, G_ARP, G_FX, G_GLO, G_SEQ, G_N };
static const char *const G_NAME[G_N] = {"OSC", "FILTER", "ENV", "LFO", "ARP", "FX", "GLOBAL", "SEQ"};
enum { SY_NONE, SY_WAVE1, SY_WAVE2, SY_FROUTE, SY_GROUTE, SY_FX, SY_LFO1, SY_LFO2, SY_ENV, SY_MTX, SY_MOD, SY_GRAIN, SY_TEXT, SY_SAVE, SY_MIDI, SY_CCMAP, SY_MACRO, SY_SAMPLE, SY_SEQ };
enum { EN_BOTH, EN_SUB, EN_GRAN };
#define NVAR 9
typedef struct {
    const char *title;
    uint8_t group, sym, engine;
    int (*variant)(void);                             /* pages whose controls follow a selector (a filter's type, an effect...) */
    par_t *c[NVAR][4];
    const char *text;                                 /* SY_TEXT */
    uint8_t edit;                                     /* an LFO's points being edited: the selected one is marked */
    uint8_t row2;                                     /* the second row of the page before it (SELECT turns to it) */
    uint8_t below;                                    /* a row shown in the lower half of the page (or row) before it, in place of the drawing */
    uint8_t drawn;                                    /* (a lower row) no knobs or switches: its drawing shows what its controls set */
    par_t *lo[4];                                     /* controls in the lower half, where the symbol would be (SELECT reaches them) */
    const char *lo_title;
    int (*active)(void);                              /* 0: the module this row belongs to is off: the row is not offered */
} page_t;
#define NPAGES 72
static page_t pages[NPAGES] FMX_RAMBSS;
static int npages;
static page_t *addp(const char *title, int group, int sym, int engine, par_t *a, par_t *b, par_t *c, par_t *d)
{
    page_t *g = &pages[npages < NPAGES - 1 ? npages++ : npages];
    memset(g, 0, sizeof *g);
    g->title = title; g->group = (uint8_t)group; g->sym = (uint8_t)sym; g->engine = (uint8_t)engine;
    g->c[0][0] = a; g->c[0][1] = b; g->c[0][2] = c; g->c[0][3] = d;
    return g;
}
static void var(page_t *g, int v, par_t *a, par_t *b, par_t *c, par_t *d) { g->c[v][0] = a; g->c[v][1] = b; g->c[v][2] = c; g->c[v][3] = d; }

static int v_o2ratio(void) { return P.o2ratio != 0; }
static int v_lfo0(void) { return P.lfo[0].sync != 0; }
static int v_lfo1(void) { return P.lfo[1].sync != 0; }
static int v_f1(void) { return ft_of(&FR[0]); }
static int v_f2(void) { return ft_of(&FR[1]); }
static int v_g1(void) { return ft_of(&FR[2]); }
static int v_g2(void) { return ft_of(&FR[3]); }
static int v_fx0(void) { return C.fx[0].type; }
static int v_fx1(void) { return C.fx[1].type; }

/* a filter's page: TYPE, CUTOFF and RESO, and below them, in place of the drawing, what its type has besides
 * (the type's own envelope amount, decay and drive are not offered: the matrix moves the cutoff) */
static void filter_pages(int k, const char *t1, const char *t2, int group_engine, int (*vf)(void))
{
    fref_t *r = &FR[k];
    par_t *type = pE("TYPE", 0, r->gran ? N_GFT : N_FT, r->gran ? GFT_N : FT_N, 0), *cut, *res, *slope, *width;
    page_t *a, *b;
    int v;
    type->geti = ft_geti; type->seti = ft_seti; type->ctx = r;
    cut = pF("CUTOFF", r->cut, 20.0f, 18000.0f, PK_LOG, U_HZ);
    res = pF("RESO", r->res, 0.0f, 1.0f, PK_LIN, U_PCT);
    slope = pE("SLOPE", r->slope, N_SLOPE, 2, M_SLOPE);
    width = pF("WIDTH", r->width, 0.2f, 6.0f, PK_LOG, U_OCT);
    a = addp(t1, G_FILT, SY_FROUTE, group_engine, type, 0, 0, 0);
    b = addp(t2, G_FILT, SY_FROUTE, group_engine, 0, 0, 0, 0);
    if (r->gran) { a->sym = b->sym = SY_GROUTE; }
    a->variant = b->variant = vf;
    for (v = 1; v < FT_N; v++) var(a, v, type, cut, res, 0);
    var(b, FT_ACID, pF("ACCENT", &P.accamt, 0.0f, 1.0f, PK_LIN, U_PCT), pF("HP", r->hp, 20.0f, 500.0f, PK_LOG, U_HZ), 0, 0);
    var(b, FT_LP, slope, 0, 0, 0);
    var(b, FT_HP, slope, 0, 0, 0);
    var(b, FT_BP, width, slope, 0, 0);
    var(b, FT_NOTCH, width, slope, 0, 0);
    var(b, FT_DNOTCH, width, pF("SPREAD", r->spread, 0.5f, 6.0f, PK_LOG, U_OCT), 0, 0);
    var(b, FT_SCREAM, pF("RATIO", r->ratio, 0.15f, 0.95f, PK_LIN, U_NONE), pF("LEVEL 2", r->lev2, 0.0f, 1.0f, PK_LIN, U_PCT),
        pF("RING", r->ring, 0.0f, 1.0f, PK_LIN, U_PCT), 0);
    var(b, FT_COMB, pE("MODE", r->cmode, N_CMODE, 4, 0), pF("DAMP", r->damp, 300.0f, 20000.0f, PK_LOG, U_HZ), 0, 0);
}

/* the section's first page: the two filters' types and the drive's on the row, and below it their routing, drawn: the
 * drive's place (before both filters, between them in series, after both), series or parallel, and which filter comes
 * first. The lower row's three controls have no knobs on screen: the drawing is what they show. */
static int dpos_get(int *pos, int route) { return *pos == DP_PRE || (*pos == DP_MID && route == RT_PARALLEL) ? 0 : *pos == DP_MID ? 1 : 2; }
static int dpos_geti(const par_t *p) { return dpos_get(p->i, *(int *)p->ctx); }
static void dpos_seti(const par_t *p, int k)
{
    int par = *(int *)p->ctx == RT_PARALLEL, now = dpos_get(p->i, *(int *)p->ctx);
    if (par && k == 1) k = now == 0 ? 2 : 0;          /* in parallel: before or after both */
    *p->i = k == 0 ? DP_PRE : k == 1 ? DP_MID : DP_POST;
}
static void route_seti(const par_t *p, int k)
{   /* to parallel from between the filters: the drive goes after both */
    int *pos = p->ctx;
    *p->i = k;
    if (k == RT_PARALLEL && *pos == DP_MID) *pos = DP_POST;
}
static const char *const N_FPOS[3] = {"DRIVE PRE", "DRIVE MID", "DRIVE POST"};
static const char *const N_FORD[2] = {"F1 > F2", "F2 > F1"};
static const char *const N_FPOST[3] = {"OFF", "FILTER 1", "FILTER 2"};   /* POST FX (test29): the filter that runs after the effects */
static void filter_home(int gran)
{
    par_t *t1 = pE("FILTER 1", 0, gran ? N_GFT : N_FT, gran ? GFT_N : FT_N, 0), *t2 = pE("FILTER 2", 0, gran ? N_GFT : N_FT, gran ? GFT_N : FT_N, 0);
    par_t *pos = pE("POSITION", gran ? &P.gr.gdistpos : &P.distpos, N_FPOS, 3, 0), *rt = pE("ROUTE", gran ? &P.gr.groute : &P.route, N_SERPAR, 2, 0);
    page_t *b;
    t1->geti = t2->geti = ft_geti; t1->seti = t2->seti = ft_seti; t1->ctx = &FR[gran ? 2 : 0]; t2->ctx = &FR[gran ? 3 : 1];
    pos->geti = dpos_geti; pos->seti = dpos_seti; pos->ctx = gran ? &P.gr.groute : &P.route;
    rt->seti = route_seti; rt->ctx = gran ? &P.gr.gdistpos : &P.distpos;
    addp(gran ? "G FILTERS" : "FILTERS", G_FILT, gran ? SY_GROUTE : SY_FROUTE, gran ? EN_GRAN : EN_SUB, t1, t2,
         pE("DRIVE", gran ? &P.gr.gdist : &P.dist, N_DIST, 9, 0), 0);
    b = addp(gran ? "G ROUTING" : "ROUTING", G_FILT, gran ? SY_GROUTE : SY_FROUTE, gran ? EN_GRAN : EN_SUB, pos, rt,
             pE("ORDER", gran ? &P.gr.ginv : &P.finv, N_FORD, 2, 0), pE("POST FX", &P.fpost, N_FPOST, 3, 0));
    b->drawn = 1;
}

static par_t *fx_type_par[2];                       /* the two slots' TYPE selectors */
static void fx_pages(int k)
{
    fxslot_p *s = &C.fx[k];
    par_t *type = pE("TYPE", 0, N_FX, 6, 0);
    page_t *a, *b, *c;
    static const char *const T[2][3] = {{"FX 1", "FX 1  B", "FX 1  C"}, {"FX 2", "FX 2  B", "FX 2  C"}};
    type->geti = fxtype_geti; type->seti = fxtype_seti; type->ctx = s;
    fx_type_par[k] = type;
    a = addp(T[k][0], G_FX, SY_FX, EN_BOTH, type, 0, 0, 0);
    b = addp(T[k][1], G_FX, SY_FX, EN_BOTH, 0, 0, 0, 0);
    c = addp(T[k][2], G_FX, SY_FX, EN_BOTH, 0, 0, 0, 0);
    a->variant = b->variant = c->variant = k ? v_fx1 : v_fx0;
    var(a, FX_CHORUS, type, pF("RATE", &s->ch.rate, 0.05f, 8.0f, PK_LOG, U_HZ), pF("DEPTH", &s->ch.depth, 0.2f, 10.0f, PK_LOG, U_MS), pF("MIX", &s->ch.mix, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(b, FX_CHORUS, pF("DELAY", &s->ch.delay, 2.0f, 40.0f, PK_LOG, U_MS), pF("SPREAD", &s->ch.spread, 0.0f, 1.0f, PK_LIN, U_PCT),
        pF("TONE", &s->ch.tone, 500.0f, 16000.0f, PK_LOG, U_HZ), pI("VOICES", &s->ch.voices, 0, 1, 4, U_PLAIN));
    var(c, FX_CHORUS, pF("FAST", &s->ch.fast, 0.0f, 0.5f, PK_LIN, U_NONE), pF("FAST RT", &s->ch.fastrate, 1.0f, 12.0f, PK_LOG, U_HZ), 0, 0);
    var(a, FX_DELAY, type, pF("TIME L", &s->dl.tl, 10.0f, 740.0f, PK_LOG, U_MS), pF("TIME R", &s->dl.tr, 10.0f, 740.0f, PK_LOG, U_MS), pF("FEEDBK", &s->dl.fb, 0.0f, 0.98f, PK_LIN, U_PCT));
    var(b, FX_DELAY, pF("MIX", &s->dl.mix, 0.0f, 1.0f, PK_LIN, U_PCT), pF("CROSS", &s->dl.cross, 0.0f, 1.0f, PK_LIN, U_PCT),
        pF("DAMP", &s->dl.damp, 500.0f, 16000.0f, PK_LOG, U_HZ), pF("FLUTTER", &s->dl.flut, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(c, FX_DELAY, pF("SAT", &s->dl.sat, 0.0f, 1.0f, PK_LIN, U_PCT), pF("WOBBLE", &s->dl.wob, 0.0f, 3.0f, PK_SQR, U_MS),
        pF("WOB RT", &s->dl.wobrate, 0.05f, 5.0f, PK_LOG, U_HZ), pF("LOW CUT", &s->dl.hp, 20.0f, 1000.0f, PK_LOG, U_HZ));
    var(a, FX_REVERB, type, pF("DECAY", &s->rv.rt60, 0.2f, 20.0f, PK_LOG, U_S), pF("SIZE", &s->rv.size, 0.2f, 1.2f, PK_LOG, U_X), pF("MIX", &s->rvmix, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(b, FX_REVERB, pF("PRE", &s->rv.pre, 0.0f, 180.0f, PK_SQR, U_MS), pF("DAMP", &s->rv.damp, 500.0f, 16000.0f, PK_LOG, U_HZ),
        pF("LOW CUT", &s->rv.lowcut, 20.0f, 1000.0f, PK_LOG, U_HZ), pF("WIDTH", &s->rv.width, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(c, FX_REVERB, pF("DIFFUSE", &s->rv.diff, 0.0f, 0.85f, PK_LIN, U_PCT), pF("MOD", &s->rv.mod, 0.0f, 1.0f, PK_LIN, U_PCT), 0, 0);
    var(a, FX_DISPERSER, type, pF("FREQ", &s->dp.freq, 50.0f, 8000.0f, PK_LOG, U_HZ), pI("STAGES", 0, &s->dp.stages, 1, 32, U_PLAIN), pF("MIX", &s->dp.mix, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(b, FX_DISPERSER, pF("PINCH", &s->dp.pinch, 0.0f, 1.0f, PK_LIN, U_PCT), pF("WIDTH", &s->dp.width, 0.3f, 8.0f, PK_LOG, U_NONE),
        pF("LFO", &s->dp.lfo, 0.0f, 3.0f, PK_LIN, U_NONE), pF("RATE", &s->dp.rate, 0.02f, 10.0f, PK_LOG, U_HZ));
    var(a, FX_OTT, type, pF("DEPTH", &s->ot.depth, 0.0f, 1.0f, PK_LIN, U_PCT), pF("UP", &s->ot.up, 0.0f, 2.0f, PK_LIN, U_PCT), pF("DOWN", &s->ot.down, 0.0f, 1.0f, PK_LIN, U_PCT));
    var(b, FX_OTT, pF("TIME", &s->ot.time, 0.1f, 4.0f, PK_LOG, U_X), pF("PUNCH", &s->ot.punch, 0.0f, 6.0f, PK_LIN, U_DB),
        pF("OUT", &s->ot.out, -12.0f, 12.0f, PK_LIN, U_DB), 0);
    var(c, FX_OTT, pF("LOW", &s->ot.glo, -12.0f, 12.0f, PK_LIN, U_DB), pF("MID", &s->ot.gmid, -12.0f, 12.0f, PK_LIN, U_DB),
        pF("HIGH", &s->ot.ghi, -12.0f, 12.0f, PK_LIN, U_DB), 0);
}

/* THE EFFECTS' FIRST PAGE: the two effects' types, EQ and CLIP on or off; below, drawn, the chain: where EQ and CLIP stand
 * (before or after the two effects, never between them), the effects in series or in parallel, and which comes first.
 * The chain's ORDER (one of the 24 orders of the four) is worked out from those three; an order from before with something
 * between the two effects is read as the nearest of these. */
enum { FXM_X = 4 };                                   /* the two effects as one block */
static const int FXARR[6][3] = {{FXM_X, MOD_EQ, MOD_CLIP}, {FXM_X, MOD_CLIP, MOD_EQ}, {MOD_EQ, FXM_X, MOD_CLIP},
                                {MOD_CLIP, FXM_X, MOD_EQ}, {MOD_EQ, MOD_CLIP, FXM_X}, {MOD_CLIP, MOD_EQ, FXM_X}};
static const char *const N_FXARR[6] = {"FX E C", "FX C E", "E FX C", "C FX E", "E C FX", "C E FX"};
static const char *const N_FXORD[2] = {"FX1 > FX2", "FX2 > FX1"};
static void fxarr_of(int order, int *arr, int *inv)
{
    int o[4], i, k, n = 0, seq[3], x = 0;
    chain_order(order, o);
    for (i = 0; i < 4; i++) {
        if (o[i] == MOD_FX1 || o[i] == MOD_FX2) { if (!x) { x = 1; seq[n++] = FXM_X; *inv = o[i] == MOD_FX2; } }
        else seq[n++] = o[i];
    }
    *arr = 0;
    for (k = 0; k < 6; k++) if (FXARR[k][0] == seq[0] && FXARR[k][1] == seq[1] && FXARR[k][2] == seq[2]) *arr = k;
}
static void fxarr_set(int arr, int inv)
{
    int want[4], n = 0, i, q, o[4];
    for (i = 0; i < 3; i++) {
        if (FXARR[arr][i] == FXM_X) { want[n++] = inv ? MOD_FX2 : MOD_FX1; want[n++] = inv ? MOD_FX1 : MOD_FX2; }
        else want[n++] = FXARR[arr][i];
    }
    for (q = 0; q < 24; q++) { chain_order(q, o); if (o[0] == want[0] && o[1] == want[1] && o[2] == want[2] && o[3] == want[3]) { C.order = q; return; } }
}
static int fxarr_geti(const par_t *p) { int a, v = 0; fxarr_of(C.order, &a, &v); return a; }
static void fxarr_seti(const par_t *p, int k) { int a, v = 0; fxarr_of(C.order, &a, &v); fxarr_set(k, v); }
static int fxinv_geti(const par_t *p) { int a, v = 0; fxarr_of(C.order, &a, &v); return v; }
static void fxinv_seti(const par_t *p, int k) { int a, v = 0; fxarr_of(C.order, &a, &v); fxarr_set(a, k); }
static void fx_home(void)
{
    par_t *ar = pE("POSITION", 0, N_FXARR, 6, 0), *iv = pE("ORDER", 0, N_FXORD, 2, 0), *t1 = pE("FX 1", 0, N_FX, 6, 0), *t2 = pE("FX 2", 0, N_FX, 6, 0);
    page_t *b;
    *t1 = *fx_type_par[0]; t1->name = "FX 1";        /* (the slots' own selectors, under the slots' names) */
    *t2 = *fx_type_par[1]; t2->name = "FX 2";
    ar->geti = fxarr_geti; ar->seti = fxarr_seti;
    iv->geti = fxinv_geti; iv->seti = fxinv_seti;
    addp("EFFECTS", G_FX, SY_FX, EN_BOTH, t1, t2, pB("EQ", &C.eq_on), pB("CLIP", &C.clip_on));
    b = addp("CHAIN", G_FX, SY_FX, EN_BOTH, ar, pT("ROUTE", &C.route, N_SERPAR, 2, 0), iv, 0);
    b->drawn = 1;
}

/* a sample's waveform, the one the grains read: its peaks in columns, the reading point (POS) marked */
static void sym_sample(int x, int y, int w, int h, int a)
{
    const gsample_t *sm = P.gsmp ? P.gsmp : &SMPS[0];
    float yc = (float)y + (float)h * 0.5f - 6.0f, amp = (float)h * 0.5f - 12.0f, x0 = (float)x + 8, ww = (float)w - 16;
    int cols = (int)ww / 2, c;
    char b[40];
    if (!gfx_clip_hits(x, y, w, h)) return;
    if (!sm->n) return;
    for (c = 0; c < cols; c++) {                      /* each column the largest of a few samples spread across it (a sketch, not every sample) */
        int i0 = (int)((long long)sm->n * c / cols), i1 = (int)((long long)sm->n * (c + 1) / cols), step = (i1 - i0) / 24 + 1, i;
        float pk = 0.0f;
        for (i = i0; i < i1; i += step) { float v = sm->pcm ? (float)sm->pcm[i] * (1.0f / 32768.0f) : sm->d[i]; v = fabsf(v); if (v > pk) pk = v; }
        if (pk > 1.0f) pk = 1.0f;
        pk = pk * amp / 0.8f;
        if (pk > amp) pk = amp;
        if (pk < 0.5f) pk = 0.5f;
        gfx_seg(x0 + 2.0f * (float)c, yc - pk, x0 + 2.0f * (float)c, yc + pk, 1.2f, GUI_SYMBOL);
    }
    {   /* the reading point */
        float px = x0 + ww * (P.gr.pos < 0.0f ? 0.0f : P.gr.pos > 1.0f ? 1.0f : P.gr.pos);
        gfx_seg(px, yc - amp - 3.0f, px, yc + amp + 3.0f, 1.5f, GUI_INK);
    }
    snprintf(b, sizeof b, "%s", N_SAMPLE[smp_index(sm)] ? N_SAMPLE[smp_index(sm)] : "");
    gfx_text_c(x + w / 2, (int)(yc + amp) + 5, gui_font_label, b, GUI_INK_DIM);
}

static void build_pages(void)
{
    page_t *g;
    par_t *t;
    int k;
    npool = npages = 0;
    FR[0] = (fref_t){&P.ftype, &P.fmode, &P.fslope, &P.fcmode, &P.fwidth, &P.fspread, &P.fratio, &P.flev2, &P.fdamp, &P.fcut, &P.fres, &P.fenvmod, &P.fdecay, &P.fdrive, &P.fhp, &P.fring, 0};
    for (k = 0; k < 3; k++) {
        filt_p *f = k == 0 ? &P.f2 : k == 1 ? &P.gr.gf1 : &P.gr.gf2;
        FR[k + 1] = (fref_t){&f->type, &f->mode, &f->slope, &f->cmode, &f->width, &f->spread, &f->ratio, &f->lev2, &f->damp, &f->cut, &f->res, &f->envmod, &f->decay, &f->drive, &f->hp, &f->ring, k > 0};
    }

    /* ---- the oscillators */
    addp("OSC 1", G_OSC, SY_WAVE1, EN_SUB, pE("WAVE", &P.wf1, N_WAVE, 4, 0), pF("PW", &P.pw1, 0.02f, 0.98f, PK_LIN, U_PCT),
         pI("UNISON", &P.uni, 0, 1, NU, U_PLAIN), pF("DETUNE", &P.detune, 0.0f, 100.0f, PK_SQR, U_CT));
    addp("OSC 1  B", G_OSC, SY_WAVE1, EN_SUB, pF("PHASE", &P.ph1, 0.0f, 1.0f, PK_LIN, U_PCT), pF("PH RND", &P.phr1, 0.0f, 1.0f, PK_LIN, U_PCT),
         pF("FM KEEP", &P.fmkeep, 0.0f, 1.0f, PK_LIN, U_PCT), pF("LEVEL", &P.lvl1, 0.0f, 1.0f, PK_LIN, U_PCT));
    g = addp("OSC 2", G_OSC, SY_WAVE2, EN_SUB, 0, 0, 0, 0);
    g->variant = v_o2ratio;
    t = pE("WAVE", &P.wf2, N_WAVE, 4, 0);
    var(g, 0, t, pF("PW", &P.pw2, 0.02f, 0.98f, PK_LIN, U_PCT), pI("TUNE", 0, &P.semi2, -36, 36, U_ST), pF("FINE", &P.fine2, -100.0f, 100.0f, PK_LIN, U_CT));
    var(g, 1, t, g->c[0][1], pE("RATIO", &P.rat2, N_RATIO, NRAT, 0), g->c[0][3]);
    g = addp("OSC 2  B", G_OSC, SY_NONE, EN_SUB, pF("PHASE", &P.ph2, 0.0f, 1.0f, PK_LIN, U_PCT), pF("PH RND", &P.phr2, 0.0f, 1.0f, PK_LIN, U_PCT),
             pF("LEVEL", &P.lvl2, 0.0f, 1.0f, PK_LIN, U_PCT), 0);
    g->lo[0] = pT("MODE", &P.o2ratio, N_SEMIRAT, 2, 0); g->lo[1] = pB("SYNC", &P.sync); g->lo_title = "TUNING  SYNC";
    {
        par_t *mm = pE("MODE", 0, N_MODMODE, 3, 0), *ma = pF("AMOUNT", 0, 0.0f, 1.0f, PK_LIN, U_NONE);
        mm->geti = modmode_geti; mm->seti = modmode_seti;
        ma->getf = modamt_getf; ma->setf = modamt_setf; ma->text = modamt_text;
        addp("2 > 1  MOD", G_OSC, SY_MOD, EN_SUB, mm, ma, pT("MOD SRC", &P.modwave, N_SINEWAVE, 2, 0), pT("FM SRC", &P.fmsrc, N_FMSRC, 2, 0));
    }
    addp("FM  XMOD", G_OSC, SY_MOD, EN_SUB, pF("FM RATIO", &P.fmratio, 0.25f, 16.0f, PK_LOG, U_X), pF("XM 1>2", &P.xm12, 0.0f, 1.0f, PK_SQR, U_CYC),
         pF("XM 2>1", &P.xm21, 0.0f, 1.0f, PK_SQR, U_CYC), pT("XM SRC", &P.xsrc, N_SINEWAVE, 2, 0));
    addp("NOISE  OS", G_OSC, SY_MOD, EN_SUB, pE("NOISE", &P.noisetype, N_NOISE, 4, 0), pF("LEVEL", &P.noise, 0.0f, 1.0f, PK_LIN, U_PCT),
         pE("OSC OS", &P.osc_os, N_OS, 4, M_OS), 0);
    /* ---- the grains */
    addp("GRAIN", G_OSC, SY_GRAIN, EN_GRAN, pF("POS", &P.gr.pos, 0.0f, 1.0f, PK_LIN, U_PCT), pF("SCAN", &P.gr.scan, 0.0f, 2.0f, PK_SQR, U_X),
         pF("SIZE", &P.gr.size, 10.0f, 1000.0f, PK_LOG, U_MS), pF("DENSITY", &P.gr.overlap, 0.5f, 16.0f, PK_LOG, U_X));
    addp("GRAIN  B", G_OSC, SY_GRAIN, EN_GRAN, pF("SPRAY", &P.gr.spray, 0.0f, 500.0f, PK_SQR, U_MS), pF("JITTER", &P.gr.jitter, 0.0f, 1.0f, PK_LIN, U_PCT),
         pF("PITCH RND", &P.gr.pitchr, 0.0f, 100.0f, PK_SQR, U_CT), pF("REVERSE", &P.gr.rev, 0.0f, 1.0f, PK_LIN, U_PCT));
    { int k; for (k = 0; k < FMX_NSMP; k++) N_SAMPLE[k] = FMX_SMP[k].name; }
    t = pE("SAMPLE", 0, N_SAMPLE, FMX_NSMP, 0); t->geti = smp_geti; t->seti = smp_seti;
    addp("SAMPLE", G_OSC, SY_SAMPLE, EN_GRAN, t, 0, 0, 0)->drawn = 1;   /* (below GRAIN: the sample, drawn) */
    addp("GRAIN  C", G_OSC, SY_GRAIN, EN_GRAN, pF("SHAPE", &P.gr.shape, 0.0f, 1.0f, PK_LIN, U_PCT), pF("ATTACK", &P.gr.att, 0.001f, 5.0f, PK_LOG, U_S),
         pF("RELEASE", &P.gr.rel, 0.01f, 10.0f, PK_LOG, U_S), 0);
    addp("GRAIN  D", G_OSC, SY_GRAIN, EN_GRAN, pF("GAIN", &P.gr.gain, 0.0f, 2.0f, PK_LIN, U_PCT), 0, 0, 0);

    /* ---- filters and drive */
    filter_home(0);
    filter_pages(0, "FILTER 1", "FILTER 1  B", EN_SUB, v_f1);
    filter_pages(1, "FILTER 2", "FILTER 2  B", EN_SUB, v_f2);
    addp("DRIVE", G_FILT, SY_FROUTE, EN_SUB, pE("TYPE", &P.dist, N_DIST, 9, 0), pF("DRIVE", &P.drive, 1.0f, 30.0f, PK_LOG, U_X),
         pF("MIX", &P.mix, 0.0f, 1.0f, PK_LIN, U_PCT), pF("CHAR", &P.dchar, 0.0f, 1.0f, PK_LIN, U_PCT));
    addp("DRIVE  B", G_FILT, SY_FROUTE, EN_SUB, pB("2X OS", &P.oversample), 0, 0, 0);
    addp("TO F2", G_FILT, SY_FROUTE, EN_SUB, pF("OSC1>F2", &P.bal1, 0.0f, 1.0f, PK_LIN, U_PCT), pF("OSC2>F2", &P.bal2, 0.0f, 1.0f, PK_LIN, U_PCT),
         pF("NOISE>F2", &P.baln, 0.0f, 1.0f, PK_LIN, U_PCT), 0);
    filter_home(1);
    filter_pages(2, "G FILTER 1", "G FILTER 1  B", EN_GRAN, v_g1);
    filter_pages(3, "G FILTER 2", "G FILTER 2  B", EN_GRAN, v_g2);
    addp("G DRIVE", G_FILT, SY_GROUTE, EN_GRAN, pE("TYPE", &P.gr.gdist, N_DIST, 9, 0), pF("DRIVE", &P.gr.gdrive, 1.0f, 30.0f, PK_LOG, U_X),
         pF("MIX", &P.gr.gmix, 0.0f, 1.0f, PK_LIN, U_PCT), pF("CHAR", &P.gr.gdchar, 0.0f, 1.0f, PK_LIN, U_PCT));
    addp("G DRIVE  B", G_FILT, SY_GROUTE, EN_GRAN, pB("2X OS", &P.gr.goversample), 0, 0, 0);
    addp("G TO F2", G_FILT, SY_GROUTE, EN_GRAN, pF("TO F2", &P.gr.gbal, 0.0f, 1.0f, PK_LIN, U_PCT), 0, 0, 0);

    /* ---- envelopes */
    addp("ENV 1  AMP", G_ENV, SY_ENV, EN_BOTH, pF("ATTACK", &P.a, 0.001f, 10.0f, PK_LOG, U_S), pF("DECAY", &P.d, 0.001f, 10.0f, PK_LOG, U_S),
         pF("SUSTAIN", &P.s, 0.0f, 1.0f, PK_LIN, U_PCT), pF("RELEASE", &P.r, 0.001f, 10.0f, PK_LOG, U_S));
    addp("ENV 1  CURVES", G_ENV, SY_ENV, EN_BOTH, pF("A CURVE", &P.ca1, -1.0f, 1.0f, PK_LIN, U_NONE), pF("D CURVE", &P.cd1, -1.0f, 1.0f, PK_LIN, U_NONE),
         pF("R CURVE", &P.cr1, -1.0f, 1.0f, PK_LIN, U_NONE), pT("LOOP", &P.loop1, N_LOOP, 3, 0));
    addp("ENV 2", G_ENV, SY_ENV, EN_BOTH, pF("ATTACK", &P.a2, 0.001f, 10.0f, PK_LOG, U_S), pF("DECAY", &P.d2, 0.001f, 10.0f, PK_LOG, U_S),
         pF("SUSTAIN", &P.s2, 0.0f, 1.0f, PK_LIN, U_PCT), pF("RELEASE", &P.r2, 0.001f, 10.0f, PK_LOG, U_S));
    addp("ENV 2  CURVES", G_ENV, SY_ENV, EN_BOTH, pF("A CURVE", &P.ca2, -1.0f, 1.0f, PK_LIN, U_NONE), pF("D CURVE", &P.cd2, -1.0f, 1.0f, PK_LIN, U_NONE),
         pF("R CURVE", &P.cr2, -1.0f, 1.0f, PK_LIN, U_NONE), pT("LOOP", &P.loop2, N_LOOP, 3, 0));

    /* ---- LFOs */
    for (k = 0; k < 2; k++) {
        lfo_p *l = &P.lfo[k];
        par_t *w = pE("WAVE", 0, N_LFOW, 8, 0), *hz = pT("SYNC", &l->sync, N_HZBPM, 2, 0), *bi = pT("POLARITY", &l->bipolar, N_UNIBI, 2, M_UNIBI);
        static const char *const T[2][3] = {{"LFO 1", "LFO 1  B", "LFO 1  C"}, {"LFO 2", "LFO 2  B", "LFO 2  C"}};
        w->geti = lfo_wave_geti; w->seti = lfo_wave_seti; w->ctx = l;
        g = addp(T[k][0], G_LFO, k ? SY_LFO2 : SY_LFO1, EN_BOTH, 0, 0, 0, 0);
        g->variant = k ? v_lfo1 : v_lfo0;
        var(g, 0, w, pF("RATE", &l->rate, 0.01f, 20000.0f, PK_LOG, U_HZ), hz, bi);
        var(g, 1, w, pE("DIV", &l->div, N_DIVS, NDIV, 0), hz, bi);
        addp(T[k][1], G_LFO, k ? SY_LFO2 : SY_LFO1, EN_BOTH, pB("RETRIG", &l->retrig), pB("ENV MODE", &l->envmode),
             pF("FADE", &l->fade, 0.0f, 10.0f, PK_SQR, U_S), pF("PHASE", &l->phase, 0.0f, 1.0f, PK_LIN, U_PCT));
        {
            static const char *const TS[2][2] = {{"LFO 1  SHAPE", "LFO 1  POINTS"}, {"LFO 2  SHAPE", "LFO 2  POINTS"}};
            par_t *pt = pI("POINT", 0, 0, 1, LFO_NP, U_PLAIN), *x = pF("X", 0, 0.0f, 1.0f, PK_LIN, U_PCT), *y = pF("Y", 0, -1.0f, 1.0f, PK_LIN, U_NONE),
                  *c = pF("CURVE", 0, -1.0f, 1.0f, PK_LIN, U_NONE), *n = pI("POINTS", 0, 0, 2, LFO_NP, U_PLAIN), *sm = pB("SMOOTH", 0);
            pt->getf = lp_point_getf; pt->setf = lp_point_setf; pt->text = lp_point_text; pt->ctx = l; pt->uionly = 1;
            x->getf = lp_x_getf; x->setf = lp_x_setf; x->ctx = l;
            y->getf = lp_y_getf; y->setf = lp_y_setf; y->ctx = l;
            c->getf = lp_c_getf; c->setf = lp_c_setf; c->ctx = l;
            n->getf = lp_np_getf; n->setf = lp_np_setf; n->ctx = l;
            sm->geti = lp_smooth_geti; sm->seti = lp_smooth_seti; sm->ctx = l;
            addp(TS[k][0], G_LFO, k ? SY_LFO2 : SY_LFO1, EN_BOTH, pt, x, y, c)->edit = 1;
            addp(TS[k][1], G_LFO, k ? SY_LFO2 : SY_LFO1, EN_BOTH, n, sm, pF("S&H SLOPE", &l->slope, 0.0f, 1.0f, PK_LIN, U_PCT), pT("FEEL", &l->divmod, N_DIVMOD, 3, 0))->edit = 1;
        }
    }

    /* ---- the matrix: a source, one of its slots, where it goes and how much */
    t = pE("DEST", 0, N_MDST, NMD, 0); t->geti = mx_dest_geti; t->seti = mx_dest_seti; t->text = mx_dest_text;
    {
        par_t *amt = pF("AMOUNT", 0, -1.0f, 1.0f, PK_LIN, U_NONE);
        amt->getf = mx_amt_getf; amt->setf = mx_amt_setf;
        { par_t *ms = pE("SOURCE", &ui_msrc, N_MSRC, NMS, 0), *sl = pI("SLOT", &ui_mslot, 0, 0, 3, U_PLAIN); ms->uionly = sl->uionly = 1;
          addp("MATRIX", G_LFO, SY_MTX, EN_BOTH, ms, sl, t, amt); }
    }

    /* ---- effects */
    fx_pages(0);
    fx_pages(1);
    fx_home();
    addp("EQ", G_FX, SY_FX, EN_BOTH, pF("LOW", &C.eq.lg, -18.0f, 18.0f, PK_LIN, U_DB), pF("MID", &C.eq.mg, -18.0f, 18.0f, PK_LIN, U_DB),
         pF("MID FREQ", &C.eq.mf, 100.0f, 10000.0f, PK_LOG, U_HZ), pF("HIGH", &C.eq.hg, -18.0f, 18.0f, PK_LIN, U_DB));
    addp("EQ  B", G_FX, SY_FX, EN_BOTH, pF("LOW FREQ", &C.eq.lf, 30.0f, 500.0f, PK_LOG, U_HZ), pF("MID Q", &C.eq.mq, 0.3f, 8.0f, PK_LOG, U_NONE),
         pF("HIGH FREQ", &C.eq.hf, 2000.0f, 16000.0f, PK_LOG, U_HZ), 0);
    addp("CLIPPER", G_FX, SY_FX, EN_BOTH, pF("DRIVE", &C.clip.drive, 0.0f, 24.0f, PK_LIN, U_DB), pF("CEILING", &C.clip.ceiling, -12.0f, 0.0f, PK_LIN, U_DB),
         pF("KNEE", &C.clip.knee, 0.0f, 1.0f, PK_LIN, U_PCT), pE("OS", &C.clip.os, N_CLOS, 3, M_CLOS));

    /* ---- global */
    addp("MACRO", G_GLO, SY_MACRO, EN_BOTH, pF("MACRO 1", &P.macro[0], 0.0f, 1.0f, PK_LIN, U_PCT), pF("MACRO 2", &P.macro[1], 0.0f, 1.0f, PK_LIN, U_PCT),
         pF("MACRO 3", &P.macro[2], 0.0f, 1.0f, PK_LIN, U_PCT), pF("MACRO 4", &P.macro[3], 0.0f, 1.0f, PK_LIN, U_PCT));
    t = pT("ENGINE", &P.engine, N_ENGINE, 2, 0); t->seti = engine_seti;
    addp("VOICE", G_GLO, SY_TEXT, EN_BOTH, pT("VOICES", &P.mono, N_POLY, 2, 0), pB("LEGATO", &P.legato), pF("GLIDE", &P.glide, 0.0f, 2.0f, PK_SQR, U_S), t)->text = "4 VOICES / MONO";
    t = pF("TEMPO", 0, 40.0f, 240.0f, PK_LIN, U_BPM); t->getf = bpm_getf; t->setf = bpm_setf;
    addp("PLAY  CTRL", G_GLO, SY_TEXT, EN_BOTH, t, pF("MOD WHEEL", &P.mw, 0.0f, 1.0f, PK_LIN, U_PCT), pF("AFTERT", &P.at, 0.0f, 1.0f, PK_LIN, U_PCT),
         pF("SLIDE", &P.slide, 0.01f, 0.5f, PK_LOG, U_S))->text = "PLAY CTRL";
    addp("AGE  MASTER", G_GLO, SY_TEXT, EN_BOTH, pF("AGE", &P.age, 0.0f, 1.0f, PK_LIN, U_PCT), pT("CHAOS", &P.ch_mode, N_CHAOS, 2, 0),
         pF("SLOPE", &P.ch_slope, 0.0f, 1.0f, PK_LIN, U_PCT), pF("MASTER", &C.master, -30.0f, 6.0f, PK_LIN, U_DB))->text = "AGE";
}

/* ================================================================== presets */
typedef struct { const char *name; void (*make)(void); } preset_t;
static void pr_base(void) { patch_default(&P); chain_default(&C); C.master = -12.0f; P.gsmp = &smp_voice; P.gr = (gran_p){0}; P.gr.gain = 1.0f; P.gr.size = 200.0f; P.gr.overlap = 4.0f; P.gr.scan = 1.0f; P.gr.att = 0.01f; P.gr.rel = 0.5f; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2); g_bpm = 120.0f; sq_default(); }
static void pr_init(void) { pr_base(); P.fenvmod = 0.0f; }   /* (the filter envelope, its decay and drive have no control any more: a new sound starts without them) */
static void pr_acid(void)
{
    pr_base(); P.mono = 1; P.wf1 = W_SAW; P.ftype = F_303; P.fcut = 220.0f; P.fres = 0.9f; P.fenvmod = 0.6f; P.fdecay = 0.35f; P.fdrive = 1.5f; P.accamt = 0.8f;
    P.dist = D_SOFT; P.drive = 2.0f; P.mix = 0.4f; P.oversample = 1; P.distpos = DP_POST; P.a = 0.003f; P.d = 0.1f; P.s = 1.0f; P.r = 0.02f;
    C.fx[0].type = FX_DELAY; C.fx[0].dl.mix = 0.25f; C.fx[0].dl.tl = 375.0f; C.fx[0].dl.tr = 250.0f; g_bpm = 128.0f;
}
static void pr_acid_x(void)
{
    pr_acid(); P.fres = 0.97f; P.fenvmod = 0.9f; P.fdecay = 0.25f; P.accamt = 1.0f; P.dist = D_HARD; P.drive = 6.0f; P.mix = 0.7f;
    C.fx[1].type = FX_OTT; C.clip_on = 1; C.clip.drive = 4.0f; C.clip.ceiling = -1.0f;
}
static void pr_sync(void)
{
    pr_base(); P.sync = 1; P.lvl1 = 0.0f; P.lvl2 = 1.0f; P.semi2 = 7.0f; P.dist = D_HARD; P.oversample = 1; P.mix = 0.8f; P.drive = 5.0f;
    P.a = 0.003f; P.d = 0.3f; P.s = 0.7f; P.r = 0.15f; P.lfo[0].rate = 0.17f; mx_route(&P, MS_LFO1, MD_PITCH2, 7.0f); P.mono = 1;
}
static void pr_lead(void)
{
    pr_base(); P.uni = 5; P.detune = 25.0f; P.phr1 = P.phr2 = 1.0f; P.dist = D_SOFT; P.drive = 4.0f; P.mix = 0.7f; P.oversample = 1;
    P.a = 0.01f; P.d = 0.2f; P.s = 0.8f; P.r = 0.3f; P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 3500.0f; P.fres = 0.3f; P.fenvmod = 0.0f;
    C.fx[0].type = FX_CHORUS; C.fx[1].type = FX_REVERB; C.fx[1].rvmix = 0.25f;
}
static void pr_fm(void)
{
    pr_base(); P.fmratio = 2.0f; P.fm = 0.8f; P.dist = D_FOLD; P.oversample = 1; P.mix = 1.0f; P.drive = 2.0f; P.a = 0.05f; P.s = 1.0f; P.r = 0.3f;
    mx_route(&P, MS_MW, MD_FM, 1.2f); mx_route(&P, MS_ENV2, MD_FM, 0.6f); P.d2 = 0.6f; P.s2 = 0.0f;
}
static void pr_bell(void)
{
    pr_base(); P.wf1 = W_SINE; P.wf2 = W_SINE; P.o2ratio = 1; P.rat2 = 8; P.fmsrc = 1; P.fm = 1.2f; P.a = 0.002f; P.d = 2.5f; P.s = 0.0f; P.r = 2.0f;
    P.cd1 = -0.9f; P.d2 = 1.2f; P.s2 = 0.0f; mx_route(&P, MS_ENV2, MD_FM, 1.0f); P.fm = 0.3f;
    C.fx[0].type = FX_REVERB; C.fx[0].rvmix = 0.4f;
}
static void pr_scream(void)
{
    pr_base(); P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f; P.ftype = F_SVF; P.fmode = FM_SCREAM; P.fres = 0.85f; P.fratio = 0.42f; P.fcut = 700.0f;
    P.fenvmod = 0.0f; P.fdrive = 2.0f; P.a = 0.02f; P.s = 1.0f; P.r = 0.6f; P.fring = 0.7f;
    P.a2 = 0.3f; P.d2 = 1.5f; P.s2 = 0.2f; mx_route(&P, MS_ENV2, MD_CUT1, 2.5f); mx_route(&P, MS_LFO1, MD_CUT1, 0.4f); P.lfo[0].rate = 0.3f;
    P.dist = D_TUBE; P.drive = 4.0f; P.mix = 0.6f; P.distpos = DP_POST; C.fx[0].type = FX_REVERB; C.fx[0].rvmix = 0.2f;
}
static void pr_pwm(void)
{
    pr_base(); P.wf1 = W_PULSE; P.wf2 = W_PULSE; P.semi2 = 12.0f; P.lvl1 = 0.7f; P.lvl2 = 0.4f; P.uni = 3; P.detune = 12.0f; P.phr1 = P.phr2 = 1.0f;
    P.dist = D_FOLD; P.drive = 1.6f; P.mix = 0.5f; P.oversample = 1; P.a = 0.4f; P.d = 0.5f; P.s = 0.9f; P.r = 0.8f;
    P.lfo[0].rate = 0.25f; P.lfo[1].rate = 0.19f; P.lfo[0].retrig = P.lfo[1].retrig = 0;
    mx_route(&P, MS_LFO1, MD_PW1, 0.25f); mx_route(&P, MS_LFO2, MD_PW2, 0.25f); C.fx[0].type = FX_CHORUS;
}
static void pr_xmod(void)
{
    pr_base(); P.wf1 = W_SAW; P.wf2 = W_SAW; P.semi2 = 7.03f; P.lvl1 = 0.7f; P.lvl2 = 0.5f; P.osc_os = 2; P.xsrc = 0; P.xm12 = 0.25f; P.xm21 = 0.15f;
    P.dist = D_FUZZ; P.drive = 6.0f; P.mix = 0.6f; P.oversample = 1; P.a = 0.01f; P.d = 0.2f; P.s = 0.9f; P.r = 0.3f;
    P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 2500.0f; P.fres = 0.4f; P.mono = 1;
    mx_route(&P, MS_MW, MD_XM12, 0.6f); C.fx[0].type = FX_OTT;
}
static void pr_comb(void)
{
    pr_base(); P.ftype = F_COMB; P.fcmode = CM_FB; P.fres = 0.97f; P.fdamp = 9000.0f; P.fcut = 110.0f; P.fenvmod = 0.0f; P.a = 0.005f; P.s = 1.0f; P.r = 0.4f;
    P.lfo[0].rate = 0.1f; mx_route(&P, MS_LFO1, MD_CUT1, 1.0f); mx_route(&P, MS_KEY, MD_CUT1, 4.0f); P.mono = 1;
}
static void pr_glitchperc(void)
{
    pr_base(); P.wf1 = W_PULSE; P.pw1 = 0.2f; P.noise = 0.5f; P.noisetype = N_BRIGHT; P.a = 0.001f; P.d = 0.12f; P.s = 0.0f; P.r = 0.1f;
    P.loop1 = ELOOP_AD; P.dist = D_CRUSH; P.drive = 3.0f; P.mix = 0.8f; P.ftype = F_SVF; P.fmode = FM_BP; P.fcut = 1500.0f; P.fres = 0.6f; P.fwidth = 1.0f;
    P.lfo[1].wave = LW_SH; P.lfo[1].rate = 8.0f; mx_route(&P, MS_LFO2, MD_CUT1, 2.0f); mx_route(&P, MS_RND, MD_PITCH, 12.0f);
    C.fx[0].type = FX_DISPERSER; C.fx[0].dp.mix = 0.6f; C.fx[1].type = FX_DELAY; C.fx[1].dl.mix = 0.3f;
}
static void pr_gpad(void)
{
    static const gran_p padf = {0.2f, 200.0f, 8.0f, 20.0f, 0.2f, 0.0f, 6.0f, 0.0f, 0.0f, 0.4f, 1.0f, 1.0f};
    pr_base(); P.engine = ENG_GRAN; P.gr = padf; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
    P.gr.gf1.type = F_SVF; P.gr.gf1.cut = 1500.0f; P.gr.gf1.res = 0.3f;
    P.lfo[0].rate = 0.2f; P.lfo[1].wave = LW_SH; P.lfo[1].rate = 3.0f; P.lfo[1].slope = 0.5f;
    P.mx[MS_LFO1][0] = (mslot_t){MD_GPOS, 0.3f}; P.mx[MS_LFO2][0] = (mslot_t){MD_GPRND, 0.3f}; P.mx[MS_MW][0] = (mslot_t){MD_CUT1, 0.6f};
    P.a = 0.4f; P.s = 1.0f; P.r = 1.0f; C.fx[0].type = FX_REVERB; C.fx[0].rvmix = 0.45f; C.fx[1].type = FX_CHORUS;
}
static void pr_gglitch(void)
{
    static const gran_p glit = {0.0f, 40.0f, 2.0f, 200.0f, 0.6f, 0.3f, 20.0f, 0.3f, 0.6f, 0.01f, 0.3f, 1.0f};
    pr_base(); P.engine = ENG_GRAN; P.gr = glit; gfilt_default(&P.gr.gf1); gfilt_default(&P.gr.gf2);
    P.gr.gf1.type = F_SVF; P.gr.gf1.mode = FM_BP; P.gr.gf1.slope = 12; P.gr.gf1.width = 1.5f; P.gr.gf1.cut = 1200.0f; P.gr.gf1.res = 0.4f;
    P.lfo[1].wave = LW_SH; P.lfo[1].rate = 9.0f; P.lfo[1].slope = 0.2f;
    P.mx[MS_LFO2][0] = (mslot_t){MD_GSPRAY, 0.4f}; P.mx[MS_LFO2][1] = (mslot_t){MD_GDENS, 0.5f}; P.mx[MS_LFO2][2] = (mslot_t){MD_CUT1, 0.25f};
    P.mx[MS_RND][0] = (mslot_t){MD_GPOS, 0.5f}; P.age = 0.7f; P.ch_mode = CH_STEPS; P.a = 0.005f; P.s = 1.0f; P.r = 0.3f;
    C.fx[0].type = FX_DELAY; C.fx[0].dl.mix = 0.35f;
}
static void pr_gdrone(void)
{
    pr_gpad(); P.gsmp = &smp_pad; P.gr.size = 400.0f; P.gr.overlap = 10.0f; P.gr.scan = 0.05f; P.gr.att = 2.0f; P.gr.rel = 4.0f; P.a = 2.0f; P.r = 4.0f;
    P.age = 0.3f; P.gr.gf1.type = F_SVF; P.gr.gf1.mode = FM_SCREAM; P.gr.gf1.cut = 600.0f; P.gr.gf1.res = 0.6f; P.gr.gf1.ring = 0.6f;
    C.fx[1].type = FX_DISPERSER; C.fx[1].dp.mix = 0.3f; C.fx[0].rv.rt60 = 9.0f;
}
static const preset_t PRESETS[] = {
    {"INIT", pr_init}, {"ACID LINE", pr_acid}, {"ACID RIOT", pr_acid_x}, {"SYNC BASS", pr_sync}, {"UNISON LEAD", pr_lead},
    {"FM GROWL", pr_fm}, {"RATIO BELL", pr_bell}, {"SCREAMER", pr_scream}, {"PWM CHORD", pr_pwm}, {"XMOD FUZZ", pr_xmod},
    {"COMB BASS", pr_comb}, {"GLITCH PERC", pr_glitchperc}, {"GRAIN PAD", pr_gpad}, {"GRAIN GLITCH", pr_gglitch}, {"GRAIN DRONE", pr_gdrone},
};
#define NPRESETS ((int)(sizeof PRESETS / sizeof PRESETS[0]))
#define NTOTAL (NPRESETS + NUSER)                   /* the list (and the program numbers): factory 0..14, then U01..U48 */
static int preset_valid(int i) { return i >= 0 && (i < NPRESETS || (i < NTOTAL && user_used[i - NPRESETS])); }
static const char *preset_name(int i) { return i < 0 ? "" : i < NPRESETS ? PRESETS[i].name : i < NTOTAL && user_used[i - NPRESETS] ? user_name[i - NPRESETS] : ""; }

/* ================================================================== the screen */
static gui_light_t L_AMBER, L_YELLOW, L_BLUE;
static int ui_page, ui_preset, ui_oct, ui_dirty_page = 1;
static uint32_t ui_btn_last;
static char ui_hdr_page[16], ui_hdr_info[16];

/* the page list for the engine being played */
static int page_eng(int i) { return pages[i].engine == EN_BOTH || (pages[i].engine == EN_GRAN) == (P.engine == ENG_GRAN); }
static int row_has(int i)                          /* a row is offered when it has a control now and its module is on */
{
    const page_t *g = &pages[i];
    int v = g->variant ? g->variant() : 0, k;
    if (g->active && !g->active()) return 0;
    for (k = 0; k < 4; k++) if ((v >= 0 && v < NVAR && g->c[v][k]) || g->lo[k]) return 1;
    return 0;
}
static int below_idx(int i) { return i >= 0 && i + 1 < npages && pages[i + 1].below && page_eng(i + 1) && row_has(i + 1) ? i + 1 : -1; }   /* the row in i's lower half */
static int row2_idx(int i)                          /* the second row of page i (past its lower row), or -1 */
{
    int j = i + 1;
    if (j < npages && pages[j].below) j++;
    return j < npages && pages[j].row2 && page_eng(j) && row_has(j) ? j : -1;
}
static int has_row2(int i) { return row2_idx(i) >= 0; }
static int page_on(int i) { return page_eng(i) && !pages[i].row2 && !pages[i].below && (row_has(i) || has_row2(i)); }   /* (second and lower rows are reached from their page, with SELECT) */
static int ui_row;                                  /* 0 the page's first row, 1 its second; back to 0 at every page change */
static int ui_sub;                                  /* 1: the knobs are on the lower half (a lower row, or lower controls) */
static int cur_idx(void) { return (ui_row || !row_has(ui_page)) && has_row2(ui_page) ? row2_idx(ui_page) : ui_page; }
static int page_index(int i) { int k, n = 0; for (k = 0; k < i; k++) n += page_on(k); return n; }
static int pages_on(void) { int k, n = 0; for (k = 0; k < npages; k++) n += page_on(k); return n; }
static int group_pos(int i, int *of) { int k, n = 0, at = 0; for (k = 0; k < npages; k++) if (page_on(k) && pages[k].group == pages[i].group) { if (k == i) at = n; n++; } *of = n; return at; }
static int ui_saving;                               /* the SAVE page is up */
static page_t save_page;
static const page_t *cur(void) { return ui_saving ? &save_page : &pages[cur_idx()]; }
static int save_arg(void);
static void preset_load(int k);
static int ccmap_arg(void);
static int nmap, map_sel;                           /* the CC map (see CC MAP) */
static par_t *cell_of(const page_t *g, int i) { int v = g->variant ? g->variant() : 0; return i >= 4 ? g->lo[i - 4] : v >= 0 && v < NVAR ? g->c[v][i] : 0; }
static const page_t *lower(void) { int b = ui_saving ? -1 : below_idx(cur_idx()); return b >= 0 ? &pages[b] : 0; }   /* the row in the lower half, if there is one */
static int has_lower(void) { return !ui_saving && (lower() || cur()->lo[0]); }
static par_t *cell(int i) { const page_t *b = i >= 4 ? lower() : 0; return b ? cell_of(b, i - 4) : cell_of(cur(), i); }   /* 0..3 the row, 4..7 the lower half's */
static par_t *page_par(int pg, int var, int c) { return pg < 0 || pg >= npages || var < 0 || var >= NVAR || c < 0 || c >= 8 ? 0 : c >= 4 ? pages[pg].lo[c - 4] : pages[pg].c[var][c]; }

/* header: the sound's name, the page, the octave */
#define HDR_DIRTY 34                                 /* the header's redraw: down to the section's title, which rises into it */
typedef struct { gui_widget_t w; } hdr_t;
static hdr_t hdr;
static int ui_edited;
static char ui_msg[20];
static uint32_t ui_msg_until;
static void hdr_draw(gui_widget_t *w)
{
    int x = 18 + gfx_text_w(gui_font_big, preset_name(ui_preset));
    gfx_text(18, 3, gui_font_big, preset_name(ui_preset), GUI_INK);
    if (ui_edited) gfx_text(x + 3, 3, gui_font_big, "*", GUI_INK_DIM);
    gfx_text(GUI_W - 16 - gfx_text_w(gui_font_label, ui_hdr_page), 5, gui_font_label, ui_hdr_page, GUI_INK_DIM);
    if (ui_hdr_info[0]) gfx_text(GUI_W - 16 - gfx_text_w(gui_font_label, ui_hdr_info), 15, gui_font_label, ui_hdr_info, GUI_INK_DIM);
}

/* ---- symbols (dim white) */
static void sym_wave(int x, int y, int w, int h, int wave)
{
    const int n = 48;
    float px = 0, py = 0, x0 = (float)x + 6, ww = (float)w - 12, yc = (float)y + (float)h * 0.5f, amp = (float)h * 0.36f;
    int i;
    if (!gfx_clip_hits(x, y, w, h)) return;
    for (i = 0; i <= n; i++) {
        float t = (float)i / (float)n * 2.0f, ph = t - floorf(t), v, qx, qy;
        v = wave == W_SAW ? 1.0f - 2.0f * ph : wave == W_PULSE ? (ph < (wave == W_PULSE ? 0.5f : 0.5f) ? 1.0f : -1.0f) : wave == W_TRI ? (ph < 0.5f ? 4.0f * ph - 1.0f : 3.0f - 4.0f * ph) : sinf(ph * 6.2831853f);
        qx = x0 + ww * (float)i / (float)n;
        qy = yc - amp * v;
        if (i && (wave == W_SAW || wave == W_PULSE) && fabsf(qy - py) > amp) { gfx_seg(px, py, qx, py, 2.0f, GUI_SYMBOL); gfx_seg(qx, py, qx, qy, 2.0f, GUI_SYMBOL); }
        else if (i) gfx_seg(px, py, qx, qy, 2.0f, GUI_SYMBOL);
        px = qx, py = qy;
    }
}
static void box(float cx, float cy, const char *t, int dim, int w)
{
    const gui_font_t *f = gui_font_label;
    int h = 15;
    gfx_rbox((int)cx - w / 2, (int)cy - h / 2, w, h, 3, dim ? GUI_INK_DIM : GUI_SYMBOL, 0, 0);
    gfx_text_c((int)cx, (int)cy - f->asc / 2 - 2, f, t, dim ? GUI_INK_DIM : GUI_INK);
}
static void wire(float x0, float y0, float x1, float y1) { gfx_seg(x0, y0, x1, y1, 1.4f, GUI_SYMBOL); }
static void arrow(float x, float y) { wire(x - 4, y - 3, x, y); wire(x - 4, y + 3, x, y); }
/* the filters' routing: the two filters in series or in parallel, in their order (F1 first, or F2 first when inverted), and
 * the drive where it sits: before both, between them (series only) or after both
 * (a = par | f2off << 1 | pos << 2 | f1off << 4 | doff << 5 | inv << 6, pos 0 pre, 1 mid, 2 post) */
static void sym_routing(int x, int y, int w, int h, int a)
{
    float yc = (float)y + (float)h * 0.5f, xl = (float)x + 8, xr = (float)(x + w) - 8;
    int par = a & 1, f2off = (a & 2) != 0, dp = (a >> 2) & 3, f1off = (a & 16) != 0, doff = (a & 32) != 0, inv = (a & 64) != 0;
    int post = (a >> 7) & 3;                         /* POST FX: the slot that runs after the effects, dim here, named below */
    const char *fa = inv ? "F2" : "F1", *fb = inv ? "F1" : "F2";
    int da, db;
    if (post == 1) f1off = 1; else if (post == 2) f2off = 1;
    da = inv ? f2off : f1off; db = inv ? f1off : f2off;
    if (!gfx_clip_hits(x, y, w, h)) return;
    if (post) gfx_text((int)xl - 4, (int)yc + 26, gui_font_label, post == 1 ? "F1 AFTER THE EFFECTS" : "F2 AFTER THE EFFECTS", GUI_INK);
    gfx_text((int)xl - 4, (int)yc - 16, gui_font_label, "IN", GUI_INK_DIM);
    gfx_text((int)xr - 16, (int)yc - 16, gui_font_label, "OUT", GUI_INK_DIM);
    if (!par) {
        float xs[4], step; const char *nm[4]; int dim[4], n = 0, i;
        if (dp == 0) { nm[n] = "DRV"; dim[n++] = doff; }
        nm[n] = fa; dim[n++] = da;
        if (dp == 1) { nm[n] = "DRV"; dim[n++] = doff; }
        nm[n] = fb; dim[n++] = db;
        if (dp == 2) { nm[n] = "DRV"; dim[n++] = doff; }
        step = (xr - xl) / (float)(n + 1);
        for (i = 0; i < n; i++) xs[i] = xl + step * (float)(i + 1);
        wire(xl, yc, xs[0] - 12, yc); arrow(xs[0] - 12, yc);
        for (i = 0; i < n; i++) {
            box(xs[i], yc, nm[i], dim[i], 24);
            if (i + 1 < n) { wire(xs[i] + 12, yc, xs[i + 1] - 12, yc); arrow(xs[i + 1] - 12, yc); }
        }
        wire(xs[n - 1] + 12, yc, xr, yc);
    } else {
        float xa = xl + (dp == 0 ? 52 : 20), xb = xr - (dp != 0 ? 52 : 20), xm = (xa + xb) * 0.5f, dy = 15;
        if (dp == 0) { box(xl + 26, yc, "DRV", doff, 24); wire(xl, yc, xl + 14, yc); wire(xl + 38, yc, xa, yc); } else wire(xl, yc, xa, yc);
        if (dp != 0) { box(xr - 26, yc, "DRV", doff, 24); wire(xb, yc, xr - 38, yc); wire(xr - 14, yc, xr, yc); } else wire(xb, yc, xr, yc);
        wire(xa, yc - dy, xa, yc + dy); wire(xb, yc - dy, xb, yc + dy);
        wire(xa, yc - dy, xm - 12, yc - dy); arrow(xm - 12, yc - dy); box(xm, yc - dy, fa, da, 24); wire(xm + 12, yc - dy, xb, yc - dy);
        wire(xa, yc + dy, xm - 12, yc + dy); arrow(xm - 12, yc + dy); box(xm, yc + dy, fb, db, 24); wire(xm + 12, yc + dy, xb, yc + dy);
    }
}
static int route_code(int gran)
{
    int dp = gran ? P.gr.gdistpos : P.distpos, par = (gran ? P.gr.groute : P.route) == RT_PARALLEL;
    int pos = dp == DP_PRE ? 0 : dp == DP_MID ? (par ? 0 : 1) : 2;   /* (in parallel there is no between: MID plays as PRE) */
    int f1 = gran ? P.gr.gf1.type : P.ftype, f2 = gran ? P.gr.gf2.type : P.f2.type, d = gran ? P.gr.gdist : P.dist, inv = gran ? P.gr.ginv : P.finv;
    return par | (f2 == F_OFF) << 1 | pos << 2 | (f1 == F_OFF) << 4 | (d == D_OFF) << 5 | (inv != 0) << 6 | (P.fpost & 3) << 7;
}
/* the effects chain: the four modules in their order; in PARALLEL the two FX stacked where the first one stands */
static void sym_fx(int x, int y, int w, int h, int a)
{
    static const char *const fxn[6] = {"-", "CHOR", "DLY", "VERB", "DISP", "OTT"};
    int o[4], i, n = 0, par = a & 1, ord = (a >> 1) & 31, t0 = (a >> 6) & 7, t1 = (a >> 9) & 7, eq = (a >> 12) & 1, cl = (a >> 13) & 1, done = 0;
    float yc = (float)y + (float)h * 0.5f, xl = (float)x + 4, xr = (float)(x + w) - 4, xs, step, bw = 34;
    if (!gfx_clip_hits(x, y, w, h)) return;
    chain_order(ord, o);
    n = par ? 3 : 4;
    step = (xr - xl - 20) / (float)n;
    gfx_text((int)xl, (int)yc - 18, gui_font_label, "IN", GUI_INK_DIM);
    gfx_text((int)xr - 18, (int)yc - 18, gui_font_label, "OUT", GUI_INK_DIM);
    xs = xl + 10 + step * 0.5f;
    wire(xl, yc, xs - bw / 2, yc);
    for (i = 0; i < 4; i++) {
        int m = o[i];
        if (par && (m == MOD_FX1 || m == MOD_FX2)) {
            if (done) continue;
            done = 1;
            if (m == MOD_FX2) { int t = t0; t0 = t1; t1 = t; }   /* (the first in the order on top) */
            box(xs, yc - 11, fxn[t0], t0 == FX_OFF, (int)bw); box(xs, yc + 11, fxn[t1], t1 == FX_OFF, (int)bw);
            wire(xs - bw / 2 - 3, yc - 11, xs - bw / 2 - 3, yc + 11); wire(xs + bw / 2 + 3, yc - 11, xs + bw / 2 + 3, yc + 11);
        } else if (m == MOD_FX1 || m == MOD_FX2) {
            int t = m == MOD_FX1 ? t0 : t1;
            box(xs, yc, fxn[t], t == FX_OFF, (int)bw);
        } else box(xs, yc, m == MOD_EQ ? "EQ" : "CLIP", m == MOD_EQ ? !eq : !cl, (int)bw);
        if (xs + step < xr - 10) { wire(xs + bw / 2 + 3, yc, xs + step - bw / 2 - 3, yc); arrow(xs + step - bw / 2 - 3, yc); }
        else wire(xs + bw / 2 + 3, yc, xr, yc);
        xs += step;
    }
}
static int fx_code(void) { return (C.route == FXR_PARALLEL) | (C.order & 31) << 1 | (C.fx[0].type & 7) << 6 | (C.fx[1].type & 7) << 9 | (C.eq_on != 0) << 12 | (C.clip_on != 0) << 13; }
/* an LFO's shape, one cycle, as it will play (S&H and RANDOM drawn as a sample of what they do) */
static void sym_lfo(int x, int y, int w, int h, int k)
{
    const lfo_p *l = &P.lfo[k];
    const int n = 96;
    float x0 = (float)x + 8, ww = (float)w - 16, yc = (float)y + (float)h * 0.5f, amp = (float)h * 0.38f, px = 0, py = 0;
    int i;
    if (!gfx_clip_hits(x, y, w, h)) return;
    gfx_seg(x0, yc, x0 + ww, yc, 1.0f, GUI_INK_DIM);
    for (i = 0; i <= n; i++) {
        float ph = (float)i / (float)n, v;
        if (l->wave == LW_SH || l->wave == LW_RANDOM) {
            static const float r[8] = {0.6f, -0.3f, 0.9f, -0.8f, 0.1f, 0.7f, -0.5f, -0.1f};
            int s = (int)(ph * 8.0f) & 7, s1 = (s + 1) & 7;
            float f = ph * 8.0f - floorf(ph * 8.0f), sl = l->wave == LW_RANDOM ? 1.0f : l->slope;
            float u = sl > 0.0f && f < sl ? f / sl : 1.0f;
            if (l->wave == LW_RANDOM) u = 0.5f - 0.5f * cosf(3.14159265f * f);
            v = l->wave == LW_RANDOM ? r[s] + (r[s1] - r[s]) * u : r[(s + 7) & 7] + (r[s] - r[(s + 7) & 7]) * u;
        } else v = lfo_shape(l, ph);
        if (!l->bipolar) v = 0.5f * v + 0.5f;
        {
            float qx = x0 + ww * ph, qy = l->bipolar ? yc - amp * v : yc + amp - 2.0f * amp * v;
            if (i) gfx_seg(px, py, qx, qy, 2.0f, GUI_SYMBOL);
            px = qx, py = qy;
        }
    }
    {   /* the points, as small ticks (the shapes are lists of points: what will be edited) */
        int j;
        if (l->wave != LW_SH && l->wave != LW_RANDOM)
            for (j = 0; j < l->np; j++) {
                float qx = x0 + ww * l->pt[j].x, v = l->bipolar ? l->pt[j].y : 0.5f * l->pt[j].y + 0.5f, qy = l->bipolar ? yc - amp * v : yc + amp - 2.0f * amp * v;
                if (j >= l->np) break;
                if (cur()->edit && j == ui_lpt[k]) { gfx_seg(qx - 4.0f, qy, qx + 4.0f, qy, 8.0f, GUI_INK); gfx_seg(qx, qy - 14.0f, qx, qy - 8.0f, 1.5f, GUI_INK); }
                else gfx_seg(qx - 2.5f, qy, qx + 2.5f, qy, 3.0f, cur()->edit ? GUI_SYMBOL : GUI_INK);
            }
    }
}
static void sym_lfo1(int x, int y, int w, int h, int a) { sym_lfo(x, y, w, h, 0); }
static void sym_lfo2(int x, int y, int w, int h, int a) { sym_lfo(x, y, w, h, 1); }
static void sym_env(int x, int y, int w, int h, int a)
{   /* a fixed ADSR glyph: what the page is, not the curve itself */
    float x0 = (float)x + w * 0.2f, x1 = (float)x + w * 0.8f, yb = (float)y + h * 0.78f, yt = (float)y + h * 0.2f, ys = (float)y + h * 0.45f, dx = (x1 - x0) / 4.0f;
    if (!gfx_clip_hits(x, y, w, h)) return;
    wire(x0, yb, x0 + dx * 0.8f, yt); wire(x0 + dx * 0.8f, yt, x0 + dx * 1.6f, ys); wire(x0 + dx * 1.6f, ys, x0 + dx * 3.0f, ys); wire(x0 + dx * 3.0f, ys, x1, yb);
    gfx_text_c((int)(x0 + dx * 0.4f), (int)yb + 4, gui_font_label, "A", GUI_INK_DIM); gfx_text_c((int)(x0 + dx * 1.2f), (int)yb + 4, gui_font_label, "D", GUI_INK_DIM);
    gfx_text_c((int)(x0 + dx * 2.3f), (int)yb + 4, gui_font_label, "S", GUI_INK_DIM); gfx_text_c((int)(x0 + dx * 3.5f), (int)yb + 4, gui_font_label, "R", GUI_INK_DIM);
}
static void sym_text(int x, int y, int w, int h, int a)
{
    if (!gfx_clip_hits(x, y, w, h)) return;
    gfx_text_c(x + w / 2, y + h / 2 - gui_font_title->h / 2, gui_font_title, cur()->text ? cur()->text : cur()->title, GUI_SYMBOL);
}
static void sym_mod(int x, int y, int w, int h, int a)
{   /* osc 2 into osc 1: two small sines and an arrow */
    float yc = (float)y + h * 0.5f, xa = (float)x + w * 0.22f, xb = (float)x + w * 0.62f;
    int i;
    if (!gfx_clip_hits(x, y, w, h)) return;
    for (i = 0; i < 24; i++) {
        float t0 = (float)i / 24.0f, t1 = (float)(i + 1) / 24.0f;
        wire(xa + 40 * t0, yc - 14 * sinf(6.2831853f * t0), xa + 40 * t1, yc - 14 * sinf(6.2831853f * t1));
        wire(xb + 40 * t0, yc - 14 * sinf(6.2831853f * t0 * 2.0f + 1.2f * sinf(6.2831853f * t0)), xb + 40 * t1, yc - 14 * sinf(6.2831853f * t1 * 2.0f + 1.2f * sinf(6.2831853f * t1)));
    }
    wire(xa + 48, yc, xb - 8, yc); arrow(xb - 8, yc);
    gfx_text_c((int)xa + 20, (int)yc + 20, gui_font_label, "OSC 2", GUI_INK_DIM);
    gfx_text_c((int)xb + 20, (int)yc + 20, gui_font_label, "OSC 1", GUI_INK_DIM);
}
static void sym_grain(int x, int y, int w, int h, int a)
{   /* a row of grains: windows of the size and density set */
    float x0 = (float)x + 10, ww = (float)w - 20, yb = (float)y + h * 0.75f, gh = h * 0.5f;
    float len = fminf(fmaxf(P.gr.size / 1000.0f, 0.02f), 1.0f) * ww * 0.6f, step = len / fmaxf(P.gr.overlap, 0.5f);
    float gx;
    int i = 0;
    if (!gfx_clip_hits(x, y, w, h)) return;
    gfx_seg(x0, yb, x0 + ww, yb, 1.0f, GUI_INK_DIM);
    for (gx = x0; gx + len <= x0 + ww && i < 40; gx += step, i++) {
        int j;
        float hh = gh * (0.55f + 0.45f * (float)((i * 7) % 5) / 4.0f);
        for (j = 0; j < 12; j++) {
            float t0 = (float)j / 12.0f, t1 = (float)(j + 1) / 12.0f;
            gfx_seg(gx + len * t0, yb - hh * (0.5f - 0.5f * cosf(6.2831853f * t0)), gx + len * t1, yb - hh * (0.5f - 0.5f * cosf(6.2831853f * t1)), 1.3f, GUI_SYMBOL);
        }
    }
}
static void sym_mtx(int x, int y, int w, int h, int a)
{   /* the source's four slots: where each goes and how much */
    int j, ly = y + 4;
    char b[40];
    if (!gfx_clip_hits(x, y, w, h)) return;
    for (j = 0; j < 4; j++, ly += 20) {
        const mslot_t *m = &P.mx[ui_msrc][j];
        uint16_t c = j == ui_mslot ? GUI_INK : GUI_SYMBOL;
        snprintf(b, sizeof b, "%d", j);
        gfx_text(x + 22, ly, gui_font_value, b, j == ui_mslot ? GUI_INK : GUI_INK_DIM);
        gfx_text(x + 44, ly, gui_font_value, dest_name(m->dest), m->dest && dest_ok(m->dest) ? c : GUI_INK_DIM);
        if (m->dest) { fmtf(b, sizeof b, "%+.2f", m->amt); gfx_text(x + w - 30 - gfx_text_w(gui_font_value, b), ly, gui_font_value, b, c); }
        if (j == ui_mslot) gfx_seg((float)x + 12, (float)ly + 6, (float)x + 17, (float)ly + 6, 3.0f, GUI_INK);
    }
}
static int ui_sqv;                                  /* the sequencer's section on screen: steps 1-32, 33-64, 65-96, 97-128 (ALGO) */
static int sym_arg_of(const page_t *g)
{
    switch (g->sym) {
    case SY_WAVE1: return P.wf1;
    case SY_WAVE2: return P.wf2;
    case SY_FROUTE: return route_code(0);
    case SY_GROUTE: return route_code(1);
    case SY_FX: return fx_code();
    case SY_LFO1: case SY_LFO2: {   /* every setting that changes the drawing */
        const lfo_p *l = &P.lfo[g->sym == SY_LFO2]; int k, s = l->wave * 31 + l->bipolar * 7 + (int)(l->slope * 50.0f) + g->edit * 1009 + ui_lpt[g->sym == SY_LFO2] * 7919;
        for (k = 0; k < l->np; k++) s = s * 131 + (int)(l->pt[k].x * 997.0f) + (int)(l->pt[k].y * 991.0f) + (int)(l->pt[k].c * 499.0f) + l->pt[k].smooth * 3;
        return s & 0x7fffffff;
    }
    case SY_MTX: { int j, s = ui_msrc * 4 + ui_mslot; for (j = 0; j < 4; j++) s = s * 977 + P.mx[ui_msrc][j].dest * 101 + (int)(P.mx[ui_msrc][j].amt * 100.0f); return s & 0x7fffffff; }
    case SY_SAVE: return save_arg();
    case SY_MIDI: return nmap;
    case SY_CCMAP: return ccmap_arg();
    case SY_MACRO: { int k, j, h = 0; for (k = 0; k < 4; k++) { h = h * 131 + (int)(P.macro[k] * 100.0f); for (j = 0; j < 4; j++) h = h * 7 + P.mx[MS_M1 + k][j].dest; } return h & 0x7fffffff; }
    case SY_GRAIN: return ((int)P.gr.size * 37 + (int)(P.gr.overlap * 100.0f)) & 0x7fffffff;
    case SY_SEQ: {   /* (the section shown: its 32 steps; the others only for where the play is) */
        int k, j; uint32_t h = (uint32_t)(SQ.len * 31 + sq_pos * 7 + sq_sel * 3 + sq_rec + ui_sqv * 100003);
        for (k = ui_sqv * 32; k < ui_sqv * 32 + 32; k++) { const sqstep_t *t = &SQ.st[k]; for (j = 0; j < SQ_P; j++) h = h * 131u + (uint32_t)(uint8_t)t->n[j]; h = h * 7u + t->fl + t->vel * 3u + t->len * 1031u; }
        for (k = 0; k < SQ_N; k++) h = h * 3u + SQ.st[k].len + (SQ.st[k].n[0] >= 0) * 64u;   /* (another section's long note reaches into this one) */
        h = h * 31u + (uint32_t)SQ.rate;
        return (int)(h & 0x7fffffffu);
    }
    case SY_SAMPLE: return smp_index(P.gsmp) * 7919 + (int)(P.gr.pos * 1000.0f) * 3 + (int)(P.gr.scan * 100.0f);
    default: return 0;
    }
}
static int sym_arg(void) { return sym_arg_of(cur()); }
static void sym_save(int x, int y, int w, int h, int a);
static void sym_midi(int x, int y, int w, int h, int a);
static void sym_ccmap(int x, int y, int w, int h, int a);
static void sym_macro(int x, int y, int w, int h, int a);
static int ccmap_arg(void);
static int save_arg(void);
static void sym_sample(int x, int y, int w, int h, int a);
static void sym_seq(int x, int y, int w, int h, int a);
static void (*const SYM_FN[])(int, int, int, int, int) = {sym_text, sym_wave, sym_wave, sym_routing, sym_routing, sym_fx, sym_lfo1, sym_lfo2, sym_env, sym_mtx, sym_mod, sym_grain, sym_text, sym_save, sym_midi, sym_ccmap, sym_macro, sym_sample, sym_seq};

/* ---- the widgets of the page on screen */
typedef union { gui_knob_t k; gui_button_t b; gui_toggle_t t; } cellw_t;
static cellw_t cw[8];
static par_t *cw_par[8];                             /* 0..3 the row, 4..7 the lower controls (where there are) */
static uint8_t cw_hide[8];                           /* a control with no widget (a drawn row's): the drawing shows it */
static gui_section_t w_sec2;
static gui_section_t w_sec;
static gui_symbol_t w_sym;
static gui_led_t w_midi;
static gui_widget_t *wl[16];
static int nwl;
static unsigned midi_led;

#define CELL(i) (33 + 58 * (i))
#define ROW_Y 64
#define ROW_NAME (ROW_Y + 29)

static void cell_sync(int i, int touched)
{
    par_t *p = cw_par[i];
    char b[16];
    if (!p || cw_hide[i]) return;
    if (p->kind == PK_BOOL) gui_button_set(&cw[i].b, par_bool(p));
    else if (p->kind == PK_TOG) gui_toggle_set(&cw[i].t, par_pos(p));
    else {
        par_text(p, b, sizeof b);
        if (touched || p->kind == PK_ENUM) gui_knob_set(&cw[i].k, par_01(p), b);
        else {   /* (no popup when the page opens or a preset loads) */
            uint32_t keep = cw[i].k.touched; uint8_t pop = cw[i].k.popup;
            gui_knob_set(&cw[i].k, par_01(p), b);
            cw[i].k.touched = keep; cw[i].k.popup = pop;
        }
    }
}

static void hdr_info(void)
{
    char o[10] = "";
    if (ui_oct) snprintf(o, sizeof o, "  OCT %+d", ui_oct);
    if (ui_msg[0] && (int32_t)(ui_msg_until - plat_ms()) > 0) snprintf(ui_hdr_info, sizeof ui_hdr_info, "%s", ui_msg);
    else if (ui_preset < NPRESETS) snprintf(ui_hdr_info, sizeof ui_hdr_info, "PRG %d%s", ui_preset, o);
    else snprintf(ui_hdr_info, sizeof ui_hdr_info, "U%02d PRG %d%s", ui_preset - NPRESETS + 1, ui_preset, o);
    gui_dirty(0, 0, GUI_W, HDR_DIRTY);
}
static int shown_var;                               /* the variant of the page as drawn */
static char sec_title[32], sec_title2[32];
static char shown_msg[20];
static void hdr_tick(void) { if (strcmp(shown_msg, ui_msg)) { memcpy(shown_msg, ui_msg, sizeof shown_msg); hdr_info(); } }
static void page_show(void)
{
    const page_t *g = cur();
    int i;
    shown_var = g->variant ? g->variant() : 0;
    nwl = 0;
    if (ui_saving) snprintf(ui_hdr_page, sizeof ui_hdr_page, "SAVE");
    else { int of, at = group_pos(ui_page, &of); snprintf(ui_hdr_page, sizeof ui_hdr_page, "%s %d/%d", G_NAME[g->group], at + 1, of); }
    hdr_info();
    hdr.w.draw = hdr_draw; hdr.w.x = 0; hdr.w.y = 0; hdr.w.w = GUI_W; hdr.w.h = 26;
    wl[nwl++] = &hdr.w;
    gui_led_init(&w_midi, 225, 40, 0, &L_AMBER);
    {   /* the section's title: the row (1/2, 2/2), and which half the knobs are on when there are lower controls */
        const char *mark = has_lower() && !ui_sub ? "> " : "";
        if (!ui_saving && has_row2(ui_page) && row_has(ui_page)) snprintf(sec_title, sizeof sec_title, "%s%s   %d/2", mark, g->title, cur_idx() != ui_page ? 2 : 1);
        else snprintf(sec_title, sizeof sec_title, "%s%s", mark, g->title);
        gui_section_init(&w_sec, 4, 28, 232, 92, sec_title);
    }
    wl[nwl++] = &w_sec.w;
    for (i = 0; i < 8; i++) {
        par_t *p = ui_saving && i >= 4 ? 0 : cell(i);
        int y = i < 4 ? ROW_Y : ROW_Y + 104;
        cw_par[i] = p;
        cw_hide[i] = i >= 4 && lower() && lower()->drawn;   /* a drawn row: no knobs, the drawing shows it */
        if (!p || cw_hide[i]) continue;
        if (p->kind == PK_BOOL) { gui_button_init(&cw[i].b, CELL(i & 3), y, p->name, &L_AMBER); cw[i].b.label_dy = 29; }
        else if (p->kind == PK_TOG) {
            gui_toggle_init(&cw[i].t, CELL(i & 3), y - 2, 0, p->n, p->names[0], p->names[1], p->n > 2 ? p->names[2] : 0, p->name);
            gui_toggle_name_below(&cw[i].t, ROW_NAME - (ROW_Y - 2));
        } else gui_knob_init(&cw[i].k, gui_knob_L, CELL(i & 3), y, p->bi ? GUI_SCALE_BI : GUI_SCALE_UNI, p->kind == PK_ENUM ? GUI_VAL_ALWAYS : GUI_VAL_POPUP, p->name);
        cell_sync(i, 0);
        wl[nwl++] = &cw[i].k.w;
    }
    if (has_lower()) {
        const page_t *b = lower();
        snprintf(sec_title2, sizeof sec_title2, "%s%s", ui_sub ? "> " : "", b ? b->title : g->lo_title ? g->lo_title : "");
        gui_section_init(&w_sec2, 4, 132, 232, 92, sec_title2);
        wl[nwl++] = &w_sec2.w;
        if (b && b->drawn) { gui_symbol_init(&w_sym, 12, 142, 216, 78, SYM_FN[b->sym], sym_arg_of(b)); wl[nwl++] = &w_sym.w; }
    } else {
        gui_symbol_init(&w_sym, 14, 128, 212, 100, SYM_FN[g->sym], sym_arg());
        wl[nwl++] = &w_sym.w;
    }
    wl[nwl++] = &w_midi.w;
    gui_page(wl, nwl);
    ui_dirty_page = 0;
}

#ifdef FMX_BENCH
/* THE BENCH PAGE (bench builds): HOME held shows it and leaves it (any other button leaves it), ALGO or SELECT go through its four screens, PRESET still
 * changes the sound and the keys play. Big print, a second's figures at a time: % of a core (all the voices together) and
 * cycles (a voice's, a sample; the effects': a sample) */
static int bn_view, bn_scr;
#define BN_SCR 6
static gui_widget_t bnw;
static void bn_row(int r, const char *name, const char *a, const char *b)
{
    int y = 46 + r * 26;
    gfx_text(14, y, gui_font_big, name, GUI_INK);
    if (a) gfx_text(162 - gfx_text_w(gui_font_big, a), y, gui_font_big, a, GUI_INK);
    if (b) gfx_text(226 - gfx_text_w(gui_font_big, b), y, gui_font_big, b, GUI_INK_DIM);
}
static void bn_pc(char *s, uint64_t x)                /* cycles in a second as tenths of a % of a core (x 17: one sample in 17 measured) */
{
    uint64_t dn = (uint64_t)bn_frames_s * (360000000u / 44100u);
    unsigned t = dn ? (unsigned)(x * 17000u / dn) : 0u;
    snprintf(s, 12, "%u.%u%%", t / 10u, t % 10u);
}
static void bn_mod(int r, const char *name, int k)
{
    char a[12], b[12];
    bn_pc(a, bn_ms[k]);
    snprintf(b, sizeof b, "%u", bn_ns[k] ? (unsigned)(bn_ms[k] / bn_ns[k]) : 0u);
    bn_row(r, name, a, b);
}
static void bn_draw(gui_widget_t *w)
{
    char a[16], b[16];
    (void)w;
    gfx_text(162 - gfx_text_w(gui_font_label, "% CORE"), 30, gui_font_label, "% CORE", GUI_INK_DIM);
    gfx_text(226 - gfx_text_w(gui_font_label, "CYCLES"), 30, gui_font_label, "CYCLES", GUI_INK_DIM);
    if (bn_scr == 0) {
        uint64_t dn = (uint64_t)bn_frames_s * (360000000u / 44100u);
        int rl = g_dos_off || g_osc_cap < 8 || g_uni_cap < NU || g_clip_cap < 4 || g_disp_cap < DPN || g_grmax < GRN;
        snprintf(a, sizeof a, "%u%%", dn ? (unsigned)((uint64_t)bn_voice_s * 100u / dn) : 0u); bn_row(0, "CORE 0", a, 0);
        snprintf(a, sizeof a, "%u%%", dn ? (unsigned)((uint64_t)bn_chain_s * 100u / dn) : 0u); bn_row(1, "CORE 1", a, 0);
        snprintf(a, sizeof a, "%d/%d", synth_voices_on(), g_vlim); bn_row(2, "NOTES", a, 0);
        snprintf(a, sizeof a, "%u%%", (unsigned)(g_lavg * 100.0f + 0.5f)); bn_row(3, "GUARD", a, g_fx_off ? "FX OFF" : rl ? "LIGHTER" : "");
        bn_row(4, "CORES", g_cores2 ? "2" : "1", 0);
        bn_row(5, "ECO", g_eco ? "ON" : "OFF", 0);
        snprintf(b, sizeof b, "%u", (unsigned)bn_ms[BM_OH]); bn_row(6, "A MARK", 0, b);
    } else if (bn_scr == 1) {
        bn_mod(0, "OSC", BM_OSC); bn_mod(1, "FILTER", BM_FIL); bn_mod(2, "DIST", BM_DIS); bn_mod(3, "GRAINS", BM_GR);
        bn_mod(4, "ROUTED", BM_RT); bn_mod(5, "ENV1+OUT", BM_AMP); bn_mod(6, "GLIDE", BM_GL);
    } else if (bn_scr == 2) {
        uint32_t m = bn_ms[BM_MO] + bn_ms[BM_E2] + bn_ms[BM_LF] + bn_ms[BM_MX];
        bn_mod(0, "M OPEN", BM_MO); bn_mod(1, "M ENV2", BM_E2); bn_mod(2, "M LFO", BM_LF); bn_mod(3, "M MATRIX", BM_MX);
        bn_pc(a, m); snprintf(b, sizeof b, "%u", bn_ns[BM_MO] ? (unsigned)(m / bn_ns[BM_MO]) : 0u); bn_row(4, "M ALL", a, b);
    } else if (bn_scr == 4) {                         /* the processor (bn_calibrate): cycles a step */
        static const char *const nm[7] = {"LOOP", "ADD", "CALL", "LD POOL", "LD RAM", "LD FLASH", "LD x4"};
        int k;
        snprintf(b, sizeof b, "%u", (unsigned)bn_cal[0]); bn_row(0, nm[0], 0, b);
        for (k = 1; k < 7; k++) { snprintf(b, sizeof b, "%u.%u", (unsigned)bn_cal[k] / 10u, (unsigned)bn_cal[k] % 10u); bn_row(k, nm[k], 0, b); }
    } else if (bn_scr == 5) {                         /* test16: the processor, more of it (bn_calibrate): cycles a step */
        static const char *const nm[5] = {"DIV", "SQRT", "LD STACK", "EXPF", "SINF"};
        int k;
        for (k = 0; k < 5; k++) { snprintf(b, sizeof b, "%u.%u", (unsigned)bn_cal2[k] / 10u, (unsigned)bn_cal2[k] % 10u); bn_row(k, nm[k], 0, b); }
    } else {
        bn_mod(0, "FX 1", BM_FX1); bn_mod(1, "FX 2", BM_FX2); bn_mod(2, "EQ+CLIP", BM_EQC);
    }
}
static void bn_show(void)
{
    nwl = 0;
    snprintf(ui_hdr_page, sizeof ui_hdr_page, "BENCH %d/%d", bn_scr + 1, BN_SCR);
    hdr_info();
    hdr.w.draw = hdr_draw; hdr.w.x = 0; hdr.w.y = 0; hdr.w.w = GUI_W; hdr.w.h = 26;
    wl[nwl++] = &hdr.w;
    bnw.draw = bn_draw; bnw.x = 0; bnw.y = 26; bnw.w = GUI_W; bnw.h = GUI_H - 26;
    wl[nwl++] = &bnw;
    gui_page(wl, nwl);
    ui_dirty_page = 0;
}
#endif

static void goto_page(int i) { if (i >= 0 && i < npages) { ui_page = i; ui_row = 0; ui_sub = 0; ui_dirty_page = 1; } }
static void page_step(int d)
{
    int i = ui_page, n = npages;
    while (d) {
        int s = d > 0 ? 1 : -1;
        do i = (i + s + n) % n; while (!page_on(i));
        d -= s;
    }
    goto_page(i);
}
static int group_first(int grp)
{
    int i;
    for (i = 0; i < npages; i++) if (page_on(i) && pages[i].group == grp) return i;
    return 0;
}
static void group_go(int grp)
{
    int i;
    if (pages[ui_page].group == grp)    /* again: the next page of the section, round to its first */
        for (i = ui_page + 1; i < npages; i++) if (page_on(i) && pages[i].group == grp) { goto_page(i); return; }
    goto_page(group_first(grp));
}
static void preset_step(int d)                     /* the next sound that exists, round the list */
{
    int i = ui_preset, n;
    for (n = 0; n < NTOTAL; n++) { i = (i + (d > 0 ? 1 : NTOTAL - 1)) % NTOTAL; if (preset_valid(i)) break; }
    preset_load(i);
}
static void engine_seti(const par_t *p, int k) { audio_hold(1); synth_hard_reset_do(); P.engine = k ? ENG_GRAN : ENG_SUB; audio_hold(0); ui_dirty_page = 1; }

static void preset_load(int k)
{
    int grp = pages[ui_page].group;
    if (!preset_valid(k)) return;
    ui_preset = k;
    audio_hold(1);                                    /* the whole sound is rewritten: the render waits */
    if (k < NPRESETS) PRESETS[k].make();
    else { char nm[NAME_LEN + 1]; pr_base(); user_load(k - NPRESETS, nm); }
    synth_hard_reset_do();
    mod_fix();
    fx_fix();
    audio_hold(0);
    ui_edited = 0;
    ui_msrc = ui_mslot = 0;
    if (!page_on(ui_page)) { ui_page = group_first(grp); ui_row = 0; ui_sub = 0; }
    ui_dirty_page = 1;
}

/* ================================================================== SAVE
 * SAVE opens the page: SLOT (U01..U48: an empty one, or the sound it would replace), CURSOR and CHAR spell the name.
 * SAVE again stores it, any other button (or SELECT) leaves without saving. */
static const char CHARSET[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-.#+&";
#define NCHARS ((int)sizeof CHARSET - 1)
static const char *char_np[NCHARS];
static char char_nm[NCHARS][2];
static int sv_slot, sv_cur;
static char sv_name[NAME_LEN + 1];
static void save_open(void)
{
    int i, n;
    sv_slot = 0;
    if (ui_preset >= NPRESETS) sv_slot = ui_preset - NPRESETS;
    else for (i = 0; i < NUSER; i++) if (!user_used[i]) { sv_slot = i; break; }
    memset(sv_name, ' ', NAME_LEN); sv_name[NAME_LEN] = 0;
    n = (int)strlen(preset_name(ui_preset)); if (n > NAME_LEN) n = NAME_LEN;
    memcpy(sv_name, preset_name(ui_preset), (size_t)n);
    for (i = 0; i < NAME_LEN; i++) if (!strchr(CHARSET, sv_name[i]) || !sv_name[i]) sv_name[i] = ' ';
    sv_cur = n < NAME_LEN ? n : NAME_LEN - 1;
    ui_saving = 1; ui_dirty_page = 1;
}
static void save_store(void)
{
    char nm[NAME_LEN + 1];
    int n = NAME_LEN;
    memcpy(nm, sv_name, NAME_LEN + 1);
    while (n > 0 && nm[n - 1] == ' ') nm[--n] = 0;
    if (!n) memcpy(nm, "UNTITLED", 9);
    ui_saving = 0; ui_dirty_page = 1;
    if (user_save(sv_slot, nm) == 0) {
        ui_preset = NPRESETS + sv_slot; ui_edited = 0;
        snprintf(ui_msg, sizeof ui_msg, "SAVED U%02d", sv_slot + 1);
    } else snprintf(ui_msg, sizeof ui_msg, "NOT SAVED");
    ui_msg_until = plat_ms() + 2000u;
}
static float sv_slot_getf(const par_t *p) { return (float)(sv_slot + 1); }
static void sv_slot_setf(const par_t *p, float v) { sv_slot = (int)lrintf(v) - 1; }
static void sv_slot_text(const par_t *p, char *b, int n) { snprintf(b, (size_t)n, "U%02d", sv_slot + 1); }
static float sv_cur_getf(const par_t *p) { return (float)(sv_cur + 1); }
static void sv_cur_setf(const par_t *p, float v) { sv_cur = (int)lrintf(v) - 1; }
static int sv_char_geti(const par_t *p) { const char *c = strchr(CHARSET, sv_name[sv_cur]); return c ? (int)(c - CHARSET) : 0; }
static void sv_char_seti(const par_t *p, int k) { sv_name[sv_cur] = CHARSET[k]; }
static void sym_save(int x, int y, int w, int h, int a)
{
    const gui_font_t *f = gui_font_title;
    char b[40];
    int i, cw = 15, x0 = x + (w - cw * NAME_LEN) / 2, yy = y + 10;
    if (!gfx_clip_hits(x, y, w, h)) return;
    for (i = 0; i < NAME_LEN; i++) {
        char t[2] = {sv_name[i], 0};
        int cx = x0 + i * cw + cw / 2;
        gfx_text_c(cx, yy, f, t, i == sv_cur ? GUI_INK : GUI_SYMBOL);
        gfx_seg((float)(cx - 5), (float)(yy + f->h + 3), (float)(cx + 5), (float)(yy + f->h + 3), i == sv_cur ? 2.5f : 1.0f, i == sv_cur ? GUI_INK : GUI_INK_DIM);
    }
    if (user_used[sv_slot]) snprintf(b, sizeof b, "U%02d  REPLACES  %s", sv_slot + 1, user_name[sv_slot]);
    else snprintf(b, sizeof b, "U%02d  EMPTY", sv_slot + 1);
    gfx_text_c(x + w / 2, yy + 40, gui_font_label, b, user_used[sv_slot] ? GUI_INK : GUI_INK_DIM);
    gfx_text_c(x + w / 2, yy + 62, gui_font_label, "SAVE AGAIN: STORE    HOME: CANCEL", GUI_INK_DIM);
}
static int save_arg(void) { int i, s = sv_slot * 31 + sv_cur * 7 + user_used[sv_slot]; for (i = 0; i < NAME_LEN; i++) s = s * 37 + sv_name[i]; return s & 0x7fffffff; }

/* ---- MIDI settings (the device's, not the sound's) */
static const char *const N_CH[17] = {"OMNI", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14", "15", "16"};
static void pcc_text(const par_t *p, char *b, int n) { if (pr_pcc) snprintf(b, (size_t)n, "CC %d", pr_pcc); else snprintf(b, (size_t)n, "OFF"); }
static void sym_midi(int x, int y, int w, int h, int a)
{
    char b[48];
    if (!gfx_clip_hits(x, y, w, h)) return;
    gfx_text_c(x + w / 2, y + 10, gui_font_label, "PROGRAM OR CC VALUE  =  SOUND", GUI_INK_DIM);
    snprintf(b, sizeof b, "0 - %d   FACTORY", NPRESETS - 1);
    gfx_text_c(x + w / 2, y + 34, gui_font_value, b, GUI_SYMBOL);
    snprintf(b, sizeof b, "%d - %d   U01 - U%02d", NPRESETS, NTOTAL - 1, NUSER);
    gfx_text_c(x + w / 2, y + 54, gui_font_value, b, GUI_SYMBOL);
    snprintf(b, sizeof b, "CC MAP: %d CONTROLS   (SELECT: ROW 2)", nmap);
    gfx_text_c(x + w / 2, y + 80, gui_font_label, b, GUI_INK_DIM);
}

static void build_extra_pages(void)
{
    int i;
    par_t *t, *c, *q, *e;
    for (i = 0; i < NCHARS; i++) { char_nm[i][0] = CHARSET[i]; char_nm[i][1] = 0; char_np[i] = char_nm[i]; }
    char_np[0] = "SPACE";
    memset(&save_page, 0, sizeof save_page);
    save_page.title = "SAVE"; save_page.group = G_GLO; save_page.sym = SY_SAVE; save_page.engine = EN_BOTH;
    t = pI("SLOT", 0, 0, 1, NUSER, U_PLAIN); t->getf = sv_slot_getf; t->setf = sv_slot_setf; t->text = sv_slot_text; t->uionly = 1;
    c = pI("CURSOR", 0, 0, 1, NAME_LEN, U_PLAIN); c->getf = sv_cur_getf; c->setf = sv_cur_setf; c->uionly = 1;
    q = pE("CHAR", 0, char_np, NCHARS, 0); q->geti = sv_char_geti; q->seti = sv_char_seti; q->uionly = 1;
    save_page.c[0][0] = t; save_page.c[0][1] = c; save_page.c[0][2] = q;
    t = pE("CHANNEL", &pr_ch, N_CH, 17, 0); t->uionly = 2;
    c = pB("PROG CHG", &pr_prg); c->uionly = 2;
    q = pI("PRESET CC", &pr_pcc, 0, 0, 127, U_PLAIN); q->text = pcc_text; q->uionly = 2;
    e = pB("ECO", &pr_eco); e->uionly = 2;            /* the lighter DSP for every sound (proto.c: g_eco), kept with the settings */
    addp("MIDI", G_GLO, SY_MIDI, EN_BOTH, t, c, q, e);
}

/* ================================================================== CC MAP
 * Any control on a page can follow a CC. Hold REC and turn the control's knob: it waits for a CC (LEARN in the
 * header, REC lit); the first CC that comes takes it. REC pressed and let go without turning, while it waits, takes
 * the control's CC away. One CC drives one control, a control has one CC; the CC's value goes over the control's
 * whole range (selectors and switches in steps, buttons on from 64). The map belongs to the synth, not to the sounds,
 * and is kept in the flash (sound bank A's slot) as text: CC=page title|variant|control. GLOBAL → CC MAP lists it,
 * changes a CC's number or (below 0) takes it away. A starting map is there until the first change. */
#define NMAP 64
#define MAP_SLOT PLAT_BANK0
typedef struct { int cc; par_t *p; int16_t pg, var, cell; } ccmap_t;
static ccmap_t MAP[NMAP] FMX_RAMBSS;            /* (in the main RAM: the pool is the sound's) */
static uint32_t map_due;
static int learn_on, learn_pg, learn_var, learn_cell, rec_turned;
static uint32_t learn_until;
static uint8_t cc_touched;                            /* a CC moved a control: the screen catches up at the next frame */

static int page_find(const char *title) { int i; for (i = 0; i < npages; i++) if (!strcmp(pages[i].title, title)) return i; return -1; }
static void map_remove(int k) { int j; for (j = k; j + 1 < nmap; j++) MAP[j] = MAP[j + 1]; if (nmap) nmap--; if (map_sel >= nmap) map_sel = nmap ? nmap - 1 : 0; }
static int map_set(int cc, int pg, int var, int cell)
{
    par_t *p = page_par(pg, var, cell);
    int k;
    if (!p || cc < 0 || cc > 127) return -1;
    for (k = nmap - 1; k >= 0; k--) if (MAP[k].cc == cc || MAP[k].p == p) map_remove(k);
    if (nmap >= NMAP) return -1;
    MAP[nmap] = (ccmap_t){cc, p, (int16_t)pg, (int16_t)var, (int16_t)cell};
    map_sel = nmap++;
    return 0;
}
static void map_default(void)
{
    static const struct { int cc; const char *page; int var, cell; } D[] = {
        {74, "FILTER 1", FT_LP, 1}, {71, "FILTER 1", FT_LP, 2},
        {73, "ENV 1  AMP", 0, 0}, {75, "ENV 1  AMP", 0, 1}, {70, "ENV 1  AMP", 0, 2}, {72, "ENV 1  AMP", 0, 3},
        {17, "DRIVE", 0, 1}, {18, "AGE  MASTER", 0, 0}, {19, "LFO 1", 0, 1}, {20, "2 > 1  MOD", 0, 1},
        {21, "VOICE", 0, 2}, {7, "AGE  MASTER", 0, 3}};
    int k;
    nmap = map_sel = 0;
    for (k = 0; k < (int)(sizeof D / sizeof D[0]); k++) map_set(D[k].cc, page_find(D[k].page), D[k].var, D[k].cell);
    map_sel = 0;
}
static void map_save(void)
{
    int n = 0, k;
    n = put_s(store_buf, n, STORE_MAX, "FMXCC 1\n");
    for (k = 0; k < nmap; k++) {
        n = put_i(store_buf, n, STORE_MAX, MAP[k].cc);
        n = put_s(store_buf, n, STORE_MAX, "=");
        n = put_s(store_buf, n, STORE_MAX, pages[MAP[k].pg].title);
        n = put_s(store_buf, n, STORE_MAX, "|");
        n = put_i(store_buf, n, STORE_MAX, MAP[k].var);
        n = put_s(store_buf, n, STORE_MAX, "|");
        n = put_i(store_buf, n, STORE_MAX, MAP[k].cell);
        n = put_s(store_buf, n, STORE_MAX, "\n");
    }
    plat_save(MAP_SLOT, store_buf, (uint32_t)n);
}
static void map_load(void)
{
    int n = plat_load(MAP_SLOT, store_buf, STORE_MAX - 1), sel;
    const char *p, *end;
    if (n < 8 || memcmp(store_buf, "FMXCC 1\n", 8)) { map_default(); return; }
    nmap = 0;
    for (p = store_buf + 8, end = store_buf + n; p < end;) {
        const char *ln = p, *eq, *b1, *b2, *le;
        char title[32];
        int t;
        while (p < end && *p != '\n') p++;
        le = p++;
        for (eq = ln; eq < le && *eq != '='; eq++) ;
        for (b1 = eq; b1 < le && *b1 != '|'; b1++) ;
        for (b2 = b1 + 1; b2 < le && *b2 != '|'; b2++) ;
        if (eq >= le || b1 >= le || b2 >= le || b1 - eq - 1 >= (int)sizeof title) continue;
        for (t = 0; eq + 1 + t < b1; t++) title[t] = eq[1 + t];
        title[t] = 0;
        map_set(get_int(ln, eq), page_find(title), get_int(b1 + 1, b2), get_int(b2 + 1, le));
    }
    sel = 0; map_sel = sel;
}

/* a CC's value onto its control */
static void cc_apply(par_t *p, int v)
{
    float u = (float)v / 127.0f;
    switch (p->kind) {
    case PK_ENUM: case PK_TOG: par_set_pos(p, (int)lrintf(u * (float)(p->n - 1))); break;
    case PK_BOOL: if (p->seti) p->seti(p, v >= 64); else *p->i = v >= 64; break;
    case PK_INT: par_put(p, p->lo + rintf(u * (p->hi - p->lo))); break;
    default: par_from01(p, u); break;
    }
}
static int map_cc(int cc, int v)                      /* 1: the CC drives a control (or was just learnt) */
{
    int k;
    if (learn_on) {
        if (map_set(cc, learn_pg, learn_var, learn_cell) == 0) {
            snprintf(ui_msg, sizeof ui_msg, "CC %d > %s", cc, page_par(learn_pg, learn_var, learn_cell)->name);
            map_due = plat_ms() + 800u;
        } else snprintf(ui_msg, sizeof ui_msg, "MAP FULL");
        ui_msg_until = plat_ms() + 2000u; learn_on = 0; cc_touched = 1;
        return 1;
    }
    for (k = 0; k < nmap; k++)
        if (MAP[k].cc == cc) {
            cc_apply(MAP[k].p, v);
            if (!MAP[k].p->uionly) ui_edited = 1;
            cc_touched = 1;
            return 1;
        }
    return 0;
}
static void learn_arm(int cell)
{
    par_t *p = cell >= 0 && cell < 8 ? cw_par[cell] : 0;
    rec_turned = 1;
    if (!p || ui_saving || p->uionly) { snprintf(ui_msg, sizeof ui_msg, "NO CC HERE"); ui_msg_until = plat_ms() + 1500u; learn_on = 0; return; }
    learn_on = 1; learn_pg = cur_idx(); learn_cell = cell;
    if (cell >= 4 && lower()) { learn_pg = below_idx(learn_pg); learn_cell = cell - 4; }   /* (a lower row is a page of its own) */
    learn_var = pages[learn_pg].variant ? pages[learn_pg].variant() : 0;
    learn_until = plat_ms() + 10000u;
    snprintf(ui_msg, sizeof ui_msg, "LEARN %s", p->name);
    ui_msg_until = learn_until;
    hdr_info();
}
static void learn_forget(void)                       /* REC alone while waiting: the control's CC goes */
{
    par_t *p = page_par(learn_pg, learn_var, learn_cell);
    int k;
    for (k = nmap - 1; k >= 0; k--) if (MAP[k].p == p) { map_remove(k); map_due = plat_ms() + 800u; }
    snprintf(ui_msg, sizeof ui_msg, "NO CC: %s", p->name);
    ui_msg_until = plat_ms() + 1500u; learn_on = 0;
}

/* ---- GLOBAL → CC MAP */
static float map_entry_getf(const par_t *p) { return (float)(map_sel + 1); }
static void map_entry_setf(const par_t *p, float v) { int k = (int)lrintf(v) - 1; map_sel = k < 0 ? 0 : k >= nmap ? (nmap ? nmap - 1 : 0) : k; }
static void map_entry_text(const par_t *p, char *b, int n) { if (nmap) snprintf(b, (size_t)n, "%d / %d", map_sel + 1, nmap); else snprintf(b, (size_t)n, "NONE"); }
static float map_cc_getf(const par_t *p) { return nmap ? (float)MAP[map_sel].cc : -1.0f; }
static void map_cc_setf(const par_t *p, float v)
{
    int cc = (int)lrintf(v), k;
    ccmap_t e;
    if (!nmap) return;
    e = MAP[map_sel];
    if (cc < 0) map_remove(map_sel);
    else { for (k = nmap - 1; k >= 0; k--) if (MAP[k].cc == cc && k != map_sel) { map_remove(k); if (k < map_sel) map_sel--; } MAP[map_sel].cc = cc; (void)e; }
    map_due = plat_ms() + 1500u;
}
static void map_cc_text(const par_t *p, char *b, int n) { if (nmap) snprintf(b, (size_t)n, "CC %d", MAP[map_sel].cc); else snprintf(b, (size_t)n, "OFF"); }
static void sym_ccmap(int x, int y, int w, int h, int a)
{
    int j, first = map_sel - 1, ly = y + 6;
    char b[48];
    if (!gfx_clip_hits(x, y, w, h)) return;
    if (!nmap) { gfx_text_c(x + w / 2, y + 22, gui_font_label, "HOLD REC AND TURN A KNOB,", GUI_INK_DIM); gfx_text_c(x + w / 2, y + 40, gui_font_label, "THEN MOVE A CC", GUI_INK_DIM); return; }
    if (first > nmap - 4) first = nmap - 4;
    if (first < 0) first = 0;
    for (j = first; j < nmap && j < first + 4; j++, ly += 21) {
        uint16_t c = j == map_sel ? GUI_INK : GUI_SYMBOL;
        snprintf(b, sizeof b, "%d", MAP[j].cc);
        gfx_text(x + 16, ly, gui_font_value, b, c);
        snprintf(b, sizeof b, "%s  %s", pages[MAP[j].pg].title, MAP[j].p->name);
        gfx_text(x + 52, ly + 2, gui_font_label, b, c);
        if (j == map_sel) gfx_seg((float)x + 6, (float)ly + 7, (float)x + 11, (float)ly + 7, 3.0f, GUI_INK);
    }
}
static int ccmap_arg(void) { int k, s = nmap * 131 + map_sel; for (k = 0; k < nmap; k++) s = s * 31 + MAP[k].cc * 7 + MAP[k].pg; return s & 0x7fffffff; }
static void build_ccmap_page(void)
{
    par_t *e = pI("ENTRY", 0, 0, 1, NMAP, U_PLAIN), *c = pI("CC", 0, 0, -1, 127, U_PLAIN);
    e->getf = map_entry_getf; e->setf = map_entry_setf; e->text = map_entry_text; e->uionly = 1;
    c->getf = map_cc_getf; c->setf = map_cc_setf; c->text = map_cc_text; c->uionly = 1; c->bi = 0;
    {   par_t *m = pB("LIGHT MOD", &pr_mcr); m->uionly = 2;   /* test26: the modulations every 4 samples, on a ramp (proto.c: g_mcr), kept with the settings */
        addp("CC MAP", G_GLO, SY_CCMAP, EN_BOTH, e, c, m, 0);
    }
}

/* ================================================================== pages in two rows
 * The pages are made section by section above; here they are put in order and paired: a "+" title is the second
 * row of the page before it, a "_" title the row in the lower half of the page (or row) before it, in place of its
 * drawing. Titles not listed keep their place at the end. SELECT goes through a page's rows: the first, its lower
 * row, the second, the second's lower row. */
static void sym_macro(int x, int y, int w, int h, int a)
{   /* the four macros as tall lit buttons: the lamp rises from the bottom to the macro's value; under each, where it goes */
    int k, j;
    if (!gfx_clip_hits(x, y, w, h)) return;
    for (k = 0; k < 4; k++) {
        int cx = CELL(k), cy = y + 30, top = cy - 22, bot = cy + 22, n = 0;
        float v = P.macro[k] < 0.0f ? 0.0f : P.macro[k] > 1.0f ? 1.0f : P.macro[k];
        gfx_sprite(&METER_BASE, cx, cy);
        if (v > 0.0f) gfx_light_below(&METER_LIGHT, cx, cy, &L_YELLOW, 255, bot - (int)lrintf(v * (float)(bot - top)), 3);
        gfx_sprite(&METER_SPEC, cx, cy);
        for (j = 0; j < 4; j++) {
            const mslot_t *m = &P.mx[MS_M1 + k][j];
            if (!m->dest) continue;
            if (n < 2) gfx_text_c(cx, bot + 12 + 11 * n, gui_font_label, dest_name(m->dest), dest_ok(m->dest) ? GUI_SYMBOL : GUI_INK_DIM);
            n++;
        }
        if (!n) gfx_text_c(cx, bot + 12, gui_font_label, "-", GUI_INK_DIM);
    }
}
static int act_eq(void) { return C.eq_on; }
static int act_clip(void) { return C.clip_on; }
static int act_f2(void) { return P.f2.type != F_OFF; }
static int act_gf2(void) { return P.gr.gf2.type != F_OFF; }
static int act_drive(void) { return P.dist != D_OFF; }
static int act_gdrive(void) { return P.gr.gdist != D_OFF; }
static void pages_arrange(void)
{
    static const char *const RENAME[][2] = {{"FX 1  C", "FX 1  MORE"}, {"FX 2  C", "FX 2  MORE"}};
    static const char *const ORDER[] = {
        "OSC 1", "+OSC 1  B", "OSC 2", "+OSC 2  B", "2 > 1  MOD", "+FM  XMOD", "NOISE  OS",
        "GRAIN", "_SAMPLE", "+GRAIN  B", "GRAIN  C", "+GRAIN  D",
        "FILTERS", "_ROUTING", "FILTER 1", "_FILTER 1  B", "FILTER 2", "_FILTER 2  B", "DRIVE", "_DRIVE  B", "TO F2",
        "G FILTERS", "_G ROUTING", "G FILTER 1", "_G FILTER 1  B", "G FILTER 2", "_G FILTER 2  B", "G DRIVE", "_G DRIVE  B", "G TO F2",
        "ENV 1  AMP", "+ENV 1  CURVES", "ENV 2", "+ENV 2  CURVES",
        "LFO 1", "+LFO 1  B", "LFO 1  SHAPE", "+LFO 1  POINTS", "LFO 2", "+LFO 2  B", "LFO 2  SHAPE", "+LFO 2  POINTS",
        "MATRIX",
        "ARP", "+ARP  B", "SEQ", "+STEP", "STEP  MORE", "+METRONOME",
        "EFFECTS", "_CHAIN", "FX 1", "_FX 1  B", "+FX 1  MORE", "FX 2", "_FX 2  B", "+FX 2  MORE", "EQ", "_EQ  B", "CLIPPER",
        "MACRO", "+AGE  MASTER", "VOICE", "+PLAY  CTRL", "MIDI", "+CC MAP"};
    int i, k, n = 0;
    for (i = 0; i < npages; i++)
        for (k = 0; k < (int)(sizeof RENAME / sizeof RENAME[0]); k++) if (!strcmp(pages[i].title, RENAME[k][0])) pages[i].title = RENAME[k][1];
    for (i = 0; i < npages; i++) pages[i].row2 = pages[i].below = 0;
    for (k = 0; k < (int)(sizeof ORDER / sizeof ORDER[0]); k++) {   /* in place: each listed page moved up to the next place */
        const char *t = ORDER[k] + (ORDER[k][0] == '+' || ORDER[k][0] == '_');
        for (i = n; i < npages; i++)
            if (!strcmp(pages[i].title, t)) {
                page_t g = pages[i];
                memmove(&pages[n + 1], &pages[n], sizeof(page_t) * (size_t)(i - n));
                pages[n] = g; pages[n].row2 = ORDER[k][0] == '+'; pages[n].below = ORDER[k][0] == '_'; n++;
                break;
            }
    }
    {   /* rows that belong to a module that can be off */
        static const struct { const char *t; int (*f)(void); } A[] = {
            {"EQ", act_eq}, {"EQ  B", act_eq}, {"CLIPPER", act_clip}, {"TO F2", act_f2}, {"G TO F2", act_gf2},
            {"DRIVE  B", act_drive}, {"G DRIVE  B", act_gdrive}};
        for (i = 0; i < npages; i++)
            for (k = 0; k < (int)(sizeof A / sizeof A[0]); k++) if (!strcmp(pages[i].title, A[k].t)) pages[i].active = A[k].f;
    }
}

/* ================================================================== the arpeggiator and the sequencer (fmx_seq.c) */
static const char *const N_AMODE[AM_N] = {"UP", "DOWN", "UP-DOWN", "DOWN-UP", "RND ONCE"};
static const char *const N_CLICK[MT_N] = {"OFF", "REC", "ON"};
static const char *const N_SQRATE[SQ_NRATE] = {"1/4", "1/6", "1/8", "1/12", "1/16", "1/24", "1/32", "1/48", "1/64"};
static void pct_text(const par_t *p, char *b, int n) { snprintf(b, (size_t)n, "%d %%", (int)lrintf(par_get(p))); }
static sqstep_t *sel_step(void) { int i = sq_sel; return &SQ.st[i < 0 ? 0 : i >= SQ_N ? SQ_N - 1 : i]; }
static float st_sel_getf(const par_t *p) { return (float)(sq_sel + 1); }
static void st_sel_setf(const par_t *p, float v) { sq_sel = (int)lrintf(v) - 1; ui_dirty_page = 1; }
static float st_note_getf(const par_t *p) { return (float)sel_step()->n[0]; }
static void st_note_setf(const par_t *p, float v)   /* (the first note; REST: all of them) */
{
    sqstep_t *t = sel_step(); int m = (int)lrintf(v);
    if (m < 0) st_clear(t); else t->n[0] = (int8_t)m;
}
static void st_note_text(const par_t *p, char *b, int n)
{
    static const char *const NN[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    const sqstep_t *t = sel_step(); int v = t->n[0], c = st_cnt(t);
    if (v < 0) snprintf(b, (size_t)n, "REST");
    else if (c > 1) snprintf(b, (size_t)n, "%s%d+%d", NN[v % 12], v / 12 - 1, c - 1);   /* a chord: its first note, and how many more */
    else snprintf(b, (size_t)n, "%s%d", NN[v % 12], v / 12 - 1);
}
static float st_vel_getf(const par_t *p) { return (float)sel_step()->vel; }
static void st_vel_setf(const par_t *p, float v) { sel_step()->vel = (uint8_t)lrintf(v); }
static const char *const N_SLEN[SQ_NLEN] = {"1/128", "1/64", "1/48", "1/32", "1/24", "1/16", "1/12", "1/16.", "1/8", "1/6", "1/8.",
                                            "1/4", "1/4.", "1/2", "1/2.", "1", "1+1/4", "1+1/2", "2", "3", "4", "8"};   /* (whole notes; . dotted) */
static int st_len_geti(const par_t *p) { return sel_step()->len; }
static void st_len_seti(const par_t *p, int k) { sel_step()->len = (uint8_t)(k < 0 ? 0 : k >= SQ_NLEN ? SQ_NLEN - 1 : k); }
static int st_fl_geti(const par_t *p) { return (sel_step()->fl & (int)(intptr_t)p->ctx) != 0; }
static void st_fl_seti(const par_t *p, int k) { sqstep_t *t = sel_step(); t->fl = (uint8_t)(k ? t->fl | (int)(intptr_t)p->ctx : t->fl & ~(int)(intptr_t)p->ctx); }
static int sq_clear_geti(const par_t *p) { return 0; }
static void sq_clear_seti(const par_t *p, int k)   /* CLEAR: either way it is turned (a CC: at 64 and over) */
{
    static uint32_t last;
    uint32_t now = plat_ms();
    (void)p; (void)k;
    if (now - last < 400u) return;                  /* (one turn of several detents: once) */
    last = now;
    iq_push(IQ_CLEAR, 0, 0, 0);                      /* (the render clears it: the recorder writes the steps there) */
    ui_sqv = 0;
    snprintf(ui_msg, sizeof ui_msg, "SEQ CLEARED"); ui_msg_until = plat_ms() + 1500u; hdr_info();
}
static void build_seq_pages(void)
{
    par_t *g, *sw, *pr, *len, *st, *nt, *vl, *gt, *cl, *sl, *ac, *st2;
    g = pI("GATE", &SQ.a_gate, 0, 1, 150, U_PLAIN); g->text = pct_text;
    addp("ARP", G_ARP, SY_TEXT, EN_BOTH, pB("ARP", &SQ.a_on), pE("MODE", &SQ.a_mode, N_AMODE, AM_N, 0), pE("RATE", &SQ.a_rate, N_SQRATE, SQ_NRATE, 0), g)->text = "ARPEGGIATOR";
    sw = pI("SWING", &SQ.a_swing, 0, 50, 100, U_PLAIN); sw->text = pct_text;
    pr = pI("PROB", &SQ.a_prob, 0, 0, 100, U_PLAIN); pr->text = pct_text;
    addp("ARP  B", G_ARP, SY_TEXT, EN_BOTH, sw, pr, 0, 0)->text = "ARPEGGIATOR";
    len = pI("LENGTH", &SQ.len, 0, 1, SQ_N, U_PLAIN);
    sw = pI("SWING", &SQ.swing, 0, 50, 100, U_PLAIN); sw->text = pct_text;
    cl = pB("CLEAR", 0); cl->geti = sq_clear_geti; cl->seti = sq_clear_seti;
    addp("SEQ", G_SEQ, SY_SEQ, EN_BOTH, len, pE("RATE", &SQ.rate, N_SQRATE, SQ_NRATE, 0), sw, cl);
    st = pI("STEP", 0, 0, 1, SQ_N, U_PLAIN); st->getf = st_sel_getf; st->setf = st_sel_setf; st->uionly = 1;
    nt = pI("NOTE", 0, 0, -1, 127, U_PLAIN); nt->getf = st_note_getf; nt->setf = st_note_setf; nt->text = st_note_text;
    vl = pI("VELOCITY", 0, 0, 1, 127, U_PLAIN); vl->getf = st_vel_getf; vl->setf = st_vel_setf;
    gt = pE("NOTE LEN", 0, N_SLEN, SQ_NLEN, 0); gt->geti = st_len_geti; gt->seti = st_len_seti;   /* (a note value: Elektron's LEN) */
    addp("STEP", G_SEQ, SY_SEQ, EN_BOTH, st, nt, vl, gt);
    st2 = pI("STEP", 0, 0, 1, SQ_N, U_PLAIN); st2->getf = st_sel_getf; st2->setf = st_sel_setf; st2->uionly = 1;
    sl = pB("SLIDE", 0); sl->geti = st_fl_geti; sl->seti = st_fl_seti; sl->ctx = (void *)(intptr_t)SF_SLIDE;
    ac = pB("ACCENT", 0); ac->geti = st_fl_geti; ac->seti = st_fl_seti; ac->ctx = (void *)(intptr_t)SF_ACC;
    addp("STEP  MORE", G_SEQ, SY_SEQ, EN_BOTH, st2, sl, ac, 0);
    cl = pE("CLICK", &mt_mode, N_CLICK, MT_N, 0); cl->uionly = 2;   /* (the device's settings: kept whatever the sound) */
    vl = pI("LEVEL", &mt_lvl, 0, 0, 100, U_PLAIN); vl->text = pct_text; vl->uionly = 2;
    addp("METRONOME", G_SEQ, SY_SEQ, EN_BOTH, cl, vl, 0, 0);
}
static uint16_t off_col(void) { return GUI_RGB(78, 78, 74); }
static void sym_seq(int x, int y, int w, int h, int a)
{   /* the section on screen (32 steps, two rows of 16): a note lit (an accent brighter, a slide joined to the step before,
     * a chord split by a dark line a note), a rest a dash; the step sounding marked under it, the one selected over it;
     * past LENGTH, dim. Under them the four sections: the one shown lit, the one playing marked */
    int k, j, cw = (w - 16) / 16, len = SQ.len, pos = sq_pos, sel = sq_sel, v0 = ui_sqv * 32, sw = (w - 16 - 12) / 4;
    static uint8_t cov[SQ_N];
    if (!gfx_clip_hits(x, y, w, h)) return;
    {   /* the steps a note before still sounds over (its LEN past its own step: on the sequence's loop) */
        float d = SQ_RATE[SQ.rate];
        int n = len < 1 ? 1 : len > SQ_N ? SQ_N : len;
        memset(cov, 0, sizeof cov);
        for (k = 0; k < n; k++) {
            int m;
            if (SQ.st[k].n[0] < 0) continue;
            m = (int)ceilf(SQ_LEN[SQ.st[k].len] / d - 0.001f) - 1;   /* (the steps after it that begin before it ends) */
            if (m > n - 1) m = n - 1;
            for (j = 1; j <= m; j++) cov[(k + j) % n] = 1;
        }
    }
    for (k = v0; k < v0 + 32; k++) {
        const sqstep_t *s = &SQ.st[k];
        int r = k - v0, cx = x + 8 + (r & 15) * cw, cy = y + h / 2 - 28 + (r >> 4) * 26, on = k < len, c = st_cnt(s);
        uint16_t off = GUI_RGB(78, 78, 74), col = !on ? off : s->fl & SF_ACC ? GUI_INK : GUI_SYMBOL;
        if (c) {
            int bh = 4 + (int)s->vel * 10 / 127;
            gfx_fill(cx + 1, cy + 14 - bh, cw - 3, bh, col);
            for (j = 1; j < c; j++) gfx_fill(cx + 1, cy + 14 - j * 3, cw - 3, 1, GUI_RGB(20, 20, 18));
            if ((s->fl & SF_SLIDE) && (r & 15)) gfx_fill(cx - 2, cy + 8, 3, 2, col);
        } else gfx_fill(cx + 1, cy + 12, cw - 3, 2, on ? GUI_INK_DIM : off);
        if (cov[k]) gfx_fill(cx - 1, cy + 15, cw + 1, 2, GUI_RGB(70, 170, 235));   /* under a long note (joined: one line) */
        if (k == pos) gfx_fill(cx + 1, cy + 17, cw - 3, 3, GUI_INK);
        if (k == sel) gfx_fill(cx + 1, cy - 3, cw - 3, 2, sq_rec ? 0xF8A2 : GUI_INK);
    }
    for (k = 0; k < 4; k++) {
        int sx = x + 8 + k * (sw + 4), sy = y + h / 2 + 30, on = k * 32 < len;
        gfx_fill(sx, sy, sw, 3, k == ui_sqv ? GUI_INK : on ? GUI_INK_DIM : off_col());
        if (pos >= 0 && pos / 32 == k) gfx_fill(sx + sw / 2 - 3, sy + 5, 6, 3, GUI_INK);
    }
}

/* ================================================================== input */
static uint32_t keys_was, btn_was;
static int key_note[NKEYS];


static void ui_midi(void)
{
    uint8_t m[3];
    while (plat_midi_in(m)) {
        int st = m[0] & 0xf0;
        if (m[0] == 0xf8) { iq_push(IQ_CLK, 0, 0, plat_midi_age()); continue; }   /* the MIDI clock: the sequencer and arpeggiator follow it */
        if (m[0] == 0xfa) { iq_push(IQ_START, 0, 0, 0); continue; }
        if (m[0] == 0xfb) { iq_push(IQ_CONT, 0, 0, 0); continue; }
        if (m[0] == 0xfc) { iq_push(IQ_XSTOP, 0, 0, 0); continue; }
        if (m[0] >= 0xf0) continue;
        if (pr_ch && (m[0] & 15) != pr_ch - 1) continue;   /* another channel */
        if (st == 0xc0) { if (pr_prg && m[1] != ui_preset) preset_load(m[1]); continue; }
        if (st == 0xb0 && pr_pcc && m[1] == pr_pcc) { if (m[2] != ui_preset) preset_load(m[2]); continue; }
        if (st == 0x90 && m[2]) { iq_push(IQ_ON, m[1], m[2], 0); midi_led = 255; }   /* (through the arpeggiator and the recorder: fmx_seq.c) */
        else if (st == 0x80 || (st == 0x90 && !m[2])) iq_push(IQ_OFF, m[1], 0, 0);
        else if (st == 0xb0 && m[1] < 120 && map_cc(m[1], m[2])) ;
        else if (st == 0xb0 && m[1] == 1) P.mw = (float)m[2] / 127.0f;
        else if (st == 0xb0 && (m[1] == 123 || m[1] == 120)) iq_push(IQ_PANIC, 0, 0, 0);
        else if (st == 0xd0) P.at = (float)m[1] / 127.0f;
        else if (st == 0xa0) P.at = (float)m[2] / 127.0f;
    }
}

static void msg_show(const char *t) { snprintf(ui_msg, sizeof ui_msg, "%s", t); ui_msg_until = plat_ms() + 1500u; hdr_info(); }
static void ui_buttons(void)
{
    static uint32_t arp_t0, seq_t0;
    static int arp_long, seq_long;
    uint32_t b = plat_buttons(), dn = b & ~btn_was, up = btn_was & ~b, now = plat_ms();
    btn_was = b;
    if (dn & (1u << B_REC)) rec_turned = 0;
    if ((up & (1u << B_REC)) && !rec_turned) {
        if (learn_on) learn_forget();
        else {                                        /* REC alone: recording on or off (stopped: step by step; playing: live) */
            sq_rec = !sq_rec;
            msg_show(!sq_rec ? "REC OFF" : sq_play ? "REC LIVE" : "REC STEP");
            if (sq_rec) { ui_edited = 1; gui_dirty(0, 0, GUI_W, HDR_DIRTY); }
            ui_dirty_page = 1;
        }
    }
    if ((dn & (1u << B_PLAY)) && (b & (1u << B_REC))) {   /* REC held, PLAY: the metronome on or off (PLAY does nothing else) */
        rec_turned = 1; dn &= ~(1u << B_PLAY);
        mt_mode = mt_mode == MT_OFF ? MT_REC : MT_OFF; prefs_due = now + 1500u;
        msg_show(mt_mode ? "CLICK REC" : "CLICK OFF"); ui_dirty_page = 1;
    }
    if (dn & ~(1u << B_REC)) learn_on = 0;            /* another button: not waiting any more */
    /* ARP: its pages; held half a second, the arpeggiator on or off */
    if (dn & (1u << B_ARP)) { arp_t0 = now; arp_long = 0; }
    if ((b & (1u << B_ARP)) && !arp_long && now - arp_t0 >= 500u) {
        arp_long = 1; SQ.a_on = !SQ.a_on; msg_show(SQ.a_on ? "ARP ON" : "ARP OFF");
        if (!ui_edited) { ui_edited = 1; gui_dirty(0, 0, GUI_W, HDR_DIRTY); }
        ui_dirty_page = 1;
    }
    if ((up & (1u << B_ARP)) && !arp_long) group_go(G_ARP);
#ifdef FMX_BENCH
    {   /* (bench: HOME held shows the bench page or leaves it; any other button leaves it) */
        static uint32_t home_t0; static int home_long;
        if (dn & (1u << B_HOME)) { home_t0 = now; home_long = 0; }
        if ((b & (1u << B_HOME)) && !home_long && now - home_t0 >= 600u) { home_long = 1; bn_view = !bn_view; if (bn_view) bn_show(); else ui_dirty_page = 1; }
        if (bn_view && (dn & ~(1u << B_HOME))) { bn_view = 0; ui_dirty_page = 1; }
    }
#endif
    /* SEQ: its pages (recording step by step: a rest); held, everything off (a stuck note, a runaway loop) */
    if (dn & (1u << B_SEQ)) { seq_t0 = now; seq_long = 0; }
    if ((b & (1u << B_SEQ)) && !seq_long && now - seq_t0 >= 600u) { seq_long = 1; iq_push(IQ_PANIC, 0, 0, 1); msg_show("ALL OFF"); }
    if ((up & (1u << B_SEQ)) && !seq_long) {
        if (sq_rec && !sq_play) { iq_push(IQ_REST, 0, 0, 0); msg_show("REST"); }
        else group_go(G_SEQ);
    }
    if (!dn) return;
    if (dn & (1u << B_SAVE)) {
        if (ui_saving) save_store(); else save_open();
        return;
    }
    if (ui_saving) { ui_saving = 0; ui_dirty_page = 1; if (dn & (1u << B_HOME)) return; }   /* any other button: leave without saving */
    if (dn & (1u << B_OCTDN)) { if (ui_oct > -3) ui_oct--; ui_dirty_page = 1; }
    if (dn & (1u << B_OCTUP)) { if (ui_oct < 3) ui_oct++; ui_dirty_page = 1; }
    if (dn & (1u << B_EDIT)) group_go(G_OSC);
    if (dn & (1u << B_SCL)) group_go(G_FILT);
    if (dn & (1u << B_ENV)) group_go(G_ENV);
    if (dn & (1u << B_LFO)) group_go(G_LFO);
    if (dn & (1u << B_FX)) group_go(G_FX);
    if (dn & (1u << B_GLO)) group_go(G_GLO);
    if (dn & (1u << B_HOME)) { ui_page = 0; while (!page_on(ui_page)) ui_page++; ui_row = 0; ui_sub = 0; ui_dirty_page = 1; }
    if (dn & (1u << B_PLAY)) iq_push(sq_play ? IQ_STOP : IQ_PLAY, 0, 0, 0);
}

static void ui_encoders(void)
{
    int i, d;
#ifdef FMX_BENCH
    if (bn_view) {                                    /* the bench page: ALGO and SELECT its screens, PRESET the sound */
        d = plat_enc(EN_ALGO) + plat_enc(EN_SELECT);
        if (d) { bn_scr = (bn_scr + (d > 0 ? 1 : BN_SCR - 1)) % BN_SCR; bn_show(); }
        d = plat_enc(EN_PRESET);
        if (d) preset_step(d);
        for (i = 0; i < 4; i++) (void)plat_enc(EN_K1 + i);
        return;
    }
#endif
    d = plat_enc(EN_ALGO);
    if (d) {
        if (ui_saving) { ui_saving = 0; ui_dirty_page = 1; }
        else if (cur()->group == G_SEQ) {               /* the sequencer's pages: ALGO the section of 32 steps (SEQ the pages) */
            char m[24]; ui_sqv = (ui_sqv + (d > 0 ? 1 : 3)) & 3;
            snprintf(m, sizeof m, "STEPS %d-%d", ui_sqv * 32 + 1, ui_sqv * 32 + 32); msg_show(m);
        } else page_step(d > 0 ? 1 : -1);
    }
    d = plat_enc(EN_SELECT);
    if (d && !ui_saving) {                               /* SELECT: the next part of the page (row 1, its lower row, row 2, row 2's lower row) */
        int st[4], n = 0, k, at = 0, now = cur_idx() * 2 + ui_sub, r2 = row2_idx(ui_page);
        if (row_has(ui_page)) { st[n++] = ui_page * 2; if (below_idx(ui_page) >= 0 || pages[ui_page].lo[0]) st[n++] = ui_page * 2 + 1; }
        if (r2 >= 0) { st[n++] = r2 * 2; if (below_idx(r2) >= 0 || pages[r2].lo[0]) st[n++] = r2 * 2 + 1; }
        for (k = 0; k < n; k++) if (st[k] == now) at = k;
        if (n > 1) {
            at = (at + (d > 0 ? 1 : n - 1)) % n;
            ui_row = st[at] / 2 != ui_page; ui_sub = st[at] & 1; ui_dirty_page = 1;
        }
    }
    d = plat_enc(EN_PRESET);
    if (d && !ui_saving) preset_step(d);
    for (i = 0; i < 4; i++) {
        int c = i + (ui_sub ? 4 : 0);
        d = plat_enc(EN_K1 + i);
        if (d && (plat_buttons() & (1u << B_REC))) {
            int pg = c >= 4 && lower() ? below_idx(cur_idx()) : cur_idx(), cc = c >= 4 && lower() ? c - 4 : c;
            if (!learn_on || learn_cell != cc || learn_pg != pg) learn_arm(c); else rec_turned = 1;
            continue;
        }
        if (d && cw_par[c] && !ui_dirty_page) {
            par_t *p = cw_par[c];
            int was_var = cur()->variant ? cur()->variant() : 0;
            const page_t *was_lo = lower();
            par_turn(p, d);
            if (!p->uionly && !ui_edited) { ui_edited = 1; gui_dirty(0, 0, GUI_W, HDR_DIRTY); }
            if (p->uionly == 2) { prefs_due = plat_ms() + 1500u; g_eco_req = pr_eco; g_mcr = pr_mcr; }
            if (p->getf == map_cc_getf) ui_dirty_page = 1;
            if (cw_hide[c]) {                         /* a drawn control: its value in the header for a moment */
                char b[16];
                par_text(p, b, sizeof b);
                snprintf(ui_msg, sizeof ui_msg, "%s", b); ui_msg_until = plat_ms() + 1500u; hdr_info();
            }
            if ((cur()->variant ? cur()->variant() : 0) != was_var || p->seti == engine_seti || lower() != was_lo) ui_dirty_page = 1;   /* the page's controls follow a selector */
            else {
                int j;
                cell_sync(c, 1);
                for (j = 0; j < 8; j++) if (j != c) cell_sync(j, 0);   /* (a selector on the matrix page changes its neighbours) */
            }
        }
    }
}

static void ui_leds(void)
{
    static const int gb[G_N] = {B_EDIT, B_SCL, B_ENV, B_LFO, B_ARP, B_FX, B_GLO, B_SEQ};
    uint32_t b = ui_saving ? 1u << B_SAVE : 1u << gb[pages[ui_page].group];
    if (sq_play) b |= 1u << B_PLAY;
    if (SQ.a_on) b |= 1u << B_ARP;
    if (sq_rec) b |= 1u << B_REC;
    if (learn_on && ((plat_ms() >> 8) & 1)) b |= 1u << B_REC;   /* waiting for a CC: REC blinks */
    if (ui_oct < 0) b |= 1u << B_OCTDN;
    if (ui_oct > 0) b |= 1u << B_OCTUP;
    plat_leds(b, plat_keys());
}

#ifdef FMX_BENCH_SETUP
/* bench builds (-D FMX_BENCH -D FMX_BENCH_SETUP=N): a sound to measure, set at the start (for fm1-emu, not to install) */
static void bench_setup(int k)
{
    static const int dt[8] = {D_SOFT, D_HARD, D_TUBE, D_FUZZ, D_CHEB, D_FOLD, D_CRUSH, D_RECT};
    switch (k) {
    case 1: preset_load(0); break;                                                      /* INIT */
    case 2: preset_load(0); P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 800.0f; break;   /* + a 24 dB low-pass */
    case 3: preset_load(1); break;                                                      /* ACID LINE */
    case 4: case 5: case 6: case 7: case 8: case 9: case 10: case 11:                   /* INIT, LP, one distortion after, 2X OS */
        preset_load(0); P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 1500.0f; P.dist = dt[k - 4]; P.drive = 6.0f; P.mix = 1.0f; P.oversample = 1; P.distpos = DP_POST; break;
    case 12: preset_load(4); break;                                                     /* UNISON LEAD */
    case 13: preset_load(0); P.uni = 5; P.detune = 25.0f; break;                        /* INIT, unison 5 */
    case 14: preset_load(12); break;                                                    /* GRAIN PAD */
    case 15: preset_load(12); P.gr.overlap = 16.0f; P.gr.size = 1000.0f; break;          /* GRAIN PAD at the densest */
    case 16: preset_load(13); break;                                                    /* GRAIN GLITCH */
    case 17: preset_load(5); break;                                                     /* FM GROWL */
    case 18: preset_load(7); break;                                                     /* SCREAMER */
    case 19: preset_load(9); break;                                                     /* XMOD FUZZ */
    case 20: preset_load(3); break;                                                     /* SYNC BASS */
    case 21: preset_load(0); P.uni = 5; P.detune = 25.0f; P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 1500.0f; P.dist = D_TUBE; P.drive = 6.0f; P.oversample = 1; P.distpos = DP_POST; break;
    case 22: preset_load(14); break;                                                    /* GRAIN DRONE */
    case 23: case 24: case 25:                                                          /* the heaviest one voice: unison 5, oscillators at 8x / 4x / 2x, both filters, CHEB between them, 2X */
        preset_load(0); P.uni = 5; P.detune = 25.0f; P.osc_os = k == 23 ? 8 : k == 24 ? 4 : 2; P.xm12 = 0.6f; P.xm21 = 0.6f; P.fm = 2.0f; P.lvl2 = 1.0f; P.noise = 0.5f;
        P.ftype = F_SVF; P.fmode = FM_SCREAM; P.f2.type = F_SVF; P.f2.mode = FM_DNOTCH; P.route = RT_SERIAL;
        P.dist = D_CHEB; P.drive = 20.0f; P.oversample = 1; P.distpos = DP_MID; break;
    case 32: case 33: case 34: case 35:                                                 /* test29, POST FX: INIT, LP 800 + 2 NOTCH in series, REVERB; 32/34 in the voices,
                                                                                         * 33/35 filter 2 after the effects; 32/33 one note held (C3), 34/35 three (C3 E3 G3) */
        preset_load(0); P.ftype = F_SVF; P.fmode = FM_LP; P.fcut = 800.0f; P.f2.type = F_SVF; P.f2.mode = FM_DNOTCH; P.route = RT_SERIAL;
        C.fx[0].type = FX_REVERB; P.fpost = k == 33 || k == 35 ? FP_F2 : FP_OFF; P.s = 1.0f;
        iq_push(IQ_ON, 48, 100, 0);
        if (k >= 34) { iq_push(IQ_ON, 52, 100, 0); iq_push(IQ_ON, 55, 100, 0); }
        bn_view = 1; break;
    case 26: preset_load(8); break;                                                     /* PWM CHORD */
    case 27: case 28:                                                                   /* INIT, unison 5, two filters (SCREAM + DNOTCH / NOTCH + BP), TUBE at 2X between them */
        preset_load(0); P.uni = 5; P.detune = 25.0f; P.ftype = F_SVF; P.fmode = k == 27 ? FM_SCREAM : FM_NOTCH; P.f2.type = F_SVF; P.f2.mode = k == 27 ? FM_DNOTCH : FM_BP;
        P.route = RT_SERIAL; P.dist = D_TUBE; P.drive = 6.0f; P.oversample = 1; P.distpos = DP_MID; break;
    case 29: case 30: case 31: {                                                        /* test 23's freeze: osc 2, light FM from its wave, unison 2, ENV2 and LFO1 in the matrix, 2 NOTCH, SOFT, clipper; an arpeggio recorded, playing */
        static const int8_t A[16] = {48, 55, 60, 63, 67, 63, 60, 55, 48, 55, 60, 63, 67, 72, 67, 63};
        int i;
        preset_load(0); P.lvl2 = 0.8f; P.fm = 0.3f; P.fmsrc = 1; P.modwave = 1; P.xsrc = 1; P.uni = 2; P.detune = 15.0f;
        mx_route(&P, MS_ENV2, MD_CUT, 2.0f); mx_route(&P, MS_LFO1, MD_PITCH2, 0.3f);
        P.ftype = F_SVF; P.fmode = FM_DNOTCH; P.dist = D_SOFT; P.drive = 4.0f; P.mix = 1.0f; C.clip_on = 1;
        for (i = 0; i < SQ_N; i++) { st_clear(&SQ.st[i]); SQ.st[i].vel = 100; SQ.st[i].len = SQ_LEN_DEF; SQ.st[i].fl = 0; }
        for (i = 0; i < 16; i++) SQ.st[i].n[0] = A[i];
        SQ.len = 16; SQ.rate = 4;
        if (k >= 30) {                                                                  /* test 25's measure on the FM-1: one note held (C3), the bench page up; 31: filter 2 ACID too */
            if (k == 31) ft_set(&FR[1], FT_ACID);
            iq_push(IQ_ON, 48, 100, 0);
            bn_view = 1;
        }
        break;
    }
    }
    P.r = P.r > 0.3f ? P.r : 0.3f;
}
#endif

/* ================================================================== the app (Ravel's entry points) */
void ravel_start(void)
{
    synth_init();
    sq_default(); sq_reset();
    g_clk = sq_clock; g_post = sq_post;
    build_pages();
    build_extra_pages();
    build_ccmap_page();
    build_seq_pages();
    pages_arrange();
    gui_light_init(&L_AMBER, GUI_AMBER);
    gui_light_init(&L_YELLOW, GUI_YELLOW);
    gui_light_init(&L_BLUE, GUI_BLUE);
    gui_screws(1);
    gui_rust_set(0);
    ui_msg[0] = 0; ui_saving = 0; prefs_due = 0;
    prefs_load();
#ifdef FMX_BENCH
    bn_calibrate();
#endif
    user_scan();
    learn_on = 0; cc_touched = 0;
    map_load();
    preset_load(1);
#ifdef FMX_BENCH_SETUP
    bench_setup(FMX_BENCH_SETUP);
#endif
    ui_page = 0; ui_row = 0;
    ui_dirty_page = 1;
}

static void keys_render(void)                       /* the panel's keys, read by the render: a note starts or ends at once,
                                                      * however busy the UI is (and the UI never touches a voice) */
{
    uint32_t k = plat_keys(), ch = k ^ keys_was;
    int i;
    for (i = 0; i < NKEYS; i++)
        if (ch & (1u << i)) {
            if (k & (1u << i)) { key_note[i] = 53 + i + 12 * ui_oct; sq_in_on(key_note[i], 127, 0); midi_led = 255; }
            else sq_in_off(key_note[i]);
        }
    keys_was = k;
}
void rv_render(int32_t *out, int frames)
{
    if (!g_hold) keys_render();
    FMX_FAR(synth_render)(out, frames);
}

void ui_input_only(void)
{
    ui_midi();
}

void ui_frame(void)
{
#ifdef FMX_FM1
    static int c2_tried;
    if (!c2_tried) {                                  /* the second core, on from the start; after a crash or reset while it ran, off until power-off */
        c2_tried = 1;
        if (plat_par_on(1) == 0) g_cores2 = 1;
        else { snprintf(ui_msg, sizeof ui_msg, "ONE CORE"); ui_msg_until = plat_ms() + 3000u; }
    }
    if (g_core_lost == 1) {                           /* the second core gave up while playing: half the voices fit until power-off */
        g_core_lost = 2;
        snprintf(ui_msg, sizeof ui_msg, "ONE CORE NOW"); ui_msg_until = plat_ms() + 6000u; hdr_info();
    }
#endif
    ui_input_only();
    ui_buttons();
    ui_encoders();
    if (!ui_saving) {   /* a module switched off (or on), a selector moved: the page or row on screen may come or go */
        static int sig = -1;
        int sg;
        if (!page_on(ui_page)) { int g = pages[ui_page].group, i; for (i = 0; i < npages && !page_on(i); i++) { } ui_page = page_on(group_first(g)) ? group_first(g) : i; ui_row = 0; ui_sub = 0; ui_dirty_page = 1; }
        if (ui_sub && !has_lower()) { ui_sub = 0; ui_dirty_page = 1; }
        sg = ui_page * 16 + row_has(ui_page) * 8 + has_row2(ui_page) * 4 + (lower() != 0) * 2 + ui_row;
        if (sg != sig) { sig = sg; ui_dirty_page = 1; }
    }
#ifdef FMX_BENCH
    if (bn_view && ui_dirty_page) bn_show();
#endif
    if (ui_dirty_page) page_show();
    hdr_tick();
#ifdef FMX_BENCH
    {   /* the header: how much of a core the voices and the effects take (% of 8163 cycles a sample at 360 MHz) */
        static uint32_t seen;
        if (bn_frames_s && bn_voice_s + bn_frames_s != seen) {
            uint32_t per = 360000000u / 44100u;           /* against the real 360 MHz, whatever clock the emulator runs at */
            seen = bn_voice_s + bn_frames_s;
            if (bn_view) { gui_dirty(0, 26, GUI_W, GUI_H - 26); goto bn_done; }
            /* the main core's whole block (its voices, the wait, the tape) and the second core's (its voices, the effects) */
            snprintf(ui_hdr_page, sizeof ui_hdr_page, "K0 %u K1 %u", (unsigned)((uint64_t)bn_voice_s * 100u / ((uint64_t)bn_frames_s * per)),
                     (unsigned)((uint64_t)bn_chain_s * 100u / ((uint64_t)bn_frames_s * per)));
            {   /* the second line, in turn, two seconds each:
                 * 1. the cores running, the notes sounding / allowed, the guard's average load (%), and its state: X the effects
                 *    bypassed, R something made cheaper (unison, oversampling, clipper, disperser, grains), nothing: all as set; E: ECO
                 * 2. OS oscillators, FI filters (and noise), DI distortion: % of a core, all the voices together
                 * 3. M the modulations (ENV2, LFOs, matrix, AGE), R the routed patch, A ENV1 and the output, G the grains
                 * 4. F1 F2 the two effects, EC the EQ and the clipper */
                unsigned sc = (unsigned)(plat_ms() / 2000u) % 4u, pc[BM_N], k;
                uint64_t dn = (uint64_t)bn_frames_s * per;
                int rl = g_dos_off || g_osc_cap < 8 || g_uni_cap < NU || g_clip_cap < 4 || g_disp_cap < DPN || g_grmax < GRN;
                for (k = 0; k < BM_N; k++) pc[k] = (unsigned)((uint64_t)bn_ms[k] * 1700u / dn);
                if (sc == 0) snprintf(ui_hdr_info, sizeof ui_hdr_info, "%dC N%d/%d L%u%s%s", g_cores2 ? 2 : 1, synth_voices_on(), g_vlim,
                                      (unsigned)(g_lavg * 100.0f + 0.5f), g_fx_off ? "X" : rl ? "R" : "", g_eco ? "E" : "");
                else if (sc == 1) snprintf(ui_hdr_info, sizeof ui_hdr_info, "OS%u FI%u DI%u", pc[BM_OSC], pc[BM_FIL], pc[BM_DIS]);
                else if (sc == 2) snprintf(ui_hdr_info, sizeof ui_hdr_info, "M%u R%u A%u G%u", pc[BM_MO] + pc[BM_E2] + pc[BM_LF] + pc[BM_MX], pc[BM_RT], pc[BM_AMP], pc[BM_GR]);
                else snprintf(ui_hdr_info, sizeof ui_hdr_info, "F1 %u F2 %u EC%u", pc[BM_FX1], pc[BM_FX2], pc[BM_EQC]);
            }
            gui_dirty(0, 0, GUI_W, HDR_DIRTY);
        }
        bn_done:;
    }
#endif
    {   /* the guard's last step (fmx_synth.c): the sound silenced, the processor too busy for even one voice; said */
        static int was_over;
        if (!g_vlim && !was_over) msg_show("CPU OVERLOAD");
        was_over = !g_vlim;
    }
    {   /* the step selected moved (recording step by step, STEP): its section on screen */
        static int was_sel = -1;
        int sl = sq_sel;
        if (sl != was_sel) { was_sel = sl; if (sl >= 0 && sl < SQ_N) ui_sqv = sl / 32; }
    }
    if (!has_lower()) gui_symbol_set(&w_sym, sym_arg());
    else if (lower() && lower()->drawn) gui_symbol_set(&w_sym, sym_arg_of(lower()));
    if (ui_msg[0] && (int32_t)(ui_msg_until - plat_ms()) <= 0) { ui_msg[0] = 0; hdr_info(); }
    if (prefs_due && (int32_t)(prefs_due - plat_ms()) <= 0) { prefs_due = 0; prefs_save(); }
    if (map_due && (int32_t)(map_due - plat_ms()) <= 0) { map_due = 0; map_save(); }
    if (learn_on && (int32_t)(learn_until - plat_ms()) <= 0) learn_on = 0;
    if (cc_touched) {
        int i, v = cur()->variant ? cur()->variant() : 0;
        cc_touched = 0;
        if (v != shown_var) ui_dirty_page = 1;
        else for (i = 0; i < 8; i++) cell_sync(i, 0);
        gui_dirty(0, 0, GUI_W, HDR_DIRTY);
    }
    gui_led_set(&w_midi, midi_led);
    midi_led = midi_led > 40 ? midi_led - 40 : 0;
    gui_age_set((unsigned)(P.age * 255.0f));
    gui_tick(plat_ms());
    gui_flush();
    ui_leds();
}

/* for the emulator page: what is on screen, so it can show the four controls' names beside the knobs */
int fmx_page_count(void) { return pages_on(); }
const char *fmx_cell_name(int i) { int c = i + (ui_sub ? 4 : 0); return i >= 0 && i < 4 && cw_par[c] ? cw_par[c]->name : ""; }
const char *fmx_page_title(void) { return cur()->title; }
const char *fmx_preset_name(void) { return preset_name(ui_preset); }
int fmx_preset(void) { return ui_preset; }
int fmx_preset_count(void) { return NTOTAL; }
const char *fmx_preset_name_at(int i) { return preset_name(i); }
void fmx_preset_load(int i) { preset_load(i); }
int fmx_preset_factory(void) { return NPRESETS; }
int fmx_playing(void) { return sq_play; }
int fmx_voices(void) { return synth_voices_on(); }
float fmx_peak(void) { return fx_peak; }
const char *fmx_sound_text(void) { int n = sound_encode("", store_buf, (int)sizeof store_buf); store_buf[n > 0 ? n : 0] = 0; return store_buf; }   /* (for the tests) */
