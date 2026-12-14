/* SPDX-License-Identifier: GPL-3.0-only */
/* A small C library for the freestanding WebAssembly build of the synth (no emscripten, no wasi):
 * memory, strings, snprintf, and stubs for the file calls the PC prototype's test code names but never
 * runs here. The maths are in fmx_libm.c. */
#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>
#include "include/string.h"
#include "include/stdlib.h"
#include "include/stdio.h"

/* ------------------------------------------------------------- memory --- */
#ifndef FMX_NO_MEMFN                                /* (the FM-1's platform has its own: firmware/fm1/src/libc.c) */
void *memset(void *d, int c, unsigned long n)
{
    uint8_t *p = d;
    while (n--) *p++ = (uint8_t)c;
    return d;
}
void *memcpy(void *d, const void *s, unsigned long n)
{
    uint8_t *p = d;
    const uint8_t *q = s;
    if (!(((uintptr_t)p | (uintptr_t)q | n) & 3u)) {      /* (the voices copy a whole patch per sample: words) */
        uint32_t *pw = (uint32_t *)p; const uint32_t *qw = (const uint32_t *)q;
        for (n >>= 2; n; n--) *pw++ = *qw++;
        return d;
    }
    while (n--) *p++ = *q++;
    return d;
}
void *memmove(void *d, const void *s, unsigned long n)
{
    uint8_t *p = d;
    const uint8_t *q = s;
    if (p < q) while (n--) *p++ = *q++;
    else { p += n; q += n; while (n--) *--p = *--q; }
    return d;
}
int memcmp(const void *a, const void *b, unsigned long n)
{
    const uint8_t *p = a, *q = b;
    for (; n; n--, p++, q++) if (*p != *q) return *p - *q;
    return 0;
}
#endif

/* The heap: the end of the static data, grown a page at a time. Blocks carry their size; a freed block goes on
 * a list and is taken again by the next request it fits (the effects take a new state when their type changes,
 * always one of a handful of sizes). */
#ifdef FMX_ARENA                                     /* the FM-1: a fixed arena (in the RAM pool) */
static uint8_t fmx_arena[FMX_ARENA] __attribute__((aligned(16)));
static uintptr_t heap_top;
static uintptr_t heap_mark;                          /* (see fmx_heap_mark) */
size_t fmx_arena_used(void) { return heap_top ? heap_top - (uintptr_t)fmx_arena : 0; }
#else
extern unsigned char __heap_base;
static uintptr_t heap_top;
#endif
typedef struct blk { size_t size; struct blk *next; } blk_t;
static blk_t *free_list;
#define HDR 16u
void *malloc(size_t n)
{
    blk_t **pp, *b;
    size_t need = (n + 15u) & ~(size_t)15u;
#ifdef FMX_ARENA
    if (heap_mark) return 0;                         /* past the mark only the effects take memory, from their own ends (fmx_slot_calloc) */
#endif
    for (pp = &free_list; *pp; pp = &(*pp)->next)
        if ((*pp)->size >= need && (*pp)->size <= need * 2u + 64u) { b = *pp; *pp = b->next; return (uint8_t *)b + HDR; }
#ifdef FMX_ARENA
    if (!heap_top) heap_top = (uintptr_t)fmx_arena;
    {
        uintptr_t end = heap_top + HDR + need;
        if (end > (uintptr_t)fmx_arena + FMX_ARENA) return 0;
#else
    if (!heap_top) heap_top = ((uintptr_t)&__heap_base + 15u) & ~(uintptr_t)15u;
    {
        uintptr_t end = heap_top + HDR + need, have = (uintptr_t)__builtin_wasm_memory_size(0) * 65536u;
        if (end > have && __builtin_wasm_memory_grow(0, (end - have + 65535u) / 65536u) == (size_t)-1) return 0;
#endif
        b = (blk_t *)heap_top; b->size = need; heap_top = end;
        return (uint8_t *)b + HDR;
    }
}
void free(void *p)
{
    blk_t *b;
    if (!p) return;
    b = (blk_t *)((uint8_t *)p - HDR);
    b->next = free_list; free_list = b;
}
#ifdef FMX_ARENA
/* the arena's mark: what lies under it stays (the chain, taken at the start); above it, the effects' states. With all of them
 * freed (a new sound), the arena goes back to the mark in one piece: the free list does not join neighbours, so changing
 * between sounds with a delay (128 KB), a reverb (90 KB) and a chorus (32 KB) left it in pieces none of which fitted, and an
 * effect then played dry */
/* Test 7: still in pieces within a sound. Slot 1 a chorus (32 KB), slot 2 a delay (128 KB) above it, slot 1 turned to a reverb
 * (90 KB): the chorus's block too small, the room above the delay too, and the reverb played dry until the next sound. Now each
 * slot has its own end of what lies past the mark, slot 1 the bottom, slot 2 the top, and takes its state from there anew each
 * time its effect changes: the two meet only when both states together do not fit. */
static uintptr_t slot_end[2];                        /* slot 1: where its state ends (it grows up); slot 2: where its starts (down) */
static void slots_reset(void) { slot_end[0] = heap_mark; slot_end[1] = (uintptr_t)fmx_arena + FMX_ARENA; }
void fmx_heap_mark(void) { heap_mark = heap_top ? heap_top : (uintptr_t)fmx_arena; slots_reset(); }
void fmx_heap_release(void) { if (heap_mark) { heap_top = heap_mark; free_list = 0; slots_reset(); } }
void fmx_slot_reset(int k) { if (heap_mark) { if (k) slot_end[1] = (uintptr_t)fmx_arena + FMX_ARENA; else slot_end[0] = heap_mark; } }
void *fmx_slot_calloc(int k, size_t n)
{
    size_t need = HDR + ((n + 15u) & ~(size_t)15u);
    uint8_t *p;
    if (!heap_mark || slot_end[1] - slot_end[0] < need) return 0;
    if (k) { slot_end[1] -= need; p = (uint8_t *)slot_end[1]; }
    else { p = (uint8_t *)slot_end[0]; slot_end[0] += need; }
    ((blk_t *)p)->size = need - HDR;                 /* (a header as malloc's, so a free() of it is harmless: the list is not read past the mark) */
    memset(p + HDR, 0, n);
    return p + HDR;
}
#endif
void *calloc(size_t a, size_t b)
{
    void *p = malloc(a * b);
    if (p) memset(p, 0, a * b);
    return p;
}
void *realloc(void *p, size_t n)
{
    void *q;
    size_t old;
    if (!p) return malloc(n);
    old = ((blk_t *)((uint8_t *)p - HDR))->size;
    if (old >= n) return p;
    q = malloc(n);
    if (q) { memcpy(q, p, old); free(p); }
    return q;
}

/* ------------------------------------------------------------ strings --- */
size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
int strcmp(const char *a, const char *b) { while (*a && *a == *b) a++, b++; return (unsigned char)*a - (unsigned char)*b; }
int strncmp(const char *a, const char *b, size_t n) { for (; n; n--, a++, b++) { if (*a != *b || !*a) return (unsigned char)*a - (unsigned char)*b; } return 0; }
char *strcpy(char *d, const char *s) { char *r = d; while ((*d++ = *s++)) { } return r; }
char *strncpy(char *d, const char *s, size_t n) { size_t i = 0; for (; i < n && s[i]; i++) d[i] = s[i]; for (; i < n; i++) d[i] = 0; return d; }
char *strcat(char *d, const char *s) { strcpy(d + strlen(d), s); return d; }
char *strchr(const char *s, int c) { for (; *s; s++) if (*s == (char)c) return (char *)s; return c ? 0 : (char *)s; }
char *strrchr(const char *s, int c) { const char *r = 0; for (; *s; s++) if (*s == (char)c) r = s; return (char *)(c ? r : s); }
char *strstr(const char *h, const char *n) { size_t k = strlen(n); for (; *h; h++) if (!strncmp(h, n, k)) return (char *)h; return k ? 0 : (char *)h; }
int abs(int x) { return x < 0 ? -x : x; }
int atoi(const char *s) { return (int)strtol(s, 0, 10); }
long strtol(const char *s, char **e, int base)
{
    long v = 0; int neg = 0;
    while (*s == ' ') s++;
    if (*s == '-' || *s == '+') neg = *s++ == '-';
    if (!base) base = 10;
    for (;; s++) {
        int d = *s >= '0' && *s <= '9' ? *s - '0' : *s >= 'a' && *s <= 'z' ? *s - 'a' + 10 : *s >= 'A' && *s <= 'Z' ? *s - 'A' + 10 : 99;
        if (d >= base) break;
        v = v * base + d;
    }
    if (e) *e = (char *)s;
    return neg ? -v : v;
}
double strtod(const char *s, char **e)
{
    double v = 0, sc = 1; int neg = 0;
    while (*s == ' ') s++;
    if (*s == '-' || *s == '+') neg = *s++ == '-';
    for (; *s >= '0' && *s <= '9'; s++) v = v * 10 + (*s - '0');
    if (*s == '.') for (s++; *s >= '0' && *s <= '9'; s++) { sc *= 0.1; v += (*s - '0') * sc; }
    if (e) *e = (char *)s;
    return neg ? -v : v;
}
double atof(const char *s) { return strtod(s, 0); }
static uint32_t rand_s = 1u;
int rand(void) { rand_s = rand_s * 1103515245u + 12345u; return (int)((rand_s >> 1) & 0x7fffffff); }
void srand(unsigned s) { rand_s = s; }
void qsort(void *b, size_t n, size_t w, int (*cmp)(const void *, const void *))
{   /* insertion sort: only the prototype's tests sort, a few items */
    uint8_t *a = b, t[256];
    size_t i, j;
    if (w > sizeof t) return;
    for (i = 1; i < n; i++)
        for (j = i; j > 0 && cmp(a + (j - 1) * w, a + j * w) > 0; j--) {
            memcpy(t, a + j * w, w); memcpy(a + j * w, a + (j - 1) * w, w); memcpy(a + (j - 1) * w, t, w);
        }
}
void exit(int c) { (void)c; __builtin_trap(); }
void abort(void) { __builtin_trap(); }

/* ------------------------------------------------------------ snprintf --- */
typedef struct { char *p; size_t n, len; } out_t;
static void put(out_t *o, char c) { if (o->len + 1 < o->n) o->p[o->len] = c; o->len++; }
static void puts_n(out_t *o, const char *s, int n) { while (n-- > 0) put(o, *s++); }
static void pad(out_t *o, char c, int n) { while (n-- > 0) put(o, c); }

static int fmt_u(char *b, unsigned long long v, int base, int upper)
{
    char t[24]; int n = 0, i;
    const char *dg = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    do { t[n++] = dg[v % (unsigned)base]; v /= (unsigned)base; } while (v);
    for (i = 0; i < n; i++) b[i] = t[n - 1 - i];
    return n;
}
static int fmt_f(char *b, double v, int prec)
{   /* fixed point, prec digits after the point */
    int n = 0, i;
    unsigned long long ip, fp, sc = 1;
    if (v != v) { b[0] = 'n'; b[1] = 'a'; b[2] = 'n'; return 3; }
    if (v > 1e18) { b[0] = 'i'; b[1] = 'n'; b[2] = 'f'; return 3; }
    if (prec > 9) prec = 9;
    for (i = 0; i < prec; i++) sc *= 10u;
    v = v * (double)sc + 0.5;
    ip = (unsigned long long)(v / (double)sc);
    fp = (unsigned long long)v - ip * sc;
    n = fmt_u(b, ip, 10, 0);
    if (prec > 0) {
        char t[12]; int k = fmt_u(t, fp, 10, 0);
        b[n++] = '.';
        for (i = k; i < prec; i++) b[n++] = '0';
        for (i = 0; i < k; i++) b[n++] = t[i];
    }
    return n;
}

int vsnprintf(char *buf, size_t size, const char *f, va_list ap)
{
    out_t o = {buf, size, 0};
    for (; *f; f++) {
        int left = 0, plus = 0, space = 0, zero = 0, width = 0, prec = -1, lng = 0, n = 0, neg = 0;
        char b[64];
        const char *s = b;
        if (*f != '%') { put(&o, *f); continue; }
        for (f++;; f++) {
            if (*f == '-') left = 1; else if (*f == '+') plus = 1; else if (*f == ' ') space = 1; else if (*f == '0') zero = 1; else if (*f == '#') ; else break;
        }
        if (*f == '*') { width = va_arg(ap, int); f++; } else while (*f >= '0' && *f <= '9') width = width * 10 + (*f++ - '0');
        if (*f == '.') { f++; prec = 0; if (*f == '*') { prec = va_arg(ap, int); f++; } else while (*f >= '0' && *f <= '9') prec = prec * 10 + (*f++ - '0'); }
        while (*f == 'l' || *f == 'h' || *f == 'z') { if (*f == 'l') lng++; f++; }
        switch (*f) {
        case 'd': case 'i': {
            long long v = lng >= 2 ? va_arg(ap, long long) : lng ? va_arg(ap, long) : va_arg(ap, int);
            if (v < 0) { neg = 1; v = -v; }
            n = fmt_u(b, (unsigned long long)v, 10, 0);
            break;
        }
        case 'u': case 'x': case 'X': {
            unsigned long long v = lng >= 2 ? va_arg(ap, unsigned long long) : lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned);
            n = fmt_u(b, v, *f == 'u' ? 10 : 16, *f == 'X');
            break;
        }
#ifndef FMX_NO_DOUBLE                               /* (the FM-1's FPU is single precision: no %f there, see fmtf) */
        case 'f': case 'F': case 'g': case 'G': case 'e': {
            double v = va_arg(ap, double);
            if (v < 0) { neg = 1; v = -v; }
            if (*f == 'g' || *f == 'G') {   /* (enough for labels: %g as the shortest of a few fixed forms) */
                int p = prec < 0 ? 6 : prec ? prec : 1, mag = 0, k;
                double t = v;
                while (t >= 10.0 && mag < 18) { t /= 10.0; mag++; }
                k = p - 1 - mag; if (k < 0) k = 0;
                n = fmt_f(b, v, k);
                if (k > 0) { while (n > 0 && b[n - 1] == '0') n--; if (n > 0 && b[n - 1] == '.') n--; }
            } else n = fmt_f(b, v, prec < 0 ? 6 : prec);
            break;
        }
#endif
        case 'c': b[0] = (char)va_arg(ap, int); n = 1; break;
        case 's': s = va_arg(ap, const char *); if (!s) s = "(null)"; n = (int)strlen(s); if (prec >= 0 && n > prec) n = prec; break;
        case 'p': n = fmt_u(b, (uintptr_t)va_arg(ap, void *), 16, 0); break;
        case '%': b[0] = '%'; n = 1; break;
        default: b[0] = *f; n = 1; if (!*f) f--; break;
        }
        {
            char sign = neg ? '-' : plus && (*f == 'd' || *f == 'i' || *f == 'f' || *f == 'g') ? '+' : space && (*f == 'd' || *f == 'f') ? ' ' : 0;
            int tot = n + (sign != 0);
            if (!left && !zero) pad(&o, ' ', width - tot);
            if (sign) put(&o, sign);
            if (!left && zero) pad(&o, '0', width - tot);
            puts_n(&o, s, n);
            if (left) pad(&o, ' ', width - tot);
        }
    }
    if (o.n) o.p[o.len < o.n ? o.len : o.n - 1] = 0;
    return (int)o.len;
}
int snprintf(char *b, size_t n, const char *f, ...) { va_list ap; int r; va_start(ap, f); r = vsnprintf(b, n, f, ap); va_end(ap); return r; }
int sprintf(char *b, const char *f, ...) { va_list ap; int r; va_start(ap, f); r = vsnprintf(b, 1u << 20, f, ap); va_end(ap); return r; }

/* ---------------------------------------------------- no files here --- */
FILE *stdout, *stderr;
int printf(const char *f, ...) { (void)f; return 0; }
int fprintf(FILE *s, const char *f, ...) { (void)s; (void)f; return 0; }
int puts(const char *s) { (void)s; return 0; }
int putchar(int c) { return c; }
int fflush(FILE *s) { (void)s; return 0; }
void perror(const char *s) { (void)s; }
FILE *fopen(const char *p, const char *m) { (void)p; (void)m; return 0; }
int fclose(FILE *s) { (void)s; return 0; }
size_t fread(void *p, size_t a, size_t b, FILE *s) { (void)p; (void)a; (void)b; (void)s; return 0; }
size_t fwrite(const void *p, size_t a, size_t b, FILE *s) { (void)p; (void)a; (void)s; return b; }
int fseek(FILE *s, long o, int w) { (void)s; (void)o; (void)w; return -1; }
long ftell(FILE *s) { (void)s; return -1; }
int sscanf(const char *s, const char *f, ...) { (void)s; (void)f; return 0; }
