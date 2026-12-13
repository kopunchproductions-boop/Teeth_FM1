/* SPDX-License-Identifier: GPL-3.0-only */
/* Elementary functions for the freestanding WebAssembly build, worked in double precision (WebAssembly has
 * sqrt, floor, ceil, trunc and nearest as instructions; the rest is here). The float versions round the double
 * results, so they are accurate to the last bit or so of a float, which is what the DSP was written against. */
#include <stdint.h>
#include "include/math.h"

static const double LN2_HI = 6.93147180369123816490e-01, LN2_LO = 1.90821492927058770002e-10, INV_LN2 = 1.44269504088896338700;
static const double PIO2_HI = 1.57079632673412561417e+00, PIO2_LO = 6.07710050650619224932e-11, TWO_OVER_PI = 6.36619772367581382433e-01;

static double scalbn_i(double x, int k)
{
    union { double d; uint64_t u; } s;
    while (k > 1023) { x *= 0x1p1023; k -= 1023; }
    while (k < -1022) { x *= 0x1p-1022; k += 1022; }
    s.u = (uint64_t)(k + 1023) << 52;
    return x * s.d;
}

double exp(double x)
{
    double k, r, p;
    if (x != x) return x;
    if (x > 709.7) return __builtin_inf();
    if (x < -745.2) return 0.0;
    k = __builtin_rint(x * INV_LN2);
    r = (x - k * LN2_HI) - k * LN2_LO;              /* |r| <= ln2 / 2 */
    /* Taylor to r^13: under 1e-17 relative at |r| = 0.35 */
    p = 1.0 + r * (1.0 + r * (1.0 / 2 + r * (1.0 / 6 + r * (1.0 / 24 + r * (1.0 / 120 + r * (1.0 / 720 + r * (1.0 / 5040 + r * (1.0 / 40320 +
        r * (1.0 / 362880 + r * (1.0 / 3628800 + r * (1.0 / 39916800 + r * (1.0 / 479001600 + r * (1.0 / 6227020800.0)))))))))))));
    return scalbn_i(p, (int)k);
}
double exp2(double x) { return exp(x * 0.69314718055994530942); }

double log(double x)
{
    union { double d; uint64_t u; } v = {x};
    int e;
    double m, s, s2, t;
    if (x != x || x < 0.0) return __builtin_nan("");
    if (x == 0.0) return -__builtin_inf();
    if (__builtin_isinf(x)) return x;
    if (x < 0x1p-1022) { v.d = x * 0x1p54; e = (int)((v.u >> 52) & 0x7ff) - 1023 - 54; }
    else e = (int)((v.u >> 52) & 0x7ff) - 1023;
    v.u = (v.u & 0x000fffffffffffffull) | 0x3ff0000000000000ull;   /* m in [1, 2) */
    m = v.d;
    if (m > 1.41421356237309504880) { m *= 0.5; e++; }
    s = (m - 1.0) / (m + 1.0); s2 = s * s;      /* |s| <= 0.1716 */
    t = s2 * (1.0 / 3 + s2 * (1.0 / 5 + s2 * (1.0 / 7 + s2 * (1.0 / 9 + s2 * (1.0 / 11 + s2 * (1.0 / 13 + s2 * (1.0 / 15 + s2 * (1.0 / 17 + s2 / 19))))))));
    return (double)e * LN2_HI + ((double)e * LN2_LO + 2.0 * s + 2.0 * s * t);
}
double log2(double x) { return log(x) * 1.44269504088896340736; }
double log10(double x) { return log(x) * 0.43429448190325182765; }

double pow(double x, double y)
{
    double yi;
    int odd;
    if (y == 0.0) return 1.0;
    if (x == 1.0) return 1.0;
    if (x != x || y != y) return __builtin_nan("");
    yi = __builtin_trunc(y);
    if (x == 0.0) return y > 0.0 ? 0.0 : __builtin_inf();
    if (yi == y && __builtin_fabs(y) <= 8.0) {      /* small whole powers exactly, as a C library does */
        double r = 1.0, b = x; long long n = (long long)__builtin_fabs(y);
        while (n) { if (n & 1) r *= b; b *= b; n >>= 1; }
        return y < 0 ? 1.0 / r : r;
    }
    if (x < 0.0) {
        if (yi != y) return __builtin_nan("");
        odd = __builtin_fabs(yi) < 9007199254740992.0 && ((long long)yi & 1);
        x = exp(y * log(-x));
        return odd ? -x : x;
    }
    return exp(y * log(x));
}

/* sin and cos on [-pi/4, pi/4] (Taylor; under 2e-17 there) */
static double ksin(double x) { double z = x * x; return x + x * z * (-1.0 / 6 + z * (1.0 / 120 + z * (-1.0 / 5040 + z * (1.0 / 362880 + z * (-1.0 / 39916800 + z * (1.0 / 6227020800.0 + z * (-1.0 / 1307674368000.0))))))); }
static double kcos(double x) { double z = x * x; return 1.0 + z * (-0.5 + z * (1.0 / 24 + z * (-1.0 / 720 + z * (1.0 / 40320 + z * (-1.0 / 3628800 + z * (1.0 / 479001600 + z * (-1.0 / 87178291200.0))))))); }
static double reduce(double x, int *q)
{
    double k = __builtin_rint(x * TWO_OVER_PI);
    *q = (int)((long long)k & 3);
    return (x - k * PIO2_HI) - k * PIO2_LO;
}
double sin(double x)
{
    int q; double r;
    if (!__builtin_isfinite(x)) return __builtin_nan("");
    r = reduce(x, &q);
    switch (q) { case 0: return ksin(r); case 1: return kcos(r); case 2: return -ksin(r); default: return -kcos(r); }
}
double cos(double x)
{
    int q; double r;
    if (!__builtin_isfinite(x)) return __builtin_nan("");
    r = reduce(x, &q);
    switch (q) { case 0: return kcos(r); case 1: return -ksin(r); case 2: return -kcos(r); default: return ksin(r); }
}
double tan(double x)
{
    int q; double r, s, c;
    if (!__builtin_isfinite(x)) return __builtin_nan("");
    r = reduce(x, &q); s = ksin(r); c = kcos(r);
    return (q & 1) ? -c / s : s / c;
}

double atan(double x)
{
    double a = __builtin_fabs(x), r, z, t;
    int inv = a > 1.0;
    if (x != x) return x;
    if (inv) a = 1.0 / a;
    a = a / (1.0 + __builtin_sqrt(1.0 + a * a));    /* two halvings of the angle: |a| <= tan(pi/16) = 0.199 */
    a = a / (1.0 + __builtin_sqrt(1.0 + a * a));
    z = a * a;
    t = a * (1.0 + z * (-1.0 / 3 + z * (1.0 / 5 + z * (-1.0 / 7 + z * (1.0 / 9 + z * (-1.0 / 11 + z * (1.0 / 13 + z * (-1.0 / 15 + z * (1.0 / 17 + z * (-1.0 / 19 + z / 21))))))))));
    r = 4.0 * t;
    if (inv) r = 1.57079632679489661923 - r;
    return x < 0 ? -r : r;
}
double atan2(double y, double x)
{
    const double pi = 3.14159265358979323846;
    if (x > 0) return atan(y / x);
    if (x < 0) return y >= 0 ? atan(y / x) + pi : atan(y / x) - pi;
    return y > 0 ? pi / 2 : y < 0 ? -pi / 2 : 0.0;
}
double asin(double x) { return atan2(x, __builtin_sqrt((1.0 - x) * (1.0 + x))); }
double acos(double x) { return atan2(__builtin_sqrt((1.0 - x) * (1.0 + x)), x); }

double tanh(double x)
{
    double a = __builtin_fabs(x), e;
    if (a > 22.0) return x > 0 ? 1.0 : -1.0;
    if (a < 1e-5) return x * (1.0 - x * x / 3.0);
    e = exp(2.0 * a);
    e = (e - 1.0) / (e + 1.0);
    return x < 0 ? -e : e;
}
double sinh(double x) { double e = exp(x); return 0.5 * (e - 1.0 / e); }
double cosh(double x) { double e = exp(x); return 0.5 * (e + 1.0 / e); }
double fmod(double x, double y)
{
    double q;
    if (y == 0.0 || !__builtin_isfinite(x)) return __builtin_nan("");
    q = __builtin_trunc(x / y);
    return x - q * y;
}
double cbrt(double x) { return x < 0 ? -exp(log(-x) / 3.0) : x == 0 ? 0 : exp(log(x) / 3.0); }
double hypot(double a, double b) { return __builtin_sqrt(a * a + b * b); }

/* The float versions: the same reductions, shorter polynomials (each truncation error is under a float's
 * resolution on its interval), still worked in double. They are what the DSP calls per sample. */
static inline double fexp_k(double x)                /* e^x for |x| < 88 */
{
    double k = __builtin_rint(x * INV_LN2), r = x - k * 0.69314718055994530942, p;
    union { double d; uint64_t u; } s;
    p = 1.0 + r * (1.0 + r * (0.5 + r * (1.0 / 6 + r * (1.0 / 24 + r * (1.0 / 120 + r * (1.0 / 720 + r * (1.0 / 5040)))))));
    s.u = (uint64_t)((long long)k + 1023) << 52;
    return p * s.d;
}
static inline double fsin_k(double r) { double z = r * r; return r + r * z * (-1.0 / 6 + z * (1.0 / 120 + z * (-1.0 / 5040 + z * (1.0 / 362880)))); }
static inline double fcos_k(double r) { double z = r * r; return 1.0 + z * (-0.5 + z * (1.0 / 24 + z * (-1.0 / 720 + z * (1.0 / 40320 + z * (-1.0 / 3628800))))); }
static inline double flog_k(double x)                /* x > 0, finite, normal */
{
    union { double d; uint64_t u; } v = {x};
    int e = (int)((v.u >> 52) & 0x7ff) - 1023;
    double m, t, t2;
    v.u = (v.u & 0x000fffffffffffffull) | 0x3ff0000000000000ull;
    m = v.d;
    if (m > 1.41421356237309504880) { m *= 0.5; e++; }
    t = (m - 1.0) / (m + 1.0); t2 = t * t;
    return (double)e * 0.69314718055994530942 + 2.0 * t * (1.0 + t2 * (1.0 / 3 + t2 * (1.0 / 5 + t2 * (1.0 / 7 + t2 * (1.0 / 9)))));
}
float expf(float x)
{
    if (x != x) return x;
    if (x > 88.7f) return __builtin_inff();
    if (x < -103.0f) return 0.0f;
    return (float)fexp_k((double)x);
}
float exp2f(float x)
{
    double k, r, p;
    union { double d; uint64_t u; } s;
    if (x != x) return x;
    if (x > 128.0f) return __builtin_inff();
    if (x < -149.0f) return 0.0f;
    k = __builtin_rint((double)x); r = ((double)x - k) * 0.69314718055994530942;
    p = 1.0 + r * (1.0 + r * (0.5 + r * (1.0 / 6 + r * (1.0 / 24 + r * (1.0 / 120 + r * (1.0 / 720 + r * (1.0 / 5040)))))));
    s.u = (uint64_t)((long long)k + 1023) << 52;
    return (float)(p * s.d);
}
float logf(float x)
{
    if (!(x > 0.0f)) return x == 0.0f ? -__builtin_inff() : __builtin_nanf("");
    if (__builtin_isinf(x)) return x;
    return (float)flog_k((double)x);
}
float log2f(float x) { return x > 0.0f && !__builtin_isinf(x) ? (float)(flog_k((double)x) * 1.44269504088896340736) : logf(x); }
float log10f(float x) { return x > 0.0f && !__builtin_isinf(x) ? (float)(flog_k((double)x) * 0.43429448190325182765) : logf(x); }
float powf(float x, float y)
{
    double l;
    if (y == 0.0f || x == 1.0f) return 1.0f;
    if (x <= 0.0f || __builtin_isinf(x) || x != x || y != y || __builtin_isinf(y)) return (float)pow((double)x, (double)y);
    l = (double)y * flog_k((double)x);
    if (l > 88.7) return __builtin_inff();
    if (l < -103.0) return 0.0f;
    return (float)fexp_k(l);
}
static inline double freduce(double x, int *q) { double k = __builtin_rint(x * TWO_OVER_PI); *q = (int)((long long)k & 3); return (x - k * PIO2_HI) - k * PIO2_LO; }
float sinf(float x)
{
    int q; double r;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    if (__builtin_fabsf(x) > 1e5f) return (float)sin((double)x);
    r = freduce((double)x, &q);
    switch (q) { case 0: return (float)fsin_k(r); case 1: return (float)fcos_k(r); case 2: return (float)-fsin_k(r); default: return (float)-fcos_k(r); }
}
float cosf(float x)
{
    int q; double r;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    if (__builtin_fabsf(x) > 1e5f) return (float)cos((double)x);
    r = freduce((double)x, &q);
    switch (q) { case 0: return (float)fcos_k(r); case 1: return (float)-fsin_k(r); case 2: return (float)-fcos_k(r); default: return (float)fsin_k(r); }
}
float tanf(float x)
{
    int q; double r, s, c;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    if (__builtin_fabsf(x) > 1e5f) return (float)tan((double)x);
    r = freduce((double)x, &q); s = fsin_k(r); c = fcos_k(r);
    return (float)((q & 1) ? -c / s : s / c);
}
float tanhf(float x)
{
    double a = __builtin_fabs((double)x), e;
    if (a > 9.1) return x > 0 ? 1.0f : -1.0f;
    if (a < 0.004) return (float)(x * (1.0 - (double)x * x / 3.0));
    e = fexp_k(2.0 * a);
    e = (e - 1.0) / (e + 1.0);
    return (float)(x < 0 ? -e : e);
}
float atanf(float x) { return (float)atan(x); }
float atan2f(float y, float x) { return (float)atan2(y, x); }
float asinf(float x) { return (float)asin(x); }
float acosf(float x) { return (float)acos(x); }
float sinhf(float x) { double e = fexp_k((double)x); return (float)(0.5 * (e - 1.0 / e)); }
float coshf(float x) { double e = fexp_k((double)x); return (float)(0.5 * (e + 1.0 / e)); }
float fmodf(float x, float y) { return (float)fmod(x, y); }
float cbrtf(float x) { return (float)cbrt(x); }
float hypotf(float a, float b) { return (float)hypot(a, b); }
double jn(int n, double x)
{   /* Bessel function of the first kind (the prototype's FM tests only): its power series, fine for small x */
    double t = 1.0, s = 0.0, h = x * 0.5;
    int k;
    if (n < 0) return (n & 1 ? -1.0 : 1.0) * jn(-n, x);
    for (k = 1; k <= n; k++) t *= h / (double)k;
    for (k = 0; k < 60; k++) { s += t; t *= -h * h / ((double)(k + 1) * (double)(k + 1 + n)); }
    return s;
}
float fminf(float a, float b) { return a != a ? b : b != b ? a : a < b ? a : b; }
float fmaxf(float a, float b) { return a != a ? b : b != b ? a : a > b ? a : b; }
double fmin(double a, double b) { return a != a ? b : b != b ? a : a < b ? a : b; }
double fmax(double a, double b) { return a != a ? b : b != b ? a : a > b ? a : b; }
