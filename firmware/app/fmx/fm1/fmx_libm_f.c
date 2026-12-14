/* SPDX-License-Identifier: GPL-3.0-only */
/* The float maths of the FM-1 build, in single precision only (the AC79's FPU has no double: a double would link
 * the soft-double routines, which tools/build_fm1.py refuses). Range reduction in float with the constants split
 * in two or three parts, then short polynomials: within a few units of the last place on the ranges audio uses
 * (sin and cos to |x| of a few thousand, exp over the float range, log of any positive float). */
#include <stdint.h>
#ifndef FMX_LIBM_ATTR
#define FMX_LIBM_ATTR
#endif
#ifndef FMX_LIBM_ATTR_COLD                       /* (the ones only the coefficients call, at the control rate: the RAM copy in the pool; test19: atanf, atan2f and rintf too) */
#define FMX_LIBM_ATTR_COLD FMX_LIBM_ATTR
#endif
#ifndef FMX_LIBM_RAM
#include "../../../../web/fmx/libc/include/math.h"

static inline __attribute__((always_inline)) float bits_f(uint32_t u) { union { uint32_t u; float f; } v = {u}; return v.f; }
static inline __attribute__((always_inline)) uint32_t f_bits(float f) { union { float f; uint32_t u; } v = {f}; return v.u; }

#include "fmx_math_tables.h"
/* Rounding to the nearest integer without a call: 1.5 * 2^23 added and taken away (|x| < 2^22; the FPU rounds to nearest
 * even). The library's rintf (no instruction for it) was a tenth of the FM-1's time, through exp, sin and pow. */
static inline __attribute__((always_inline)) float frint(float x) { return (x + 12582912.0f) - 12582912.0f; }
/* The tables: sin over a period in 1024 steps and 2^x over an octave in 256, read with a linear interpolation. Error:
 * about 5e-6 for sin (a sine with its harmonics 106 dB down), 1e-6 relative for 2^x: well under what is heard, and
 * a third of the polynomials' cost. Out of their range (|x| of sin over 64, 2^x near over/underflow) the polynomials. */
static inline __attribute__((always_inline)) float tsin(float x)                    /* x in turns */
{
    float k = __builtin_floorf(x * 1024.0f), f = x * 1024.0f - k;
    int i = (int)(k - 1024.0f * __builtin_floorf(k * (1.0f / 1024.0f)));
    return T_SIN[i] + f * (T_SIN[i + 1] - T_SIN[i]);
}
static inline __attribute__((always_inline)) float texp2(float x)                   /* -126 <= x < 128 */
{
    float k = __builtin_floorf(x), u = (x - k) * 256.0f, j = __builtin_floorf(u), f = u - j;
    int i = (int)j;
    return (T_EXP2[i] + f * (T_EXP2[i + 1] - T_EXP2[i])) * bits_f((uint32_t)((int)k + 127) << 23);
}
static inline __attribute__((always_inline)) float ksin(float r) { float z = r * r; return r + r * z * (-1.6666667e-1f + z * (8.3333333e-3f + z * (-1.9841270e-4f + z * 2.7557319e-6f))); }
static inline __attribute__((always_inline)) float kcos(float r) { float z = r * r; return 1.0f + z * (-0.5f + z * (4.1666667e-2f + z * (-1.3888889e-3f + z * (2.4801587e-5f - z * 2.7557319e-7f)))); }
static inline __attribute__((always_inline)) float reduce(float x, int *q)
{   /* x - k pi/2 in three parts (Cody-Waite): exact enough to |x| ~ 1e4 */
    float k = frint(x * 0.63661977f);
    *q = (int)k & 3;
    return ((x - k * 1.5703125f) - k * 4.8375129699707031e-4f) - k * 7.5497899548918821e-8f;
}
#endif /* FMX_LIBM_RAM: the helpers once */

FMX_LIBM_ATTR float sinf(float x)
{
    int q; float r;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    if (__builtin_fabsf(x) < 64.0f) return tsin(x * 0.15915494f);
    r = reduce(x, &q);
    switch (q) { case 0: return ksin(r); case 1: return kcos(r); case 2: return -ksin(r); default: return -kcos(r); }
}
FMX_LIBM_ATTR float cosf(float x)
{
    int q; float r;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    if (__builtin_fabsf(x) < 64.0f) return tsin(x * 0.15915494f + 0.25f);
    r = reduce(x, &q);
    switch (q) { case 0: return kcos(r); case 1: return -ksin(r); case 2: return -kcos(r); default: return ksin(r); }
}
FMX_LIBM_ATTR_COLD float tanf(float x)
{
    int q; float r, s, c;
    if (!__builtin_isfinite(x)) return __builtin_nanf("");
    r = reduce(x, &q); s = ksin(r); c = kcos(r);
    return (q & 1) ? -c / s : s / c;
}

#ifndef FMX_LIBM_RAM
static inline __attribute__((always_inline)) float kexp2(float k, float r)          /* 2^k e^r, |r| <= ln2/2 */
{
    float p = 1.0f + r * (1.0f + r * (0.5f + r * (1.6666667e-1f + r * (4.1666667e-2f + r * (8.3333333e-3f + r * 1.3888889e-3f)))));
    int e = (int)k;
    if (e > 127) return __builtin_inff();
    if (e < -126) return p * bits_f((uint32_t)(e + 126 + 127) << 23) * 1.1754944e-38f;   /* (subnormal results) */
    return p * bits_f((uint32_t)(e + 127) << 23);
}
#endif
FMX_LIBM_ATTR float expf(float x)
{
    float k;
    if (x != x) return x;
    if (x > 88.72f) return __builtin_inff();
    if (x < -103.9f) return 0.0f;
    if (x > -87.0f) return texp2(x * 1.4426950f);
    k = frint(x * 1.4426950f);
    return kexp2(k, (x - k * 0.693145752f) - k * 1.42860677e-6f);
}
FMX_LIBM_ATTR float exp2f(float x)
{
    float k;
    if (x != x) return x;
    if (x > 128.0f) return __builtin_inff();
    if (x < -149.0f) return 0.0f;
    if (x >= -126.0f) return texp2(x);
    k = frint(x);
    return kexp2(k, (x - k) * 0.69314718f);
}

#ifndef FMX_LIBM_RAM
static inline __attribute__((always_inline)) float klog(float x, float *e_out)       /* x > 0, finite: ln of the mantissa, the exponent apart */
{
    uint32_t u = f_bits(x);
    int e;
    float m, s, s2;
    if (u < 0x00800000u) { u = f_bits(x * 16777216.0f); e = (int)(u >> 23) - 127 - 24; }
    else e = (int)(u >> 23) - 127;
    m = bits_f((u & 0x007fffffu) | 0x3f800000u);
    if (m > 1.41421356f) { m *= 0.5f; e++; }
    s = (m - 1.0f) / (m + 1.0f); s2 = s * s;
    *e_out = (float)e;
    return 2.0f * s * (1.0f + s2 * (0.33333333f + s2 * (0.2f + s2 * (0.14285714f + s2 * 0.11111111f))));
}
#endif
FMX_LIBM_ATTR float logf(float x)
{
    float e, l;
    if (!(x > 0.0f)) return x == 0.0f ? -__builtin_inff() : __builtin_nanf("");
    if (__builtin_isinf(x)) return x;
    l = klog(x, &e);
    return e * 0.693145752f + (e * 1.42860677e-6f + l);
}
FMX_LIBM_ATTR float log2f(float x)
{
    float e, l;
    if (!(x > 0.0f) || __builtin_isinf(x)) return logf(x);
    l = klog(x, &e);
    return e + l * 1.4426950f;
}
FMX_LIBM_ATTR float log10f(float x) { return logf(x) * 0.43429448f; }
FMX_LIBM_ATTR float powf(float x, float y)
{
    float e, l, t;
    if (y == 0.0f || x == 1.0f) return 1.0f;
    if (x != x || y != y) return __builtin_nanf("");
    if (x == 0.0f) return y > 0.0f ? 0.0f : __builtin_inff();
    if (x < 0.0f) {
        float yi = __builtin_truncf(y);
        if (yi != y) return __builtin_nanf("");
        t = powf(-x, y);
        return ((int32_t)yi & 1) ? -t : t;
    }
    if (__builtin_isinf(x)) return y > 0.0f ? x : 0.0f;
    l = klog(x, &e);
    t = y * e;                                        /* y log2 x = y e + y l / ln2, kept in two parts */
    {
        float k = frint(t), r = (t - k) * 0.69314718f + y * l;
        float k2 = frint(r * 1.4426950f);
        r -= k2 * 0.69314718f;
        if (k + k2 > 128.0f) return __builtin_inff();
        if (k + k2 < -150.0f) return 0.0f;
        return kexp2(k + k2, r);
    }
}
FMX_LIBM_ATTR float tanhf(float x)
{
    float a = __builtin_fabsf(x), e;
    if (a > 9.0f) return x > 0.0f ? 1.0f : -1.0f;
    if (a < 0.1f) { float z = x * x; return x * (1.0f + z * (-0.33333333f + z * (0.13333333f + z * -0.053968254f))); }   /* (no cancellation near 0) */
    e = expf(2.0f * a);
    e = (e - 1.0f) / (e + 1.0f);
    return x < 0.0f ? -e : e;
}
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float sinhf(float x) { float e = expf(x); return 0.5f * (e - 1.0f / e); }
#endif
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float coshf(float x) { float e = expf(x); return 0.5f * (e + 1.0f / e); }
#endif
FMX_LIBM_ATTR_COLD float atanf(float x)
{
    float a = __builtin_fabsf(x), z, t, r;
    int inv = a > 1.0f;
    if (x != x) return x;
    if (inv) a = 1.0f / a;
    a = a / (1.0f + sqrtf(1.0f + a * a));  /* half the angle twice: |a| <= tan(pi/16) */
    a = a / (1.0f + sqrtf(1.0f + a * a));
    z = a * a;
    t = a * (1.0f + z * (-0.33333333f + z * (0.2f + z * (-0.14285714f + z * (0.11111111f - z * 0.09090909f)))));
    r = 4.0f * t;
    if (inv) r = 1.57079633f - r;
    return x < 0.0f ? -r : r;
}
FMX_LIBM_ATTR_COLD float atan2f(float y, float x)
{
    if (x > 0.0f) return atanf(y / x);
    if (x < 0.0f) return y >= 0.0f ? atanf(y / x) + 3.14159265f : atanf(y / x) - 3.14159265f;
    return y > 0.0f ? 1.57079633f : y < 0.0f ? -1.57079633f : 0.0f;
}
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float asinf(float x) { return atan2f(x, sqrtf((1.0f - x) * (1.0f + x))); }
#endif
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float acosf(float x) { return atan2f(sqrtf((1.0f - x) * (1.0f + x)), x); }
#endif
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float fmodf(float x, float y)
{
    float q;
    if (y == 0.0f || !__builtin_isfinite(x)) return __builtin_nanf("");
    q = __builtin_truncf(x / y);
    return x - q * y;
}
#endif

#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float cbrtf(float x) { return x < 0.0f ? -expf(logf(-x) * 0.33333333f) : x == 0.0f ? 0.0f : expf(logf(x) * 0.33333333f); }
#endif
#ifndef FMX_LIBM_RAM   /* (not in RAM: the DSP does not use it) */
FMX_LIBM_ATTR float hypotf(float a, float b) { return sqrtf(a * a + b * b); }
#endif
FMX_LIBM_ATTR float fminf(float a, float b) { return a != a ? b : b != b ? a : a < b ? a : b; }
FMX_LIBM_ATTR float fmaxf(float a, float b) { return a != a ? b : b != b ? a : a > b ? a : b; }

/* the two the FPU has no instruction for (it has floor, ceil and trunc) */
FMX_LIBM_ATTR float sqrtf(float x)
{   /* a guess from the exponent bits, then three Newton steps (as Ravel's fm_sqrtf) */
    float y;
    if (!(x > 0.0f)) return x == 0.0f ? x : __builtin_nanf("");
    if (__builtin_isinf(x)) return x;
    y = bits_f((f_bits(x) >> 1) + 0x1fbd1df5u);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return 0.5f * (y + x / y);
}
FMX_LIBM_ATTR_COLD float rintf(float x)
{   /* to nearest, ties to even */
    float a = __builtin_fabsf(x);                   /* the FPU rounds to nearest even: 2^23 added and taken away rounds a */
    if (!(a < 8388608.0f)) return x;
    a = (a + 8388608.0f) - 8388608.0f;
    return __builtin_copysignf(a, x);
}
