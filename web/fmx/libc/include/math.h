/* SPDX-License-Identifier: GPL-3.0-only */
/* The maths the synth needs, for a freestanding WebAssembly build (fmx_libm.c). */
#pragma once
#define M_PI 3.14159265358979323846
#define HUGE_VALF __builtin_huge_valf()
#define INFINITY __builtin_inff()
#define NAN __builtin_nanf("")
#define isnan(x) __builtin_isnan(x)
#define isinf(x) __builtin_isinf(x)
#define isfinite(x) __builtin_isfinite(x)
static inline float fabsf(float x) { return __builtin_fabsf(x); }
static inline double fabs(double x) { return __builtin_fabs(x); }
static inline float sqrtf(float x) { return __builtin_sqrtf(x); }
static inline double sqrt(double x) { return __builtin_sqrt(x); }
static inline float floorf(float x) { return __builtin_floorf(x); }
static inline double floor(double x) { return __builtin_floor(x); }
static inline float ceilf(float x) { return __builtin_ceilf(x); }
static inline double ceil(double x) { return __builtin_ceil(x); }
static inline float truncf(float x) { return __builtin_truncf(x); }
static inline double trunc(double x) { return __builtin_trunc(x); }
static inline float rintf(float x) { return __builtin_rintf(x); }
static inline float roundf(float x) { return __builtin_truncf(x + (x < 0 ? -0.5f : 0.5f)); }
static inline double round(double x) { return __builtin_trunc(x + (x < 0 ? -0.5 : 0.5)); }
static inline long lrintf(float x) { return (long)__builtin_rintf(x); }
static inline long lrint(double x) { return (long)__builtin_rint(x); }
float fminf(float, float), fmaxf(float, float);
double fmin(double, double), fmax(double, double);
double sin(double), cos(double), tan(double), atan(double), atan2(double, double), exp(double), log(double),
       log2(double), log10(double), pow(double, double), tanh(double), fmod(double, double), exp2(double),
       jn(int, double), asin(double), acos(double), sinh(double), cosh(double), cbrt(double), hypot(double, double);
float sinf(float), cosf(float), tanf(float), atanf(float), atan2f(float, float), expf(float), logf(float),
      log2f(float), log10f(float), powf(float, float), tanhf(float), fmodf(float, float), exp2f(float),
      asinf(float), acosf(float), sinhf(float), coshf(float), cbrtf(float), hypotf(float, float);
