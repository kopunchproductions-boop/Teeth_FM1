/* The maths again, as RAM copies named r_... (fmx_ram_map.h points the DSP's calls at them): code in RAM cannot call the flash */
#define FMX_LIBM_RAM 1
#undef FMX_LIBM_ATTR
#define FMX_LIBM_ATTR __attribute__((section(".fast_text")))
#undef FMX_LIBM_ATTR_COLD
#define FMX_LIBM_ATTR_COLD __attribute__((section(".pool_text")))   /* (tanf: the filters' coefficients, every 16 samples; test16: the fast RAM was full) */
#define acosf r_acosf
#define asinf r_asinf
#define atan2f r_atan2f
#define atanf r_atanf
#define cbrtf r_cbrtf
#define cosf r_cosf
#define coshf r_coshf
#define exp2f r_exp2f
#define expf r_expf
#define fmaxf r_fmaxf
#define fminf r_fminf
#define fmodf r_fmodf
#define hypotf r_hypotf
#define log10f r_log10f
#define log2f r_log2f
#define logf r_logf
#define powf r_powf
#define rintf r_rintf
#define sinf r_sinf
#define sinhf r_sinhf
#define sqrtf r_sqrtf
#define tanf r_tanf
#define tanhf r_tanhf
float sqrtf(float); float expf(float); float logf(float); float atan2f(float, float);   /* (r_..., used before they are defined) */
#include "fmx_libm_f.c"
#undef acosf
#undef asinf
#undef atan2f
#undef atanf
#undef cbrtf
#undef cosf
#undef coshf
#undef exp2f
#undef expf
#undef fmaxf
#undef fminf
#undef fmodf
#undef hypotf
#undef log10f
#undef log2f
#undef logf
#undef powf
#undef rintf
#undef sinf
#undef sinhf
#undef sqrtf
#undef tanf
#undef tanhf
#undef FMX_LIBM_ATTR
#define FMX_LIBM_ATTR
#undef FMX_LIBM_ATTR_COLD
