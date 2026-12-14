/* SPDX-License-Identifier: GPL-3.0-only */
/* Teeth on the FM-1: the same app as the emulator's (fmx_app.c) with what the FM-1 needs around it, as one unit
 * (built at -O2 as rv_app.o, so app.ld puts all of its state in the RAM pool; tools/fmx/build_teeth_fm1.py).
 *   - the small C library of the browser build, with the platform's memory functions and a fixed heap;
 *   - single-precision maths (the FPU has no double);
 *   - the memory diet: voices whose two engines share their state, 16-bit comb, delay and reverb lines, the samples
 *     in the flash (fmx_samples.h), the menus' tables in the main RAM (FMX_RAMBSS);
 *   - the entry points ravel_fm1.c calls that Teeth has no use for yet. */
#define FMX_FM1 1
#define FMX_NO_MEMFN
#define FMX_NO_DOUBLE
#ifndef FMX_ARENA
#define FMX_ARENA (230u * 1024u)       /* the effects' state: a delay (128 KB), a reverb (88 KB) and the chain (5 KB) together, and 9 KB to spare (test 9: 6 KB went to the code in the pool) */
#endif
#define FMX_RAMBSS __attribute__((section(".rv_ram_bss")))   /* state kept in the main RAM, outside the pool */
#define FMX_HOT __attribute__((section(".fast_text")))      /* the busiest code, run from RAM (app.ld) */
#define FMX_HOT2 __attribute__((section(".pool_text")))
#define FMX_FAR(fn) ({ static __typeof__(&fn) const volatile fmx_far_ = fn; fmx_far_; })   /* RAM code to the flash: through a pointer */
#include "../../../../web/fmx/libc/fmx_libc.c"
#include "fmx_libm_f.c"
#include "fmx_libm_ram.c"
/* No double on the FM-1: the prototype's few (the chaos oscillator's integrator, the free LFOs' clock) become float.
 * (Its clock in float loses resolution over a long session: TODO, an integer sample count for the free LFOs.) */
#define double float
#define floor floorf
#define ceil ceilf
#define sin sinf
#define cos cosf
#define tan tanf
#define exp expf
#define log logf
#define log10 log10f
#define pow powf
#define tanh tanhf
#define fabs fabsf
#define sqrt sqrtf
#define fmod fmodf
#define atan atanf
#define atan2 atan2f
#include "fmx_ram_map.h"
#include "../fmx_app.c"
#include "../../gui/gui.c"
#include "../../gui/gui_port_ravel.c"

void ui_notice(const char *title, const char *l1, const char *l2, const char *l3, int red) { (void)title; (void)l1; (void)l2; (void)l3; (void)red; }
void ui_intro(void) {}
void rv_transport(int run) { (void)run; }
void rv_xfer_msg(const uint8_t *m, uint32_t d) { (void)m; (void)d; }
