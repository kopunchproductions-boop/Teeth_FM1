/* SPDX-License-Identifier: GPL-3.0-only */
/* The FM-1 synth (two engines: subtractive and granular) as one unit, on Ravel's platform layer (plat.h):
 * the same entry points as ravel_app.c (ravel_start, rv_render, ui_frame, ui_input_only), so the FM-1 build,
 * the desktop simulator and the browser emulator run it as they run Ravel. */
#include "plat.h"
#include "fmx_synth.c"
#ifdef FMX_FM1
#include "fm1/fmx_ram_unmap.h"                /* (the DSP above calls the maths in RAM; the rest, the flash's) */
#endif
#include "fmx_seq.c"
#include "fmx_store.c"
#include "fmx_ui.c"
