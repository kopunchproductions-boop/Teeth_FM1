/* SPDX-License-Identifier: GPL-3.0-only */
/* The FM-1 synth in a browser: the firmware's app (firmware/app/fmx/fmx_app.c) on Ravel's simulated FM-1
 * (host/host_core.c), built freestanding for WebAssembly (web/fmx/build.sh) and driven by web/fmx/index.html. */
#include <stdint.h>
#define EXPORT(name) __attribute__((export_name(#name)))

#include "../../host/host_core.c"

/* ------------------------------------------------------------- audio --- */
#define AUDIO_MAX 16384u
static float audio[AUDIO_MAX * 2u];
static uint32_t audio_n;
static void host_audio(const int32_t *blk, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n && audio_n < AUDIO_MAX; i++, audio_n++) {
        audio[2u * audio_n] = (float)blk[2u * i] * (1.0f / 8388608.0f);
        audio[2u * audio_n + 1u] = (float)blk[2u * i + 1u] * (1.0f / 8388608.0f);
    }
}
static int host_audio_in(float *lr, int frames) { (void)lr; (void)frames; return 0; }

int fmx_page_count(void);
const char *fmx_cell_name(int i);
const char *fmx_page_title(void);
const char *fmx_preset_name(void);
int fmx_preset(void);
int fmx_preset_count(void);
const char *fmx_preset_name_at(int i);
void fmx_preset_load(int i);
int fmx_playing(void);
int fmx_voices(void);
float fmx_peak(void);

EXPORT(rv_boot) void rv_boot(void) { held_btn = held_keys = 0; boot(); }
EXPORT(rv_run) uint32_t rv_run(uint32_t ms)
{
    audio_n = 0;
    if (ms > 250u) ms = 250u;
    run_ms(ms);
    return audio_n;
}
EXPORT(rv_audio) float *rv_audio(void) { return audio; }
EXPORT(rv_fb) uint16_t *rv_fb(void) { return fb; }
EXPORT(rv_set_buttons) void rv_set_buttons(uint32_t m) { held_btn = m; }
EXPORT(rv_set_keys) void rv_set_keys(uint32_t m) { held_keys = m; }
EXPORT(rv_enc) void rv_enc(int role, int32_t d) { if (role >= 0 && role < NE) enc_acc[role] += d; }
EXPORT(rv_set_master) void rv_set_master(uint32_t v) { master = v > 4096u ? 4096u : v; }
EXPORT(rv_leds_buttons) uint32_t rv_leds_buttons(void) { return lit_btn; }
EXPORT(rv_leds_keys) uint32_t rv_leds_keys(void) { return lit_keys; }
EXPORT(web_midi) void web_midi(int a, int b, int c) { host_midi_push(a, b, c); }
EXPORT(web_cell_name) const char *web_cell_name(int i) { return fmx_cell_name(i); }
EXPORT(web_page_title) const char *web_page_title(void) { return fmx_page_title(); }
EXPORT(web_preset) int web_preset(void) { return fmx_preset(); }
EXPORT(web_preset_count) int web_preset_count(void) { return fmx_preset_count(); }
EXPORT(web_preset_name) const char *web_preset_name(int i) { return fmx_preset_name_at(i); }
EXPORT(web_preset_load) void web_preset_load(int i) { fmx_preset_load(i); }
EXPORT(web_playing) int web_playing(void) { return fmx_playing(); }
EXPORT(web_voices) int web_voices(void) { return fmx_voices(); }
EXPORT(web_peak) float web_peak(void) { return fmx_peak(); }
int fmx_preset_factory(void);
const char *fmx_sound_text(void);
EXPORT(web_sound_text) const char *web_sound_text(void) { return fmx_sound_text(); }
EXPORT(web_preset_factory) int web_preset_factory(void) { return fmx_preset_factory(); }
/* the flash, kept by the page in the browser's storage (the user sounds in the project slots, the MIDI settings) */
EXPORT(rv_store) uint8_t *rv_store(uint32_t s) { return s < PLAT_STORES ? store[s] : 0; }
EXPORT(rv_store_len) int rv_store_len(uint32_t s) { return s < PLAT_STORES ? store_len[s] : -1; }
EXPORT(rv_store_set_len) void rv_store_set_len(uint32_t s, int n) { if (s < PLAT_STORES) store_len[s] = n <= (int)PLAT_SLOT_MAX ? n : -1; }
EXPORT(rv_store_writes) uint32_t rv_store_writes(void) { return store_writes; }
EXPORT(rv_store_slots) uint32_t rv_store_slots(void) { return PLAT_STORES; }
EXPORT(rv_store_max) uint32_t rv_store_max(void) { return PLAT_SLOT_MAX; }
EXPORT(rv_prefs) uint8_t *rv_prefs(void) { return prefs_mem; }
EXPORT(rv_prefs_len) int rv_prefs_len(void) { return prefs_len; }
EXPORT(rv_prefs_set_len) void rv_prefs_set_len(int n) { prefs_len = n <= (int)sizeof prefs_mem ? n : -1; }
