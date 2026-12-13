/* SPDX-License-Identifier: GPL-3.0-only */
/* The GUI on Ravel's platform layer (firmware/app/plat.h): one line.
 *
 * plat_blit takes any rectangle, cuts it into BLIT_ROWS pieces, byte-swaps them into one of two
 * buffers and starts the DMA: the next strip is drawn while the last one is still going out.
 * On the bare SDK (fm1_open) the same line is fm1_screen_blit(x, y, w, h, px, (size_t)w * h).
 *
 * In ui_frame() (rv_ui.c), in place of the band loop that repaints the whole screen every frame:
 *
 *     gui_tick(plat_ms());
 *     gui_flush();               (nothing to send when nothing changed)
 *
 * and gui_page(...) when the page changes. The frame rate stays Ravel's: ~30 fps, 15 when the
 * audio load passes 70 % (main_fm1.c), and the UI never runs in the audio path.
 */
#include "plat.h"
#include "gui.h"

void gui_plat_blit(int x, int y, int w, int h, const uint16_t *px) { plat_blit(x, y, w, h, px); }
