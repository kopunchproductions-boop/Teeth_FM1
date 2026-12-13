/* SPDX-License-Identifier: GPL-3.0-only */
/* FM-1 GUI: the strip renderer, the dirty rectangles and the widgets. See gui.h. */
#include "gui.h"
#include "gui_assets.h"
#include <math.h>
#include <string.h>

const gui_font_t *const gui_font_label = &FONT_LABEL, *const gui_font_value = &FONT_VALUE,
                 *const gui_font_title = &FONT_TITLE, *const gui_font_big = &FONT_BIG;
const gui_knob_style_t *const gui_knob_L = &KNOB_L, *const gui_knob_M = &KNOB_M, *const gui_knob_S = &KNOB_S;

gui_stats_t gui_stats;
uint32_t gui_now;   /* the time of the last gui_tick (for the value popups) */

/* ================================================================== the strip being drawn */
static uint16_t gb[GUI_BUF_PIXELS];
static int c_x0, c_y0, c_x1, c_y1, c_w;          /* the clip: the strip, in screen coordinates */

int gfx_clip_hits(int x, int y, int w, int h)
{
    return x < c_x1 && x + w > c_x0 && y < c_y1 && y + h > c_y0;
}

/* RGB565 blend, alpha 0..32, all three channels at once (green in the high half) */
static inline uint16_t blend32(uint16_t bg, uint16_t fg, uint32_t a)
{
    uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81Fu;
    uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81Fu;
    uint32_t r = ((((f - b) * a) >> 5) + b) & 0x07E0F81Fu;
    return (uint16_t)(r | (r >> 16));
}
static const uint8_t A5[16] = {0, 2, 4, 6, 9, 11, 13, 15, 17, 19, 21, 23, 26, 28, 30, 32};

static inline uint16_t add_sat(uint16_t d, uint16_t a)
{
    uint32_t r = (uint32_t)(d >> 11) + (a >> 11), g = (uint32_t)((d >> 5) & 63) + ((a >> 5) & 63), b = (uint32_t)(d & 31) + (a & 31);
    if (r > 31) r = 31;
    if (g > 63) g = 63;
    if (b > 31) b = 31;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

void gfx_fill(int x, int y, int w, int h, uint16_t c)
{
    int x1 = x + w, y1 = y + h, i, j;
    if (x < c_x0) x = c_x0;
    if (y < c_y0) y = c_y0;
    if (x1 > c_x1) x1 = c_x1;
    if (y1 > c_y1) y1 = c_y1;
    for (j = y; j < y1; j++) {
        uint16_t *p = gb + (j - c_y0) * c_w - c_x0;
        for (i = x; i < x1; i++)
            p[i] = c;
    }
}

/* the panel: anthracite, a pixel in sixteen a step lighter and one a step darker, always the same ones
 * (a hash of the position), so it reads as a printed metal surface and never flickers */
void gfx_panel(int x, int y, int w, int h)
{
    int x1 = x + w, y1 = y + h, i, j;
    const uint16_t c = GUI_PANEL, lo = (uint16_t)(GUI_PANEL - 0x0821u), hi = (uint16_t)(GUI_PANEL + 0x0821u);
    if (x < c_x0) x = c_x0;
    if (y < c_y0) y = c_y0;
    if (x1 > c_x1) x1 = c_x1;
    if (y1 > c_y1) y1 = c_y1;
    for (j = y; j < y1; j++) {
        uint16_t *p = gb + (j - c_y0) * c_w - c_x0;
        for (i = x; i < x1; i++) {
            uint32_t hs = (uint32_t)i * 374761393u + (uint32_t)j * 668265263u;
            hs = (hs ^ (hs >> 13)) * 1274126177u;
            hs = (hs ^ (hs >> 16)) & 15u;
            p[i] = hs == 0u ? lo : hs == 15u ? hi : c;
        }
    }
}

void gfx_sprite(const gui_sprite_t *s, int x, int y)
{
    int sx = x - s->ox, sy = y - s->oy, r, r0, r1;
    if (!gfx_clip_hits(sx, sy, s->w, s->h))
        return;
    r0 = c_y0 - sy > 0 ? c_y0 - sy : 0;
    r1 = c_y1 - sy < s->h ? c_y1 - sy : s->h;
    for (r = r0; r < r1; r++) {
        unsigned k;
        uint16_t *row = gb + (sy + r - c_y0) * c_w - c_x0;
        for (k = s->rows[r]; k < s->rows[r + 1]; k++) {
            const uint8_t *sp = s->spans + 4 * k;
            int px0 = sx + sp[0], n = sp[1], i0 = 0, i1 = n, i;
            unsigned off = sp[2] | (sp[3] << 8);
            if (px0 < c_x0) i0 = c_x0 - px0;
            if (px0 + n > c_x1) i1 = c_x1 - px0;
            for (i = i0; i < i1; i++) {
                unsigned o = off + (unsigned)i, a = (s->v[o >> 1] >> ((o & 1u) ? 0 : 4)) & 15u;
                uint16_t *d = row + px0 + i, c = s->px ? s->px[o] : s->mono;
                *d = a == 15u ? c : blend32(*d, c, A5[a]);
            }
        }
    }
}

/* additive light: the map's intensity times level (0..255) picks a colour from the ramp */
void gfx_light(const gui_sprite_t *s, int x, int y, const gui_light_t *l, unsigned level)
{
    int sx = x - s->ox, sy = y - s->oy, r, r0, r1;
    if (!level || !gfx_clip_hits(sx, sy, s->w, s->h))
        return;
    r0 = c_y0 - sy > 0 ? c_y0 - sy : 0;
    r1 = c_y1 - sy < s->h ? c_y1 - sy : s->h;
    for (r = r0; r < r1; r++) {
        unsigned k;
        uint16_t *row = gb + (sy + r - c_y0) * c_w - c_x0;
        for (k = s->rows[r]; k < s->rows[r + 1]; k++) {
            const uint8_t *sp = s->spans + 4 * k;
            int px0 = sx + sp[0], n = sp[1], i0 = 0, i1 = n, i;
            unsigned off = sp[2] | (sp[3] << 8);
            if (px0 < c_x0) i0 = c_x0 - px0;
            if (px0 + n > c_x1) i1 = c_x1 - px0;
            for (i = i0; i < i1; i++) {
                unsigned idx = ((unsigned)s->v[off + (unsigned)i] * level) >> 10;
                if (idx)
                    row[px0 + i] = add_sat(row[px0 + i], l->ramp[idx]);
            }
        }
    }
}

/* a light map lit only below a line (a level meter whose lamp rises): rows from y_top down at full level,
 * the fade rows above it falling off, nothing higher */
void gfx_light_below(const gui_sprite_t *s, int x, int y, const gui_light_t *l, unsigned level, int y_top, int fade)
{
    int sx = x - s->ox, sy = y - s->oy, r, r0, r1;
    if (!level || !gfx_clip_hits(sx, sy, s->w, s->h))
        return;
    r0 = c_y0 - sy > 0 ? c_y0 - sy : 0;
    r1 = c_y1 - sy < s->h ? c_y1 - sy : s->h;
    for (r = r0; r < r1; r++) {
        unsigned k, lv = level;
        int yy = sy + r;
        uint16_t *row = gb + (yy - c_y0) * c_w - c_x0;
        if (yy < y_top - fade) continue;
        if (yy < y_top) lv = level * (unsigned)(fade - (y_top - yy)) / (unsigned)(fade + 1);
        for (k = s->rows[r]; k < s->rows[r + 1]; k++) {
            const uint8_t *sp = s->spans + 4 * k;
            int px0 = sx + sp[0], n = sp[1], i0 = 0, i1 = n, i;
            unsigned off = sp[2] | (sp[3] << 8);
            if (px0 < c_x0) i0 = c_x0 - px0;
            if (px0 + n > c_x1) i1 = c_x1 - px0;
            for (i = i0; i < i1; i++) {
                unsigned idx = ((unsigned)s->v[off + (unsigned)i] * lv) >> 10;
                if (idx)
                    row[px0 + i] = add_sat(row[px0 + i], l->ramp[idx]);
            }
        }
    }
}

/* the colour of light at each intensity: the colour itself, saturating, then toward a warm white
 * at the hot centre (a filament seen through tinted plastic) */
void gui_light_init(gui_light_t *l, uint32_t rgb)
{
    int i;
    float cr = (float)((rgb >> 16) & 255) / 255.0f, cg = (float)((rgb >> 8) & 255) / 255.0f, cb = (float)(rgb & 255) / 255.0f;
    for (i = 0; i < 64; i++) {
        float t = (float)i / 63.0f, k = 1.7f * t, w = (t - 0.62f) * 2.2f, r, g, b;
        if (k > 1.0f) k = 1.0f;
        if (w < 0.0f) w = 0.0f;
        if (w > 1.0f) w = 1.0f;
        r = cr * k + 1.00f * w;
        g = cg * k + 0.95f * w;
        b = cb * k + 0.75f * w;
        if (r > 1.0f) r = 1.0f;
        if (g > 1.0f) g = 1.0f;
        if (b > 1.0f) b = 1.0f;
        l->ramp[i] = GUI_RGB((int)(r * 255.0f + 0.5f), (int)(g * 255.0f + 0.5f), (int)(b * 255.0f + 0.5f));
    }
}

/* the rust: a palette sprite laid over the panel, its alpha scaled by AGE (0..32) */
static void gfx_rust(const gui_sprite_t *s, unsigned age32)
{
    int r, r0 = c_y0 > 0 ? c_y0 : 0, r1 = c_y1 < (int)s->h ? c_y1 : (int)s->h;
    for (r = r0; r < r1; r++) {
        unsigned k;
        uint16_t *row = gb + (r - c_y0) * c_w - c_x0;
        for (k = s->rows[r]; k < s->rows[r + 1]; k++) {
            const uint8_t *sp = s->spans + 4 * k;
            int px0 = sp[0], n = sp[1], i0 = 0, i1 = n, i;
            unsigned off = sp[2] | (sp[3] << 8);
            if (px0 + n <= c_x0 || px0 >= c_x1)
                continue;
            if (px0 < c_x0) i0 = c_x0 - px0;
            if (px0 + n > c_x1) i1 = c_x1 - px0;
            for (i = i0; i < i1; i++) {
                unsigned v = s->v[off + (unsigned)i], a = (A5[v & 15u] * age32 + 16u) >> 5;
                if (a)
                    row[px0 + i] = blend32(row[px0 + i], s->px[v >> 4], a);
            }
        }
    }
}

static inline void cover(int x, int y, uint16_t c, float a)
{
    if (x < c_x0 || x >= c_x1 || y < c_y0 || y >= c_y1 || a <= 0.0f)
        return;
    if (a > 1.0f) a = 1.0f;
    gb[(y - c_y0) * c_w + x - c_x0] = blend32(gb[(y - c_y0) * c_w + x - c_x0], c, (uint32_t)(a * 32.0f + 0.5f));
}

void gfx_seg(float x0, float y0, float x1, float y1, float w, uint16_t c)
{
    float dx = x1 - x0, dy = y1 - y0, ll = dx * dx + dy * dy, hw = w * 0.5f;
    int bx0 = (int)floorf(fminf(x0, x1) - hw - 1), bx1 = (int)ceilf(fmaxf(x0, x1) + hw + 1);
    int by0 = (int)floorf(fminf(y0, y1) - hw - 1), by1 = (int)ceilf(fmaxf(y0, y1) + hw + 1), x, y;
    if (!gfx_clip_hits(bx0, by0, bx1 - bx0, by1 - by0))
        return;
    if (by0 < c_y0) by0 = c_y0;
    if (by1 > c_y1) by1 = c_y1;
    for (y = by0; y < by1; y++)
        for (x = bx0; x < bx1; x++) {
            float px = (float)x + 0.5f - x0, py = (float)y + 0.5f - y0, t = ll > 0.0f ? (px * dx + py * dy) / ll : 0.0f, ex, ey;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            ex = px - t * dx;
            ey = py - t * dy;
            cover(x, y, c, hw + 0.5f - sqrtf(ex * ex + ey * ey));
        }
}

/* a 1 px rounded outline, anti-aliased corners; the top edge left open between gx0 and gx1 (a title) */
void gfx_rbox(int x, int y, int w, int h, int r, uint16_t c, int gx0, int gx1)
{
    int i, j;
    if (!gfx_clip_hits(x, y, w, h))
        return;
    for (i = x + r; i < x + w - r; i++) {
        if (i < gx0 || i >= gx1)
            gfx_fill(i, y, 1, 1, c);
        gfx_fill(i, y + h - 1, 1, 1, c);
    }
    gfx_fill(x, y + r, 1, h - 2 * r, c);
    gfx_fill(x + w - 1, y + r, 1, h - 2 * r, c);
    for (j = 0; j < 4; j++) {
        float cx = (float)((j & 1) ? x + w - r : x + r), cy = (float)((j & 2) ? y + h - r : y + r);
        int x0 = (j & 1) ? x + w - r : x, y0 = (j & 2) ? y + h - r : y, xx, yy;
        for (yy = y0; yy < y0 + r; yy++)
            for (xx = x0; xx < x0 + r; xx++) {
                float ddx = (float)xx + 0.5f - cx, ddy = (float)yy + 0.5f - cy, d = sqrtf(ddx * ddx + ddy * ddy) - ((float)r - 0.5f);
                cover(xx, yy, c, 1.0f - fabsf(d));
            }
    }
}

static unsigned glyph(const gui_font_t *f, unsigned ch)
{
    if (ch < f->first || ch > f->last)
        ch = '?';
    return ch - f->first;
}

int gfx_text_w(const gui_font_t *f, const char *s)
{
    int w = 0;
    for (; *s; s++)
        w += f->adv[glyph(f, (uint8_t)*s)];
    return w;
}

int gfx_text(int x, int y, const gui_font_t *f, const char *s, uint16_t c)
{
    if (y + f->h <= c_y0 || y >= c_y1) {
        return x + gfx_text_w(f, s);
    }
    for (; *s; s++) {
        unsigned gi = glyph(f, (uint8_t)*s), w = f->bw[gi], bpr = (w + 1u) / 2u, gx, gy;
        const uint8_t *gd = f->data + f->off[gi];
        for (gy = 0; gy < f->h && w; gy++) {
            int py = y + (int)gy;
            uint16_t *row;
            if (py < c_y0 || py >= c_y1)
                continue;
            row = gb + (py - c_y0) * c_w - c_x0;
            for (gx = 0; gx < w; gx++) {
                unsigned a = (gd[gy * bpr + gx / 2u] >> ((gx & 1u) ? 0u : 4u)) & 15u;
                int px = x + f->bx[gi] + (int)gx;
                if (!a || px < c_x0 || px >= c_x1)
                    continue;
                row[px] = a == 15u ? c : blend32(row[px], c, A5[a]);
            }
        }
        x += f->adv[gi];
    }
    return x;
}

void gfx_text_c(int cx, int y, const gui_font_t *f, const char *s, uint16_t c) { gfx_text(cx - gfx_text_w(f, s) / 2, y, f, s, c); }

/* ================================================================== the page, dirty rectangles, flush */
#define MAXW 32
#define MAXD 12
static gui_widget_t *const *page;
static int npage, screws;
static const gui_sprite_t *rust;
static unsigned age32;

void gui_rust_set(int t)
{
    const gui_sprite_t *r = GUI_RUST_N && t >= 0 && t < GUI_RUST_N ? GUI_RUSTS[t] : 0;
    if (r != rust) {
        rust = r;
        if (age32)
            gui_dirty(0, 0, GUI_W, GUI_H);
    }
}

int gui_rust_count(void) { return GUI_RUST_N; }

int gui_age_set(unsigned age)
{
    unsigned q = (age > 255u ? 255u : age) * 32u / 255u;   /* 33 steps: finer would not show */
    if (q == age32)
        return 0;
    age32 = q;
    if (rust)
        gui_dirty(0, 0, GUI_W, GUI_H);   /* the whole panel ages at once */
    return 1;
}
static struct { int16_t x0, y0, x1, y1; } dr[MAXD];
static int ndr;

void gui_screws(int on) { screws = on; }

void gui_page(gui_widget_t *const *widgets, int n)
{
    page = widgets;
    npage = n;
    ndr = 0;
    gui_dirty(0, 0, GUI_W, GUI_H);
}

static int area(int x0, int y0, int x1, int y1) { return (x1 - x0) * (y1 - y0); }

void gui_dirty(int x, int y, int w, int h)
{
    int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y, x1 = x + w > GUI_W ? GUI_W : x + w, y1 = y + h > GUI_H ? GUI_H : y + h, i;
    if (x1 <= x0 || y1 <= y0)
        return;
    for (i = 0; i < ndr; i++) {   /* join a rectangle it overlaps or nearly fills with it */
        int ux0 = dr[i].x0 < x0 ? dr[i].x0 : x0, uy0 = dr[i].y0 < y0 ? dr[i].y0 : y0;
        int ux1 = dr[i].x1 > x1 ? dr[i].x1 : x1, uy1 = dr[i].y1 > y1 ? dr[i].y1 : y1;
        if (area(ux0, uy0, ux1, uy1) <= (area(dr[i].x0, dr[i].y0, dr[i].x1, dr[i].y1) + area(x0, y0, x1, y1)) * 5 / 4) {
            dr[i].x0 = (int16_t)ux0, dr[i].y0 = (int16_t)uy0, dr[i].x1 = (int16_t)ux1, dr[i].y1 = (int16_t)uy1;
            return;
        }
    }
    if (ndr == MAXD) {   /* full: fold the newest into the last */
        i = MAXD - 1;
        if (x0 < dr[i].x0) dr[i].x0 = (int16_t)x0;
        if (y0 < dr[i].y0) dr[i].y0 = (int16_t)y0;
        if (x1 > dr[i].x1) dr[i].x1 = (int16_t)x1;
        if (y1 > dr[i].y1) dr[i].y1 = (int16_t)y1;
        return;
    }
    dr[ndr].x0 = (int16_t)x0, dr[ndr].y0 = (int16_t)y0, dr[ndr].x1 = (int16_t)x1, dr[ndr].y1 = (int16_t)y1;
    ndr++;
}

int gui_tick(uint32_t now)
{
    int i;
    gui_now = now;
    for (i = 0; i < npage; i++)
        if (page[i]->tick && page[i]->tick(page[i], now))
            gui_dirty(page[i]->x, page[i]->y, page[i]->w, page[i]->h);
    return ndr > 0;
}

static void paint_strip(void)
{
    int i;
    gfx_panel(c_x0, c_y0, c_x1 - c_x0, c_y1 - c_y0);
    if (rust && age32)
        gfx_rust(rust, age32);   /* on the metal, before anything mounted on it */
    if (screws) {
        gfx_sprite(&SCREW, 7, 7);
        gfx_sprite(&SCREW, GUI_W - 8, 7);
        gfx_sprite(&SCREW, 7, GUI_H - 8);
        gfx_sprite(&SCREW, GUI_W - 8, GUI_H - 8);
    }
    for (i = 0; i < npage; i++) {
        gui_widget_t *w = page[i];
        if (gfx_clip_hits(w->x, w->y, w->w, w->h))
            w->draw(w);
    }
}

void gui_flush(void)
{
    int i;
    gui_stats.rects = (uint32_t)ndr;
    gui_stats.pixels = gui_stats.strips = 0;
    for (i = 0; i < ndr; i++) {
        int w = dr[i].x1 - dr[i].x0, rows = GUI_BUF_PIXELS / w, y;
        for (y = dr[i].y0; y < dr[i].y1; y += rows) {
            c_x0 = dr[i].x0, c_x1 = dr[i].x1, c_w = w;
            c_y0 = y, c_y1 = y + rows > dr[i].y1 ? dr[i].y1 : y + rows;
            paint_strip();
            gui_plat_blit(c_x0, c_y0, c_w, c_y1 - c_y0, gb);
            gui_stats.pixels += (uint32_t)(c_w * (c_y1 - c_y0));
            gui_stats.strips++;
        }
    }
    ndr = 0;
}

/* ================================================================== knob */
#define KNOB_ARC0 (-150.0f)
#define KNOB_ARC 300.0f
#define POPUP_MS 1200u

static int knob_label_y(const gui_knob_t *k) { return k->cy + (int)(k->st->R * 1.42f) + 2; }

static void knob_draw(gui_widget_t *w)
{
    gui_knob_t *k = (gui_knob_t *)w;
    const gui_knob_style_t *st = k->st;
    float a = KNOB_ARC0 + (float)k->angle_q * 0.5f, rad = a * 0.01745329f;
    float ux = sinf(rad), uy = -cosf(rad), period = 360.0f / (float)st->lobes, ph = fmodf(a + 360.0f, period);
    int frame = (int)(ph / period * (float)st->frames + 0.5f) % st->frames, ly = knob_label_y(k);
    float lit = 0.88f + 0.12f * (-0.7071f * ux - 0.7071f * uy), iw = st->R >= 16.0f ? 2.3f : st->R >= 12.0f ? 1.9f : 1.5f;
    int g = (int)(250.0f * lit);
    gfx_sprite(k->scale == GUI_SCALE_BI ? st->scale_bi : st->scale_uni, k->cx, k->cy);
    gfx_sprite(st->shadow, k->cx, k->cy);
    gfx_sprite(st->skirts[frame], k->cx, k->cy);
    gfx_seg((float)k->cx + 0.5f + ux * (st->r_ring - 0.5f), (float)k->cy + 0.5f + uy * (st->r_ring - 0.5f),
            (float)k->cx + 0.5f + ux * (st->R - 0.6f), (float)k->cy + 0.5f + uy * (st->R - 0.6f), iw, GUI_RGB(g, g, g - 4));
    gfx_sprite(st->top, k->cx, k->cy);
    if (k->valmode == GUI_VAL_POPUP && k->popup)
        gfx_text_c(k->cx, ly, gui_font_value, k->val, GUI_INK);
    else
        gfx_text_c(k->cx, ly, gui_font_label, k->label, GUI_INK);
    if (k->valmode == GUI_VAL_ALWAYS)
        gfx_text_c(k->cx, ly + gui_font_label->h, gui_font_value, k->val, GUI_INK_DIM);
}

static int knob_tick(gui_widget_t *w, uint32_t now)
{
    gui_knob_t *k = (gui_knob_t *)w;
    if (k->popup && now - k->touched > POPUP_MS) {
        int ly = knob_label_y(k);
        k->popup = 0;
        gui_dirty(k->cx - 30, ly, 60, gui_font_value->h);
    }
    return 0;
}

void gui_knob_init(gui_knob_t *k, const gui_knob_style_t *st, int cx, int cy, int scale, int valmode, const char *label)
{
    int half = st->pad > 30 ? st->pad : 30, ly;
    memset(k, 0, sizeof(*k));
    k->st = st, k->cx = (int16_t)cx, k->cy = (int16_t)cy, k->scale = (uint8_t)scale, k->valmode = (uint8_t)valmode;
    k->label = label;
    ly = knob_label_y(k);
    k->w.draw = knob_draw;
    k->w.tick = knob_tick;
    k->w.x = (int16_t)(cx - half);
    k->w.y = (int16_t)(cy - st->pad);
    k->w.w = (int16_t)(2 * half);
    k->w.h = (int16_t)(ly + gui_font_label->h + (valmode == GUI_VAL_ALWAYS ? gui_font_value->h : 0) - (cy - st->pad));
    if (k->w.h < 2 * st->pad)
        k->w.h = (int16_t)(2 * st->pad);
}

int gui_knob_set(gui_knob_t *k, float v, const char *val)
{
    uint16_t q;
    int ch = 0, ly = knob_label_y(k);
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    q = (uint16_t)(v * KNOB_ARC * 2.0f + 0.5f);
    if (q != k->angle_q) {   /* the knob itself: just the skirt's box (shadow and scale under it repaint with it) */
        int r = (int)k->st->R + 2;
        k->angle_q = q;
        gui_dirty(k->cx - r, k->cy - r, 2 * r + 1, 2 * r + 1);
        ch = 1;
    }
    if (val && strncmp(val, k->val, sizeof(k->val) - 1)) {
        strncpy(k->val, val, sizeof(k->val) - 1);
        if (k->valmode != GUI_VAL_NONE)
            gui_dirty(k->cx - 30, ly, 60, gui_font_label->h + gui_font_value->h);
        ch = 1;
    }
    if (k->valmode == GUI_VAL_POPUP) {   /* turned: the value takes the name's place a moment */
        k->touched = gui_now;
        if (!k->popup) {
            k->popup = 1;
            gui_dirty(k->cx - 30, ly, 60, gui_font_value->h);
        }
    }
    return ch;
}


/* ================================================================== lit button */
static void button_draw(gui_widget_t *w)
{
    gui_button_t *b = (gui_button_t *)w;
    gfx_sprite(&BUTTON_BASE, b->cx, b->cy);
    gfx_light(&BUTTON_LIGHT, b->cx, b->cy, b->light, b->level);
    gfx_sprite(&BUTTON_SPEC, b->cx, b->cy);
    if (b->label)
        gfx_text_c(b->cx, b->cy + b->label_dy, gui_font_label, b->label, GUI_INK);
}

static int button_tick(gui_widget_t *w, uint32_t now)
{
    gui_button_t *b = (gui_button_t *)w;
    int t = b->on ? 255 : 0, l = b->level;
    (void)now;
    if (l == t)
        return 0;
    l += b->on ? 72 : -72;   /* ~4 frames: a short fade, as a bulb warms and cools */
    b->level = (uint8_t)(l < 0 ? 0 : l > 255 ? 255 : l);
    gui_dirty(b->cx - BUTTON_LIGHT.ox, b->cy - BUTTON_LIGHT.oy, BUTTON_LIGHT.w, BUTTON_LIGHT.h);
    return 0;
}

void gui_button_init(gui_button_t *b, int cx, int cy, const char *label, const gui_light_t *l)
{
    memset(b, 0, sizeof(*b));
    b->cx = (int16_t)cx, b->cy = (int16_t)cy, b->label = label, b->light = l, b->label_dy = 18;
    b->w.draw = button_draw;
    b->w.tick = button_tick;
    b->w.x = (int16_t)(cx - BUTTON_LIGHT.ox);
    b->w.y = (int16_t)(cy - BUTTON_LIGHT.oy);
    b->w.w = (int16_t)BUTTON_LIGHT.w;
    b->w.h = (int16_t)(BUTTON_LIGHT.h + 16);
}

int gui_button_set(gui_button_t *b, int on)
{
    on = !!on;
    if (on == b->on)
        return 0;
    b->on = (uint8_t)on;   /* the light itself moves in gui_tick */
    return 1;
}

/* ================================================================== LED */
static void led_draw(gui_widget_t *w)
{
    gui_led_t *l = (gui_led_t *)w;
    unsigned lv = l->floor + (unsigned)l->level * (255u - l->floor) / 255u;
    gfx_sprite(l->big ? &LED_L_BASE : &LED_S_BASE, l->cx, l->cy);
    gfx_light(l->big ? &LED_L_LIGHT : &LED_S_LIGHT, l->cx, l->cy, l->light, lv);
    gfx_sprite(l->big ? &LED_L_SPEC : &LED_S_SPEC, l->cx, l->cy);
}

void gui_led_init(gui_led_t *l, int cx, int cy, int big, const gui_light_t *light)
{
    const gui_sprite_t *s = big ? &LED_L_LIGHT : &LED_S_LIGHT;
    memset(l, 0, sizeof(*l));
    l->cx = (int16_t)cx, l->cy = (int16_t)cy, l->big = (uint8_t)big, l->light = light, l->floor = 30;
    l->w.draw = led_draw;
    l->w.x = (int16_t)(cx - s->ox), l->w.y = (int16_t)(cy - s->oy), l->w.w = (int16_t)s->w, l->w.h = (int16_t)s->h;
}

int gui_led_set(gui_led_t *l, unsigned level)
{
    int d = (int)level - (int)l->level;
    if (level > 255u) level = 255u;
    if (d > -3 && d < 3 && level != 0u && level != 255u)
        return 0;   /* a change too small to see: no repaint */
    if (level == l->level)
        return 0;
    l->level = (uint8_t)level;
    gui_dirty(l->w.x, l->w.y, l->w.w, l->w.h);
    return 1;
}

/* ================================================================== toggle switch */
static const gui_sprite_t *toggle_sprite(const gui_toggle_t *t)
{
    int p = t->npos == 2 ? (t->pos ? 2 : 0) : t->pos;
    static const gui_sprite_t *const v[3] = {&TOGGLE_V_UP, &TOGGLE_V_MID, &TOGGLE_V_DOWN};
    static const gui_sprite_t *const h[3] = {&TOGGLE_H_LEFT, &TOGGLE_H_MID, &TOGGLE_H_RIGHT};
    return t->horiz ? h[p] : v[p];
}

static void toggle_draw(gui_widget_t *w)
{
    gui_toggle_t *t = (gui_toggle_t *)w;
    const gui_font_t *f = gui_font_label;
    const gui_sprite_t *s = toggle_sprite(t);
    int last = t->npos - 1;
#define LCOL(i) ((i) == t->pos ? GUI_INK : GUI_INK_DIM)
    gfx_sprite(s, t->cx, t->cy);
    if (!t->horiz) {
        int top = t->cy - TOGGLE_V_UP.oy, bot = t->cy + (TOGGLE_V_UP.h - TOGGLE_V_UP.oy);
        if (t->title)
            gfx_text_c(t->cx, t->title_dy ? t->cy + t->title_dy : top - 2 * f->h + 1, f, t->title, GUI_INK);
        gfx_text_c(t->cx, top - f->h + 3, f, t->lab[0], LCOL(0));
        gfx_text_c(t->cx, bot - 3, f, t->lab[last], LCOL(last));
        if (t->npos == 3)
            gfx_text(t->cx + 10, t->cy - f->h / 2, f, t->lab[1], LCOL(1));
    } else {
        int l = t->cx - TOGGLE_H_LEFT.ox, r = t->cx + (TOGGLE_H_LEFT.w - TOGGLE_H_LEFT.ox), y = t->cy - f->asc / 2 - 2;
        if (t->title)
            gfx_text_c(t->cx, t->cy - 10 - 2 * f->h + (t->npos == 3 ? 0 : f->h), f, t->title, GUI_INK);
        gfx_text(l - gfx_text_w(f, t->lab[0]) + 2, y, f, t->lab[0], LCOL(0));
        gfx_text(r - 2, y, f, t->lab[last], LCOL(last));
        if (t->npos == 3)
            gfx_text_c(t->cx, t->cy - 10 - f->h, f, t->lab[1], LCOL(1));
    }
#undef LCOL
}

void gui_toggle_init(gui_toggle_t *t, int cx, int cy, int horiz, int npos, const char *a, const char *b, const char *c, const char *title)
{
    const gui_font_t *f = gui_font_label;
    memset(t, 0, sizeof(*t));
    t->cx = (int16_t)cx, t->cy = (int16_t)cy, t->horiz = (uint8_t)horiz, t->npos = (uint8_t)npos;
    t->lab[0] = a, t->lab[1] = b, t->lab[2] = c, t->title = title;
    t->w.draw = toggle_draw;
    if (!horiz) {
        int top = cy - TOGGLE_V_UP.oy - 2 * f->h, bot = cy + (TOGGLE_V_UP.h - TOGGLE_V_UP.oy) + f->h;
        t->w.x = (int16_t)(cx - 30), t->w.w = 60, t->w.y = (int16_t)top, t->w.h = (int16_t)(bot - top);
    } else {
        int half = TOGGLE_H_LEFT.ox + 36;
        t->w.x = (int16_t)(cx - half), t->w.w = (int16_t)(2 * half);
        t->w.y = (int16_t)(cy - 10 - 2 * f->h), t->w.h = (int16_t)(TOGGLE_H_LEFT.h / 2 + 12 + 2 * f->h);
    }
}

void gui_toggle_name_below(gui_toggle_t *t, int dy)
{
    t->title_dy = (int8_t)dy;
    if (t->w.y + t->w.h < t->cy + dy + gui_font_label->h)
        t->w.h = (int16_t)(t->cy + dy + gui_font_label->h - t->w.y);
}

int gui_toggle_set(gui_toggle_t *t, int pos)
{
    if (pos < 0) pos = 0;
    if (pos >= t->npos) pos = t->npos - 1;
    if (pos == t->pos)
        return 0;
    t->pos = (uint8_t)pos;
    gui_dirty(t->w.x, t->w.y, t->w.w, t->w.h);
    return 1;
}

/* ================================================================== section, label, symbol */
static void section_draw(gui_widget_t *w)
{
    gui_section_t *s = (gui_section_t *)w;
    int tx = s->w.x + 9, tw = s->title ? gfx_text_w(gui_font_title, s->title) : 0;
    gfx_rbox(s->w.x, s->w.y, s->w.w, s->w.h, 5, GUI_LINE, s->title ? tx - 3 : 0, s->title ? tx + tw + 3 : 0);
    if (s->title)
        gfx_text(tx, s->w.y - gui_font_title->asc + 4, gui_font_title, s->title, GUI_INK);
}

void gui_section_init(gui_section_t *s, int x, int y, int w, int h, const char *title)
{
    memset(s, 0, sizeof(*s));
    s->title = title;
    s->w.draw = section_draw;
    s->w.x = (int16_t)x, s->w.y = (int16_t)y, s->w.w = (int16_t)w, s->w.h = (int16_t)h;
}

static void label_draw(gui_widget_t *w)
{
    gui_label_t *l = (gui_label_t *)w;
    if (l->align)
        gfx_text_c(l->w.x + l->w.w / 2, l->w.y, l->font, l->text, l->col);
    else
        gfx_text(l->w.x, l->w.y, l->font, l->text, l->col);
}

void gui_label_init(gui_label_t *l, int x, int y, const gui_font_t *f, const char *text, uint16_t col, int align)
{
    int tw = gfx_text_w(f, text);
    memset(l, 0, sizeof(*l));
    l->font = f, l->text = text, l->col = col, l->align = (uint8_t)align;
    l->w.draw = label_draw;
    l->w.x = (int16_t)(align ? x - tw / 2 - 1 : x), l->w.y = (int16_t)y, l->w.w = (int16_t)(tw + 2), l->w.h = f->h;
}

static void symbol_draw(gui_widget_t *w)
{
    gui_symbol_t *s = (gui_symbol_t *)w;
    s->paint(s->w.x, s->w.y, s->w.w, s->w.h, s->arg);
}

void gui_symbol_init(gui_symbol_t *s, int x, int y, int w, int h, void (*paint)(int, int, int, int, int), int arg)
{
    memset(s, 0, sizeof(*s));
    s->paint = paint, s->arg = arg;
    s->w.draw = symbol_draw;
    s->w.x = (int16_t)x, s->w.y = (int16_t)y, s->w.w = (int16_t)w, s->w.h = (int16_t)h;
}

int gui_symbol_set(gui_symbol_t *s, int arg)
{
    if (arg == s->arg)
        return 0;
    s->arg = arg;
    gui_dirty(s->w.x, s->w.y, s->w.w, s->w.h);
    return 1;
}
