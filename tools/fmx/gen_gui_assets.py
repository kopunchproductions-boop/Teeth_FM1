#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""FM-1 GUI asset generator: knobs, lit buttons, LEDs, toggle switches and fonts, pre-rendered offline.

Everything the FM-1 cannot afford to compute at run time (soft shadows, gradients, the brushed
aluminium, chrome) is rendered here with a height field and one fixed light, supersampled, dithered
to RGB565 and written as C arrays (gui_assets.h). The firmware only composites the layers.

    python3 tools/gen_gui_assets.py [OUT.h] [--preview DIR]

Every look is parametric: edit CONFIG below (sizes, lobes, rotation frames, light direction,
colours, fonts) and run the script again. --preview also writes a PNG of each sprite, 4x enlarged.

Layers, bottom to top, for a knob (the light is fixed, so only the skirt moves):
    scale   ticks printed on the panel (static, unipolar or bipolar variant)
    shadow  drop shadow down-right + contact shadow at the base (static, black with alpha)
    skirt   black plastic skirt with lobes: FRAMES phases inside one lobe period (the moving layer)
    [the indicator line is drawn here at run time, at the exact angle]
    top     raised ring + aluminium cap (static: its highlights belong to the light, not the knob)

A lit button / LED is: base sprite (the unlit look) + an 8-bit light map (intensity, colourised at
run time from a colour constant, so one asset serves every colour and any brightness) + a specular
sprite laid over the light.

Sprite storage (gui_sprite_t): rows of spans of non-transparent pixels; RGB565 colours, 4-bit alpha.
Light maps use the same spans with an 8-bit intensity and no colour.
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# --------------------------------------------------------------------------------------------- CONFIG
CONFIG = {
    "ss": 4,                                   # supersampling for anti-aliasing
    "light": (-1.0, -1.0, 1.35),               # towards the light: up-left and above (screen y points down)
    "panel": (0.085, 0.085, 0.092),            # anthracite: the panel colour (matches GUI_PANEL in gui.h)
    # knobs: R = skirt radius in px, lobes, rotation frames per lobe period, brushed cap, scale ticks
    "knobs": {
        "L": dict(R=19.0, lobes=8, frames=8, brushed=True, ticks=11),
        "M": dict(R=14.0, lobes=7, frames=8, brushed=True, ticks=11),
        "S": dict(R=9.0, lobes=5, frames=6, brushed=False, ticks=6),
    },
    "button": dict(size=22, bezel=3, bloom=11),     # square lit button (Moog OSCILLATORS / GLIDE)
    "leds": {"L": 4.2, "S": 3.0},                   # LED dome radius
    "toggle": dict(nut=8.5, lever=12.5, ball=3.4),  # hex nut circumradius, lever length, ball radius
    "fonts": {                                      # name: (file, pixel size)
        "LABEL": ("/usr/share/fonts/opentype/inter/Inter-Bold.otf", 9),
        "VALUE": ("/usr/share/fonts/opentype/inter/Inter-Bold.otf", 10),
        "TITLE": ("/usr/share/fonts/opentype/inter/Inter-Bold.otf", 12),
        "BIG": ("/usr/share/fonts/opentype/inter/Inter-Bold.otf", 15),
    },
    "tick_col": (0.86, 0.86, 0.84),
    # rust overlays for AGE (textures with the transparency checker baked in: keyed out by rust_key.py);
    # each becomes RUST<n>: 240x240, 16 colours + 4-bit alpha, one byte a covered pixel
    "rust_dir": os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "textures"),
    # chosen: T0 (sparse stains and drips). The others tried: detailed-rusty-weathered-metal-texture_967013-560.avif,
    # pngtree-metal-splatter-paint-rust-stains-rusty-image_1441539.jpg,
    # rust-texture-overlay-isolated-transparent-background-grunge-corroded-metal-effect_648871-20308.avif
    "rust": [
        "Rust-PNG-Clipart-thumb.webp",
    ],
}

BAYER4 = np.array([[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]], dtype=np.float64) / 16.0 - 0.46875


def light_vec():
    lx, ly, lz = CONFIG["light"]
    n = math.sqrt(lx * lx + ly * ly + lz * lz)
    return np.array([lx / n, ly / n, lz / n])


# ------------------------------------------------------------------------------------ helpers
class Canvas:
    """A supersampled grid centred on the sprite's origin. Coordinates in output pixels."""

    def __init__(self, w, h, ox, oy):
        self.w, self.h, self.ox, self.oy = w, h, ox, oy
        s = CONFIG["ss"]
        ys, xs = np.mgrid[0:h * s, 0:w * s]
        self.x = (xs + 0.5) / s - ox            # pixel-centre coordinates relative to the origin
        self.y = (ys + 0.5) / s - oy
        self.r = np.hypot(self.x, self.y)
        self.th = np.arctan2(self.y, self.x)
        self.step = 1.0 / s


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def normals(h, step):
    gy, gx = np.gradient(h, step)
    n = np.stack([-gx, -gy, np.ones_like(h)], axis=-1)
    return n / np.linalg.norm(n, axis=-1, keepdims=True)


def shade(n, base, diff, spec, power, amb=1.0):
    L = light_vec()
    V = np.array([0.0, 0.0, 1.0])
    H = (L + V) / np.linalg.norm(L + V)
    nl = np.clip(n @ L, 0, 1)
    nh = np.clip(n @ H, 0, 1)
    return base * amb + diff * nl + spec * nh ** power


def gauss_blur(a, sigma_px):
    """Separable gaussian on the supersampled grid; sigma in output pixels."""
    s = sigma_px * CONFIG["ss"]
    if s < 0.5:
        return a
    rad = int(3 * s) + 1
    k = np.exp(-0.5 * (np.arange(-rad, rad + 1) / s) ** 2)
    k /= k.sum()
    a = np.apply_along_axis(lambda m: np.convolve(m, k, mode="same"), 0, a)
    return np.apply_along_axis(lambda m: np.convolve(m, k, mode="same"), 1, a)


def shift(a, dx, dy):
    s = CONFIG["ss"]
    return np.roll(np.roll(a, int(round(dy * s)), axis=0), int(round(dx * s)), axis=1)


def downsample(col, cov):
    """col: HxWx3 (float, any value where cov=0), cov: HxW coverage 0..1 -> (rgb, alpha) per output pixel."""
    s = CONFIG["ss"]
    H, W = cov.shape[0] // s, cov.shape[1] // s
    c = cov.reshape(H, s, W, s)
    a = c.mean(axis=(1, 3))
    num = (col * cov[..., None]).reshape(H, s, W, s, 3).sum(axis=(1, 3))
    den = c.sum(axis=(1, 3))[..., None]
    rgb = np.where(den > 1e-9, num / np.maximum(den, 1e-9), 0.0)
    return np.clip(rgb, 0, 1), np.clip(a, 0, 1)


def over(dst_rgb, dst_a, src_rgb, src_a):
    """Porter-Duff over on non-premultiplied layers (supersampled)."""
    out_a = src_a + dst_a * (1 - src_a)
    num = src_rgb * src_a[..., None] + dst_rgb * (dst_a * (1 - src_a))[..., None]
    out = np.where(out_a[..., None] > 1e-9, num / np.maximum(out_a, 1e-9)[..., None], 0)
    return out, out_a


def to565(rgb, dither=True):
    h, w, _ = rgb.shape
    if dither:
        d = np.tile(BAYER4, (h // 4 + 1, w // 4 + 1))[:h, :w]
    else:
        d = np.zeros((h, w))
    r = np.clip(np.floor(rgb[..., 0] * 31 + 0.5 + d), 0, 31).astype(np.uint16)
    g = np.clip(np.floor(rgb[..., 1] * 63 + 0.5 + d), 0, 63).astype(np.uint16)
    b = np.clip(np.floor(rgb[..., 2] * 31 + 0.5 + d), 0, 31).astype(np.uint16)
    return (r << 11) | (g << 5) | b


def quant_a4(a, dither=True):
    h, w = a.shape
    d = np.tile(BAYER4, (h // 4 + 1, w // 4 + 1))[:h, :w] if dither else 0
    return np.clip(np.floor(a * 15 + 0.5 + d), 0, 15).astype(np.uint8)


def quant_i8(i, dither=True):
    h, w = i.shape
    d = np.tile(BAYER4, (h // 4 + 1, w // 4 + 1))[:h, :w] if dither else 0
    return np.clip(np.floor(i * 255 + 0.5 + d), 0, 255).astype(np.uint8)


# ------------------------------------------------------------------------------------ sprite store
class Store:
    def __init__(self):
        self.sprites = []   # (name, dict)
        self.previews = {}

    def sprite(self, name, rgb, a, ox, oy, skip=None, mono=None):
        """rgb HxWx3 floats, alpha HxW floats; skip: HxW bool, pixels left out (covered by a layer above).
        mono: an (r, g, b) colour for a one-colour sprite (shadows, ticks, highlights): only its alpha is stored."""
        a4 = quant_a4(a)
        if skip is not None:
            a4[skip] = 0
        if mono is not None:
            rgb = np.ones(a.shape + (3,)) * np.array(mono)
            self._add(name, None, a4, ox, oy, light=False, mono=int(to565(np.array([[mono]]), dither=False)[0, 0]))
        else:
            self._add(name, to565(rgb), a4, ox, oy, light=False)
        self.previews[name] = (rgb, a4 / 15.0)

    def light(self, name, inten, ox, oy):
        i8 = quant_i8(inten)
        self._add(name, None, i8, ox, oy, light=True)
        self.previews[name] = (np.repeat((i8 / 255.0)[..., None], 3, axis=2), (i8 > 0).astype(float))

    def palette(self, name, idx, a4, pal565):
        """a palette sprite (rust): idx 0..15 and alpha 0..15 per pixel, packed idx << 4 | alpha"""
        v = ((idx.astype(np.uint16) << 4) | a4).astype(np.uint8)
        v[a4 == 0] = 0
        self._add(name, None, v, 0, 0, light=2)
        self.sprites[-1][1]["pal"] = [int(c) for c in pal565]

    def _add(self, name, px, val, ox, oy, light, mono=None):
        h, w = val.shape
        rows, spans, pix, vals = [0], [], [], []
        for y in range(h):
            x = 0
            while x < w:
                if val[y, x] == 0:
                    x += 1
                    continue
                x0 = x
                while x < w and val[y, x] != 0:
                    x += 1
                spans.append((x0, x - x0, len(vals)))
                for xx in range(x0, x):
                    vals.append(int(val[y, xx]))
                    if px is not None:
                        pix.append(int(px[y, xx]))
            rows.append(len(spans))
        self.sprites.append((name, dict(w=w, h=h, ox=ox, oy=oy, rows=rows, spans=spans, px=pix,
                                         vals=vals, light=light, mono=mono)))

    def bytes_of(self, d):
        n = len(d["rows"]) * 2 + len(d["spans"]) * 4
        n += len(d["px"]) * 2 if d.get("mono") is None else 0
        n += len(d["vals"]) if d["light"] else (len(d["vals"]) + 1) // 2
        n += 32 if d["light"] == 2 else 0
        return n + 16


# ------------------------------------------------------------------------------------ knob
def knob_geometry(R):
    return dict(r_cap=0.60 * R, r_ring=0.73 * R, R=R)


def skirt_radius(th, R, lobes, phase):
    notch = (0.5 - 0.5 * np.cos(lobes * (th - phase))) ** 4.0     # rounded bumps, narrow notches between them
    return R * (1.0 - 0.10 * notch)


def render_knob(store, name, R, lobes, frames, brushed, ticks):
    g = knob_geometry(R)
    pad = int(math.ceil(R * 1.42 + 3))
    size = 2 * pad
    cv = Canvas(size, size, pad, pad)
    r, th, step = cv.r, cv.th, cv.step
    L = light_vec()

    # ---- top: raised ring + aluminium cap (static)
    r_cap, r_ring = g["r_cap"], g["r_ring"]
    h_ring = 0.46 * R + 0.055 * R * np.cos(np.clip((r - (r_cap + r_ring) / 2) / ((r_ring - r_cap) / 2), -1, 1) * math.pi / 2)
    bev = max(0.9, 0.08 * R)
    h_cap = 0.50 * R - 0.06 * R * smoothstep(r_cap - bev, r_cap, r)
    h_top = np.where(r < r_cap, h_cap, h_ring)
    h_top = h_top - 0.25 * R * smoothstep(r_ring - max(0.7, 0.05 * R), r_ring, r)   # rounded outer edge of the ring
    n_top = normals(h_top, step)
    # ring: smooth black plastic, a sharp thread of light on the upper edge
    ring_col = shade(n_top, 0.045, 0.085, 0.95, 70)
    ring_col = np.repeat(ring_col[..., None], 3, axis=2) * np.array([1.0, 1.0, 1.06])
    # cap: brushed aluminium, two bright wedges on the up-left / down-right axis (conic look)
    thL = math.atan2(L[1], L[0])
    conic = np.abs(np.cos(th - thL)) ** 2.2
    alu = 0.52 + 0.46 * conic - 0.06 * (cv.x + cv.y) / (R * 1.0)
    if brushed:
        rng = np.random.default_rng(7)
        nang = 720
        streak = rng.normal(0, 1, nang)
        streak = np.convolve(np.r_[streak, streak[:6]], np.ones(3) / 3, mode="same")[:nang]
        idx = ((th + math.pi) / (2 * math.pi) * nang).astype(int) % nang
        fine = rng.normal(0, 1, r.shape) * 0.012
        alu = alu + 0.045 * streak[idx] * smoothstep(0.15 * R, 0.4 * R, r) + fine
    nb = n_top
    rim = np.clip(nb[..., 0] * L[0] + nb[..., 1] * L[1], -1, 1)          # the bevel: lit up-left, dark down-right
    bevel_mask = smoothstep(r_cap - bev * 1.2, r_cap - bev * 0.2, r)
    alu = alu * (1 - 0.55 * bevel_mask) + bevel_mask * (0.30 + 0.55 * np.clip(rim * 1.6, -0.5, 1))
    cap_col = np.repeat(np.clip(alu, 0, 1)[..., None], 3, axis=2) * np.array([0.985, 0.995, 1.02])
    top_col = np.where((r < r_cap)[..., None], cap_col, ring_col)
    top_cov = (r < r_ring).astype(float)
    top_rgb, top_a = downsample(top_col, top_cov)
    store.sprite(f"KNOB_{name}_TOP", top_rgb, top_a, pad, pad)
    top_full = quant_a4(top_a, dither=False) >= 15

    # ---- shadow (static): from the round outline (lobes rotate, the shadow of the light does not)
    body = (r < R * 0.96).astype(float)
    drop = gauss_blur(shift(body, 0.17 * R, 0.24 * R), 0.30 * R) * 0.75
    contact = gauss_blur((r < R * 1.0).astype(float), 0.055 * R + 0.35) * 0.80
    sh_a = 1 - (1 - drop) * (1 - contact)
    sh_rgb, sh_a2 = downsample(np.zeros(r.shape + (3,)), np.ones(r.shape))
    s = CONFIG["ss"]
    sh_a2 = sh_a.reshape(size, s, size, s).mean(axis=(1, 3))
    store.sprite(f"KNOB_{name}_SHADOW", sh_rgb, sh_a2, pad, pad, mono=(0, 0, 0))

    # ---- skirt frames (the moving layer)
    period = 2 * math.pi / lobes
    for f in range(frames):
        phase = f * period / frames
        rs = skirt_radius(th, R, lobes, phase)
        t = np.clip((r - r_ring) / np.maximum(rs - r_ring, 1e-3), 0, 1)
        h = 0.40 * R - 0.12 * R * t                                     # a gentle cone down to the rim
        edge = max(1.0, 0.13 * R)
        h = h - 0.30 * R * smoothstep(rs - edge, rs + 0.2, r)           # rounded rim, follows the lobes
        n = normals(h, step)
        col = shade(n, 0.035, 0.20, 0.50, 18)
        col = np.repeat(col[..., None], 3, axis=2) * np.array([1.0, 1.0, 1.05])
        cov = (r < rs).astype(float)
        rgb, a = downsample(col, cov)
        store.sprite(f"KNOB_{name}_SKIRT{f}", rgb, a, pad, pad, skip=top_full)

    # ---- scale: ticks on a 300 degree arc, zero at the bottom left; unipolar and bipolar
    for variant in ("UNI", "BI"):
        r1, r2 = R * 1.10, R * 1.30
        cov = np.zeros(r.shape)
        w = 0.55 if R < 12 else 0.62
        for i in range(ticks):
            ang = math.radians(-150 + 300 * i / (ticks - 1))          # 0 = up, clockwise
            ux, uy = math.sin(ang), -math.cos(ang)
            long_ = (variant == "BI" and i == ticks // 2) or i in (0, ticks - 1)
            rr2 = r2 + (R * 0.10 if long_ else 0)
            cov = np.maximum(cov, seg_cov(cv, ux * r1, uy * r1, ux * rr2, uy * rr2, w * (1.25 if long_ else 1)))
        if variant == "BI" and R >= 12:   # a small minus and plus beyond the ends (not on the small size)
            for sgn in (-1, 1):
                cx, cy = sgn * R * 1.12, R * 1.30
                d = 0.13 * R + 0.6
                cov = np.maximum(cov, seg_cov(cv, cx - d, cy, cx + d, cy, 0.55))
                if sgn > 0:
                    cov = np.maximum(cov, seg_cov(cv, cx, cy - d, cx, cy + d, 0.55))
        col = np.ones(r.shape + (3,)) * np.array(CONFIG["tick_col"])
        rgb, a = downsample(col, cov)
        store.sprite(f"KNOB_{name}_SCALE_{variant}", rgb, a, pad, pad, mono=CONFIG["tick_col"])
    return dict(pad=pad, r_cap=r_cap, r_ring=r_ring, R=R, lobes=lobes, frames=frames)


def seg_cov(cv, x0, y0, x1, y1, hw):
    """coverage of a capsule segment of half-width hw (supersampled, hard edge -> AA by downsampling)"""
    px, py = cv.x - x0, cv.y - y0
    dx, dy = x1 - x0, y1 - y0
    t = np.clip((px * dx + py * dy) / max(dx * dx + dy * dy, 1e-9), 0, 1)
    d = np.hypot(px - t * dx, py - t * dy)
    return (d <= hw).astype(float)


# ------------------------------------------------------------------------------------ lit button
def render_button(store):
    cfg = CONFIG["button"]
    B, bez, bloom = cfg["size"], cfg["bezel"], cfg["bloom"]
    half = B / 2 + bez + bloom
    pad = int(math.ceil(half))
    size = 2 * pad
    cv = Canvas(size, size, pad, pad)
    x, y, step = cv.x, cv.y, cv.step

    def rbox_d(hx, hy, rad):   # signed distance to a rounded box centred at 0
        qx, qy = np.abs(x) - hx + rad, np.abs(y) - hy + rad
        return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - rad

    d_bez = rbox_d(B / 2 + bez, B / 2 + bez, 3.2)
    d_cap = rbox_d(B / 2, B / 2, 2.4)
    # height field: bezel collar (low), cap (higher, with a bevel)
    h = np.where(d_bez < 0, 1.2 - 0.8 * smoothstep(-1.0, 0.0, d_bez), 0.0)
    hc = 3.0 - 1.6 * smoothstep(-2.2, 0.0, d_cap)
    h = np.where(d_cap < 0, np.maximum(h, hc), h)
    n = normals(h, step)
    bez_col = shade(n, 0.035, 0.07, 0.35, 30)
    bez_rgb = np.repeat(bez_col[..., None], 3, axis=2)
    # the unlit cap: smoked translucent grey, frosted inside (light scattered, brighter in the middle)
    inner = np.exp(-((x / (B * 0.42)) ** 2 + (y / (B * 0.42)) ** 2))
    frost = 0.30 + 0.10 * inner - 0.05 * (x + y) / B
    sq = np.maximum(np.abs(x), np.abs(y))                       # the square lamp window inside the cap
    frost += 0.05 * smoothstep(B * 0.26, B * 0.22, sq) - 0.03 * smoothstep(B * 0.22, B * 0.30, sq) * smoothstep(B * 0.36, B * 0.30, sq)
    L = light_vec()
    bev = np.clip(n[..., 0] * L[0] + n[..., 1] * L[1], -1, 1) * smoothstep(-2.4, -0.2, d_cap)
    cap = frost + 0.16 * bev
    cap_rgb = np.repeat(cap[..., None], 3, axis=2) * np.array([0.97, 0.99, 1.03])
    col = np.where((d_cap < 0)[..., None], cap_rgb, bez_rgb)
    cov = (d_bez < 0).astype(float)
    # shadow of the button on the panel
    sh = gauss_blur(shift((d_bez < 0).astype(float), 1.6, 2.2), 1.8) * 0.6
    sh = np.maximum(sh, gauss_blur((d_bez < 0.6).astype(float), 0.5) * 0.7)
    rgb, a = over(np.zeros(col.shape), sh, col, cov)
    o_rgb, o_a = downsample(rgb, np.ones(a.shape))
    s = CONFIG["ss"]
    o_a = a.reshape(size, s, size, s).mean(axis=(1, 3))
    store.sprite("BUTTON_BASE", o_rgb, o_a, pad, pad)

    # light map: hot in the middle, falling toward the edges (the colour ramp saturates it there),
    # and a bloom outside the cap, onto the collar and the panel
    core = np.exp(-((x / (B * 0.38)) ** 2 + (y / (B * 0.38)) ** 2) ** 1.2)
    inside = smoothstep(0.6, -0.8, d_cap)
    lit_in = 0.50 + 0.50 * core
    out = np.maximum(d_cap, 0)
    bloom_i = 0.42 * np.exp(-(out / (bloom * 0.42)) ** 1.3) * (1 - inside)
    inten = lit_in * inside + bloom_i
    inten = inten.reshape(size, s, size, s).mean(axis=(1, 3))
    inten[inten < 0.012] = 0
    store.light("BUTTON_LIGHT", inten, pad, pad)

    # specular: a soft band across the top of the cap and a bright corner, over the light
    spec = np.exp(-((y + B * 0.30) / (B * 0.11)) ** 2) * 0.42 * smoothstep(B * 0.48, B * 0.30, np.abs(x))
    spec += 0.55 * np.exp(-(((x + B * 0.30) / 1.6) ** 2 + ((y + B * 0.30) / 1.6) ** 2))
    spec *= (d_cap < -0.4)
    spec = np.clip(spec, 0, 1)
    sp_rgb = np.ones(spec.shape + (3,))
    sp_a = spec.reshape(size, s, size, s).mean(axis=(1, 3))
    sp_a[sp_a < 0.04] = 0
    store.sprite("BUTTON_SPEC", sp_rgb[::s, ::s], sp_a, pad, pad, mono=(1, 1, 1))
    return dict(pad=pad, B=B)


# ------------------------------------------------------------------------------------ LED
def render_led(store, name, rl):
    halo = rl * 2.6
    pad = int(math.ceil(rl + halo))
    size = 2 * pad
    cv = Canvas(size, size, pad, pad)
    r, step = cv.r, cv.step
    s = CONFIG["ss"]
    dome = np.sqrt(np.clip(rl ** 2 - r ** 2, 0, None))
    bez_r = rl + 0.9
    h = np.where(r < rl, 0.6 + dome, np.where(r < bez_r, 0.5, 0.0))
    n = normals(h, step)
    glass = shade(n, 0.06, 0.08, 0.0, 1)
    bez = shade(n, 0.02, 0.05, 0.2, 20)
    col = np.where((r < rl)[..., None], np.repeat(glass[..., None], 3, 2), np.repeat(bez[..., None], 3, 2))
    cov = (r < bez_r).astype(float)
    sh = gauss_blur(shift((r < bez_r).astype(float), 0.7, 1.0), 0.8) * 0.55
    rgb, a = over(np.zeros(col.shape), sh, col, cov)
    o_rgb, _ = downsample(rgb, np.ones(a.shape))
    o_a = a.reshape(size, s, size, s).mean(axis=(1, 3))
    store.sprite(f"LED_{name}_BASE", o_rgb, o_a, pad, pad)
    # light: a hot point in the middle, a ring of colour, a halo on the panel
    hot = np.exp(-(r / (rl * 0.42)) ** 2)
    body = smoothstep(rl + 0.3, rl - 0.6, r) * (0.62 + 0.38 * hot)
    halo_i = 0.38 * np.exp(-(np.maximum(r - rl, 0) / (halo * 0.42)) ** 1.4) * (r >= rl - 0.5)
    inten = np.maximum(body, halo_i)
    inten = inten.reshape(size, s, size, s).mean(axis=(1, 3))
    inten[inten < 0.012] = 0
    store.light(f"LED_{name}_LIGHT", inten, pad, pad)
    # specular dot, up-left
    d = np.hypot(cv.x + rl * 0.38, cv.y + rl * 0.40)
    spec = np.clip(0.95 * np.exp(-(d / (rl * 0.22 + 0.25)) ** 2), 0, 1) * (r < rl)
    sp_a = spec.reshape(size, s, size, s).mean(axis=(1, 3))
    sp_a[sp_a < 0.05] = 0
    store.sprite(f"LED_{name}_SPEC", np.ones((size, size, 3)), sp_a, pad, pad, mono=(1, 1, 1))
    return dict(pad=pad)


# ------------------------------------------------------------------------------------ toggle switch
def chrome(n, boost=0.0):
    """An environment look for polished chrome: bright sky from the up-left, dark ground, sharp highlight."""
    L = light_vec()
    up = -(n[..., 0] * 0.55 + n[..., 1] * 0.83)                 # facing up(-left)
    env = 0.40 + 0.52 * smoothstep(-0.25, 0.40, up) - 0.22 * smoothstep(0.0, -0.7, up)
    H = (L + np.array([0, 0, 1.0]))
    H /= np.linalg.norm(H)
    spec = np.clip(n @ H, 0, 1) ** 80
    return np.clip(env + 0.9 * spec + boost, 0, 1)


def render_toggle(store, orient, pos):
    """orient 'V' (positions UP, MID, DOWN) or 'H' (LEFT, MID, RIGHT)."""
    cfg = CONFIG["toggle"]
    nut, lev, ball = cfg["nut"], cfg["lever"], cfg["ball"]
    span = lev + ball + 2.5
    if orient == "V":
        W, H = int(2 * (nut + 4)), int(2 * (span + 2))
    else:
        W, H = int(2 * (span + 2)), int(2 * (nut + 4))
    ox, oy = W // 2, H // 2
    cv = Canvas(W, H, ox, oy)
    x, y, step = cv.x, cv.y, cv.step
    s = CONFIG["ss"]
    # hex nut (flat sides left/right for V, top/bottom for H), bevelled
    rot = 0.0 if orient == "V" else math.pi / 6
    ang = np.arctan2(y, x) + rot
    sector = np.mod(ang + math.pi / 6, math.pi / 3) - math.pi / 6
    hexd = cv.r * np.cos(sector) - nut * math.cos(math.pi / 6)   # signed distance-ish to the hex edge
    h = np.where(hexd < 0, 1.6 - 1.0 * smoothstep(-1.5, 0, hexd), 0.0)
    # threaded bushing in the middle
    rb = 3.6
    h = np.where(cv.r < rb, 2.6 + 0.6 * np.sqrt(np.clip(1 - (cv.r / rb) ** 2, 0, 1)), h)
    # lever: a tapered rod from the centre toward the position, ending in a ball
    if pos == "MID":
        dirx, diry, length = 0.0, 0.0, 0.0
    else:
        sgn = -1 if pos in ("UP", "LEFT") else 1
        dirx, diry = (0, sgn) if orient == "V" else (sgn, 0)
        length = lev
    hl = np.full(x.shape, -1.0)
    if length > 0:
        t = np.clip(x * dirx + y * diry, 0, length)
        px, py = x - t * dirx, y - t * diry
        dist = np.hypot(px, py)
        wr = 2.0 - 0.7 * (t / length)                           # tapering
        rod = np.sqrt(np.clip(wr ** 2 - dist ** 2, 0, None))
        hl = np.where(dist < wr, 3.5 + 3.0 * (t / length) + rod, -1)
    bx, by = dirx * length, diry * length
    db = np.hypot(x - bx, y - by)
    bh = np.where(db < ball, 6.8 + np.sqrt(np.clip(ball ** 2 - db ** 2, 0, None)), -1)
    lever_h = np.maximum(hl, bh)
    h_all = np.maximum(h, lever_h)
    n = normals(h_all, step)
    col = chrome(n)
    on_lever = lever_h > h
    col = np.where(on_lever, col, col * 0.97)
    rgb = np.repeat(col[..., None], 3, 2) * np.array([0.98, 0.99, 1.02])
    cov = (h_all > 0).astype(float)
    # shadows: the nut's contact shadow and the lever's longer drop shadow (down-right)
    sh_nut = gauss_blur(shift((hexd < 0).astype(float), 0.9, 1.2), 0.9) * 0.6
    sh_lev = gauss_blur(shift((lever_h > 0).astype(float), 2.6, 3.4), 1.3) * 0.55
    sh = 1 - (1 - sh_nut) * (1 - sh_lev)
    out_rgb, out_a = over(np.zeros(rgb.shape), sh, rgb, cov)
    o_rgb, _ = downsample(out_rgb, np.ones(out_a.shape))
    o_a = out_a.reshape(H, s, W, s).mean(axis=(1, 3))
    o_a[o_a < 0.02] = 0
    store.sprite(f"TOGGLE_{orient}_{pos}", o_rgb, o_a, ox, oy)
    return dict(w=W, h=H)


def render_screw(store):
    rs = 3.6
    pad = 6
    cv = Canvas(2 * pad, 2 * pad, pad, pad)
    r = cv.r
    s = CONFIG["ss"]
    h = np.where(r < rs, 1.0 + 0.8 * np.sqrt(np.clip(1 - (r / rs) ** 2, 0, 1)), 0)
    slot = (np.abs(cv.x - cv.y) < 0.55) & (r < rs - 0.6)        # a slot at 45 degrees
    h = np.where(slot, 0.6, h)
    n = normals(h, cv.step)
    col = shade(n, 0.05, 0.10, 0.5, 25)
    rgb = np.repeat(col[..., None], 3, 2)
    cov = (r < rs).astype(float)
    sh = gauss_blur(shift(cov, 0.6, 0.8), 0.7) * 0.5
    o, a = over(np.zeros(rgb.shape), sh, rgb, cov)
    o_rgb, _ = downsample(o, np.ones(a.shape))
    store.sprite("SCREW", o_rgb, a.reshape(2 * pad, s, 2 * pad, s).mean(axis=(1, 3)), pad, pad)


# ------------------------------------------------------------------------------------ rust (AGE)
def render_rust(store, i, path):
    from rust_key import key_rust
    fg, a = key_rust(path)
    h, w = a.shape
    side = min(w, h)                                     # cover the screen: centre crop to a square
    x0, y0 = (w - side) // 2, (h - side) // 2
    fg, a = fg[y0:y0 + side, x0:x0 + side], a[y0:y0 + side, x0:x0 + side]
    pre = Image.fromarray((np.dstack([fg * a[..., None], a]) * 255).astype(np.uint8), "RGBA")
    pre = np.asarray(pre.resize((240, 240), Image.LANCZOS), dtype=np.float64) / 255.0   # premultiplied
    a = pre[..., 3]
    rgb = np.where(a[..., None] > 1e-3, pre[..., :3] / np.maximum(a[..., None], 1e-3), 0)
    a4 = quant_a4(a)
    m = a4 > 0
    q = Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).quantize(16, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.FLOYDSTEINBERG)
    idx = np.asarray(q, dtype=np.uint8)
    pal = np.array(q.getpalette()[:48], dtype=np.float64).reshape(16, 3) / 255.0
    pal565 = to565(pal[None, :, :], dither=False)[0]
    store.palette(f"RUST{i}", np.where(m, idx, 0), a4, pal565)
    store.previews[f"RUST{i}"] = (pal[idx], a4 / 15.0)


# ------------------------------------------------------------------------------------ fonts
def render_font(name, path, px):
    f = ImageFont.truetype(path, px)
    asc, desc = f.getmetrics()
    h = asc + desc
    glyphs = []
    for ch in range(32, 127):
        c = chr(ch)
        adv = int(round(f.getlength(c)))
        bbox = f.getbbox(c)
        if bbox is None or bbox[2] <= bbox[0]:
            glyphs.append((adv, 0, 0, b""))
            continue
        x0, x1 = bbox[0], bbox[2]
        im = Image.new("L", (x1 - x0 + 2, h), 0)
        ImageDraw.Draw(im).text((-x0, 0), c, font=f, fill=255)
        a = np.asarray(im, dtype=np.float64) / 255.0
        cols = np.where(a.max(axis=0) > 0.02)[0]
        if len(cols) == 0:
            glyphs.append((adv, 0, 0, b""))
            continue
        a = a[:, cols[0]:cols[-1] + 1]
        bw = a.shape[1]
        q = np.clip(np.floor(a ** 0.9 * 15 + 0.5), 0, 15).astype(np.uint8)   # 4 bits, a hint heavier
        data = bytearray()
        for row in q:
            for i in range(0, bw, 2):
                hi = row[i]
                lo = row[i + 1] if i + 1 < bw else 0
                data.append((hi << 4) | lo)
        glyphs.append((adv, x0 + int(cols[0]), bw, bytes(data)))
    return dict(name=name, h=h, asc=asc, glyphs=glyphs)


# ------------------------------------------------------------------------------------ C output
def c_array(ctype, name, vals, per=16):
    out = [f"static const {ctype} {name}[{max(1, len(vals))}] = {{"]
    if not vals:
        vals = [0]
    for i in range(0, len(vals), per):
        out.append("    " + ", ".join(str(v) for v in vals[i:i + per]) + ",")
    out.append("};")
    return out


def write_header(path, store, fonts, meta):
    L = ["/* Generated by tools/gen_gui_assets.py: do not edit, change CONFIG there and run it again. */",
         "#ifndef GUI_ASSETS_H", "#define GUI_ASSETS_H", '#include "gui.h"', ""]
    total = 0
    report = []
    for name, d in store.sprites:
        low = name.lower()
        spans = []
        for x0, ln, off in d["spans"]:
            spans += [x0, ln, off & 255, off >> 8]
        L += c_array("uint16_t", f"{low}_rows", d["rows"])
        L += c_array("uint8_t", f"{low}_spans", spans)
        if d["light"] == 2:
            L += c_array("uint16_t", f"{low}_pal", d["pal"])
            L += c_array("uint8_t", f"{low}_v", d["vals"], per=24)
            pxn = f"{low}_pal"
        elif d["light"]:
            L += c_array("uint8_t", f"{low}_v", d["vals"])
            pxn = "0"
        elif d["mono"] is not None:
            v = d["vals"] + ([0] if len(d["vals"]) % 2 else [])
            L += c_array("uint8_t", f"{low}_v", [(v[i] << 4) | v[i + 1] for i in range(0, len(v), 2)])
            pxn = "0"
        else:
            L += c_array("uint16_t", f"{low}_px", d["px"], per=12)
            v = d["vals"] + ([0] if len(d["vals"]) % 2 else [])
            packed = [(v[i] << 4) | v[i + 1] for i in range(0, len(v), 2)]
            L += c_array("uint8_t", f"{low}_v", packed)
            pxn = f"{low}_px"
        L.append(f"static const gui_sprite_t {name} = {{ {d['w']}, {d['h']}, {d['ox']}, {d['oy']}, "
                 f"{int(d['light'])}, {d['mono'] or 0}u, {low}_rows, {low}_spans, {pxn}, {low}_v }};")
        L.append("")
        b = store.bytes_of(d)
        total += b
        report.append((name, d["w"], d["h"], len(d["vals"]), b))
    # frame tables for the skirts
    for k, m in meta["knobs"].items():
        L.append(f"static const gui_sprite_t *const KNOB_{k}_SKIRTS[{m['frames']}] = {{ " +
                 ", ".join(f"&KNOB_{k}_SKIRT{i}" for i in range(m['frames'])) + " };")
        L.append(f"static const gui_knob_style_t KNOB_{k} = {{ &KNOB_{k}_SHADOW, &KNOB_{k}_TOP, KNOB_{k}_SKIRTS, "
                 f"&KNOB_{k}_SCALE_UNI, &KNOB_{k}_SCALE_BI, {m['lobes']}, {m['frames']}, "
                 f"{m['r_ring']:.2f}f, {m['R']:.2f}f, {m['pad']} }};")
    n = meta.get("rust_n", 0)
    L.append(f"#define GUI_RUST_N {n}")
    L.append(f"static const gui_sprite_t *const GUI_RUSTS[{max(n, 1)}] = {{ " + (", ".join(f"&RUST{i}" for i in range(n)) or "0") + " };")
    L.append("")
    fbytes = 0
    for f in fonts:
        n = f["name"]
        offs, data, adv, bx, bw = [], [], [], [], []
        for a, b, w, d in f["glyphs"]:
            offs.append(len(data))
            data += list(d)
            adv.append(a)
            bx.append(b)
            bw.append(w)
        L += c_array("uint8_t", f"FONT_{n}_DATA", data, per=20)
        L += c_array("uint16_t", f"FONT_{n}_OFF", offs)
        L += c_array("uint8_t", f"FONT_{n}_ADV", adv)
        L += c_array("int8_t", f"FONT_{n}_BX", bx)
        L += c_array("uint8_t", f"FONT_{n}_BW", bw)
        L.append(f"static const gui_font_t FONT_{n} = {{ {f['h']}, {f['asc']}, 32, 126, FONT_{n}_ADV, FONT_{n}_BX, "
                 f"FONT_{n}_BW, FONT_{n}_OFF, FONT_{n}_DATA }};")
        L.append("")
        fbytes += len(data) + 2 * len(offs) + 3 * len(adv) + 20
    L.append(f"/* sprites: {total} bytes, fonts: {fbytes} bytes, total {total + fbytes} bytes of flash */")
    L.append(f"#define GUI_ASSET_BYTES {total + fbytes}u")
    L.append("#endif")
    with open(path, "w") as fp:
        fp.write("\n".join(L) + "\n")
    return report, total, fbytes


def write_previews(store, outdir):
    os.makedirs(outdir, exist_ok=True)
    pan = np.array(CONFIG["panel"])
    for name, (rgb, a) in store.previews.items():
        comp = rgb * a[..., None] + pan * (1 - a[..., None])
        im = Image.fromarray((np.clip(comp, 0, 1) * 255).astype(np.uint8))
        im = im.resize((im.width * 4, im.height * 4), Image.NEAREST)
        im.save(os.path.join(outdir, name.lower() + ".png"))


def main():
    out = "gui_assets.h"
    prev = None
    args = sys.argv[1:]
    if "--preview" in args:
        i = args.index("--preview")
        prev = args[i + 1]
        del args[i:i + 2]
    if args:
        out = args[0]
    store = Store()
    meta = {"knobs": {}}
    for k, c in CONFIG["knobs"].items():
        meta["knobs"][k] = render_knob(store, k, **c)
    render_button(store)
    for k, rl in CONFIG["leds"].items():
        render_led(store, k, rl)
    for o, ps in (("V", ("UP", "MID", "DOWN")), ("H", ("LEFT", "MID", "RIGHT"))):
        for p in ps:
            render_toggle(store, o, p)
    render_screw(store)
    rust_n = 0
    for i, f in enumerate(CONFIG["rust"]):
        path = f if os.path.isabs(f) else os.path.join(CONFIG["rust_dir"], f)
        if os.path.exists(path):
            render_rust(store, rust_n, path)
            rust_n += 1
        else:
            print("rust texture not found, skipped:", path)
    meta["rust_n"] = rust_n
    fonts = [render_font(n, p, s) for n, (p, s) in CONFIG["fonts"].items()]
    report, sb, fb = write_header(out, store, fonts, meta)
    groups = {}
    for name, w, h, npx, b in report:
        g = name.split("_SKIRT")[0] + ("_SKIRT*" if "_SKIRT" in name else "") if "SKIRT" in name else name
        groups.setdefault(g, [0, 0])
        groups[g][0] += b
        groups[g][1] += 1
    for g, (b, n) in groups.items():
        print(f"{g:24s} {n:2d} sprite(s) {b:7d} B")
    print(f"sprites {sb} B, fonts {fb} B, total {sb + fb} B -> {out}")
    if prev:
        write_previews(store, prev)


if __name__ == "__main__":
    main()
