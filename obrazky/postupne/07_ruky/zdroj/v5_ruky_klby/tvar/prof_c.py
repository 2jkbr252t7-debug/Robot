"""R5/tvar: quick line drawings of the variants (PIL, CAD venv) for shape iteration.
usage: prof_c.py OUT.png [vids]   per variant one row: front view of the left shoulder in frame B (torso silhouette + arm
silhouette, P dashed grey), outline seen from outside (local y-z, P grey), sections u 0.08 / 0.22 / 0.45 / 0.72 (P grey, B1 light)"""
import sys, os
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/img/work")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4/overenie3")
import numpy as np
from PIL import Image, ImageDraw
import variants_c as VA
import sheetlib as SL
import t4_common as C
out = sys.argv[1]
vids = sys.argv[2].split(",") if len(sys.argv) > 2 else list(VA.VARIANTS)
S = 4.0
F_H, F_S = SL.font(20), SL.font(14, "Regular")
COL = (20, 150, 190); GREY = (150, 150, 150); LIGHT = (205, 205, 205); TOR = (120, 120, 120)
RH = int(96 * S) + 40
img = Image.new("RGB", (1500, 20 + RH * len(vids)), (250, 250, 248))
d = ImageDraw.Draw(img)


def sil_front(vid):
    """arm silhouette in the world x-z plane (front view) as (zs, xmin, xmax)"""
    rows, top, bot = VA.pebble_rows(vid, 220, 240)
    W = VA.to_world(rows.reshape(-1, 3), vid).reshape(rows.shape)
    zs = np.linspace(W[..., 2].min(), W[..., 2].max(), 300)
    P = W.reshape(-1, 3)
    xmn, xmx = [], []
    for z in zs:
        m = np.abs(P[:, 2] - z) < 0.45
        xmn.append(P[m, 0].min() if m.any() else np.nan); xmx.append(P[m, 0].max() if m.any() else np.nan)
    return zs, np.array(xmn), np.array(xmx)


def poly(pts, col, w=2, dash=False):
    pts = [tuple(map(float, p)) for p in pts if np.all(np.isfinite(p))]
    if dash:
        SL.dashed(d, pts, col, width=w, dash=8, gap=6)
    else:
        d.line(pts, fill=col, width=w, joint="curve")


def sec(vid, u):
    c, ti, to, w, ni, no = [float(np.asarray(a)) for a in VA.section(vid, u)]
    th = np.linspace(0, 2 * np.pi, 400)
    r = np.where(np.cos(th) >= 0, VA._se_r(to, w, no, th), VA._se_r(ti, w, ni, th))
    return c + r * np.cos(th), r * np.sin(th), c


zt = np.linspace(-82, 4, 400)
xt = np.array([max(C.x_surface(y, z) for y in np.linspace(-38, 38, 77)) for z in zt])
silP = sil_front("P")
for k, v in enumerate(vids):
    y0 = 20 + k * RH
    d.text((16, y0), VA.params(v)["name"], font=F_H, fill=COL)
    us = np.linspace(0, 1, 2001)
    T = VA.thickness(v, us); w = VA.profile(v, us)[0]
    d.text((16, y0 + 26), f"T {T.max():.1f}  W {2 * w.max():.1f}  T/W {T.max() / 2 / w.max():.2f}  dx {VA.arm_dx(v):+.1f}", font=F_S, fill=SL.MUTED)
    # front view: x 30..80, z -85..5  -> origin
    ox, oy = 16 - 30 * S, y0 + 50 + 5 * S
    F = lambda x, z: (ox + x * S, oy - z * S)
    poly([F(x, z) for x, z in zip(xt, zt)], TOR, 2)
    d.ellipse([F(46.756 - 0.6, -17 + 0.6), F(46.756 + 0.6, -17 - 0.6)], fill=(200, 60, 40))
    zs, a, b = silP
    poly([F(x, z) for x, z in zip(a, zs)], GREY, 1, True); poly([F(x, z) for x, z in zip(b, zs)], GREY, 1, True)
    zs, a, b = sil_front(v)
    poly([F(x, z) for x, z in zip(a, zs)], COL, 2); poly([F(x, z) for x, z in zip(b, zs)], COL, 2)
    d.line([F(73, -90), F(73, 8)], fill=(230, 180, 170), width=1)        # base half width 146/2
    # outline seen from outside (local y, z)
    ox2, oy2 = 16 + 55 * S, y0 + 50
    G = lambda yy, z: (ox2 + (yy + 20) * S, oy2 - z * S)
    for vv, col, wd in (("P", GREY, 1), (v, COL, 2)):
        uu = np.linspace(0, 1, 400); ww = VA.profile(vv, uu)[0]
        poly([G(a_, -72 * b_) for a_, b_ in zip(ww, uu)] + [G(-a_, -72 * b_) for a_, b_ in zip(ww[::-1], uu[::-1])], col, wd)
    d.line([G(-20, -15.84), G(20, -15.84)], fill=(230, 180, 170), width=1)
    # thickness outline (local x, z)
    ox3, oy3 = 16 + 100 * S, y0 + 50
    Hh = lambda x, z: (ox3 + (x + 16) * S, oy3 - z * S)
    for vv, col, wd in (("P", GREY, 1), (v, COL, 2)):
        uu = np.linspace(0, 1, 400); xi, xo, cc = VA.faces(vv, uu)
        poly([Hh(a_, -72 * b_) for a_, b_ in zip(xi, uu)], col, wd); poly([Hh(a_, -72 * b_) for a_, b_ in zip(xo, uu)], col, wd)
        poly([Hh(a_, -72 * b_) for a_, b_ in zip(cc, uu)], col, 1, True)
    d.line([Hh(-16, -15.84), Hh(16, -15.84)], fill=(230, 180, 170), width=1)
    # sections
    for j, u in enumerate((0.08, 0.22, 0.45, 0.72)):
        ox4, oy4 = 16 + (140 + 42 * j) * S, y0 + 50 + 20 * S
        Q = lambda x, yy: (ox4 + (x + 16) * S, oy4 + yy * S)
        for vv, col, wd in (("B1", LIGHT, 1), ("P", GREY, 1), (v, COL, 2)):
            xx, yy, cc = sec(vv, u)
            poly([Q(a_, b_) for a_, b_ in zip(xx, yy)], col, wd)
        d.text(Q(-12, 19), f"u {u:.2f}", font=F_S, fill=SL.MUTED)
img.save(out)
print(out, img.size)
