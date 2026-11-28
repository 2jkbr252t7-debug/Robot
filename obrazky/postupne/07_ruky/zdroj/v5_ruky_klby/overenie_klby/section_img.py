"""Two verification sections (x, r) drawn from the real meshes / analytic arm (PIL):
 A  J1 on B1, front azimuth (az 190): cover 04 ends at x 55.0 before the arm's inner skin -> open slit into the hollow arm
 B  J3, 6 o'clock plane y = 3 (x-z): PCB + wire channel vs column tongue, vertical drive shaft, gear slot"""
import sys, os, math
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
from PIL import Image, ImageDraw, ImageFont
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
try:
    font = ImageFont.truetype(F, 15); fontb = ImageFont.truetype(F.replace("Sans", "Sans-Bold"), 17)
except Exception:
    font = fontb = ImageFont.load_default()
S = 22.0     # px per mm


def panel(title, xr0, xr1, yr0, yr1, layers, notes, flipy=False):
    W = max(int((xr1 - xr0) * S) + 40, 1000); H = int((yr1 - yr0) * S) + 90
    im = Image.new("RGB", (W, H), (250, 250, 248)); dr = ImageDraw.Draw(im)
    def px(x, y):
        return 20 + (x - xr0) * S, 60 + ((yr1 - y) if not flipy else (y - yr0)) * S
    for col, segs in layers:
        for (y, x0, x1) in segs:
            a = px(x0, y); b = px(x1, y)
            dr.line([a, b], fill=col, width=max(1, int(S * 0.05)))
    # grid every 1 mm
    for x in range(int(math.ceil(xr0)), int(xr1) + 1):
        a = px(x, yr0); b = px(x, yr1)
        dr.line([a, b], fill=(225, 225, 225) if x % 5 else (200, 200, 200), width=1)
    dr.text((20, 10), title, font=fontb, fill=(20, 20, 20))
    yy = 34
    for t, c in notes:
        dr.text((20, H - 26 if False else yy), t, font=font, fill=c); yy += 0
    return im


def mesh_segs(T, y_of, z_of, ys, x0=30.0):
    out = []
    for v in ys:
        o = np.array([x0, y_of(v), z_of(v)])
        iv, _ = vc.intervals(T, o, np.array([1.0, 0, 0]))
        if iv is None:
            continue
        for a, b in iv + x0:
            out.append((v, a, b))
    return out


def arm_segs(arm, dx, y_of, z_of, ys, hole_r=None):
    xs = np.arange(40.0, 80.0, 0.02); out = []
    for v in ys:
        Q = np.c_[xs, np.full_like(xs, y_of(v)), np.full_like(xs, z_of(v))]
        ins = AR.inside_world(arm, Q, dx)
        if not ins.any():
            continue
        x_in = xs[ins].min(); x_out = xs[ins].max()
        # shell: inner wall 1.6 (A_vnut) and outer wall 1.2 (A_vonk); opening r < hole_r in the inner wall
        r = math.hypot(y_of(v) - YA, z_of(v) - ZA)
        if hole_r is None or r >= hole_r:
            out.append((v, x_in, min(x_in + 1.6, x_out)))
        out.append((v, max(x_out - 1.2, x_in), x_out))
    return out


# ---------------- A: J1 / B1 at az 190 (front, slightly below the axis)
az = math.radians(190.0)
yo = lambda r: YA + r * math.cos(az); zo = lambda r: ZA + r * math.sin(az)
rs = np.arange(0.0, 20.0, 0.05)
v = K.variant("J1", "B1")
layers = [((150, 150, 150), arm_segs("B1", v["dx"], yo, zo, rs, 13.6)),
          ((20, 20, 20), mesh_segs(vc.load(K.stl("J1", "ARM_kryt04_J1")), yo, zo, rs)),
          ((90, 90, 90), mesh_segs(vc.load(K.stl("J1", "PLG_zatka_J1")), yo, zo, rs)),
          ((190, 190, 175), mesh_segs(vc.load(vc.TB_PATH), yo, zo, rs))]
imA = panel("J1 na B1 – rez cez os ramena, 10° pod vodorovnou vpredu (x → von, r ↑)", 38, 70, 0, 20, layers, [])
d = ImageDraw.Draw(imA)
def pxA(x, r): return 20 + (x - 38) * S, 60 + (20 - r) * S
d.text(pxA(55.2, 16.6), "koniec krytu 04: x 55,0", font=font, fill=(200, 0, 0))
d.text(pxA(55.2, 15.6), "vnútorná stena ruky pri r 13,4: x 56,4", font=font, fill=(200, 0, 0))
d.text(pxA(55.2, 14.6), "→ štrbina ~1,4 mm do dutej ruky", font=font, fill=(200, 0, 0))
d.rectangle([pxA(54.9, 13.8), pxA(56.6, 12.8)], outline=(220, 0, 0), width=2)
d.text(pxA(39, 1.5), "sivá = škrupina ruky (1,6 / 1,2), čierna = kryt 04, tmavosivá = zátka + 05, béžová = T_bok_L", font=font, fill=(60, 60, 60))
imA.save("out/rez_J1_B1_front.png")

# ---------------- B: J3 at 6 o'clock, plane y = 3 (x horizontal, z vertical)
zs = np.arange(-33.0, -17.0, 0.04)
yo2 = lambda z: YA; zo2 = lambda z: z
L2 = [((190, 190, 175), mesh_segs(vc.load(vc.TB_PATH), yo2, zo2, zs)),
      ((120, 120, 200), mesh_segs(vc.load(os.path.join(vc.V2, "stlp.stl")), yo2, zo2, zs)),
      ((200, 120, 0), mesh_segs(vc.load(os.path.join(vc.V2, "hriadel_zvisly.stl")), yo2, zo2, zs)),
      ((140, 140, 140), mesh_segs(vc.load(os.path.join(vc.V2, "B1.stl")), yo2, zo2, zs)),
      ((60, 60, 60), mesh_segs(vc.load(K.stl("J3", "PLG_zatka_J3")), yo2, zo2, zs)),
      ((0, 170, 190), mesh_segs(vc.load(K.stl("J3", "PLG_svetlovod_J3")), yo2, zo2, zs)),
      ((0, 140, 0), mesh_segs(vc.load(K.stl("J3", "PLG_dps_J3")), yo2, zo2, zs))]
def panel2():
    W = 900; H = int((33 - 17) * S) + 90
    im = Image.new("RGB", (W, H), (250, 250, 248)); dr = ImageDraw.Draw(im)
    px = lambda x, z: (20 + (x - 33) * S, 60 + (-17 - z) * S)
    for x in range(33, 51):
        dr.line([px(x, -17), px(x, -33)], fill=(225, 225, 225) if x % 5 else (200, 200, 200), width=1)
    for col, segs in L2:
        for (z, a, b) in segs:
            dr.line([px(a, z), px(b, z)], fill=col, width=1)
    # wire channel D1.6 at z = ZA - 11.9 from x 37.5 to 40.85
    zc = ZA - 11.9
    dr.rectangle([px(37.5, zc + 0.8), px(40.85, zc - 0.8)], outline=(220, 0, 0), width=2)
    dr.text((20, 10), "J3 – rez rovinou y = 3 (6 hodín pod osou ramena), x → von, z ↑", font=fontb, fill=(20, 20, 20))
    dr.text(px(33.3, -31.0), "červený obdĺžnik = kanálik pre vodiče Ø1,6", font=font, fill=(200, 0, 0))
    dr.text(px(33.3, -31.8), "oranžová = zvislý hnací hriadeľ (točí sa), modrá = stĺp (T_spodok)", font=font, fill=(60, 60, 60))
    dr.text(px(33.3, -32.6), "zelená = DPS, tyrkysová = svetlovod, tmavosivá = zátka", font=font, fill=(60, 60, 60))
    return im
imB = panel2(); imB.save("out/rez_J3_6hod.png")
print("saved")
