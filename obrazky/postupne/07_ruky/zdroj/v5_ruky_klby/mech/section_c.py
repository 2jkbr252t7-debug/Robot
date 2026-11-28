"""R5/mech/section_c.py - half-section (x, r) of a compact layout + required outer-skin envelope + the real minimum outer
skin of some arms (min over all azimuths, along lines || X at radius r).  Diagnostic picture for the parent / image agent.
usage: /opt/venv/cad/bin/python section_c.py [layout C2] -> out/rez_<layout>.png"""
import sys, os, math
sys.dont_write_bytecode = True
import numpy as np
from PIL import Image, ImageDraw, ImageFont
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "work"))
import stack as ST, fit_c as F
from room import room

oid = sys.argv[1] if len(sys.argv) > 1 else "C2"
opt = ST.build(oid)
X0, X1, R1 = 43.5, 70.5, 13.0
S = 44                                   # px per mm
ML, MT, MB = 90, 120, 150
W, H = int((X1 - X0) * S) + ML + 40, int(R1 * S) + MT + MB
img = Image.new("RGB", (W, H), (250, 250, 248))
d = ImageDraw.Draw(img)
FT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
f1, f2, f3 = ImageFont.truetype(FT, 30), ImageFont.truetype(FT, 19), ImageFont.truetype(FT, 16)


def P(x, r):
    return ML + (x - X0) * S, MT + (R1 - r) * S


for x in np.arange(44, 71, 1):
    d.line([P(x, 0), P(x, R1)], fill=(232, 232, 230) if x % 5 else (210, 210, 205), width=1)
    if x % 2 == 0:
        d.text((P(x, 0)[0] - 10, P(x, 0)[1] + 6), f"{x:g}", font=f3, fill=(90, 90, 90))
for r in np.arange(0, R1 + 0.1, 1):
    d.line([P(X0, r), P(X1, r)], fill=(232, 232, 230) if r % 5 else (210, 210, 205), width=1)
    d.text((ML - 40, P(X0, r)[1] - 9), f"{r:g}", font=f3, fill=(90, 90, 90))
d.text((ML + 6, P(X0, 0)[1] + 28), "x (mm, os ramena = r 0)", font=f3, fill=(90, 90, 90))
d.text((10, MT - 30), "r (mm)", font=f3, fill=(90, 90, 90))
COL = {"static": (40, 40, 40), "arm": (205, 205, 200), "drive": (120, 160, 205), "torso": (150, 150, 150)}
for p in opt["parts"]:
    if p.mag is not None:
        x0, x1, r0, r1 = p.xr_bounds()
        d.rectangle([P(x0, r1), P(x1, r0)], fill=(190, 60, 60), outline=(120, 20, 20))
        continue
    poly = [P(max(x, X0), r) for x, r in p.prof]
    fill = COL[p.role] if p.kind == "printed" else ((150, 150, 160) if p.kind == "steel" else (60, 60, 60))
    if p.role == "arm" and p.kind == "printed":
        fill = (225, 225, 220)
    d.polygon(poly, fill=fill, outline=(30, 30, 30))
# torso surface + plug face
d.line([P(ST.X_SH, 0), P(ST.X_SH, R1)], fill=(160, 120, 60), width=2)
d.text((P(ST.X_SH, R1)[0] + 4, MT + 4), "trup", font=f3, fill=(160, 120, 60))
# required envelope
env = ST.envelope(opt, np.arange(0, 12.01, 0.1))
pts = [P(e["x_outer_surface_min"], e["r"]) for e in env if e["x_outer_surface_min"] is not None]
d.line(pts, fill=(220, 30, 30), width=4)
d.text((pts[0][0] + 8, pts[0][1] - 4), "potrebný vonkajší povrch ruky", font=f2, fill=(220, 30, 30))
# real arms: min outer skin over the azimuth
arms = [("/tmp/claude-0/gapwf/fin/R4/tvar/variants_b.py", "B1", (30, 120, 60), "B1 16,1 × 30,9"),
        (os.path.join(HERE, "standin_round.py"), "R17x24", (40, 90, 200), "17 × 24 (okrúhla)"),
        (os.path.join(HERE, "standin_round.py"), "R18x26", (130, 60, 170), "18 × 26 (okrúhla)"),
        ("/tmp/claude-0/gapwf/fin/R3/tvar/variants.py", "B", (200, 120, 20), "B 15,5 × 30,2")]
ly = MT + 10
for path, vid, col, lab in arms:
    m = F.load_variant(path)
    rs, azs, out, inn = room(m, vid, rs=np.arange(0, 12.51, 0.25), azs=np.arange(0, 360, 5.0))
    xo = np.nanmin(out, axis=1); xi = np.nanmax(inn, axis=1)
    d.line([P(x, r) for x, r in zip(xo, rs) if np.isfinite(x)], fill=col, width=3)
    d.line([P(x, r) for x, r in zip(xi, rs) if np.isfinite(x)], fill=col, width=2)
    d.line([P(66.2, R1 - 0.6 - (ly - MT - 10) / S), P(67.0, R1 - 0.6 - (ly - MT - 10) / S)], fill=col, width=4)
    d.text((P(67.2, 0)[0], ly + 2), lab, font=f3, fill=col)
    ly += 26
m = opt["meta"]
d.text((ML, 24), f"{opt['title']}", font=f1, fill=(20, 20, 20))
d.text((ML, 66), "polrez okolo osi ramena (ľavá ruka v pokoji); farebné čiary = najnižší vonkajší / najvyšší vnútorný povrch ruky "
                 "v celom obvode", font=f3, fill=(70, 70, 70))
lab = [("čierne = zátka (pevná)", (40, 40, 40)), ("modré = unášač (hriadeľ)", (120, 160, 205)),
       ("svetlé = náboj ruky", (150, 150, 140)), ("sivé = ložiská, podložka, skrutka", (150, 150, 160)), ("červené = magnety", (190, 60, 60))]
for i, (t, c) in enumerate(lab):
    d.text((ML + (i % 3) * 400, H - 72 + (i // 3) * 26), t, font=f3, fill=c)
img.save(os.path.join(HERE, "out", f"rez_{oid}.png"))
print("saved", os.path.join(HERE, "out", f"rez_{oid}.png"))
