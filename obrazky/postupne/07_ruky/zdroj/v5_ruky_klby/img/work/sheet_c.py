"""NOVA mini - R5 arm-shape sheet (Slovak, diacritics): columns P (original T3), B1 (last pick), N1..N4 (new, rounder).
usage: /opt/venv/cad/bin/python -B sheet_c.py <render_dir> <out_png>
Reads the renders of scene_r5.py (frontw / afront / r01 / hero / look_*) and the numbers of R5/tvar/out (chk_final.json =
chk_c.py gap method, room_*.json, fit_<v>.json = R3/mech/fit.py M1 + M2b, look_nums.json)."""
import sys, os, json, re
from decimal import Decimal, ROUND_HALF_UP
import numpy as np
from PIL import Image, ImageDraw
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar")
from sheetlib import font, arrow_head, feather, BG, INK, MUTED, ACCENT, DIM
import variants_c as VA

D, OUTP = sys.argv[1], sys.argv[2]
TV = "/tmp/claude-0/gapwf/fin/R5/tvar/out"
CH = json.load(open(os.path.join(TV, "chk_final.json")))
ROOM = {}
for f in os.listdir(TV):
    if f.startswith("room_") and f.endswith(".json"):
        ROOM.update(json.load(open(os.path.join(TV, f))))
FIT = {v: {r["option"]: r for r in json.load(open(os.path.join(TV, f"fit_{v}.json")))} for v in VA.VIDS}
COLS = list(VA.VIDS)
SW, M, GC = 1900, 36, 14
GREEN, ORANGE, RED, GREYV = (28, 140, 74), (214, 112, 14), (196, 48, 36), (128, 130, 136)
CARD, EDGE = (250, 250, 248), (222, 221, 216)
fT, fS, fH, fN, fB, fSm, fCap = (font(42), font(20, "Regular"), font(23, "SemiBold"), font(17, "Regular"), font(17, "SemiBold"),
                                 font(15, "Regular"), font(14, "Medium"))


def sk(v, nd=1, plus=False):
    q = Decimal(str(v)).quantize(Decimal(1).scaleb(-nd), rounding=ROUND_HALF_UP)
    s = f"{q:.{nd}f}".replace(".", ",").replace("-", "−")
    return ("+" + s) if (plus and q > 0) else s


class Cam:
    def __init__(self, path):
        d = json.load(open(path))
        self.d = d
        self.W, self.H = d["res"]
        self.Mwc = np.linalg.inv(np.array(d["matrix"]))

    def px(self, p):
        q = self.Mwc[:3, :3] @ np.asarray(p, float) + self.Mwc[:3, 3]
        if self.d["type"] == "ORTHO":
            k = self.W / self.d["ortho_scale"]
            return (self.W / 2 + q[0] * k, self.H / 2 - q[1] * k)
        f = (self.d["lens"] / self.d["sensor_height"] * self.H if self.d.get("sensor_fit") == "VERTICAL"
             else self.d["lens"] / self.d["sensor_width"] * self.W)
        return (self.W / 2 + f * q[0] / -q[2], self.H / 2 - f * q[1] / -q[2])


class Panel:
    def __init__(self, img, cam, box, scale, at):
        self.cam, self.box, self.s, self.at = cam, box, scale, at
        im = img.crop(box)
        self.im = im.resize((int(round(im.width * scale)), int(round(im.height * scale))), Image.LANCZOS)

    def P(self, p):
        u, v = self.cam.px(p)
        return (self.at[0] + (u - self.box[0]) * self.s, self.at[1] + (v - self.box[1]) * self.s)

    def paste(self, S):
        S.paste(self.im, (int(round(self.at[0])), int(round(self.at[1]))), self.im)

    @property
    def w(self):
        return self.im.width

    @property
    def h(self):
        return self.im.height


def load(name):
    return Image.open(os.path.join(D, name + ".png")).convert("RGBA")


def cam(name):
    return Cam(os.path.join(D, name + "_cam.json"))


def tw(d, t, f):
    return d.textlength(t, font=f)


def nbsp(text):
    text = re.sub(r"(?<![\w])([aikosuvzAIKOSUVZ]) ", "\\1\u00a0", text)
    return re.sub(r"(\d) (mm|°|%)", "\\1\u00a0\\2", text)


def wrap(d, text, f, width):
    out = []
    for para in nbsp(text).split("\n"):
        line = ""
        for w in para.split(" "):
            t = (line + " " + w).strip()
            if tw(d, t, f) <= width:
                line = t
            else:
                out.append(line); line = w
        out.append(line)
    return out


def alpha_box(names, thr=8, pad=6):
    x0 = y0 = 10 ** 9; x1 = y1 = -1
    for n in names:
        a = np.asarray(load(n).split()[-1])
        ys, xs = np.nonzero(a > thr)
        x0, x1, y0, y1 = min(x0, xs.min()), max(x1, xs.max()), min(y0, ys.min()), max(y1, ys.max())
    im = load(names[0])
    return (max(0, int(x0) - pad), max(0, int(y0) - pad), min(im.width, int(x1) + pad + 1), min(im.height, int(y1) + pad + 1))


def dimh(d, xa, xb, y, text, f, fill=DIM, ext=None, bg=CARD):
    for ex, ey in (ext or []):
        d.line([(ex, ey), (ex, y + (6 if y > ey else -6))], fill=fill, width=1)
    d.line([(xa, y), (xb, y)], fill=fill, width=2)
    arrow_head(d, (xa, y), (xb, y), fill, 9); arrow_head(d, (xb, y), (xa, y), fill, 9)
    w = tw(d, text, f)
    tx = (xa + xb) / 2 - w / 2; ty = y + 5
    d.rounded_rectangle((tx - 4, ty - 1, tx + w + 4, ty + f.size + 5), 4, fill=bg)
    d.text((tx, ty), text, font=f, fill=fill)


def rows_table(d, x, y, w, rows, lh=24):
    for a, b, sty in rows:
        bad = sty.endswith("!"); good = sty.endswith("+")
        sty = sty.rstrip("!+")
        col = MUTED if sty == "sub" else INK
        fa = fSm if sty == "sub" else fN
        fb = fSm if sty == "sub" else (fB if sty == "" else fN)
        d.text((x, y), a, font=fa, fill=col)
        assert tw(d, a, fa) + tw(d, b, fb) + 10 <= w, (a, b)
        d.text((x + w, y), b, font=fb, fill=RED if bad else (GREEN if good else col), anchor="ra")
        y += lh
    return y


# ------------------------------------------------------------------------------------------------ numbers
NAME = {"P": "P – pôvodná (T3)", "B1": "B1 – squircle", "N1": "N1 – menší kamienok", "N2": "N2 – oblý valček",
        "N3": "N3 – vajíčko", "N4": "N4 – plný squircle"}
IDEA = {"P": "Pôvodná ruka podľa R02, schválená skôr. Plná a oblá, ale robot pôsobil široko.",
        "B1": "Tvoja posledná voľba. Moderná mäkká hrana, no spredu je ruka plochá ako doska.",
        "N1": "Pôvodný kamienok zmenšený na 80 %: ten istý charakter, oblý prierez, šev na obvode.",
        "N2": "Najoblejší prierez (takmer elipsa), rovnomerné telo a guľaté konce ako tabletka.",
        "N3": "Vajíčko ako R02 / R11: plný oblý vrch pri kĺbe, štíhlejší koniec so špičkou.",
        "N4": "Reč B1 (mäkký hranol, vrch ako oblúk okolo kĺbu), ale hrubšia a užšia."}
N = {}
for v in COLS:
    c = CH[v]
    rm = ROOM[v]
    fits = {o: FIT[v][o]["fits"] for o in ("M1", "M2b")}
    N[v] = dict(t=c["thickness_max"], w=c["width_max"], ratio=c["ratio_t_w"], width=c["robot_width_over_arms"],
                gap_rest=c["gap_rest"], gap_min=c["gap_min_-45_135"], gap_stop=c["gap_at_140.5"],
                shift=float(VA.params(v).get("XIN", 0.0)) + (VA.arm_dx(v) - VA.DX), room=rm["max_disc_r_wall1.2"], fits=fits)
    print(v, N[v])


def outer_point(v):
    rows, top, bot = VA.pebble_rows(v, 300, 400)
    P = VA.to_world(rows.reshape(-1, 3), v)
    i = int(np.argmax(P[:, 0]))
    return P[i]


# ------------------------------------------------------------------------------------------------ sheet
S = Image.new("RGB", (SW, 4200), BG)
d = ImageDraw.Draw(S)
title = "NOVA mini · ruky: plnšie, nie ploché a nie široké"
intro = ("Vľavo na porovnanie pôvodná ruka P a tvoja posledná voľba B1, vpravo štyri nové tvary N1 – N4. Všetky nové sú hrubšie "
         "ako B1 a užšie spredu dozadu – prierez je oblý, nie placka. Strana ruky pri trupe, uchytenie, náklon a pohyb ostávajú ako doteraz. "
         "Obrázky v jednom riadku sú v rovnakej mierke; kĺb ramena je zatiaľ dnešný (nový kĺb rieši ďalší list).\n"
         "Môj tip: N4 – je to B1, ktorá sa ti páčila, len plná; alebo N3 – najelegantnejšia, robot je s ňou najužší a v ruke je najviac miesta pre kĺb.")
d.text((M, 28), title, font=fT, fill=INK)
lines = wrap(d, intro, fS, SW - 2 * M)
d.multiline_text((M, 90), "\n".join(lines), font=fS, fill=MUTED, spacing=8)
y0 = 90 + len(lines) * 28 + 22
cw = (SW - 2 * M - (len(COLS) - 1) * GC) // len(COLS)
iw = cw - 20
nid = max(len(wrap(d, IDEA[v], fSm, cw - 28)) for v in COLS)
ycap = y0 + 12 + 34 + nid * 19 + 10
# row A: whole robot front
fc = cam("frontw")
bA = (fc.px((-84.0, 0, 0))[0], fc.px((0, 0, 93.0))[1], fc.px((84.0, 0, 0))[0], fc.px((0, 0, VA.S.BASE_H * 0 - 117.5))[1])
bA = tuple(int(round(t)) for t in bA)
sA = iw / (bA[2] - bA[0]); hA = (bA[3] - bA[1]) * sA
yA = ycap + 22
ydim = yA + hA + 14
# row B: left arm close-up from the front
ac = cam("afront")
bB = alpha_box([f"afront_{v}_v3" for v in COLS], thr=0, pad=0)
bB = (0, 0, ac.W, ac.H)
sB = iw / ac.W
hB = ac.H * sB
ycapB = ydim + 44
yB = ycapB + 22
# row C: R01-like view (crop torso + arms): bbox of the projected box x +-77, y +-42, z -84..10
rc = cam("r01")
_pc = np.array([rc.px((x, y, z)) for x in (-77, 77) for y in (-42, 42) for z in (-84, 10)])
bC = (int(_pc[:, 0].min()), int(_pc[:, 1].min()), int(_pc[:, 0].max()), int(_pc[:, 1].max()))
sC = iw / (bC[2] - bC[0]); hC = (bC[3] - bC[1]) * sC
ycapC = yB + hB + 12
yC = ycapC + 22
# row D: hero, left arm raised 90: bbox of the projected box around the raised arm + shoulder (x 30..80, y -66..18, z -40..6)
hc = cam("hero")
_ph = np.array([hc.px((x, y, z)) for x in (30, 80) for y in (-66, 18) for z in (-40, 6)])
bD = (int(_ph[:, 0].min()), int(_ph[:, 1].min()), int(_ph[:, 0].max()), int(_ph[:, 1].max()))
sD = iw / (bD[2] - bD[0]); hD = (bD[3] - bD[1]) * sD
ycapD = yC + hC + 12
yD = ycapD + 22
# row E: arm alone
bz = alpha_box([f"look_zvonka_{v}" for v in COLS] + [f"look_spredu_{v}" for v in COLS], thr=8, pad=3)
bzv = alpha_box([f"look_zvonka_{v}" for v in COLS], thr=8, pad=3)
bsp = alpha_box([f"look_spredu_{v}" for v in COLS], thr=8, pad=3)
bzh = alpha_box([f"look_zhora_{v}" for v in COLS], thr=8, pad=3)
bzv = (bzv[0], bz[1], bzv[2], bz[3]); bsp = (bsp[0], bz[1], bsp[2], bz[3])
gapE = 10
sE = (iw - 2 * gapE) / ((bzv[2] - bzv[0]) + (bsp[2] - bsp[0]) + (bzh[2] - bzh[0]))
hE = (bz[3] - bz[1]) * sE
ycapE = yD + hD + 12
yE = ycapE + 22
ytab = yE + hE + 28
NROWS = 9
yv = ytab + NROWS * 24 + 8
ycard = yv + 62

VERD = {"P": ("referencia", "pôsobila široko (robot 155 mm)", GREYV),
        "B1": ("referencia", "pôsobí ploché (hrúbka 16,1)", GREYV)}
b1 = N["B1"]
for v in COLS[2:]:
    n = N[v]
    VERD[v] = (f"hrubšia o {sk(n['t'] - b1['t'])}, užšia o {sk(b1['w'] - n['w'])} mm",
               f"robot {sk(n['width'])} mm (podstavec 146)", GREEN if n["width"] <= 149.0 else ORANGE)
fv1, fv2 = font(15, "SemiBold"), font(14, "Regular")
for a, b, _ in VERD.values():
    assert tw(d, a, fv1) <= iw - 16 and tw(d, b, fv2) <= iw - 16, (a, b)

for i, v in enumerate(COLS):
    n = N[v]
    x0 = M + i * (cw + GC)
    d.rounded_rectangle((x0, y0, x0 + cw, ycard), 12, fill=CARD, outline=EDGE, width=2)
    d.text((x0 + 14, y0 + 12), NAME[v], font=fH, fill=INK if v in ("P", "B1") else ACCENT)
    d.multiline_text((x0 + 14, y0 + 46), "\n".join(wrap(d, IDEA[v], fSm, cw - 28)), font=fSm, fill=MUTED, spacing=4)
    # A
    d.text((x0 + 14, ycap), "spredu", font=fCap, fill=MUTED)
    pA = Panel(load(f"frontw_{v}_v3"), fc, bA, sA, (x0 + 10, yA)); pA.paste(S)
    q = outer_point(v)
    pa, pb = pA.P((-q[0], q[1], q[2])), pA.P(tuple(q))
    dimh(d, pa[0], pb[0], ydim, f"šírka cez ruky {sk(n['width'])} mm", font(15, "SemiBold"),
         ext=[(pa[0], pa[1] + 4), (pb[0], pb[1] + 4)])
    # B
    d.text((x0 + 14, ycapB), "ľavá ruka spredu (detail)", font=fCap, fill=MUTED)
    pB = Panel(load(f"afront_{v}_v3"), ac, bB, sB, (x0 + 10, yB)); pB.paste(S)
    # C
    d.text((x0 + 14, ycapC), "šikmo spredu ako R01", font=fCap, fill=MUTED)
    pC = Panel(load(f"r01_{v}_v3"), rc, bC, sC, (x0 + 10, yC)); pC.im = feather(pC.im, 18); pC.paste(S)
    # D
    d.text((x0 + 14, ycapD), "ľavá ruka hore 90°", font=fCap, fill=MUTED)
    pD = Panel(load(f"hero_{v}_v3"), hc, bD, sD, (x0 + 10, yD)); pD.im = feather(pD.im, 18); pD.paste(S)
    # E
    d.text((x0 + 14, ycapE), "samotná ruka", font=fCap, fill=MUTED)
    xa = x0 + 10
    for nm, bx, lab in (("zvonka", bzv, "zvonka"), ("spredu", bsp, "spredu"), ("zhora", bzh, "zhora")):
        pv = Panel(load(f"look_{nm}_{v}"), None, bx, sE, (xa, yE)); pv.paste(S)
        d.text((xa + pv.w / 2, yE + pv.h + 3), lab, font=font(13, "Regular"), fill=MUTED, anchor="ma")
        xa += pv.w + gapE
    fit_txt = " / ".join("áno" if n["fits"][o] else "nie" for o in ("M1", "M2b"))
    rows = [("hrúbka × šírka", f"{sk(n['t'])} × {sk(n['w'])}", ""),
            ("  pomer hrúbka : šírka", sk(n["ratio"], 2), "sub"),
            ("šírka cez ruky", sk(n["width"]), "" if n["width"] <= 149 else "!"),
            ("medzera k trupu v pokoji", sk(n["gap_rest"], 2), ""),
            ("  najmenšia pri pohybe", sk(n["gap_min"], 2), "sub"),
            ("  pri doraze +140,5°", sk(n["gap_stop"], 2), "sub!" if n["gap_stop"] < 0.9 else "sub"),
            ("ruka posunutá von", "0" if abs(n["shift"]) < 1e-9 else sk(n["shift"], 2, True), ""),
            ("miesto pre kĺb (polomer)", sk(n["room"], 1), ""),
            ("  dnešný kĺb M1 / M2b", fit_txt, "sub")]
    assert len(rows) == NROWS
    rows_table(d, x0 + 14, ytab, cw - 28, rows)
    a, b, col = VERD[v]
    d.rounded_rectangle((x0 + 10, yv, x0 + 10 + iw, yv + 50), 8, fill=col)
    d.text((x0 + 18, yv + 6), a, font=fv1, fill=(255, 255, 255))
    d.text((x0 + 18, yv + 28), b, font=fv2, fill=(255, 255, 255))

foot = ("Rozmery v mm. Hrúbka = do strany (k trupu – von), šírka = spredu dozadu (najväčšie hodnoty). Medzera k trupu je prepočítaná "
        "rovnakou metódou ako pri B1: v pokoji a najmenšia pri pohybe −45° … +135°; pri skrytom doraze +140,5° treba aspoň 0,9 "
        "(P má len 0,86). Strana ruky pri trupe je pri všetkých nových ako pri B1, preto robot širne len o hrúbku navyše; N3 a N4 "
        "sú posunuté von o 0,1 / 0,18 mm, aby medzera v pokoji ostala 3,7.\n"
        "Miesto pre kĺb = najväčší kotúč okolo osi ramena, ktorý sa zmestí do ruky so stenou 1,2 (B1 má 14,0). Dnešné kĺby M1 a M2b "
        "potrebujú kotúč r 13 – do užších rúk sa nezmestia, preto sa robí kompaktný kĺb s ložiskom 6700ZZ (D15). "
        "Podstavec je široký 146 mm. Koncept na posúdenie tvaru, nie výkres.")
yf = ycard + 18
fl = []
for para in foot.split("\n"):
    fl += wrap(d, para, fSm, SW - 2 * M)
d.multiline_text((M, yf), "\n".join(fl), font=fSm, fill=MUTED, spacing=6)
yb = yf + len(fl) * 21 + 24
S = S.crop((0, 0, SW, yb))
S.save(OUTP, optimize=True)
print(OUTP, S.size)
