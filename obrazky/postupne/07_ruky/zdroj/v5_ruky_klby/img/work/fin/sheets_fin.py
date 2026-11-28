"""NOVA mini - R5 FINAL sheets (Slovak, diacritics): v5_ruky.png (6 arm shapes), v5_klby.png (K0 + 5 joints on B1),
v5_kombinacie.png (3 combinations shape + joint).  Renders from ./scene_fin.py (render_all.sh -> r/).
usage: /opt/venv/cad/bin/python -B sheets_fin.py <render_dir> <out_dir> [ruky|klby|komb ...]
Numbers: the shape agent's / joint agent's claims as confirmed by the two verification runs
(R5/overenie_ruky, R5/overenie_klby: out/overenie_summary.json); badges = their verdicts (see NUMS below)."""
import sys, os, json, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

sys.dont_write_bytecode = True
D = sys.argv[1] if len(sys.argv) > 1 else "r"
OUT = sys.argv[2] if len(sys.argv) > 2 else "/tmp/claude-0/gapwf/fin/R5/img/final"
WHICH = sys.argv[3:] or ["ruky", "klby", "komb"]
os.makedirs(OUT, exist_ok=True)

FD = "/usr/share/fonts/opentype/inter"


def font(size, w="Regular"):
    return ImageFont.truetype(os.path.join(FD, f"Inter-{w}.otf"), size)


BG = (243, 243, 241)
CARD = (251, 251, 249)
EDGE = (224, 223, 218)
INK = (22, 24, 28)
MUTED = (112, 114, 120)
ACC = (16, 150, 182)
GREEN, ORANGE, RED, GREY = (30, 138, 74), (212, 110, 14), (192, 46, 36), (128, 130, 136)


def sk(v, nd=1):
    return f"{v:.{nd}f}".replace(".", ",")


def tw(d, s, f):
    return d.textlength(s, font=f)


def rrect(d, box, r, fill=None, outline=None, width=1):
    d.rounded_rectangle(box, r, fill=fill, outline=outline, width=width)


def load(name):
    p = os.path.join(D, name)
    if not os.path.exists(p):
        print("MISSING", p)
        return None
    return Image.open(p).convert("RGBA")


def fade_bottom(im, px):
    a = np.array(im.split()[-1], dtype=np.float32)
    h = a.shape[0]
    if px > 0:
        ramp = np.clip((h - 1 - np.arange(h)) / px, 0, 1) ** 1.3
        a *= ramp[:, None]
    im = im.copy(); im.putalpha(Image.fromarray(a.astype(np.uint8)))
    return im


def fit_w(im, w):
    s = w / im.width
    return im.resize((int(round(w)), int(round(im.height * s))), Image.LANCZOS), s


def paste(sheet, im, x, y):
    sheet.alpha_composite(im, (int(round(x)), int(round(y))))


def badge(d, x, y, w, color, main, sub=None, fm=None, fs=None):
    fm = fm or font(19, "SemiBold"); fs = fs or font(16, "Regular")
    h = 40 if sub is None else 62
    rrect(d, (x, y, x + w, y + h), 10, fill=color)
    d.text((x + 14, y + 9), main, font=fm, fill=(255, 255, 255))
    if sub:
        d.text((x + 14, y + 36), sub, font=fs, fill=(255, 255, 255, 235))
    return h


def kv(d, x, y, w, k, v, fk=None, fv=None, col=INK):
    fk = fk or font(18, "Regular"); fv = fv or font(19, "SemiBold")
    d.text((x, y), k, font=fk, fill=MUTED)
    d.text((x + w - tw(d, v, fv), y - 1), v, font=fv, fill=col)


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


# ------------------------------------------------------------------------------------------------ numbers + verdicts
# arm shapes: thickness x fore-aft width (mm), robot width over the arms (mm) - shape claims, reproduced by the verifier
ARMS = ["P", "B1", "N1", "N2", "N3", "N4"]
ARM = {
    "P": dict(name="P – pôvodná", idea="plná a oblá, no robot pôsobí široko", t=23.02, w=33.56, rob=155.34,
              badge=(ORANGE, "ide, ale široká", "155 mm, pri doraze medzera len 0,86 mm"), new=False),
    "B1": dict(name="B1 – squircle", idea="tvoja voľba: moderná, no plochá", t=16.11, w=30.90, rob=143.61,
               badge=(GREEN, "dá sa vyrobiť", "plochá – pomer 0,52"), new=False),
    "N1": dict(name="N1 – menší kamienok", idea="pôvodný kamienok zmenšený na 80 %", t=18.4, w=26.9, rob=148.37,
               badge=(GREEN, "dá sa vyrobiť", "kĺb C2 sa zmestí"), new=True),
    "N2": dict(name="N2 – oblý valček", idea="najoblejší prierez, guľaté konce", t=18.4, w=24.4, rob=147.87,
               badge=(ORANGE, "s úpravou", "kĺb posunúť o 0,2, náboj orezať"), new=True),
    "N3": dict(name="N3 – vajíčko", idea="ako R02 / R11: plný vrch, štíhla špička", t=19.0, w=27.6, rob=146.83,
               badge=(GREEN, "dá sa vyrobiť", "z nových najviac miesta pre kĺb"), new=True),
    "N4": dict(name="N4 – plný squircle", idea="reč B1, ale hrubšia a užšia", t=18.6, w=27.2, rob=146.99,
               badge=(ORANGE, "s úpravou", "kĺb posunúť o 0,18 (overené)"), new=True),
}
JOINTS = ["K0", "J1", "J2", "J3", "J4", "J5"]
JNT = {
    "K0": dict(name="K0 – dnes", idea="tenký čierny krúžok Ø13 v medzere", vis="krúžok Ø13", rob=143.61,
               badge=(GREY, "dnešný stav", "na porovnanie"), new=False),
    "J1": dict(name="J1 – valec ako R08", idea="čierny valec, ruka o 3 mm ďalej", vis="valec Ø26,8",
               rob=149.61, badge=(RED, "takto nie", "kryt nesedí v ruke, robot 150 mm"), new=True),
    "J2": dict(name="J2 – disk zvonka", idea="lesklý čierny disk Ø18 v osi ruky", vis="disk Ø18", rob=143.61,
               badge=(ORANGE, "s úpravou", "doplniť osadenie pod disk"), new=True),
    "J3": dict(name="J3 – svetelný krúžok", idea="tyrkysový krúžok ako na ušiach", vis="krúžok Ø24,2", rob=143.61,
               badge=(RED, "takto nie", "doska a vodiče narážajú na pohon"), new=True),
    "J4": dict(name="J4 – čierny pánt", idea="čierny vrch ruky + golier Ø22 do trupu", vis="čierny vrch + golier",
               rob=143.61, badge=(ORANGE, "s úpravou", "predĺžiť golier, prekrytie na šve"), new=True),
    "J5": dict(name="J5 – skrytý kĺb", idea="biela zátka, ruka akoby visela", vis="nič čierne", rob=143.61,
               badge=(RED, "takto nie", "steny vložiek 0,4 mm"), new=True),
}
COMBO = [
    dict(arm="N3", jnt="J4", tip=True, name="Vajíčko + čierny pánt", code="N3 + J4",
         idea="Najbližšie k R01: oblá ruka visí z čierneho kĺbu.",
         nums=[("ruka (hrúbka × šírka)", "19,0 × 27,6 mm"), ("šírka robota", "146,8 mm")],
         badge=(ORANGE, "dá sa, s 2 úpravami", "golier predĺžiť k stene ruky · šev s prekrytím")),
    dict(arm="N4", jnt="J2", tip=False, name="Plný squircle + disk", code="N4 + J2",
         idea="Reč B1, ale plná; lesklý disk ladí s rámom displeja.",
         nums=[("ruka (hrúbka × šírka)", "18,6 × 27,2 mm"), ("šírka robota", "147,0 mm")],
         badge=(ORANGE, "dá sa, s 2 úpravami", "kĺb posunúť o 0,18 · osadenie pod disk")),
    dict(arm="N1", jnt="J4+J2", tip=False, name="Kamienok + pánt + disk", code="N1 + J4 + J2",
         idea="Pôvodný charakter, najviac „techniky“ na pohľad.",
         nums=[("ruka (hrúbka × šírka)", "18,4 × 26,9 mm"), ("šírka robota", "148,4 mm")],
         badge=(ORANGE, "dá sa, s 3 úpravami", "golier · šev s prekrytím · osadenie disku")),
]


def header(d, W, M, title, sub):
    d.text((M, 30), title, font=font(48, "Bold"), fill=INK)
    d.text((M, 96), sub, font=font(22, "Regular"), fill=MUTED)
    return 146


def row_caption(d, x, y, text, W):
    f = font(20, "SemiBold")
    d.text((x, y), text, font=f, fill=INK)
    return 34


def fit_font(d, s, w, size, weight):
    while size > 12 and tw(d, s, font(size, weight)) > w:
        size -= 1
    return font(size, weight)


def col_head(d, x, y, cw, name, idea, new):
    d.text((x + 16, y + 14), name, font=fit_font(d, name, cw - 32, 28, "SemiBold"), fill=ACC if new else INK)
    d.text((x + 16, y + 54), idea, font=fit_font(d, idea, cw - 32, 18, "Regular"), fill=MUTED)
    return 92


def tile(im, bg_top=(240, 240, 238), bg_bot=(229, 229, 227), r=14):
    """render with a shadow-catcher floor composited on a soft studio gradient, rounded corners (a photo tile)"""
    W_, H_ = im.size
    g = np.linspace(0, 1, H_)[:, None, None]
    arr = (np.array(bg_top, float) * (1 - g) + np.array(bg_bot, float) * g) * np.ones((1, W_, 1))
    bg = Image.fromarray(arr.astype(np.uint8), "RGB").convert("RGBA")
    bg.alpha_composite(im)
    mask = Image.new("L", (W_, H_), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, W_ - 1, H_ - 1), r, fill=255)
    bg.putalpha(mask)
    return bg


# ------------------------------------------------------------------------------------------------ sheet 1: arms
def sheet_ruky():
    W, M, G = 2400, 40, 14
    cw = (W - 2 * M - 5 * G) / 6
    # pre-load + measure
    fup = {a: load(f"fup_{a}_K0.png") for a in ARMS}
    hup = {a: load(f"hup_{a}_K0.png") for a in ARMS}
    lk = {(v, a): load(f"look_{v}_{a}.png") for v in ("zvonka", "spredu", "zhora") for a in ARMS}
    # row heights
    f0 = fit_w(fup["P"], cw)[0]
    h1 = f0.height
    h2 = fit_w(hup["P"], cw)[0].height
    # arm-alone row: same scale for all arms: zvonka + spredu side by side, zhora below
    ppm = 12.0
    bb = {}
    for k, im in lk.items():
        a = np.array(im.split()[-1]) > 8
        ys, xs = np.where(a)
        bb[k] = (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1)
    y0 = min(bb[("zvonka", a)][1] for a in ARMS + []) if True else 0
    y0 = min(min(bb[(v, a)][1] for a in ARMS) for v in ("zvonka", "spredu"))
    y1 = max(max(bb[(v, a)][3] for a in ARMS) for v in ("zvonka", "spredu"))
    wmax = max(bb[("zvonka", a)][2] - bb[("zvonka", a)][0] + bb[("spredu", a)][2] - bb[("spredu", a)][0] for a in ARMS)
    gap_mm = 4.0
    s_arm = min((cw - 40) / (wmax + gap_mm * ppm), 0.47)
    h3a = (y1 - y0) * s_arm
    zy0 = min(bb[("zhora", a)][1] for a in ARMS); zy1 = max(bb[("zhora", a)][3] for a in ARMS)
    h3b = (zy1 - zy0) * s_arm
    H = int(146 + 92 + 34 + h1 + 20 + 34 + h2 + 20 + 34 + h3a + 34 + h3b + 30 + 150 + 70)
    sheet = Image.new("RGBA", (W, H), BG + (255,))
    d = ImageDraw.Draw(sheet)
    y = header(d, W, M, "NOVA mini · ruky: plnšie, nie ploché, nie široké",
               "Šesť tvarov ruky vedľa seba – vľavo pôvodná P a tvoja B1, vpravo 4 nové oblé. "
               "V každom riadku rovnaká mierka; kĺb ramena je zatiaľ dnešný.")
    top = y
    # cards
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        rrect(d, (x, top, x + cw, H - 70), 14, fill=CARD, outline=EDGE)
        col_head(d, x, top, cw, ARM[a]["name"], ARM[a]["idea"], ARM[a]["new"])
    y = top + 92
    d.text((M + 16, y + 2), "spredu", font=font(17, "Medium"), fill=MUTED)
    y += 30
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        im, s = fit_w(fade_bottom(fup[a], 70), cw - 2)
        paste(sheet, im, x + 1, y)
    # base width marks (146 mm) under row 1? keep clean: robot width shown in numbers
    y += h1 + 14
    d.text((M + 16, y + 2), "šikmo spredu · ľavá ruka hore 90°", font=font(17, "Medium"), fill=MUTED)
    y += 30
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        im, s = fit_w(fade_bottom(hup[a], 60), cw - 2)
        paste(sheet, im, x + 1, y)
    y += h2 + 14
    d.text((M + 16, y + 2), "samotná ruka · zboku a spredu", font=font(17, "Medium"), fill=MUTED)
    y += 34
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        bz, bs = bb[("zvonka", a)], bb[("spredu", a)]
        wz, ws = (bz[2] - bz[0]) * s_arm, (bs[2] - bs[0]) * s_arm
        tot = wz + ws + gap_mm * ppm * s_arm
        xa = x + (cw - tot) / 2
        for v, b, xx in (("zvonka", bz, xa), ("spredu", bs, xa + wz + gap_mm * ppm * s_arm)):
            im = lk[(v, a)].crop((b[0], y0, b[2], y1))
            im = im.resize((int(round(im.width * s_arm)), int(round(im.height * s_arm))), Image.LANCZOS)
            paste(sheet, im, xx, y)
    y += h3a + 6
    d.text((M + 16, y + 2), "zhora – prierez", font=font(17, "Medium"), fill=MUTED)
    y += 28
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        b = bb[("zhora", a)]
        im = lk[("zhora", a)].crop((b[0], zy0, b[2], zy1))
        im = im.resize((int(round(im.width * s_arm)), int(round(im.height * s_arm))), Image.LANCZOS)
        paste(sheet, im, x + (cw - im.width) / 2, y)
        # thickness / width ticks (to scale): text only, short
    y += h3b + 22
    for i, a in enumerate(ARMS):
        x = M + i * (cw + G)
        r = ARM[a]
        kv(d, x + 16, y, cw - 32, "hrúbka × šírka", f"{sk(r['t'])} × {sk(r['w'])} mm")
        kv(d, x + 16, y + 30, cw - 32, "šírka robota", f"{sk(r['rob'])} mm",
           col=RED if r["rob"] > 150 else INK)
        c, m_, s_ = r["badge"]
        badge(d, x + 12, y + 66, cw - 24, c, m_, s_)
    d.text((M, H - 56), "Mierka v riadku rovnaká. Hrúbka = do strany, šírka = spredu dozadu. Podstavec má 146 mm. "
           "Farba = nezávislá kontrola (tvar, medzera k trupu pri pohybe ≥ 1,0, kompaktný kĺb C2 v ruke).",
           font=font(17, "Regular"), fill=MUTED)
    out = os.path.join(OUT, "v5_ruky.png")
    sheet.convert("RGB").save(out, optimize=True)
    print("wrote", out, sheet.size)


# ------------------------------------------------------------------------------------------------ sheet 2: joints
def sheet_klby():
    W, M, G = 2400, 40, 14
    cw = (W - 2 * M - 5 * G) / 6
    rows = [("kfront", "spredu – detail ramena", 1.0), ("kp34", "šikmo spredu – ruka visí", 1.0),
            ("kp34r", "šikmo spredu – ruka hore 90°", 1.0), ("r01", "celý robot", 0.72)]
    ims = {(r, j): load(f"{r}_B1_{j}.png") for r, _, _ in rows for j in JOINTS}
    INS = 10                                 # every render is a photo tile inset in the card (no hard cut edges)
    hs = {r: fit_w(ims[(r, "K0")], (cw - 2 * INS) * sc)[0].height for r, _, sc in rows}
    H = int(146 + 92 + sum(hs[r] + 44 for r, _, _ in rows) + 140 + 80)
    sheet = Image.new("RGBA", (W, H), BG + (255,))
    d = ImageDraw.Draw(sheet)
    top = header(d, W, M, "NOVA mini · kĺb ramena: 5 nových nápadov",
                 "Všetky na ruke B1, aby bolo vidieť len kĺb. K0 = dnešný stav. Rovnaká kamera v každom riadku.")
    for i, j in enumerate(JOINTS):
        x = M + i * (cw + G)
        rrect(d, (x, top, x + cw, H - 70), 14, fill=CARD, outline=EDGE)
        col_head(d, x, top, cw, JNT[j]["name"], JNT[j]["idea"], JNT[j]["new"])
    y = top + 92
    for r, cap, sc in rows:
        d.text((M + 16, y + 2), cap, font=font(17, "Medium"), fill=MUTED)
        y += 30
        for i, j in enumerate(JOINTS):
            x = M + i * (cw + G)
            im = ims[(r, j)]
            if im is None:
                continue
            im, s = fit_w(im, (cw - 2 * INS) * sc)
            im = tile(im, r=12)
            paste(sheet, im, x + INS + ((cw - 2 * INS) - im.width) / 2, y)
        y += hs[r] + 14
    y += 4
    for i, j in enumerate(JOINTS):
        x = M + i * (cw + G)
        r = JNT[j]
        kv(d, x + 16, y, cw - 32, "na pohľad", r["vis"])
        kv(d, x + 16, y + 30, cw - 32, "šírka robota", f"{sk(r['rob'])} mm", col=RED if r["rob"] > 146 else INK)
        c, m_, s_ = r["badge"]
        badge(d, x + 12, y + 66, cw - 24, c, m_, s_)
    d.text((M, H - 56), "Farba = nezávislá kontrola: oranžová = dá sa vyrobiť s malou úpravou, červená = takto sa "
           "vyrobiť nedá. Pri J2–J5 ostáva medzera ruka–trup ako dnes (3,7 mm v pokoji), robot sa nerozšíri.",
           font=font(17, "Regular"), fill=MUTED)
    out = os.path.join(OUT, "v5_klby.png")
    sheet.convert("RGB").save(out, optimize=True)
    print("wrote", out, sheet.size)


# ------------------------------------------------------------------------------------------------ sheet 3: combos
def sheet_komb():
    W, M, G = 2400, 40, 24
    cw = (W - 2 * M - 2 * G) / 3
    heroes = [load(f"r01big_{c['arm']}_{c['jnt']}.png") for c in COMBO]
    fronts = [load(f"front_{c['arm']}_{c['jnt']}.png") for c in COMBO]
    camh = Cam(os.path.join(D, "r01big_cam.json"))
    HI = 14                                  # hero tile inset inside the card
    hero_h = fit_w(heroes[0], cw - 2 * HI)[0].height
    sub_h = 400
    H = int(146 + 110 + hero_h + 6 + 30 + sub_h + 24 + 178 + 70)
    sheet = Image.new("RGBA", (W, H), BG + (255,))
    d = ImageDraw.Draw(sheet)
    top = header(d, W, M, "NOVA mini · 3 kombinácie na výber (tvar + kĺb)",
                 "Vybral som ich podľa vzhľadu R01 a len z tých, ktoré sa dajú vyrobiť. Rovnaká kamera ako R01, ruky visia.")
    for i, c in enumerate(COMBO):
        x = M + i * (cw + G)
        rrect(d, (x, top, x + cw, H - 70), 16, fill=CARD, outline=(ACC if c["tip"] else EDGE), width=(3 if c["tip"] else 1))
        d.text((x + 20, top + 16), c["name"], font=font(34, "SemiBold"), fill=ACC)
        d.text((x + 20, top + 64), c["code"] + "  ·  " + c["idea"], font=font(19, "Regular"), fill=MUTED)
        if c["tip"]:
            t = "môj tip"
            f = font(19, "SemiBold")
            wb = tw(d, t, f) + 28
            rrect(d, (x + cw - wb - 18, top + 20, x + cw - 18, top + 52), 16, fill=ACC)
            d.text((x + cw - wb - 18 + 14, top + 25), t, font=f, fill=(255, 255, 255))
        y = top + 110
        hero, s = fit_w(heroes[i], cw - 2 * HI)
        paste(sheet, tile(hero, r=12), x + HI, y)
        y2 = y + hero_h + 6
        # small front view (whole robot) + shoulder detail cropped from the hero render (left shoulder)
        fr = fronts[i]
        a = np.array(fr.split()[-1]) > 8
        ys_, xs_ = np.where(a)
        fr = fr.crop((xs_.min() - 6, ys_.min() - 6, xs_.max() + 6, ys_.max() + 6))
        fw = sub_h * fr.width / fr.height
        frs = fr.resize((int(fw), sub_h), Image.LANCZOS)
        fx = x + 30
        paste(sheet, frs, fx, y2 + 30)
        d.text((fx, y2 + 2), "spredu", font=font(17, "Medium"), fill=MUTED)
        # detail: around the left shoulder in the hero image
        u, v = camh.px((58.0, 0.0, -24.0))
        hw, hh = 180, 190
        box = (int(u - hw), int(v - hh), int(u + hw), int(v + hh))
        det = heroes[i].crop(box)
        dw = cw - (fx - x) - frs.width - 60
        det = det.resize((int(dw), int(dw * det.height / det.width)), Image.LANCZOS)
        if det.height > sub_h:
            det = det.crop((0, (det.height - sub_h) // 2, det.width, (det.height - sub_h) // 2 + sub_h))
        dx_ = fx + frs.width + 30
        bgc = Image.new("RGBA", det.size, (236, 236, 233, 255)); bgc.alpha_composite(det)
        mask = Image.new("L", det.size, 0); ImageDraw.Draw(mask).rounded_rectangle((0, 0, det.width - 1, det.height - 1), 14, fill=255)
        bgc.putalpha(mask)
        paste(sheet, bgc, dx_, y2 + 30)
        d.text((dx_, y2 + 2), "detail ľavého ramena", font=font(17, "Medium"), fill=MUTED)
        y3 = y2 + 30 + sub_h + 24
        for k, (kk, vv) in enumerate(c["nums"]):
            kv(d, x + 20, y3 + 32 * k, cw - 40, kk, vv, fk=font(20, "Regular"), fv=font(21, "SemiBold"))
        cc, m_, s_ = c["badge"]
        badge(d, x + 16, y3 + 76, cw - 32, cc, m_, s_, fm=font(21, "SemiBold"), fs=font(18, "Regular"))
    d.text((M, H - 56), "Oranžová = dá sa vyrobiť, ale konštrukcia potrebuje drobné doplnenie (popis v odznaku). "
           "Kĺby J1, J3, J5 som sem nezaradil (neprešli kontrolou), tvar P robí robota širokým a B1 je plochá.",
           font=font(17, "Regular"), fill=MUTED)
    out = os.path.join(OUT, "v5_kombinacie.png")
    sheet.convert("RGB").save(out, optimize=True)
    print("wrote", out, sheet.size)


if "ruky" in WHICH:
    sheet_ruky()
if "klby" in WHICH:
    sheet_klby()
if "komb" in WHICH:
    sheet_komb()
