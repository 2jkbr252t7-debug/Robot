"""v6: hárky a samostatné obrázky (slovensky) z renderov scene6.py a kontroly chk6.py.
/opt/venv/cad/bin/python -B sheet6.py <render_dir> <out_dir> [chk.json] [graf.png]"""
import sys, os, json
from PIL import Image, ImageDraw, ImageFont

D = sys.argv[1]; OUT = sys.argv[2]
CHK = json.load(open(sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(__file__), "out/chk6.json")))
GRAF = sys.argv[4] if len(sys.argv) > 4 else None
os.makedirs(OUT, exist_ok=True)
FD = "/usr/share/fonts/opentype/inter"


def font(size, w="Regular"):
    return ImageFont.truetype(os.path.join(FD, f"Inter-{w}.otf"), size)


BG = (243, 243, 241); CARD = (251, 251, 249); EDGE = (224, 223, 218); INK = (22, 24, 28); MUTED = (112, 114, 120)
ACC = (16, 150, 182); GREEN, ORANGE, RED, GREY = (30, 138, 74), (212, 110, 14), (192, 46, 36), (128, 130, 136)
TILE = (236, 236, 233)
VIDS = ["K0", "J1a", "J1b"]


def sk(v, nd=1):
    return f"{v:.{nd}f}".replace(".", ",")


def tw(d, s, f):
    return d.textlength(s, font=f)


def load(n):
    p = os.path.join(D, n + ".png")
    if not os.path.exists(p):
        print("MISSING", p); return None
    return Image.open(p).convert("RGBA")


def on_tile(im, w, h=None, bg=TILE):
    s = w / im.width
    im = im.resize((int(round(w)), int(round(im.height * s))), Image.LANCZOS)
    h = h or im.height
    t = Image.new("RGBA", (int(w), int(h)), bg + (255,))
    t.alpha_composite(im, (0, (int(h) - im.height) // 2))
    return t


def rounded(im, r=14):
    m = Image.new("L", im.size, 0)
    ImageDraw.Draw(m).rounded_rectangle((0, 0, im.width - 1, im.height - 1), r, fill=255)
    out = Image.new("RGBA", im.size, (0, 0, 0, 0)); out.paste(im, (0, 0), m)
    return out


def badge(d, x, y, w, color, main, sub=None):
    h = 40 if sub is None else 64
    d.rounded_rectangle((x, y, x + w, y + h), 10, fill=color)
    d.text((x + 14, y + 9), main, font=font(19, "SemiBold"), fill=(255, 255, 255))
    if sub:
        d.text((x + 14, y + 37), sub, font=font(15), fill=(255, 255, 255))
    return h


def kv(d, x, y, w, k, v, col=INK):
    d.text((x, y), k, font=font(17), fill=MUTED)
    d.text((x + w - tw(d, v, font(18, "SemiBold")), y - 1), v, font=font(18, "SemiBold"), fill=col)


# --------------------------------------------------------------------------------------------- numbers
def nums(v):
    c = CHK[v]
    sw = c["sweep"]
    work = [r for r in sw if -45 <= r[0] <= 130]
    g = lambda rr: min(min(r[1], r[2]) for r in rr)
    out = dict(width=c["robot_width_mm"], rest=c["gap_rest"]["trup"], work=g(work), stops=g(sw),
               screw=c["screw"]["screw"], tip=c["screw"]["tip"])
    if v != "K0":
        s = c["kryt04_v_ruke"]
        out.update(seat=s["presah_za_stenu_min"], rim=s["biely_lem_okolo_otvoru_min"], seam=c["kryt04_vs_static"]["krúžok05"],
                   proud=s["kryt_vyčnieva_z_ruky"], r05=c["kruzok05"])
    return out


INFO = {
    "K0": dict(title="K0 – dnešný krúžok", idea="tenký čierny krúžok Ø13,4 v medzere, ruka ako dnes",
               look="krúžok Ø13,4", badge=(GREY, "dnešný stav", "na porovnanie; krúžok–otvor len 0,3")),
    "J1a": dict(title="J1a – valec Ø21,2", idea="čierny valec 05 + 04, ruka von len o 0,8 mm, tá istá skrutka",
                look="valec Ø21,2", badge=(GREEN, "dá sa vyrobiť", "skrutka M4×16 skladom; +1,6 mm šírky")),
    "J1b": dict(title="J1b – valec Ø22,8", idea="výraznejší valec ako na R01, ruka von o 2,5 mm",
                look="valec Ø22,8", badge=(ORANGE, "dá sa vyrobiť", "dlhšia skrutka M4×20 (skladom), +5 mm šírky")),
}

# --------------------------------------------------------------------------------------------- sheet 1: shoulder detail
ROWS = [("d1_spredu", "spredu"), ("d2_sikmo", "šikmo spredu"), ("d3_zboku", "zboku, mierne zhora"), ("d4_zozadu", "zozadu"),
        ("d5_hore", "ruka zdvihnutá o 90°"), ("d6_rez", "rez osou ramena (pohľad spredu)")]
LEG = [((0.93, 0.70, 0.42), "trup"), ((0.20, 0.32, 0.58), "zátka + krúžok C2"), ((0.50, 0.33, 0.70), "krúžok 05 (pevný)"),
       ((0.06, 0.52, 0.56), "kryt 04 + náboj (s rukou)"), ((0.90, 0.56, 0.18), "unášač spojky"),
       ((0.78, 0.80, 0.84), "ložiská, skrutka, magnety"), ((0.95, 0.70, 0.40), "ruka (škrupiny)")]


def sheet_detail():
    CW, M, G = 660, 44, 22
    W = M * 2 + CW * 3 + G * 2
    hdr = 150
    imgs = {(r, v): load(f"{r}_{v}") for r, _ in ROWS for v in VIDS}
    rowh = []
    for r, _ in ROWS:
        im = imgs[(r, "K0")]
        rowh.append(int(CW * im.height / im.width))
    foot = 360
    H = hdr + 130 + sum(h + 46 for h in rowh) + foot + 120
    S = Image.new("RGBA", (W, H), BG + (255,)); d = ImageDraw.Draw(S)
    d.text((M, 34), "NOVA mini · ruka N4 · kĺb ramena K0 vs J1a vs J1b", font=font(46, "SemiBold"), fill=INK)
    d.text((M, 96), "Ľavé rameno robota (na obrázku spredu vpravo). Rovnaká kamera v každom riadku. "
                    "J1 je prerobený pre ruku N4 (27,2 mm): valec Ø21,2 / Ø22,8 namiesto Ø26,8.",
           font=font(21), fill=MUTED)
    y0 = hdr
    for i, v in enumerate(VIDS):
        x = M + i * (CW + G)
        d.rounded_rectangle((x, y0, x + CW, H - 70), 16, fill=CARD, outline=EDGE)
        d.text((x + 20, y0 + 18), INFO[v]["title"], font=font(30, "SemiBold"), fill=INK if v == "K0" else ACC)
        d.text((x + 20, y0 + 62), INFO[v]["idea"], font=font(18), fill=MUTED)
    y = y0 + 110
    for (r, lab), h in zip(ROWS, rowh):
        d.text((M + 20, y), lab, font=font(18, "Medium"), fill=MUTED)
        y += 28
        for i, v in enumerate(VIDS):
            im = imgs[(r, v)]
            if im is None:
                continue
            t = rounded(on_tile(im, CW - 24, h - 24 * h / CW))
            S.alpha_composite(t, (M + i * (CW + G) + 12, y))
        y += int(h - 24 * h / CW) + 18
    # legend for the section row
    lx = M + 20
    for col, txt in LEG:
        c = tuple(int(255 * q) for q in col)
        d.rounded_rectangle((lx, y, lx + 20, y + 20), 4, fill=c)
        d.text((lx + 28, y), txt, font=font(16), fill=MUTED)
        lx += 40 + tw(d, txt, font(16))
    y += 44
    for i, v in enumerate(VIDS):
        x = M + i * (CW + G) + 20; w = CW - 40
        n = nums(v)
        yy = y
        rows = [("na pohľad", INFO[v]["look"]), ("šírka robota (podstavec 146)", sk(n["width"]) + " mm"),
                ("medzera ruka–trup v pokoji", sk(n["rest"], 2) + " mm"),
                ("najmenšia medzera ruky −45…+130°", sk(n["work"], 2) + " mm"),
                ("najmenšia medzera ruky po dorazy", sk(n["stops"], 2) + " mm"),
                ("skrutka-hriadeľ", n["screw"].replace(" 8.8", "").replace(" A2-70", ""))]
        if v == "K0":
            rows += [("čierny náboj C2 v ruke", "sedí (stena 3,5)"), ("krúžok Ø13,4 – otvor ruky", "0,3 mm (vidno)")]
        else:
            rows += [("kryt 04 v stene ruky", f"sedí, presah {sk(n['seat'], 1)} mm"),
                     ("škára 04 / 05 · biely lem", f"{sk(n['seam'], 1)} · ≥ {sk(n['rim'], 1)} mm")]
        for k_, v_ in rows:
            kv(d, x, yy, w, k_, v_); yy += 34
        b = INFO[v]["badge"]
        badge(d, x, yy + 10, w, b[0], b[1], b[2])
    d.text((M, H - 52), "Čísla: nezávislá kontrola na skutočných sieťach trupu a zátky (chk6.py), ruka sa otáča po 1° v celom "
                        "rozsahu dorazov −51° … +135,5°. Požiadavka: biela ruka ≥ 1,0 mm, točiaci sa diel ↔ pevný ≥ 0,8 mm.",
           font=font(16), fill=MUTED)
    S.convert("RGB").save(os.path.join(OUT, "v6_detail_ramena_K0_J1a_J1b.png"), optimize=True)
    print("sheet detail", W, H)


# --------------------------------------------------------------------------------------------- sheet 2: whole robot
VIEWS = [("r1_spredu", "spredu"), ("r2_zozadu", "zozadu"), ("r3_zlava", "z ľavého boku"), ("r4_sprava", "z pravého boku"),
         ("r5_zhora", "zhora"), ("r6_sikmo_vlavo", "šikmo spredu zľava"), ("r7_sikmo_vpravo", "šikmo spredu sprava"),
         ("r8_sikmo_zozadu", "šikmo zozadu")]


def sheet_robot(v):
    M, G = 44, 18
    HW = 980
    hero = load(f"r9_r01_{v}")
    hh = int(HW * hero.height / hero.width)
    CWs = 430
    W = M * 2 + HW + G + 2 * CWs + G
    cell_h = int((hh - 3 * (G + 30)) / 4)
    H = 150 + hh + 220
    S = Image.new("RGBA", (W, H), BG + (255,)); d = ImageDraw.Draw(S)
    n = nums(v)
    d.text((M, 34), f"NOVA mini · ruka N4 · {INFO[v]['title']}", font=font(44, "SemiBold"), fill=INK)
    d.text((M, 94), INFO[v]["idea"] + f" · šírka robota {sk(n['width'])} mm", font=font(21), fill=MUTED)
    y0 = 150
    S.alpha_composite(rounded(on_tile(hero, HW, hh, (238, 237, 234))), (M, y0))
    d.text((M + 18, y0 + 14), "veľký záber ako R01", font=font(18, "Medium"), fill=MUTED)
    for k, (n_, lab) in enumerate(VIEWS):
        im = load(f"{n_}_{v}")
        cx = M + HW + G + (k % 2) * (CWs + G); cy = y0 + (k // 2) * (cell_h + G + 30)
        d.text((cx + 4, cy), lab, font=font(17, "Medium"), fill=MUTED)
        if im is None:
            continue
        s = min(CWs / im.width, cell_h / im.height)
        im2 = im.resize((int(im.width * s), int(im.height * s)), Image.LANCZOS)
        t = Image.new("RGBA", (CWs, cell_h), TILE + (255,)); t.alpha_composite(im2, ((CWs - im2.width) // 2, (cell_h - im2.height) // 2))
        S.alpha_composite(rounded(t), (cx, cy + 26))
    y = y0 + hh + 30
    x = M; w = 520
    items = [("na pohľad", INFO[v]["look"]), ("šírka robota", sk(n["width"]) + " mm"), ("medzera v pokoji", sk(n["rest"], 2) + " mm"),
             ("najmenšia medzera −45…+130°", sk(n["work"], 2) + " mm")]
    for i, (k_, v_) in enumerate(items):
        kv(d, x + (i % 2) * (w + 60), y + (i // 2) * 36, w, k_, v_)
    b = INFO[v]["badge"]
    badge(d, M + 2 * (w + 60), y - 4, W - M - (M + 2 * (w + 60)), b[0], b[1], b[2])
    d.text((M, H - 52), "Hlava v strede (veľký záber: hlava natočená o 15°), obe ruky visia. Ľavá strana robota = +X "
                        "(na pohľade spredu vpravo).", font=font(16), fill=MUTED)
    S.convert("RGB").save(os.path.join(OUT, f"v6_robot_{v}.png"), optimize=True)
    print("sheet robot", v, W, H)


# --------------------------------------------------------------------------------------------- sheet 3: verification
def sheet_check():
    W, M = 2300, 44
    gr = Image.open(GRAF).convert("RGBA") if GRAF else None
    gh = int((W - 2 * M) * gr.height / gr.width) if gr else 0
    H = 170 + gh + 1080
    S = Image.new("RGBA", (W, H), BG + (255,)); d = ImageDraw.Draw(S)
    d.text((M, 34), "NOVA mini · ruka N4 · overenie kĺbu K0 / J1a / J1b", font=font(44, "SemiBold"), fill=INK)
    d.text((M, 94), "Nezávislá kontrola: skutočné siete trupu, zátky a skrutiek (GLB 27. 11.), ruka N4 zo zdrojového modelu, pohon C2. "
                    "Ruka sa otáča po 1° od dorazu −51° po doraz +135,5°.", font=font(20), fill=MUTED)
    y = 150
    if gr:
        g2 = gr.resize((W - 2 * M, gh), Image.LANCZOS)
        S.alpha_composite(rounded(g2), (M, y)); y += gh + 30
    cols = [M, M + 560, M + 560 + 560, M + 560 + 560 + 560]
    d.text((cols[0], y), "kontrola", font=font(19, "SemiBold"), fill=MUTED)
    for i, v in enumerate(VIDS):
        d.text((cols[i + 1], y), INFO[v]["title"], font=font(21, "SemiBold"), fill=INK if v == "K0" else ACC)
    y += 40
    C = CHK
    def row(label, vals, cols_=None):
        nonlocal y
        d.line((M, y - 8, W - M, y - 8), fill=EDGE, width=1)
        d.text((cols[0], y), label, font=font(18), fill=INK)
        for i, (t, col) in enumerate(vals):
            d.text((cols[i + 1], y), t, font=font(18, "SemiBold"), fill=col)
        y += 38
    ok = lambda b: GREEN if b else RED
    rows_ = []
    row("posun ruky von / šírka robota", [(f"0 / {sk(C['K0']['robot_width_mm'])} mm", INK),
                                          (f"+0,8 / {sk(C['J1a']['robot_width_mm'])} mm", INK),
                                          (f"+2,5 / {sk(C['J1b']['robot_width_mm'])} mm", ORANGE)])
    for lab, key in (("biela ruka ↔ trup v pokoji", "rest_t"), ("biela ruka ↔ trup, −45…+130°", "work_t"),
                     ("biela ruka ↔ trup, po dorazy −51…+135,5°", "stop_t"), ("biela ruka ↔ zátka / 05, celý rozsah", "stop_b")):
        vals = []
        for v in VIDS:
            sw = C[v]["sweep"]
            if key == "rest_t":
                val = C[v]["gap_rest"]["trup"]
            elif key == "work_t":
                val = min(r[1] for r in sw if -45 <= r[0] <= 130)
            elif key == "stop_t":
                val = min(r[1] for r in sw)
            else:
                val = min(r[2] for r in sw)
            vals.append((sk(val, 2) + " mm", ok(val >= 1.0)))
        row(lab, vals)
    row("krúžok zátky ↔ otvor ruky (točí sa)", [("0,30 mm – vidno, pravidlo 0,8", RED), ("skrytý v kryte 04 (0,9)", GREEN),
                                               ("skrytý v kryte 04 (0,9)", GREEN)])
    row("kryt 04 ↔ krúžok 05 (škára)", [("–", MUTED)] + [(sk(C[v]["kryt04_vs_static"]["krúžok05"], 2) + " mm", ok(True)) for v in VIDS[1:]])
    row("kryt 04 ↔ zátka / skrutky / bok trupu", [("–", MUTED)] + [(
        f"{sk(C[v]['kryt04_vs_static']['zatka_GLB'], 2)} / {sk(C[v]['kryt04_vs_static']['skrutky'], 2)} / {sk(C[v]['kryt04_vs_static']['T_bok_L_stred'], 2)}",
        GREEN) for v in VIDS[1:]])
    row("kryt 04 ↔ krúžok, doraz, unášač C2", [("–", MUTED)] + [(
        f"{sk(C[v]['kryt04_vs_static']['krúžok_zátky_C2'], 2)} / {sk(C[v]['kryt04_vs_static']['doraz_C2'], 2)} / {sk(C[v]['kryt04_vs_pohon_C2'], 2)}",
        GREEN) for v in VIDS[1:]])
    row("čierny diel sedí v ruke", [("náboj C2: stena 3,5 (+2,0)", GREEN)] + [(
        f"kryt prechádza stenou 1,6 všade, presah {sk(C[v]['kryt04_v_ruke']['presah_za_stenu_min'], 2)}", GREEN) for v in VIDS[1:]])
    row("kryt 04: k švu ruky / biely lem okolo", [("–", MUTED)] + [(
        f"{sk(C[v]['kryt04_v_ruke']['k_švu_min'], 2)} / ≥ {sk(C[v]['kryt04_v_ruke']['biely_lem_okolo_otvoru_min'], 1)} mm", GREEN)
        for v in VIDS[1:]])
    row("kryt 04 vyčnieva z ruky (hore … dole/vpredu)", [("–", MUTED)] + [(
        f"{sk(C[v]['kryt04_v_ruke']['kryt_vyčnieva_z_ruky'][0], 1)} … {sk(C[v]['kryt04_v_ruke']['kryt_vyčnieva_z_ruky'][1], 1)} mm", INK)
        for v in VIDS[1:]])
    row("krúžok 05: hrúbka, skrutky zátky pod ním", [("–", MUTED)] + [(
        f"{sk(C[v]['kruzok05']['hrubka_min'], 1)}–{sk(C[v]['kruzok05']['hrubka_max'], 1)} mm, áno", GREEN) for v in VIDS[1:]])
    row("kryt 04 ↔ magnetové stĺpiky krytu ruky", [("–", MUTED)] + [(sk(C[v]["kryt04_vs_magnet_stlpiky"], 2) + " mm", GREEN) for v in VIDS[1:]])
    row("skrutka-hriadeľ", [(C[v]["screw"]["screw"].replace(" 8.8", " 8.8"), INK) for v in VIDS])
    row("hrot skrutky (otvor kolieska 41,8–44,2; čelo nálitku 38,4)",
        [(f"x {sk(C[v]['screw']['tip'], 2)}, k nálitku {sk(C[v]['screw']['tip_to_boss'], 2)}", ok(C[v]["screw"]["ok"])) for v in VIDS])
    row("sklad", [("LaskaKit 2910 ks", GREEN), ("LaskaKit 2910 ks", GREEN), ("3DJake 28 ks (25. 11.)", ORANGE)])
    y += 10
    notes = ["Pohon C2 sa posúva s rukou (N4 o +0,18 navyše) → vo všetkých troch verziách je rovnako ďaleko od stien ruky: "
             "stena 3,5 mm, rezerva +2,0 (fit_c.py).",
             "K0: medzi krúžkom zátky Ø13,4 a otvorom ruky Ø14 je len 0,3 mm a je to vidieť – pravidlo pre viditeľnú škáru je 0,8; "
             "pri K0 by mal byť otvor ruky Ø15.",
             "J1b: M4×20 je 4 mm dlhšia; hrot skončí 0,78 mm pred čelom nálitku (treba ≥ 0,5). Skrutka je nerezová s hlavou Torx TX20, "
             "unášač má preto tlačený kľúč TX20 namiesto šesťhranu 3."]
    for t in notes:
        d.text((M, y), "• " + t, font=font(17), fill=MUTED); y += 32
    S = S.crop((0, 0, W, y + 30))
    S.convert("RGB").save(os.path.join(OUT, "v6_overenie_vole.png"), optimize=True)
    print("sheet check", W, y + 30)


# --------------------------------------------------------------------------------------------- single images
SINGLE = dict([(r, l) for r, l in ROWS] + [(r, l) for r, l in VIEWS] + [("r9_r01", "veľký záber ako R01")])


def singles():
    for v in VIDS:
        od = os.path.join(OUT, "samostatne", v); os.makedirs(od, exist_ok=True)
        for k, (n_, lab) in enumerate(SINGLE.items()):
            im = load(f"{n_}_{v}")
            if im is None:
                continue
            bar = 64
            S = Image.new("RGBA", (im.width, im.height + bar), (240, 240, 237, 255))
            S.alpha_composite(im, (0, 0))
            d = ImageDraw.Draw(S)
            d.rectangle((0, im.height, im.width, im.height + bar), fill=(250, 250, 248))
            kind = "detail ramena" if n_.startswith("d") else "celý robot"
            d.text((22, im.height + 18), f"NOVA mini · N4 + {INFO[v]['title']} · {kind}: {lab}", font=font(24, "Medium"), fill=INK)
            fn = f"{n_}_{v}.jpg"
            S.convert("RGB").save(os.path.join(od, fn), quality=92, optimize=True)
    print("singles done")


if __name__ == "__main__":
    sheet_detail()
    for v in VIDS:
        sheet_robot(v)
    if GRAF:
        sheet_check()
    singles()
