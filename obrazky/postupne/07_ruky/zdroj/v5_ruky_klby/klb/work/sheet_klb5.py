"""R5/klb preview sheet: the joint looks J1..J5 (+ K0 today) in columns, the same cameras in rows.
usage: /opt/venv/cad/bin/python sheet_klb5.py <render dir> <arm B1|R> <out.png> [--scale 1.0]
Numbers from ../chk_klb5.json.  Slovak labels (Inter font)."""
import sys, os, json
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/img/work")
from PIL import Image, ImageDraw
import sheetlib as SL

D, ARM, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
HERE = os.path.dirname(os.path.abspath(__file__))
CHK = json.load(open(os.path.join(os.path.dirname(HERE), "chk_klb5.json")))
J = ["K0", "J1", "J2", "J3", "J4", "J5"]
HEAD = {
    "K0": ("K0 – dnes", "čierny krúžok Ø13 v medzere"),
    "J1": ("J1 – pôvodný R08", "čierny valec so stupňom, ruka o 3 mm ďalej"),
    "J2": ("J2 – disk zvonka", "lesklý čierny disk Ø18 v osi ruky"),
    "J3": ("J3 – svetelný krúžok", "tyrkysový krúžok ako na ušiach"),
    "J4": ("J4 – čierny pánt", "vrch ruky pri trupe čierny, golier Ø22"),
    "J5": ("J5 – skrytý kĺb", "biela zátka, ruka akoby visela"),
}
CHANGE = {
    "K0": "nič",
    "J1": "zátka + krúžok 05, kryt 04 na ruke, skrutka M4 o 3 mm dlhšia",
    "J2": "vybranie v kryte ruky + disk; zátka ostáva",
    "J3": "zátka s drážkou, číry krúžok, doska so 4 LED + 3 vodiče v trupe",
    "J4": "vrch vnútornej polovice ruky čierny (nesie náboj), vybranie v zátke",
    "J5": "biela zátka v rovine trupu, skrutky zvnútra",
}
ROWS = [("kfront", "spredu\ndetail"), ("kp34", "šikmo spredu\nruka visí"), ("kp34r", "šikmo spredu\nruka hore 90°"),
        ("kside", "zboku\nzvonka"), ("r01", "celý robot\nako R01")]
CW, PAD, LW = 330, 14, 150
ims = {}
for r, _ in ROWS:
    for j in J:
        p = os.path.join(D, f"{r}_{ARM}_{j}.png")
        if os.path.exists(p):
            im = Image.open(p).convert("RGBA")
            s = CW / im.width
            ims[(r, j)] = im.resize((CW, int(im.height * s)), Image.LANCZOS)
rh = {r: max((ims[(r, j)].height for j in J if (r, j) in ims), default=0) for r, _ in ROWS}
W = LW + len(J) * (CW + PAD) + PAD
H0 = 150
H = H0 + 92 + sum(rh[r] + PAD for r, _ in ROWS) + 190
M = Image.new("RGB", (W, H), SL.BG)
d = ImageDraw.Draw(M)
armname = {"B1": "ruka B1 (squircle 16,1 × 30,9)", "R": "oblá ruka 18,4 × 26,8 (T3 × 0,8)"}.get(ARM, ARM)
d.text((PAD + 10, 22), "NOVA mini · kĺb ramena: 5 nových návrhov", font=SL.font(40), fill=SL.INK)
d.text((PAD + 10, 78), f"Ľavé rameno, {armname}. Rovnaké kamery pre všetky stĺpce, K0 = dnešný stav na porovnanie.",
       font=SL.font(19, "Regular"), fill=SL.MUTED)
d.text((PAD + 10, 104), "Všetky čierne a svetelné diely sú okolo osi ramena, preto majú rovnakú vôľu v každej polohe ruky.",
       font=SL.font(19, "Regular"), fill=SL.MUTED)
y = H0
for k, j in enumerate(J):
    x = LW + PAD + k * (CW + PAD)
    t, s = HEAD[j]
    d.text((x, y), t, font=SL.font(25), fill=SL.INK if j == "K0" else SL.ACCENT)
    d.text((x, y + 34), s, font=SL.font(16, "Regular"), fill=SL.MUTED)
y += 92
for r, lab in ROWS:
    d.multiline_text((PAD + 6, y + rh[r] // 2 - 22), lab, font=SL.font(18, "Medium"), fill=SL.INK, spacing=6)
    for k, j in enumerate(J):
        x = LW + PAD + k * (CW + PAD)
        if (r, j) in ims:
            im = ims[(r, j)]
            bg = Image.new("RGBA", im.size, (250, 250, 248, 255)); bg.alpha_composite(im)
            M.paste(bg.convert("RGB"), (x, y))
    y += rh[r] + PAD
# numbers
for k, j in enumerate(J):
    x = LW + PAD + k * (CW + PAD)
    c = CHK.get(j, {}).get(ARM, {})
    sw = c.get("C_sweep_white_T_bok_L", {})
    rows = [("šírka robota", f"{c.get('robot_width', 0):.1f}".replace(".", ",") + " mm"),
            ("biela medzera v pokoji", f"{sw.get('rest', 0):.2f}".replace(".", ",")),
            ("pri pohybe / doraz", f"{sw.get('min_m45_135', 0):.2f} / {sw.get('at_140_5', 0):.2f}".replace(".", ","))]
    yy = y + 4
    for a, b in rows:
        d.text((x, yy), a, font=SL.font(16, "Regular"), fill=SL.MUTED)
        d.text((x + CW - d.textlength(b, font=SL.font(16)), yy), b, font=SL.font(16), fill=SL.INK)
        yy += 24
    d.text((x, yy + 4), "mení sa:", font=SL.font(15, "Regular"), fill=SL.MUTED)
    words = CHANGE[j].split(" "); line = ""; yy += 26
    for w in words:
        if d.textlength(line + " " + w, font=SL.font(15, "Medium")) > CW:
            d.text((x, yy), line.strip(), font=SL.font(15, "Medium"), fill=SL.INK); yy += 20; line = w
        else:
            line += " " + w
    d.text((x, yy), line.strip(), font=SL.font(15, "Medium"), fill=SL.INK)
d.text((PAD + 10, H - 30), "Rozmery v mm. Medzera = biela ruka – trup (rovnaká metóda ako listy ruky). Náhľad 500 px / 16 vzoriek – koncept vzhľadu.",
       font=SL.font(15, "Regular"), fill=SL.MUTED)
M.save(OUT)
print("saved", OUT, M.size)
