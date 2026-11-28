"""Printability / packaging probes of the new static + rotating joint parts (exact line-vs-mesh crossings).
Writes out/print_probes.json and prints a table."""
import sys, os, json, math
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
from scipy.spatial import cKDTree
import vc
from vc import K, YA, ZA

S = os.path.join(vc.KLB, "stl")
OUT = {}


def P(jid, name):
    return vc.load(os.path.join(S, jid, name + ".stl"))


def pt(az_deg, r, x):
    a = math.radians(az_deg)
    return np.array([x, YA + r * math.cos(a), ZA + r * math.sin(a)])


def xline(T, az_deg, r, x0=30.0):
    o = pt(az_deg, r, x0)
    iv, t = vc.intervals(T, o, np.array([1.0, 0, 0]))
    return None if iv is None else (iv + x0).round(3).tolist()


def rline(T, az_deg, x, r0=0.0):
    a = math.radians(az_deg)
    o = np.array([x, YA, ZA]); d = np.array([0.0, math.cos(a), math.sin(a)])
    t = vc.line_hits(T, o, d)
    t = t[t > 0]
    if len(t) % 2:      # starting inside material at the axis
        t = np.r_[0.0, t]
    return t.reshape(-1, 2).round(3).tolist() if len(t) % 2 == 0 else t.round(3).tolist()


def mindist(A, B, h=0.05):
    a = vc.sample(A, h); b = vc.sample(B, h)
    d, i = cKDTree(b).query(a, workers=2)
    j = int(np.argmin(d))
    return round(float(d[j]), 3), a[j].round(2).tolist()


def walls(iv):
    """material segment lengths and gaps from an interval list"""
    if not iv or isinstance(iv[0], float):
        return None
    seg = [round(b - a, 3) for a, b in iv]
    gaps = [round(iv[k + 1][0] - iv[k][1], 3) for k in range(len(iv) - 1)]
    return dict(material=seg, gaps=gaps)


CLOCK_AZ = {12: 90.0, 2: 30.0, 4: 330.0, 6: 270.0, 8: 210.0, 10: 150.0}
xf = K.X_FACE
print("plug face on the axis", round(xf, 3))

# ------------------------------------------------------------------------- J3 plug: PCB pocket skin, screw walls, slot walls
pl3 = P("J3", "PLG_zatka_J3")
r3 = {}
for azd in (0, 45, 90, 120, 180, 240, 270, 300, 330, 210):
    for r in (10.4, 11.0, 11.6, 12.0):
        iv = xline(pl3, azd, r)
        r3[f"x-line az{azd} r{r}"] = dict(iv=iv, walls=walls(iv))
for azd in (90, 330, 210):
    for x in (40.9, 41.2, 41.5, xf - 0.3, xf - 0.6, xf - 0.9, 44.0):
        iv = rline(pl3, azd, x)
        r3[f"r-line az{azd} x{x:.2f}"] = dict(iv=iv, walls=walls(iv))
OUT["J3_plug"] = r3
for k, q in r3.items():
    print("J3", k, q["iv"])

# PCB / ring / LED volumes
pcb = P("J3", "PLG_dps_J3"); ring = P("J3", "PLG_svetlovod_J3")
tb = vc.load(vc.TB_PATH)
print("PCB bbox", pcb.reshape(-1, 3).min(0).round(2), pcb.reshape(-1, 3).max(0).round(2))
print("ring bbox", ring.reshape(-1, 3).min(0).round(2), ring.reshape(-1, 3).max(0).round(2))
OUT["J3_pcb_vs_TbokL"] = mindist(pcb, tb)
OUT["J3_ring_vs_pcb"] = mindist(ring, pcb)
print("J3 PCB vs T_bok_L", OUT["J3_pcb_vs_TbokL"], " ring vs PCB", OUT["J3_ring_vs_pcb"])
# WS2812B-2020: 2.0 x 2.0 x 0.84 on the PCB front face (x 41.55), centred at r 11.1, 4 x at az 45/135/225/315
led = dict(L=2.0, W=2.0, H=0.84)
pc = K.J3["pcb"]
r_mid = 0.5 * (pc["r"][0] + pc["r"][1])
led_rows = []
for azd in (45, 135, 225, 315):
    a = math.radians(azd)
    c = pt(azd, r_mid, pc["x"][1])
    # LED box corners (radial / tangential)
    er = np.array([0, math.cos(a), math.sin(a)]); et = np.array([0, -math.sin(a), math.cos(a)])
    g = np.linspace(-1, 1, 9)
    pts = np.array([c + np.array([hx, 0, 0]) + er * u * led["W"] / 2 + et * w * led["L"] / 2
                    for hx in np.linspace(0.0, led["H"], 5) for u in g for w in g])
    rr = np.hypot(pts[:, 1] - YA, pts[:, 2] - ZA)
    # inside the plug material? (x-line parity at each point)
    inside_plug = 0; inside_ring = 0
    for q in pts[::3]:
        for T, nm in ((pl3, "plug"), (ring, "ring")):
            o = np.array([30.0, q[1], q[2]])
            iv, _ = vc.intervals(T, o, np.array([1.0, 0, 0]))
            if iv is None:
                continue
            xs = iv + 30.0
            if ((xs[:, 0] < q[0]) & (q[0] < xs[:, 1])).any():
                if nm == "plug":
                    inside_plug += 1
                else:
                    inside_ring += 1
    led_rows.append(dict(az=azd, r_span=[round(float(rr.min()), 2), round(float(rr.max()), 2)],
                         x_span=[round(pc["x"][1], 2), round(pc["x"][1] + led["H"], 2)],
                         pts_tested=len(pts[::3]), in_plug=inside_plug, in_ring=inside_ring))
OUT["J3_led_volume"] = led_rows
print("J3 LED (2.0x2.0x0.84 on the PCB face) vs plug / ring:", led_rows)
OUT["J3_dims"] = dict(pcb_r=pc["r"], pcb_radial_width=round(pc["r"][1] - pc["r"][0], 2), ring_r=K.J3["r"],
                      ring_radial_width=round(K.J3["r"][1] - K.J3["r"][0], 2), slot=K.J3["slot"], pcb_x=pc["x"],
                      pocket_x=[pc["x"][0] - 0.05, pc["x"][1] + 0.05], ring_x0=K.J3["x0"], led_WxLxH=[2.0, 2.0, 0.84])

# wire channel + PCB vs the vertical drive shaft / bearing / pinion / column (v2 drive, still in the C2 layout)
drv = {}
for nm in ("hriadel_zvisly", "B1", "pastorok", "koleso", "stlp", "vlozky", "spojka_puzdro"):
    T = vc.load(os.path.join(vc.V2, nm + ".stl"))
    drv[nm] = dict(vs_pcb=mindist(pcb, T, 0.05))
# the wire channel axis: x 37.5 .. pocket, at (y YA, z ZA - 11.9), r 0.8
ch = np.array([[x, YA, ZA - 11.9] for x in np.arange(37.5, pc["x"][0] + 0.1, 0.05)])
for nm in list(drv):
    T = vc.load(os.path.join(vc.V2, nm + ".stl"))
    S_ = vc.sample(T, 0.05)
    d, i = cKDTree(S_).query(ch, workers=2)
    j = int(np.argmin(d))
    drv[nm]["channel_axis_dist"] = round(float(d[j]), 3)
    drv[nm]["channel_axis_dist_minus_r0.8"] = round(float(d[j]) - 0.8, 3)
    drv[nm]["at"] = ch[j].round(2).tolist()
    # is the channel axis point inside the part? (x-line parity along +Z for the shaft)
OUT["J3_vs_drive"] = drv
for nm, q in drv.items():
    print("J3 vs", nm, q)
# is the vertical shaft crossing the channel axis line?  shaft = cylinder r 1.5 about (x 39, y 3), z -41..-20.82
OUT["J3_channel_crosses_vertical_shaft"] = bool(abs(39.0 - 39.0) < 1.5 + 0.8 and -41.0 <= ZA - 11.9 <= -20.82)
# gear slot of the plug (x 38..44, |y-3| <= 5, z ZA-15..ZA-2): channel and PCB at 6 o'clock inside it?
OUT["J3_channel_in_gear_slot"] = bool(38.0 <= 40.0 <= 44.0 and ZA - 15 <= ZA - 11.9 <= ZA - 2)
iv = xline(pl3, 270, 11.9)
OUT["J3_plug_xline_6oclock_r11.9"] = iv
print("J3 plug x-line at 6 o'clock r 11.9 (channel axis):", iv)

# ------------------------------------------------------------------------- J5 plug: insert hole walls
pl5 = P("J5", "PLG_zatka_J5")
r5 = {}
for azd in (90, 330, 210):
    for x in (38.8, 39.6, 40.4, 41.0, 42.0):
        iv = rline(pl5, azd, x)
        r5[f"r-line az{azd} x{x}"] = dict(iv=iv, walls=walls(iv))
    iv = xline(pl5, azd, 9.0)
    r5[f"x-line az{azd} r9 (insert axis)"] = dict(iv=iv)
OUT["J5_plug"] = r5
for k, q in r5.items():
    print("J5", k, q["iv"])
# what is behind the J5 plug at the insert positions (r 9): T_bok_L lip? column?
col = vc.load(os.path.join(vc.V2, "stlp.stl"))
beh = {}
for azd in (90, 330, 210):
    beh[azd] = dict(T_bok_L=xline(tb, azd, 9.0, 20.0), stlp=xline(col, azd, 9.0, 20.0))
OUT["J5_behind_inserts_r9"] = beh
print("J5 behind inserts (r 9):", beh)
lip = {}
for azd in (0, 90, 180, 270, 330):
    lip[azd] = {f"r{r}": xline(tb, azd, r, 30.0) for r in (10.0, 11.0, 11.5, 12.5, 13.6)}
OUT["T_bok_L_lip"] = lip
print("T_bok_L x-lines near the socket:", lip)

# ------------------------------------------------------------------------- J4 plug pocket + collar; J1 plug + 05
pl4 = P("J4", "PLG_zatka_J4")
r4 = {}
for azd in (0, 90, 180, 270, 330, 210):
    for r in (7.0, 9.0, 11.0, 11.5, 12.5):
        iv = xline(pl4, azd, r)
        r4[f"x-line az{azd} r{r}"] = dict(iv=iv, walls=walls(iv))
OUT["J4_plug"] = r4
for k, q in r4.items():
    print("J4", k, q["iv"])
pl1 = P("J1", "PLG_zatka_J1")
r1 = {}
for azd in (0, 90, 180, 270):
    for r in (11.0, 11.6, 12.5, 13.2):
        iv = xline(pl1, azd, r)
        r1[f"x-line az{azd} r{r}"] = dict(iv=iv, walls=walls(iv))
OUT["J1_plug"] = r1
for k, q in r1.items():
    print("J1", k, q["iv"])
c04 = P("J1", "ARM_kryt04_J1")
for azd in (0, 90, 180, 270):
    print("J1 cover04 r-line az", azd, "x 49.4", rline(c04, azd, 49.4), "x 52", rline(c04, azd, 52.0))
json.dump(OUT, open(os.path.join(HERE, "out", "print_probes.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
