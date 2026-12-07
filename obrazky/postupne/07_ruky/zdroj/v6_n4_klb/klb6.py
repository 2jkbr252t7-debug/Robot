"""NOVA mini – v6: kĺb ramena pre ruku N4.  K0 (dnešný krúžok) a J1 (čierny valec) v dvoch verziách J1a / J1b.
Čistý numpy (CAD venv aj Blender).

Rámec B: mm, Z hore, predok −Y, ľavá strana +X; os ramena || X cez (y 3, z −17).  Všetko je ĽAVÁ strana v pokoji
(ruka visí, uhol 0); pravá strana je zrkadlo x → −x.  Azimut okolo osi: 0 = dozadu (+Y), 90 = hore, 180 = dopredu, 270 = dole.

Spoločné pre všetky verzie (stav v5, ruka N4):
  * ruka N4 18,6 × 27,2, arms5.arm_dx('N4') = −1,0 (ako dnes); verzia posúva ruku von o `shift`.
  * pohon C2 (R5/mech/stack.py): N4 potrebuje posun celého stohu +0,18 (nález overovateľa v5: zarážka inak trčí
    0,07 mm z ruky); stoh sa posúva s rukou: S = 0,18 + shift.
  * skrutka-hriadeľ: K0 a J1a DIN 6912 M4×16 8.8 (LaskaKit, skladom), hrot x = 40,5 + S, povolené 40,0–41,5.
    J1b ISO 14580 M4×20 A2-70 (TX20, hlava Ø7 × 3,1; 3DJake / CNC Kitchen, skladom 28 ks pri kontrole 25. 11.),
    hrot x = 36,5 + S; tvrdá hranica je čelo nálitku stĺpa x 38,4 + 0,5 = 38,9; celý otvor kolieska 18 z (41,84–44,24)
    musí byť na závite (hrot ≤ 41,5).
  * pevné dorazy C2: −51,0° / +135,5°, firmvér −45° … +130°.

J1 pre N4 (nový návrh namiesto pôvodného J1 Ø26,8):
  * 05 = samostatný čierny krúžok (statický, výtlačok zo živice) nasunutý na krúžok zátky r 6,7 (tesné uloženie) po
    dotiahnutí 3 skrutiek zátky (r 9, az 90 / 210 / 330), ktoré zakryje; spodkom sedí na šikmom čele zátky (natočenie drží
    samo čelo), vrch je ploché čelo x05 so skosením.  Pri servise sa po zložení ruky stiahne prstami.
    J1a: čelo zátky sa pod 05 zrovná na x05 − 1,2 (dole uberie ≤ 0,9 mm), aby mal krúžok všade ≥ 1,2 mm.
    (Diel jedného výtlačku so zátkou nejde: otvor Ø4,2 na hlavu skrutky M2 pri r 9 by prerazil bok valca r 10,6.)
  * 04 = kryt kĺbu na ruke (točí sa, čierny, jeden výtlačok s nábojom ruky ARM_naboj_rebro): rúra r 7,6 … r04 od x04
    (škára 0,8 za 05) do x_back; na prednom konci zúžený lem (drážka), vzadu prechádza do náboja.
    Ruka má v A_vnut otvor r04 + 0,15 (lepená škára).
  * 05 a 04 majú rovnaký priemer → pôsobia ako jeden čierny valec s drážkou (ako R08 / R01)."""
import math
import numpy as np

YA, ZA = 3.0, -17.0
X_SH = 46.7556349321583            # povrch trupu na osi
X_FACE = X_SH - 1.0                # čelo dnešnej zátky na osi
SOCKET_R = 14.0                    # otvor v T_bok_L
STACK_N4 = 0.18                    # posun stohu C2 pre N4 (overovateľ v5)
BOSS_FACE = 38.4                   # čelo nálitku stĺpa (koniec dutiny kolieska) – hrot skrutky ≥ 38,9
GEAR_BORE = (41.84, 44.24)         # otvor kolieska 18 z na závite M4
ARM_DX0 = -1.0                     # arms5.arm_dx('N4')
STOPS = (-51.0, 135.5)
WORK = (-45.0, 130.0)

SCREWS = {
    "M4x16": dict(name="DIN 6912 M4×16 8.8", shop="LaskaKit – skladom 2910 ks", L=16.0, k=2.8, drive="imbus 3", stock=True),
    "M4x20": dict(name="ISO 14580 M4×20 A2-70", shop="3DJake / CNC Kitchen – skladom (28 ks pri kontrole 25. 11. 2026)",
                  L=20.0, k=3.1, drive="Torx TX20", stock=True),
}


def round_poly(pts, radii, n=8):
    """closed polygon [(x, r)] with a fillet radius per vertex (0 = sharp)"""
    P = np.asarray(pts, float)
    N = len(P)
    out = []
    for i in range(N):
        p0, p1, p2 = P[i - 1], P[i], P[(i + 1) % N]
        rad = radii[i]
        if rad <= 0:
            out.append(p1); continue
        a = p0 - p1; b = p2 - p1
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        a = a / la; b = b / lb
        ang = math.acos(max(-1.0, min(1.0, float(a @ b))))
        t = min(rad / math.tan(ang / 2), 0.49 * la, 0.49 * lb)
        rr = t * math.tan(ang / 2)
        q0, q1 = p1 + a * t, p1 + b * t
        bis = (a + b) / np.linalg.norm(a + b)
        c = p1 + bis * (rr / math.sin(ang / 2))
        a0 = math.atan2(*(q0 - c)[::-1]); a1 = math.atan2(*(q1 - c)[::-1])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        for k in range(n + 1):
            th = a0 + da * k / n
            out.append(c + rr * np.array([math.cos(th), math.sin(th)]))
    return np.array(out)


def swing_matrix(deg):
    """4×4 poloha ruky a dielov, ktoré sa točia s ňou (+ = dopredu / hore), ľavá strana"""
    a = math.radians(-deg); c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[1, 1], M[1, 2], M[2, 1], M[2, 2] = c, -s, s, c
    T = np.eye(4); T[:3, 3] = (0.0, YA, ZA)
    Ti = np.eye(4); Ti[:3, 3] = (0.0, -YA, -ZA)
    return T @ M @ Ti


def mirror_matrix(M):
    D = np.diag([-1.0, 1, 1, 1])
    return D @ np.asarray(M) @ D


# --------------------------------------------------------------------------------------------- J1 parameters
J1 = {
    "J1a": dict(shift=0.8, r04=10.6, x05=48.0, ch05=0.6, trim=46.8, seam=0.8, lip=1.0, lip_len=0.9, back=56.3, r_in=7.6, screw="M4x16"),
    "J1b": dict(shift=2.5, r04=11.4, x05=49.0, ch05=0.7, trim=None, seam=0.8, lip=1.1, lip_len=1.0, back=58.4, r_in=7.6, screw="M4x20"),
}
SCREW_R, SCREW_AZ, SCREW_HEAD_D = 9.0, (90.0, 210.0, 330.0), 3.8   # skrutky zátky M2 DIN 7991 (pod krúžkom 05)
R05_IN = 6.75                                          # 05 na krúžku zátky C2 r 6,7 (tesné uloženie)
GLUE = 0.15                                            # lepená škára kryt 04 – otvor v ruke


def j1_05_profile(jid):
    """krúžok 05 (obálka; spodok sa v scéne oreže čelom zátky): r 6,75 … r04, vrch x05 so skosením"""
    c = J1[jid]
    r1, x1, ch = c["r04"], c["x05"], c["ch05"]
    pts = [(41.5, R05_IN), (x1, R05_IN), (x1, r1 - ch), (x1 - ch, r1), (41.5, r1)]
    return round_poly(pts, [0, 0.25, 0.15, 0.15, 0], 8)


def j1_04_profile(jid):
    """kryt 04 na ruke: lem (drážka) na prednom konci, valec r04 do x_back, vnútro r_in (vzadu prechádza do náboja)"""
    c = J1[jid]
    s = c["shift"]
    x0 = c["x05"] + c["seam"]
    rl = c["r04"] - c["lip"]
    xb = c["back"]
    pts = [(x0, c["r_in"]), (x0, rl), (x0 + c["lip_len"], rl), (x0 + c["lip_len"] + 0.35, c["r04"]), (xb, c["r04"]),
           (xb, c["r_in"])]
    return round_poly(pts, [0.2, 0.3, 0.3, 0.3, 0.4, 0], 8)


def variant(jid):
    """parts + numbers of a version.  role: static (with the torso / plug) | rotating (with the arm)"""
    if jid == "K0":
        return dict(id="K0", name_sk="K0 – dnešný krúžok", short_sk="dnešný krúžok Ø13", shift=0.0, dx=ARM_DX0,
                    stack=STACK_N4, screw="M4x16", arm_hole_r=7.0, arm_hole_x1=58.0, hide_glb=(),
                    parts=[dict(id="zatka", glb="zatka_L", role="static", mat="cierna"),
                           dict(id="zatka_skrutky", glb="zatka_skrutky_L", role="static", mat="ocel_cierna")])
    c = J1[jid]
    return dict(id=jid, name_sk=f"{jid} – čierny valec Ø{2 * c['r04']:.1f}".replace(".", ","),
                short_sk=f"valec Ø{2 * c['r04']:.1f}, ruka +{c['shift']:.1f} mm".replace(".", ","),
                shift=c["shift"], dx=ARM_DX0 + c["shift"], stack=STACK_N4 + c["shift"], screw=c["screw"],
                arm_hole_r=c["r04"] + GLUE, arm_hole_x1=c["back"], hide_glb=(), params=c,
                parts=[dict(id="zatka", glb="zatka_L", role="static", mat="cierna"),
                       dict(id="zatka_skrutky", glb="zatka_skrutky_L", role="static", mat="ocel_cierna"),
                       dict(id="J1_05_" + jid, role="static", mat="cierna", profile=j1_05_profile(jid)),
                       dict(id="J1_04_" + jid, role="rotating", mat="cierna", profile=j1_04_profile(jid))])


def screw_tip(jid):
    v = variant(jid)
    sc = SCREWS[v["screw"]]
    h0 = 56.5 + v["stack"]
    return dict(screw=sc["name"], tip=h0 - sc["L"], head=(h0, h0 + sc["k"]),
                tip_to_boss=h0 - sc["L"] - BOSS_FACE, bore_covered=h0 - sc["L"] <= GEAR_BORE[0] - 0.34,
                ok=(h0 - sc["L"] >= BOSS_FACE + 0.5) and (h0 - sc["L"] <= 41.5 + 1e-9))


VIDS = ("K0", "J1a", "J1b")

if __name__ == "__main__":
    for j in VIDS:
        v = variant(j)
        print(j, v["name_sk"], "dx", v["dx"], "stack", round(v["stack"], 2), screw_tip(j))
