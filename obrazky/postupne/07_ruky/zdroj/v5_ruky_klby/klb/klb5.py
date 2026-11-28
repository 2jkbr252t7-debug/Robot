"""NOVA mini - R5/klb: five NEW visible shoulder-joint looks J1..J5 (+ today's K0 as the reference).
Importable, pure numpy (CAD venv AND Blender's python).

Frame B: mm, Z up, FRONT = -Y, robot LEFT = +X.  Shoulder axis || X through (y 3.0, z -17.0).  Torso surface on the axis
x 46.756; socket in the torso side cover T_bok_L r 14.0; plug ("zátka", R1/img_v2 recipe) body r 13.5, face = torso
surface - 1.0, ring r 6.5 into the arm opening (r 7.0).  Everything is the LEFT side in assembly position at rest (arm swing
0); the right side is the mirror x -> -x.

    J1 "pôvodný R08"    black stepped cylinder like R08/R11 04 + 05: static chamfered transition ring 05 D26.8 (part of the
                        reprinted plug, end x 48.0) + rotating joint cover 04 D26.8 with a D24.4 lip (on the arm, from x 48.9:
                        the lip + 0.9 seam read as one groove); the arm moves OUT 3.0 mm (robot B1 149.6 / round 154.6 wide)
    J2 "disk zvonka"    black-gloss cap D18 on the OUTER face of the arm, centred on the shoulder axis (outline = cylinder
                        r 9.0 about X, top follows the cover + 0.25 proud + 0.5 crown, 0.45 chamfer, 0.3 shadow gap = pocket
                        r 9.3 in A_vonk); covers the C2 clutch disc; inner joint = today's plug; arm stays (gap 3.7)
    J3 "svetelný krúžok" thin cyan light ring D21.6/24.2 (clear resin) in the plug around today's D13 ring, its top 0.6 proud
                        of the torso surface (like the cyan ring on the black ear), capped at x 47.6 (the torso bulges at the
                        bottom of the socket: there the ring stays in the socket), lit by 4 x WS2812B-2020 on a ring PCB
                        r 10.0..12.2 inside the plug (static: the wires stay in the torso); plug screws r 9 -> 8.6
    J4 "čierny pánt"    the arm's INNER half A_vnut is black within R = (farthest arm point above the axis + 0.4) of the pivot
                        (B1 17.3 / round 17.9): one circular seam concentric with the pivot, the white outer cover stays, the
                        arm outline does not change; black collar D22 (rotating, on the arm) enters a flat pocket of the plug
                        face (r 6.72..11.9, floor x 45.5).  (J4k = full-thickness black wheel, dropped: too heavy)
    J5 "skrytý"         white plug, face 0.65 under the torso surface (0.65 is the minimum for >= 1.0 to the arm at +135 /
                        1.0 at the +140.5 stop), white D13 neck, screws from behind (M2 brass inserts) -> the arm floats
    K0  reference = today (black plug ring D13, face recessed 1.0)

Part dict keys: id, name_sk, role ('static' = fixed to the torso / plug, 'rotating' = fixed to the arm: world matrix =
swing_matrix(deg); right side = mirror_matrix(...)), mat ('cierna' | 'biela' | 'lesk' | 'svetlo' | 'ocel_cierna' | 'dps'),
stl (left side, frame B, rest), per_arm (True -> the mesh depends on the arm: stl = stl/<J>/<id>_<arm>.stl), show (False =
internal, not rendered), profile() -> (x, r) polygon for solids of revolution about the shoulder axis (J3 ring: bounding
solid x <= x_cap).
Variant keys: shift (arm moved outward, mm), dx (= arms5.arm_dx(arm) + shift, the arm shift for R3 variants.to_world),
arm_hole_r (opening in the arm's inner half A_vnut), arm_mods (what the arm shells change, applied by work/scene_klb5.py:
'pocket' = cap pocket in A_vonk (J2), 'hood' = A_vnut split into a black top A_vnut_vrch (r < R - 0.25) and the white
blade (r > R + 0.25) (J4)), hide (scene parts the variant replaces: the v2 plug 'zatka' + 'zatka_skrutky').
Render meshes of the changed arm shells (closed render solids, not print shells): stl/J2/A_vonk_render_<arm>.stl,
stl/J4/A_vnut_render_<arm>.stl (white blade), stl/J4/A_vnut_vrch_render_<arm>.stl (black top).
arm ids: arms5.py ('B1', 'R' = round stand-in R3 "0" x 0.8 = 18.4 x 26.8, 'P', 'N1'..'N4' from the shape agent's snapshot).
Build: build_klb5.py (CAD venv) -> stl/<J>/*.stl + step/<J>/*.step + build_klb5.json.  Checks: chk_klb5.py -> chk_klb5.json."""
import os, sys, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arms5 as AR  # noqa: E402

STL = os.path.join(HERE, "stl")
YA, ZA = 3.0, -17.0
X_SH = 46.7556349321583            # torso surface on the shoulder axis
X_FACE = X_SH - 1.0                # today's plug face on the axis
SOCKET_R = 14.0                    # hole of T_bok_L around the axis
PLUG_R = 13.5
RING_R = 6.5                       # static plug ring (v2 plug; R5/mech C2 PLG_kruzok r 6.7)
SEAM = AR.SEAM


# ------------------------------------------------------------------------------------------------ profile helpers
def round_poly(pts, radii, n=10):
    """closed polygon [(x, r)] with a fillet radius per vertex (0 = sharp) -> discretised polygon (x, r)"""
    P = np.asarray(pts, float)
    N = len(P)
    out = []
    for i in range(N):
        p0, p1, p2 = P[i - 1], P[i], P[(i + 1) % N]
        rad = radii[i]
        if rad <= 0:
            out.append(p1)
            continue
        a = p0 - p1; b = p2 - p1
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        a /= la; b /= lb
        ang = math.acos(max(-1.0, min(1.0, float(a @ b))))
        t = rad / math.tan(ang / 2)
        t = min(t, 0.49 * la, 0.49 * lb)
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


def poly_dist(Q, P):
    """signed 2-D distance of points Q (N, 2) to the closed polygon P (M, 2): negative inside"""
    Q = np.atleast_2d(np.asarray(Q, float)); P = np.asarray(P, float)
    A = P; B = np.roll(P, -1, axis=0)
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-18)
    d = np.full(len(Q), np.inf)
    inside = np.zeros(len(Q), bool)
    for i in range(len(P)):
        t = np.clip(((Q - A[i]) @ AB[i]) / L2[i], 0, 1)
        C = A[i] + t[:, None] * AB[i]
        d = np.minimum(d, np.hypot(*(Q - C).T))
        y1, y2 = A[i, 1], B[i, 1]
        c = (y1 > Q[:, 1]) != (y2 > Q[:, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = A[i, 0] + (Q[:, 1] - y1) * (B[i, 0] - A[i, 0]) / (y2 - y1)
        inside ^= c & (Q[:, 0] < xi)
    return np.where(inside, -d, d)


def to_xr(P):
    P = np.asarray(P, float)
    return np.c_[P[..., 0], np.hypot(P[..., 1] - YA, P[..., 2] - ZA)]


def swing_matrix(deg):
    """4x4 pose of every 'rotating' part (and of the arm) for a swing of deg (+ = forward / up), left side"""
    a = math.radians(-deg); c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[1, 1], M[1, 2], M[2, 1], M[2, 2] = c, -s, s, c
    T = np.eye(4); T[:3, 3] = (0.0, YA, ZA)
    Ti = np.eye(4); Ti[:3, 3] = (0.0, -YA, -ZA)
    return T @ M @ Ti


def mirror_matrix(M):
    D = np.diag([-1.0, 1, 1, 1])
    return D @ np.asarray(M) @ D


# ------------------------------------------------------------------------------------------------ J1  R08 04 + 05
J1 = dict(shift=3.0,
          r05=(11.4, 13.4), x05=(40.8, 48.0), ch05=0.8,       # static transition ring 05 (same D26.8 as 04, chamfer 0.8 x 45)
          x04=48.9, lip_r=12.2, lip_len=1.0, r04=13.4, r04_in=7.4, r04_round=0.5,
          back=52.0)                                          # 04 back end = 52.0 + shift (>= 1.5 inside the arm)


def j1_05_profile():
    c = J1
    r0, r1 = c["r05"]; x0, x1 = c["x05"]; ch = c["ch05"]
    pts = [(x0, r0), (x1, r0), (x1, r1 - ch), (x1 - ch, r1), (x0, r1)]
    return round_poly(pts, [0, 0.3, 0.12, 0.12, 0], 10)


def j1_04_profile(shift=None):
    c = J1
    s = c["shift"] if shift is None else shift
    xl = c["x04"] + c["lip_len"]
    xb = c["back"] + s
    pts = [(c["x04"], c["r04_in"]), (c["x04"], c["lip_r"]), (xl, c["lip_r"]), (xl, c["r04"]), (xb, c["r04"]), (xb, c["r04_in"])]
    return round_poly(pts, [0.3, 0.35, 0.0, c["r04_round"], 0, 0], 12)


# ------------------------------------------------------------------------------------------------ J2  outer cap
J2 = dict(r=9.0, gap=0.3, proud=0.25, crown=0.5, thick=1.8, chamfer=0.45)


def j2_cap_grid(arm, dx=None, nr=40, nt=144):
    """cap surfaces on a polar grid about the shoulder axis: returns (R, TH, X_top, X_bot) (nr x nt) - X_top follows the
    arm's outer cover + proud + crown (chamfer at the rim), X_bot = cover - (thick - proud)"""
    c = J2
    rr = np.linspace(0.0, c["r"], nr)
    th = np.linspace(0, 2 * np.pi, nt, endpoint=False)
    R_, TH = np.meshgrid(rr, th, indexing="ij")
    Y = YA + R_ * np.cos(TH); Z = ZA + R_ * np.sin(TH)
    Xc = AR.outer_x_many(arm, Y, Z, dx).reshape(Y.shape)
    t = np.clip((c["r"] - R_) / c["chamfer"], 0, 1)                # 0 at the rim .. 1 inside the chamfer band
    top = Xc + c["proud"] + c["crown"] * (1 - (R_ / c["r"]) ** 2) - c["chamfer"] * (1 - t) * 0.9
    bot = Xc - (c["thick"] - c["proud"])
    return R_, TH, top, bot


# ------------------------------------------------------------------------------------------------ J3  light ring
# the ring's top follows the torso surface (proud above it, like the cyan ring on the black ear), capped at x_cap so that it
# keeps >= 1.0 to the arm in every pose (the torso bulges out at the bottom of the socket: there the ring stays in the socket)
J3 = dict(r=(10.8, 12.1), x0=41.6, proud=0.6, x_cap=47.6, slot=(10.7, 12.2), pcb=dict(r=(10.0, 12.2), x=(40.75, 41.55)),
          trim_x=47.5, screw_r=8.6, leds=4)


def j3_ring_profile():
    """bounding solid of revolution of the ring (exact where the cap x_cap governs; the real top follows the torso)"""
    c = J3
    (r0, r1) = c["r"]
    return round_poly([(c["x0"], r0), (c["x_cap"], r0), (c["x_cap"], r1), (c["x0"], r1)], [0, 0.3, 0.3, 0], 8)


def j3_pcb_profile():
    p = J3["pcb"]
    (r0, r1), (x0, x1) = p["r"], p["x"]
    return np.array([(x0, r0), (x1, r0), (x1, r1), (x0, r1)])


# ------------------------------------------------------------------------------------------------ J4  knuckle drum
# the top of the arm IS a black drum around the pivot (full arm thickness): radius rd = the arm's half width on the
# horizontal through the axis - edge_gap (max rd_max); outer end follows the outer cover surface (+ proud, rounded rim),
# inner end flat at x_rim (>= 0.8 from the torso around the socket) with a collar r_collar entering the socket to x_collar
# (plug face trimmed flat at trim_x).  The white arm (both halves) loses everything inside r rd + cut_gap and above the
# axis level (z > ZA - cut_gap/2): it hangs below the drum with a concave top.
J4 = dict(rd_max=15.6, edge_gap=1.4, x_collar=48.2, r_collar=13.0, x_rim=50.45, trim_x=47.2, proud=0.15, chamfer=1.2,
          rim_round=1.4, cut_gap=0.5)


def j4_rd(arm):
    """drum radius and the arm's half width on the horizontal through the axis (rest)"""
    ys = np.linspace(-25, 25, 5001)
    dx = AR.arm_dx(arm)
    best = None
    for x in np.arange(50.0, 66.0, 0.25):
        Q = np.c_[np.full_like(ys, x), YA + ys, np.full_like(ys, ZA)]
        ins = AR.inside_world(arm, Q, dx)
        if ins.any():
            w = min(-ys[ins].min(), ys[ins].max())
            best = w if best is None else max(best, w)
    return float(min(J4["rd_max"], best - J4["edge_gap"])), float(best)


def j4_drum_grid(arm, dx=None, nt=180):
    """drum on a polar grid about the axis: (R, TH, X_top (outer end), X_bot (inner end)); rows duplicated at the collar step"""
    c = J4
    rd, _ = j4_rd(arm)
    big = rd > c["r_collar"] + 0.3
    if big:
        rr = np.r_[np.linspace(0.0, c["r_collar"] - 0.4, 26), np.linspace(c["r_collar"] - 0.3, c["r_collar"], 4),
                   c["r_collar"] + 0.01, np.linspace(c["r_collar"] + 0.1, rd, 16)]
    else:
        rr = np.linspace(0.0, rd, 40)
    th = np.linspace(0, 2 * np.pi, nt, endpoint=False)
    R_, TH = np.meshgrid(rr, th, indexing="ij")
    Y = YA + R_ * np.cos(TH); Z = ZA + R_ * np.sin(TH)
    Xc = AR.outer_x_many(arm, Y, Z, dx).reshape(Y.shape)
    if np.isnan(Xc).any():                      # drum rim outside the arm outline (should not happen with edge_gap)
        Xc = np.where(np.isnan(Xc), np.nanmin(Xc), Xc)
    t = np.clip((rd - R_) / c["chamfer"], 0, 1)
    top = Xc + c["proud"] - c["chamfer"] * (1 - np.sin(t * np.pi / 2)) * 0.85
    if big:
        tc = np.clip((c["r_collar"] - R_) / 0.45, 0, 1)
        tb = np.clip((rd - R_) / c["rim_round"], 0, 1)
        bot = np.where(R_ <= c["r_collar"] + 0.005, c["x_collar"] + 0.45 * (1 - np.sin(tc * np.pi / 2)),
                       c["x_rim"] + c["rim_round"] * (1 - np.sin(tb * np.pi / 2)))
    else:
        tb = np.clip((rd - R_) / c["rim_round"], 0, 1)
        bot = c["x_collar"] + c["rim_round"] * (1 - np.sin(tb * np.pi / 2))
    return R_, TH, top, bot


def j4_drum_profile(arm):
    """(x, r) bounding polygon of the drum's torso side (for the clearance checks; the outer end follows the cover)"""
    c = J4
    rd, _ = j4_rd(arm)
    xb = 75.0
    if rd > c["r_collar"] + 0.3:
        pts = [(c["x_collar"], 0.0), (c["x_collar"], c["r_collar"]), (c["x_rim"], c["r_collar"]), (c["x_rim"], rd), (xb, rd), (xb, 0.0)]
        rad = [0, 0.45, 0.0, c["rim_round"], 0, 0]
    else:
        pts = [(c["x_collar"], 0.0), (c["x_collar"], rd), (xb, rd), (xb, 0.0)]
        rad = [0, c["rim_round"], 0, 0]
    return round_poly(pts, rad, 12)


def j4_trim_profile():
    t = J4["trim_x"]
    return np.array([(t, RING_R + 0.2), (70.0, RING_R + 0.2), (70.0, 15.0), (t, 15.0)])


# ------------------------------------------------------------------------------------------------ J4  black arm top (hood)
# J4 (final): the arm keeps its exact pebble outline; everything of BOTH halves within rc of the pivot is black (rc = the
# farthest arm point above the axis + 0.4, so the whole rounded top is black and the black / white seam is ONE circle arc
# concentric with the pivot - a hinge knuckle), seam 0.5.  A black collar D22 on the arm (rotating, K1 type) enters a flat
# pocket of the plug face, so the black runs from the torso socket into the arm top.
J4H = dict(rc_add=0.4, seam=0.5, halves=("vnut",), collar=dict(r_in=7.4, r_out=11.0, x_end=46.4, round=1.0, round_in=0.4, x_back=52.0),
           pocket=dict(r_in=6.72, r_out=11.9, x_floor=45.5))   # r_in 6.52 -> 6.72 (verifier R5: >= C2 PLG_kruzok / PLG_doraz r 6.7, else the pocket shaves them)


def j4_rc(arm, dx=None):
    rows, top, bot = AR.pebble_rows(arm, 300, 300)
    W = AR.to_world(rows.reshape(-1, 3), arm, dx)
    up = W[:, 2] >= ZA
    return float(np.hypot(W[up, 1] - YA, W[up, 2] - ZA).max() + J4H["rc_add"])


def j4_collar_profile():
    c = J4H["collar"]
    pts = [(c["x_end"], c["r_in"]), (c["x_back"], c["r_in"]), (c["x_back"], c["r_out"]), (c["x_end"], c["r_out"])]
    return round_poly(pts, [c["round_in"], 0, 0, c["round"]], 12)


def j4_pocket_profile():
    p = J4H["pocket"]
    return np.array([(p["x_floor"], p["r_in"]), (70.0, p["r_in"]), (70.0, p["r_out"]), (p["x_floor"], p["r_out"])])


# ------------------------------------------------------------------------------------------------ J5  hidden
J5 = dict(recess=0.65)             # >= 1.0 to the arm over the swing needs >= 0.65 (0.3 gave 0.66 at the +140.5 stop)


# ------------------------------------------------------------------------------------------------ variants
def stl(jid, pid, arm=None):
    return os.path.join(STL, jid, (pid + "_" + arm if arm else pid) + ".stl")


VARIANTS = {
    "K0": dict(name_sk="K0 – dnes: krúžok D13", short_sk="dnes", shift=0.0, ref=True, rotates_with="trup (pevný)",
               visible_sk="čierny krúžok Ø13 v medzere 3,7",
               idea_sk="Dnešný stav na porovnanie: medzi trupom a rukou je vidieť len tenký čierny krúžok zo zátky.",
               parts=[dict(id="PLG_zatka_K0", name_sk="zátka (dnešná)", role="static", mat="cierna"),
                      dict(id="PLG_skrutky", name_sk="skrutky zátky", role="static", mat="ocel_cierna")],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=7.0, arm_mods={}),
    "J1": dict(name_sk="J1 – pôvodný kĺb R08", short_sk="pôvodný R08", shift=J1["shift"], rotates_with="05 trup, 04 ruka",
               visible_sk="čierny valec Ø26,8 (kryt 04 + krúžok 05 s drážkou), ruka o 3 mm ďalej",
               idea_sk="Ako na R01 a R08: z trupu vystupuje čierny prechodový krúžok 05 so skosením a na ruke je veľký čierny "
                       "kryt kĺbu 04 so stupňom. Ruka je o 3 mm ďalej od trupu, takže valec je dobre vidieť.",
               look_sk="výrazný čierny „krk“ ramena 9–11 mm, robot širší o 6 mm",
               parts=[dict(id="PLG_zatka_J1", name_sk="zátka s krúžkom 05 (čierna)", role="static", mat="cierna",
                           profile=j1_05_profile, note="zátka K0 + krúžok 05 vytlačené spolu"),
                      dict(id="PLG_skrutky", name_sk="skrutky zátky", role="static", mat="ocel_cierna"),
                      dict(id="ARM_kryt04_J1", name_sk="kryt kĺbu 04 (čierny, na ruke)", role="rotating", mat="cierna",
                           profile=j1_04_profile)],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=13.6, arm_mods={}),
    "J2": dict(name_sk="J2 – disk zvonka", short_sk="disk zvonka", shift=0.0, rotates_with="ruka (disk), trup (krúžok)",
               visible_sk="lesklý čierny disk Ø18 na vonkajšej strane ruky",
               idea_sk="Na vonkajšej strane ruky, presne v osi otáčania, je lesklý čierny disk Ø18 so skosenou hranou a "
                       "tieňovou škárou 0,3 – ako puklica. Zakrýva unášač spojky. Ruka ostáva pri trupe.",
               look_sk="čistý moderný akcent, odpovedá čiernemu rámu displeja",
               parts=[dict(id="PLG_zatka_K0", name_sk="zátka (dnešná)", role="static", mat="cierna"),
                      dict(id="PLG_skrutky", name_sk="skrutky zátky", role="static", mat="ocel_cierna"),
                      dict(id="ARM_disk_J2", name_sk="disk Ø18 (lesklá čierna)", role="rotating", mat="lesk", per_arm=True)],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=7.0,
               arm_mods=dict(pocket=dict(r=J2["r"] + J2["gap"], depth=J2["thick"] - J2["proud"] + 0.3))),
    "J3": dict(name_sk="J3 – svetelný krúžok", short_sk="svetelný krúžok", shift=0.0, rotates_with="trup (pevný)",
               visible_sk="tyrkysový svetelný krúžok Ø21,6/24,2 okolo kĺbu, 0,6 nad trupom",
               idea_sk="Tenký tyrkysový svetelný krúžok okolo kĺbu ako na ušiach. Je pevne v zátke trupu, svietia ho 4 LED "
                       "na malej kruhovej doske – káble ostávajú v trupe, nič sa nekrúti.",
               look_sk="svieti do medzery a na vnútornú stranu ruky; rovnaký jazyk ako uši, hruď a podstavec",
               parts=[dict(id="PLG_zatka_J3", name_sk="zátka s drážkou pre svetlovod", role="static", mat="cierna"),
                      dict(id="PLG_skrutky_J3", name_sk="skrutky zátky (r 8,6)", role="static", mat="ocel_cierna"),
                      dict(id="PLG_svetlovod_J3", name_sk="svetelný krúžok (číra živica)", role="static", mat="svetlo",
                           profile=j3_ring_profile),
                      dict(id="PLG_dps_J3", name_sk="kruhová doska s 4× LED", role="static", mat="dps", profile=j3_pcb_profile,
                           show=False)],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=7.0, arm_mods={}),
    "J4k": dict(name_sk="J4k – koleso (vyradené: ťažké)", short_sk="koleso", shift=0.0, rotates_with="ruka", record=True,
               visible_sk="čierny bubon Ø30,3 (B1) / Ø26,3 (oblá ruka) × celá hrúbka ruky",
               idea_sk="Vrch ruky je čierny valec okolo osi ako pánt: biela ruka visí pod ním s vyhĺbeným vrchom. Bubon "
                       "sa točí s rukou, nesie jej náboj a malým golierom vchádza do jamky v trupe.",
               look_sk="dvojfarebná ruka – čierny vrch je vidieť spredu, zboku aj zhora",
               parts=[dict(id="PLG_zatka_J4k", name_sk="zátka so zarovnanou čelnou plochou", role="static", mat="cierna"),
                      dict(id="PLG_skrutky", name_sk="skrutky zátky", role="static", mat="ocel_cierna"),
                      dict(id="ARM_bubon_J4k", name_sk="bubon (čierny, nesie náboj ruky)", role="rotating", mat="cierna",
                           per_arm=True)],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=None, arm_mods=dict(drum_cut=True)),
    "J4": dict(name_sk="J4 – čierny vrch ruky (pánt)", short_sk="čierny vrch", shift=0.0, rotates_with="ruka",
               visible_sk="čierny vrch ruky po kruhovú škáru R17,3 okolo osi + čierny golier Ø22 do trupu",
               idea_sk="Ruka visí z čierneho „pántu“: celý zaoblený vrch ruky je čierny a od bielej ho delí jedna kruhová "
                       "škára okolo osi otáčania. Čierny golier Ø22 vchádza z ruky do jamky v trupe. Tvar ruky sa nemení.",
               look_sk="dvojfarebná ruka – čierny vrch ladí s čiernou špičkou a s hlavou",
               parts=[dict(id="PLG_zatka_J4", name_sk="zátka s plochým vybraním pre golier", role="static", mat="cierna"),
                      dict(id="PLG_skrutky", name_sk="skrutky zátky", role="static", mat="ocel_cierna"),
                      dict(id="ARM_golier_J4", name_sk="golier Ø22 (čierny, na ruke)", role="rotating", mat="cierna",
                           profile=j4_collar_profile)],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=J4H["collar"]["r_out"] + 0.1, arm_mods=dict(hood=True)),
    "J5": dict(name_sk="J5 – skrytý kĺb", short_sk="skrytý", shift=0.0, rotates_with="trup (pevný)",
               visible_sk="biely krčok Ø13, biela zátka takmer v rovine trupu (0,65 pod povrchom)",
               idea_sk="Opak: kĺb zmizne. Zátka je biela a v rovine trupu (len tenká tieňová škára), krčok Ø13 je biely, "
                       "skrutky idú zvnútra. Ruka akoby voľne visela vedľa tela.",
               look_sk="minimalistický, nič čierne medzi trupom a rukou",
               parts=[dict(id="PLG_zatka_J5", name_sk="zátka biela, v rovine trupu", role="static", mat="biela")],
               hide=["zatka", "zatka_skrutky"], arm_hole_r=7.0, arm_mods={}),
}
VIDS = ("J1", "J2", "J3", "J4", "J5")      # J4k (wheel) kept in VARIANTS for the record
ALL = ("K0",) + VIDS


def variant(jid, arm="B1"):
    """the variant with stl paths resolved for arm; adds dx (arm shift) and the J4 / J2 arm-dependent numbers"""
    v = dict(VARIANTS[jid])
    v["id"] = jid
    v["arm"] = arm
    v["dx"] = AR.arm_dx(arm) + v["shift"]
    parts = []
    for p in v["parts"]:
        q = dict(p)
        q["stl"] = stl(jid, p["id"], arm if p.get("per_arm") else None)
        q.setdefault("show", True)
        parts.append(q)
    v["parts"] = parts
    if jid == "J4":
        rc = j4_rc(arm, v["dx"])
        v["hood_r"] = rc
        v["arm_mods"] = dict(hood=dict(r=rc, seam=J4H["seam"], halves=J4H["halves"]))
        v["visible_sk"] = f"čierny vrch ruky po kruhovú škáru R{rc:.1f} okolo osi + čierny golier Ø22 do trupu"
    if jid == "J4k":
        rd, wax = j4_rd(arm)
        v["drum_r"] = rd
        v["arm_hole_r"] = rd + J4["cut_gap"]
        v["arm_mods"] = dict(drum_cut=dict(r=rd + J4["cut_gap"], z_above=ZA - J4["cut_gap"] / 2))
        for q in v["parts"]:
            if q["id"] == "ARM_bubon_J4k":
                q["profile"] = (lambda a=arm: j4_drum_profile(a))
        v["visible_sk"] = f"čierny bubon Ø{2 * rd:.1f} × celá hrúbka ruky – vrch ruky"
    return v


def arm_dx(jid, arm="B1"):
    return AR.arm_dx(arm) + VARIANTS[jid]["shift"]


if __name__ == "__main__":
    for a in ("B1", "R"):
        for j in ALL:
            v = variant(j, a)
            print(a, j, v["name_sk"], "dx", v["dx"], [(p["id"], p["role"], p["mat"], os.path.exists(p["stl"])) for p in v["parts"]],
                  v.get("drum_r", ""))
