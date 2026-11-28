"""R5/klb: clearance checks of the joint looks J1..J5 (+ K0) on the arms B1 and R (round stand-in) and, pose-independent
rows only, on the shape agent's N1..N4 (snapshot).  CAD venv (numpy + scipy).  Writes chk_klb5.json.
All joint parts are solids of revolution about the swing axis (or are fixed to the arm), so most checks are POSE-INDEPENDENT
exact (x, r) distances: an arm point keeps its (x, r) over the whole swing.
 A  rotating joint parts (J1 cover 04, J4 collar) vs every static surface near the shoulder (T_bok_L mesh, the variant's plug,
    screws, 05 ring / light ring): (x, r) of static mesh samples -> signed distance to the part's (x, r) profile.
    Rule: >= 0.8 (visible gap rotating part - torso); inside the plug pocket / socket >= 0.3 (sliding)
 B  static joint parts that are solids of revolution (J1 ring 05, J3 light ring = its bounding solid x <= x_cap) vs the arm
    surface (the arm's own opening for the joint excluded): (x, r) of dense arm samples -> distance to the profile.  >= 1.0
 C  swing sweep -45 .. +140.5 of the (holed) arm vs T_bok_L + plug + screws + static joint parts (KD-tree arm SDF, sign from
    the analytic inside test, opening modelled as max(d, hole_r - r)) -> rest / min -45..135 / homing stop +140.5;
    and arm vs T_bok_L only (the white gap) for the comparison with the shape sheets
 D  rotating parts vs the R5/mech C2 stack (snapshot work/snap/stack_snap.py, shifted by the variant's arm shift): static /
    drive parts need >= 0.3; J2 cap back vs the clutch disc back
 E  look numbers: visible black / light length at the front / top / bottom, front-view band, robot width over the arms
usage: chk_klb5.py [J1,J2,..] [--arms B1,R] [--fast]"""
import sys, os, json, math, time
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "work")); sys.path.insert(0, os.path.join(HERE, "work", "snap"))
import numpy as np
from scipy.spatial import cKDTree
import klb5 as K
import arms5 as AR
import stlu
import stack_snap as MS
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4")
import t4_common as C

t0 = time.time()
YA, ZA = K.YA, K.ZA
args = [a for a in sys.argv[1:] if not a.startswith("--")]
ARMS = ["B1", "R"]
if "--arms" in sys.argv:
    ARMS = sys.argv[sys.argv.index("--arms") + 1].split(",")
    args = [a for a in args if a != sys.argv[sys.argv.index("--arms") + 1]]
JIDS = args[0].split(",") if args else list(K.ALL)
FAST = "--fast" in sys.argv
OUT = {}


def where(P):
    P = np.asarray(P, float)
    return dict(xyz=P.round(2).tolist(), r=round(float(np.hypot(P[1] - YA, P[2] - ZA)), 2),
                az=round(float(np.degrees(np.arctan2(P[2] - ZA, P[1] - YA)) % 360), 1))


def near(P, rmax=30.0):
    r_ = np.hypot(P[:, 1] - YA, P[:, 2] - ZA)
    return P[(r_ < rmax) & (P[:, 0] > 36.0)]


TB = stlu.load("/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl")
STB_F = near(stlu.sample(TB, 0.12))
STB = near(stlu.sample(TB, 0.3))
_MESH = {}


def mesh_samples(path, h):
    k = (path, h)
    if k not in _MESH:
        _MESH[k] = near(stlu.sample(stlu.load(path), h))
    return _MESH[k]


def static_samples(v, fine=False, drop_ring=False):
    S = {"T_bok_L": STB_F if fine else STB}
    for p in v["parts"]:
        if p["role"] == "static" and p.get("show", True):
            Q = mesh_samples(p["stl"], 0.1 if fine else 0.3)
            if drop_ring:   # plug ring r <= 6.5 / seat enters the arm opening by design (mech fit) -> not an arm-torso gap
                Q = Q[np.hypot(Q[:, 1] - YA, Q[:, 2] - ZA) > 6.6]
            S[p["id"]] = Q
    return S


def poly_poly(A, B, h=0.05):
    def dens(P):
        pts = []
        for i in range(len(P)):
            p, q = P[i], P[(i + 1) % len(P)]
            n = max(2, int(math.ceil(np.hypot(*(q - p)) / h)))
            t = np.linspace(0, 1, n, endpoint=False)
            pts.append(p + t[:, None] * (q - p))
        return np.concatenate(pts)
    return float(min(K.poly_dist(dens(A), B).min(), K.poly_dist(dens(B), A).min()))


# ------------------------------------------------------------------ arm clouds (local) + world at dx
_ARM = {}


def arm_data(arm):
    if arm not in _ARM:
        h = 0.15
        rows, top, bot = AR.pebble_rows(arm, int(2.2 * AR.L / h), int(2 * math.pi * 17.5 / h))
        Pl = np.concatenate([rows.reshape(-1, 3), [top, bot]])
        rc, _, _ = AR.pebble_rows(arm, int(2.2 * AR.L / 0.5), int(2 * math.pi * 17.5 / 0.5))
        Plc = np.concatenate([rc.reshape(-1, 3), [top, bot]])
        _ARM[arm] = dict(Pl=Pl, tree=cKDTree(Pl, balanced_tree=False, compact_nodes=False),
                         treec=cKDTree(Plc, balanced_tree=False, compact_nodes=False))
    return _ARM[arm]


def arm_world_kept(arm, dx, hole_r):
    """arm surface samples (world, rest) without the inner-half opening region r < hole_r"""
    D = arm_data(arm)
    W = AR.to_world(D["Pl"], arm, dx)
    rA = np.hypot(W[:, 1] - YA, W[:, 2] - ZA)
    inner = D["Pl"][:, 0] < AR.seam_x(arm, np.clip(-D["Pl"][:, 2] / AR.L, 0, 1))
    return W[~(inner & (rA < hole_r))]


def arm_sdf_min(arm, Pw, dx, hole_r):
    D = arm_data(arm)
    Pl = AR.to_local(Pw, arm, dx)
    d, _ = D["treec"].query(Pl, distance_upper_bound=8.0, workers=2)
    d = np.minimum(d, 8.0)
    cand = d <= d.min() + 0.8
    if cand.any():
        df, _ = D["tree"].query(Pl[cand], distance_upper_bound=8.0, workers=2)
        d[cand] = np.minimum(df, 8.0)
    ins = AR.inside_local(arm, Pl)
    if ins.any():
        df, _ = D["tree"].query(Pl[ins], distance_upper_bound=8.0, workers=2)
        d[ins] = np.minimum(df, 8.0)
    d = np.where(ins, -d, d)
    r = np.hypot(Pw[:, 1] - YA, Pw[:, 2] - ZA)
    inner = Pl[:, 0] < AR.seam_x(arm, np.clip(-Pl[:, 2] / AR.L, 0, 1))
    m = inner & (r < hole_r)
    d = np.where(m, np.maximum(d, hole_r - r), d)
    k = int(np.argmin(d))
    return float(d[k]), k


ANG = np.unique(np.r_[np.arange(-45.0, 130.0, 3.0), np.arange(130.0, 141.01, 1.0), 0.0, 135.0, 140.5])


def sweep(arm, dx, hole_r, S, SF):
    W = arm_world_kept(arm, dx, 0.0)[::5]
    per = []
    for a in ANG:
        Ws = AR.swing(W, a)
        lo, hi = Ws.min(0) - 4.0, Ws.max(0) + 4.0
        best = (12.0, None, None)
        for nm, Ss in S.items():
            m = np.all((Ss >= lo) & (Ss <= hi), axis=1)
            if not m.any():
                continue
            Sm = Ss[m]
            dmin, kk = arm_sdf_min(arm, AR.swing(Sm, -a), dx, hole_r)
            if dmin < best[0]:
                best = (dmin, nm, Sm[kk])
        per.append([float(a), best[0], best[1], best[2]])
    for q in per:                                    # refine with fine samples near the coarse minimum
        a, d_, nm_, w_ = q
        if w_ is None or not (a in (0.0, -45.0, 135.0, 140.5) or d_ < 2.0):
            continue
        for nm2, Ss in SF.items():
            m = np.all(np.abs(Ss - w_) < 4.0, axis=1)
            if not m.any():
                continue
            dd, kk = arm_sdf_min(arm, AR.swing(Ss[m], -a), dx, hole_r)
            if dd < q[1]:
                q[1], q[2], q[3] = dd, nm2, Ss[m][kk]
    aa = np.array([q[0] for q in per]); pa = np.array([q[1] for q in per])
    rng = (aa >= -45) & (aa <= 135)
    k2 = int(np.argmin(np.where(rng, pa, 1e9)))
    k0 = int(np.nonzero(aa == 0)[0][0])
    return dict(rest=round(float(pa[k0]), 3), rest_part=per[k0][2], rest_at=where(per[k0][3]) if per[k0][3] is not None else None,
                min_m45_135=round(float(pa[k2]), 3), min_angle=float(aa[k2]), min_part=per[k2][2],
                min_at=where(per[k2][3]) if per[k2][3] is not None else None,
                at_135=round(float(pa[aa == 135][0]), 3), at_140_5=round(float(pa[aa == 140.5][0]), 3))


# ------------------------------------------------------------------ C2 stack (shifted)
def c2_outlines(shift):
    o = MS.build("C2", shift)
    out = []
    for p in o["parts"]:
        P = np.array(p.outline_xr(), float)
        out.append((p.name, p.role, p.kind, P))
    return out, o["meta"]


def visible_len(v, arm, dx, rv):
    """visible length (x) at radius rv for the azimuths front / top / bottom / back: from the torso surface at the socket
    rim (r 14) to the arm's inner face at rv"""
    xs = np.arange(40.0, 70.0, 0.02)
    out = {}
    for nm, a in (("vpredu", 180), ("hore", 90), ("dole", 270), ("vzadu", 0)):
        t = math.radians(a)
        y, z = YA + rv * math.cos(t), ZA + rv * math.sin(t)
        x_t = C.x_surface(YA + K.SOCKET_R * math.cos(t), ZA + K.SOCKET_R * math.sin(t))
        Lq = np.c_[xs, np.full_like(xs, y), np.full_like(xs, z)]
        ins = AR.inside_world(arm, Lq, dx)
        x_arm = float(xs[ins].min()) if ins.any() else float("nan")
        out[nm] = dict(torso_rim_x=round(x_t, 2), arm_face_x=round(x_arm, 2), length=round(x_arm - x_t, 2))
    return out


def robot_width(arm, dx):
    rows, top, bot = AR.pebble_rows(arm, 150, 200)
    W = AR.to_world(rows.reshape(-1, 3), arm, dx)
    return round(2 * float(W[:, 0].max()), 1)


for jid in JIDS:
    OUT[jid] = {}
    for arm in ARMS:
        v = K.variant(jid, arm)
        dx = v["dx"]
        hole = v.get("arm_hole_r") or 7.0
        R = dict(name=v["name_sk"], arm=arm, dx=round(dx, 3), shift=v["shift"], arm_hole_r=round(hole, 2),
                 robot_width=robot_width(arm, dx))
        # ---------------- A: rotating profiles vs static samples
        SF = static_samples(v, fine=True)
        for p in v["parts"]:
            if p["role"] != "rotating" or p.get("profile") is None:
                continue
            prof = p["profile"]()
            res = {}
            for nm, Ss in SF.items():
                Ss = near(Ss, 20.0)
                Ss = Ss[Ss[:, 0] > float(prof[:, 0].min()) - 3.0]
                if not len(Ss):
                    continue
                d = K.poly_dist(K.to_xr(Ss), prof)
                k = int(np.argmin(d))
                rs = np.hypot(Ss[:, 1] - YA, Ss[:, 2] - ZA)
                res[nm] = dict(min=round(float(d[k]), 3), at=where(Ss[k]))
            R["A_" + p["id"]] = res
            print(jid, arm, "A", p["id"], {k_: v_["min"] for k_, v_ in res.items()}, flush=True)
        # ---------------- B: static solids of revolution vs the arm (pose-independent)
        Wk = arm_world_kept(arm, dx, hole)
        XR = K.to_xr(Wk)
        for p in v["parts"]:
            if p["role"] != "static" or p.get("profile") is None or not p.get("show", True):
                continue
            prof = p["profile"]()
            d = K.poly_dist(XR, prof)
            k = int(np.argmin(d))
            R["B_arm_vs_" + p["id"]] = dict(min=round(float(d[k]), 3), at=where(Wk[k]))
            print(jid, arm, "B", p["id"], R["B_arm_vs_" + p["id"]]["min"], flush=True)
        # ---------------- D: C2 stack
        shift = dx + 1.0
        outl, meta = c2_outlines(shift)
        R["D_C2_shift"] = round(shift, 3)
        R["D_C2_screw_tip"] = meta["screw"]
        for p in v["parts"]:
            if p["role"] == "rotating" and p.get("profile") is not None:
                prof = p["profile"]()
                rows = []
                for nm, role, kind, P in outl:
                    if role in ("static", "drive", "torso"):
                        dd = poly_poly(prof, P)
                        rows.append(dict(part=nm, role=role, dist=round(dd, 3), ok=bool(dd >= 0.3 - 1e-6)))
                R["D_" + p["id"] + "_vs_C2"] = sorted(rows, key=lambda q: q["dist"])[:4]
            if p["role"] == "static" and p.get("profile") is not None and p.get("show", True):
                prof = p["profile"]()
                rows = []
                for nm, role, kind, P in outl:
                    if role in ("arm", "drive"):
                        dd = poly_poly(prof, P)
                        rows.append(dict(part=nm, role=role, dist=round(dd, 3), ok=bool(dd >= 0.3 - 1e-6)))
                R["D_" + p["id"] + "_vs_C2"] = sorted(rows, key=lambda q: q["dist"])[:3]
        if jid == "J2":
            cap = stlu.load(K.stl("J2", "ARM_disk_J2", arm)).reshape(-1, 3)
            xr = K.to_xr(cap)
            disc_back = meta["x"]["disc_back"]
            R["D_cap_back_min_x"] = round(float(cap[:, 0].min()), 3)
            R["D_cap_back_vs_C2_disc_back"] = round(float(cap[:, 0].min() - disc_back), 3)
            R["D_cap_outer_max_x"] = round(float(cap[:, 0].max()), 3)
        # ---------------- C: sweep (arms B1 / R only)
        if arm in ("B1", "R") and not FAST:
            S = static_samples(v, drop_ring=True)
            SFR = static_samples(v, fine=True, drop_ring=True)
            R["C_sweep_all_static"] = sweep(arm, dx, hole, S, SFR)
            R["C_sweep_white_T_bok_L"] = sweep(arm, dx, hole, {"T_bok_L": STB}, {"T_bok_L": STB_F})
            print(jid, arm, "C", {k_: R["C_sweep_all_static"][k_] for k_ in ("rest", "rest_part", "min_m45_135", "min_angle", "min_part", "at_140_5")},
                  "white", {k_: R["C_sweep_white_T_bok_L"][k_] for k_ in ("rest", "min_m45_135", "at_140_5")}, f"{time.time() - t0:.0f}s",
                  flush=True)
        # ---------------- E: look
        rv = {"K0": 6.5, "J1": 13.2, "J2": 6.5, "J3": 12.4, "J4": 11.0, "J5": 6.5}.get(jid, 6.5)
        R["E_visible_at_r"] = rv
        R["E_visible"] = visible_len(v, arm, dx, rv)
        OUT[jid][arm] = R
    print(jid, "done", f"{time.time() - t0:.0f}s", flush=True)

p = os.path.join(HERE, "chk_klb5.json")
old = json.load(open(p)) if os.path.exists(p) else {}
for j, d in OUT.items():
    old.setdefault(j, {}).update(d)
json.dump(old, open(p, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
print("done", f"{time.time() - t0:.0f}s")
