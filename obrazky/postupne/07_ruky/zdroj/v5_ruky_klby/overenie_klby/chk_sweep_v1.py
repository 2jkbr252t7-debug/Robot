"""Independent clearance sweep for the R5 joint looks.  usage: chk_sweep.py [K0,J1,...] [--arms B1,R] [--step 1]
For every variant x arm:
  S1 arm (with its opening) vs every static part (T_bok_L mesh, plug, screws, ring 05 / light ring) and vs the analytic torso
     exterior (r >= 14 from the axis) over -51 .. +140.5 deg in `step` deg (+ 135, 135.5, 140.5): rest, min -45..135, 140.5, -51
  S2 rotating joint parts (J1 cover 04, J4 collar, J2 disc) vs every static mesh over the same angles (mesh vs mesh samples)
  S3 rotating joint parts vs the arm skin at rest (rigid pair): points of the part inside arm material / outside the arm
Writes out/sweep_<J>_<arm>.json"""
import sys, os, json, math, time
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
from scipy.spatial import cKDTree
import vc
from vc import K, AR, YA, ZA

args = [a for a in sys.argv[1:] if not a.startswith("--")]
ARMS = ["B1", "R"]
STEP = 1.0
if "--arms" in sys.argv:
    ARMS = sys.argv[sys.argv.index("--arms") + 1].split(","); args = [a for a in args if a != sys.argv[sys.argv.index("--arms") + 1]]
if "--step" in sys.argv:
    STEP = float(sys.argv[sys.argv.index("--step") + 1]); args = [a for a in args if a != sys.argv[sys.argv.index("--step") + 1]]
JIDS = args[0].split(",") if args else list(K.ALL)
OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
ANG = np.unique(np.r_[np.arange(-51.0, 140.01, STEP), -45.0, 0.0, 130.0, 135.0, 135.5, 140.5])
t0 = time.time()

TB = vc.load(vc.TB_PATH)
_S = {}


def samp(path, h):
    k = (path, h)
    if k not in _S:
        P = vc.sample(vc.load(path), h)
        r = np.hypot(P[:, 1] - YA, P[:, 2] - ZA)
        _S[k] = P[(P[:, 0] > 30.0) & (r < 80.0)]
    return _S[k]


TBS = samp(vc.TB_PATH, 0.1)
TOR = vc.torso_cloud(0.16)


def lb_filter(arm_xr_tree, P, lim):
    d, _ = arm_xr_tree.query(vc.xr(P), workers=2, distance_upper_bound=lim)
    return P[np.isfinite(d)]


def where(P):
    return dict(xyz=np.round(P, 2).tolist(), r=round(float(np.hypot(P[1] - YA, P[2] - ZA)), 2), az=round(float(vc.az(P[None])[0]), 1))


def run(jid, arm):
    v = K.variant(jid, arm)
    dx = v["dx"]
    hole = v.get("arm_hole_r") or 7.0
    sdf = vc.ArmSDF(arm, dx, hole, 0.12)
    axr = cKDTree(vc.xr(sdf.W), balanced_tree=False, compact_nodes=False)
    res = dict(jid=jid, arm=arm, dx=dx, hole_r=hole, width=round(vc.robot_width(arm, dx), 2))
    # ---------------- static sets
    stat = {"T_bok_L": lb_filter(axr, TBS, 7.0), "torso_analytic": lb_filter(axr, TOR, 7.0)}
    for p in v["parts"]:
        if p["role"] == "static" and p.get("show", True):
            stat[p["id"]] = lb_filter(axr, samp(p["stl"], 0.06), 7.0)
    res["n_static"] = {k: int(len(q)) for k, q in stat.items()}
    # ---------------- S1 sweep
    per = {k: [] for k in stat}
    for a in ANG:
        for k, Q in stat.items():
            if not len(Q):
                per[k].append((a, 99.0, None, 0)); continue
            Qa = vc.swing(Q, -a)                  # static points in the arm's rest frame
            s, i, inhole = sdf.signed(Qa)
            s = np.where(inhole, 99.0, s)         # points in the joint bore (inside the arm envelope) = stack business
            j = int(np.argmin(s))
            per[k].append((a, float(s[j]), Q[j], int(inhole.sum())))
    S1 = {}
    for k, rows in per.items():
        aa = np.array([r[0] for r in rows]); dd = np.array([r[1] for r in rows])
        rng = (aa >= -45) & (aa <= 135)
        j = int(np.argmin(np.where(rng, dd, 1e9)))
        j0 = int(np.nonzero(aa == 0)[0][0]); j140 = int(np.nonzero(aa == 140.5)[0][0]); jm51 = int(np.nonzero(aa == -51)[0][0])
        jall = int(np.argmin(dd))
        S1[k] = dict(rest=round(dd[j0], 3), min_m45_135=round(dd[j], 3), at_deg=float(aa[j]),
                     at=where(rows[j][2]) if rows[j][2] is not None else None,
                     at_135=round(float(dd[aa == 135][0]), 3), at_140_5=round(dd[j140], 3), at_m51=round(dd[jm51], 3),
                     min_all=round(dd[jall], 3), min_all_deg=float(aa[jall]), in_bore_pts=int(max(r[3] for r in rows)))
    res["S1_arm_vs_static"] = S1
    # white gap (T_bok_L + analytic torso) and all-static minimum
    def comb(keys):
        out = {}
        for f in ("rest", "min_m45_135", "at_140_5", "at_m51"):
            out[f] = min(S1[k][f] for k in keys if k in S1)
        return out
    res["white_gap"] = comb(["T_bok_L", "torso_analytic"])
    res["all_static"] = comb(list(S1))
    # ---------------- S2 rotating parts vs static meshes
    S2 = {}
    rot = [p for p in v["parts"] if p["role"] == "rotating"]
    for p in rot:
        Pm = vc.sample(vc.load(p["stl"]), 0.08)
        S2[p["id"]] = {}
        for k in list(stat) + []:
            if k == "torso_analytic":
                continue
            src = TBS if k == "T_bok_L" else samp(dict((q["id"], q["stl"]) for q in v["parts"])[k], 0.06)
            rr = np.hypot(src[:, 1] - YA, src[:, 2] - ZA)
            src = src[(rr < 30) & (src[:, 0] > Pm[:, 0].min() - 8)]
            if not len(src):
                continue
            tr = cKDTree(src, balanced_tree=False, compact_nodes=False)
            best = (1e9, None, None)
            for a in ANG[::5]:
                d, i = tr.query(vc.swing(Pm, a), workers=2, distance_upper_bound=6.0)
                d = np.where(np.isfinite(d), d, 6.0)
                j = int(np.argmin(d))
                if d[j] < best[0]:
                    best = (float(d[j]), float(a), src[min(i[j], len(src) - 1)])
            S2[p["id"]][k] = dict(min=round(best[0], 3), deg=best[1], at=where(best[2]))
        # ---------------- S3 rigid pair with the arm at rest: material overlap / exposure
        Ql = AR.to_local(Pm, arm, dx)
        ins = AR.inside_world(arm, Pm, dx)
        r = np.hypot(Pm[:, 1] - YA, Pm[:, 2] - ZA)
        inner = vc.arm_inner_mask(arm, Ql)
        S2[p["id"]]["_S3"] = dict(frac_inside_envelope=round(float(ins.mean()), 3),
                                  x_inside=[round(float(Pm[ins, 0].min()), 2), round(float(Pm[ins, 0].max()), 2)] if ins.any() else None,
                                  x_part=[round(float(Pm[:, 0].min()), 3), round(float(Pm[:, 0].max()), 3)],
                                  r_part=[round(float(r.min()), 3), round(float(r.max()), 3)])
    res["S2_rotating_vs_static"] = S2
    return res


ALLRES = {}
for jid in JIDS:
    for arm in ARMS:
        R = run(jid, arm)
        ALLRES[f"{jid}_{arm}"] = R
        json.dump(R, open(os.path.join(OUT, f"sweep_{jid}_{arm}.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        wg, al = R["white_gap"], R["all_static"]
        print(f"{jid:3s} {arm:2s} dx {R['dx']:+.1f} width {R['width']:.1f} | white rest {wg['rest']:.3f} min {wg['min_m45_135']:.3f} "
              f"140.5 {wg['at_140_5']:.3f} -51 {wg['at_m51']:.3f} | all-static rest {al['rest']:.3f} min {al['min_m45_135']:.3f} "
              f"140.5 {al['at_140_5']:.3f} | {time.time() - t0:.0f}s", flush=True)
        for k, q in R["S1_arm_vs_static"].items():
            print(f"     S1 {k:18s} rest {q['rest']:7.3f} min {q['min_m45_135']:7.3f} @{q['at_deg']:6.1f} 140.5 {q['at_140_5']:7.3f} "
                  f"-51 {q['at_m51']:7.3f} bore {q['in_bore_pts']}", flush=True)
        for pid, rows in R["S2_rotating_vs_static"].items():
            print("     S2", pid, {k: (q["min"] if "min" in q else q) for k, q in rows.items()}, flush=True)
print("done", f"{time.time() - t0:.0f}s")
