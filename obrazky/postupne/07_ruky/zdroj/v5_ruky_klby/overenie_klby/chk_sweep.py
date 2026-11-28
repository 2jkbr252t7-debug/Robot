"""Independent clearance sweep for the R5 joint looks.  usage: chk_sweep.py [K0,J1,...] [--arms B1,R] [--step 1]
For every variant x arm:
  S1 arm (with its opening, signed: penetration < 0) vs every static part (T_bok_L mesh, plug, screws, ring 05 / light ring)
     and vs the analytic torso exterior (r >= 14 from the axis) over -51 .. +140.5 deg in `step` deg (+ 135, 135.5, 140.5).
     Exact pruning: the (x, r) distance of a static point to the arm's (x, r) footprint is a lower bound of its 3-D distance
     in EVERY pose, so the sweep only needs points with that bound below the part's rest distance.
  S2 rotating joint parts (solids of revolution: J1 cover 04, J4 collar) vs every static mesh: (x, r) distance (exact for a
     solid of revolution, pose-independent) from the dense mesh samples.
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
OUT = os.path.join(HERE, os.environ.get("SWEEP_OUT", "out")); os.makedirs(OUT, exist_ok=True)
ANG = np.unique(np.r_[np.arange(-51.0, 140.01, STEP), -45.0, 0.0, 130.0, 135.0, 135.5, 140.5])
t0 = time.time()
KD = dict(balanced_tree=False, compact_nodes=False)
_S = {}


def samp(path, h):
    k = (path, h)
    if k not in _S:
        P = vc.sample(vc.load(path), h)
        r = np.hypot(P[:, 1] - YA, P[:, 2] - ZA)
        _S[k] = P[(P[:, 0] > 30.0) & (r < 80.0)]
    return _S[k]


TBS = samp(vc.TB_PATH, 0.25)          # coarse (sweep) ...
TBF = samp(vc.TB_PATH, 0.06)          # ... and fine (refinement near every coarse minimum)
TOR = vc.torso_cloud(0.25)
TORF = vc.torso_cloud(0.08)
print("static samples", len(TBS), len(TOR), f"{time.time() - t0:.0f}s", flush=True)


def where(P):
    return dict(xyz=np.round(P, 2).tolist(), r=round(float(np.hypot(P[1] - YA, P[2] - ZA)), 2), az=round(float(vc.az(P[None])[0]), 1))


def run(jid, arm):
    v = K.variant(jid, arm)
    dx = v["dx"]
    hole = v.get("arm_hole_r") or 7.0
    sdf = vc.ArmSDF(arm, dx, hole, 0.12)
    axr = cKDTree(vc.xr(sdf.W), **KD)
    res = dict(jid=jid, arm=arm, dx=dx, hole_r=hole, width=round(vc.robot_width(arm, dx), 2))
    stat = {"T_bok_L": TBS, "torso_analytic": TOR}
    fine = {"T_bok_L": TBF, "torso_analytic": TORF}
    for p in v["parts"]:
        if p["role"] == "static" and p.get("show", True):
            # the plug ring / seat (r <= 6.6) passes through the arm opening by design (0.5 to the r 7 rim, sliding rule) ->
            # reported by the stack check, not as an arm-torso gap
            dr = (lambda P: P[np.hypot(P[:, 1] - YA, P[:, 2] - ZA) > 6.6]) if p["id"].startswith("PLG_zatka") else (lambda P: P)
            stat[p["id"]] = dr(samp(p["stl"], 0.2))
            fine[p["id"]] = dr(samp(p["stl"], 0.05))
    S1 = {}
    for k, Q in stat.items():
        lb, _ = axr.query(vc.xr(Q), workers=2, distance_upper_bound=12.0)
        Q0 = Q[lb < 12.0]; lb0 = lb[lb < 12.0]
        if not len(Q0) or k not in fine:
            S1[k] = dict(rest=None); continue
        F = fine[k]
        lbf, _ = axr.query(vc.xr(F), workers=2, distance_upper_bound=12.0)
        F = F[lbf < 12.0]; lbf = lbf[lbf < 12.0]
        ftree = cKDTree(F, **KD)

        def refine(a, Qbest, dcoarse):
            """fine samples within 1.6 mm of the coarse minimum (rest frame of the static part), exact signed distance"""
            idx = ftree.query_ball_point(Qbest, 1.6)
            if not idx:
                return dcoarse, Qbest
            Fl = F[idx]
            ss, ii, ib = sdf.signed(vc.swing(Fl, -a) if a != 0.0 else Fl)
            ss = np.where(ib, 99.0, ss)
            j = int(np.argmin(ss))
            return (float(ss[j]), Fl[j]) if ss[j] < dcoarse else (dcoarse, Qbest)
        s, i, inb = sdf.signed(Q0)
        s = np.where(inb, 99.0, s)                 # in the joint bore inside the arm envelope = stack business
        j0 = int(np.argmin(s))
        d_rest, q_rest = refine(0.0, Q0[j0], float(s[j0]))
        keep = lb0 < d_rest + 0.3                  # coarse spacing margin
        Qs = Q0[keep]
        rows = []
        for a in ANG:
            if a == 0.0:
                rows.append((a, d_rest, q_rest, int(inb.sum()))); continue
            Qa = vc.swing(Qs, -a)
            ss, ii, ib = sdf.signed(Qa)
            ss = np.where(ib, 99.0, ss)
            j = int(np.argmin(ss))
            dd_, qq_ = refine(a, Qs[j], float(ss[j]))
            rows.append((a, dd_, qq_, int(ib.sum())))
        aa = np.array([r[0] for r in rows]); dd = np.array([r[1] for r in rows])
        rng = (aa >= -45) & (aa <= 135)
        j = int(np.argmin(np.where(rng, dd, 1e9)))
        jall = int(np.argmin(dd))
        S1[k] = dict(rest=round(d_rest, 3), rest_at=where(Q0[j0]), min_m45_135=round(float(dd[j]), 3), at_deg=float(aa[j]),
                     at=where(rows[j][2]), at_135=round(float(dd[aa == 135][0]), 3),
                     at_140_5=round(float(dd[aa == 140.5][0]), 3), at_m51=round(float(dd[aa == -51][0]), 3),
                     min_all=round(float(dd[jall]), 3), min_all_deg=float(aa[jall]), n_pts_rest=int(len(Q0)), n_pts_sweep=int(len(Qs)),
                     bore_pts=int(max(r[3] for r in rows)))
    res["S1_arm_vs_static"] = S1

    def comb(keys):
        out = {}
        for f in ("rest", "min_m45_135", "at_135", "at_140_5", "at_m51"):
            vals = [S1[k][f] for k in keys if k in S1 and S1[k].get(f) is not None]
            out[f] = min(vals) if vals else None
        return out
    res["white_gap"] = comb(["T_bok_L", "torso_analytic"])
    res["all_static"] = comb(list(S1))
    # ---------------- S2 rotating solids of revolution vs static meshes: exact (x, r) distance
    S2 = {}
    for p in v["parts"]:
        if p["role"] != "rotating" or p.get("profile") is None:
            continue
        Pm = vc.sample(vc.load(p["stl"]), 0.05)
        xr_p = vc.xr(Pm)
        prof = p["profile"]()
        asym = float(np.abs(K.poly_dist(xr_p[::50], prof)).max())
        tr = cKDTree(xr_p, **KD)
        S2[p["id"]] = dict(mesh_vs_profile_max=round(asym, 3))
        for k, Q in fine.items():
            if k == "torso_analytic":
                continue
            Qn = Q[(Q[:, 0] > xr_p[:, 0].min() - 4) & (np.hypot(Q[:, 1] - YA, Q[:, 2] - ZA) < xr_p[:, 1].max() + 4)]
            if not len(Qn):
                continue
            d, i = tr.query(vc.xr(Qn), workers=2)
            jj = np.argsort(d)[:2000]
            sd = K.poly_dist(vc.xr(Qn[jj]), prof)
            j = int(np.argmin(d))
            S2[p["id"]][k] = dict(min=round(float(d[j]), 3), at=where(Qn[j]), inside_profile=int((sd < -0.02).sum()))
    res["S2_rotating_vs_static"] = S2
    return res


for jid in JIDS:
    for arm in ARMS:
        R = run(jid, arm)
        json.dump(R, open(os.path.join(OUT, f"sweep_{jid}_{arm}.json"), "w"), indent=1,
                  default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        wg, al = R["white_gap"], R["all_static"]
        print(f"{jid:3s} {arm:2s} dx {R['dx']:+.1f} width {R['width']:.1f} | white rest {wg['rest']:.3f} min {wg['min_m45_135']:.3f} "
              f"140.5 {wg['at_140_5']:.3f} -51 {wg['at_m51']:.3f} | all-static rest {al['rest']:.3f} min {al['min_m45_135']:.3f} "
              f"140.5 {al['at_140_5']:.3f} | {time.time() - t0:.0f}s", flush=True)
        for k, q in R["S1_arm_vs_static"].items():
            if q.get("rest") is None:
                continue
            print(f"     S1 {k:18s} rest {q['rest']:7.3f} min {q['min_m45_135']:7.3f} @{q['at_deg']:6.1f} 135 {q['at_135']:7.3f} 140.5 {q['at_140_5']:7.3f} "
                  f"-51 {q['at_m51']:7.3f} pts {q['n_pts_rest']}/{q['n_pts_sweep']} bore {q['bore_pts']}", flush=True)
        for pid, rows in R["S2_rotating_vs_static"].items():
            print("     S2", pid, {k: (q["min"], q.get("inside_profile")) if isinstance(q, dict) else q for k, q in rows.items()}, flush=True)
print("done", f"{time.time() - t0:.0f}s")
