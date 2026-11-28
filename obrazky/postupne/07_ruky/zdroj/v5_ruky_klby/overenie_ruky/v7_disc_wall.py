"""Verifier R5: own Euclidean walls of the C2 drive parts / arm parts to the arm skin (param-surface skin, split at the seam),
independent of fit_c's ray-bisection cloud.  Wall = distance to the skin of the half the point is nearest to; reported for
the parts that govern (DRV_unasac, magnets, BRG_6700_vonk inner side, M8 washer)."""
import sys, json
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar"); import variants_c as VC
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/mech"); import stack as ST
L = 72.0


def surf(vid, u, th):
    c, ti, to, w, ni, no = [np.asarray(a, float) for a in VC.section(vid, u)]
    cs, sn = np.cos(th), np.sin(th)
    se = lambda t, n: ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * u + 0 * th], -1)


st = ST.build("C2", 0.0)
OUT = {}
for vid in ("B1", "N1", "N2", "N3", "N4"):
    U, TH = np.meshgrid(np.linspace(0.02, 0.5, 1300), np.linspace(-np.pi, np.pi, 1300, endpoint=False), indexing="ij")
    S = surf(vid, U.ravel(), TH.ravel())
    outer = S[:, 0] >= np.asarray(VC.seam_x(vid, -S[:, 2] / L), float)
    to_, ti_ = cKDTree(S[outer]), cKDTree(S[~outer])
    R = {}
    for p in st["parts"]:
        if p.name not in ("DRV_unasac", "BRG_6700_vonk", "ARM_podlozka_M8") and not p.name.startswith("DRV_magnet"):
            continue
        Q = VC.to_local(p.surface(0.15), vid)
        ins = VC.inside_local(vid, Q)
        do, _ = to_.query(Q, distance_upper_bound=4.0); di, _ = ti_.query(Q, distance_upper_bound=4.0)
        do = np.minimum(do, 4.0); di = np.minimum(di, 4.0)
        R[p.name] = dict(outside_pts=int((~ins).sum()), wall_out=round(float(do.min()), 3), wall_in=round(float(di.min()), 3),
                         req=(p.req_out, p.req_in))
    OUT[vid] = R
    d = R["DRV_unasac"]; mg = min(v["wall_out"] for k, v in R.items() if k.startswith("DRV_magnet"))
    print(vid, "DRV out/in", d["wall_out"], d["wall_in"], "pts out", d["outside_pts"], "| magnets min out", mg,
          "| 6700 outer ring in", R["BRG_6700_vonk"]["wall_in"], "| M8 washer out/in", R["ARM_podlozka_M8"]["wall_out"], R["ARM_podlozka_M8"]["wall_in"], flush=True)
json.dump(OUT, open("out/v7_disc_wall.json", "w"), indent=1)
