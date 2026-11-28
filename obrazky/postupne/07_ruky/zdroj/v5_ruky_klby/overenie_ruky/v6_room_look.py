"""Verifier R5: (1) joint room = largest coaxial disc (about the shoulder axis, left arm at rest) whose whole rim keeps a
Euclidean wall >= 1.2 to the arm skin (own dense skin + inside test; room_c.py uses the analytic inset instead), and the x range
at r 9.5; (2) front-view silhouette width at the axis height z -17 and side-view width; (3) half_rows sanity for renders."""
import sys, json
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar"); import variants_c as VC
L = 72.0; YA, ZA = 3.0, -17.0


def surf(vid, u, th):
    c, ti, to, w, ni, no = [np.asarray(a, float) for a in VC.section(vid, u)]
    cs, sn = np.cos(th), np.sin(th)
    se = lambda t, n: ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * u + 0 * th], -1)


OUT = {}
th = np.linspace(0, 2 * np.pi, 360, endpoint=False)
for vid in ("P", "B1", "N1", "N2", "N3", "N4"):
    U, TH = np.meshgrid(np.linspace(0.0005, 0.6, 1400), np.linspace(-np.pi, np.pi, 1100, endpoint=False), indexing="ij")
    S = surf(vid, U.ravel(), TH.ravel()); tr = cKDTree(S)
    xs = np.arange(50.0, 72.0, 0.05)
    best = None; rng95 = None
    for r in np.arange(9.0, 15.01, 0.25):
        okx = []
        for x in xs:
            P = np.c_[np.full_like(th, x), YA + r * np.cos(th), ZA + r * np.sin(th)]
            Q = VC.to_local(P, vid)
            ins = VC.inside_local(vid, Q)
            if not ins.all():
                okx.append(False); continue
            d, _ = tr.query(Q, distance_upper_bound=1.2)
            okx.append(bool(np.isinf(d).all()))
        okx = np.array(okx)
        if okx.any():
            best = float(r)
            if abs(r - 9.5) < 1e-9:
                rng95 = [round(float(xs[okx].min()), 2), round(float(xs[okx].max()), 2)]
    # silhouettes (world, rest)
    Uf, THf = np.meshgrid(np.linspace(0.001, 0.999, 900), np.linspace(-np.pi, np.pi, 900, endpoint=False), indexing="ij")
    W = VC.to_world(surf(vid, Uf.ravel(), THf.ravel()), vid)
    m = np.abs(W[:, 2] + 17.0) < 0.15
    look = dict(front_width_z17=round(float(W[m, 0].max() - W[m, 0].min()), 2), side_width_z17=round(float(W[m, 1].max() - W[m, 1].min()), 2))
    for z in (-30.0, -45.0, -60.0):
        m = np.abs(W[:, 2] - z) < 0.15
        look[f"front_width_z{int(z)}"] = round(float(W[m, 0].max() - W[m, 0].min()), 2)
        look[f"side_width_z{int(z)}"] = round(float(W[m, 1].max() - W[m, 1].min()), 2)
    # half rows sanity
    hr = {}
    for h in ("vonk", "vnut"):
        R_, a, b = VC.half_rows(vid, h)
        z = R_[:, 0, 2]
        hr[h] = dict(rows=int(len(R_)), finite=bool(np.isfinite(R_).all()), z_monotone=bool(np.all(np.diff(z) < 0)),
                     z_range=[round(float(z.min()), 2), round(float(z.max()), 2)])
    OUT[vid] = dict(max_disc_r_wall1p2_euclid=best, x_range_r9p5=rng95, look=look, half_rows=hr)
    print(vid, OUT[vid], flush=True)
json.dump(OUT, open("out/v6_room_look.json", "w"), indent=1)
