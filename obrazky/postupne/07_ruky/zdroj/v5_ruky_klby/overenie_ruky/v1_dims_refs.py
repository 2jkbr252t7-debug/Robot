"""Verifier R5: (1) thickness / width from inside_local by ray bisection (independent of section()),
(2) P == R3 '0', B1 == R4 'B1' (own comparisons), (3) param surface == pebble_rows == inside_local boundary,
(4) robot width (max world x of the left arm at rest, local refinement), (5) inner face at u .22/.41 vs T3."""
import sys, json, math
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar")
import variants_c as VC
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar"); import variants as R3
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/tvar"); import variants_b as R4
from scipy.optimize import minimize

OUT = {}
L = 72.0

def surf(vid, u, th):
    """parametric surface point (local) from section(): generic for P / B1 (no REV / LIP) / N"""
    c, ti, to, w, ni, no = [np.asarray(a, float) for a in VC.section(vid, u)]
    th = np.asarray(th, float)
    cs, sn = np.cos(th), np.sin(th)
    def se(t, n):
        return ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * np.asarray(u, float) + 0 * th], -1)

def extents_bisect(vid, u, nray=720):
    """x / y extents of the section at u from inside_local only (rays from an interior point found by grid search)"""
    z = -L * u
    gx = np.arange(-25, 25, 0.25); gy = np.arange(-20, 20, 0.25)
    X, Y = np.meshgrid(gx, gy); P = np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)]
    ins = VC.inside_local(vid, P)
    if not ins.any():
        return None
    C = P[ins].mean(0)
    th = np.linspace(0, 2 * np.pi, nray, endpoint=False)
    D = np.c_[np.cos(th), np.sin(th), np.zeros_like(th)]
    lo = np.zeros(nray); hi = np.full(nray, 40.0)
    for _ in range(40):
        m = 0.5 * (lo + hi); ok = VC.inside_local(vid, C + D * m[:, None])
        lo = np.where(ok, m, lo); hi = np.where(ok, hi, m)
    B = C + D * lo[:, None]
    return B[:, 0].min(), B[:, 0].max(), B[:, 1].min(), B[:, 1].max()

res = {}
us = np.linspace(0.005, 0.995, 397)
for vid in ("P", "B1", "N1", "N2", "N3", "N4", "X1"):
    E = np.array([extents_bisect(vid, u) for u in us])
    T = E[:, 1] - E[:, 0]; W = E[:, 3] - E[:, 2]
    k = int(T.argmax()); kw = int(W.argmax())
    # refine maxima locally
    def negT(u):
        e = extents_bisect(vid, float(np.clip(u, 0.01, 0.99)), 360); return -(e[1] - e[0])
    def negW(u):
        e = extents_bisect(vid, float(np.clip(u, 0.01, 0.99)), 1440); return -(e[3] - e[2])
    ut = minimize(lambda x: negT(x[0]), [us[k]], method="Nelder-Mead", options=dict(xatol=1e-4, fatol=1e-4)).x[0]
    uw = minimize(lambda x: negW(x[0]), [us[kw]], method="Nelder-Mead", options=dict(xatol=1e-4, fatol=1e-4)).x[0]
    Tm, Wm = -negT(ut), -negW(uw)
    e22 = extents_bisect(vid, 0.22)
    res[vid] = dict(thickness_max=round(Tm, 3), at_u=round(float(ut), 3), width_max=round(Wm, 3), w_at_u=round(float(uw), 3),
                    ratio=round(Tm / Wm, 3), T_022=round(e22[1] - e22[0], 3), W_022=round(e22[3] - e22[2], 3),
                    inner_face_022=round(e22[0], 3),
                    inner_face_041_on_cl=round(float(VC.faces(vid, 0.41)[0]), 3), T3_inner_041=round(-float(R3._base(0.41)[1]), 3))
    print(vid, res[vid], flush=True)
OUT["dims"] = res

# ---------------------------------------------------------------- P == R3 '0', B1 == R4 'B1'
rng = np.random.default_rng(11)
ref = {}
for vid, mod, rid in (("P", R3, "0"), ("B1", R4, "B1")):
    d = {}
    u = np.linspace(0, 1, 5001)
    d["section_maxdev"] = max(float(np.max(np.abs(np.asarray(a, float) - np.asarray(b, float))))
                              for a, b in zip(mod.section(rid, u), VC.section(vid, u)))
    Pt = np.c_[rng.uniform(-20, 20, 400000), rng.uniform(-20, 20, 400000), rng.uniform(-74, 2, 400000)]
    d["inside_mismatch"] = int((mod.inside_local(rid, Pt) != VC.inside_local(vid, Pt)).sum())
    d["inside_mismatch_inset1.2"] = int((mod.inside_local(rid, Pt, 1.2) != VC.inside_local(vid, Pt, 1.2)).sum())
    a = mod.pebble_rows(rid, 120, 160); b = VC.pebble_rows(vid, 120, 160)
    d["rows_maxdev"] = max(float(np.abs(np.asarray(x) - np.asarray(y)).max()) for x, y in zip(a, b))
    for h in ("vonk", "vnut"):
        a = mod.half_rows(rid, h); b = VC.half_rows(vid, h)
        d[f"half_{h}_maxdev"] = max(float(np.abs(np.asarray(x) - np.asarray(y)).max()) for x, y in zip(a, b))
    p0, n0 = mod.tip_plane_local(rid); p1, n1 = VC.tip_plane_local(vid)
    d["tip_maxdev"] = float(max(np.abs(p0 - p1).max(), np.abs(n0 - n1).max()))
    Q = Pt[:1000]
    d["to_world_default_maxdev"] = float(np.abs(mod.to_world(Q, rid, -1.0) - VC.to_world(Q, vid)).max())
    d["to_world_right_maxdev"] = float(np.abs(mod.to_world(Q, rid, -1.0, -1) - VC.to_world(Q, vid, None, -1)).max())
    d["to_local_maxdev"] = float(np.abs(mod.to_local(Q, rid, -1.0) - VC.to_local(Q, vid)).max())
    d["profile_maxdev"] = max(float(np.max(np.abs(np.asarray(a, float) - np.asarray(b, float)))) for a, b in zip(mod.profile(rid, u), VC.profile(vid, u)))
    if mod is R4:
        d["half_widths_maxdev"] = max(float(np.max(np.abs(np.asarray(a) - np.asarray(b)))) for a, b in zip(R4.half_widths(rid, u), VC.half_widths(vid, u)))
    d["arm_dx"] = VC.arm_dx(vid)
    ref[vid] = d
    print(vid, d, flush=True)
OUT["refs"] = ref

# ---------------------------------------------------------------- consistency: param surface vs pebble_rows vs inside_local
cons = {}
for vid in ("P", "B1", "N1", "N2", "N3", "N4"):
    rows, top, bot = VC.pebble_rows(vid, 200, 240)
    us_ = VC.stations(200); th = np.linspace(0, 2 * np.pi, 240, endpoint=False)
    S = np.array([surf(vid, uu, th) for uu in us_])
    dev = float(np.abs(S - rows).max())
    Pm = rows.reshape(-1, 3)
    # inside test just inside / outside the surface along the radial direction from the seam point
    c = VC.seam_x(vid, -Pm[:, 2] / L)
    D = Pm - np.c_[c, np.zeros(len(Pm)), Pm[:, 2]]; D /= np.linalg.norm(D, axis=1)[:, None]
    m = (-Pm[:, 2] / L > 0.01) & (-Pm[:, 2] / L < 0.99)
    a_in = VC.inside_local(vid, Pm[m] - 0.01 * D[m]).mean(); a_out = (~VC.inside_local(vid, Pm[m] + 0.01 * D[m])).mean()
    cons[vid] = {"param_vs_rows": dev, "frac_inside_at_-0.01": round(float(a_in), 5), "frac_outside_at_+0.01": round(float(a_out), 5)}
    print(vid, cons[vid], flush=True)
OUT["consistency"] = cons

# ---------------------------------------------------------------- robot width + innermost x (left arm at rest, world)
wd = {}
for vid in ("P", "B1", "N1", "N2", "N3", "N4", "X1"):
    dx = VC.arm_dx(vid)
    U, TH = np.meshgrid(np.linspace(0.001, 0.999, 700), np.linspace(-np.pi, np.pi, 720, endpoint=False), indexing="ij")
    S = surf(vid, U.ravel(), TH.ravel())
    Wd = VC.to_world(S, vid, dx)
    j = int(Wd[:, 0].argmax()); i = int(Wd[:, 0].argmin())
    f = lambda x: -float(VC.to_world(surf(vid, np.clip(x[0], 1e-4, 1 - 1e-4), x[1])[None], vid, dx)[0, 0])
    o = minimize(f, [U.ravel()[j], TH.ravel()[j]], method="Nelder-Mead", options=dict(xatol=1e-6, fatol=1e-6))
    g = lambda x: float(VC.to_world(surf(vid, np.clip(x[0], 1e-4, 1 - 1e-4), x[1])[None], vid, dx)[0, 0])
    o2 = minimize(g, [U.ravel()[i], TH.ravel()[i]], method="Nelder-Mead", options=dict(xatol=1e-6, fatol=1e-6))
    # right arm mirror check
    Wr = VC.to_world(S, vid, dx, -1)
    wd[vid] = dict(outer_x=round(-o.fun, 3), outer_u=round(float(o.x[0]), 3), robot_width=round(-2 * o.fun, 2),
                   right_min_x=round(float(Wr[:, 0].min()), 3), innermost_x=round(o2.fun, 3), innermost_u=round(float(o2.x[0]), 3),
                   z_range=[round(float(Wd[:, 2].min()), 2), round(float(Wd[:, 2].max()), 2)],
                   y_range=[round(float(Wd[:, 1].min()), 2), round(float(Wd[:, 1].max()), 2)],
                   overhang_vs_base_146_per_side=round(-o.fun - 73.0, 2))
    print(vid, wd[vid], flush=True)
OUT["width"] = wd
json.dump(OUT, open("out/v1_dims_refs.json", "w"), indent=1)
print("done")
