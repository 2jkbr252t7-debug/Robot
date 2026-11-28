"""Verifier R5: smoothness (no creases) of the variants_c arm surfaces.
(a) profiles T(u), W(u), c(u), inner / outer face lines: max |second difference| ratio between two resolutions (a kink makes
    the discrete 2nd derivative grow ~1/h; smooth -> converges), and the max slope jump between neighbouring cells.
(b) surface normals: max angle between neighbouring normals divided by their distance (discrete curvature) at two grid
    resolutions; a crease shows up as a value that doubles when the grid is refined 2x.  Ends (u < 0.01, u > 0.99) excluded.
(c) section exponents >= 2 everywhere (n < 2 gives a pointed side), monotone blend."""
import sys, json
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar"); import variants_c as VC
L = 72.0


def surf(vid, u, th):
    c, ti, to, w, ni, no = [np.asarray(a, float) for a in VC.section(vid, u)]
    cs, sn = np.cos(th), np.sin(th)
    se = lambda t, n: ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * u + 0 * th], -1)


def curv(vid, nu, nt, u0=0.01, u1=0.99):
    U, TH = np.meshgrid(np.linspace(u0, u1, nu), np.linspace(-np.pi, np.pi, nt, endpoint=False), indexing="ij")
    S = surf(vid, U.ravel(), TH.ravel()).reshape(nu, nt, 3)
    du = np.gradient(S, axis=0); dt = (np.roll(S, -1, 1) - np.roll(S, 1, 1)) / 2
    N = np.cross(du, dt); N /= np.linalg.norm(N, axis=2)[..., None]
    # angle between neighbours / distance
    a_u = np.arccos(np.clip((N[1:] * N[:-1]).sum(2), -1, 1)); d_u = np.linalg.norm(S[1:] - S[:-1], axis=2)
    a_t = np.arccos(np.clip((N * np.roll(N, -1, 1)).sum(2), -1, 1)); d_t = np.linalg.norm(S - np.roll(S, -1, 1), axis=2)
    ku = a_u / np.maximum(d_u, 1e-9); kt = a_t / np.maximum(d_t, 1e-9)
    iu = np.unravel_index(np.argmax(ku), ku.shape); it = np.unravel_index(np.argmax(kt), kt.shape)
    return dict(k_u_max=float(ku.max()), at_u=(float(U[iu[0], 0]), float(np.degrees(TH[0, iu[1]]))),
                k_t_max=float(kt.max()), at_t=(float(U[it[0], 0]), float(np.degrees(TH[0, it[1]]))),
                ang_u_max_deg=float(np.degrees(a_u.max())), ang_t_max_deg=float(np.degrees(a_t.max())))


OUT = {}
for vid in ("P", "B1", "N1", "N2", "N3", "N4"):
    R = {}
    # (a) profiles
    prof = {}
    for n in (4001, 8001):
        u = np.linspace(0.005, 0.995, n); h = u[1] - u[0]
        c, ti, to, w, ni, no = [np.asarray(a, float) * np.ones_like(u) for a in VC.section(vid, u)]
        for name, f in (("T", ti + to), ("W", 2 * w), ("seam", c), ("inner_face", c - ti), ("outer_face", c + to), ("ni", ni), ("no", no)):
            d1 = np.diff(f) / h
            jump = np.abs(np.diff(d1))           # slope jump between neighbouring cells (-> 0 like h for smooth f)
            d2 = jump / h
            k = int(np.argmax(d2))
            prof.setdefault(name, []).append((float(jump.max()), float(d2.max()), float(u[k + 1])))
    R["profiles"] = {k: dict(slope_jump=[round(v[0][0], 6), round(v[1][0], 6)], d2max=[round(v[0][1], 2), round(v[1][1], 2)],
                             at_u=[round(v[0][2], 4), round(v[1][2], 4)], kink=bool(v[1][0] > 0.7 * v[0][0] and v[0][0] > 1e-3))
                     for k, v in prof.items()}
    # (b) surface normals at two resolutions
    c1 = curv(vid, 900, 720); c2 = curv(vid, 1800, 1440)
    R["normals"] = dict(coarse=c1, fine=c2, ratio_u=round(c2["k_u_max"] / c1["k_u_max"], 3), ratio_t=round(c2["k_t_max"] / c1["k_t_max"], 3))
    # body only (0.05..0.95)
    b1 = curv(vid, 900, 720, 0.05, 0.95); b2 = curv(vid, 1800, 1440, 0.05, 0.95)
    R["normals_body"] = dict(coarse=b1, fine=b2, ratio_u=round(b2["k_u_max"] / b1["k_u_max"], 3), ratio_t=round(b2["k_t_max"] / b1["k_t_max"], 3))
    # (c) exponents
    u = np.linspace(0, 1, 2001)
    sec = VC.section(vid, u)
    ni = np.asarray(sec[4], float) * np.ones_like(u); no = np.asarray(sec[5], float) * np.ones_like(u)
    R["exp_min"] = dict(ni=round(float(ni.min()), 3), no=round(float(no.min()), 3))
    # minimum radius of curvature of the outline in the body (side view y(u) and front view x(u)) - for 'soft' look
    OUT[vid] = R
    kinks = [k for k, v in R["profiles"].items() if v["kink"]]
    print(vid, "profile kinks:", kinks or "none", "| normals ratio u/t (all)", R["normals"]["ratio_u"], R["normals"]["ratio_t"],
          "kmax", round(c2["k_u_max"], 3), c2["at_u"], round(c2["k_t_max"], 3), c2["at_t"],
          "| body ratio", R["normals_body"]["ratio_u"], R["normals_body"]["ratio_t"], "kmax", round(b2["k_u_max"], 3), b2["at_u"],
          round(b2["k_t_max"], 3), b2["at_t"], "| n min", R["exp_min"], flush=True)
    for k, v in R["profiles"].items():
        print("    ", k, v)
json.dump(OUT, open("out/v3_smooth.json", "w"), indent=1)
