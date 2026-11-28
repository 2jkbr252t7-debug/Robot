"""Verifier R5: arm - torso gap with the REAL meshes (independent of the rec1 point model):
torso = T_bok_L.stl (left torso side cover = WHITE, socket r 14) and, separately, the rendered plug R2c/img/work/stl_b/zatka.stl
(BLACK, face = torso surface - 1.0, r 13.5) without the ring / lug that pass through the arm hole (centroid r < 7.6 and standing
proud of the face by > 0.1).  NOTE: R5/mech PRINT_PLG_zatka.stl has a FLAT face at 45.756 (not used: the real face is curved).
Arm = parametric surface from variants_c.section(); coarse KD search per angle, then exact point-triangle distance
minimised over (u, theta) (Nelder-Mead from the best seeds).  Signed (normal of the closest triangle).
usage: v2_gap_mesh.py vids [--fast]   -> out/v2_gap_<vids>.json"""
import sys, json, math, time
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/overenie_ruky"); from stlio import load_stl
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar"); import variants_c as VC

FAST = "--fast" in sys.argv
vids = [a for a in sys.argv[1:] if not a.startswith("--")]
vids = vids[0].split(",") if vids else ["P", "B1", "N1", "N2", "N3", "N4"]
L = 72.0
YA, ZA = 3.0, -17.0
t0 = time.time()

Tb = load_stl("/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4/overenie3"); import t4_common as TC
Pl = load_stl("/tmp/claude-0/gapwf/fin/R2c/img/work/stl_b/zatka.stl")
cP = Pl.mean(1); rP = np.hypot(cP[:, 1] - YA, cP[:, 2] - ZA)
xsP = np.array([TC.x_surface(y, z) - 1.0 for y, z in cP[:, 1:]])
Pl = Pl[~((rP < 7.0) | ((rP < 7.6) & (cP[:, 0] > xsP + 0.1)))]
cT = Tb.mean(1)
Tb = Tb[(Tb[:, :, 0].max(1) > 42.0)]
h = 0.35 if FAST else 0.25


class Mesh:
    def __init__(self, TRI):
        self.TRI = TRI
        self.A, self.B, self.C = TRI[:, 0], TRI[:, 1], TRI[:, 2]
        N = np.cross(self.B - self.A, self.C - self.A); self.NRM = N / np.maximum(np.linalg.norm(N, axis=1), 1e-12)[:, None]
        self.CEN = TRI.mean(1); self.RMAX = float(np.max(np.linalg.norm(TRI - self.CEN[:, None, :], axis=2)))
        self.ctree = cKDTree(self.CEN)
        samp = []
        for i in range(len(TRI)):
            a, b, c = TRI[i]
            n = max(1, int(math.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / h)))
            g = np.array([(p, q) for p in range(n + 1) for q in range(n + 1 - p)], float) / n
            samp.append(a + g[:, :1] * (b - a) + g[:, 1:] * (c - a))
        self.SAMP = np.concatenate(samp); self.stree = cKDTree(self.SAMP)

    def cand(self, p, rad):
        return np.asarray(self.ctree.query_ball_point(p, rad + self.RMAX + 0.5), int)

    def dist(self, p, k):
        if len(k) == 0:
            return 9.0, -1
        q = pt_tri(p, self.A[k], self.B[k], self.C[k])
        d = np.linalg.norm(q - p, axis=1)
        j = int(np.argmin(d))
        near = d <= d[j] + 1e-6
        s = np.sign((self.NRM[k][near] @ (p - q[j])).max()) if d[j] > 1e-9 else 1.0
        return float(d[j]) * (1 if s >= 0 else -1), int(k[j])



def pt_tri(p, a, b, c):
    """closest points on triangles (vectorised over triangles) to one point p (Ericson)"""
    ab = b - a; ac = c - a; ap = p - a
    d1 = (ab * ap).sum(1); d2 = (ac * ap).sum(1)
    bp = p - b; d3 = (ab * bp).sum(1); d4 = (ac * bp).sum(1)
    cp = p - c; d5 = (ab * cp).sum(1); d6 = (ac * cp).sum(1)
    vc = d1 * d4 - d3 * d2; vb = d5 * d2 - d1 * d6; va = d3 * d6 - d5 * d4
    den = np.where(np.abs(va + vb + vc) < 1e-18, 1e-18, va + vb + vc)
    v = vb / den; w = vc / den
    res = a + ab * v[:, None] + ac * w[:, None]
    # regions
    m = (d1 <= 0) & (d2 <= 0); res[m] = a[m]
    m2 = (d3 >= 0) & (d4 <= d3); res[m2] = b[m2]
    m3 = (d6 >= 0) & (d5 <= d6); res[m3] = c[m3]
    m4 = (vc <= 0) & (d1 >= 0) & (d3 <= 0) & ~m & ~m2 & ~m3
    t = d1 / np.where(np.abs(d1 - d3) < 1e-18, 1e-18, d1 - d3); res[m4] = (a + ab * t[:, None])[m4]
    m5 = (vb <= 0) & (d2 >= 0) & (d6 <= 0) & ~m & ~m2 & ~m3 & ~m4
    t = d2 / np.where(np.abs(d2 - d6) < 1e-18, 1e-18, d2 - d6); res[m5] = (a + ac * t[:, None])[m5]
    m6 = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0) & ~m & ~m2 & ~m3 & ~m4 & ~m5
    t = (d4 - d3) / np.where(np.abs((d4 - d3) + (d5 - d6)) < 1e-18, 1e-18, (d4 - d3) + (d5 - d6))
    res[m6] = (b + (c - b) * t[:, None])[m6]
    return res


MESH = dict(white=Mesh(Tb), plug=Mesh(Pl))
print("white tris", len(Tb), "plug tris", len(Pl), "samples", {k: len(m.SAMP) for k, m in MESH.items()}, f"{time.time() - t0:.0f}s", flush=True)


def surf(vid, u, th):
    c, ti, to, w, ni, no = [np.asarray(a_, float) for a_ in VC.section(vid, u)]
    th = np.asarray(th, float); cs, sn = np.cos(th), np.sin(th)
    se = lambda t, n: ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * np.asarray(u, float) + 0 * th], -1)


ANG = np.unique(np.r_[np.arange(-51.0, 120.0, 4.0 if FAST else 2.0), np.arange(120.0, 130.0, 1.0), np.arange(130.0, 142.01, 0.5),
                     0.0, -45.0, 135.0, 140.5])
OUT = {}
for vid in vids:
    dx = VC.arm_dx(vid)
    nu, nt = (200, 240) if FAST else (300, 360)
    U, TH = np.meshgrid(np.linspace(0.002, 0.8, nu), np.linspace(-np.pi, np.pi, nt, endpoint=False), indexing="ij")
    U = U.ravel(); TH = TH.ravel()
    keep = np.cos(TH) < 0.35                    # inner side (+ margin): the outer cover cannot be nearest the torso
    U, TH = U[keep], TH[keep]
    W0 = VC.to_world(surf(vid, U, TH), vid, dx)
    R = dict(dx=dx)
    for mk, M in MESH.items():
        per = []
        for a in ANG:
            Ws = VC.swing(W0, a)
            d0, _ = M.stree.query(Ws, distance_upper_bound=12.0)
            dmin = float(d0.min())
            if not np.isfinite(dmin):
                per.append(dict(a=float(a), gap=12.0)); continue
            cand = np.nonzero(d0 <= dmin + 0.5)[0]
            cand = cand[np.argsort(d0[cand])]
            seeds = []
            for c_ in cand:
                if all(abs(U[c_] - U[s_]) > 0.02 or abs(((TH[c_] - TH[s_] + np.pi) % (2 * np.pi)) - np.pi) > 0.15 for s_ in seeds):
                    seeds.append(c_)
                if len(seeds) >= 4:
                    break
            best = (1e9, None, None)
            for s_ in seeds:
                k = M.cand(Ws[s_], d0[s_] + 1.5)
                def f(x):
                    p = VC.swing(VC.to_world(surf(vid, np.clip(x[0], 1e-4, 1 - 1e-4), x[1])[None], vid, dx), a)[0]
                    return M.dist(p, k)[0]
                o = minimize(f, [U[s_], TH[s_]], method="Nelder-Mead",
                             options=dict(xatol=2e-5, fatol=2e-5, initial_simplex=[[U[s_], TH[s_]], [U[s_] + 0.004, TH[s_]], [U[s_], TH[s_] + 0.01]]))
                if o.fun < best[0]:
                    best = (float(o.fun), o.x.copy(), k)
            p = VC.swing(VC.to_world(surf(vid, np.clip(best[1][0], 1e-4, 1 - 1e-4), best[1][1])[None], vid, dx), a)[0]
            kk = M.cand(p, best[0] + 1.0)
            dd, kt = M.dist(p, kk)
            per.append(dict(a=float(a), gap=round(dd, 4), coarse=round(dmin, 3), u=round(float(best[1][0]), 3),
                            th_deg=round(float(np.degrees(best[1][1])), 1), world=np.round(p, 2).tolist(),
                            torso_tri_c=np.round(M.CEN[kt], 2).tolist(),
                            torso_r_axis=round(float(np.hypot(M.CEN[kt][1] - YA, M.CEN[kt][2] - ZA)), 2)))
        g = np.array([p_["gap"] for p_ in per]); aa = np.array([p_["a"] for p_ in per])
        rng = (aa >= -45) & (aa <= 135)
        k2 = int(np.argmin(np.where(rng, g, 1e9)))
        R[mk] = dict(gap_rest=float(g[aa == 0][0]), rest=per[int(np.nonzero(aa == 0)[0][0])],
                     gap_min_m45_135=float(g[k2]), min_at=per[k2], gap_at_m45=float(g[aa == -45][0]), gap_at_135=float(g[aa == 135][0]),
                     gap_at_140p5=float(g[aa == 140.5][0]), at_140p5=per[int(np.nonzero(aa == 140.5)[0][0])],
                     gap_min_m51_142=float(g.min()), min_m51_142_angle=float(aa[int(g.argmin())]),
                     per=[(p_["a"], p_["gap"]) for p_ in per])
        r_ = R[mk]
        print(vid, mk, json.dumps({k_: r_[k_] for k_ in ("gap_rest", "gap_min_m45_135", "gap_at_140p5", "gap_at_m45", "gap_min_m51_142")}),
              "| rest u %.3f th %.0f" % (r_["rest"]["u"], r_["rest"]["th_deg"]), "| min @%.1f u %.3f th %.0f r_t %.2f" % (
                  r_["min_at"]["a"], r_["min_at"]["u"], r_["min_at"]["th_deg"], r_["min_at"]["torso_r_axis"]), f"{time.time() - t0:.0f}s", flush=True)
    OUT[vid] = R
    json.dump(OUT, open("out/v2_gap_%s%s.json" % ("_".join(vids), "_fast" if FAST else ""), "w"), indent=1)
print("done", f"{time.time() - t0:.0f}s")
