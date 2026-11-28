import sys
sys.argv = ["x", "B1", "--fast"]
src = open("v2_gap_mesh.py").read()
src = src[:src.index("ANG = np.unique(")]
exec(compile(src, "v2", "exec"))
M = MESH["plug"]
vid = "B1"; dx = -1.0
U, TH = np.meshgrid(np.linspace(0.002, 0.8, 200), np.linspace(-np.pi, np.pi, 240, endpoint=False), indexing="ij")
U = U.ravel(); TH = TH.ravel(); keep = np.cos(TH) < 0.35; U, TH = U[keep], TH[keep]
W0 = VC.to_world(surf(vid, U, TH), vid, dx)
d0, ii = M.stree.query(W0, distance_upper_bound=12.0)
j = np.argsort(d0)[:10]
for jj in j:
    p = W0[jj]; k = M.cand(p, d0[jj] + 1.5); dd, kt = M.dist(p, k)
    print(round(d0[jj], 3), "u %.3f th %.0f" % (U[jj], np.degrees(TH[jj])), p.round(2), "exact", round(dd, 3), "tri c", M.CEN[kt].round(2), "n", M.NRM[kt].round(2))
