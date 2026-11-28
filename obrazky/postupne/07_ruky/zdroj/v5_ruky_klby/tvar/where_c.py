"""where on the arm is the closest approach to the torso at given swing angles (fast, local frame u / theta)"""
import sys, math, json
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar")
import variants_c as VA
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4/overenie3")
import t4_common as C
hs = 0.4
ys = np.arange(-34.0, 36.0, hs); zs = np.arange(-80.0, 3.9, hs)
Y, Z = np.meshgrid(ys, zs, indexing="ij"); Y = Y.ravel(); Z = Z.ravel()
X = np.array([C.x_surface(y, z) for y, z in zip(Y, Z)])
ok = np.isfinite(X) & (X > 38.0)
S0 = np.c_[X[ok], Y[ok], Z[ok]]
ra = np.hypot(S0[:, 1] - 3.0, S0[:, 2] + 17.0)
th = np.linspace(0, 2 * np.pi, 600, endpoint=False)
rim = np.c_[np.zeros_like(th), 3.0 + 14.0 * np.cos(th), -17.0 + 14.0 * np.sin(th)]
rim[:, 0] = [C.x_surface(y, z) for y, z in rim[:, 1:]]
disc = S0[ra <= 13.5].copy(); disc[:, 0] -= 1.0
TOR = np.r_[S0[ra >= 14.0], rim, disc]
tt = cKDTree(TOR)
for vid in sys.argv[1].split(","):
    rows, top, bot = VA.pebble_rows(vid, 400, 500)
    P = np.concatenate([rows.reshape(-1, 3), [top, bot]])
    W = VA.to_world(P, vid)
    out = []
    for a in [float(x) for x in sys.argv[2].split(",")]:
        d, k = tt.query(VA.swing(W, a))
        j = int(np.argmin(d))
        p = P[j]; c = float(VA.seam_x(vid, -p[2] / VA.L))
        ang = math.degrees(math.atan2(p[1], p[0] - c))
        out.append(f"{a:6.1f}: d {d[j]:.3f} arm u {-p[2] / VA.L:.3f} local x {p[0]:.2f} y {p[1]:.2f} (polar {ang:.0f}) torso {TOR[k[j]].round(1).tolist()}")
    print(vid); print("\n".join(out))
