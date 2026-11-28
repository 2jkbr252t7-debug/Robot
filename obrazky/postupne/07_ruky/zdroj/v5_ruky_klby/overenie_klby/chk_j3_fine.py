import sys, math
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
from scipy.spatial import cKDTree
ring = vc.sample(vc.load(K.stl("J3", "PLG_svetlovod_J3")), 0.03)
for arm in ("R", "B1"):
    dx = K.arm_dx("J3", arm)
    # fine arm cloud near the ring: dense pebble rows, keep points with (x, r) within 3 mm of the ring corner
    rows, top, bot = AR.pebble_rows(arm, int(2.2 * AR.L / 0.04), int(2 * math.pi * 17.5 / 0.04))
    Pl = rows.reshape(-1, 3)
    W = AR.to_world(Pl, arm, dx)
    xr = vc.xr(W)
    m = (np.abs(xr[:, 0] - 47.6) < 6) & (np.abs(xr[:, 1] - 11.4) < 6)
    t = cKDTree(xr[m])
    d, i = t.query(vc.xr(ring), workers=2)
    j = int(np.argmin(d))
    print(arm, "J3 ring - arm (x,r) fine:", round(float(d[j]), 3), "ring pt x/r", vc.xr(ring[j:j+1]).round(2), "arm pt", xr[m][i[j]].round(2), "n arm", m.sum())
