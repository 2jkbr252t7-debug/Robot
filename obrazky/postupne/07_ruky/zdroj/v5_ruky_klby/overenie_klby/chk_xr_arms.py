"""Pose-independent (x, r) distance of the static solids of revolution (J3 light ring mesh, J1 ring 05 = plug J1 at r >= 11.3)
to the arm surface (opening excluded) for B1, R, N1..N4 -> exact minimum over ALL swing angles for those parts."""
import sys, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
from scipy.spatial import cKDTree
KD = dict(balanced_tree=False, compact_nodes=False)
ring3 = vc.sample(vc.load(K.stl("J3", "PLG_svetlovod_J3")), 0.04)
pl1 = vc.sample(vc.load(K.stl("J1", "PLG_zatka_J1")), 0.04)
pl1 = pl1[np.hypot(pl1[:, 1] - YA, pl1[:, 2] - ZA) >= 11.3]
out = {}
for arm in ("B1", "R", "N1", "N2", "N3", "N4"):
    row = {}
    for jid, S in (("J3", ring3), ("J1", pl1)):
        v = K.variant(jid, arm)
        sdf = vc.ArmSDF(arm, v["dx"], v["arm_hole_r"] or 7.0, 0.12)
        t = cKDTree(vc.xr(sdf.W), **KD)
        d, i = t.query(vc.xr(S), workers=2)
        j = int(np.argmin(d))
        row[jid] = dict(min=round(float(d[j]), 3), at_x=round(float(S[j, 0]), 2), at_r=round(float(np.hypot(S[j, 1] - YA, S[j, 2] - ZA)), 2))
    out[arm] = row
    print(arm, row)
json.dump(out, open("out/xr_static_rings.json", "w"), indent=1)
