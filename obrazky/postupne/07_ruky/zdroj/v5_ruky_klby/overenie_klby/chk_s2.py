"""Pose-independent clearances of the rotating solids of revolution (J1 cover 04, J4 collar) to every static mesh:
exact (x, r) distance between the static mesh samples and the rotating part's mesh samples (h 0.04)."""
import sys, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, YA, ZA
from scipy.spatial import cKDTree
KD = dict(balanced_tree=False, compact_nodes=False)
out = {}
TB = vc.sample(vc.load(vc.TB_PATH), 0.05)
for jid, pid in (("J1", "ARM_kryt04_J1"), ("J4", "ARM_golier_J4")):
    v = K.variant(jid, "B1")
    part = [p for p in v["parts"] if p["id"] == pid][0]
    Pm = vc.sample(vc.load(part["stl"]), 0.04); xp = vc.xr(Pm)
    prof = part["profile"]()
    tr = cKDTree(xp, **KD)
    res = {"mesh_vs_profile_max": round(float(np.abs(K.poly_dist(xp[::40], prof)).max()), 3)}
    stat = {"T_bok_L": TB}
    for p in v["parts"]:
        if p["role"] == "static":
            stat[p["id"]] = vc.sample(vc.load(p["stl"]), 0.04)
    for k, Q in stat.items():
        r = np.hypot(Q[:, 1] - YA, Q[:, 2] - ZA)
        Q = Q[(r < xp[:, 1].max() + 5) & (Q[:, 0] > xp[:, 0].min() - 5)]
        if not len(Q):
            continue
        d, i = tr.query(vc.xr(Q), workers=2)
        j = int(np.argmin(d))
        inside = int((K.poly_dist(vc.xr(Q[np.argsort(d)[:3000]]), prof) < -0.02).sum())
        res[k] = dict(min=round(float(d[j]), 3), at_x=round(float(Q[j, 0]), 2), at_r=round(float(np.hypot(Q[j, 1] - YA, Q[j, 2] - ZA)), 2),
                      az=round(float(vc.az(Q[j:j + 1])[0]), 1), inside=inside)
    out[jid] = res
    print(jid, pid, res)
json.dump(out, open("out/s2_rot.json", "w"), indent=1)
