import sys, os, math, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, YA, ZA
from scipy.spatial import cKDTree
ring = vc.load(K.stl("J3", "PLG_svetlovod_J3")); pcb = vc.load(K.stl("J3", "PLG_dps_J3"))
out = {}
for nm in ("hriadel_zvisly", "B1", "stlp", "pastorok", "koleso"):
    T = vc.load(os.path.join(vc.V2, nm + ".stl"))
    S = vc.sample(T, 0.05)
    tr = cKDTree(S)
    for pn, P in (("ring", ring), ("pcb", pcb)):
        Q = vc.sample(P, 0.05)
        d, i = tr.query(Q, workers=2)
        j = int(np.argmin(d))
        # penetration test: PCB / ring points inside the drive part (x-line parity)
        inside = 0
        cand = Q[d < 0.6]
        for q in cand[::max(1, len(cand) // 300)]:
            iv, _ = vc.intervals(T, np.array([30.0, q[1], q[2]]), np.array([1.0, 0, 0]))
            if iv is not None and len(iv):
                xs = iv + 30.0
                inside += int(((xs[:, 0] < q[0]) & (q[0] < xs[:, 1])).any())
        out[f"{pn}_vs_{nm}"] = dict(min=round(float(d[j]), 3), at=Q[j].round(2).tolist(), az=round(float(vc.az(Q[j:j+1])[0]), 1),
                                   pts_inside_of_tested=[inside, len(cand[::max(1, len(cand) // 300)])])
        print(pn, nm, out[f"{pn}_vs_{nm}"])
# ring portion inside the plug gear slot (x 38..44, |y-3|<=5, z ZA-15..ZA-2)
Rs = vc.sample(ring, 0.1)
m = (Rs[:, 0] < 44.0) & (np.abs(Rs[:, 1] - YA) <= 5.0) & (Rs[:, 2] >= ZA - 15) & (Rs[:, 2] <= ZA - 2)
out["ring_surface_in_gear_slot_pts"] = int(m.sum())
out["ring_in_slot_x"] = [round(float(Rs[m, 0].min()), 2), round(float(Rs[m, 0].max()), 2)] if m.any() else None
Ps = vc.sample(pcb, 0.1)
m2 = (Ps[:, 0] < 44.0) & (np.abs(Ps[:, 1] - YA) <= 5.0) & (Ps[:, 2] >= ZA - 15) & (Ps[:, 2] <= ZA - 2)
out["pcb_surface_in_gear_slot_pts"] = int(m2.sum())
print("ring in gear slot:", out["ring_surface_in_gear_slot_pts"], out["ring_in_slot_x"], " pcb in gear slot:", out["pcb_surface_in_gear_slot_pts"])
json.dump(out, open("out/j3_drive.json", "w"), indent=1)
