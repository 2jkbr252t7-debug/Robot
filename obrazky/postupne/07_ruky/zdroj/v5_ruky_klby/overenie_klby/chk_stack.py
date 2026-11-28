"""(x, r) clearances of the joint parts to the C2 stack (R5/mech/stack.py, live module) and to M2b (R3/mech/parts.py):
rotating (arm) joint parts vs static + drive parts >= 0.3; static joint parts (05 ring, light ring, PCB, plug pocket) vs arm +
drive parts >= 0.3; arm-rigid overlaps (joint part vs arm hub / rib) listed for information."""
import sys, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/mech"); import stack as ST
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/mech"); import parts as P3


def dens(P, h=0.03):
    P = np.asarray(P, float); out = []
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        n = max(2, int(np.ceil(np.hypot(*(b - a)) / h)))
        t = np.linspace(0, 1, n, endpoint=False)
        out.append(a + t[:, None] * (b - a))
    return np.concatenate(out)


def pp(A, B):
    """signed polygon-polygon distance (negative = overlap depth estimate)"""
    da = K.poly_dist(dens(A), B); db = K.poly_dist(dens(B), A)
    m = min(da.min(), db.min())
    return float(m)


jparts = {
    "J1_kryt04 (arm, shift 3)": ("rot", K.j1_04_profile(), 3.0),
    "J1_kruzok05 (static)": ("stat", K.j1_05_profile(), 3.0),
    "J4_golier (arm)": ("rot", K.j4_collar_profile(), 0.0),
    "J4_vybranie_zatky (static pocket, plug material removed)": ("pocket", K.j4_pocket_profile(), 0.0),
    "J3_svetlovod (static, bounding)": ("stat", K.j3_ring_profile(), 0.0),
    "J3_DPS (static)": ("stat", K.j3_pcb_profile(), 0.0),
}
out = {}
for lay in ("C2", "M2b"):
    for jn, (kind, prof, shift) in jparts.items():
        if lay == "C2":
            parts = [(p.name, p.role, p.outline_xr()) for p in ST.build("C2", shift)["parts"]]
        else:
            parts = [(p.name, p.role, np.asarray(p.outline_xr()) + ([shift, 0] if p.role in ("arm", "drive") or p.name in ("PLG_cap", "PLG_doraz") else [0, 0]))
                     for p in P3.options()["M2b"]["parts"]]
        rows = []
        for nm, role, P in parts:
            if role == "torso":
                continue
            d = pp(prof, P)
            if kind == "rot":
                need = 0.3 if role in ("static", "drive") else None
            elif kind == "stat":
                need = 0.3 if role in ("arm", "drive") else None
            else:
                need = 0.0 if role in ("static",) else None
            rows.append((nm, role, round(d, 3), need, None if need is None else bool(d >= need - 1e-6)))
        rows.sort(key=lambda q: q[2])
        out[f"{lay}|{jn}"] = rows[:6]
        bad = [r for r in rows if r[4] is False]
        print(f"{lay:4s} {jn:55s} min rows: {[(r[0], r[1], r[2]) for r in rows[:3]]}  FAIL: {bad}")
json.dump(out, open("out/stack_xr.json", "w"), indent=1)
