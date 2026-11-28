import sys, math
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/klb/work")
import stlu
YA, ZA = 3.0, -17.0
for nm, path in (("T_bok_L", "/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl"), ("zatka", "/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl/zatka.stl")):
    P = stlu.sample(stlu.load(path), 0.15)
    r = np.hypot(P[:,1]-YA, P[:,2]-ZA); az = np.degrees(np.arctan2(P[:,2]-ZA, P[:,1]-YA)) % 360
    m = r < 16
    print(nm, "bbox near", P[m].min(0).round(2), P[m].max(0).round(2))
    for r0 in np.arange(0, 16, 1.0):
        k = m & (r >= r0) & (r < r0+1)
        if k.any(): print(f"  r {r0:4.1f}-{r0+1:4.1f}: x {P[k,0].min():6.2f} .. {P[k,0].max():6.2f}")
    if nm == "zatka":
        for a0 in (90, 180, 270, 0):
            k = m & (np.abs(((az - a0 + 180) % 360) - 180) < 8)
            for r0 in (8, 10, 11, 12, 13):
                kk = k & (np.abs(r - r0) < 0.3)
                if kk.any(): print(f"   az {a0} r {r0}: x max {P[kk,0].max():.2f}")
