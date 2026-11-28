import sys, math
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/tvar")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/klb/work")
import variants as R3
import variants_b as R4
import stlu
YA, ZA = 3.0, -17.0
R3.VARIANTS["R"] = dict(ki=0.8, ko=0.8, kw=0.8, ni=2.3, no=2.3, u1=0.04, u2=0.50, hb=1.0, utip=0.86, name="R")
TB = stlu.load("/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl")
P = stlu.sample(TB, 0.2)
r = np.hypot(P[:,1]-YA, P[:,2]-ZA)
m = (r < 30) & (P[:,0] > 36)
P, r = P[m], r[m]
print("T_bok_L near: r min", r.min().round(3))
print("torso (x max) per r:")
for r0 in np.arange(13.5, 22.1, 0.5):
    k = (r >= r0) & (r < r0 + 0.5)
    if k.any(): print(f"  r {r0:5.1f}: x max {P[k,0].max():6.2f}  x min {P[k,0].min():6.2f}")
for (mod, vid) in ((R4, "B1"), (R3, "R")):
    rows, top, bot = mod.pebble_rows(vid, 400, 600)
    W = mod.to_world(rows.reshape(-1,3), vid, -1.0)
    ra = np.hypot(W[:,1]-YA, W[:,2]-ZA)
    print(vid, "arm x min per r (all az):")
    for r0 in np.arange(0, 22.1, 1.0):
        k = (ra >= r0) & (ra < r0 + 1.0)
        if k.any():
            j = np.argmin(np.where(k, W[:,0], 1e9))
            az = math.degrees(math.atan2(W[j,2]-ZA, W[j,1]-YA)) % 360
            print(f"  r {r0:5.1f}: x min {W[j,0]:6.2f} at az {az:5.1f}")
