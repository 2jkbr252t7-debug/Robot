import sys, math
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/tvar")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4")
import variants as R3
import variants_b as R4
import t4_common as C
YA, ZA = 3.0, -17.0
print("X_SH", C.X_SH)
xs = np.arange(40.0, 80.0, 0.01)
def faces_along(mod, vid, y, z, dx=-1.0):
    L_ = np.c_[xs, np.full_like(xs, y), np.full_like(xs, z)]
    ins = mod.inside_local(vid, mod.to_local(L_, vid, dx))
    if not ins.any(): return (np.nan, np.nan)
    return float(xs[ins].min()), float(xs[ins].max())
# round stand-in: R3 "0" with ki=ko=kw=0.8
R3.VARIANTS["R"] = dict(ki=0.8, ko=0.8, kw=0.8, ni=2.3, no=2.3, u1=0.04, u2=0.50, hb=1.0, utip=0.86, name="R")
for (mod, vid) in ((R4, "B1"), (R3, "R"), (R3, "0"), (R3, "B")):
    print("==", vid, "T@.22", float(mod.thickness(vid, .22)), "W@.22", 2*float(mod.profile(vid, .22)[0]))
    for r in (0, 7, 10, 12, 13, 14, 15):
        row = []
        for az in (0, 90, 180, 270):
            t = math.radians(az)
            y, z = YA + r*math.cos(t), ZA + r*math.sin(t)
            a, b = faces_along(mod, vid, y, z)
            row.append(f"az{az}: in {a:6.2f} out {b:6.2f}")
        print(" r", r, " | ".join(row))
# torso surface at socket rim
for az in range(0, 360, 45):
    t = math.radians(az)
    for r in (7, 11, 13, 14, 15, 16):
        y, z = YA + r*math.cos(t), ZA + r*math.sin(t)
    print("az", az, [round(C.x_surface(YA + r*math.cos(t), ZA + r*math.sin(t)), 2) for r in (0, 7, 11, 13, 14, 15, 16, 18)])
# arm top in world
for (mod, vid) in ((R4, "B1"), (R3, "R")):
    rows, top, bot = mod.pebble_rows(vid, 150, 200)
    W = mod.to_world(rows.reshape(-1,3), vid, -1.0)
    print(vid, "world bbox", W.min(0).round(2), W.max(0).round(2), "top", mod.to_world(top, vid, -1.0).round(2))
