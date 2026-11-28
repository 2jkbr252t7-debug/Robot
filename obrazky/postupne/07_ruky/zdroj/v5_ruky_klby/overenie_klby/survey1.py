import sys, numpy as np, math
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/klb/work"); sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4")
import stlu, t4_common as C
YA, ZA = 3.0, -17.0
def xr(P): return np.c_[P[:,0], np.hypot(P[:,1]-YA, P[:,2]-ZA)]
def az(P): return np.degrees(np.arctan2(P[:,2]-ZA, P[:,1]-YA)) % 360
TB = stlu.load("/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl")
S = stlu.sample(TB, 0.15)
R = xr(S); A = az(S)
m = (R[:,1] < 22) & (S[:,0] > 30)
print("T_bok_L near socket: npts", m.sum())
for lo, hi in [(0,13.9),(13.9,14.2),(14.2,16),(16,22)]:
    mm = m & (R[:,1]>=lo) & (R[:,1]<hi)
    if mm.any(): print(f" r {lo}-{hi}: x {S[mm,0].min():.2f}..{S[mm,0].max():.2f}  n {mm.sum()}")
# at r 9 any T_bok_L material?
for a0 in (90, 330, 210, 270, 180, 0):
    mm = m & (np.abs(((A - a0 + 180) % 360) - 180) < 5)
    rr = R[mm]
    print(" az", a0, "r range", rr[:,1].min().round(2) if len(rr) else None, "x range", (S[mm,0].min().round(2), S[mm,0].max().round(2)) if len(rr) else None)
# torso surface x at socket rim by azimuth
for a0 in range(0, 360, 30):
    t = math.radians(a0)
    print(f" az {a0:3d} torso x at r14: {C.x_surface(YA+14*math.cos(t), ZA+14*math.sin(t)):.3f}  r 12.1: {C.x_surface(YA+12.1*math.cos(t), ZA+12.1*math.sin(t)):.3f} r 0 {C.x_surface(YA, ZA):.3f}")
col = stlu.load("/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl/stlp.stl")
Sc = stlu.sample(col, 0.2); Rc = xr(Sc)
mm = (Rc[:,1] < 14) & (Sc[:,0] > 30)
print("column near axis x", Sc[mm,0].min(), Sc[mm,0].max(), "r max", Rc[mm,1].max())
for nm in ["hriadel_zvisly", "pastorok", "koleso", "B1", "vlozky", "zatka", "spojka_paka", "spojka_puzdro"]:
    T = stlu.load(f"/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl/{nm}.stl").reshape(-1,3)
    print(nm, "bbox", T.min(0).round(2), T.max(0).round(2))
