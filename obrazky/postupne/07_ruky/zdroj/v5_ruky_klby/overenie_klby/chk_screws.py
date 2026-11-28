import sys, os, math, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, YA, ZA
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4"); import t4_common as C
out = {}
ins = vc.load(os.path.join(vc.V2, "vlozky.stl")).reshape(-1, 3)
# insert axes: cluster by azimuth
az = vc.az(ins); r = np.hypot(ins[:, 1] - YA, ins[:, 2] - ZA)
for nm, path in (("K0", K.stl("K0", "PLG_skrutky")), ("J3", K.stl("J3", "PLG_skrutky_J3")), ("J4", K.stl("J4", "PLG_skrutky"))):
    S = vc.load(path).reshape(-1, 3)
    cents = []
    for azc in (90, 330, 210):
        m = np.abs(((vc.az(S) - azc + 180) % 360) - 180) < 25
        P = S[m]
        sh = P[P[:, 0] < 38.0]                         # shaft part only (x < 38, inside the column insert)
        c = sh[:, 1:].mean(0)
        cents.append(dict(az=azc, r_axis=round(float(np.hypot(c[0] - YA, c[1] - ZA)), 3), head_x_max=round(float(P[:, 0].max()), 3),
                          x_min=round(float(P[:, 0].min()), 3)))
    out[nm] = cents
    print(nm, cents)
for azc in (90, 330, 210):
    m = np.abs(((az - azc + 180) % 360) - 180) < 25
    c = ins[m][:, 1:].mean(0)
    print("column insert (vlozky) axis r", round(float(np.hypot(c[0] - YA, c[1] - ZA)), 3), "az", azc)
    out.setdefault("vlozky", []).append(dict(az=azc, r=round(float(np.hypot(c[0] - YA, c[1] - ZA)), 3)))
# J4: how much deeper the screws go (face -> pocket floor 45.5)
for h, azc in ((12, 90), (4, 330), (8, 210)):
    t = math.radians(azc)
    y, z = YA + 9 * math.cos(t), ZA + 9 * math.sin(t)
    f = C.x_surface(y, z) - 1.0
    print(f"J4 screw {h} o'clock: face x {f:.2f} -> head lowered by {max(0.0, f - 45.5):.2f}")
json.dump(out, open("out/screws.json", "w"), indent=1)
