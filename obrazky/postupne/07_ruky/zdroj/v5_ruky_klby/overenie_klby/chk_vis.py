import sys, math
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA, C
for jid, rv in (("K0", 6.5), ("J1", 13.2), ("J4", 11.0)):
    for arm in ("B1",):
        dx = K.arm_dx(jid, arm)
        row = {}
        for nm, a in (("vpredu", 180), ("hore", 90), ("dole", 270), ("vzadu", 0)):
            t = math.radians(a)
            xt = C.x_surface(YA + 14 * math.cos(t), ZA + 14 * math.sin(t))
            xi, xo = AR.x_faces_on_line(arm, YA + rv * math.cos(t), ZA + rv * math.sin(t), dx)
            row[nm] = round(xi - xt, 2)
        print(jid, arm, "rv", rv, row)
