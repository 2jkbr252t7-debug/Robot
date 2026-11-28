"""Seat of the arm-fixed joint cylinders in the arm's inner half (shell 1.6): J1 cover 04 (r 13.4, back x 55.0, dx +2)
and J4 collar (r 11.0, back x 52.0, dx -1).  Per azimuth: inner skin x at the part's outer radius; gap = skin - back end
(> 0: open slit into the hollow arm between the part's end and the cut edge); r-line misses = part wider than the arm."""
import sys, math, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
cases = {"J1": (13.4, 13.6, 55.0), "J4": (11.0, 11.1, 52.0)}
out = {}
xs = np.arange(40.0, 85.0, 0.01)
for jid, (rp, rh, xb) in cases.items():
    for arm in ("B1", "R", "N1", "N2", "N3", "N4"):
        dx = K.arm_dx(jid, arm)
        gaps = []; miss = []; thin = []
        for azd in range(0, 360, 2):
            a = math.radians(azd)
            sk = []
            for r in (rp, rh):
                Q = np.c_[xs, np.full_like(xs, YA + r * math.cos(a)), np.full_like(xs, ZA + r * math.sin(a))]
                ins = AR.inside_world(arm, Q, dx)
                sk.append((float(xs[ins].min()), float(xs[ins].max())) if ins.any() else None)
            if sk[1] is None:
                miss.append(azd); continue
            g = sk[1][0] - xb
            gaps.append((azd, round(g, 2)))
            if sk[1][1] - sk[1][0] < 3.2:
                thin.append((azd, round(sk[1][1] - sk[1][0], 2)))
        G = np.array([g for _, g in gaps]) if gaps else np.array([0.0])
        open_az = [a for a, g in gaps if g > 0.0]
        out[f"{jid}_{arm}"] = dict(dx=dx, part_r=rp, hole_r=rh, back_x=xb, max_gap=round(float(G.max()), 2),
                                   open_az=[min(open_az), max(open_az)] if open_az else None, n_open=len(open_az),
                                   miss_az=[min(miss), max(miss)] if miss else None, n_miss=len(miss),
                                   arm_thickness_lt_3p2_at_hole_r=thin[:5], gaps=gaps)
        print(f"{jid} {arm:2s} dx {dx:+.1f}: hole r {rh} misses the arm (part wider than arm) at {len(miss)} of 180 az {out[f'{jid}_{arm}']['miss_az']}; "
              f"end before the skin (open slit) at {len(open_az)} az, max slit {G.max():.2f} mm; az range {out[f'{jid}_{arm}']['open_az']}")
json.dump(out, open("out/seat_j1_j4.json", "w"), indent=1)
