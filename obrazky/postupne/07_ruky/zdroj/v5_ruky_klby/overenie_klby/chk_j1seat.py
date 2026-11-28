"""J1 cover 04 (r 13.4, x 49.9..55.0) seat in the moved arm: for each azimuth, the arm's inner-skin x at r 13.4 / 13.6
and whether the cover's back end (x 55) is inside the arm envelope; also arm half width at the axis height."""
import sys, math, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
out = {}
for arm in ("B1", "R", "N1", "N2", "N3", "N4"):
    try:
        dx = K.arm_dx("J1", arm)
    except Exception as e:
        print(arm, e); continue
    rows = []
    xs = np.arange(40.0, 85.0, 0.01)
    bad = []
    for azd in range(0, 360, 5):
        a = math.radians(azd)
        res = {}
        for r in (13.4, 13.6, 14.4):
            y, z = YA + r * math.cos(a), ZA + r * math.sin(a)
            Q = np.c_[xs, np.full_like(xs, y), np.full_like(xs, z)]
            ins = AR.inside_world(arm, Q, dx)
            res[r] = (float(xs[ins].min()), float(xs[ins].max())) if ins.any() else None
        rows.append((azd, res))
        r134 = res[13.4]
        # cover back end 55.0 must be >= inner skin + wall (1.6) to close the opening; cover must not pierce the outer skin
        if r134 is None:
            bad.append((azd, "line r13.4 misses the arm: cover OD outside the arm outline"))
        else:
            xin, xout = r134
            if xin + 1.6 > 55.0 + 3.0 - 3.0:   # J1 back = 52 + shift 3 = 55
                bad.append((azd, f"inner skin at r13.4 x {xin:.2f}: back end 55.0 is {55.0 - xin:+.2f} past it (< 1.6 wall)"))
            if xout < 55.0 + 1.2:
                bad.append((azd, f"outer skin at r13.4 x {xout:.2f} < 55 + 1.2: cover pierces / too close to the outer cover"))
    # half width at the axis height
    ys = np.arange(-25, 25, 0.01)
    hw = None
    for x in np.arange(50.0, 75.0, 0.25):
        Q = np.c_[np.full_like(ys, x), YA + ys, np.full_like(ys, ZA)]
        ins = AR.inside_world(arm, Q, dx)
        if ins.any():
            w = (float(ys[ins].min()), float(ys[ins].max()))
            hw = w if hw is None or (w[1] - w[0]) > (hw[1] - hw[0]) else hw
    out[arm] = dict(dx=dx, half_width_at_axis=hw, problems=bad, rows=[(a, {str(k): v for k, v in r.items()}) for a, r in rows])
    print(arm, "dx", dx, "fore/aft extent at axis height (y rel. axis)", hw, "n problems", len(bad))
    for b in bad[:40]:
        print("   ", b)
json.dump(out, open("out/j1_seat.json", "w"), indent=1)
