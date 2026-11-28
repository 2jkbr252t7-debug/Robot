import sys, math, json
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
out = {}
for arm in ("B1", "R"):
    v = K.variant("J4", arm); dx = v["dx"]; rc = v["hood_r"]
    Pl = vc.arm_cloud(arm, 0.3)
    W = AR.to_world(Pl, arm, dx)
    inner = vc.arm_inner_mask(arm, Pl)
    r = np.hypot(W[:, 1] - YA, W[:, 2] - ZA)
    blk = inner & (r < rc)
    top = W[:, 2].max()
    # front view: the visible black of the inner half = black points that are the front-most (min y) at their (x, z) column
    zb = W[blk, 2]
    # black at the arm's front edge: inner-half points with y < 3 - 0.8*halfwidth
    front = blk & (W[:, 1] < np.percentile(W[inner, 1], 5))
    out[arm] = dict(rc=round(rc, 2), arm_top_z=round(float(top), 2), black_z_range=[round(float(zb.min()), 2), round(float(zb.max()), 2)],
                    black_height_from_top=round(float(top - zb.min()), 2),
                    black_at_front_edge_z_min=round(float(W[front, 2].min()), 2) if front.any() else None,
                    black_area_frac_inner=round(float(blk.sum() / inner.sum()), 3))
    print(arm, out[arm])
json.dump(out, open("out/j4_hood.json", "w"), indent=1)
