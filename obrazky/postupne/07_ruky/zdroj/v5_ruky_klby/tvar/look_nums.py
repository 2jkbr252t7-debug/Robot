"""apparent sizes of the left arm as the user sees them: front view (world x extent of the silhouette at z levels) and side view
(world y extent), plus arm length / top z / tip z (frame B, arm at rest)"""
import sys, json, os
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import variants_c as VA
out = {}
for v in sys.argv[1].split(","):
    rows, top, bot = VA.pebble_rows(v, 300, 400)
    W = VA.to_world(np.concatenate([rows.reshape(-1, 3), [top, bot]]), v)
    r = dict(z_top=round(float(W[:, 2].max()), 2), z_tip=round(float(W[:, 2].min()), 2))
    for z in (-10.0, -17.0, -30.0, -45.0, -60.0):
        m = np.abs(W[:, 2] - z) < 0.3
        r[f"front_x_extent_z{int(z)}"] = round(float(W[m, 0].max() - W[m, 0].min()), 2)
        r[f"side_y_extent_z{int(z)}"] = round(float(W[m, 1].max() - W[m, 1].min()), 2)
    out[v] = r
    print(v, r)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "look_nums.json"), "w"), indent=1)
