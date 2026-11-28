"""Verifier R5: cover-magnet post axis inset (from the outline) needed for the magnet pocket back wall 1.2 (cover) / 1.6 (inner)
at u 0.38 / 0.42 / 0.64, and the C2 clearance with that inset (same post model as v4_tip_posts.py)."""
import sys, json
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/overenie_ruky")
src = open("/tmp/claude-0/gapwf/fin/R5/overenie_ruky/v4_tip_posts.py").read()
exec(compile(src[:src.index("for vid in VIDS:")], "v4", "exec"))
OUT = {}
for vid in ("P", "B1", "N1", "N2", "N3", "N4"):
    U, TH, S, N = grid(vid, 700, 720, 0.2, 0.8)
    Sf = S.reshape(-1, 3); lab = (Sf[:, 0] >= np.asarray(VC.seam_x(vid, -Sf[:, 2] / L), float))
    trees = {1: cKDTree(Sf[lab]), -1: cKDTree(Sf[~lab])}
    res = {}
    for u in (0.38, 0.42, 0.64):
        c_, ti_, to_, w_, _, _ = [float(np.ravel(v)[0]) for v in VC.section(vid, np.array([u]))]
        z = -L * u
        for inset in np.round(np.arange(3.5, 4.61, 0.1), 2):
            back = {}; clear = 1e9; skin = 1e9
            for side in (1, -1):
                for sy in (1, -1):
                    yax = sy * (w_ - inset)
                    pocket = cyl(c_, side, yax, z, 1.6, 0.25, 2.35)
                    d, _ = trees[side].query(pocket); ins = VC.inside_local(vid, pocket)
                    back[side] = min(back.get(side, 1e9), float(np.where(ins, d, -d).min()))
                    post = cyl(c_, side, yax, z, 2.2, 0.25, 2.65)
                    Wd = VC.to_world(post, vid); X = np.c_[Wd[:, 0], np.hypot(Wd[:, 1] - YA, Wd[:, 2] - ZA)]
                    for p in mov:
                        clear = min(clear, float(sd2(X, p.outline_xr()).min()))
            if back[1] >= 1.2 and back[-1] >= 1.6:
                res[str(u)] = dict(inset=float(inset), back_cover=round(back[1], 3), back_inner=round(back[-1], 3), clear_C2=round(clear, 3),
                                   post_gap_between_front_back=round(2 * (w_ - inset) - 4.4, 2))
                break
        else:
            res[str(u)] = None
    OUT[vid] = res
    print(vid, res, flush=True)
json.dump(OUT, open("out/v5_post_inset.json", "w"), indent=1)
