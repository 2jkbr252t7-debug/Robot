"""R5/tvar: room for a coaxial joint stack inside each arm (left arm at rest, coaxial discs about the shoulder axis are
swing-independent).  For each disc radius r: the world-x range over which the whole disc of radius r lies inside the arm
interior inset by the wall (1.2 cover / 1.6 inner shell; analytic inset like inside_local).  Also: half width of the
section at the axis (u 0.22) and the axis skin.   -> out/room.json"""
import sys, os, json
sys.dont_write_bytecode = True
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import variants_c as VA
vids = sys.argv[1].split(",") if len(sys.argv) > 1 else list(VA.VARIANTS)
th = np.linspace(0, 2 * np.pi, 180, endpoint=False)
xs = np.arange(44.0, 82.0, 0.05)
out = {}
for vid in vids:
    R = {}
    for wall in (0.0, 1.2):
        for r in (5.0, 7.5, 9.5, 10.0, 11.0, 12.0, 13.0):
            ok = []
            for x in xs:
                P = np.c_[np.full_like(th, x), 3.0 + r * np.cos(th), -17.0 + r * np.sin(th)]
                ok.append(VA.inside_local(vid, VA.to_local(P, vid), wall).all())
            ok = np.array(ok)
            R[f"wall{wall}_r{r}"] = [round(float(xs[ok].min()), 2), round(float(xs[ok].max()), 2)] if ok.any() else None
    L_ = np.c_[xs, np.full_like(xs, 3.0), np.full_like(xs, -17.0)]
    ins = VA.inside_local(vid, VA.to_local(L_, vid))
    R["axis_skin"] = [round(float(xs[ins].min()), 2), round(float(xs[ins].max()), 2)]
    # largest r with a 1.2 wall that fits at all, and the x length available at r 7.5 / 9.5 (6700ZZ / 6800 outer radius)
    rs = np.arange(4.0, 16.01, 0.25); best = None
    for r in rs:
        okx = [VA.inside_local(vid, VA.to_local(np.c_[np.full_like(th, x), 3.0 + r * np.cos(th), -17.0 + r * np.sin(th)], vid), 1.2).all()
               for x in xs[::4]]
        if any(okx):
            best = float(r)
    R["max_disc_r_wall1.2"] = best
    out[vid] = R
    print(vid, "skin", R["axis_skin"], "max r(1.2)", best, {k: v for k, v in R.items() if k.startswith("wall1.2")}, flush=True)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "room_%s.json" % "_".join(vids)), "w"), indent=1)
