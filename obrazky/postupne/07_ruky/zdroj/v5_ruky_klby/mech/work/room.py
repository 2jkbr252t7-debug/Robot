"""room map: for an arm variant, outer / inner skin x along lines || X at (r, az) around the shoulder axis (frame B, left, rest).
usage: room.py <module.py> <vid> [vid ...]"""
import sys, os, math, importlib.util
import numpy as np
sys.dont_write_bytecode = True
YA, ZA = 3.0, -17.0


def load(path):
    spec = importlib.util.spec_from_file_location("vm_" + os.path.basename(path).replace(".", "_"), path)
    m = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    spec.loader.exec_module(m)
    return m


def room(mod, vid, rs=np.arange(0, 15.01, 0.5), azs=np.arange(0, 360, 5.0), dx=-1.0):
    xs = np.arange(44.0, 85.0, 0.02)
    out = np.full((len(rs), len(azs)), np.nan); inn = np.full_like(out, np.nan)
    for i, r in enumerate(rs):
        for j, az in enumerate(azs):
            a = math.radians(az)
            Q = np.c_[xs, np.full_like(xs, YA + r * math.cos(a)), np.full_like(xs, ZA + r * math.sin(a))]
            L = mod.to_local(Q, vid, dx)
            ins = np.asarray(mod.inside_local(vid, L, 0.0), bool)
            if ins.any():
                out[i, j] = xs[ins].max(); inn[i, j] = xs[ins].min()
    return rs, azs, out, inn


if __name__ == "__main__":
    mod = load(sys.argv[1])
    for vid in sys.argv[2:]:
        rs, azs, out, inn = room(mod, vid)
        print(f"== {vid}")
        for i, r in enumerate(rs):
            o = out[i]; k = int(np.nanargmin(o)) if np.isfinite(o).any() else None
            if k is None:
                print(f" r {r:5.1f}  outside"); continue
            nmiss = int(np.isnan(o).sum())
            print(f" r {r:5.1f}  outer skin min {np.nanmin(o):6.2f} @az {azs[k]:5.0f}  max {np.nanmax(o):6.2f} | inner skin max {np.nanmax(inn[i]):6.2f}"
                  f" {'(' + str(nmiss) + ' az outside)' if nmiss else ''}")
