"""R5/mech/minthk_c.py - minimum arm thickness / width at the joint for the compact layouts, using the round stand-ins
(standin_round.py: smaller / rounder T3 pebbles, inner face fixed, thinner from the outside).
Grid T x W -> fit_c.check (outer-wall margin is ~linear in T) -> zero crossing = minimum thickness for each width,
and the minimum width for each thickness.  Also the cover-magnet posts: first u below the joint where the two upper posts
(D3x2 magnet in a printed post r 2.2 x 2.4 each side of the seam, 3.5 inside the outline, as R4/tvar/post_move_b.py)
clear the moving joint parts by >= 0.3.
Writes out/minthk_c.json.   usage: /opt/venv/cad/bin/python minthk_c.py [layouts, default C2,C2t]"""
import sys, os, json, time, math
sys.dont_write_bytecode = True
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import fit_c as F, stack as ST

LAY = sys.argv[1].split(",") if len(sys.argv) > 1 else ["C2", "C2t"]
mod = F.load_variant(os.path.join(HERE, "standin_round.py"))
TS = [15.0, 16.0, 17.0, 18.0, 19.0, 20.0]
WS = [22.0, 24.0, 26.0, 28.0, 30.0]


def posts(mod, vid, oid, dx=-1.0, us=np.arange(0.22, 0.52, 0.01)):
    """min distance of the upper cover-magnet posts to the moving (drive / static) joint parts, per u"""
    mov = [p for p in ST.build(oid, dx + 1.0)["parts"] if p.pebble and p.role in ("drive", "static")]
    out = []
    for u in us:
        c, ti, to, w, _, _ = [float(np.asarray(v)) for v in mod.section(vid, u)]
        worst = 1e9
        th = np.linspace(0, 2 * np.pi, 36, endpoint=False)
        pts = [np.c_[np.full(36, c + (0.25 + s)), (w - 3.5) + rr * np.cos(th), -72.0 * u + rr * np.sin(th)]
               for s in np.linspace(0, 2.4, 9) for rr in (2.2, 1.1, 0.0)]
        W = mod.to_world(np.concatenate(pts), vid, dx)
        X = np.c_[W[:, 0], np.hypot(W[:, 1] - ST.YA, W[:, 2] - ST.ZA)]
        for p in mov:
            P_ = p.outline_xr()
            ins = ST.inpoly(X, P_); d = np.full(len(X), 1e9)
            for i in range(len(P_)):
                A, B = P_[i], P_[(i + 1) % len(P_)]; AB = B - A
                t = np.clip(((X - A) @ AB) / max(AB @ AB, 1e-12), 0, 1)
                d = np.minimum(d, np.linalg.norm(X - (A + t[:, None] * AB), axis=1))
            worst = min(worst, float(np.where(ins, -d, d).min()))
        out.append((round(float(u), 2), round(worst, 3)))
    ok_from = None
    for k in range(len(out)):
        if all(m >= 0.3 for _, m in out[k:]):
            ok_from = out[k][0]; break
    return ok_from, out


if __name__ == "__main__":
    t0 = time.time()
    res = dict(layouts=LAY, grid={}, min_T_for_W={}, min_W_for_T={}, posts={})
    for W in WS:
        for T in TS:
            vid = f"R{T:g}x{W:g}"
            arm = F.prepare(mod, vid, -1.0, LAY)
            for o in LAY:
                r = F.check(mod, vid, o, -1.0, None, True, arm=arm)
                res["grid"].setdefault(o, []).append(dict(T=T, W=W, fits=r["fits"], outer_margin=r["min_wall_outer"]["margin"],
                                                          outer_part=r["min_wall_outer"]["part"], at=r["min_wall_outer"]["at"],
                                                          inner_margin=r["min_wall_inner"]["margin"], sliding=r["min_sliding"]["clearance"]))
            print(f"T {T} W {W} " + "  ".join(f"{o}:{'Y' if g[-1]['fits'] else 'n'}{g[-1]['outer_margin']:+.2f}"
                                              for o, g in res['grid'].items()), f"{time.time() - t0:.0f}s", flush=True)
    for o in LAY:
        G = res["grid"][o]
        for W in WS:
            rows = sorted([g for g in G if g["W"] == W], key=lambda g: g["T"])
            m = [g["outer_margin"] for g in rows]; Tm = [g["T"] for g in rows]
            tmin = None
            for i in range(len(rows) - 1):
                if m[i] < 0 <= m[i + 1]:
                    tmin = round(Tm[i] + (Tm[i + 1] - Tm[i]) * (0 - m[i]) / (m[i + 1] - m[i]), 2)
            if rows and m[0] >= 0:
                tmin = f"<= {Tm[0]}"
            res["min_T_for_W"].setdefault(o, {})[f"W {W:g}"] = tmin
        for T in TS:
            rows = sorted([g for g in G if g["T"] == T], key=lambda g: g["W"])
            m = [g["outer_margin"] for g in rows]; Wm = [g["W"] for g in rows]
            wmin = None
            for i in range(len(rows) - 1):
                if m[i] < 0 <= m[i + 1]:
                    wmin = round(Wm[i] + (Wm[i + 1] - Wm[i]) * (0 - m[i]) / (m[i + 1] - m[i]), 2)
            if rows and m[0] >= 0:
                wmin = f"<= {Wm[0]}"
            res["min_W_for_T"].setdefault(o, {})[f"T {T:g}"] = wmin
    # posts for a few arms
    for vid in ("R17x24", "R18x26", "R20x28"):
        for o in LAY:
            ok_from, rows = posts(mod, vid, o)
            res["posts"][f"{vid} {o}"] = dict(posts_ok_from_u=ok_from, at_u_0p38=dict(rows)[0.38])
    for path, vid in (("/tmp/claude-0/gapwf/fin/R4/tvar/variants_b.py", "B1"), ("/tmp/claude-0/gapwf/fin/R3/tvar/variants.py", "0")):
        m2 = F.load_variant(path)
        for o in LAY:
            ok_from, rows = posts(m2, vid, o)
            res["posts"][f"{vid} {o}"] = dict(posts_ok_from_u=ok_from, at_u_0p38=dict(rows)[0.38])
    json.dump(res, open(os.path.join(HERE, "out", "minthk_c.json"), "w"), indent=1)
    print(json.dumps({k: res[k] for k in ("min_T_for_W", "min_W_for_T", "posts")}, indent=1))
    print("done %.0f s" % (time.time() - t0))
