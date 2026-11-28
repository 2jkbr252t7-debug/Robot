"""R5/mech/fit_c.py - does the COMPACT joint stack (stack.py) fit inside a given arm shape?

usage:  /opt/venv/cad/bin/python fit_c.py <variant_module.py> <variant_id> [layout C2|C2t|C1|C3|all] [--dx -1.0] [--shift S]
                                          [--json out.json] [--quiet]
        e.g.  fit_c.py /tmp/claude-0/gapwf/fin/R4/tvar/variants_b.py B1            (layout defaults to the chosen C2)
              fit_c.py standin_round.py R17x24 all

Same interface and method as R3/mech/fit.py.  The variant module must expose (arm LOCAL frame: x = thickness, outer +):
    inside_local(vid, P, inset)   boolean point-in-arm test
    to_world(P, vid, dx)          local -> frame B (LEFT arm at rest)
    profile(vid, u) / thickness(vid[, u])   only reported;  seam_x(vid, u) optional (parting line A_vonk / A_vnut)
The stack moves with the arm: shift = dx + 1.0 unless --shift is given (screw tip must stay in x 40.0..41.5).
Checks (frame B, left arm at rest):
  1 wall from every part to the OUTER arm surface (cover side) and to the INNER surface (torso side): true Euclidean distance
    to a dense surface cloud (ray bisection, spacing <= 0.12, error < 0.01).  Required (stack.Part): arm parts 1.2 to the
    outer surface (printed arm parts merge with the inner half: inner >= 0, i.e. only inside); bought arm parts 1.2 / 1.2;
    drive and static parts 1.5 / 1.5 (0.3 sliding + 1.2 wall); static/drive parts inside the arm's hole (r < 6.7) are exempt
    from the inner rule; the plug ring passes through the hole by design (not checked against the arm skin).
  2 sliding clearance >= 0.3 between parts that move against each other (arm/static over the swing, arm/drive at clutch slip,
    drive/static): exact 2-D (x, r) profile distance for axisymmetric pairs (also a sector against a full revolution);
    3-D point clouds over the WORKING range -45..+130 deg for the sector pair (stop rib vs lug).  Designed contacts are
    listed in stack.py and skipped.  Magnets must lie inside the drive disc profile.
  3 stop: rib/lug gap at -45 and +130 (>= 0.3) and contact (< 0.12) at the stop angles -51.0 / +135.5.
Prints a table; --json writes the report (fits yes/no, governing spot, margins)."""
import sys, os, math, json, time, argparse, importlib.util
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import stack as ST  # noqa: E402

YA, ZA = ST.YA, ST.ZA
SLIDE = 0.3
DMAX = 3.5
SWING = np.r_[np.arange(ST.WORK[0], ST.WORK[1] + 0.01, 2.5), ST.WORK[1]]


def load_variant(path):
    spec = importlib.util.spec_from_file_location("variant_mod_" + os.path.basename(path).replace(".", "_"), path)
    m = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    spec.loader.exec_module(m)
    return m


def variant_dims(mod, vid):
    """(max thickness, max width) of the variant"""
    us = np.linspace(0.0, 1.0, 2001)
    pr = mod.profile(vid, us)
    w = 2 * float(np.max(np.asarray(pr[0])))
    try:
        t = float(mod.thickness(vid))
    except TypeError:
        t = float(np.max(mod.thickness(vid, us)))
    return t, w


class Arm:
    """surface cloud + affine frame of one arm variant (= R3/mech/fit.py)"""

    def __init__(self, mod, vid, dx=-1.0):
        self.mod, self.vid, self.dx = mod, vid, dx
        b = np.asarray(mod.to_world(np.zeros((1, 3)), vid, dx), float).reshape(3)
        Am = np.array([np.asarray(mod.to_world(np.eye(3)[i:i + 1], vid, dx), float).reshape(3) - b for i in range(3)])
        self.b, self.A = b, Am
        self.Ai = np.linalg.inv(Am)
        self.rigid_err = float(np.abs(Am @ Am.T - np.eye(3)).max())

    def to_local(self, Q):
        return (np.asarray(Q, float) - self.b) @ self.Ai

    def inside(self, P):
        return np.asarray(self.mod.inside_local(self.vid, np.atleast_2d(P), 0.0), bool)

    def seam(self, P):
        P = np.atleast_2d(P)
        if hasattr(self.mod, "seam_x"):
            u = np.clip(-P[:, 2] / 72.0, 0.0, 1.0)
            return np.asarray(self.mod.seam_x(self.vid, u), float) * np.ones(len(P))
        return np.zeros(len(P))

    def build_cloud(self, zlo, zhi, h=0.12):
        ins = self.inside
        zs_axis = np.linspace(5.0, -120.0, 25001)
        cx = lambda z: float(self.seam(np.array([[0.0, 0.0, z]]))[0])
        on = ins(np.c_[self.seam(np.c_[np.zeros_like(zs_axis), np.zeros_like(zs_axis), zs_axis]), np.zeros_like(zs_axis), zs_axis])
        if not on.any():
            raise RuntimeError("local z axis does not pierce the arm")
        ztop, zbot = zs_axis[on].max(), zs_axis[on].min()
        zhi = min(zhi, ztop - 1e-3); zlo = max(zlo, zbot + 1e-3)
        pts = []

        def bisect(C, D, rmax=45.0, it=24):
            lo = np.zeros(len(D)); hi = np.full(len(D), rmax)
            for _ in range(it):
                mid = 0.5 * (lo + hi)
                ok = ins(C + D * mid[:, None])
                lo = np.where(ok, mid, lo); hi = np.where(ok, hi, mid)
            return C + D * lo[:, None]
        for z in np.arange(zhi, zlo - 1e-9, -h):
            th = np.linspace(0, 2 * np.pi, 64, endpoint=False)
            C = np.array([cx(z), 0.0, z])
            D = np.c_[np.cos(th), np.sin(th), np.zeros_like(th)]
            P0 = bisect(np.broadcast_to(C, D.shape), D, it=16)
            per = np.sum(np.linalg.norm(np.diff(np.r_[P0, P0[:1]], axis=0), axis=1))
            n = max(64, int(per / h) + 1)
            th = np.linspace(0, 2 * np.pi, n, endpoint=False)
            D = np.c_[np.cos(th), np.sin(th), np.zeros_like(th)]
            pts.append(bisect(np.broadcast_to(C, D.shape), D))
        c = np.array([cx(ztop - 9.0), 0.0, ztop - 9.0])
        nd = int(4 * np.pi * 12.0 ** 2 / h ** 2 / 2)
        k = np.arange(nd) + 0.5
        cz = k / nd
        ph = np.pi * (1 + 5 ** 0.5) * k
        sz = np.sqrt(1 - cz ** 2)
        D = np.c_[sz * np.cos(ph), sz * np.sin(ph), cz]
        cap = bisect(np.broadcast_to(c, D.shape), D)
        pts.append(cap[cap[:, 2] >= zhi - 1.0])
        S = np.unique(np.round(np.concatenate(pts), 3), axis=0)
        self.cloud = S
        side = S[:, 0] >= self.seam(S)
        self.t_out = cKDTree(S[side]); self.t_in = cKDTree(S[~side])
        return S

    def walls(self, Q):
        P = self.to_local(Q)
        dout, _ = self.t_out.query(P, distance_upper_bound=DMAX, workers=2)
        din, _ = self.t_in.query(P, distance_upper_bound=DMAX, workers=2)
        return self.inside(P), np.minimum(dout, DMAX), np.minimum(din, DMAX), P


def _seg_dist(Pts, A, B):
    AB = B - A; L2 = (AB ** 2).sum()
    t = np.clip(((Pts - A) @ AB) / max(L2, 1e-12), 0, 1)
    return np.linalg.norm(Pts - (A + t[:, None] * AB), axis=1)


def poly_dist(P, Q, h=0.02):
    """signed distance between two closed (x, r) polygons: > 0 gap, < 0 overlap depth (approx.)"""
    def bnd(Pp):
        out = []
        for i in range(len(Pp)):
            a, b = Pp[i], Pp[(i + 1) % len(Pp)]
            n = max(2, int(np.hypot(*(b - a)) / h))
            t = np.linspace(0, 1, n, endpoint=False)
            out.append(a + t[:, None] * (b - a))
        return np.concatenate(out)

    def one(A, B):
        S = bnd(A)
        d = np.min([_seg_dist(S, B[i], B[(i + 1) % len(B)]) for i in range(len(B))], axis=0)
        sd = np.where(ST.inpoly(S, B), -d, d)
        k = int(np.argmin(sd))
        return float(sd[k]), S[k]
    a, pa = one(P, Q); b, pb = one(Q, P)
    return (a, pa) if a <= b else (b, pb)


def swing_pts(Q, deg):
    a = math.radians(-deg); c, s = math.cos(a), math.sin(a)
    Q = np.array(Q, float, copy=True)
    y, z = Q[:, 1] - YA, Q[:, 2] - ZA
    Q[:, 1] = c * y - s * z + YA; Q[:, 2] = s * y + c * z + ZA
    return Q


def rel_moving(r1, r2):
    return not ("torso" in (r1, r2) or r1 == r2)


def check(mod, vid, oid="C2", dx=-1.0, shift=None, quiet=False, arm=None, h=0.2):
    t0 = time.time()
    sh = (dx + 1.0) if shift is None else shift
    opt = ST.build(oid, sh)
    parts = opt["parts"]
    arm = arm or Arm(mod, vid, dx)
    S = {p.name: p.surface(h) for p in parts if p.pebble and p.role != "torso"}
    if not hasattr(arm, "cloud"):
        L = arm.to_local(np.concatenate(list(S.values())))
        arm.build_cloud(L[:, 2].min() - 8.0, L[:, 2].max() + 8.0)
    T, W = variant_dims(mod, vid)
    rep = dict(variant=vid, layout=oid, title=opt["title"], dx=dx, shift=sh, rigid_err=arm.rigid_err, thickness=round(T, 3),
               width=round(W, 3), screw_tip=opt["meta"]["screw"]["tip"], tip_ok=opt["meta"]["screw"]["tip_ok"], parts={}, pairs={},
               stop={}, fits=True, governing=None)
    worst = (1e9, None)
    rh = opt["rhole"]
    for p in parts:
        if p.name not in S:
            continue
        Q = S[p.name]
        ins, dout, din, P = arm.walls(Q)
        wo = np.where(ins, dout, -np.minimum(dout, din))
        wi = np.where(ins, din, -np.minimum(dout, din))
        n_out = int((~ins).sum())
        if p.role == "arm" and p.kind == "printed":
            inner_side = (~ins) & (din < dout)
            wo = np.where(inner_side, dout, wo)
            wo = np.where(ins & (P[:, 0] < arm.seam(P)), DMAX, wo)      # inner-half material: only has to be inside
            wi = np.where(inner_side, 0.0, wi)
            n_out = int(((~ins) & ~inner_side).sum())
        if p.role in ("static", "drive"):
            rq = np.hypot(Q[:, 1] - YA, Q[:, 2] - ZA)
            hole = rq < rh - SLIDE + 1e-6
            wi = np.where(hole & ins, DMAX, wi)
        ko, ki = int(np.argmin(wo)), int(np.argmin(wi))
        mo = float(wo[ko] - p.req_out); mi = float(wi[ki] - p.req_in)
        ok = (mo >= -1e-3) and (mi >= -1e-3) and n_out == 0
        q = Q[ko]; r = math.hypot(q[1] - YA, q[2] - ZA); az = math.degrees(math.atan2(q[2] - ZA, q[1] - YA)) % 360
        qi = Q[ki]
        rep["parts"][p.name] = dict(role=p.role, wall_out=round(float(wo[ko]), 3), req_out=p.req_out, margin_out=round(mo, 3),
                                    at_out=dict(x=round(float(q[0]), 2), r=round(r, 2), az=round(az, 1), local=P[ko].round(2).tolist()),
                                    wall_in=round(float(wi[ki]), 3), req_in=p.req_in, margin_in=round(mi, 3),
                                    at_in=dict(x=round(float(qi[0]), 2), r=round(math.hypot(qi[1] - YA, qi[2] - ZA), 2)),
                                    points_outside=n_out, ok=bool(ok))
        rep["fits"] &= bool(ok)
        for m, side in ((mo, "out"), (mi, "in")):
            if m < worst[0]:
                worst = (m, f"{p.name} wall_{side}")
    contacts = set(tuple(sorted(c)) for c in opt["contacts"])
    rigid = set(tuple(sorted(c)) for c in opt.get("rigid", []))
    solid = [p for p in parts if p.mag is None and p.role != "torso"]
    clouds = {}
    for i, a in enumerate(solid):
        for b in solid[i + 1:]:
            key = tuple(sorted((a.name, b.name)))
            if not rel_moving(a.role, b.role) or key in contacts or key in rigid:
                continue
            if a.az is not None and b.az is not None:
                arm_p, st_p = (a, b) if a.role == "arm" else (b, a)
                for p in (arm_p, st_p):
                    if p.name not in clouds:
                        clouds[p.name] = p.surface(0.08)
                tr = cKDTree(clouds[st_p.name])
                best = (1e9, None)
                for s in SWING:
                    d, _ = tr.query(swing_pts(clouds[arm_p.name], s), distance_upper_bound=5.0)
                    if d.min() < best[0]:
                        best = (float(d.min()), float(s))
                g = best[0]
                rep["pairs"][f"{a.name} | {b.name}"] = dict(min=round(g, 3) if g < 5 else 5.0, at_swing=best[1], kind="3D working range")
            else:
                g, where = poly_dist(a.outline_xr(), b.outline_xr())
                rep["pairs"][f"{a.name} | {b.name}"] = dict(min=round(g, 3), at_xr=np.round(where, 2).tolist(), kind="2D profile")
            if g < SLIDE - 1e-3:
                rep["fits"] = False
            if g - SLIDE < worst[0]:
                worst = (g - SLIDE, f"pair {a.name} | {b.name}")
    hub = next(p for p in parts if p.name == "DRV_unasac")
    for p in parts:
        if p.mag is not None and p.role == "drive":
            R = p.outline_xr()
            ok = bool(ST.inpoly(R + np.array([[1e-3, 1e-3], [-1e-3, 1e-3], [-1e-3, -1e-3], [1e-3, -1e-3]]), hub.prof).all())
            if not ok:
                rep["fits"] = False
                rep["pairs"][f"{p.name} inside DRV_unasac"] = dict(min=-1.0, kind="containment")
    lug = next(p for p in parts if p.name == "PLG_doraz"); rib = next(p for p in parts if p.name == "ARM_rebro")
    cl, cr = lug.surface(0.05), rib.surface(0.05)
    tr = cKDTree(cl)
    g = {}
    for s in (ST.STOP[0], ST.WORK[0], ST.WORK[1], ST.STOP[1]):
        d, _ = tr.query(swing_pts(cr, s)); g[s] = round(float(d.min()), 3)
    rep["stop"] = dict(gap_at_m45=g[ST.WORK[0]], gap_at_130=g[ST.WORK[1]], gap_at_stop_m51=g[ST.STOP[0]], gap_at_stop_135p5=g[ST.STOP[1]],
                       ok=bool(g[ST.WORK[0]] >= SLIDE and g[ST.WORK[1]] >= SLIDE and g[ST.STOP[0]] < 0.12 and g[ST.STOP[1]] < 0.12))
    rep["fits"] &= rep["stop"]["ok"] and rep["tip_ok"]
    rep["governing"] = dict(margin=round(worst[0], 3), where=worst[1])
    po = min(((v["margin_out"], k) for k, v in rep["parts"].items()), default=(9, None))
    pi = min(((v["margin_in"], k) for k, v in rep["parts"].items()), default=(9, None))
    pp = min(((v["min"] - SLIDE, k) for k, v in rep["pairs"].items()), default=(9, None))
    rep["min_wall_outer"] = dict(margin=round(po[0], 3), part=po[1], wall=rep["parts"][po[1]]["wall_out"] if po[1] else None,
                                 at=rep["parts"][po[1]]["at_out"] if po[1] else None)
    rep["min_wall_inner"] = dict(margin=round(pi[0], 3), part=pi[1], wall=rep["parts"][pi[1]]["wall_in"] if pi[1] else None)
    rep["min_sliding"] = dict(clearance=round(pp[0] + SLIDE, 3), margin=round(pp[0], 3), pair=pp[1])
    rep["time_s"] = round(time.time() - t0, 1)
    if not quiet:
        print_report(rep)
    return rep


def print_report(rep):
    print(f"\n=== {rep['layout']} ({rep['title']}) in arm {rep['variant']} (T {rep['thickness']:.2f} x W {rep['width']:.2f}, dx {rep['dx']}, "
          f"shift {rep['shift']}) ===")
    print("%-24s %-6s %8s %5s %7s | %8s %5s %7s | %s" % ("part", "role", "wall_out", "req", "margin", "wall_in", "req", "margin", "ok / spot (x, r, az)"))
    for k, v in rep["parts"].items():
        a = v["at_out"]
        print("%-24s %-6s %8.2f %5.2f %7.2f | %8.2f %5.2f %7.2f | %s  (x %.2f r %.2f az %.0f)%s" % (
            k, v["role"], v["wall_out"], v["req_out"], v["margin_out"], v["wall_in"], v["req_in"], v["margin_in"],
            "ok" if v["ok"] else "NO", a["x"], a["r"], a["az"], "" if not v["points_outside"] else f"  {v['points_outside']} pts outside"))
    ps = sorted(rep["pairs"].items(), key=lambda kv: kv[1]["min"])
    print("sliding clearances (min first, required >= 0.3):")
    for k, v in ps[:8]:
        print(f"   {k:44s} {v['min']}  ({v['kind']})")
    print("stop:", rep["stop"], "| screw tip x", rep["screw_tip"], "ok" if rep["tip_ok"] else "OUT OF 40.0..41.5")
    print(f"FITS: {'YES' if rep['fits'] else 'NO'}   governing: {rep['governing']}   ({rep['time_s']} s)")
    print(f"      min wall outer {rep['min_wall_outer']['wall']} (margin {rep['min_wall_outer']['margin']}, {rep['min_wall_outer']['part']} at "
          f"{rep['min_wall_outer']['at']}), inner margin {rep['min_wall_inner']['margin']} ({rep['min_wall_inner']['part']}), "
          f"min sliding {rep['min_sliding']['clearance']} ({rep['min_sliding']['pair']})")


def prepare(mod, vid, dx, oids, shift=None):
    """Arm with a cloud that covers every requested layout"""
    arm = Arm(mod, vid, dx)
    sh = (dx + 1.0) if shift is None else shift
    allS = np.concatenate([p.surface(0.5) for o in oids for p in ST.build(o, sh)["parts"] if p.pebble and p.role != "torso"])
    L = arm.to_local(allS)
    arm.build_cloud(L[:, 2].min() - 8.0, L[:, 2].max() + 8.0)
    return arm


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("variant_module"); ap.add_argument("vid"); ap.add_argument("layout", nargs="?", default=ST.CHOSEN)
    ap.add_argument("--dx", type=float, default=-1.0); ap.add_argument("--shift", type=float, default=None)
    ap.add_argument("--json"); ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    mod = load_variant(a.variant_module)
    oids = list(ST.options()) if a.layout == "all" else a.layout.split(",")
    arm = prepare(mod, a.vid, a.dx, oids, a.shift)
    reps = [check(mod, a.vid, o, a.dx, a.shift, a.quiet, arm=arm) for o in oids]
    if a.quiet:
        for r in reps:
            print(f"{r['variant']:8s} {r['layout']:4s} T {r['thickness']:5.2f} W {r['width']:5.2f} fits {'YES' if r['fits'] else 'NO '} "
                  f"outer {r['min_wall_outer']['wall']} (m {r['min_wall_outer']['margin']:+.3f} {r['min_wall_outer']['part']}) "
                  f"inner m {r['min_wall_inner']['margin']:+.3f} sliding {r['min_sliding']['clearance']} stop {r['stop']['ok']} ({r['time_s']} s)")
    if a.json:
        json.dump(reps if len(reps) > 1 else reps[0], open(a.json, "w"), indent=1)
