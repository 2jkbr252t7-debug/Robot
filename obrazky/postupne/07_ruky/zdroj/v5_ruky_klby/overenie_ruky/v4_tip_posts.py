"""Verifier R5: black tip (A_spicka plane), cover-magnet posts vs the C2 compact stack, half thicknesses (printability),
C2 stop lug (PLG_doraz) protrusion out of the arm envelope over the swing (N2 / N4 'fits NO' cause)."""
import sys, json, math
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/tvar"); import variants_c as VC
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/mech"); import stack as ST
L = 72.0; YA, ZA = 3.0, -17.0
VIDS = ("P", "B1", "N1", "N2", "N3", "N4")


def surf(vid, u, th):
    c, ti, to, w, ni, no = [np.asarray(a, float) for a in VC.section(vid, u)]
    cs, sn = np.cos(th), np.sin(th)
    se = lambda t, n: ((np.abs(cs) / t) ** n + (np.abs(sn) / w) ** n) ** (-1.0 / n)
    r = np.where(cs >= 0, se(to, no), se(ti, ni))
    return np.stack([c + r * cs, r * sn, -L * u + 0 * th], -1)


def grid(vid, nu=900, nt=720, u0=0.001, u1=0.999):
    U, TH = np.meshgrid(np.linspace(u0, u1, nu), np.linspace(-np.pi, np.pi, nt, endpoint=False), indexing="ij")
    S = surf(vid, U.ravel(), TH.ravel()).reshape(nu, nt, 3)
    du = np.gradient(S, axis=0); dt = (np.roll(S, -1, 1) - np.roll(S, 1, 1)) / 2
    N = np.cross(du, dt); N /= np.linalg.norm(N, axis=2)[..., None]
    # orient outward: compare with the radial direction from the seam point
    c = np.asarray(VC.seam_x(vid, U), float) * np.ones_like(U)
    rad = S - np.stack([c, np.zeros_like(c), S[..., 2]], -1)
    sg = np.sign((N * rad).sum(2)); N *= sg[..., None]
    return U, TH, S, N


OUT = {}
st = ST.build("C2", 0.0)
mov = [p for p in st["parts"] if p.pebble and p.role in ("drive", "static")]
armsteel = [p for p in st["parts"] if p.pebble and p.role == "arm" and p.kind in ("steel", "magnet")]
lug = next(p for p in st["parts"] if p.name == "PLG_doraz")
ring = next(p for p in st["parts"] if p.name == "PLG_kruzok")


def sd2(X, P_):
    P_ = np.asarray(P_, float); ins = ST.inpoly(X, P_); d = np.full(len(X), 1e9)
    for i in range(len(P_)):
        A, B = P_[i], P_[(i + 1) % len(P_)]; AB = B - A
        t = np.clip(((X - A) @ AB) / max(AB @ AB, 1e-12), 0, 1); d = np.minimum(d, np.linalg.norm(X - (A + t[:, None] * AB), axis=1))
    return np.where(ins, -d, d)


def cyl(c, side, yax, z, r, s0, s1, n=40):
    th = np.linspace(0, 2 * np.pi, n, endpoint=False); out = []
    for s in np.linspace(s0, s1, 12):
        for rr in np.linspace(0, r, 5):
            out.append(np.c_[np.full(n, c + side * s), yax + rr * np.cos(th), z + rr * np.sin(th)])
    return np.concatenate(out)


for vid in VIDS:
    R = {}
    U, TH, S, N = grid(vid)
    # ------------------------------------------------ black tip
    pt, n = VC.tip_plane_local(vid)
    s = (S - pt) @ n
    tip = s >= 0
    # loop = sign change along u
    ch = np.nonzero(np.diff(tip.astype(int), axis=0) != 0)
    i0, j0 = ch
    tt = s[i0, j0] / (s[i0, j0] - s[i0 + 1, j0])
    Pl = S[i0, j0] + tt[:, None] * (S[i0 + 1, j0] - S[i0, j0])
    Nl = N[i0, j0] + tt[:, None] * (N[i0 + 1, j0] - N[i0, j0]); Nl /= np.linalg.norm(Nl, axis=1)[:, None]
    phi_tip = np.degrees(np.arccos(np.clip(Nl @ n, -1, 1)))         # wedge angle of the black tip at its rim
    dA = np.linalg.norm(np.cross(np.gradient(S, axis=0), (np.roll(S, -1, 1) - np.roll(S, 1, 1)) / 2), axis=2)
    ul = U[i0, j0]
    # max cap thickness along n and the loop size
    ext = Pl - Pl.mean(0)
    R["tip"] = dict(UTIP=float(VC.params(vid).get("UTIP", VC.params(vid).get("utip", 0.86)) if "ref" not in VC.params(vid) else -1),
                    cap_depth=round(float(s.max()), 2), loop_u=[round(float(ul.min()), 3), round(float(ul.max()), 3)],
                    loop_size=round(float(np.max(np.linalg.norm(Pl[:, None, :] - Pl[None, ::7, :], axis=2))), 2),
                    area_frac=round(float(dA[tip].sum() / dA.sum()), 4), area_mm2=round(float(dA[tip].sum()), 1),
                    wedge_tip_min_deg=round(float(phi_tip.min()), 1), wedge_arm_min_deg=round(float((180 - phi_tip).min()), 1),
                    loops=int(len(Pl)))
    # ------------------------------------------------ half thickness table (printability: cover 1.2 / inner 1.6 + 0.25 seam)
    uu = np.array([0.05, 0.1, 0.22, 0.4, 0.55, 0.7, 0.8, 0.9, 0.95])
    c, ti, to, w, _, _ = [np.asarray(a, float) * np.ones_like(uu) for a in VC.section(vid, uu)]
    R["halves"] = {f"{u:.2f}": dict(cover=round(float(a), 2), inner=round(float(b), 2), w=round(float(2 * ww), 2),
                                    cover_hollow=bool(a - 0.25 > 1.2 + 0.4), inner_hollow=bool(b - 0.25 > 1.6 + 0.4))
                   for u, a, b, ww in zip(uu, to, ti, w)}
    # ------------------------------------------------ cover-magnet posts vs C2 (moving parts) and own skin
    Sf = S.reshape(-1, 3); side_lab = (Sf[:, 0] >= np.asarray(VC.seam_x(vid, -Sf[:, 2] / L), float))
    trees = {1: cKDTree(Sf[side_lab]), -1: cKDTree(Sf[~side_lab])}
    rows = []
    for u in np.round(np.r_[np.arange(0.28, 0.52, 0.01), np.arange(0.55, 0.76, 0.03)], 2):
        c_, ti_, to_, w_, _, _ = [float(np.ravel(v)[0]) for v in VC.section(vid, np.array([u]))]
        z = -L * u
        clear, back, inside, steel = 1e9, {}, {}, 1e9
        for side in (1, -1):
            for sy in (1, -1):
                yax = sy * (w_ - 3.5)
                post = cyl(c_, side, yax, z, 2.2, 0.25, 2.65)
                Wd = VC.to_world(post, vid)
                X = np.c_[Wd[:, 0], np.hypot(Wd[:, 1] - YA, Wd[:, 2] - ZA)]
                for p in mov:
                    clear = min(clear, float(sd2(X, p.outline_xr()).min()))
                for p in armsteel:
                    steel = min(steel, float(sd2(X, p.outline_xr()).min()))
                pocket = cyl(c_, side, yax, z, 1.6, 0.25, 2.35)
                d, _ = trees[side].query(pocket); ins = VC.inside_local(vid, pocket)
                back[side] = min(back.get(side, 1e9), float(np.where(ins, d, -d).min()))
                d2, _ = trees[side].query(post); ins2 = VC.inside_local(vid, post)
                inside[side] = min(inside.get(side, 1e9), float(np.where(ins2, d2, -d2).min()))
        ok = clear >= 0.3 and steel >= 0.2 and back[1] >= 1.2 and back[-1] >= 1.6 and min(inside.values()) >= 0.0
        rows.append(dict(u=float(u), clear_moving=round(clear, 3), clear_arm_steel=round(steel, 3), back_cover=round(back[1], 3),
                         back_inner=round(back[-1], 3), post_skin_cover=round(inside[1], 3), post_skin_inner=round(inside[-1], 3), ok=bool(ok)))
    up = [r for r in rows if r["u"] <= 0.51]
    first = None
    for k in range(len(up)):
        if all(r["clear_moving"] >= 0.3 and r["clear_arm_steel"] >= 0.2 for r in up[k:]):
            first = up[k]["u"]; break
    okc = [r["u"] for r in rows if r["ok"]]
    R["posts"] = dict(first_u_clear_C2=first, ok_u=okc, rows=rows)
    # ------------------------------------------------ C2 lug / ring vs the arm envelope over the swing
    cl = lug.surface(0.05)
    prot = []
    for a in np.r_[np.arange(-51.0, 136.0, 3.0), 135.5]:
        Q = VC.to_local(VC.swing(cl, -a), vid)          # lug in the arm frame when the arm is at swing a
        ins = VC.inside_local(vid, Q)
        # protrusion depth: outside points -> distance to skin (local, own dense skin)
        if (~ins).any():
            d, _ = cKDTree(Sf).query(Q[~ins]); prot.append((float(a), float(d.max()), int((~ins).sum())))
        else:
            prot.append((float(a), 0.0, 0))
    pm = max(prot, key=lambda t: t[1])
    R["lug_out_of_arm"] = dict(max_mm=round(pm[1], 3), at_swing=pm[0], at_rest=[p_ for p_ in prot if p_[0] == 0.0][0][1] if any(p_[0] == 0.0 for p_ in prot) else None,
                               angles_with_protrusion=sum(1 for p_ in prot if p_[1] > 0))
    # arm skin x at r 6.7 / 7.0 around the axis (left arm at rest): where the plug ring enters the arm
    az = np.radians(np.arange(0, 360, 2.0))
    sk = {}
    for rr in (6.7, 7.0):
        xs_ = []
        for a_ in az:
            xx = np.linspace(46.0, 56.0, 2001)
            Pw = np.c_[xx, YA + rr * np.cos(a_) + 0 * xx, ZA + rr * np.sin(a_) + 0 * xx]
            ins = VC.inside_local(vid, VC.to_local(Pw, vid))
            xs_.append(float(xx[ins].min()) if ins.any() else np.nan)
        xs_ = np.array(xs_)
        sk[f"r{rr}"] = dict(x_min=round(float(np.nanmin(xs_)), 2), x_max=round(float(np.nanmax(xs_)), 2),
                            az_at_max=float(np.degrees(az[int(np.nanargmax(xs_))])))
    R["skin_at_ring"] = sk
    OUT[vid] = R
    print(vid, "TIP", R["tip"], flush=True)
    print("   posts C2 first u clear", first, "ok u", okc[:6], "...", flush=True)
    for r in rows:
        if r["u"] in (0.34, 0.36, 0.38, 0.40, 0.42, 0.45, 0.61, 0.64, 0.67, 0.7):
            print("     ", r)
    print("   lug out of arm", R["lug_out_of_arm"], "| skin at ring", sk, flush=True)
    print("   halves", {k: (v["cover"], v["inner"], v["w"]) for k, v in R["halves"].items()}, flush=True)
json.dump(OUT, open("out/v4_tip_posts.json", "w"), indent=1)
print("done")
