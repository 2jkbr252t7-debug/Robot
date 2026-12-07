"""v6 – nezávislá kontrola K0 / J1a / J1b na ruke N4 (Blender, skutočné siete trupu a zátky z GLB).
/opt/venv/bl/bin/python chk6.py -- --vids K0,J1a,J1b --out out/chk6.json"""
import sys, os, json, math, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
import argparse
ap = argparse.ArgumentParser(); ap.add_argument("--vids", default="K0,J1a,J1b"); ap.add_argument("--out", default="out/chk6.json")
ap.add_argument("--step", type=float, default=1.5); ap.add_argument("--dens", type=float, default=8.0)
C, _ = ap.parse_known_args(argv)
sys.argv = [sys.argv[0], "--out", "/tmp/claude-0/work/n4/o"]
import n4lib as L
import numpy as np
from mathutils import Vector
import klb6 as K6
import arms5 as AR
sys.path.insert(0, L.FIN + "/R5/mech")
import stack as ST

YA, ZA = K6.YA, K6.ZA
TOR = ["T_bok_L", "T_stred"]
res = {}


def xr(P):
    P = np.asarray(P, float)
    return np.c_[P[:, 0], np.hypot(P[:, 1] - YA, P[:, 2] - ZA)]


def poly_dist(Q, P):
    """2-D distance of points Q to closed polygon P (negative inside)"""
    Q = np.atleast_2d(Q); A = P; B = np.roll(P, -1, 0); AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-18)
    d = np.full(len(Q), np.inf); ins = np.zeros(len(Q), bool)
    for i in range(len(P)):
        t = np.clip(((Q - A[i]) @ AB[i]) / L2[i], 0, 1)
        Cc = A[i] + t[:, None] * AB[i]
        d = np.minimum(d, np.hypot(*(Q - Cc).T))
        y1, y2 = A[i, 1], B[i, 1]
        c = (y1 > Q[:, 1]) != (y2 > Q[:, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = A[i, 0] + (Q[:, 1] - y1) * (B[i, 0] - A[i, 0]) / (y2 - y1)
        ins ^= c & (Q[:, 0] < xi)
    return np.where(ins, -d, d)


def line_hits(tree, th, r, x0=90.0, x1=20.0):
    """all x where the line || X at (az th, r) crosses the mesh, from +x going -x"""
    y = YA + r * math.cos(math.radians(th)); z = ZA + r * math.sin(math.radians(th))
    o = Vector((x0, y, z)); d = Vector((-1, 0, 0)); xs = []
    for _ in range(40):
        h = tree.ray_cast(o, d, x0 - x1)
        if h[0] is None:
            break
        xs.append(h[0].x); o = h[0] + d * 1e-4
        if h[0].x < x1:
            break
    return xs


for jid in C.vids.split(","):
    t0 = time.time()
    for o in list(L.bpy.data.objects):
        L.bpy.data.objects.remove(o, do_unlink=True)
    L.STATIC.clear(); L.OBJ.clear(); L.ARM_OBJS.clear()
    L.load_static(0.0, base=False)
    t_tor = L.bvh([L.STATIC[n] for n in TOR])
    v, arms = L.build(jid, right=False)
    # plug (after the J1 face trim) without its ring r < 6.85 (ring + seat run inside the arm hub: C2 stack, 0.30 by design)
    ZCUT = L.copy(L.STATIC["zatka_L"], "_zatka_cut")
    _c = L.xcyl_key("_rc", 0, 6.85, 40.0, 70.0, "tien", n=128)
    L.boolean(ZCUT, _c); L.remove(_c); ZCUT.hide_render = True
    Lw = arms[1]
    R = dict(name=v["name_sk"], shift=v["shift"], dx=v["dx"], stack=round(v["stack"], 3))
    # ---- static black parts (plug, screws, 05)
    stat = [ZCUT, L.STATIC["zatka_skrutky_L"]] + [o for o in L.JOINT[1] if o not in L.ROTS[1]]
    t_blk = L.bvh(stat)
    t_all = L.bvh([L.STATIC[n] for n in TOR] + stat)
    # ---- arm surface samples near the shoulder (white shells + black tip) + rotating joint parts
    armobjs = [Lw["vonk"], Lw["vnut"], Lw["spicka"]]
    P = L.surface_points(armobjs, C.dens)
    Q = xr(P)
    keep = (P[:, 0] < 66.0) & (Q[:, 1] < 34.0)
    # points on the walls / bottom of the arm hole are covered by the hub (K0) or by cover 04 (J1): checked as parts
    keep &= ~(Q[:, 1] < v["arm_hole_r"] + 0.02)
    P = P[keep]
    R["arm_pts"] = int(len(P))
    # widths
    xmax = float(max(L.world_verts(o)[:, 0].max() for o in armobjs))
    R["robot_width_mm"] = round(2 * xmax, 1)
    R["arm_outer_x"] = round(xmax, 2)

    def sweep(angles):
        rows = []
        for a in angles:
            M = np.array(K6.swing_matrix(a))
            W = P @ M[:3, :3].T + M[:3, 3]
            bt, bb = 1e9, 1e9; pt = pb = None
            for p in W:
                q = Vector(p)
                h = t_tor.find_nearest(q, 12.0)
                if h[0] is not None and h[3] < bt:
                    bt, pt = h[3], h[0]
                h = t_blk.find_nearest(q, 12.0)
                if h[0] is not None and h[3] < bb:
                    bb, pb = h[3], h[0]
            rows.append((a, bt, bb, tuple(pt) if pt else None, tuple(pb) if pb else None))
        return rows

    angles = sorted(set(list(np.arange(K6.STOPS[0], K6.STOPS[1] + 1e-9, C.step)) + [0.0, K6.WORK[0], K6.WORK[1], K6.STOPS[1]]))
    rows = sweep(angles)
    def summ(rr):
        it = min(rr, key=lambda r: min(r[1], r[2]))
        return dict(min=round(min(it[1], it[2]), 3), at_deg=round(it[0], 1), part="trup" if it[1] <= it[2] else "zátka/05",
                    point=[round(c, 2) for c in (it[3] if it[1] <= it[2] else it[4])])
    rest = [r for r in rows if abs(r[0]) < 1e-9][0]
    R["gap_rest"] = dict(trup=round(rest[1], 3), zatka_05=round(rest[2], 3))
    R["gap_work_-45_130"] = summ([r for r in rows if K6.WORK[0] - 1e-9 <= r[0] <= K6.WORK[1] + 1e-9])
    R["gap_stops_-51_135.5"] = summ(rows)
    R["gap_at_stops"] = {str(K6.STOPS[0]): round(min(rows[0][1], rows[0][2]), 3), str(K6.STOPS[1]): round(min(rows[-1][1], rows[-1][2]), 3)}
    R["sweep"] = [[round(a, 1), round(bt, 3), round(bb, 3)] for a, bt, bb, _, _ in rows]

    # ---- C2 stack at this shift (pose independent where axisymmetric)
    stk = ST.build("C2", v["stack"])
    parts = {p.name: p for p in stk["parts"]}
    ring = parts["PLG_kruzok"].prof
    sc = K6.screw_tip(jid)
    R["screw"] = {k: (round(val, 3) if isinstance(val, float) else val) for k, val in sc.items()}
    R["screw"]["shop"] = K6.SCREWS[v["screw"]]["shop"]

    # ---- visible black lengths: torso socket rim (r 14) -> arm inner skin
    t_arm_in = L.bvh([Lw["vnut"]])
    def first_x(tree, th, r, x0=90.0):
        xs = line_hits(tree, th, r, x0)
        return min(xs) if xs else float("nan")
    vis = {}
    for nm, th in (("vzadu", 0), ("hore", 90), ("vpredu", 180), ("dole", 270)):
        rim = [x for x in line_hits(t_tor, th, 14.2) if x > 30]
        tx = max(rim) if rim else float("nan")
        rr = (v["arm_hole_r"] + 0.05) if v["arm_hole_r"] else 7.2
        ax = first_x(t_arm_in, th, rr)
        vis[nm] = dict(trup_x=round(tx, 2), ruka_x=round(ax, 2), medzera=round(ax - tx, 2))
        if jid != "K0":
            c = v["params"]
            vis[nm]["05_nad_trupom"] = round(c["x05"] - tx, 2)
            vis[nm]["04_mimo_ruky"] = round(ax - (c["x05"] + c["seam"]), 2)
    R["visible"] = vis

    if jid != "K0":
        c = v["params"]
        p04 = np.asarray(K6.j1_04_profile(jid)); p05 = np.asarray(K6.j1_05_profile(jid))
        rot = [o for o in L.ROTS[1]][0]
        # 04 (rotating, axisymmetric) vs every static part: pose independent -> one evaluation
        S04 = L.surface_points([rot], 10.0)
        d_tor = L.min_dist(S04, t_tor)[0]
        d_plug = L.min_dist(S04, L.bvh([L.STATIC["zatka_L"]]))[0]
        d_scr = L.min_dist(S04, L.bvh([L.STATIC["zatka_skrutky_L"]]))[0]
        d_05 = float(poly_dist(p04, p05).min()); d_05b = float(poly_dist(p05, p04).min())
        d_ring = float(poly_dist(p04, ring).min()); d_ring2 = float(poly_dist(ring, p04).min())
        lug = parts["PLG_doraz"].prof; seat = parts["PLG_sedlo"].prof
        R["kryt04_vs_static"] = dict(T_bok_L_stred=round(d_tor, 3), zatka_GLB=round(d_plug, 3), skrutky=round(d_scr, 3),
                                     krúžok05=round(min(d_05, d_05b), 3), krúžok_zátky_C2=round(min(d_ring, d_ring2), 3),
                                     doraz_C2=round(float(min(poly_dist(p04, lug).min(), poly_dist(lug, p04).min())), 3),
                                     sedlo_C2=round(float(min(poly_dist(p04, seat).min(), poly_dist(seat, p04).min())), 3))
        # 04 vs the drive parts (move against the arm when the clutch slips)
        drv = [p for p in stk["parts"] if p.role == "drive"]
        dd = min(float(min(poly_dist(p04, p.outline_xr()).min(), poly_dist(p.outline_xr(), p04).min())) for p in drv)
        R["kryt04_vs_pohon_C2"] = round(dd, 3)
        # 05 vs the arm hub parts (rotating) and 05 vs the arm at all poses = covered by the sweep (t_blk includes 05)
        armp = [p for p in stk["parts"] if p.role == "arm"]
        R["krúžok05_vs_náboj_C2"] = round(min(float(min(poly_dist(p05, p.outline_xr()).min(), poly_dist(p.outline_xr(), p05).min())) for p in armp), 3)
        # ring 05: thickness over the plug face, screws under it
        t05 = L.bvh([o for o in L.JOINT[1] if o.name.startswith("J1_05")])
        th05 = []
        for az in range(0, 360, 3):
            for rr in np.arange(K6.R05_IN + 0.1, c["r04"] - c["ch05"] - 0.05, 0.4):
                xs = line_hits(t05, az, rr)
                if len(xs) >= 2:
                    th05.append((max(xs) - min(xs), az, rr))
        mn = min(th05)
        sxs = []
        for az in K6.SCREW_AZ:
            xs = line_hits(L.bvh([L.STATIC["zatka_skrutky_L"]]), az, K6.SCREW_R)
            sxs.append(max(xs) if xs else float("nan"))
        R["kruzok05"] = dict(hrubka_min=round(mn[0], 2), kde_az=mn[1], kde_r=round(mn[2], 1), hrubka_max=round(max(th05)[0], 2),
                             cielo_zatky_zrovnane_na=c.get("trim"), hlavy_skrutiek_x=[round(x, 2) for x in sxs],
                             hlavy_pod_05=bool(max(sxs) < c["x05"]))
        # ---- seat of cover 04 in the arm: per azimuth, along the hole wall r_h
        rh = v["arm_hole_r"]
        # inner half before the hole: rebuild a clean inner half for the measurement
        clean = L.half_solid("_vnut_clean", "N4", "vnut", "biela", v["dx"])
        t_cl = L.bvh([clean])
        rows2 = []
        for th in range(0, 360, 2):
            xs = line_hits(t_cl, th, rh + 0.02)
            if len(xs) < 2:
                rows2.append((th, None)); continue
            x_in, x_se = min(xs), max(xs)
            rows2.append((th, (x_in, x_se)))
        ok_rows = [r for r in rows2 if r[1] is not None]
        x_in_max = max(r[1][0] for r in ok_rows); x_in_min = min(r[1][0] for r in ok_rows)
        seam_min = min(r[1][1] for r in ok_rows)
        # white rim around the hole: radial extent of the inner half beyond r_h at each azimuth
        rim = []
        for th in range(0, 360, 5):
            rr = rh
            while rr < rh + 12:
                xs = line_hits(t_cl, th, rr + 0.1)
                if len(xs) < 2:
                    break
                rr += 0.1
            rim.append((th, rr - rh))
        R["kryt04_v_ruke"] = dict(
            otvor_r=round(rh, 2), kryt_r=c["r04"], lepená_škára=K6.GLUE,
            lines_missing=[r[0] for r in rows2 if r[1] is None],
            vnut_skin_x=(round(x_in_min, 2), round(x_in_max, 2)),
            kryt_zadný_koniec=c["back"],
            presah_za_stenu_min=round(c["back"] - (x_in_max + 1.6), 2),
            k_švu_min=round(seam_min - c["back"], 2),
            kryt_vyčnieva_z_ruky=(round(x_in_min - (c["x05"] + c["seam"]), 2), round(x_in_max - (c["x05"] + c["seam"]), 2)),
            biely_lem_okolo_otvoru_min=round(min(r for _, r in rim), 2),
            biely_lem_az=[(t, round(r, 1)) for t, r in rim if t % 45 == 0])
        L.remove(clean)
        # ---- magnet posts of the cover (u 0.38 / 0.42, inset 3.5) vs 04
        mind = 1e9
        for u in (0.38, 0.42):
            sec = [float(np.ravel(q)[0]) for q in AR.section("N4", np.array([u]))]
            cc, w_ = sec[0], sec[3]
            z = -AR.L * u
            for side in (1, -1):
                for sy in (1, -1):
                    th_ = np.linspace(0, 2 * np.pi, 40, endpoint=False); pts = []
                    for s_ in np.linspace(0.25, 2.65, 12):
                        for r_ in np.linspace(0, 2.2, 5):
                            pts.append(np.c_[np.full(40, cc + side * s_), sy * (w_ - 3.5) + r_ * np.cos(th_), z + r_ * np.sin(th_)])
                    Wp = AR.to_world(np.concatenate(pts), "N4", v["dx"])
                    mind = min(mind, float(poly_dist(xr(Wp), p04).min()))
        R["kryt04_vs_magnet_stlpiky"] = round(mind, 2)
        R["arm_hole_vs_C2_hub"] = "kryt 04 = jeden výtlačok s nábojom ARM_naboj_rebro (čierna živica)"
    else:
        R["K0_ring_vs_arm_hole"] = "krúžok zátky r 6,7 v otvore ruky r 7,0 (0,3, skryté; kontrola C2)"
        # today's ring between torso and arm: arm inner skin around the hole r 7.0 vs plug ring / face
        S0 = L.surface_points([Lw["vnut"]], 10.0); Q0 = xr(S0)
        m0 = (Q0[:, 1] > 7.02) & (Q0[:, 1] < 9.0) & (S0[:, 0] < 52.0)
        R["K0_arm_around_hole_vs_plug"] = round(L.min_dist(S0[m0], t_blk)[0], 3)
    R["time_s"] = round(time.time() - t0, 1)
    res[jid] = R
    print(jid, json.dumps({k: v_ for k, v_ in R.items() if k != "sweep"}, ensure_ascii=False), flush=True)

os.makedirs(os.path.dirname(os.path.abspath(C.out)), exist_ok=True)
json.dump(res, open(C.out, "w"), indent=1, ensure_ascii=False)
print("saved", C.out)
