"""R5/klb: build the exact meshes (STL + STEP where build123d solids) of the joint looks J1..J5 (+ K0), LEFT side, frame B,
rest pose.  CAD venv:   /opt/venv/cad/bin/python build_klb5.py [J1,J2,...] [--arms B1,R]
Writes stl/<J>/<part>[_<arm>].stl, step/<J>/..., build_klb5.json (validity, volume, bbox).
Plug recipe = R1/img_v2/work/parts_v2.py via R4/klb/build_klb.py (face = torso surface - recess, body r 13.5, ring r 6.5
to x 52.5, seat r 5 to 57.5, cavity, gear slot, 3 countersunk M2 at r 9 / 12-4-8 o'clock, 2 pin holes); re-implemented
here with the recess / screw radius / screws as parameters.  Never writes outside R5/klb."""
import os, sys, json, math, struct
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R1/img_v2/work")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4")
import numpy as np
import klb5 as K
import arms5 as AR
import g2 as G
import t4_common as C
from build123d import (Box, Pos, Plane, Polyline, make_face, revolve, extrude, Axis, Solid, Face, Vector, export_stl,
                       export_step, split, Keep)

YA, ZA = K.YA, K.ZA
P = dict(G.PLUG)
REP = {}


def lathe(pts):
    w = Polyline(*[(float(a), float(r), 0) for a, r in pts], close=True)
    return revolve(make_face(w), Axis.X, 360)


def on_sh(s):
    return Pos(0, YA, ZA) * s


def rev(profile):
    return on_sh(lathe([tuple(p) for p in np.asarray(profile)]))


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def xcyl(r, x0, x1, y=YA, z=ZA):
    return Solid.make_cylinder(r, x1 - x0, Plane(origin=(x0, y, z), z_dir=(1, 0, 0)))


def union(lst):
    s = lst[0]
    for q in lst[1:]:
        s = s + q
    return s


def _rec(key, ok, vol, bb):
    REP[key] = dict(valid=bool(ok), volume=round(float(vol), 2), bbox=[round(float(v), 3) for v in bb])
    print(f"{key:34s} valid {ok} vol {vol:9.2f} bbox x {bb[0]:.2f}..{bb[3]:.2f} y {bb[1]:.2f}..{bb[4]:.2f} z {bb[2]:.2f}..{bb[5]:.2f}",
          flush=True)


def save(s, jid, name):
    d = os.path.join(HERE, "stl", jid); os.makedirs(d, exist_ok=True)
    ds = os.path.join(HERE, "step", jid); os.makedirs(ds, exist_ok=True)
    bb = s.bounding_box()
    export_stl(s, os.path.join(d, name + ".stl"), tolerance=0.01, angular_tolerance=0.1)
    try:
        export_step(s, os.path.join(ds, name + ".step"))
    except Exception as e:
        print("step failed", name, e)
    _rec(f"{jid}/{name}", s.is_valid and len(s.solids()) >= 1, s.volume,
         (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z))
    REP[f"{jid}/{name}"]["solids"] = len(s.solids())
    return s


def save_mesh(V, F, jid, name):
    """numpy triangle mesh -> binary STL (+ watertightness / volume check)"""
    d = os.path.join(HERE, "stl", jid); os.makedirs(d, exist_ok=True)
    V = np.asarray(V, float); F = np.asarray(F, int)
    A, B, Cc = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    N = np.cross(B - A, Cc - A)
    vol = float(np.einsum("ij,ij->i", A, np.cross(B, Cc)).sum() / 6.0)
    Ed = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    _, cnt = np.unique(np.sort(Ed, axis=1), axis=0, return_counts=True)
    _, cntd = np.unique(Ed, axis=0, return_counts=True)
    closed = bool((cnt == 2).all() and (cntd == 1).all())          # manifold + consistently oriented
    nl = np.linalg.norm(N, axis=1); nl[nl == 0] = 1
    N = N / nl[:, None]
    with open(os.path.join(d, name + ".stl"), "wb") as f:
        f.write(b"R5 klb5 mesh".ljust(80, b" "))
        f.write(struct.pack("<I", len(F)))
        for n, a, b, c in zip(N, A, B, Cc):
            f.write(struct.pack("<12fH", *n, *a, *b, *c, 0))
    bb = np.r_[V.min(0), V.max(0)]
    _rec(f"{jid}/{name}", closed and vol > 0, vol, bb)
    REP[f"{jid}/{name}"]["closed"] = closed
    return vol


# ------------------------------------------------------------------------------------------------ plug
def face_x(y, z, recess):
    return C.x_surface(float(y), float(z)) - recess


def plug(recess=1.0):
    ny, nz = 41, 41
    gy = np.linspace(YA - 16.0, YA + 16.0, ny); gz = np.linspace(ZA - 16.0, ZA + 16.0, nz)
    pts = [[Vector(face_x(y, z, recess), float(y), float(z)) for z in gz] for y in gy]
    face = Face.make_surface_from_array_of_points(pts)
    prism = extrude(face, amount=14.0, dir=(-1, 0, 0))
    body = on_sh(lathe([(P["neck_x"][0], 0), (P["neck_x"][0], P["neck_r"]), (P["neck_x"][1], P["neck_r"]),
                        (P["neck_x"][1], P["body_r"]), (51.0, P["body_r"]), (51.0, 0)]))
    body = body & prism
    ringp = on_sh(lathe([(43.0, 0), (43.0, P["ring_r"]), (P["ring_x1"], P["ring_r"]), (P["ring_x1"], P["seat_r"]),
                         (P["seat_x1"], P["seat_r"]), (P["seat_x1"], 0)]))
    return body + ringp


def plug_cuts(pl, recess=1.0, screw_r=9.0, screws=True, screw_x=None):
    cav = on_sh(lathe([(38.0, 0), (38.0, P["cav_r"]), (P["cav_x1"], P["cav_r"]), (44.4, 3.5), (47.05, 3.5), (47.05, 2.6),
                       (48.55, 2.6), (48.55, 3.5), (51.05, 3.5), (51.05, 3.8), (51.9, 3.8), (51.9, 2.3), (58.0, 2.3),
                       (58.0, 0)]))
    pl = pl - cav
    pl = pl - box(38.0, P["slot_x1"], YA - P["slot_hw"], YA + P["slot_hw"], ZA - 15.0, ZA - 2.0)
    heads = []
    for h in (12, 4, 8):
        y, z = G.clock_pt(h, screw_r)
        xf = face_x(y, z, recess) if screw_x is None else min(face_x(y, z, recess), screw_x)
        if screws:
            pl = pl - xcyl(1.1, 38.0, xf + 1.0, y, z)
            pl = pl - Solid.make_cone(1.1, 2.6, 1.5, Plane(origin=(xf - 0.95, y, z), z_dir=(1, 0, 0)))
            hd = Solid.make_cone(1.0, 1.85, 0.85, Plane(origin=(xf - 0.92, y, z), z_dir=(1, 0, 0))) + xcyl(1.0, 34.0, xf - 0.9, y, z)
            hd = hd - box(xf - 0.6, xf + 0.1, y - 0.55, y + 0.55, z - 0.55, z + 0.55)
            heads.append(hd)
        else:   # J5: M2 brass inserts from the back (blind holes from x 38.6, screws through the T_bok_L lip from inside)
            pl = pl - xcyl(1.6, 38.0, 42.6, y, z)
    for h in (10, 2):
        y, z = G.clock_pt(h, P["screw_r"])
        pl = pl - xcyl(1.0, 38.0, 40.5, y, z)
    return pl, (union(heads) if heads else None)


def trim(pl, x_t):
    """flat plug face at x_t inside the socket where the torso-following face is higher (bottom of the socket)"""
    return pl - rev(np.array([(x_t, K.RING_R + 0.2), (70.0, K.RING_R + 0.2), (70.0, 15.0), (x_t, 15.0)]))


# ------------------------------------------------------------------------------------------------ J2 cap (numpy mesh)
def cap_mesh(arm):
    R_, TH, top, bot = K.j2_cap_grid(arm, nr=46, nt=180)
    return grid_mesh(R_, TH, top, bot)


def grid_mesh(R_, TH, top, bot):
    """closed mesh of the solid between bot(r, th) and top(r, th) on a polar grid about the shoulder axis (row 0 = r 0)"""
    nr, nt = R_.shape
    Y = YA + R_ * np.cos(TH); Z = ZA + R_ * np.sin(TH)
    Vt = np.stack([top, Y, Z], -1)            # (nr, nt, 3)
    Vb = np.stack([bot, Y, Z], -1)
    V = []; F = []

    def vid(arr):
        base = len(V)
        V.extend(arr.reshape(-1, 3).tolist())
        return base
    # top: centre + rings 1..nr-1 ; bottom same (reversed)
    bt = vid(Vt[1:]); ct = len(V); V.append(Vt[0, 0].tolist())
    bb = vid(Vb[1:]); cb = len(V); V.append(Vb[0, 0].tolist())
    n1 = nr - 1

    def idx(base, i, j):
        return base + i * nt + (j % nt)
    for j in range(nt):
        F.append((ct, idx(bt, 0, j), idx(bt, 0, j + 1)))
        F.append((cb, idx(bb, 0, j + 1), idx(bb, 0, j)))
    for i in range(n1 - 1):
        for j in range(nt):
            a, b, c, d = idx(bt, i, j), idx(bt, i + 1, j), idx(bt, i + 1, j + 1), idx(bt, i, j + 1)
            F += [(a, b, c), (a, c, d)]
            a, b, c, d = idx(bb, i, j), idx(bb, i + 1, j), idx(bb, i + 1, j + 1), idx(bb, i, j + 1)
            F += [(a, c, b), (a, d, c)]
    # side wall (outer ring of top -> outer ring of bottom)
    i = n1 - 1
    for j in range(nt):
        a, b, c, d = idx(bt, i, j), idx(bb, i, j), idx(bb, i, j + 1), idx(bt, i, j + 1)
        F += [(a, b, c), (a, c, d)]
    V = np.array(V); F = np.array(F)
    # orientation: make the volume positive
    A, B, Cc = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    if np.einsum("ij,ij->i", A, np.cross(B, Cc)).sum() < 0:
        F = F[:, ::-1]
    return V, F, dict(top_min=float(top.min()), top_max=float(top.max()), back_min=float(bot.min()),
                      back_at_r_max=float(bot[-1].min()))


# ------------------------------------------------------------------------------------------------ builds
def build(jid, arms):
    if jid == "K0":
        pl, sc = plug_cuts(plug())
        save(pl, jid, "PLG_zatka_K0"); save(sc, jid, "PLG_skrutky")
    elif jid == "J1":
        pl = plug() + rev(K.j1_05_profile())
        pl, sc = plug_cuts(pl)
        save(pl, jid, "PLG_zatka_J1"); save(sc, jid, "PLG_skrutky")
        save(rev(K.j1_04_profile()), jid, "ARM_kryt04_J1")
    elif jid == "J2":
        pl, sc = plug_cuts(plug())
        save(pl, jid, "PLG_zatka_K0"); save(sc, jid, "PLG_skrutky")
        for a in arms:
            V, F, info = cap_mesh(a)
            save_mesh(V, F, jid, f"ARM_disk_J2_{a}")
            REP[f"{jid}/ARM_disk_J2_{a}"].update({k: round(v, 3) for k, v in info.items()})
    elif jid == "J3":
        c = K.J3
        pl = plug()
        pl = pl - rev(np.array([(c["x0"] - 0.1, c["slot"][0]), (70.0, c["slot"][0]), (70.0, c["slot"][1]), (c["x0"] - 0.1, c["slot"][1])]))
        pc = c["pcb"]
        pl = pl - rev(np.array([(pc["x"][0] - 0.05, pc["r"][0] - 0.1), (pc["x"][1] + 0.05, pc["r"][0] - 0.1),
                                (pc["x"][1] + 0.05, pc["r"][1] + 0.1), (pc["x"][0] - 0.05, pc["r"][1] + 0.1)]))
        # wire channel D1.6 from the PCB pocket to the plug back at r 12.0, 6 o'clock (az 270)
        pl = pl - xcyl(0.8, 37.5, pc["x"][0] + 0.1, YA, ZA - 11.9)
        pl = trim(pl, c["trim_x"])
        pl, sc = plug_cuts(pl, screw_r=c["screw_r"])
        save(pl, jid, "PLG_zatka_J3"); save(sc, jid, "PLG_skrutky_J3")
        # ring: annulus r0..r1 from x0, top = torso surface + proud (face prism with negative recess), capped at x_cap
        r0, r1 = c["r"]
        ring = rev(np.array([(c["x0"], r0), (60.0, r0), (60.0, r1), (c["x0"], r1)]))
        ny, nz = 41, 41
        gy = np.linspace(YA - 14.0, YA + 14.0, ny); gz = np.linspace(ZA - 14.0, ZA + 14.0, nz)
        pts = [[Vector(face_x(y, z, -c["proud"]), float(y), float(z)) for z in gz] for y in gy]
        prism = extrude(Face.make_surface_from_array_of_points(pts), amount=14.0, dir=(-1, 0, 0))
        ring = ring & prism & box(30.0, c["x_cap"], -20, 30, -40, 10)
        save(ring, jid, "PLG_svetlovod_J3")
        save(rev(K.j3_pcb_profile()), jid, "PLG_dps_J3")
    elif jid == "J4":
        pl = plug() - rev(K.j4_pocket_profile())
        pl, sc = plug_cuts(pl, screw_x=K.J4H["pocket"]["x_floor"])
        save(pl, jid, "PLG_zatka_J4"); save(sc, jid, "PLG_skrutky")
        save(rev(K.j4_collar_profile()), jid, "ARM_golier_J4")
    elif jid == "J4k":
        pl = trim(plug(), K.J4["trim_x"])
        pl, sc = plug_cuts(pl)
        save(pl, jid, "PLG_zatka_J4k"); save(sc, jid, "PLG_skrutky")
        for a in arms:
            R_, TH, top, bot = K.j4_drum_grid(a, K.arm_dx("J4k", a))
            V, F, info = grid_mesh(R_, TH, top, bot)
            save_mesh(V, F, jid, f"ARM_bubon_J4k_{a}")
            REP[f"{jid}/ARM_bubon_J4k_{a}"].update(dict(rd=round(K.j4_rd(a)[0], 3), outer_min=round(float(top.min()), 3),
                                                       outer_max=round(float(top.max()), 3)))
    elif jid == "J5":
        pl, _ = plug_cuts(plug(K.J5["recess"]), recess=K.J5["recess"], screws=False)
        save(pl, jid, "PLG_zatka_J5")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    arms = ["B1", "R"]
    if "--arms" in sys.argv:
        arms = sys.argv[sys.argv.index("--arms") + 1].split(",")
        args = [a for a in args if a != sys.argv[sys.argv.index("--arms") + 1]]
    jids = args[0].split(",") if args else list(K.ALL)
    for j in jids:
        build(j, arms)
    p = os.path.join(HERE, "build_klb5.json")
    old = json.load(open(p)) if os.path.exists(p) else {}
    old.update(REP)
    json.dump(old, open(p, "w"), indent=1)
