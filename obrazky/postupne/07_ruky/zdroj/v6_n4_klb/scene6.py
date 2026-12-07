"""v6 renders: ruka N4 s kĺbom K0 / J1a / J1b.
/opt/venv/bl/bin/python -B scene6.py -- --shots d1,d2,... --vids K0,J1a,J1b --res 700 --samples 16 --out DIR
detail ramena (ľavé rameno robota = +X):  d1_spredu d2_sikmo d3_zboku d4_zozadu d5_hore d6_rez
celý robot:  r1_spredu r2_zozadu r3_zlava r4_sprava r5_zhora r6_sikmo_vlavo r7_sikmo_vpravo r8_sikmo_zozadu r9_r01"""
import sys, os, math, json, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
import argparse
ap6 = argparse.ArgumentParser()
ap6.add_argument("--shots", default="d1"); ap6.add_argument("--vids", default="K0,J1a,J1b")
ap6.add_argument("--res", type=int, default=600); ap6.add_argument("--samples", type=int, default=16)
ap6.add_argument("--out", default="/tmp/claude-0/work/n4/prev"); ap6.add_argument("--threads", type=int, default=4)
ap6.add_argument("--exposure", type=float, default=-0.3)
B6, _ = ap6.parse_known_args(argv)
sys.argv = [sys.argv[0], "--out", B6.out, "--samples", str(B6.samples), "--exposure", str(B6.exposure)]
import n4lib as L
import numpy as np
import bpy, bmesh
from mathutils import Vector, Matrix
import klb6 as K6
sys.path.insert(0, L.FIN + "/R5/mech")
import stack as ST

sc, vl, CAM, cam_d = L.sc, L.vl, L.CAM, L.cam_d
sc.render.threads = B6.threads
os.makedirs(B6.out, exist_ok=True)
SHOTS = B6.shots.split(",")
DETAIL = [s for s in SHOTS if s.startswith("d")]
ROBOT = [s for s in SHOTS if s.startswith("r")]


def cam_p34(tgt, dv, span, res, lens=120.0):
    dv = Vector(dv).normalized()
    cam_d.type = "PERSP"; cam_d.lens = lens; cam_d.sensor_fit = "VERTICAL"; cam_d.sensor_height = 24
    sc.render.resolution_x, sc.render.resolution_y = res
    CAM.location = Vector(tgt) + dv * (span * lens / 24)
    CAM.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler()
    vl.update()


def cam_ortho(tgt, dv, w, h, ppm):
    dv = Vector(dv).normalized()
    res = (int(round(w * ppm)), int(round(h * ppm)))
    L.cam_ortho(tuple(tgt), tuple(dv), w, res)
    if abs(dv.z) > 0.99:       # top view: image up = back (+Y), right = +X
        CAM.rotation_euler = (0.0, 0.0, 0.0); vl.update()


def render(name):
    sc.render.filepath = os.path.join(B6.out, name + ".png")
    t = time.time()
    bpy.ops.render.render(write_still=True)
    L.say(f"SHOT {name} {time.time() - t:.0f} s")


RIG0 = [(-380, -520, 430), (560, -330, 180), (60, 120, 760), (330, 520, 330)]


def fixed_rig(mx=1, my=1):
    """the approved v3 perspective light rig (mirrored for views from the right / from behind)"""
    for Lt, p in zip(L.LIGHTS, RIG0):
        q = Vector((p[0] * mx, p[1] * my, p[2]))
        Lt.location = q
        Lt.rotation_euler = (L.CTR - q).to_track_quat("-Z", "Y").to_euler()


def set_floor(on):
    L.floor(on)


# --------------------------------------------------------------------------------------------- shot table
def detail_cam(shot):
    R = B6.res
    if shot == "d1_spredu":
        L.rig_follow_camera((0, -1, 0), (50, 0, -17)); cam_ortho((55.0, 0.0, -21.0), (0, -1, 0), 48, 54, R / 48); return 0.0
    if shot == "d4_zozadu":
        L.rig_follow_camera((0, 1, 0), (50, 0, -17)); cam_ortho((55.0, 0.0, -21.0), (0, 1, 0), 48, 54, R / 48); return 0.0
    fixed_rig()
    if shot == "d2_sikmo":
        cam_p34((52.0, -4.0, -20.0), (0.42, -1.0, 0.26), 60.0, (R, R)); return 0.0
    if shot == "d3_zboku":
        cam_p34((52.0, 1.0, -18.0), (0.80, -0.12, 1.0), 56.0, (R, R)); return 0.0
    if shot == "d5_hore":
        cam_p34((53.0, -12.0, -15.0), (0.55, -1.0, 0.30), 66.0, (R, R)); return 90.0
    if shot == "d6_rez":
        L.rig_follow_camera((0, -1, 0), (55, 0, -17)); cam_ortho((58.0, 3.0, -17.0), (0, -1, 0), 46, 46, R / 46); return 0.0
    raise SystemExit("unknown " + shot)


def robot_cam(shot):
    R = B6.res
    zf = L.Z_FLOOR
    if shot in ("r1_spredu", "r2_zozadu", "r3_zlava", "r4_sprava"):
        dv = {"r1_spredu": (0, -1, 0), "r2_zozadu": (0, 1, 0), "r3_zlava": (1, 0, 0), "r4_sprava": (-1, 0, 0)}[shot]
        L.rig_follow_camera(dv)
        w = 170.0 if shot in ("r1_spredu", "r2_zozadu") else 130.0
        z0, z1 = zf - 3.0, 90.0
        cam_ortho((0.0, 0.0, (z0 + z1) / 2), dv, w, z1 - z0, R / 170.0)
        return 0.0, 0.0, False
    if shot == "r5_zhora":
        L.rig_follow_camera((0, -1e-4, 1)); cam_ortho((0.0, 0.0, 0.0), (0, 0, 1), 170, 130, R / 170.0); return 0.0, 0.0, False
    if shot == "r6_sikmo_vlavo":      # robot's left-front (left = +X)
        dv, pan = (0.75, -1.0, 0.36), 0.0; fixed_rig(-1, 1)
    elif shot == "r7_sikmo_vpravo":
        dv, pan = (-0.75, -1.0, 0.36), 0.0; fixed_rig(1, 1)
    elif shot == "r8_sikmo_zozadu":
        dv, pan = (0.80, 1.0, 0.40), 0.0; fixed_rig(-1, -1)
    elif shot == "r9_r01":
        fixed_rig()
        set_floor(True)
        dv = Vector((0.50, -1.0, 0.22)).normalized()
        lens = 120; ztop = 88.0
        tgt = Vector((6.0, -4.0, -19.0)); span = (ztop - zf) * 1.16
        cam_d.type = "PERSP"; cam_d.lens = lens; cam_d.sensor_fit = "VERTICAL"; cam_d.sensor_height = 24
        sc.render.resolution_x, sc.render.resolution_y = R, int(R * 1.2)
        CAM.location = tgt + dv * (span * lens / 24)
        CAM.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler()
        vl.update()
        return 15.0, 0.0, True
    else:
        raise SystemExit("unknown " + shot)
    cam_p34((0.0, -2.0, (zf + 90.0) / 2), dv, (90.0 - zf) * 1.12, (R, int(R * 1.15)))
    return pan, 0.0, False


# --------------------------------------------------------------------------------------------- section helpers
def arm_shells(v):
    """the left arm as print shells (outer cover 1.2, inner half 1.6) for the section"""
    for k in ("vonk", "vnut"):
        o = L.ARMS[1][k]
        L.apply_mods(o)
        rows, top, bot = L.VA.pebble_rows("N4", 150, 180, inset=1.2 if k == "vonk" else 1.6)
        Kk, N = rows.shape[:2]
        W = L.VA.to_world(rows.reshape(-1, 3), "N4", v["dx"]).reshape(Kk, N, 3)
        ins = L.rows_solid("_ins", W, "tien", c_top=L.VA.to_world(top, "N4", v["dx"]), c_bot=L.VA.to_world(bot, "N4", v["dx"]))
        L.boolean(o, ins); L.remove(ins)
    L.ARMS[1]["jadro"].hide_render = True


def stack_objs(v):
    """C2 stack at this version's shift (left side, rest): static / arm / drive parts"""
    out = []
    stk = ST.build("C2", v["stack"])
    for p in stk["parts"]:
        key = L.COLMAP.get(p.color, "ocel")
        if p.name.startswith("M4"):
            sc_ = K6.SCREWS[v["screw"]]; h0 = 56.5 + v["stack"]
            prof = [(h0 - sc_["L"], 0.0), (h0 - sc_["L"], 2.0), (h0, 2.0), (h0, 3.5), (h0 + sc_["k"], 3.5), (h0 + sc_["k"], 0.0)]
            o = L.revolve("C2_" + p.name, prof, "ocel")
        elif p.mag is not None:
            m = p.mag; a = math.radians(m["az"])
            o = L.xcyl_key("C2_" + p.name, 0, m["d"] / 2, m["x0"], m["x1"], "magnet", y=K6.YA + m["r"] * math.cos(a),
                           z=K6.ZA + m["r"] * math.sin(a), n=32)
        elif p.az is not None:
            o = sector(p.name, p.prof, p.az, key)
        else:
            o = L.revolve("C2_" + p.name, p.prof, key)
        out.append(o)
    return out


def sector(name, prof, az, key, n=48):
    P = np.asarray(prof, float); M = len(P)
    th = np.radians(np.linspace(az[0], az[1], n))
    Vv = np.array([[(x, K6.YA + r * math.cos(t), K6.ZA + r * math.sin(t)) for (x, r) in P] for t in th]).reshape(-1, 3)
    F = []
    for i in range(n - 1):
        for j in range(M):
            j1 = (j + 1) % M
            F.append((i * M + j, i * M + j1, (i + 1) * M + j1, (i + 1) * M + j))
    F.append(tuple(range(M))[::-1]); F.append(tuple((n - 1) * M + j for j in range(M)))
    ob = L.make("C2_" + name, Vv, F, key)
    L.fix_normals(ob)
    return ob


CAP_RULES = [("zatka_skrutky", (0.36, 0.37, 0.40)), ("zatka", (0.20, 0.32, 0.58)), ("C2_PLG", (0.20, 0.32, 0.58)),
             ("J1_05", (0.50, 0.33, 0.70)), ("J1_04", (0.06, 0.52, 0.56)), ("C2_ARM_naboj", (0.06, 0.52, 0.56)),
             ("C2_ARM_rebro", (0.06, 0.52, 0.56)), ("C2_DRV_unasac", (0.90, 0.56, 0.18)), ("C2_DRV_magnet", (0.78, 0.80, 0.84)),
             ("C2_M4", (0.62, 0.64, 0.68)), ("C2_BRG", (0.78, 0.80, 0.84)), ("C2_ARM_podlozka", (0.62, 0.64, 0.68)),
             ("C2_ORING", (0.15, 0.15, 0.16)), ("T_spodok", (0.42, 0.54, 0.70)), ("T_bok_L", (0.93, 0.70, 0.42)),
             ("T_stred", (0.90, 0.68, 0.40)), ("A_vonk", (0.98, 0.80, 0.55)), ("A_vnut", (0.95, 0.70, 0.40)),
             ("A_spicka", (0.25, 0.25, 0.27))]


def cap_colour(n):
    for pre, c in CAP_RULES:
        if n.startswith(pre):
            return c
    return None


def plug_for_section():
    """GLB plug minus its v2 ring / bore (the C2 ring, 694 and seat are drawn as stack parts)"""
    z = L.STATIC["zatka_L"]
    c = L.xcyl_key("_rc", 0, 6.85, 44.5, 70.0, "tien", n=128)
    L.boolean(z, c); L.remove(c)


# --------------------------------------------------------------------------------------------- main
MANI = {}
for vid in B6.vids.split(","):
    for shot in DETAIL:
        for o in list(bpy.data.objects):
            if o.type == "MESH":
                bpy.data.objects.remove(o, do_unlink=True)
        L.STATIC.clear(); L.OBJ.clear(); L._g["FLOOR"] = None; L.ARM_OBJS.clear()
        L.load_static(0.0, base=False)
        deg = detail_cam(shot)
        v, arms = L.build(vid)
        if deg:
            L.pose(deg, 1)
        if shot == "d6_rez":
            arm_shells(v)
            plug_for_section()
            extra = stack_objs(v)
            for o in list(sc.objects):
                if o.type == "MESH" and (o.name.startswith(("AP_", "T_bok_P", "zatka_P", "zatka_skrutky_P")) or o.name.endswith("_P")):
                    o.hide_render = True
            objs = [o for o in sc.objects if o.type == "MESH" and not o.hide_render]
            for o in objs:
                c = cap_colour(o.name)
                if c:
                    L.CAPN[o.name] = c
            L.section_box(objs, (30.0, 3.0, -48.0), (90.0, 60.0, 14.0), plane=(1, 3.0))
        render(f"{shot}_{vid}")
        MANI[f"{shot}_{vid}"] = dict(deg=deg)
    if ROBOT:
        for o in list(bpy.data.objects):
            if o.type == "MESH":
                bpy.data.objects.remove(o, do_unlink=True)
        L.STATIC.clear(); L.OBJ.clear(); L._g["FLOOR"] = None; L.ARM_OBJS.clear()
        cur_pan = None
        for shot in ROBOT:
            pan = 15.0 if shot == "r9_r01" else 0.0
            if cur_pan != pan:
                for o in list(bpy.data.objects):
                    if o.type == "MESH":
                        bpy.data.objects.remove(o, do_unlink=True)
                L.STATIC.clear(); L.OBJ.clear(); L._g["FLOOR"] = None; L.ARM_OBJS.clear()
                L.load_static(pan, base=True)
                v, arms = L.build(vid)
                cur_pan = pan
            set_floor(False)
            robot_cam(shot)
            render(f"{shot}_{vid}")
json.dump(MANI, open(os.path.join(B6.out, "manifest.json"), "w"), indent=1)
L.say("DONE")
