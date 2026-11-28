"""R5/klb previews / finals of the joint looks J1..J5 (+ K0) on arm B1 and the round stand-in R (arms5.py).
Runs work/scene_v3_k5.py (= R4 scene_v3_r4.py with the arm dispatcher arms5) WITHOUT its dispatch and reuses its scene,
material, light and camera functions (approved v3 look).
usage: /opt/venv/bl/bin/python -B scene_klb5.py -- --shot S --arms B1,R --joints K0,J1,.. --res 500 --samples 16 --out DIR
shots: kfront (front ortho close-up, left shoulder), kp34 (frontal 3/4 close-up, arm hanging), kp34r (same, arm raised
--deg), kside (3/4 from the outer side, arm hanging), front (whole robot from the front, ortho), r01 (whole robot like R01)
Output DIR/<shot>_<arm>_<joint>.png (+ <shot>_cam.json).  --export 1: writes the render meshes of the changed arm shells
(J4 white blade + black cap, J2 pocketed cover) to ../stl/<J>/A_*_<arm>.stl."""
import sys, os, math, json, argparse
WK = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(WK, "scene_v3_k5.py")
code = open(SRC).read()
code = code[:code.index('say("start", A.shot)')]
g = {"__file__": SRC, "__name__": "scene"}
exec(compile(code, SRC, "exec"), g)
globals().update({k: v for k, v in g.items() if not k.startswith("__")})
import bpy, bmesh
import numpy as np
from mathutils import Vector, Matrix

KD = os.path.dirname(WK)
sys.path.insert(0, KD)
import klb5 as KL

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ap2 = argparse.ArgumentParser()
ap2.add_argument("--shot", default="kfront")
ap2.add_argument("--arms", default="B1")
ap2.add_argument("--joints", default="K0,J1,J2,J3,J4,J5")
ap2.add_argument("--deg", type=float, default=90.0)
ap2.add_argument("--base", type=int, default=1)
ap2.add_argument("--span", type=float, default=0.0)
ap2.add_argument("--pan", type=float, default=15.0)
ap2.add_argument("--dv", default="0.50,-1.0,0.22")
ap2.add_argument("--export", type=int, default=0)
ap2.add_argument("--glow", type=float, default=2.0)
B, _ = ap2.parse_known_args(argv)

JOINT_OBJS = []
ROT = {1: [], -1: []}


def clear_joint():
    for o in list(JOINT_OBJS):
        try:
            remove(o)
        except Exception:
            pass
    JOINT_OBJS.clear(); ROT[1].clear(); ROT[-1].clear()


def add_obj(o, side, rotating):
    JOINT_OBJS.append(o)
    if rotating:
        ROT[side].append(o)


def load_joint(jid, arm, sides=(1, -1)):
    clear_joint()
    v = KL.variant(jid, arm)
    for p in v["parts"]:
        if not p.get("show", True):
            continue
        o = imp(p["stl"], p["id"] + "_L", p["mat"], sm=True, ang=30)
        objs = {1: o}
        if -1 in sides:
            objs[-1] = mirror_copy(o, p["id"] + "_P")
        for s_, ob in objs.items():
            add_obj(ob, s_, p["role"] == "rotating")
    vl.update()
    return v


def apply_all(o):
    apply_mods(o)


def cyl_cutter(name, r, x0, x1, n=128):
    return xcyl_key(name, 0, r, x0, x1, "tien", n=n)


def box_obj(name, lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    V_ = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    ob = make(name, V_, F, "tien", sm=False)
    fix_normals(ob)
    return ob


def arm_mods(arm_objs, v, arm):
    """apply the variant's changes to the LEFT arm shells (rest pose, world)"""
    mods = v.get("arm_mods") or {}
    if "pocket" in mods:
        pk = mods["pocket"]
        o = arm_objs["vonk"]; apply_all(o)
        # pocket floor below the cap back (the cap follows the cover; floor flat 0.3 below its lowest back point)
        x0 = min(world_verts(JOINT_OBJS[[q.name for q in JOINT_OBJS].index("ARM_disk_J2_L")])[:, 0]) - 0.3
        c = cyl_cutter("_pocket", pk["r"], x0, 95.0)
        boolean(o, c); remove(c)
        smooth(o, 40)
    if "hood" in mods:
        hd = mods["hood"]
        for k in hd.get("halves", ("vnut", "vonk")):
            o = arm_objs[k]; apply_all(o)
            top = copy(o, o.name + "_vrch")
            c_in = cyl_cutter("_h_in", hd["r"] - hd["seam"] / 2, 30.0, 95.0, n=256)
            boolean(top, c_in, "INTERSECT"); remove(c_in)
            c_out = cyl_cutter("_h_out", hd["r"] + hd["seam"] / 2, 30.0, 95.0, n=256)
            boolean(o, c_out); remove(c_out)
            top.data.materials.clear(); top.data.materials.append(mat("cierna"))
            for q in (o, top):
                bevel(q, 0.25, 2, 40); smooth(q, 40)
            arm_objs[k + "_vrch"] = top
    if "drum_cut" in mods:
        dc = mods["drum_cut"]
        for k in ("vnut", "vonk", "jadro"):
            o = arm_objs[k]; apply_all(o)
            c1 = cyl_cutter("_dc1", dc["r"], 30.0, 95.0)
            b1 = box_obj("_dc2", (30, -40, dc["z_above"]), (95, 45, 30))
            boolean(o, c1); boolean(o, b1)
            remove(c1); remove(b1)
            if k != "jadro":
                bevel(o, 0.3, 3, 40)
            smooth(o, 40)
    return arm_objs


def build_pair(arm, jid, v, right=True):
    clear_arms()
    Lp = build_arm_variant(arm, v["dx"])
    Lp = arm_mods(Lp, v, arm)
    arms = {1: Lp}
    if right:
        arms[-1] = {k: mirror_copy(o, o.name.replace("A_", "AP_")) for k, o in Lp.items()}
    for d in arms.values():
        ARM_OBJS.extend(d.values())
    vl.update()
    if B.export and v.get("arm_mods"):
        dd = os.path.join(KD, "stl", jid); os.makedirs(dd, exist_ok=True)
        for k in ("vnut", "vonk", "vnut_vrch", "vonk_vrch"):
            if k in Lp:
                o = Lp[k]
                apply_all(o)
                export_obj(o, os.path.join(dd, f"A_{k}_render_{arm}.stl"))
                say("exported", k, arm)
    return arms


def pose_left(arms, deg):
    pose_arm(arms[1], deg, 1)
    Mw = M4(KL.swing_matrix(deg))
    for o in ROT[1]:
        o.matrix_world = Mw
    vl.update()


def cam_p34(tgt, dv, span, res, lens=120.0):
    dv = Vector(dv).normalized()
    cam_d.type = "PERSP"; cam_d.lens = lens; cam_d.sensor_fit = "VERTICAL"; cam_d.sensor_height = 24
    sc.render.resolution_x, sc.render.resolution_y = res
    CAM.location = Vector(tgt) + dv * (span * lens / 24)
    CAM.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler()
    vl.update()


def static_scene(pan, base):
    load_t4(T_EXT); load_head(pan)
    if base:
        load_base()


sc.render.threads = int(os.environ.get("K5_THREADS", "2"))
# glow of the light ring: brighter emission than the default 'svetlo' (2.0) only if asked
try:
    mt = mat("svetlo")
    mt.node_tree.nodes["Principled BSDF"].inputs["Emission Strength"].default_value = B.glow
except Exception:
    pass

say("K5 shot", B.shot, B.arms, B.joints)
R_ = A.res
pairs = [(a, j) for a in B.arms.split(",") for j in B.joints.split(",")]
if B.shot in ("kfront", "kp34", "kp34r", "kside"):
    static_scene(0.0, False)
    if B.shot == "kfront":
        dv = (0, -1, 0)
        span = B.span or 52.0
        tgt = (54.0, 0.0, -22.0)
        rig_follow_camera(dv, (50, 0, -17))
        cam_ortho(tgt, dv, span, (R_, int(R_ * 1.1)))
        deg = 0.0
    elif B.shot == "kside":
        span = B.span or 60.0
        cam_p34((58.0, 0.0, -24.0), (1.0, -0.55, 0.30), span, (R_, R_))
        deg = 0.0
    else:
        span = B.span or 58.0
        cam_p34((50.0, -5.0, -21.0), (0.42, -1.0, 0.26), span, (R_, R_))
        deg = 0.0 if B.shot == "kp34" else B.deg
    save_cam(B.shot, dict(deg=deg))
    for arm, j in pairs:
        v = load_joint(j, arm)
        arms = build_pair(arm, j, v)
        if deg:
            pose_left(arms, deg)
        render(f"{B.shot}_{arm}_{j}")
elif B.shot == "front":
    static_scene(0.0, B.base == 1)
    dv = (0, -1, 0)
    rig_follow_camera(dv)
    zlo = Z_FLOOR - 2.0 if B.base else -90.0
    zhi = 93.0
    wmm = 176.0
    cam_ortho((0, 0, (zlo + zhi) / 2), dv, wmm, (R_, int(round(R_ * (zhi - zlo) / wmm))))
    save_cam("front", dict(zlo=zlo, zhi=zhi))
    for arm, j in pairs:
        v = load_joint(j, arm)
        build_pair(arm, j, v)
        render(f"front_{arm}_{j}")
elif B.shot == "r01":
    static_scene(B.pan, True)
    floor(True)
    dv = Vector(tuple(float(t) for t in B.dv.split(","))).normalized()
    lens = 120
    zf, ztop = Z_FLOOR, 88.0
    tgt = Vector((6.0, -4.0, (zf + ztop) / 2 + 2.0))
    span = (ztop - zf) * (B.span or 1.16)
    cam_d.type = "PERSP"; cam_d.lens = lens; cam_d.sensor_fit = "VERTICAL"; cam_d.sensor_height = 24
    sc.render.resolution_x, sc.render.resolution_y = R_, int(R_ * 1.2)
    CAM.location = tgt + dv * (span * lens / 24)
    CAM.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler()
    vl.update()
    save_cam("r01", dict(pan=B.pan))
    for arm, j in pairs:
        v = load_joint(j, arm)
        arms = build_pair(arm, j, v)
        if B.deg:
            pose_left(arms, B.deg)
        render(f"r01_{arm}_{j}")
else:
    say("unknown shot", B.shot)
say("K5 done")
