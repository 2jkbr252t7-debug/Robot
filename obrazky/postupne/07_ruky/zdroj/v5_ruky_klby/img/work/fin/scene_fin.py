"""NOVA mini - R5 FINAL sheets renders (arm shapes P/B1/N1..N4 x shoulder joints K0/J1..J5 and combinations).
COPY of R5/klb/work/scene_klb5.py (joint agent) + the 'armlook' shot of R5/img/work/scene_r5.py (shape agent).
Runs ./scene_v3_fin.py (= R5/klb/work/scene_v3_k5.py, unchanged: approved v3 materials / lights / cameras; arm dispatcher
R5/klb/arms5.py = P (R3 '0'), B1 (R4), N1..N4 (R5/tvar/variants_c.py snapshot, identical to the file)) WITHOUT its dispatch.

usage: /opt/venv/bl/bin/python -B scene_fin.py -- --shot S --arms B1,N3 --joints K0,J4 --res 500 --samples 16 --out DIR
joint ids: K0, J1..J5 (klb5.py) and combinations 'J4+J2' (first id gives the plug; the extra ids add their arm-side parts and
arm modifications).
shots:
  fup     front ortho, upper robot (no base), arms hanging                     -> fup_<arm>_<joint>.png
  hup     3/4 perspective upper robot, head pan --pan (20), left arm --deg (90) -> hup_<arm>_<joint>.png
  armlook arm alone in its local frame: zvonka / spredu / zhora (ortho, --ppm)  -> look_<view>_<arm>.png
  kfront / kp34 / kp34r   shoulder close-ups (joint agent cameras)              -> <shot>_<arm>_<joint>.png
  r01     whole robot from the front-left like R01 (--dv --pan --deg --span)    -> r01<tag>_<arm>_<joint>.png
  front   whole robot ortho from the front (with base)                          -> front_<arm>_<joint>.png
"""
import sys, os, math, json, argparse
WK = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(WK, "scene_v3_fin.py")
code = open(SRC).read()
code = code[:code.index('say("start", A.shot)')]
g = {"__file__": SRC, "__name__": "scene"}
exec(compile(code, SRC, "exec"), g)
globals().update({k: v for k, v in g.items() if not k.startswith("__")})
import bpy, bmesh
import numpy as np
from mathutils import Vector, Matrix

KD = "/tmp/claude-0/gapwf/fin/R5/klb"        # READ ONLY (joint agent): klb5.py, stl/
sys.path.insert(0, KD)
import klb5 as KL

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ap2 = argparse.ArgumentParser()
ap2.add_argument("--shot", default="fup")
ap2.add_argument("--arms", default="B1")
ap2.add_argument("--joints", default="K0")
ap2.add_argument("--deg", type=float, default=90.0)
ap2.add_argument("--base", type=int, default=1)
ap2.add_argument("--span", type=float, default=0.0)
ap2.add_argument("--pan", type=float, default=15.0)
ap2.add_argument("--dv", default="0.50,-1.0,0.22")
ap2.add_argument("--tgt", default="")
ap2.add_argument("--aspect", type=float, default=0.0)
ap2.add_argument("--tag", default="")
ap2.add_argument("--glow", type=float, default=2.0)
ap2.add_argument("--threads", type=int, default=3)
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


def variant(jid, arm):
    """klb5 variant, or a combination 'J4+J2' (plug + static parts from the first id; arm-side parts and arm mods of all)"""
    ids = jid.split("+")
    v = KL.variant(ids[0], arm)
    have = set(p["id"] for p in v["parts"])
    mods = dict(v.get("arm_mods") or {})
    for e_id in ids[1:]:
        e = KL.variant(e_id, arm)
        assert abs(e["dx"] - v["dx"]) < 1e-9, "combination with different arm shifts"
        for p in e["parts"]:
            if p["id"] in have or p["role"] != "rotating":
                continue
            v["parts"].append(p); have.add(p["id"])
        mods.update(e.get("arm_mods") or {})
    v["arm_mods"] = mods
    return v


def load_joint(jid, arm, sides=(1, -1)):
    clear_joint()
    v = variant(jid, arm)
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


def arm_mods(arm_objs, v, arm):
    """the variant's changes of the LEFT arm shells (rest pose, world) - same code as R5/klb/work/scene_klb5.py"""
    mods = v.get("arm_mods") or {}
    if "pocket" in mods:
        pk = mods["pocket"]
        o = arm_objs["vonk"]; apply_all(o)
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


def vec(s, default):
    return Vector(tuple(float(t) for t in s.split(","))) if s else Vector(default)


sc.render.threads = B.threads
try:
    mt = mat("svetlo")
    mt.node_tree.nodes["Principled BSDF"].inputs["Emission Strength"].default_value = B.glow
except Exception:
    pass

say("FIN shot", B.shot, B.arms, B.joints)
R_ = A.res
pairs = [(a, j) for a in B.arms.split(",") for j in B.joints.split(",")]
if B.shot in ("kfront", "kp34", "kp34r"):
    static_scene(0.0, False)
    if B.shot == "kfront":
        dv = (0, -1, 0)
        span = B.span or 52.0
        tgt = tuple(vec(B.tgt, (54.0, 0.0, -22.0)))
        rig_follow_camera(dv, (50, 0, -17))
        cam_ortho(tgt, dv, span, (R_, int(R_ * (B.aspect or 1.1))))
        deg = 0.0
    else:
        span = B.span or 58.0
        tgt = vec(B.tgt, (50.0, -5.0, -21.0))
        cam_p34(tgt, vec(B.dv, (0.42, -1.0, 0.26)) if B.dv != "0.50,-1.0,0.22" else (0.42, -1.0, 0.26), span,
                (R_, int(R_ * (B.aspect or 1.0))))
        deg = 0.0 if B.shot == "kp34" else B.deg
    save_cam(B.shot + B.tag, dict(deg=deg))
    for arm, j in pairs:
        v = load_joint(j, arm)
        arms = build_pair(arm, j, v)
        if deg:
            pose_left(arms, deg)
        render(f"{B.shot}{B.tag}_{arm}_{j}")
elif B.shot == "fup":
    static_scene(0.0, B.base == 1)
    dv = (0, -1, 0)
    rig_follow_camera(dv)
    zlo, zhi = (-100.0 if B.base == 1 else -88.0), 93.0
    wmm = B.span or 164.0
    cam_ortho((0, 0, (zlo + zhi) / 2), dv, wmm, (R_, int(round(R_ * (zhi - zlo) / wmm))))
    save_cam("fup" + B.tag, dict(zlo=zlo, zhi=zhi, wmm=wmm))
    for arm, j in pairs:
        v = load_joint(j, arm)
        build_pair(arm, j, v)
        render(f"fup{B.tag}_{arm}_{j}")
elif B.shot == "front":
    static_scene(0.0, B.base == 1)
    dv = (0, -1, 0)
    rig_follow_camera(dv)
    zlo = Z_FLOOR - 2.0 if B.base else -92.0
    zhi = 93.0
    wmm = B.span or 176.0
    cam_ortho((0, 0, (zlo + zhi) / 2), dv, wmm, (R_, int(round(R_ * (zhi - zlo) / wmm))))
    save_cam("front" + B.tag, dict(zlo=zlo, zhi=zhi))
    for arm, j in pairs:
        v = load_joint(j, arm)
        build_pair(arm, j, v)
        render(f"front{B.tag}_{arm}_{j}")
elif B.shot == "hup":
    # 3/4 upper robot (fixed v3 light rig), head pan --pan, left arm raised --deg
    static_scene(B.pan, B.base == 1)
    dv = vec(B.dv, (0.95, -0.80, 0.30)) if B.dv != "0.50,-1.0,0.22" else Vector((0.95, -0.80, 0.30))
    tgt = vec(B.tgt, (10.0, -10.0, 4.0))
    span = B.span or 196.0
    cam_p34(tgt, dv, span, (R_, int(R_ * (B.aspect or 1.05))))
    save_cam("hup" + B.tag, dict(deg=B.deg, pan=B.pan))
    for arm, j in pairs:
        v = load_joint(j, arm)
        arms = build_pair(arm, j, v)
        if B.deg:
            pose_left(arms, B.deg)
        render(f"hup{B.tag}_{arm}_{j}")
elif B.shot == "r01":
    static_scene(B.pan, True)
    floor(True)
    dv = vec(B.dv, (0.50, -1.0, 0.22)).normalized()
    lens = 120
    zf, ztop = Z_FLOOR, 88.0
    tgt = vec(B.tgt, (6.0, -4.0, (zf + ztop) / 2 + 2.0))
    span = (ztop - zf) * (B.span or 1.16)
    cam_d.type = "PERSP"; cam_d.lens = lens; cam_d.sensor_fit = "VERTICAL"; cam_d.sensor_height = 24
    sc.render.resolution_x, sc.render.resolution_y = R_, int(R_ * (B.aspect or 1.2))
    CAM.location = tgt + dv * (span * lens / 24)
    CAM.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler()
    vl.update()
    save_cam("r01" + B.tag, dict(pan=B.pan, deg=B.deg))
    for arm, j in pairs:
        v = load_joint(j, arm)
        arms = build_pair(arm, j, v)
        if B.deg:
            pose_left(arms, B.deg)
        render(f"r01{B.tag}_{arm}_{j}")
elif B.shot == "armlook":
    # the left arm alone in its local frame (upright, no splay), same scale for all arms (shape agent's camera)
    views = [("zvonka", (1, 0, 0)), ("spredu", (0, -1, 0)), ("zhora", (0, -1e-4, 1))]
    first = True
    for arm in B.arms.split(","):
        clear_arms()
        d = build_arm_variant(arm, DX, local=True)
        ARM_OBJS.extend(d.values())
        vl.update()
        for view, dv in views:
            rig_follow_camera(dv, (0.0, 0.0, -36.0))
            if view == "zhora":
                cam_ortho((0.0, 0.0, 0.0), dv, 40.0, (int(40 * A.ppm), int(40 * A.ppm)))
            else:
                cam_ortho((0.0, 0.0, -36.0), dv, 40.0, (int(40 * A.ppm), int(82 * A.ppm)))
            vl.update()
            if first:
                save_cam("look_" + view)
            render(f"look_{view}_{arm}")
        first = False
else:
    say("unknown shot", B.shot)
say("FIN done")
