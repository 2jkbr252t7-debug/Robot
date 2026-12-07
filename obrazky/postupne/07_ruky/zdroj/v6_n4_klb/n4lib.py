"""NOVA mini – v6: ruka N4 + kĺb ramena K0 / J1a / J1b.  Spoločná knižnica pre Blender (bpy): scéna, materiály, svetlá
a kamery sú prevzaté bez zmeny z v5 (R5/img/work/fin/scene_v3_fin.py); trup, hlava a podstavec sa načítajú z uloženého
celku NOVA_mini_celok_ruka_A.glb (27. 11.), ruka N4 sa generuje z variants_c (snapshot v5), kĺb z klb6.py.

Rámec B: mm, Z hore, predok −Y, ľavá strana robota +X; os ramena || X cez (y 3, z −17); podlaha z −116,5."""
import os, sys, math, json
import numpy as np

FIN = "/tmp/claude-0/gapwf/fin"
SRC = FIN + "/R5/img/work/fin/scene_v3_fin.py"
GLB = os.environ.get("N4_GLB", "/tmp/claude-0/work/glb/NOVA_mini_celok_3D/NOVA_mini_celok_ruka_A.glb")
HERE6 = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE6)
sys.path.insert(0, FIN + "/R5/klb")

_code = open(SRC).read()
_code = _code[:_code.index('say("start", A.shot)')]
_g = {"__file__": SRC, "__name__": "scene"}
exec(compile(_code, SRC, "exec"), _g)
globals().update({k: v for k, v in _g.items() if not k.startswith("__")})
import bpy, bmesh                       # noqa: E402
from mathutils import Vector, Matrix    # noqa: E402
from mathutils.bvhtree import BVHTree   # noqa: E402
import klb6 as K6                       # noqa: E402

Z_OFF = 116.5                           # GLB: (frame B + z 116.5) * 0.001, Y-up
STATIC = {}                             # name -> object (frame B)
HEAD_PAN = ("B_hlava_skrupina", "B_displej", "B_ram_displeja", "B_oci_len_vizualizacia", "B_led_kruzky", "B_usi",
            "B_krk_predna_polovica", "B_krk_zadna_polovica", "B_usko_kryt", "B_usko_lozisko")
DROP = ("A_", "AP_", "zatka", "kabel")


def load_static(pan=0.0, base=True, keep_plug=True):
    """torso + head + neck + base from the saved whole-robot GLB, in frame B, materials re-made with the v3 recipes"""
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=GLB)
    new = [o for o in bpy.data.objects if o not in before]
    root = [o for o in new if o.type == "EMPTY"]
    Mfix = Matrix.Translation((0, 0, -Z_OFF)) @ Matrix.Diagonal((1000.0, 1000.0, 1000.0, 1.0))
    for o in new:
        if o.type != "MESH":
            continue
        Mw = o.matrix_world.copy()
        o.parent = None
        o.data.transform(Mfix @ Mw)
        o.matrix_world = Matrix.Identity(4)
    meshes = [o for o in new if o.type == "MESH"]
    for o in root:
        bpy.data.objects.remove(o, do_unlink=True)
    for o in meshes:
        n = o.name
        if n.startswith(DROP) and not (keep_plug and n.startswith("zatka")):
            bpy.data.meshes.remove(o.data); continue
        if not base and n.startswith("Z_"):
            bpy.data.meshes.remove(o.data); continue
        keys = [m.name.split(".")[0] for m in o.data.materials if m]
        o.data.materials.clear()
        for k in keys or ["biela"]:
            o.data.materials.append(mat(k if k in SPEC else "biela"))
        for p in o.data.polygons:
            p.use_smooth = True
        STATIC[n] = o
        OBJ[n] = o
    if pan:
        R = Matrix.Rotation(math.radians(pan), 4, "Z")
        for n in HEAD_PAN:
            if n in STATIC:
                STATIC[n].data.transform(R)
    vl.update()
    return STATIC


# --------------------------------------------------------------------------------------------- solids of revolution
def revolve(name, prof, key, n=192, sector=None):
    """closed solid of revolution about the shoulder axis from an (x, r) polygon (counter-clockwise or not)"""
    P = np.asarray(prof, float)
    M = len(P)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    Vv = np.array([[(x, K6.YA + r * math.cos(t), K6.ZA + r * math.sin(t)) for (x, r) in P] for t in th]).reshape(-1, 3)
    F = []
    for i in range(n):
        i1 = (i + 1) % n
        for j in range(M):
            j1 = (j + 1) % M
            F.append((i * M + j, i * M + j1, i1 * M + j1, i1 * M + j))
    ob = make(name, Vv, F, key)
    bm = bmesh.new(); bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges[:], dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(ob.data); bm.free()
    for p in ob.data.polygons:
        p.use_smooth = True
    smooth(ob, 30)
    return ob


# --------------------------------------------------------------------------------------------- arm + joint
JOINT = {1: [], -1: []}
ROTS = {1: [], -1: []}
ARMS = {}


def clear_all_arms():
    for side in (1, -1):
        for o in JOINT[side]:
            try:
                remove(o)
            except Exception:
                pass
        JOINT[side].clear(); ROTS[side].clear()
    clear_arms()
    ARMS.clear()


def cut_hole(o, r, x0, x1, n=256):
    c = xcyl_key("_hole", 0, r, x0, x1, "tien", n=n)
    apply_mods(o)
    boolean(o, c)
    remove(c)


def build(jid, arm="N4", right=True, plug_from_glb=True):
    """arms (left + mirrored right) and joint parts of variant jid in the rest pose"""
    clear_all_arms()
    v = K6.variant(jid)
    L = build_arm_variant(arm, v["dx"])
    if v.get("arm_hole_r"):
        for k in ("vnut", "jadro"):
            cut_hole(L[k], v["arm_hole_r"], 30.0, v["arm_hole_x1"])
        for k in ("vnut",):
            bevel(L[k], 0.3, 3, 40); smooth(L[k], 40)
    parts = {}
    for p in v["parts"]:
        if p.get("glb"):
            src = STATIC.get(p["glb"])
            if src is None:
                continue
            src.hide_render = False
            continue
        o = revolve(p["id"] + "_L", p["profile"], p["mat"])
        parts[p["id"]] = (o, p["role"] == "rotating")
    # hide the GLB plug when the variant brings its own
    for n in ("zatka_L", "zatka_P", "zatka_skrutky_L", "zatka_skrutky_P"):
        if n in STATIC:
            STATIC[n].hide_render = n.split("_L")[0].split("_P")[0] in v.get("hide_glb", ())
            STATIC[n].hide_viewport = STATIC[n].hide_render
    arms = {1: L}
    for o, rot in parts.values():
        JOINT[1].append(o)
        if rot:
            ROTS[1].append(o)
    if right:
        arms[-1] = {k: mirror_copy(o, o.name.replace("A_", "AP_")) for k, o in L.items()}
        for o, rot in parts.values():
            c = mirror_copy(o, o.name[:-2] + "_P")
            JOINT[-1].append(c)
            if rot:
                ROTS[-1].append(c)
    for d in arms.values():
        ARM_OBJS.extend(d.values())
    ARMS.update(arms)
    vl.update()
    return v, arms


def pose(deg, side=1):
    """swing one arm (+ = forward / up) with its rotating joint parts"""
    Mw = np.array(K6.swing_matrix(deg))
    if side == -1:
        Mw = np.array(K6.mirror_matrix(Mw))
    M = M4(Mw)
    for o in list(ARMS.get(side, {}).values()) + ROTS[side]:
        o.matrix_world = M
    vl.update()


# --------------------------------------------------------------------------------------------- distance helpers
def bvh(objs):
    """one BVH of several objects (world coordinates, modifiers applied)"""
    Vs, Fs, off = [], [], 0
    dg = bpy.context.evaluated_depsgraph_get()
    for o in objs:
        oe = o.evaluated_get(dg)
        me = oe.to_mesh()
        Mw = np.array(o.matrix_world)
        n = len(me.vertices)
        co = np.empty(n * 3); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3) @ Mw[:3, :3].T + Mw[:3, 3]
        me.calc_loop_triangles()
        tri = np.empty(len(me.loop_triangles) * 3, dtype=np.int64); me.loop_triangles.foreach_get("vertices", tri)
        Vs.append(co); Fs.append(tri.reshape(-1, 3) + off); off += n
        oe.to_mesh_clear()
    V_ = np.concatenate(Vs); F_ = np.concatenate(Fs)
    return BVHTree.FromPolygons([tuple(v) for v in V_], [tuple(map(int, f)) for f in F_], epsilon=0.0)


def surface_points(objs, density=12.0):
    """random points on the surfaces (density per mm2) + vertices"""
    rng = np.random.default_rng(7)
    out = []
    dg = bpy.context.evaluated_depsgraph_get()
    for o in objs:
        oe = o.evaluated_get(dg); me = oe.to_mesh()
        Mw = np.array(o.matrix_world)
        n = len(me.vertices)
        co = np.empty(n * 3); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3) @ Mw[:3, :3].T + Mw[:3, 3]
        me.calc_loop_triangles()
        tri = np.empty(len(me.loop_triangles) * 3, dtype=np.int64); me.loop_triangles.foreach_get("vertices", tri)
        tri = tri.reshape(-1, 3)
        A_, B_, C_ = co[tri[:, 0]], co[tri[:, 1]], co[tri[:, 2]]
        area_ = 0.5 * np.linalg.norm(np.cross(B_ - A_, C_ - A_), axis=1)
        cnt = rng.poisson(area_ * density)
        idx = np.repeat(np.arange(len(tri)), cnt)
        u = rng.random(len(idx)); w = rng.random(len(idx))
        m = u + w > 1; u[m] = 1 - u[m]; w[m] = 1 - w[m]
        P = A_[idx] + u[:, None] * (B_[idx] - A_[idx]) + w[:, None] * (C_[idx] - A_[idx])
        out.append(np.concatenate([co, P]))
        oe.to_mesh_clear()
    return np.concatenate(out)


def min_dist(P, tree, cap=8.0):
    """min distance of points P to the BVH (and the point index)"""
    best, bi = 1e9, -1
    for i, p in enumerate(P):
        r = tree.find_nearest(Vector(p), cap)
        if r[0] is not None and r[3] < best:
            best, bi = r[3], i
    return best, bi


def inside(tree, P, d=Vector((0.31, 0.57, 0.76))):
    """odd number of ray hits -> inside a closed mesh"""
    out = np.zeros(len(P), bool)
    dd = d.normalized()
    for i, p in enumerate(P):
        o = Vector(p); k = 0
        for _ in range(60):
            h = tree.ray_cast(o, dd, 500.0)
            if h[0] is None:
                break
            k += 1; o = h[0] + dd * 1e-4
        out[i] = k % 2 == 1
    return out
