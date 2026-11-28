"""quick exploded peek of the C2 stack (verification only): /opt/venv/bl/bin/python peek.py out.png"""
import sys, os, math
import bpy
from mathutils import Vector
D = "/tmp/claude-0/gapwf/fin/R5/mech/stl/C2"
out = sys.argv[-1]
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.engine = "CYCLES"; sc.cycles.samples = 12; sc.cycles.device = "CPU"
sc.render.threads_mode = "FIXED"; sc.render.threads = 2
sc.render.resolution_x, sc.render.resolution_y = 640, 400
sc.render.film_transparent = False
w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs[0].default_value = (0.92, 0.92, 0.9, 1); w.node_tree.nodes["Background"].inputs[1].default_value = 1.0


def mat(name, col, rough=0.5, metal=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*col, 1); b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal
    return m


M = dict(black=mat("k", (0.03, 0.03, 0.03), 0.4), steel=mat("s", (0.7, 0.7, 0.72), 0.3, 1.0), grey=mat("g", (0.35, 0.55, 0.8), 0.5),
         white=mat("w", (0.8, 0.8, 0.78), 0.5), mag=mat("m", (0.75, 0.2, 0.2), 0.3, 0.5), rub=mat("r", (0.1, 0.1, 0.12), 0.8))
parts = [("PRINT_PLG_zatka", "black", 0), ("BRG_694_A1", "steel", -14), ("ORING_7x10x1p5", "rub", 4), ("BRG_6700_vnut", "steel", 10),
         ("BRG_6700_vonk", "steel", 10), ("PRINT_ARM_naboj_rebro", "white", 22), ("ARM_podlozka_M8", "steel", 30),
         ("M4_DIN6912_M4x16", "steel", 46), ("PRINT_DRV_unasac", "grey", 38)] + [(f"DRV_magnet_5x2_{i}", "mag", 44) for i in range(1, 8)]
for name, m, dx in parts:
    bpy.ops.wm.stl_import(filepath=os.path.join(D, name + ".stl"))
    o = bpy.context.selected_objects[0]
    o.data.materials.append(M[m]); o.location.x += dx
    for p in o.data.polygons:
        p.use_smooth = False
cam = bpy.data.cameras.new("c"); co = bpy.data.objects.new("c", cam); sc.collection.objects.link(co); sc.camera = co
cam.lens = 60
tgt = Vector((70, 3, -17)); pos = tgt + Vector((120, -110, 60))
co.location = pos; co.rotation_euler = (tgt - pos).to_track_quat("-Z", "Y").to_euler()
for loc, e in (((60, -60, 60), 3000), ((140, 40, 20), 1500)):
    l = bpy.data.lights.new("l", "POINT"); l.energy = e * 2.5; lo = bpy.data.objects.new("l", l); lo.location = loc; sc.collection.objects.link(lo)
sc.render.filepath = out
bpy.ops.render.render(write_still=True)
