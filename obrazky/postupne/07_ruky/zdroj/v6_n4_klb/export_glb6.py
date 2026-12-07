"""v6: celý robot s rukou N4 a kĺbom K0 / J1a / J1b ako GLB (skutočná mierka, m, Y hore; robot stojí na podlahe).
/opt/venv/bl/bin/python -B export_glb6.py -- --vids K0,J1a,J1b --out DIR"""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
import argparse
ap = argparse.ArgumentParser(); ap.add_argument("--vids", default="K0,J1a,J1b"); ap.add_argument("--out", default="/tmp/claude-0/work/n4/glb")
E6, _ = ap.parse_known_args(argv)
sys.argv = [sys.argv[0], "--out", E6.out]
import n4lib as L
import bpy

os.makedirs(E6.out, exist_ok=True)
L.DROP = ("A_", "AP_", "zatka")          # keep the internal cables as in the 27. 11. model
NAMES = {"K0": "NOVA_mini_N4_K0_dnesny_kruzok.glb", "J1a": "NOVA_mini_N4_J1a_valec_plus0p8.glb",
         "J1b": "NOVA_mini_N4_J1b_valec_plus2p5.glb"}
rep = {}
for vid in E6.vids.split(","):
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    L.STATIC.clear(); L.OBJ.clear(); L.ARM_OBJS.clear(); L._g["FLOOR"] = None
    L.load_static(0.0, base=True)
    v, arms = L.build(vid)
    objs = [o for o in bpy.context.scene.objects if o.type == "MESH" and not o.hide_render]
    # readable object names
    ren = {"A_vonk": "ruka_L_vonkajsi_kryt", "A_vnut": "ruka_L_vnutorna_cast", "A_spicka": "ruka_L_cierna_spicka",
           "A_jadro": "ruka_L_tien_svu", "AP_vonk": "ruka_P_vonkajsi_kryt", "AP_vnut": "ruka_P_vnutorna_cast",
           "AP_spicka": "ruka_P_cierna_spicka", "AP_jadro": "ruka_P_tien_svu"}
    for o in objs:
        n = o.name
        if n in ren:
            o.name = ren[n]
        elif n.startswith("J1_04_"):
            o.name = ("klb_04_kryt_na_ruke_" + n.split("_")[-1]).replace("_" + vid + "_", "_")
        elif n.startswith("J1_05_"):
            o.name = "klb_05_celo_zatky_" + n.split("_")[-1]
    root = bpy.data.objects.new("NOVA_mini_" + vid, None); bpy.context.scene.collection.objects.link(root)
    root.scale = (0.001, 0.001, 0.001); root.location = (0, 0, -L.Z_FLOOR * 0.001)
    for o in objs:
        o.parent = root
    bpy.ops.object.select_all(action="DESELECT")
    for o in objs:
        o.select_set(True)
    root.select_set(True)
    p = os.path.join(E6.out, NAMES[vid])
    bpy.ops.export_scene.gltf(filepath=p, export_format="GLB", use_selection=True, export_apply=True, export_yup=True,
                              export_cameras=False, export_lights=False, export_extras=False)
    rep[vid] = dict(file=NAMES[vid], kB=os.path.getsize(p) // 1024, objects=len(objs), names=sorted(o.name for o in objs))
    L.say("GLB", p, rep[vid]["kB"], "kB", len(objs))
json.dump(rep, open(os.path.join(E6.out, "glb_report.json"), "w"), indent=1, ensure_ascii=False)
