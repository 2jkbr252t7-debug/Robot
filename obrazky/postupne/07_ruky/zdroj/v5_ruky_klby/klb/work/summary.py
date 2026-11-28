"""collect klb5_summary.json from klb5.VARIANTS + chk_klb5.json + build_klb5.json"""
import sys, os, json
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import klb5 as K
chk = json.load(open(os.path.join(HERE, "chk_klb5.json")))
bld = json.load(open(os.path.join(HERE, "build_klb5.json")))
out = {}
for j in K.ALL:
    v = K.VARIANTS[j]
    e = dict(name_sk=v["name_sk"], idea_sk=v["idea_sk"], look_sk=v.get("look_sk", ""), visible_sk=v["visible_sk"],
             rotates_with=v["rotates_with"], shift=v["shift"], arms={})
    for a, c in chk.get(j, {}).items():
        r = dict(dx=c["dx"], robot_width=c["robot_width"], arm_hole_r=c["arm_hole_r"])
        if "C_sweep_white_T_bok_L" in c:
            w = c["C_sweep_white_T_bok_L"]; s = c["C_sweep_all_static"]
            r["white_gap_rest_min_stop"] = [w["rest"], w["min_m45_135"], w["at_140_5"]]
            r["arm_vs_all_static_rest_min_stop"] = [s["rest"], s["min_m45_135"], s["at_140_5"], s["min_part"]]
        for k, q in c.items():
            if k.startswith("A_"):
                r[k] = {n: x["min"] for n, x in q.items()}
            if k.startswith("B_"):
                r[k] = q["min"]
            if k.startswith("D_") and isinstance(q, list):
                r[k] = [(x["part"], x["dist"]) for x in q[:2]]
            if k.startswith("D_cap"):
                r[k] = q
        r["C2_screw_tip"] = c["D_C2_screw_tip"]
        r["visible_len_front_top_bottom_back"] = [c["E_visible"][n]["length"] for n in ("vpredu", "hore", "dole", "vzadu")]
        r["visible_len_at_r"] = c["E_visible_at_r"]
        e["arms"][a] = r
    if j == "J4":
        e["hood_r"] = {a: round(K.j4_rc(a), 2) for a in ("B1", "R")}
    e["parts"] = []
    for p in v["parts"]:
        e["parts"].append(dict(id=p["id"], name_sk=p["name_sk"], role=p["role"], mat=p["mat"], per_arm=bool(p.get("per_arm")),
                               show=p.get("show", True)))
    e["meshes"] = {k: q for k, q in bld.items() if k.startswith(j + "/")}
    out[j] = e
json.dump(out, open(os.path.join(HERE, "klb5_summary.json"), "w"), indent=1, ensure_ascii=False)
print("ok", list(out))
