"""R5/tvar: collect the numbers of the variants_c arms -> out/nums_c.json (CAD venv)
sources: variants_c.py (shape), out/chk_final.json (chk_c.py = R4 chk_b gap method, full resolution), out/room_*.json
(room_c.py), out/fit_<v>.json (R3/mech/fit.py options M1 + M2b, run with the variant's arm dx), out/look_nums.json"""
import sys, os, json, glob
sys.dont_write_bytecode = True
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import variants_c as VA
CH = json.load(open(os.path.join(HERE, "out", "chk_final.json")))
ROOM = {}
for f in glob.glob(os.path.join(HERE, "out", "room_*.json")):
    ROOM.update(json.load(open(f)))
LK = json.load(open(os.path.join(HERE, "out", "look_nums.json")))
out = {}
for v in list(VA.VIDS) + ["X1"]:
    c = CH[v]; rm = ROOM[v]
    fit = {}
    fp = os.path.join(HERE, "out", f"fit_{v}.json")
    if os.path.exists(fp):
        for r in json.load(open(fp)):
            p = r["parts"]
            wo = min(p.items(), key=lambda kv: kv[1]["margin_out"]); wi = min(p.items(), key=lambda kv: kv[1]["margin_in"])
            fit[r["option"]] = dict(fits=bool(r["fits"]), drv_wall_out=p["DRV_unasac"]["wall_out"], drv_wall_in=p["DRV_unasac"]["wall_in"],
                                    worst_out=dict(part=wo[0], wall=wo[1]["wall_out"], req=wo[1]["req_out"], margin=wo[1]["margin_out"]),
                                    worst_in=dict(part=wi[0], wall=wi[1]["wall_in"], req=wi[1]["req_in"], margin=wi[1]["margin_in"]),
                                    points_outside=int(sum(q["points_outside"] for q in p.values())), governing=r["governing"])
    c22, ti22, to22, w22, _, _ = [float(np.asarray(a)) for a in VA.section(v, 0.22)]
    out[v] = dict(name=VA.params(v)["name"], thickness_max=c["thickness_max"], width_max=c["width_max"], ratio_t_w=c["ratio_t_w"],
                  thickness_joint=c["thickness_at_joint_u022"], width_joint=c["width_at_joint_u022"],
                  cover_joint=round(to22, 2), inner_joint=round(ti22, 2),
                  gap_rest=c["gap_rest"], gap_min_m45_135=c["gap_min_-45_135"], gap_min_angle=c["gap_min_angle"],
                  gap_at_140p5=c["gap_at_140.5"], gap_at_m45=c["gap_at_-45"],
                  arm_dx=VA.arm_dx(v), shell_shift_out_xin=float(VA.params(v).get("XIN", 0.0)),
                  robot_width_over_arms=c["robot_width_over_arms"], outermost_world_x=c["outermost_world_x"], outermost_u=c["outermost_u"],
                  innermost_world_x=c["innermost_world_x"], axis_skin_x=c["axis_skin_x"], axis_inside_wall1_2_x=c["axis_inside_wall1.2_x"],
                  joint_room_max_disc_r_wall1_2=rm["max_disc_r_wall1.2"],
                  joint_room_x_range_wall1_2={k.split("_r")[1]: val for k, val in rm.items() if k.startswith("wall1.2_r")},
                  fit=fit, look=LK.get(v), params={k: val for k, val in VA.params(v).items() if k not in ("name", "ref")})
    print(v, {k: out[v][k] for k in ("thickness_max", "width_max", "ratio_t_w", "gap_rest", "gap_min_m45_135", "gap_at_140p5",
                                      "robot_width_over_arms", "joint_room_max_disc_r_wall1_2")},
          {o: (f["fits"], f["drv_wall_out"], f["worst_out"]["part"], f["worst_out"]["wall"]) for o, f in fit.items()})
json.dump(out, open(os.path.join(HERE, "out", "nums_c.json"), "w"), indent=1, ensure_ascii=False)
