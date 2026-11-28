"""R5/mech/summarize_c.py - collect the stack, envelopes, fit table (out/fit_*.json), minimum thickness / width
(out/minthk_c.json) and the clutch / strength numbers (out/calc_c.json) into out/summary_c.json (machine readable) and
print a compact table."""
import json, os, sys, glob
sys.dont_write_bytecode = True
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import stack as ST
O = os.path.join(HERE, "out")
S = dict(frame="B: mm, Z up, front -Y, robot LEFT +X; LEFT arm at rest, arm dx -1.0; right = mirror x -> -x; shoulder axis || X "
               "through (y 3, z -17)", chosen=ST.CHOSEN, bought=ST.BOUGHT, layouts={})
for oid, o in ST.options().items():
    env = ST.envelope(o, np.arange(0.0, 10.01, 0.25))
    S["layouts"][oid] = dict(title=o["title"], meta={k: v for k, v in o["meta"].items() if k not in ("contacts", "rigid")},
                             envelope_bands=ST.bands(env), envelope=env, parts=[p.to_dict() for p in o["parts"]])
fits = {}
for f in sorted(glob.glob(os.path.join(O, "fit_*.json"))):
    R = json.load(open(f))
    R = R if isinstance(R, list) else [R]
    for r in R:
        fits.setdefault(r["variant"], {})[r["layout"]] = dict(
            thickness=r["thickness"], width=r["width"], fits=r["fits"], min_wall_outer=r["min_wall_outer"]["wall"],
            outer_margin=r["min_wall_outer"]["margin"], outer_part=r["min_wall_outer"]["part"], outer_at=r["min_wall_outer"]["at"],
            inner_margin=r["min_wall_inner"]["margin"], inner_part=r["min_wall_inner"]["part"], min_sliding=r["min_sliding"]["clearance"],
            sliding_pair=r["min_sliding"]["pair"], stop=r["stop"])
S["fit_table"] = fits
for k, f in (("min_thickness_width", "minthk_c.json"), ("calc", "calc_c.json")):
    p = os.path.join(O, f)
    S[k] = json.load(open(p)) if os.path.exists(p) else None
json.dump(S, open(os.path.join(O, "summary_c.json"), "w"), indent=1, ensure_ascii=False, default=float)
order = ["0", "A", "B", "C", "B0", "B1", "B2", "B3", "R16x24", "R17x24", "R18x24", "R17x26", "R18x26", "R19x26", "R20x28"]
print("%-8s %6s %6s | " % ("arm", "T", "W") + " | ".join("%-17s" % o for o in ("C2", "C2t", "C1", "C3")))
for v in order:
    if v not in fits:
        continue
    r = fits[v]; any_ = next(iter(r.values()))
    print("%-8s %6.2f %6.2f | " % (v, any_["thickness"], any_["width"]) + " | ".join(
        ("%-17s" % (("ANO " if r[o]["fits"] else "nie ") + "%+.2f" % r[o]["outer_margin"])) if o in r else "%-17s" % "-"
        for o in ("C2", "C2t", "C1", "C3")))
for oid, L in S["layouts"].items():
    print(oid, [(b["r_from"], b["r_to"], b["x_outer_min"], b["by"]) for b in L["envelope_bands"]])
