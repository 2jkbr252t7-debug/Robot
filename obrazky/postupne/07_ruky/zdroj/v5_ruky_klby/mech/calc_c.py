"""R5/mech/calc_c.py - clutch torque window and strength of the compact joint stack (stack.py), own computation.

1 clutch (B1 magnet model, /tmp/claude-0/gapwf/fin/R2c/B1_tlacene_kolesa/magnets.py, imported unchanged): axial NdFeB disc
  against an ideal iron half-space (image method), calibrated like B1 (catalogue pull of a 5x2 N38 = 4.9 N); per magnet
  force through the printed skin x washer coverage (area of the magnet face over the DIN 125 M8 annulus r 4.2..8.0) x KW
  (0.6..0.85, finite washer / partial saturation, B1 range); friction resin skin on zinc steel mu 0.25..0.40 (B1 range);
  friction radius = centroid of the magnet/washer overlap.  Cases low (F lo, mu 0.25), mid, high (F hi, mu 0.40).
  Window at the arm 0.0082..0.0113 N.m (fixer, R2c/oprava/final_B1plus_fix.json).  Tuning: magnet count + printed spacers
  (0.1 / 0.2 between skin and magnet).  C3: the same magnets over the 6700 rings (contact ring 0.35, thin shield).
2 strength / function numbers (stop, rib, lug, seat, ring, bearings, journal, washer bond, key, O-ring, tilt, tooth load).
Writes out/calc_c.json.   Run: /opt/venv/cad/bin/python calc_c.py"""
import sys, os, math, json, importlib.util, itertools
sys.dont_write_bytecode = True
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import stack as ST  # noqa: E402

_spec = importlib.util.spec_from_file_location("b1_magnets", "/tmp/claude-0/gapwf/fin/R2c/B1_tlacene_kolesa/magnets.py")
MG = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(MG)

WINDOW = (0.0082, 0.0113)
KW = (0.60, 0.85)
MU = (0.25, 0.40)
CAL = 4.9 / MG.magnet_plate(5, 2, 1.23, 0.02)             # B1 calibration (catalogue / ideal for 5x2 N38)
MAGS = {"5x2 N35": (5.0, 2.0, 1.19, "TME GN 55.2-ND-5-2 rated 4.5 N (model N35: 4.59 N)"),
        "5x2 N38": (5.0, 2.0, 1.23, "Eclipse N804 rated 5 N (B1 calibration 4.9 N)"),
        "5x3 N35": (5.0, 3.0, 1.19, "3DJake N35 5x3 set of 50")}
out = dict(model="R2c/B1_tlacene_kolesa/magnets.py (surface-charge disc vs ideal iron half-space, image method)",
           calibration_catalogue_over_ideal=round(CAL, 4), KW=KW, mu=MU, window_Nm=WINDOW)


def F_model(mt, gap):
    D, h, Br, _ = MAGS[mt]
    return CAL * MG.magnet_plate(D, h, Br, gap)


def overlap(rm, D, bands, n=600):
    """fractions of a magnet face (centre at radius rm) over radial bands [(r0, r1, weight)], and the centroid radius"""
    xs = np.linspace(-D / 2, D / 2, n)
    X, Y = np.meshgrid(xs, xs)
    m = X ** 2 + Y ** 2 <= (D / 2) ** 2
    r = np.hypot(X + rm, Y)
    fr, wsum, rsum = [], 0.0, 0.0
    for r0, r1, w in bands:
        k = m & (r >= r0) & (r < r1)
        f = k.sum() / m.sum()
        fr.append(float(f))
        wsum += w * f; rsum += w * f * float(r[k].mean()) if k.any() else 0.0
    return fr, wsum, (rsum / wsum if wsum > 0 else rm)


def clutch(oid):
    o = ST.build(oid)
    c = o["meta"]["clutch"]
    mt = c["magnet"]; n = c["n"]; rm = c["rm"]; skin = c["skin"]
    D = MAGS[mt][0]
    if oid == "C3":
        # magnet over the 6700: contact ring 0.35 + skin; inner ring (static, +0.1 axial play), shield (0.25 sheet, recessed
        # ~0.15, saturates: weight 0.3), outer ring land; resin beyond r 7.5
        g = 0.35 + skin
        bands = [(5.0, 5.75, F_model(mt, g + 0.1) / F_model(mt, g)), (5.75, 6.6, 0.3 * F_model(mt, g + 0.15) / F_model(mt, g)),
                 (6.6, 7.5, 1.0)]
        fr, cov, _ = overlap(rm, D, bands)
        reff = 7.05                                      # friction on the outer ring land r 6.65..7.45
        F0 = F_model(mt, g)
        note = "magnets over the bearing rings: inner ring + shield + outer ring land, contact ring 0.35"
    else:
        fr, cov, reff = overlap(rm, D, [(4.2, 8.0, 1.0)])
        F0 = F_model(mt, skin)
        note = "magnets over the DIN 125 M8 washer annulus r 4.2..8.0"
    Flo, Fhi = F0 * cov * KW[0], F0 * cov * KW[1]
    sp = {s: F_model(mt, skin + s + (0.35 if oid == "C3" else 0.0)) / F_model(mt, skin + (0.35 if oid == "C3" else 0.0)) for s in (0.1, 0.2)}
    cases = {"low (F lo, mu 0.25)": Flo * MU[0], "mid": 0.5 * (Flo + Fhi) * 0.5 * (MU[0] + MU[1]), "high (F hi, mu 0.40)": Fhi * MU[1]}
    res = dict(layout=oid, magnet=mt, magnet_source=MAGS[mt][3], pockets=n, r_m=rm, skin=skin, spacer_allowance=c["spacer"],
               coverage=round(cov, 3), r_eff_mm=round(reff, 3),
               F_halfspace_through_skin_N=round(F0, 3), F_per_magnet_N=[round(Flo, 3), round(Fhi, 3)],
               spacer_factor={f"{k:.1f}": round(v, 3) for k, v in sp.items()}, note=note, cases={})
    for cn, Fmu in cases.items():
        t1 = Fmu * reff * 1e-3
        full = [k for k in range(1, n + 1) if WINDOW[0] <= k * t1 <= WINDOW[1]]
        # mixed: a magnets bare, b on 0.1, c on 0.2 spacers (a + b + c <= n)
        mix = []
        s2 = c["spacer"] >= 0.2 - 1e-9                     # 0.2 spacers only if the pocket depth allows them
        for a in range(n + 1):
            for b in range(n + 1 - a):
                for cc in (range(n + 1 - a - b) if s2 else [0]):
                    if a + b + cc == 0:
                        continue
                    T = t1 * (a + b * sp[0.1] + cc * sp[0.2])
                    if WINDOW[0] <= T <= WINDOW[1]:
                        mix.append((a, b, cc, round(T, 5)))
        best = min(mix, key=lambda m: abs(m[3] - 0.5 * sum(WINDOW))) if mix else None
        res["cases"][cn] = dict(T_per_magnet_Nm=round(t1, 6), T_all_pockets_Nm=round(n * t1, 5),
                                all_pockets_over_window_min=round(n * t1 / WINDOW[0], 3),
                                magnet_counts_in_window=full, reachable=bool(mix),
                                best_mix_bare_s01_s02=best, n_mixes=len(mix))
    res["reachable_all_cases"] = all(v["reachable"] for v in res["cases"].values())
    res["min_margin_low_case"] = res["cases"]["low (F lo, mu 0.25)"]["all_pockets_over_window_min"]
    return res


out["clutch"] = {oid: clutch(oid) for oid in ("C2", "C2t", "C1", "C3")}

# ------------------------------------------------------------------------------------------------------- strength
o = ST.build("C2"); X = o["meta"]["x"]
S = {}
rib_len = X["rib"][1] - X["rib"][0]
A_stop = rib_len * (6.7 - 5.3)                         # radial overlap rib r 5.3..7.0 / lug r 5.0..6.7
r_c = 0.5 * (5.3 + 6.7)
LEV = 53.75                                            # tip push lever (fixer lug3.py)
S["stop_contact"] = dict(area_mm2=round(A_stop, 2), r_mm=r_c,
                         homing_at_clutch_max_0p0113Nm_MPa=round(11.3 / r_c / A_stop, 2),
                         tip_push_MPa={f"{F} N": round(F * LEV / r_c / A_stop, 1) for F in (1, 3, 5, 10)},
                         note="fixer B1+ had 2.7 mm2 (31.9 MPa at 10 N); clutch slips first, the stop takes only what the user pushes")
A_rib_root = math.radians(ST.RIB_W) * 7.0 * rib_len
S["rib_root_shear"] = dict(area_mm2=round(A_rib_root, 1), tip_push_MPa={f"{F} N": round(F * LEV / r_c / A_rib_root, 2) for F in (3, 10)})
A_lug_root = math.radians(ST.LUG_W) * 5.0 * (X["lug"][1] - X["lug"][0]) + 0.5 * math.radians(ST.LUG_W) * (6.7 ** 2 - 5.0 ** 2)
S["lug_root_shear"] = dict(area_mm2=round(A_lug_root, 1), tip_push_MPa={f"{F} N": round(F * LEV / r_c / A_lug_root, 2) for F in (3, 10)})


def Z(do, di):
    return math.pi * (do ** 4 - di ** 4) / (32 * do)


M5 = 720.0                                              # L5 couple N.mm (B1 convention)
S["seat_ring_bending_L5"] = {
    "seat root D10/D4.6 (full couple)": round(M5 / Z(10, 4.6), 1),
    "seat at the O-ring groove D7.5/D4.6 (half couple, under the 6700)": round(0.5 * M5 / Z(7.5, 4.6), 1),
    "seat at the journal D10/D7.1 (half couple)": round(0.5 * M5 / Z(10, 7.1), 1),
    "ring over the 694 D13.4/D11 (full couple)": round(M5 / Z(13.4, 11.0), 1),
    "ring behind the 694 D13.4/D4.6": round(M5 / Z(13.4, 4.6), 1),
    "old B1+ seat D10/D7 (A2 zone) for comparison": round(M5 / Z(10, 7), 1),
    "allowable_MPa": "8.5 long-term, ~20 short-term (B1 convention; L5 = short-term abuse)"}
# bearings
S["bearing_6700_L5"] = dict(F_equiv_N=round(2 * M5 / 12.5, 0), C0_est_N=425, ratio=round(2 * M5 / 12.5 / 425, 2),
                            note="F ~ 2 M / Dpw (R3 convention), C0 ~ 0.5 Cr (Cr 0.73..0.93 kN)")
r_pitch = 6.0                                           # 18T bevel gear, mean pitch radius ~6 (fixer)
Ft = WINDOW[1] * 1.5 / (r_pitch * 1e-3)                 # clutch max x 1.5 (static friction excursion)
S["tooth_and_shaft_line"] = dict(arm_torque_cap_Nm=WINDOW[1], with_static_excursion_x1p5_Nm=round(WINDOW[1] * 1.5, 4),
                                 gear_tangential_force_N=round(Ft, 2),
                                 note="unchanged vs B1+: the clutch window is the same, so the bevel teeth see the same capped load; "
                                      "pushes on the arm beyond the stops go into the lug, not into the gears")
# 694 + journal reactions (gear force at x 42.7 overhung from the 694 centre)
x694 = 0.5 * sum(X["A1"]); xg = 42.7; xj = 0.5 * (X["head"][0] + X["b6700"][1])
Fg = math.hypot(Ft, 0.6 * Ft)
Rj = Fg * (x694 - xg) / (xj - x694); R694 = Fg + Rj
jl = X["b6700"][1] - X["head"][0]
S["shaft_support"] = dict(gear_force_N=round(Fg, 2), reaction_694_N=round(R694, 2), reaction_journal_N=round(Rj, 2),
                          journal_length_mm=round(jl, 2), journal_pressure_MPa=round(Rj / (7.0 * jl), 3), span_mm=round(xj - x694, 2),
                          gear_overhang_mm=round(x694 - xg, 2),
                          tilt_at_gear_mm=round(0.10 / (xj - x694) * (x694 - xg), 4),
                          note="694ZZ C0 ~ 0.45 kN: load ratio < 0.01; journal = steel head D7 (measured) in a printed D7.1 bore, "
                               "PTFE grease; radial play 0.05 -> gear moves < 0.02 mm (mesh unaffected)")
# washer bond
nmag = out["clutch"]["C2"]["pockets"]; Fmax = out["clutch"]["C2"]["F_per_magnet_N"][1]
A_bond = math.pi * (8.0 ** 2 - 7.5 ** 2)
S["washer_bond"] = dict(area_face_mm2=round(A_bond, 1), area_pocket_wall_mm2=round(math.pi * 16.0 * 1.3, 1),
                        magnet_pull_max_N=round(nmag * Fmax, 2), peel_stress_face_only_MPa=round(nmag * Fmax / A_bond, 3),
                        torque_shear_MPa=round(WINDOW[1] * 1.5 / 7.75e-3 / (A_bond + math.pi * 16.0 * 1.3), 4),
                        note="2K epoxy, allowable ~2 MPa (B1 convention)")
# key
a, d = 2.95, 1.8
T17 = 17.0
S["drive_key_hex"] = dict(af=a, depth=d, bearing_MPa_at_0p017Nm=round(T17 / (3 * 0.43 * a) / (0.58 * a * d), 2),
                          torsion_MPa=round(16 * T17 / (math.pi * a ** 3), 2),
                          note="printed hex key in the DIN 6912 socket 3 AF (check the socket depth >= 2.0 on the screw)")
# O-ring retention (assumption from seal practice: radial load 0.5..1.5 N per mm of circumference at 15-20 % squeeze, CS 1.5)
circ = 2 * math.pi * 4.4
S["oring_retention"] = dict(circumference_mm=round(circ, 1), radial_total_N=[round(0.5 * circ, 1), round(1.5 * circ, 1)],
                            axial_pull_off_N=[round(0.5 * circ * 0.2, 1), round(1.5 * circ * 0.5, 1)],
                            anti_creep_torque_Nm=round(0.5 * circ * 0.2 * 5e-3, 4),
                            note="assumption (not tested): the arm must stay on when lifted by the arm and come off by hand; "
                                 "if too loose, print the groove 0.1 shallower; groove bottom D7.5 x 1.7 wide, O-ring 7x10x1.5")
# tilt threshold (judge method): magnets hold the friction face square until F_total * r_face / 72 at the tip
for oid in ("C2", "C2t"):
    c = out["clutch"][oid]
    Fl, Fh = c["F_per_magnet_N"]
    counts = sorted(set(sum((v["magnet_counts_in_window"] for v in c["cases"].values()), [])))
    nmin = min(counts) if counts else c["pockets"]
    S[f"tilt_{oid}"] = dict(threshold_tip_N=[round(nmin * Fl * 8.0 / 72.0, 2), round(c["pockets"] * Fh * 8.0 / 72.0, 2)],
                            note="tip force at which the friction face starts to open (min count x F lo .. all pockets x F hi), r_face 8.0")
# printed walls of the stack
S["printed_walls"] = dict(ring_over_694=round(6.7 - 5.5, 2), seat_at_groove=round(3.75 - 2.3, 2), seat_at_journal=round(5.0 - 3.55, 2),
                          hub_around_6700=round(8.7 - 7.5, 2), washer_pocket_wall=round(9.3 - 8.1, 2), disc_rim=round(
                              out["clutch"]["C2"]["r_m"] and (ST.build("C2")["meta"]["clutch"]["disc_r"] - 6.45 - 2.55), 2),
                          disc_web_between_pockets=round(2 * 6.45 * math.sin(math.pi / 7) - 5.1, 2), disc_skin=0.20,
                          note="rules: >= 1.2 cover / 1.6 inner shell; the ring/seat/hub walls are solid parts (not shells); disc rim / web / "
                               "skin are small features of the drive disc (B1: skin 0.25, rim 0.75)")
out["strength"] = S
json.dump(out, open(os.path.join(HERE, "out", "calc_c.json"), "w"), indent=1, ensure_ascii=False)

if __name__ == "__main__":
    for oid, c in out["clutch"].items():
        print(f"{oid}: {c['magnet']} x{c['pockets']} r {c['r_m']} skin {c['skin']} cov {c['coverage']} r_eff {c['r_eff_mm']} "
              f"F {c['F_per_magnet_N']} spacer {c['spacer_factor']} reachable {c['reachable_all_cases']} low-case max/min {c['min_margin_low_case']}")
        for cn, v in c["cases"].items():
            print(f"     {cn:22s} T1 {v['T_per_magnet_Nm']*1e3:.2f} mN.m  all {v['T_all_pockets_Nm']*1e3:.2f}  counts {v['magnet_counts_in_window']}  "
                  f"best mix {v['best_mix_bare_s01_s02']}")
    for k, v in out["strength"].items():
        print(k, v)
