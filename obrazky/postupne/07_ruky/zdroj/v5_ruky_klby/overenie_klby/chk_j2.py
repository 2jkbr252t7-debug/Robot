"""J2 cap: thickness, seat in the outer cover (wall 1.2), back vs the C2 drive disc (x, r) and vs M2b."""
import sys, math, json, os
sys.path.insert(0, "."); sys.dont_write_bytecode = True
import numpy as np, vc
from vc import K, AR, YA, ZA
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R5/mech"); import stack as ST
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/mech"); import parts as P3
out = {}
for arm in ("B1", "R", "N1", "N2", "N3", "N4"):
    dx = K.arm_dx("J2", arm)
    R_, TH, top, bot = K.j2_cap_grid(arm, dx, nr=46, nt=180)
    th = top - bot
    Y = YA + R_ * np.cos(TH); Z = ZA + R_ * np.sin(TH)
    Xc = AR.outer_x_many(arm, Y, Z, dx).reshape(Y.shape)
    inner_skin = Xc - 1.2
    cap = vc.load(K.stl("J2", "ARM_disk_J2", arm)).reshape(-1, 3)
    xr = vc.xr(cap)
    shift = dx + 1.0
    o = ST.build("C2", shift)
    disc = [p for p in o["parts"] if p.name == "DRV_unasac"][0].outline_xr()
    # min distance cap (x, r) samples -> disc polygon
    d = K.poly_dist(xr[xr[:, 1] <= 10.0], disc)
    # M2b drive hub (R3 parts, absolute for dx -1) shifted by shift
    m2b = [p for p in P3.options()["M2b"]["parts"] if p.role == "drive" and p.mag is None]
    dm = min(float(K.poly_dist(xr, p.outline_xr() + [shift, 0]).min()) for p in m2b)
    out[arm] = dict(dx=dx, cap_thick_min=round(float(th.min()), 3), cap_thick_rim=round(float(th[-1].min()), 3),
                    cap_back_min_x=round(float(bot.min()), 3), cover_inner_skin_at_cap=[round(float(inner_skin.min()), 3), round(float(inner_skin.max()), 3)],
                    cap_back_below_inner_skin=round(float((inner_skin - bot).max()), 3),
                    pocket_floor_x=round(float(bot.min()) - 0.3, 3),
                    pocket_through_cover_wall=bool(float(bot.min()) - 0.3 < float(inner_skin.min())),
                    cap_vs_C2_disc=round(float(d.min()), 3), C2_disc_r=round(float(disc[:, 1].max()), 2),
                    cap_vs_M2b_drive=round(dm, 3), cap_max_x=round(float(cap[:, 0].max()), 3),
                    arm_max_x=round(vc.robot_width(arm, dx) / 2, 2))
    print(arm, out[arm])
json.dump(out, open("out/j2_cap.json", "w"), indent=1)
