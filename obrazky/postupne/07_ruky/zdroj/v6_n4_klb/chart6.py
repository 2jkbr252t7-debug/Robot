"""v6: graf medzier ruka – trup / zátka (krúžok 05) v každej polohe ruky (z out/chk6.json)."""
import json, sys, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

for f in ("Inter-Regular.otf", "Inter-SemiBold.otf"):
    fm.fontManager.addfont("/usr/share/fonts/opentype/inter/" + f)
plt.rcParams["font.family"] = "Inter"
D = json.load(open(sys.argv[1] if len(sys.argv) > 1 else "out/chk6.json"))
OUT = sys.argv[2] if len(sys.argv) > 2 else "/tmp/claude-0/work/n4/graf_vole.png"
COL = {"K0": "#7a7d85", "J1a": "#1096b6", "J1b": "#d46e0e"}
LAB = {"K0": "K0 – dnešný krúžok", "J1a": "J1a – valec Ø21,2, ruka +0,8", "J1b": "J1b – valec Ø22,8, ruka +2,5"}
fig, axs = plt.subplots(1, 2, figsize=(13.0, 4.6), dpi=150, sharey=True)
for ax, idx, title in ((axs[0], 1, "biela ruka ↔ trup (bočný kryt, stred)"), (axs[1], 2, "biela ruka ↔ zátka / krúžok 05 (čierne, pevné)")):
    ax.axvspan(-51, -45, color="#eeeeea"); ax.axvspan(130, 135.5, color="#eeeeea")
    for k, v in D.items():
        a = [r[0] for r in v["sweep"]]; g = [min(r[idx], 12.0) for r in v["sweep"]]
        ax.plot(a, g, color=COL[k], lw=2.2, label=LAB[k])
        i = min(range(len(g)), key=lambda j: g[j])
        ax.plot([a[i]], [g[i]], "o", color=COL[k], ms=5)
        ax.annotate(f"{g[i]:.2f}".replace(".", ","), (a[i], g[i]), textcoords="offset points", xytext=(4, -14), fontsize=9,
                    color=COL[k])
    ax.axhline(1.0, color="#c02e24", lw=1.1, ls="--")
    ax.text(-49, 1.08, "požiadavka ≥ 1,0 mm", color="#c02e24", fontsize=9)
    ax.set_title(title, fontsize=12, loc="left")
    ax.set_xlabel("poloha ruky [°]  (0 = visí, + = dopredu/hore; sivé = za firmvérovým rozsahom, po doraz)", fontsize=9)
    ax.set_xlim(-51, 135.5); ax.set_ylim(0, 8.5)
    ax.grid(color="#e6e6e2", lw=0.8); ax.spines[["top", "right"]].set_visible(False)
axs[0].set_ylabel("najmenšia medzera [mm]")
axs[0].legend(frameon=False, fontsize=10, loc="upper right")
fig.tight_layout()
fig.savefig(OUT, transparent=False, facecolor="white")
print("saved", OUT)
