"""look_m.py DIR OUT vids  -> one row per view type (zvonka, spredu, zhora) for all vids, same scale"""
import sys, os
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sheetlib as SL
D, out, vids = sys.argv[1], sys.argv[2], sys.argv[3].split(",")
cells = []
for v in vids:
    ims = [Image.open(os.path.join(D, f"look_{w}_{v}.png")).convert("RGBA") for w in ("zvonka", "spredu", "zhora")]
    Wc = sum(i.width for i in ims) + 4; Hc = max(i.height for i in ims) + 26
    c = Image.new("RGBA", (Wc, Hc), (238, 238, 236, 255)); x = 0
    for i in ims:
        c.alpha_composite(i, (x, 26)); x += i.width + 2
    ImageDraw.Draw(c).text((6, 3), v, font=SL.font(18), fill=(20, 120, 160))
    cells.append(c)
W = sum(c.width for c in cells) + 8 * (len(cells) - 1); H = max(c.height for c in cells)
S = Image.new("RGB", (W, H), (255, 255, 255)); x = 0
for c in cells:
    S.paste(c, (x, 0)); x += c.width + 8
S.save(out); print(S.size)
