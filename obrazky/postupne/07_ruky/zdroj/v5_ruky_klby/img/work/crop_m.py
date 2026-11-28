"""crop_m.py OUT box(x0,y0,x1,y1 as fractions) scale img1 img2 ...  -> row montage of crops with labels"""
import sys, os
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sheetlib as SL
out = sys.argv[1]; fx0, fy0, fx1, fy1 = map(float, sys.argv[2].split(",")); sc = float(sys.argv[3])
ims = []
for p in sys.argv[4:]:
    im = Image.open(p).convert("RGBA"); W, H = im.size
    c = im.crop((int(fx0 * W), int(fy0 * H), int(fx1 * W), int(fy1 * H)))
    c = c.resize((int(c.width * sc), int(c.height * sc)), Image.LANCZOS)
    bg = Image.new("RGBA", c.size, (236, 236, 234, 255)); bg.alpha_composite(c)
    ImageDraw.Draw(bg).text((6, 4), os.path.basename(p).split("_")[1] if "_" in os.path.basename(p) else p, font=SL.font(18), fill=(20, 120, 160))
    ims.append(bg)
H = max(i.height for i in ims); Wt = sum(i.width for i in ims) + 6 * (len(ims) - 1)
S = Image.new("RGBA", (Wt, H), (255, 255, 255, 255)); x = 0
for i in ims:
    S.alpha_composite(i, (x, 0)); x += i.width + 6
S.convert("RGB").save(out); print(S.size)
