"""montage: mont.py out.png cols img1 img2 ... (transparent renders composited on light grey, file name as label)"""
import sys
from PIL import Image, ImageDraw
out, cols = sys.argv[1], int(sys.argv[2])
ims = [Image.open(p).convert("RGBA") for p in sys.argv[3:]]
w = max(i.width for i in ims); h = max(i.height for i in ims)
rows = (len(ims) + cols - 1) // cols
M = Image.new("RGB", (cols * w, rows * (h + 18)), (238, 238, 236))
d = ImageDraw.Draw(M)
for k, (p, im) in enumerate(zip(sys.argv[3:], ims)):
    x, y = (k % cols) * w, (k // cols) * (h + 18)
    bg = Image.new("RGBA", im.size, (238, 238, 236, 255)); bg.alpha_composite(im)
    M.paste(bg.convert("RGB"), (x, y + 18))
    d.text((x + 4, y + 3), p.split("/")[-1], fill=(0, 0, 0))
M.save(out)
