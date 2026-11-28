import importlib.util, math, numpy as np, itertools
spec = importlib.util.spec_from_file_location("b1mag", "/tmp/claude-0/gapwf/fin/R2c/B1_tlacene_kolesa/magnets.py")
M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
CAL = 4.9 / M.magnet_plate(5, 2, 1.23, 0.02)
MAG = {"5x2 N38": (5, 2, 1.23), "5x2 N35": (5, 2, 1.19), "5x3 N35": (5, 3, 1.19), "6x2 N35": (6, 2, 1.19), "5x1 N52": (5, 1, 1.44)}
def cov(rm, D, ri=4.2, ro=8.0, n=500):
    xs = np.linspace(-D/2, D/2, n); X, Y = np.meshgrid(xs, xs); m = X**2 + Y**2 <= (D/2)**2
    r = np.hypot(X + rm, Y); w = (r >= ri) & (r <= ro) & m
    return w.sum() / m.sum(), float(r[w].mean())
LO, HI = 0.0082, 0.0113
for mt in ("5x2 N38", "5x2 N35", "5x3 N35", "6x2 N35"):
    D, h, Br = MAG[mt]
    for skin in (0.25, 0.20):
        F = CAL * M.magnet_plate(D, h, Br, skin)
        for rm, npk in ((6.2, 6), (6.45, 7), (6.6, 6)):
            pitch = 2 * rm * math.sin(math.pi / npk); web = pitch - (D + 0.1)
            if web < 0.45: continue
            c, reff = cov(rm, D)
            rd = rm + D/2 + 0.05 + 0.6
            Flo, Fhi = F * c * 0.6, F * c * 0.85
            t_lo = Flo * 0.25 * reff * 1e-3; t_hi = Fhi * 0.40 * reff * 1e-3; t_mid = 0.5*(Flo+Fhi)*0.325*reff*1e-3
            print(f"{mt} skin {skin} r_m {rm} n {npk} web {web:.2f} disc r {rd:.2f} cov {c:.3f} r_eff {reff:.2f} | F/magnet {Flo:.2f}-{Fhi:.2f} N | "
                  f"T1 lo {t_lo*1e3:.2f} mid {t_mid*1e3:.2f} hi {t_hi*1e3:.2f} mN.m | max lo {npk*t_lo*1e3:.2f} (need 8.2) | min-count hi {math.ceil(LO/t_hi)}..{math.floor(HI/t_hi)}")
