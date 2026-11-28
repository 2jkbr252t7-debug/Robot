import importlib.util, math, numpy as np
spec = importlib.util.spec_from_file_location("b1mag", "/tmp/claude-0/gapwf/fin/R2c/B1_tlacene_kolesa/magnets.py")
M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
CAL = 4.9 / M.magnet_plate(5, 2, 1.23, 0.02)
print("CAL", CAL)
for name, (D, h, Br) in {"5x2 N38": (5, 2, 1.23), "5x2 N35": (5, 2, 1.19), "5x1 N52": (5, 1, 1.44), "5x1 N38": (5, 1, 1.23), "6x2 N35": (6, 2, 1.19), "3x2 N35": (3, 2, 1.19)}.items():
    f0 = M.magnet_plate(D, h, Br, 0.02)
    row = [round(CAL * M.magnet_plate(D, h, Br, g), 3) for g in (0.02, 0.25, 0.45, 0.65, 0.85)]
    print(f"{name}: catalogue-equiv contact {CAL*f0:.2f} N; through gap 0.02/0.25/0.45/0.65/0.85: {row}")
# coverage of a D5 footprint at r_m by the M8 washer annulus 4.2..8.0
for rm in (5.5, 5.8, 6.1, 6.4):
    for D in (5.0, 6.0):
        n = 400; xs = np.linspace(-D/2, D/2, n); X, Y = np.meshgrid(xs, xs); m = X**2 + Y**2 <= (D/2)**2
        r = np.hypot(X + rm, Y)
        print(rm, D, "coverage", round(float(((r >= 4.2) & (r <= 8.0) & m).sum() / m.sum()), 3))
