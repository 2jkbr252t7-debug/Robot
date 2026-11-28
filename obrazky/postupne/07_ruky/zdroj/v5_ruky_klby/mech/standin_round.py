"""R5/mech stand-in arms for the compact joint study: smaller / rounder versions of the approved T3 pebble.

Ids  'R<T>x<W>'  or  'R<T>x<W>n<n>'   e.g.  R18x26, R17x24n2.2, R20x28
    T = max thickness (mm), W = max fore-aft width (mm), n = section exponent (default 2.3 = T3).
Construction = R3/tvar/variants.py (same API, same local frame, same placement, arm dx -1.0) with
    ki = ko = T / 23.021 (both halves scaled alike -> symmetric round section), kw = W / 33.557, ni = no = n,
    u1 0.04, u2 0.50, hb 1.0, utip 0.86
so the INNER face on the centre line stays exactly where it is today for 0.04 <= u <= 0.50 (arm-torso gap unchanged on
the centre line; a narrower arm can only open the gap at its edges) and the arm gets thinner from the OUTSIDE.
Frame B: mm, Z up, front -Y, robot LEFT +X; LEFT arm at rest; shoulder axis || X through (y 3, z -17).
A separate module instance of R3 variants.py is loaded (the shared one is not modified)."""
import sys, re, importlib.util
sys.dont_write_bytecode = True
import numpy as np

_P = "/tmp/claude-0/gapwf/fin/R3/tvar/variants.py"
_spec = importlib.util.spec_from_file_location("r5_round_r3variants", _P)
_V = importlib.util.module_from_spec(_spec)
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar")
_spec.loader.exec_module(_V)

T0, W0 = 23.021, 33.557          # approved T3 max thickness / width (variant "0")


class _Auto(dict):
    def __missing__(self, key):
        m = re.fullmatch(r"R(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)(?:n(\d+(?:\.\d+)?))?", str(key))
        if not m:
            raise KeyError(key)
        T, W = float(m.group(1)), float(m.group(2))
        n = float(m.group(3)) if m.group(3) else 2.3
        k = T / T0
        d = dict(ki=k, ko=k, kw=W / W0, ni=n, no=n, u1=0.04, u2=0.50, hb=1.0, utip=0.86,
                 name=f"stand-in {T:g} x {W:g} (n {n:g})")
        self[key] = d
        return d


_V.VARIANTS = _Auto(_V.VARIANTS)
VIDS = ("R16x24", "R17x24", "R18x24", "R17x26", "R18x26", "R19x26", "R20x28")
VARIANTS = _V.VARIANTS
L, SEAM, DX = _V.L, _V.SEAM, _V.DX
params, section, profile, seam_x, faces, thickness = _V.params, _V.section, _V.profile, _V.seam_x, _V.faces, _V.thickness
pebble_rows, pebble_cloud, inside_local, half_rows, tip_plane_local = (_V.pebble_rows, _V.pebble_cloud, _V.inside_local,
                                                                        _V.half_rows, _V.tip_plane_local)
to_world, to_local, dir_world, swing, swing_matrix = _V.to_world, _V.to_local, _V.dir_world, _V.swing, _V.swing_matrix
_base = _V._base

if __name__ == "__main__":
    us = np.linspace(0, 1, 4001)
    for v in VIDS + ("R23.021x33.557",):
        w, ti, to = profile(v, us)
        print(v, "T max %.2f  W max %.2f  T@.22 %.2f  W@.22 %.2f  inner face@.22 %.3f" % (
            (ti + to).max(), 2 * w.max(), float(thickness(v, .22)), 2 * float(profile(v, .22)[0]), float(faces(v, .22)[0])))
