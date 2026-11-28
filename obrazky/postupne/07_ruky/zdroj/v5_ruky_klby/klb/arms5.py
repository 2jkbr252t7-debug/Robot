"""NOVA mini - R5/klb: arm-shape dispatcher for the joint study (pure numpy: CAD venv AND Blender's python).

One API over the arm modules (same functions as R3/tvar/variants.py), selected by the arm id:
    "B1"  = R4/tvar/variants_b.py "B1" (squircle 16.1 x 30.9, the user's last pick)
    "R"   = round stand-in: R3/tvar/variants.py "0" (approved T3 pebble) scaled 0.8 in thickness AND width
            (ki = ko = kw = 0.8 -> 18.4 x 26.8, inner face on the centre line unchanged for u 0.04..0.50)
    "P"   = R3 "0" (original T3 pebble 23.0 x 33.6)
    "N1".."N4" = R5/tvar/variants_c.py (shape agent, SNAPSHOT copied to work/snap/variants_c_snap.py at the start of this
            study, read only) - used only for the extra clearance rows
Frame B: mm, Z up, FRONT = -Y, robot LEFT = +X; LEFT arm at rest; shoulder axis || X through (y 3, z -17).
arm_dx(arm) = the arm's own shift (-1.0 for B1 / R / P, the variant's DXA for N*); a joint variant adds its own outward
shift (klb5.VARIANTS[j]['shift']) on top: dx = arm_dx(arm) + shift."""
import sys, os, math, importlib.util
import numpy as np

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/tvar")
import variants as _R3      # noqa: E402  (read only)
import variants_b as _R4    # noqa: E402  (read only)

# round stand-in = approved pebble x 0.8 (registered in the R3 module's dict of THIS process only; nothing is written)
_R3.VARIANTS.setdefault("R", dict(ki=0.8, ko=0.8, kw=0.8, ni=2.3, no=2.3, u1=0.04, u2=0.50, hb=1.0, utip=0.86,
                                  name="R – okrúhla náhrada (T3 x 0,8)"))
_C = None
_snap = os.path.join(HERE, "work", "snap", "variants_c_snap.py")
if os.path.exists(_snap):
    try:
        _spec = importlib.util.spec_from_file_location("r5klb_variants_c_snap", _snap)
        _C = importlib.util.module_from_spec(_spec)
        _spec.loader.exec_module(_C)
    except Exception:          # the shape agent's module is optional here
        _C = None

L, SEAM, DX = _R3.L, _R3.SEAM, _R3.DX
YA, ZA = 3.0, -17.0
NAMES = {"B1": "B1 – squircle 16,1 × 30,9", "R": "okrúhla 18,4 × 26,8 (T3 × 0,8)", "P": "pôvodná T3 23,0 × 33,6"}


def mod(arm):
    """(module, vid in that module)"""
    if arm == "B1" or arm in ("B0", "B2", "B3"):
        return _R4, arm
    if arm == "R":
        return _R3, "R"
    if arm == "P":
        return _R3, "0"
    if arm in ("A", "B", "C"):
        return _R3, arm
    if _C is not None and arm in _C.VARIANTS:
        return _C, arm
    raise KeyError(arm)


def arm_dx(arm):
    m, v = mod(arm)
    if m is _C:
        return float(_C.arm_dx(v))
    return DX


def available():
    out = ["B1", "R", "P"]
    if _C is not None:
        out += [v for v in ("N1", "N2", "N3", "N4") if v in _C.VARIANTS]
    return out


def _d(arm, dx):
    return arm_dx(arm) if dx is None else dx


# ---------------------------------------------------------------------------- same API as the variant modules
def params(arm):
    m, v = mod(arm); return m.params(v)


def section(arm, u):
    m, v = mod(arm); return m.section(v, u)


def profile(arm, u):
    m, v = mod(arm); return m.profile(v, u)


def seam_x(arm, u):
    m, v = mod(arm); return m.seam_x(v, u)


def faces(arm, u):
    m, v = mod(arm); return m.faces(v, u)


def thickness(arm, u):
    m, v = mod(arm); return m.thickness(v, u)


def pebble_rows(arm, nu=150, nth=200, inset=0.0):
    m, v = mod(arm); return m.pebble_rows(v, nu, nth, inset)


def pebble_cloud(arm, du=0.2):
    m, v = mod(arm); return m.pebble_cloud(v, du)


def inside_local(arm, P, inset=0.0):
    m, v = mod(arm); return m.inside_local(v, P, inset)


def half_rows(arm, half, nu=150, nth=120, gap=SEAM):
    m, v = mod(arm); return m.half_rows(v, half, nu, nth, gap)


def tip_plane_local(arm):
    m, v = mod(arm); return m.tip_plane_local(v)


def to_world(P, arm=None, dx=None, sx=1):
    return _R3.to_world(P, None, _d(arm, dx) if arm is not None else (DX if dx is None else dx), sx)


def to_local(Q, arm=None, dx=None):
    return _R3.to_local(Q, None, _d(arm, dx) if arm is not None else (DX if dx is None else dx))


dir_world = _R3.dir_world
swing = _R3.swing
swing_matrix = _R3.swing_matrix


def inside_world(arm, Q, dx=None, inset=0.0):
    return inside_local(arm, to_local(Q, arm, dx), inset)


def x_faces_on_line(arm, y, z, dx=None, x0=38.0, x1=82.0, h=0.01):
    """(x of the inner face, x of the outer face) of the arm (rest) on the line || X through (y, z); nan if missed"""
    xs = np.arange(x0, x1, h)
    Lq = np.c_[xs, np.full_like(xs, y), np.full_like(xs, z)]
    ins = inside_world(arm, Lq, dx)
    if not ins.any():
        return float("nan"), float("nan")
    return float(xs[ins].min()), float(xs[ins].max())


def outer_x(arm, y, z, dx=None):
    """x of the outer cover surface on the line || X through (y, z) (bisection on the analytic inside test)"""
    lo_in = x_faces_on_line(arm, y, z, dx, h=0.05)[1]
    if not np.isfinite(lo_in):
        return float("nan")
    a, b = lo_in - 0.06, lo_in + 0.06
    for _ in range(40):
        m = 0.5 * (a + b)
        if inside_world(arm, np.array([[m, y, z]]), dx)[0]:
            a = m
        else:
            b = m
    return 0.5 * (a + b)


def outer_x_many(arm, Y, Z, dx=None, x0=50.0, x1=82.0, h=0.05):
    """vectorised outer_x on many lines || X through (Y[i], Z[i]) (nan where the line misses the arm)"""
    Y = np.asarray(Y, float).ravel(); Z = np.asarray(Z, float).ravel()
    xs = np.arange(x0, x1, h)
    n, m = len(xs), len(Y)
    Q = np.stack([np.repeat(xs[None, :], m, 0), np.repeat(Y[:, None], n, 1), np.repeat(Z[:, None], n, 1)], 2).reshape(-1, 3)
    ins = inside_world(arm, Q, dx).reshape(m, n)
    has = ins.any(1)
    k = np.where(has, n - 1 - np.argmax(ins[:, ::-1], axis=1), 0)
    a = xs[k]; b = a + h
    for _ in range(30):
        c = 0.5 * (a + b)
        inn = inside_world(arm, np.c_[c, Y, Z], dx)
        a = np.where(inn, c, a); b = np.where(inn, b, c)
    out = 0.5 * (a + b)
    return np.where(has, out, np.nan)


def width_info(arm, dx=None):
    """(outermost world x of the arm at rest, max thickness, max fore-aft width)"""
    rows, top, bot = pebble_rows(arm, 150, 200)
    W = to_world(rows.reshape(-1, 3), arm, dx)
    us = np.linspace(0, 1, 2001)
    w, ti, to = profile(arm, us)
    return float(W[:, 0].max()), float((ti + to).max()), float(2 * np.max(w))


if __name__ == "__main__":
    for a in available():
        xo, T, Wd = width_info(a)
        print(f"{a:3s} dx {arm_dx(a):+.2f}  T {T:5.2f}  W {Wd:5.2f}  outer x {xo:6.2f} -> robot width {2 * xo:6.1f}   "
              f"inner/outer on axis {x_faces_on_line(a, YA, ZA)}  outer_x(axis) {outer_x(a, YA, ZA):.3f}")
