"""NOVA mini - R5/tvar: rounder, fuller arms (NOT flat, NOT wide).  Pure numpy (CAD venv AND Blender's python).

Same API as R3/tvar/variants.py and R4/tvar/variants_b.py (VIDS, params, section, profile, faces, thickness, seam_x,
pebble_rows, pebble_cloud, inside_local, half_rows, tip_plane_local, to_world, to_local, dir_world, swing, swing_matrix,
_base, _se_r, stations, L, SEAM, DX) plus arm_dx(vid) (the arm shift of a variant; to_world / to_local use it when dx is
not given) and half_widths(vid, u).

Frame B: mm, Z up, FRONT = -Y, robot LEFT = +X.  Shoulder axis || X through (y 3.0, z -17.0).  LEFT arm at rest; the right
arm is the mirror x -> -x.  Placement / swing / local frame = R3/tvar/variants.py (SPLAY 12, SWING 3, attachment at u 0.22):
local x = thickness (outer +, inner - = towards the torso), y = fore-aft width, z = 0 top .. -72 tip, u = -z / 72.

Reference columns (delegated, asserted identical):
    "P"  = R3 variants.py "0"   (the approved T3 pebble, 23.0 x 33.6)
    "B1" = R4 variants_b.py "B1" (squircle, 16.1 x 30.9, the user's last pick - "too flat")
New variants "N*" (generic construction, all smooth):
    side outline (seen from outside):  half width   w(u) = Wmax/2 * Fw(u)
    front outline (thickness):         thickness    T(u) = Tmax * Ft(u)
    seam / equator at x = c(u); inner half ti = FI * T, outer half to = (1 - FI) * T
        inner half (x <= c):  |(x - c) / ti|^ni + |y / w|^ni <= 1
        outer half (x >= c):  |(x - c) / to|^no + |y / w|^no <= 1
    c(u) = c_ref + TILT * (u - UREF) + bend(u):  c_ref puts the inner face on the centre line at u = UREF (0.41, the
        point that faces the socket rim at rest = governs the rest gap) at T3's inner face + XIN (+ = away from the torso)
    bend(u) = -BEND[0] * ((u - BEND[1]) / (1 - BEND[1]))^2 for u > BEND[1] (bean: the lower part curls towards the torso)
    profile families:  ("b", peak, m_top, m_bot, taper, max)  = the approved T3 bump (warped u) with separate exponents
                       ("f", uc, m_top, p_top, m_bot, p_bot, taper, max) = variants_b._F (crest at uc, end domes p)
    NI / NO = (n_body, n_tip, ua, ub): section exponents blended (C2) to n_tip near both ends
    DXA = the arm shift dx of the variant (R3 / R4 arms: -1.0); XIN moves only the shell outward (local x) to keep the rest gap.
Sheet columns (VIDS): P, B1, N1 menší kamienok, N2 oblý valček, N3 vajíčko, N4 plný squircle.  X1 (fazuľka, the lower arm curls
towards the torso) was dropped after the previews and is kept in VARIANTS for the record.
Numbers: out/nums_c.json (chk_c.py gap method = R4 chk_b.py, room_c.py, R3/mech/fit.py M1 + M2b)."""
import sys, math
import numpy as np

sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R3/tvar")
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/R4/tvar")
import variants as _R3      # noqa: E402  (read only)
import variants_b as _R4    # noqa: E402  (read only)

S = _R3.S
L = _R3.L
N0 = _R3.N0
SH_Y, ZS, AX = _R3.SH_Y, _R3.ZS, _R3.AX
X_SH_T4 = _R3.X_SH_T4
SPLAY, SWING, U_ATT, INB = _R3.SPLAY, _R3.SWING, _R3.U_ATT, _R3.INB
DX = _R3.DX
SEAM = _R3.SEAM
U_TIP = _R3.U_TIP
Rmat, R, A_LOC, att = _R3.Rmat, _R3.R, _R3.A_LOC, _R3.att
swing, swing_matrix = _R3.swing, _R3.swing_matrix
_base, _smooth, stations, _se_r = _R3._base, _R3._smooth, _R3.stations, _R3._se_r
UREF = 0.41

# ---------------------------------------------------------------------------------------------------- the variants
VARIANTS = {
    "P": dict(name="P – pôvodná ruka (T3)", ref=(_R3, "0")),
    "B1": dict(name="B1 – squircle", ref=(_R4, "B1")),
    # N1: the approved T3 pebble at 80 % section (same profiles / exponent, seam on the equator), inner face as T3 at UREF
    "N1": dict(name="N1 – menší kamienok",
               W=("b", 0.40, 2.1, 2.6, 0.12, 26.9), T=("b", 0.34, 2.3, 2.7, 0.24, 18.4), FI=0.5,
               NI=(2.3, 2.3, 0.1, 0.9), NO=(2.3, 2.3, 0.1, 0.9), UTIP=0.86),
    # N2: round capsule / pill - nearly elliptic section (ratio ~0.8), long even body, round end domes, slight taper
    "N2": dict(name="N2 – oblý valček",
               W=("f", 0.30, 3.2, 2.0, 3.6, 2.0, 0.16, 24.4), T=("f", 0.28, 3.2, 2.0, 3.6, 2.0, 0.26, 18.4), FI=0.5,
               NI=(2.05, 2.05, 0.1, 0.9), NO=(2.05, 2.05, 0.1, 0.9), UTIP=0.85),
    # N3: egg (R02 / R11): fat round top, strong taper to a small round bottom, full section, seam on the rim
    "N3": dict(name="N3 – vajíčko",
               W=("f", 0.30, 2.5, 2.0, 2.5, 2.0, 0.30, 27.6), T=("f", 0.27, 2.5, 2.0, 2.5, 2.0, 0.34, 19.0), FI=0.52, XIN=0.10,
               NI=(2.15, 2.15, 0.1, 0.9), NO=(2.15, 2.15, 0.1, 0.9), UTIP=0.84),
    # N4: B1's modern edge language with a fuller section
    "N4": dict(name="N4 – plný squircle",
               W=("f", 0.225, 2.4, 2.0, 3.4, 2.0, 0.09, 27.2), T=("f", 0.21, 2.9, 2.0, 2.8, 2.0, 0.26, 18.6), FI=0.52, XIN=0.18,
               NI=(2.6, 2.4, 0.10, 0.85), NO=(3.2, 2.4, 0.10, 0.85), UTIP=0.85),
    # X1: bean - dropped after the previews (front view reads as a drooping banana; kept for the record)
    "X1": dict(name="X1 – fazuľka (vyradená)",
               W=("f", 0.27, 2.4, 2.0, 3.0, 2.0, 0.14, 26.4), T=("f", 0.24, 2.8, 2.0, 2.8, 2.0, 0.22, 18.6), FI=0.5, BEND=(3.4, 0.38),
               NI=(2.4, 2.3, 0.1, 0.9), NO=(2.25, 2.25, 0.1, 0.9), UTIP=0.86),
}
VIDS = ("P", "B1", "N1", "N2", "N3", "N4")           # the sheet columns (X1 kept in VARIANTS for the record)
NEW = ("N1", "N2", "N3", "N4")
_NORM = {}


def params(vid):
    return VARIANTS[str(vid)]


def _ref(vid):
    return params(vid).get("ref")


def arm_dx(vid=None):
    if vid is None:
        return DX
    p = params(vid)
    return DX if "ref" in p else float(p.get("DXA", DX))


# ---------------------------------------------------------------------------------------------------- profiles
def _bump2(u, peak, m_top, m_bot):
    k = np.log(0.5) / np.log(peak)
    v = np.clip(np.asarray(u, float), 0, 1) ** k
    s = 2 * v - 1
    m = np.where(s < 0, m_top, m_bot)
    return np.clip(1 - np.abs(s) ** m, 0, 1) ** (1 / m)


def _F(u, P):
    u = np.clip(np.asarray(u, float), 0.0, 1.0)
    if P[0] == "b":
        _, peak, mt, mb, a, _mx = P
        return _bump2(u, peak, mt, mb) * (1 - a * u)
    _, uc, mt, pt, mb, pb, a, _mx = P
    top = u < uc
    s = np.where(top, (u - uc) / uc, (u - uc) / (1.0 - uc))
    m = np.where(top, mt, mb); p = np.where(top, pt, pb)
    return np.clip(1.0 - np.abs(s) ** m, 0.0, 1.0) ** (1.0 / p) * (1.0 - a * u)


def _Fn(u, P):
    key = tuple(P[:-1])
    if key not in _NORM:
        g = np.linspace(0, 1, 20001)
        _NORM[key] = float(_F(g, P).max())
    return P[-1] * _F(u, P) / _NORM[key]


def _sstep(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (t * (6 * t - 15) + 10)


def _plateau(u, a0, a1, b0, b1):
    return _sstep((u - a0) / (a1 - a0)) * _sstep((b1 - u) / (b1 - b0))


def _nprof(u, P):
    nb, nt, ua, ub = P
    return nt + (nb - nt) * _plateau(np.asarray(u, float), 0.0, ua, ub, 1.0)


def _bend(u, p):
    u = np.asarray(u, float)
    if "BEND" not in p:
        return np.zeros_like(u)
    a, ub = p["BEND"]
    t = np.clip((u - ub) / (1.0 - ub), 0.0, 1.0)
    return -a * t * t


def _cline(vid, u):
    """seam / centre line x (local) of a generic variant"""
    p = params(vid)
    u = np.asarray(u, float)
    T_ref = float(_Fn(UREF, p["T"]))
    _, ht_ref = _base(UREF)
    c_ref = -float(ht_ref) + p.get("XIN", 0.0) + p["FI"] * T_ref - float(_bend(UREF, p))
    return c_ref + p.get("TILT", 0.0) * (u - UREF) + _bend(u, p)


def _section_gen(vid, u):
    p = params(vid)
    u = np.asarray(u, float)
    T = _Fn(u, p["T"])
    w = 0.5 * _Fn(u, p["W"])
    c = _cline(vid, u)
    ti = p["FI"] * T
    to = (1.0 - p["FI"]) * T
    return c, ti, to, np.maximum(w, 1e-6), _nprof(u, p["NI"]), _nprof(u, p["NO"])


# ---------------------------------------------------------------------------------------------------- API
def section(vid, u):
    """(c, ti, to, w, ni, no) at u (arrays): equator x c, inner / outer half thickness from the equator, half width"""
    r = _ref(vid)
    if r:
        return r[0].section(r[1], u)
    return _section_gen(vid, u)


def half_widths(vid, u):
    r = _ref(vid)
    if r and r[0] is _R4:
        return _R4.half_widths(r[1], u)
    w = section(vid, u)[3]
    return w, w


def profile(vid, u):
    c, ti, to, w, _, _ = section(vid, u)
    return w, ti, to


def seam_x(vid, u):
    return section(vid, u)[0]


def faces(vid, u):
    c, ti, to, _, _, _ = section(vid, u)
    return c - ti, c + to, c


def thickness(vid, u):
    _, ti, to = profile(vid, u)
    return ti + to


def _row(vid, u, th, inset=0.0, floor=0.05):
    c, ti, to, w, ni, no = [float(np.asarray(a)) for a in _section_gen(vid, u)]
    ti, to, w = max(ti - inset, floor), max(to - inset, floor), max(w - inset, floor)
    outer = np.cos(th) >= 0
    r = np.where(outer, _se_r(to, w, no, th), _se_r(ti, w, ni, th))
    return np.stack([c + r * np.cos(th), r * np.sin(th), np.full(len(th), -L * float(u))], 1)


def pebble_rows(vid, nu=150, nth=200, inset=0.0):
    """closed arm rows (local frame) like R3 variants.pebble_rows: (rows (nu-2, nth, 3), top point, bottom point)"""
    r = _ref(vid)
    if r:
        return r[0].pebble_rows(r[1], nu, nth, inset)
    us = stations(nu)
    th = np.linspace(0, 2 * np.pi, nth, endpoint=False)
    rows = np.array([_row(vid, u, th, inset) for u in us])
    c0, c1 = float(seam_x(vid, 0.0)), float(seam_x(vid, 1.0))
    return rows, np.array((c0, 0.0, -inset)), np.array((c1, 0.0, -L + inset))


def pebble_cloud(vid, du=0.2):
    rows, top, bot = pebble_rows(vid, int(1.6 * L / du), int(110 / du))
    return np.concatenate([rows.reshape(-1, 3), [top, bot]])


def inside_local(vid, P, inset=0.0):
    """analytic point-in-arm test (local frame); inset reduces ti, to, w"""
    r = _ref(vid)
    if r:
        return r[0].inside_local(r[1], P, inset)
    P = np.atleast_2d(np.asarray(P, float))
    u = -P[:, 2] / L
    ok = (u > 0) & (u < 1)
    c, ti, to, w, ni, no = _section_gen(vid, np.clip(u, 1e-9, 1 - 1e-9))
    ti = np.maximum(ti - inset, 1e-9); to = np.maximum(to - inset, 1e-9); w = np.maximum(w - inset, 1e-9)
    dx = P[:, 0] - c
    outer = dx >= 0
    with np.errstate(over="ignore"):
        f = np.where(outer, (np.abs(dx) / to) ** no + (np.abs(P[:, 1]) / w) ** no,
                     (np.abs(dx) / ti) ** ni + (np.abs(P[:, 1]) / w) ** ni)
    return ok & (f < 1.0)


def half_rows(vid, half, nu=150, nth=120, gap=SEAM):
    """rows of ONE closed half solid (local frame): half = 'vonk' (outer cover, x >= c + gap) or 'vnut' (x <= c - gap);
    same construction as R3 variants.half_rows"""
    r = _ref(vid)
    if r:
        return r[0].half_rows(r[1], half, nu, nth, gap)
    us = stations(nu)
    out = []
    for u in us:
        c, ti, to, w, ni, no = [float(np.asarray(a)) for a in _section_gen(vid, u)]
        t, n = (to, no) if half == "vonk" else (ti, ni)
        if t <= gap * 1.05:
            continue
        lo, hi = 0.0, math.pi / 2
        for _ in range(60):
            m = 0.5 * (lo + hi)
            if _se_r(t, w, n, np.array([m]))[0] * math.cos(m) > gap:
                lo = m
            else:
                hi = m
        a = np.linspace(-lo, lo, nth)
        rr = _se_r(t, w, n, a)
        xx = rr * np.cos(a); yy = rr * np.sin(a)
        if half == "vnut":
            xx = -xx; yy = yy[::-1]; xx = xx[::-1]
        out.append(np.stack([c + xx, yy, np.full(nth, -L * float(u))], 1))
    R_ = np.array(out)
    return R_, R_[0].mean(0), R_[-1].mean(0)


def tip_plane_local(vid):
    """black tip plane on the inner lower front: R3 normal, point on this variant's seam at u = UTIP"""
    r = _ref(vid)
    if r:
        return r[0].tip_plane_local(r[1])
    ut = params(vid).get("UTIP", U_TIP)
    c = float(seam_x(vid, ut))
    pt = np.array([c, 0.0, -L * ut])
    n = np.array([-0.50, -0.35, -0.79])
    return pt, n / np.linalg.norm(n)


def reveal(vid):
    r = _ref(vid)
    return r[0].reveal(r[1]) if (r and r[0] is _R4) else 0.0


# ---------------------------------------------------------------------------------------------------- placement
def to_world(P, vid=None, dx=None, sx=1):
    """arm local -> frame B (left arm at rest; sx = -1 gives the right arm); dx defaults to the variant's arm_dx"""
    return _R3.to_world(P, None, arm_dx(vid) if dx is None else dx, sx)


def to_local(Q, vid=None, dx=None):
    return _R3.to_local(Q, None, arm_dx(vid) if dx is None else dx)


def dir_world(v, sx=1):
    return _R3.dir_world(v, sx)


# ---------------------------------------------------------------------------------------------------- P == R3 "0", B1 == R4 "B1"
def _assert_refs(n=401, full=False):
    us = np.linspace(0, 1, n)
    for vid, (mod, rid) in (("P", (_R3, "0")), ("B1", (_R4, "B1"))):
        a = mod.section(rid, us); b = section(vid, us)
        dev = max(float(np.max(np.abs(np.asarray(x, float) - np.asarray(y, float)))) for x, y in zip(a, b))
        assert dev == 0.0, (vid, dev)
        p0, n0 = mod.tip_plane_local(rid); p1, n1 = tip_plane_local(vid)
        assert np.abs(p0 - p1).max() == 0.0 and np.abs(n0 - n1).max() == 0.0
        Q = np.array([[1.0, 2.0, -30.0], [-5.0, -8.0, -60.0]])
        assert np.abs(mod.to_world(Q, rid, DX) - to_world(Q, vid)).max() == 0.0
        if full:
            rng = np.random.default_rng(5)
            Pt = np.c_[rng.uniform(-14, 14, 200000), rng.uniform(-18, 18, 200000), rng.uniform(-73, 1, 200000)]
            assert (mod.inside_local(rid, Pt) == inside_local(vid, Pt)).all()
            r0 = mod.pebble_rows(rid, 150, 200); r1 = pebble_rows(vid, 150, 200)
            assert all(np.abs(np.asarray(x) - np.asarray(y)).max() == 0.0 for x, y in zip(r0, r1))
            for h in ("vonk", "vnut"):
                h0 = mod.half_rows(rid, h); h1 = half_rows(vid, h)
                assert all(np.abs(np.asarray(x) - np.asarray(y)).max() == 0.0 for x, y in zip(h0, h1))
    return True


_assert_refs()


if __name__ == "__main__":
    print("P == R3 '0' and B1 == R4 'B1' (section, tip plane, placement, inside, rows, half rows):", _assert_refs(4001, True))
    us = np.linspace(0, 1, 4001)
    for v in VARIANTS:
        T = thickness(v, us); w, ti, to = profile(v, us)
        print(f"{v:3s} T max {T.max():6.2f} @u {us[T.argmax()]:.3f}  W max {2 * w.max():6.2f} @u {us[w.argmax()]:.3f}  "
              f"ratio {T.max() / (2 * w.max()):.2f}  T@.22 {float(thickness(v, .22)):5.2f} W@.22 {2 * float(profile(v, .22)[0]):5.2f}  "
              f"inner@{UREF} {float(faces(v, UREF)[0]):6.2f} (T3 {-float(_base(UREF)[1]):6.2f})  dx {arm_dx(v)}")
