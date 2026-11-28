"""R5/overenie_klby: independent verifier helpers (CAD venv: numpy + scipy).  Read-only use of klb5 / arms5 / meshes.
Frame B, LEFT side, rest pose.  Own sampling / distance code (not chk_klb5)."""
import os, sys, math, struct
sys.dont_write_bytecode = True
import numpy as np
from scipy.spatial import cKDTree

KLB = "/tmp/claude-0/gapwf/fin/R5/klb"
sys.path.insert(0, KLB)
sys.path.insert(0, "/tmp/claude-0/gapwf/fin/T4")
import klb5 as K          # noqa: E402  (paths / variant table only)
import arms5 as AR        # noqa: E402  (arm shape = source of truth)
import t4_common as C     # noqa: E402

YA, ZA = 3.0, -17.0
TB_PATH = "/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl_mod/T_bok_L.stl"
V2 = "/tmp/claude-0/gapwf/fin/R1/img_v2/work/stl"


def load(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    assert len(data) == 84 + 50 * n, path
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return rec["v"].astype(float)


def sample(T, h=0.2, seed=1):
    """surface samples: vertices + edge points + random interior points (density ~ 1 / h^2)"""
    A, B, Cc = T[:, 0], T[:, 1], T[:, 2]
    ar = 0.5 * np.linalg.norm(np.cross(B - A, Cc - A), axis=1)
    n = np.maximum(1, np.ceil(2.0 * ar / (h * h)).astype(int))
    rng = np.random.default_rng(seed)
    idx = np.repeat(np.arange(len(T)), n)
    u = rng.random(len(idx)); v = rng.random(len(idx))
    m = u + v > 1; u[m] = 1 - u[m]; v[m] = 1 - v[m]
    out = [T.reshape(-1, 3), A[idx] + u[:, None] * (B[idx] - A[idx]) + v[:, None] * (Cc[idx] - A[idx])]
    for P, Q in ((A, B), (B, Cc), (Cc, A)):          # edges (sharp features)
        L = np.linalg.norm(Q - P, axis=1)
        k = np.maximum(1, np.ceil(L / h).astype(int))
        j = np.repeat(np.arange(len(T)), k)
        t = (np.concatenate([np.arange(kk) for kk in k]) + 0.5) / np.repeat(k, k)
        out.append(P[j] + t[:, None] * (Q[j] - P[j]))
    return np.concatenate(out)


def xr(P):
    P = np.asarray(P, float)
    return np.c_[P[..., 0], np.hypot(P[..., 1] - YA, P[..., 2] - ZA)]


def az(P):
    P = np.asarray(P, float)
    return np.degrees(np.arctan2(P[..., 2] - ZA, P[..., 1] - YA)) % 360


def swing(P, deg):
    return AR.swing(P, deg)


def line_hits(T, o, d):
    """all parameters t where the line o + t d crosses the triangle soup T (Moller-Trumbore, both directions)"""
    o = np.asarray(o, float); d = np.asarray(d, float)
    v0, v1, v2 = T[:, 0], T[:, 1], T[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    p = np.cross(d, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1), 0)
    s = o - v0
    u = (s * p).sum(1) * inv
    q = np.cross(s, e1)
    v = (q @ d) * inv
    t = (q * e2).sum(1) * inv
    m = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
    t = np.sort(t[m])
    if len(t) > 1:           # merge duplicates on shared edges
        keep = np.r_[True, np.diff(t) > 1e-7]
        t = t[keep]
    return t


def intervals(T, o, d):
    t = line_hits(T, o, d)
    if len(t) % 2:
        return None, t
    return t.reshape(-1, 2), t


# ----------------------------------------------------------------------------------------------- arm
_ARM = {}


def arm_cloud(arm, h=0.15):
    k = (arm, h)
    if k not in _ARM:
        rows, top, bot = AR.pebble_rows(arm, int(2.2 * AR.L / h), int(2 * math.pi * 17.5 / h))
        Pl = np.concatenate([rows.reshape(-1, 3), [top, bot]])
        _ARM[k] = Pl
    return _ARM[k]


def arm_inner_mask(arm, Pl):
    return Pl[:, 0] < AR.seam_x(arm, np.clip(-Pl[:, 2] / AR.L, 0, 1))


class ArmSDF:
    """distance from world points (arm at rest, shift dx) to the arm skin with an opening r < hole_r in the inner half"""

    def __init__(self, arm, dx, hole_r, h=0.15):
        Pl = arm_cloud(arm, h)
        W = AR.to_world(Pl, arm, dx)
        r = np.hypot(W[:, 1] - YA, W[:, 2] - ZA)
        keep = ~(arm_inner_mask(arm, Pl) & (r < hole_r))
        self.W = W[keep]
        self.tree = cKDTree(self.W, balanced_tree=False, compact_nodes=False)
        self.arm, self.dx, self.hole_r = arm, dx, hole_r

    def signed(self, Q):
        d, i = self.tree.query(Q, workers=2, distance_upper_bound=10.0)
        ins = np.zeros(len(Q), bool)
        f = np.isfinite(d)
        if f.any():
            ins[f] = AR.inside_world(self.arm, Q[f], self.dx)
        d = np.where(f, d, 10.0)
        r = np.hypot(Q[:, 1] - YA, Q[:, 2] - ZA)
        Ql = AR.to_local(Q, self.arm, self.dx)
        in_hole = arm_inner_mask(self.arm, Ql) & (r < self.hole_r)
        # a point inside the envelope but in the opening region is NOT inside material (it is in the joint bore) -> +d
        s = np.where(ins & ~in_hole, -d, d)
        return s, i, ins & in_hole


def robot_width(arm, dx):
    rows, top, bot = AR.pebble_rows(arm, 300, 400)
    W = AR.to_world(rows.reshape(-1, 3), arm, dx)
    return 2 * float(W[:, 0].max())


# ----------------------------------------------------------------------------------------------- torso exterior (analytic)
def torso_cloud(h=0.2, rmin_socket=14.0, xmin=25.0):
    P, _ = C.outer_cloud(h)
    P = P[P[:, 0] > xmin]
    r = np.hypot(P[:, 1] - YA, P[:, 2] - ZA)
    return P[r >= rmin_socket]
