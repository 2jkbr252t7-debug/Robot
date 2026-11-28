"""R5/mech/stack.py - COMPACT arm-side joint stack for narrower, rounder arms (width down to ~24, thickness ~17-20).
Only parts verified in stock (vysledok_dostupnost.json), no metal work.

Frame B (mm, Z up, FRONT -Y, robot LEFT +X), LEFT arm at rest; the right arm is the mirror x -> -x.
Shoulder axis || X through (y 3.0, z -17.0).  Approved torso surface on the axis x 46.756, plug face = 45.756 (1.0 recess).

Every part is a solid of revolution about the shoulder axis given by its (x, r) profile polygon, optionally limited to an
azimuth sector (az about the axis from +Y toward +Z, degrees: 0 = back, 90 = up, 180 = front, 270 = down; an arm swing s
rotates arm parts by -s in az), or a small cylinder || X (magnets).  Roles (who moves with whom):
    arm    - fixed to the arm (hub + stop rib printed with the inner half A_vnut, 6700 outer ring + shields, M8 washer)
    drive  - fixed to the M4 arm shaft (screw, drive disc, clutch magnets); moves against the arm only while the clutch slips
    static - fixed to the torso plug (ring, seat, stop lug, 6700 inner ring, O-ring)
    torso  - drawn only, hidden in the plug / torso (694ZZ A1), never checked against the arm

LAYOUTS (options()):
  C2   CHOSEN.  1x 694ZZ (A1) in the plug ring + the steel head of the DIN 6912 M4x16 running in a printed journal at the
       seat end (replaces the MR74 pair), 6700ZZ on a D10 seat (O-ring 7x10x1.5 under the inner ring = axial retention of
       the arm, pull-off by hand), hidden two-sided stop lug/rib between the ring end and the 6700, DIN 125 M8 zinc washer
       bonded on the arm hub 0.35 above the 6700, drive disc keyed into the 3 AF socket with 7 pockets for 5x2 N35 magnets
       at r 6.45 (skin 0.20), disc r 9.6.
  C2t  as C2 with 6 pockets for 5x3 N35 (3DJake) at r 6.2, skin 0.25, disc r 9.35: +1.05 deeper, more torque margin,
       balanced counts 2/3/4/6.  For arms >= ~18 thick.
  C1   as C2 but A2 = second 694ZZ (the 694 pair fills the ring up to x 52.54, no head journal): everything outboard of the
       ring end 1.3 mm deeper.
  C3   as C2 without the washer: the drive disc runs directly on the 6700 outer ring face (contact ring, relief over the
       static inner ring).  1.6 mm shallower than C2 but the magnets see only the thin bearing rings -> slip torque far
       below the window (calc_c.py) -> rejected.
build(oid, shift) moves everything from the ring end outward by `shift` (= arm dx + 1.0; the 694 and the plug body stay,
the M4 tip moves with it: allowed tip x 40.0..41.5 -> shift -0.5..+1.0 for C2).

Run  /opt/venv/cad/bin/python stack.py              -> part table of every layout
     /opt/venv/cad/bin/python stack.py --stl [C2]    -> stl/<layout>/<part>.stl + printable merged parts + stl/index.json"""
import sys, os, math, json
sys.dont_write_bytecode = True
import numpy as np

YA, ZA = 3.0, -17.0
HERE = os.path.dirname(os.path.abspath(__file__))
X_SH = 46.756                       # approved torso surface on the axis
X_FACE = X_SH - 1.0                 # plug face (1.0 recess in the torso socket r 14)
CHOSEN = "C2"

# ---------------------------------------------------------------------------------------------------- bought parts
BOUGHT = {
    "6700ZZ": dict(d=10.0, D=15.0, B=4.0, ri_land=5.8, note="6700 2Z (61700) FBJ 10x15x4, loziska-policka.cz, 320 ks, 31 Kc"),
    "694ZZ": dict(d=4.0, D=11.0, B=4.0, note="694ZZ 4x11x4, Hadex 335 ks 11 Kc / loziska-policka 694 2Z 136 ks"),
    "DIN6912_M4x16": dict(dk=7.0, k=2.8, s=3.0, t=2.0, L=16.0, note="DIN 6912 M4x16 8.8 nizka valcova hlava, LaskaKit 2910 ks"),
    "DIN125_M8": dict(d1=8.4, d2=16.0, h=1.6, note="DIN 125 M8 8.4x16x1.6 POZINKOVANA ocel (nie nerez!), Bauhaus Profi Depot"),
    "magnet_5x2": dict(D=5.0, h=2.0, note="NdFeB 5x2 axial, TME GN 55.2-ND-5-2 (4.5 N, 72 ks) / Eclipse N804 (5 N)"),
    "magnet_5x3": dict(D=5.0, h=3.0, note="NdFeB 5x3 N35, 3DJake sada 50 ks 4.67 EUR"),
    "oring_7x10x1.5": dict(ID=7.0, CS=1.5, note="O-kruzok 7x10x1.5 NBR zo sady Hadex V500 (419 ks, 32 velkosti od 3x6x1.5) - overit velkost"),
}


class Part:
    def __init__(self, name, role, prof=None, az=None, kind="printed", mag=None, color="white", note="", pebble=True,
                 req_out=None, req_in=None, group=None, clip_x=None):
        self.name, self.role, self.kind, self.color, self.note = name, role, kind, color, note
        self.clip_x = clip_x           # surface samples with x < clip_x are not checked against the arm (inside the plug ring)
        self.prof = None if prof is None else np.asarray(prof, float)
        self.az = az
        self.mag = mag
        self.pebble = pebble
        self.group = group             # printable part this solid belongs to (merged STL)
        slide = role in ("drive", "static")
        steel = kind in ("steel", "magnet")
        self.req_out = req_out if req_out is not None else (1.5 if slide else 1.2)
        self.req_in = req_in if req_in is not None else (1.5 if slide else (1.2 if steel else 0.0))

    def xr_bounds(self):
        if self.mag is not None:
            m = self.mag
            return m["x0"], m["x1"], m["r"] - m["d"] / 2, m["r"] + m["d"] / 2
        return self.prof[:, 0].min(), self.prof[:, 0].max(), self.prof[:, 1].min(), self.prof[:, 1].max()

    def outline_xr(self):
        if self.mag is not None:
            x0, x1, r0, r1 = self.xr_bounds()
            return np.array([(x0, r0), (x1, r0), (x1, r1), (x0, r1)])
        return self.prof

    def surface(self, h=0.15):
        """surface samples (N, 3) in frame B (points with x < clip_x dropped)"""
        S = self._surface(h)
        if self.clip_x is not None:
            S = S[S[:, 0] >= self.clip_x]
        return S

    def _surface(self, h=0.15):
        if self.mag is not None:
            m = self.mag
            a = math.radians(m["az"])
            c = np.array([0.0, YA + m["r"] * math.cos(a), ZA + m["r"] * math.sin(a)])
            rr = m["d"] / 2
            th = np.linspace(0, 2 * np.pi, max(12, int(2 * np.pi * rr / h)), endpoint=False)
            xs = np.arange(m["x0"], m["x1"] + 1e-9, h)
            S = [np.c_[np.repeat(xs, len(th)), np.tile(c[1] + rr * np.cos(th), len(xs)), np.tile(c[2] + rr * np.sin(th), len(xs))]]
            for x in (m["x0"], m["x1"]):
                for rho in np.arange(0, rr + 1e-9, h):
                    n = max(1, int(2 * np.pi * rho / h))
                    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
                    S.append(np.c_[np.full(n, x), c[1] + rho * np.cos(t), c[2] + rho * np.sin(t)])
            return np.concatenate(S)
        P = self.prof
        pts = []
        for i in range(len(P)):
            p, q = P[i], P[(i + 1) % len(P)]
            n = max(2, int(math.ceil(np.hypot(*(q - p)) / h)))
            t = np.linspace(0, 1, n, endpoint=False)
            pts.append(p + t[:, None] * (q - p))
        E = np.concatenate(pts)
        a0, a1 = (0.0, 360.0) if self.az is None else self.az
        out = []
        for x, r in E:
            n = max(1, int(math.radians(a1 - a0) * r / h) + 1) if r > 1e-6 else 1
            ph = np.radians(np.linspace(a0, a1, n, endpoint=self.az is not None))
            out.append(np.c_[np.full(n, x), YA + r * np.cos(ph), ZA + r * np.sin(ph)])
        if self.az is not None:
            x0, x1, r0, r1 = self.xr_bounds()
            X, Rr = np.meshgrid(np.arange(x0, x1 + 1e-9, h), np.arange(r0, r1 + 1e-9, h), indexing="ij")
            Q = np.c_[X.ravel(), Rr.ravel()]
            Q = Q[inpoly(Q, P)]
            for a in (a0, a1):
                ph = math.radians(a)
                out.append(np.c_[Q[:, 0], YA + Q[:, 1] * math.cos(ph), ZA + Q[:, 1] * math.sin(ph)])
        return np.concatenate(out)

    def to_dict(self):
        d = dict(name=self.name, role=self.role, kind=self.kind, color=self.color, note=self.note, group=self.group,
                 req_out=self.req_out, req_in=self.req_in, pebble=self.pebble)
        if self.mag is not None:
            d["magnet"] = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in self.mag.items()}
        else:
            d["profile_xr"] = self.prof.round(3).tolist()
            d["az"] = self.az
        return d


def inpoly(Q, P):
    x, y = Q[:, 0], Q[:, 1]
    ins = np.zeros(len(Q), bool)
    for i in range(len(P)):
        x1, y1 = P[i]; x2, y2 = P[(i + 1) % len(P)]
        c = (y1 > y) != (y2 > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        ins ^= c & (x < xi)
    return ins


def rect(x0, x1, r0, r1):
    return [(x0, r0), (x1, r0), (x1, r1), (x0, r1)]


def magnets(prefix, n, r, d, x0, x1, az0=0.0, note=""):
    return [Part(f"{prefix}{i + 1}", "drive", mag=dict(r=r, az=(az0 + 360.0 * i / n) % 360.0, d=d, x0=x0, x1=x1), kind="magnet",
                 color="magnet", note=note) for i in range(n)]


# ---------------------------------------------------------------------------------------------------- stop (fixer)
# lug3_135.5.json: rib 90 deg wide, at rest az 135..225; lug 83.5 deg at az 276.0..359.5; contacts at -51.0 / +135.5
STOP = (-51.0, 135.5)
WORK = (-45.0, 130.0)                      # firmware range
RIB_W = 90.0
LUG_W = 360.0 - RIB_W - (STOP[1] - STOP[0])
RIB_AZ = (180.0 - RIB_W / 2, 180.0 + RIB_W / 2)
LUG_AZ = (RIB_AZ[1] - STOP[0], RIB_AZ[1] - STOP[0] + LUG_W)

# clutch variants: magnet type, count, circle radius, skin, spacer allowance
CLUTCH = {"7x5x2": dict(mag="5x2 N35", D=5.0, h=2.0, n=7, rm=6.45, skin=0.20, spacer=0.10, rim=0.6),
          "6x5x3": dict(mag="5x3 N35", D=5.0, h=3.0, n=6, rm=6.20, skin=0.25, spacer=0.20, rim=0.6)}


def build(oid=CHOSEN, shift=0.0):
    """part list + metadata of one layout"""
    s = float(shift)
    two694 = oid == "C1"
    nowasher = oid == "C3"
    cl = CLUTCH["6x5x3" if oid == "C2t" else "7x5x2"]
    # ---------------- x stations
    A1 = (44.54, 48.54)                                  # 694ZZ #1 (gear end), fixed in the plug body / ring
    A2 = (48.54, 52.54) if two694 else None              # C1 only
    xr1 = (52.60 if two694 else 51.30) + s               # ring end = lug root = seat root
    lug = (xr1, xr1 + 2.1)
    rib = (xr1 + 0.3, xr1 + 2.1)
    b0 = xr1 + 2.4; b1 = b0 + 4.0                        # 6700ZZ
    h0 = (57.5 if two694 else 56.5) + s                  # DIN 6912 M4x16 head bearing face (tip h0 - 16)
    hk = 2.8                                             # head height
    tip = h0 - 16.0
    grv = (b0 + 0.30, b0 + 2.00)                         # O-ring groove under the 6700 inner ring
    cb0 = h0 - 0.3                                       # counterbore floor (0.3 under the head)
    r_cb = 3.8 if two694 else 3.55                       # C1: free counterbore; else: journal D7.1 (head D7.0 measured + 0.05..0.1)
    if not two694:
        assert cb0 >= grv[1] - 1e-9, "journal counterbore overlaps the O-ring groove"
    else:
        assert cb0 >= grv[1] - 1e-9
    w0 = b1 + 0.35; w1 = w0 + 1.6                        # DIN 125 M8 washer
    ring_r = 6.7
    P = []
    # ---------------- static: plug ring, seat, lug, 6700 inner ring, O-ring
    if two694:
        ring = [(X_FACE, 5.5), (A2[1], 5.5), (A2[1], 2.3), (xr1, 2.3), (xr1, ring_r), (X_FACE, ring_r)]
    else:
        ring = [(X_FACE, 5.5), (A1[1], 5.5), (A1[1], 2.3), (xr1, 2.3), (xr1, ring_r), (X_FACE, ring_r)]
    P.append(Part("PLG_kruzok", "static", ring, color="black", pebble=False, group="PLG_zatka",
                  note=f"plug ring r {ring_r} (D{2 * ring_r:.1f}, was D13) x {X_FACE:.3f}..{xr1:.2f}; bore D11 for the 694ZZ"
                       f"{' pair' if two694 else ''} (wall 1.2), then D4.6 for the M4"))
    seat = [(xr1, 2.3), (cb0, 2.3), (cb0, r_cb), (b1, r_cb), (b1, 5.0), (grv[1], 5.0), (grv[1], 3.75), (grv[0], 3.75), (grv[0], 5.0),
            (xr1, 5.0)]
    P.append(Part("PLG_sedlo", "static", seat, color="black", group="PLG_zatka",
                  note=f"seat D10 x {xr1:.2f}..{b1:.2f}; O-ring groove D7.5 x {grv[0]:.2f}..{grv[1]:.2f}; "
                       + ("counterbore D7.6 (free) for the head" if two694 else f"journal bore D7.1 x {cb0:.2f}..{b1:.2f} for the M4 head (= bearing A2)")))
    P.append(Part("PLG_doraz", "static", rect(lug[0], lug[1], 5.0, ring_r), az=LUG_AZ, color="black", group="PLG_zatka",
                  note=f"stop lug r 5.0..{ring_r} x {lug[0]:.2f}..{lug[1]:.2f}, {LUG_W:.1f} deg at az {LUG_AZ[0]:.1f}..{LUG_AZ[1]:.1f}"))
    P.append(Part("BRG_6700_vnut", "static", rect(b0, b1, 5.0, 5.8), kind="steel", color="steel",
                  note="6700ZZ inner ring, slip fit on the seat, held axially by the O-ring"))
    P.append(Part("ORING_7x10x1p5", "static", rect(grv[0] + 0.05, grv[1] - 0.05, 3.75, 5.0), kind="rubber", color="black",
                  note="NBR O-ring 7x10x1.5 in the seat groove (squeeze 17 %): holds the 6700 inner ring axially (arm pull-off by hand)"))
    # ---------------- torso (drawn only)
    P.append(Part("BRG_694_A1", "torso", rect(A1[0], A1[1], 2.0, 5.5), kind="steel", color="steel", pebble=False,
                  note="694ZZ 4x11x4 #1: inner ring epoxied on the M4 thread, outer ring epoxied in the D11 bore against the shoulder"))
    if two694:
        P.append(Part("BRG_694_A2", "torso", rect(A2[0], A2[1], 2.0, 5.5), kind="steel", color="steel", pebble=False,
                      note="694ZZ #2 (C1 only)"))
    # ---------------- drive: screw, disc, magnets
    scr = [(tip, 0.0), (tip, 2.0), (h0, 2.0), (h0, 3.5), (h0 + hk, 3.5), (h0 + hk, 0.0)]
    P.append(Part("M4_DIN6912_M4x16", "drive", scr, kind="steel", color="steel", clip_x=xr1,
                  note=f"DIN 6912 M4x16 8.8 (LaskaKit): tip x {tip:.2f}, head D7 x {h0:.2f}..{h0 + hk:.2f}, socket 3 AF; "
                       + ("head free in the seat" if two694 else "head = journal of the shaft in the seat (A2)")))
    if nowasher:
        # disc runs on the 6700 outer ring land r 6.65..7.45 with a 0.35 contact ring; relief over the inner ring / shield
        rm = 6.75; skin = 0.20; d_base = b1 + 0.35; pk0 = d_base + skin; pk1 = pk0 + 2.0 + 0.2
        rd = rm + 2.55 + 0.6
        disc = [(h0 + 0.9, 0.0), (h0 + 0.9, 1.5), (h0 + hk + 0.15, 1.5), (h0 + hk + 0.15, 3.5), (d_base, 3.5), (d_base, 6.65), (b1, 6.65),
                (b1, 7.45), (d_base, 7.45), (d_base, rd), (pk1, rd), (pk1, 0.0)]
        nm, D, hm = 6, 5.0, 2.0
    else:
        rm, skin, nm, D, hm = cl["rm"], cl["skin"], cl["n"], cl["D"], cl["h"]
        rd = round(rm + D / 2 + 0.05 + cl["rim"], 3)
        pk0 = w1 + skin; pk1 = pk0 + hm + cl["spacer"]
        cen = min(w1 - 0.2, h0 + hk + 0.15)              # centre plug bottom (>= 0.15 above the head top)
        ch = round(rd - (rm + D / 2 + 0.1), 3)           # 45 deg chamfer on the back outer edge (rim tapers to the pockets)
        disc = [(h0 + hk - 1.8 + 0.15, 0.0), (h0 + hk - 1.8 + 0.15, 1.5), (cen, 1.5), (cen, 3.9), (w1, 3.9), (w1, rd), (pk1 - ch, rd),
                (pk1, rd - ch), (pk1, 0.0)]
        if h0 + hk + 0.15 > w1:                           # head top above the washer top (shift cases): recess in the disc
            disc = [(h0 + hk - 1.8 + 0.15, 0.0), (h0 + hk - 1.8 + 0.15, 1.5), (h0 + hk + 0.15, 1.5), (h0 + hk + 0.15, 3.9), (w1, 3.9),
                    (w1, rd), (pk1 - ch, rd), (pk1, rd - ch), (pk1, 0.0)]
    P.append(Part("DRV_unasac", "drive", disc, color="grey", group="DRV_unasac",
                  note=f"drive disc (printed): hex key 2.95 AF x 1.8 into the head socket, {nm} pockets D{D + 0.1:g} at r {rm} open "
                       f"outboard (depth {hm + (0.2 if nowasher else cl['spacer']):.1f}), skin {skin}, disc r {rd:.2f}, back x {pk1:.2f}, back edge chamfer"
                       + ("; contact ring r 6.65..7.45 on the 6700 outer ring" if nowasher else "; face on the M8 washer = friction face")))
    mname = "5x3" if (oid == "C2t") else "5x2"
    P += magnets(f"DRV_magnet_{mname}_", nm, rm, D, pk0, pk0 + hm, az0=90.0, note=f"NdFeB {mname} N35 axial, alternating poles")
    # ---------------- arm: 6700 outer ring, washer, hub, rib
    P.append(Part("BRG_6700_vonk", "arm", rect(b0, b1, 5.8, 7.5), kind="steel", color="steel",
                  note="6700ZZ outer ring + shields, epoxied in the hub bore D15 (inserted from outboard against the shoulder)"))
    if not nowasher:
        P.append(Part("ARM_podlozka_M8", "arm", rect(w0, w1, 4.2, 8.0), kind="steel", color="steel",
                      note="DIN 125 M8 8.4x16x1.6 zinc-plated steel, burr side down, bonded (2K epoxy) on the hub face r 7.5..8.0 "
                           "in a D16.2 pocket, 0.35 above the 6700 (clear of the static inner ring) = friction partner"))
        top = w1 - 0.3                                   # hub top 0.3 below the washer top (disc clears it)
        hub = [(rib[0], 7.0), (b0 - 0.3, 7.0), (b0 - 0.3, 7.0), (b0, 7.0), (b0, 7.5), (w0, 7.5), (w0, 8.1), (top, 8.1), (top, 9.3),
               (b1 - 0.2, 9.3), (b1 - 1.6, 8.7), (rib[0] + 0.6, 8.7), (rib[0], 7.6)]
    else:
        top = b1 - 0.0
        hub = [(rib[0], 7.0), (b0, 7.0), (b0, 7.5), (b1 - 0.3, 7.5), (b1 - 0.3, 7.6), (b1 - 0.3, 8.7), (rib[0] + 0.6, 8.7), (rib[0], 7.6)]
    # drop duplicate vertices
    hub2 = []
    for p in hub:
        if not hub2 or (abs(hub2[-1][0] - p[0]) > 1e-9 or abs(hub2[-1][1] - p[1]) > 1e-9):
            hub2.append(p)
    P.append(Part("ARM_naboj", "arm", hub2, color="black", group="ARM_naboj_rebro",
                  note="arm hub (printed, glued into / printed with the inner half A_vnut): hole r 7.0, shoulder r 7.0..7.5 at the 6700, "
                       "bore D15, wall 1.2" + ("" if nowasher else ", washer pocket D16.2")))
    P.append(Part("ARM_rebro", "arm", rect(rib[0], rib[1], 5.3, 7.0), az=RIB_AZ, color="black", group="ARM_naboj_rebro",
                  note=f"stop rib r 5.3..7.0 x {rib[0]:.2f}..{rib[1]:.2f}, {RIB_W:.0f} deg at rest az {RIB_AZ[0]:.0f}..{RIB_AZ[1]:.0f}; "
                       f"contact face {rib[1] - rib[0]:.1f} x 1.4 = {(rib[1] - rib[0]) * 1.4:.2f} mm2"))
    # ---------------- metadata
    contacts = [("BRG_6700_vnut", "BRG_6700_vonk"), ("BRG_6700_vnut", "PLG_sedlo"), ("ORING_7x10x1p5", "BRG_6700_vnut"),
                ("ORING_7x10x1p5", "PLG_sedlo"), ("M4_DIN6912_M4x16", "PLG_sedlo")]
    if nowasher:
        contacts += [("DRV_unasac", "BRG_6700_vonk")]
    else:
        contacts += [("DRV_unasac", "ARM_podlozka_M8"), ("BRG_6700_vonk", "ARM_naboj"), ("ARM_podlozka_M8", "ARM_naboj")]
    contacts += [("BRG_6700_vonk", "ARM_naboj")]
    rigid = [("ARM_naboj", "ARM_rebro")]
    title = {"C2": "C2 – 1× 694 + hlava skrutky ako ložisko, podložka M8, 7× 5x2",
             "C2t": "C2t – ako C2, 6× magnet 5x3 (viac momentu, o 1 mm hlbšie)",
             "C1": "C1 – 2× 694 (ako pôvodný pár MR74), o 1,3 mm hlbšie",
             "C3": "C3 – bez podložky, trenie priamo na ložisku 6700 (slabá spojka)"}[oid]
    meta = dict(id=oid, title=title, shift=s, ring_r=ring_r, rhole=7.0, stop=STOP, work=WORK, rib_az=RIB_AZ, lug_az=LUG_AZ,
                x=dict(plug_face=X_FACE, A1=A1, A2=A2, ring_end=xr1, lug=lug, rib=rib, b6700=(b0, b1), oring_groove=grv,
                       head=(h0, h0 + hk), tip=tip, counterbore=(cb0, b1), washer=None if nowasher else (w0, w1),
                       disc_face=(b1 if nowasher else w1), magnets=(pk0, pk0 + hm), disc_back=pk1),
                clutch=dict(magnet=("5x2 N35" if nowasher else cl["mag"]), n=nm, rm=rm, skin=skin, disc_r=rd,
                            spacer=(0.2 if nowasher else cl["spacer"])),
                screw=dict(std="DIN 6912 M4x16 8.8", tip=round(tip, 3), tip_ok=bool(40.0 - 1e-6 <= tip <= 41.5 + 1e-6)),
                contacts=contacts, rigid=rigid)
    return dict(title=title, parts=P, meta=meta, stop=True, rhole=7.0, contacts=contacts, rigid=rigid)


def options(shift=0.0):
    return {k: build(k, shift) for k in ("C2", "C2t", "C1", "C3")}


# ---------------------------------------------------------------------------------------------------- envelope
def envelope(opt, rs=None):
    """for each radius r from the axis: the arm's OUTER surface must lie at or beyond x_outer_min along any line || X at
    radius r (outermost part x + its cover requirement: 1.2 arm parts, 1.5 drive/static parts); and the innermost x minus
    the inner requirement (for parts with req_in > 0, outside the arm's hole)."""
    rs = np.arange(0.0, 12.01, 0.25) if rs is None else rs
    out = []
    for r in rs:
        xo, who_o, xi, who_i = -1e9, None, 1e9, None
        for p in opt["parts"]:
            if not p.pebble or p.role == "torso":
                continue
            P = p.outline_xr()
            xs = []
            for i in range(len(P)):
                (x1, r1), (x2, r2) = P[i], P[(i + 1) % len(P)]
                if (r1 - r) * (r2 - r) <= 0 and r1 != r2:
                    xs.append(x1 + (r - r1) * (x2 - x1) / (r2 - r1))
                elif r1 == r2 == r:
                    xs += [x1, x2]
            if xs:
                if max(xs) + p.req_out > xo:
                    xo, who_o = max(xs) + p.req_out, p.name
                if p.req_in > 0 and r >= opt["rhole"] - 0.3 and min(xs) - p.req_in < xi:
                    xi, who_i = min(xs) - p.req_in, p.name
        out.append(dict(r=round(float(r), 2), x_outer_surface_min=None if who_o is None else round(xo, 3), by=who_o,
                        x_inner_surface_max=None if who_i is None else round(xi, 3), by_in=who_i))
    return out


def bands(env):
    out = []
    for row in env:
        x = row["x_outer_surface_min"]
        if x is None:
            continue
        if out and abs(out[-1]["x_outer_min"] - x) < 1e-6 and out[-1]["by"] == row["by"]:
            out[-1]["r_to"] = row["r"]
        else:
            out.append(dict(r_from=row["r"], r_to=row["r"], x_outer_min=x, by=row["by"]))
    return out


# ---------------------------------------------------------------------------------------------------- STL export
def _solids(opt):
    """build123d solids of every part (+ printable merged parts with the real features)"""
    from build123d import (Polyline, make_face, revolve, Axis, Cylinder, Location, Vector, Box, Rot, Pos, RegularPolygon,
                           extrude, Plane, Torus, fillet, Solid)
    ax = Axis((0, YA, ZA), (1, 0, 0))

    def rev(prof, az=None):
        a0 = 0.0 if az is None else az[0]
        ca, sa = math.cos(math.radians(a0)), math.sin(math.radians(a0))
        pts = [Vector(x, YA + r * ca, ZA + r * sa) for x, r in prof]
        f = make_face(Polyline(*pts, close=True))
        return revolve(f, ax, 360.0 if az is None else az[1] - az[0])

    def cyl_x(r, x0, x1, yc=YA, zc=ZA):
        return Cylinder(r, x1 - x0, rotation=(0, 90, 0), align=None).moved(Location(Vector(x0, yc, zc)))

    S = {}
    m = opt["meta"]
    X = m["x"]
    for p in opt["parts"]:
        if p.mag is not None:
            g = p.mag; a = math.radians(g["az"])
            S[p.name] = cyl_x(g["d"] / 2, g["x0"], g["x1"], YA + g["r"] * math.cos(a), ZA + g["r"] * math.sin(a))
        elif p.name == "ORING_7x10x1p5":
            xc = 0.5 * (X["oring_groove"][0] + X["oring_groove"][1])
            prof = []
            for t in np.linspace(0, 2 * np.pi, 33)[:-1]:
                prof.append((xc + 0.78 * math.cos(t), 4.375 + 0.625 * math.sin(t)))
            S[p.name] = rev(prof)
        elif p.name.startswith("BRG_"):
            # ring + shield look: two rings and a recessed shield on both faces
            x0, x1, r0, r1 = p.xr_bounds()
            S[p.name] = rev(rect(x0, x1, r0, r1))
        elif p.name.startswith("M4_"):
            s_ = rev(p.prof)
            h1 = X["head"][1]
            hexp = extrude(RegularPolygon(1.5 * 2 / math.sqrt(3), 6, major_radius=True), 2.0)   # 3 AF socket
            hexp = hexp.moved(Location(Vector(0, 0, 0))).rotate(Axis.Y, 90).moved(Location(Vector(h1 - 2.0, YA, ZA)))
            S[p.name] = s_ - hexp
        else:
            S[p.name] = rev(p.prof, p.az)
    # ---- printable merged parts
    M = {}
    # plug: body (neck r 11 x 38.6..40.6, body r 13.5 x 40.6..face, cavity r 6.9 to x 44.54, slot at 6 o'clock) + ring + seat + lug
    body = rev([(38.6, 6.9), (44.54, 6.9), (44.54, 5.5), (X_FACE, 5.5), (X_FACE, 13.5), (40.6, 13.5), (40.6, 11.0), (38.6, 11.0)])
    slot = Box(44.0 - 38.0, 10.2, 13.0, align=None).moved(Location(Vector(38.0, YA - 5.1, ZA - 14.5)))
    body = body - slot
    for hclk in (0, 4, 8):                                # M2 countersunk screws at r 9.0, 12 / 4 / 8 o'clock (as before)
        t = math.radians(30 * hclk)
        yc, zc = YA + 9.0 * math.sin(t), ZA + 9.0 * math.cos(t)
        body = body - cyl_x(1.1, 38.0, X_FACE + 0.1, yc, zc) - cyl_x(1.95, X_FACE - 0.95, X_FACE + 0.1, yc, zc)
    plug = body + S["PLG_kruzok"] + S["PLG_sedlo"] + S["PLG_doraz"]
    M["PLG_zatka"] = plug
    # drive disc with pockets + hex key
    rm, n, D = m["clutch"]["rm"], m["clutch"]["n"], 5.1
    dsc = S["DRV_unasac"]
    keyx0 = X["head"][1] - 1.8 + 0.15
    core = cyl_x(1.5, keyx0 - 0.01, keyx0 + 1.8, YA, ZA)
    hexk = extrude(RegularPolygon(2.95 / math.sqrt(3), 6, major_radius=True), 1.8)
    hexk = hexk.rotate(Axis.Y, 90).moved(Location(Vector(keyx0, YA, ZA)))
    dsc = (dsc - core) + hexk
    for i in range(n):
        a = math.radians(90.0 + 360.0 * i / n)
        dsc = dsc - cyl_x(D / 2, X["magnets"][0], X["disc_back"] + 0.1, YA + rm * math.cos(a), ZA + rm * math.sin(a))
    M["DRV_unasac"] = dsc
    M["ARM_naboj_rebro"] = S["ARM_naboj"] + S["ARM_rebro"]
    return S, M


def export_stl(oids=None, outdir=None, shift=0.0):
    from build123d import export_stl as _ex
    outdir = outdir or os.path.join(HERE, "stl")
    oids = oids or list(options(shift))
    idx_path = os.path.join(outdir, "index.json")
    rep = json.load(open(idx_path)) if os.path.exists(idx_path) else {}
    rep.setdefault("layouts", {})
    for oid in oids:
        opt = build(oid, shift)
        d = os.path.join(outdir, oid)
        os.makedirs(d, exist_ok=True)
        S, M = _solids(opt)
        rep["layouts"][oid] = dict(title=opt["title"], parts={}, printable={})
        for p in opt["parts"]:
            s = S[p.name]
            fn = os.path.join(d, p.name + ".stl")
            _ex(s, fn, tolerance=0.01, angular_tolerance=0.15)
            bb = s.bounding_box()
            rep["layouts"][oid]["parts"][p.name] = dict(role=p.role, kind=p.kind, color=p.color, group=p.group, valid=bool(s.is_valid),
                                                       volume=round(s.volume, 2), bbox=[round(v, 3) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)],
                                                       note=p.note)
            print(f"{oid} {p.name:24s} valid {s.is_valid} vol {s.volume:9.2f}  x {bb.min.X:.2f}..{bb.max.X:.2f}", flush=True)
        for k, s in M.items():
            fn = os.path.join(d, "PRINT_" + k + ".stl")
            _ex(s, fn, tolerance=0.01, angular_tolerance=0.15)
            bb = s.bounding_box()
            rep["layouts"][oid]["printable"][k] = dict(valid=bool(s.is_valid), volume=round(s.volume, 2),
                                                      bbox=[round(v, 3) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)])
            print(f"{oid} PRINT_{k:18s} valid {s.is_valid} vol {s.volume:9.2f}  x {bb.min.X:.2f}..{bb.max.X:.2f}", flush=True)
    rep["frame"] = ("B: mm, Z up, front -Y, robot left +X; LEFT arm at rest; right = mirror x -> -x; shoulder axis || X through "
                    "(y 3, z -17)")
    rep["note"] = ("<part>.stl = the solids the checker uses (magnets overlap the disc); PRINT_*.stl = printable parts with the real "
                   "features (plug body with slot, M2 countersinks, D11 bore, journal, O-ring groove, lug; drive disc with pockets and "
                   "hex key; arm hub + rib).  Plug body outside the face is the fixer's (unchanged) envelope: neck r 11, body r 13.5 "
                   "in the torso socket r 14.")
    json.dump(rep, open(idx_path, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    if "--stl" in sys.argv:
        ids = [a for a in sys.argv[1:] if not a.startswith("--")]
        export_stl(ids or None)
    else:
        for oid, o in options().items():
            m = o["meta"]
            print(oid, o["title"], "| tip", m["screw"]["tip"], "ok" if m["screw"]["tip_ok"] else "NO", "| disc back", round(m["x"]["disc_back"], 2),
                  "r", m["clutch"]["disc_r"])
            for p in o["parts"]:
                print("   %-24s %-6s x %6.2f..%6.2f r %5.2f..%5.2f" % ((p.name, p.role) + p.xr_bounds()))
            for b in bands(envelope(o)):
                print("      r %5.2f..%5.2f  x_outer >= %6.2f  (%s)" % (b["r_from"], b["r_to"], b["x_outer_min"], b["by"]))
