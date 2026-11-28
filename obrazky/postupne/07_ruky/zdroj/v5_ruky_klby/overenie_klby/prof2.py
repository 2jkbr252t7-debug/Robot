import time, sys
sys.path.insert(0, ".")
import numpy as np, vc
from vc import K, AR
Q = np.random.default_rng(0).random((20000, 3)) * [20, 40, 40] + [45, -17, -37]
t0=time.time(); Ql = AR.to_local(Q, "B1", -1.0); print("to_local", time.time()-t0, flush=True)
t0=time.time(); ins = AR.inside_local("B1", Ql); print("inside_local", time.time()-t0, flush=True)
t0=time.time(); sx = AR.seam_x("B1", np.clip(-Ql[:,2]/AR.L,0,1)); print("seam_x", time.time()-t0, flush=True)
t0=time.time(); ins = AR.inside_local("R", AR.to_local(Q, "R", -1.0)); print("inside_local R", time.time()-t0, flush=True)
