import time, sys
sys.path.insert(0, ".")
t0=time.time()
import numpy as np, vc
from vc import K, AR
print("import", time.time()-t0, flush=True)
TB = vc.load(vc.TB_PATH); P = vc.sample(TB, 0.1); print("TB samples", len(P), time.time()-t0, flush=True)
T = vc.torso_cloud(0.16); print("torso cloud", len(T), time.time()-t0, flush=True)
s = vc.ArmSDF("B1", -1.0, 7.0, 0.12); print("arm sdf", len(s.W), time.time()-t0, flush=True)
Q = P[:200000]
d = s.signed(Q); print("signed 200k", time.time()-t0, flush=True)
pl = vc.sample(vc.load(K.stl("K0","PLG_zatka_K0")), 0.06); print("plug samples", len(pl), time.time()-t0, flush=True)
