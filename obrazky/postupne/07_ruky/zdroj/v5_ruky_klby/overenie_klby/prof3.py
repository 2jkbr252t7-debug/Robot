import time, sys
sys.path.insert(0, ".")
import numpy as np, vc
from vc import K, AR
from scipy.spatial import cKDTree
s = vc.ArmSDF("B1", -1.0, 7.0, 0.12)
W = s.W
print(len(W), len(np.unique(np.round(W, 4), axis=0)))
TB = vc.load(vc.TB_PATH); P = vc.sample(TB, 0.3)
Q = P[:50000]
t0=time.time(); d,i = s.tree.query(Q, workers=2); print("query 50k", time.time()-t0, flush=True)
Wu = np.unique(np.round(W, 4), axis=0)
t0=time.time(); tr = cKDTree(Wu, balanced_tree=False, compact_nodes=False); print("build", time.time()-t0)
t0=time.time(); d2,i = tr.query(Q, workers=2); print("query 50k uniq", time.time()-t0, abs(d-d2).max(), flush=True)
t0=time.time(); d3,i = tr.query(Q, workers=2, distance_upper_bound=8.0); print("query ub", time.time()-t0, flush=True)
