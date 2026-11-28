import numpy as np, struct
def load_stl(p):
    d = open(p, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    if 84 + n * 50 == len(d):
        a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        return np.array(a['v'], float)
    # ascii
    V = []
    for l in d.decode().splitlines():
        l = l.strip()
        if l.startswith('vertex'):
            V.append([float(x) for x in l.split()[1:4]])
    return np.array(V, float).reshape(-1, 3, 3)
