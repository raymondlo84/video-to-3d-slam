import numpy as np, json

def load_ply_xyz(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'ply'
        assert b'binary_little_endian' in f.readline()
        n = None; props = []
        dt_map = {b'float':('f4',4), b'float32':('f4',4), b'double':('f8',8),
                  b'uint':('u4',4), b'uchar':('u1',1), b'ubyte':('u1',1),
                  b'int':('i4',4), b'short':('i2',2), b'ushort':('u2',2)}
        while True:
            line = f.readline().strip()
            if line.startswith(b'element vertex'):
                n = int(line.split()[-1])
            elif line.startswith(b'property '):
                p = line.split()
                dt, sz = dt_map[p[1]]
                props.append((p[2].decode(), dt))
            elif line.startswith(b'end_header'):
                break
        rec = np.dtype([(a, b) for a, b in props])
        data = np.fromfile(f, dtype=rec, count=n)
    return np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64)

for label, ply, traj in [("OLD f=915", "web/sparse.ply", "web/trajectory.json"),
                          ("NEW f=1333", "web/sparse4.ply", "web/trajectory4.json")]:
    X = load_ply_xyz(ply)
    tj = json.load(open(traj))
    # up vector: mean of per-image up (world coords, raw COLMAP frame)
    ups = np.array([im["up"] for im in tj["images"]])
    g = ups.mean(0); g /= np.linalg.norm(g)
    # spread along up vs horizontal
    v = (X - X.mean(0)) @ g
    hmask = np.ones(len(X), bool)
    hor = X - np.outer(v, g)
    hr = np.hypot(hor[:,0]**2 + hor[:,1]**2 + hor[:,2]**2, 0)  # placeholder
    # proper: horizontal radius from centroid of trajectory
    C = np.array([im["C"] for im in tj["images"]])  # raw world coords (unused; cloud centroid used below)
    # use point centroid instead (points are in world coords)
    cen = np.median(X, axis=0)
    hp = X - cen
    along = hp @ g
    perp = hp - np.outer(along, g)
    rad = np.linalg.norm(perp, axis=1)
    vlo, vhi = np.percentile(along, [2, 98])
    r98 = np.percentile(rad, 98)
    print(f"{label}: vertical(p2-p98)={vhi-vlo:.2f}  horiz_radius(p98)={r98:.2f}  v/h={(vhi-vlo)/r98:.3f}")