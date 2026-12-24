import struct, sys

def read_cameras_bin(path):
    with open(path, "rb") as f:
        data = f.read()
    off = 0
    n = struct.unpack_from("<Q", data, off)[0]; off += 8
    cams = []
    for _ in range(n):
        cam_id, model_id = struct.unpack_from("<II", data, off); off += 8
        w, h = struct.unpack_from("<QQ", data, off); off += 16
        np_ = struct.unpack_from("<Q", data, off)[0]; off += 8
        params = struct.unpack_from("<" + "d"*np_, data, off); off += 8*np_
        cams.append((cam_id, model_id, w, h, params))
    return cams

models = {0:"SIMPLE_PINHOLE",1:"PINHOLE",2:"SIMPLE_RADIAL",3:"RADIAL",4:"OPENCV",
          5:"OPENCV_FISHEYE",6:"FULL_OPENCV",7:"FOV",8:"SIMPLE_RADIAL_FISHEYE",
          9:"RADIAL_FISHEYE",10:"THIN_PRISM_FISHEYE"}
for p in sys.argv[1:]:
    print("==", p)
    for c in read_cameras_bin(p):
        print(f"  cam {c[0]}: {models.get(c[1],c[1])} {c[2]}x{c[3]} params={[round(x,4) for x in c[4]]}")