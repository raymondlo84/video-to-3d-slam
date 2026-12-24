import sqlite3, struct, sys

db = sys.argv[1] if len(sys.argv) > 1 else "dbfix.db"
NEW_FX = 1333.3333  # 25mm equiv -> 960/tan(atan(18/25)) px at 1920 width

con = sqlite3.connect(db)
c = con.cursor()
row = c.execute("select camera_id, model, width, height, params from cameras").fetchone()
cam_id, model, w, h, params = row
print(f"camera {cam_id}: model={model} {w}x{h} params_blob={params.hex()}")

# COLMAP stores params as big-endian doubles; verify by decoding both ways
be = struct.unpack(">4d", params)
le = struct.unpack("<4d", params)
print("as big-endian:   ", [round(x, 3) for x in be])
print("as little-endian:", [round(x, 3) for x in le])

if abs(be[0] - 1280.64) < 1.0:
    endian = ">"
    cur = be
elif abs(le[0] - 1280.64) < 1.0:
    endian = "<"
    cur = le
else:
    print("UNEXPECTED params — aborting"); sys.exit(1)

new = (NEW_FX, cur[1], cur[2], 0.0)  # keep cx, cy; reset k1 to 0 (BA refines it)
blob = struct.pack(endian + "4d", *new)
c.execute("update cameras set params=? where camera_id=?", (blob, cam_id))
con.commit()

# verify
row2 = c.execute("select params from cameras where camera_id=?", (cam_id,)).fetchone()
print("updated params:", [round(x, 4) for x in struct.unpack(endian + "4d", row2[0])])
con.close()