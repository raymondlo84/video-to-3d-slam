import struct

path = "/home/nvidia/.hermes-mobile/uploads/dc9004a6-4357-44e5-9e09-a6f804549cb8/IMG_4773.mov"
data = open(path, "rb").read()

# --- locate 'keys' list: the 5 mdta key strings in order ---
keynames = [b"com.apple.quicktime.camera.lens_model",
            b"com.apple.quicktime.camera.focal_length.35mm_equivalent",
            b"com.apple.quicktime.camera.lens_irisfnumber",
            b"com.apple.quicktime.apple-maker-note.74",
            b"com.apple.quicktime.apple-maker-note.97"]
keypos = {k: data.find(k) for k in keynames}
print("key offsets:", {k.decode().split('.')[-1]: v for k, v in keypos.items()})

# --- locate ilst atom ---
i = data.find(b"ilst")
size = struct.unpack(">I", data[i-4:i])[0]
content = data[i+4:i-4+size]
print(f"ilst size={size}, content={len(content)} bytes")

# --- walk items ---
off = 0
items = []
while off + 4 <= len(content):
    isz = struct.unpack(">I", content[off:off+4])[0]
    if isz < 8 or off + isz > len(content):
        print(f"  bad item size {isz} at {off}; stopping")
        break
    items.append(content[off:off+isz])
    off += isz

print(f"{len(items)} items")
for n, it in enumerate(items):
    print(f"--- item {n} (size {len(it)}): {it.hex()}")
    # try interpretations of payload after the header fields
    # header seen: [size][type u32][data_size u32]['data'][...]
    if len(it) > 16 and it[8:12] == b"data":
        payload = it[12:]
        print(f"    payload({len(payload)}): {payload.hex()}")
        for fmt, name in ((">f", "be float32"), (">d", "be float64"),
                          ("<f", "le float32"), ("<d", "le float64"),
                          (">i", "be int32"), (">q", "be int64")):
            if len(payload) == struct.calcsize(fmt):
                print(f"    as {name}: {struct.unpack(fmt, payload)[0]}")
        # also scan sliding windows for plausible floats (10-60 range)
        for j in range(len(payload) - 3):
            f = struct.unpack(">f", payload[j:j+4])[0]
            if 10.0 < f < 60.0:
                print(f"    float32 candidate @+{j}: {f:.4f}")
            d = struct.unpack(">d", payload[j:j+8])[0] if j + 8 <= len(payload) else None
            if d and 10.0 < d < 60.0:
                print(f"    float64 candidate @+{j}: {d:.4f}")