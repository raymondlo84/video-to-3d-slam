import json
import numpy as np

for tf in ["web/trajectory4.json", "web/trajectory.json"]:
    tj = json.load(open(tf))
    imgs = tj["images"]
    neg = []
    for i in range(len(imgs)-1):
        d = float(np.dot(imgs[i]["q"], imgs[i+1]["q"]))
        if d < 0:
            neg.append((i, round(d, 4)))
    print(f"{tf}: {len(imgs)} imgs, sign-flipped pairs: {len(neg)}")
    for i, d in neg:
        print(f"   pair ({i},{i+1}) dot={d}  ({imgs[i]['name']}->{imgs[i+1]['name']})")