#!/bin/bash
# Wait for corrected dense fusion, then render v2 videos from corrected calibration
cd ~/slam3d
for i in $(seq 1 120); do
  grep -q "DONE:" dense3.log 2>/dev/null && break
  sleep 10
done
grep -q "DONE:" dense3.log || { echo "DENSE_TIMEOUT"; exit 1; }
grep -q "DENSE3_EXIT:0" dense3.log || { echo "DENSE_FAILED"; tail -5 dense3.log; exit 1; }
ls -la dense3/fused.ply
# serve corrected dense cloud (overwrite old distorted one)
python3 downsample_ply.py dense3/fused.ply web/dense.ply 3000000 0 || exit 1
# drone orbit shot, full res
python3 render_drone.py web/dense.ply web/trajectory4.json flythrough_drone_v2.mp4 1280 24 26 || exit 1
# trajectory flythrough, slightly smaller for speed
python3 render_flythrough.py sparsefix4/0_txt web/dense.ply web/trajectory4.json flythrough_dense_v2.mp4 960 24 || exit 1
echo "ALL_DONE"