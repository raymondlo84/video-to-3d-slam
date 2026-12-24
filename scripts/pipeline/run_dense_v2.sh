#!/bin/bash
# Denser rerun: 8fps frames, high-quality PatchMatch, strict fusion, ROR outlier filter.
# Focal length + k1 pinned (metadata truth: 25mm-equiv -> fx=1333.33 @1920w).
set -e
cd ~/slam3d
C=$HOME/slam3d/env3/bin/colmap
V=/home/nvidia/.hermes-mobile/uploads/dc9004a6-4357-44e5-9e09-a6f804549cb8/IMG_4773.mov
FACTOR=0.694444   # 25/36 -> fx = 1333.33 px at 1920 width

echo "=== [1/9] frames @ 8fps ==="
rm -rf frames8 && mkdir -p frames8
ffmpeg -v error -i "$V" -vf "fps=8,scale=1920:-2" -q:v 2 frames8/%05d.jpg
ls frames8 | wc -l

echo "=== [2/9] feature extraction (GPU SIFT, pinned intrinsics) ==="
rm -f db8.db
$C feature_extractor --image_path frames8 --database_path db8.db \
  --ImageReader.single_camera 1 --ImageReader.camera_model SIMPLE_RADIAL \
  --ImageReader.default_focal_length_factor $FACTOR \
  --SiftExtraction.use_gpu 1 --SiftExtraction.max_image_size 1920

echo "=== [3/9] exhaustive matching (GPU) ==="
$C exhaustive_matcher --database_path db8.db --SiftMatching.use_gpu 1

echo "=== [4/9] mapper (focal+k1 pinned) ==="
rm -rf sparse8 && mkdir -p sparse8/0
$C mapper --database_path db8.db --image_path frames8 --output_path sparse8 \
  --Mapper.multiple_models 0 --Mapper.init_num_trials 500 --Mapper.min_num_matches 10 \
  --Mapper.ba_refine_focal_length 0 --Mapper.ba_refine_extra_params 0

echo "=== [5/9] undistort + stereo dirs (COLMAP 3.x won't create them!) ==="
rm -rf dense8 && mkdir -p dense8
$C image_undistorter --image_path frames8 --input_path sparse8/0 --output_path dense8/undist
mkdir -p dense8/undist/stereo/depth_maps dense8/undist/stereo/consistency_graphs

echo "=== [6/9] patch_match_stereo (HIGH quality: win4/samp12/iter5) ==="
$C patch_match_stereo --workspace_path dense8/undist \
  --PatchMatchStereo.max_image_size 1920 --PatchMatchStereo.gpu_index 0 \
  --PatchMatchStereo.window_radius 4 --PatchMatchStereo.num_samples 12 \
  --PatchMatchStereo.num_iterations 5

echo "=== [7/9] stereo_fusion (STRICT: reproj 2.0, minpix 6) ==="
$C stereo_fusion --workspace_path dense8/undist --output_path dense8/fused.ply \
  --StereoFusion.min_num_pixels 6 --StereoFusion.max_reproj_error 2.0

echo "=== [8/9] radius outlier removal ==="
python3 radius_filter.py dense8/fused.ply dense8/fused_clean.ply 5 12

echo "=== [9/9] web export + trajectory ==="
python3 downsample_ply.py dense8/fused_clean.ply web/dense_v2.ply 3000000 0.015
rm -rf sparse8/0_txt && mkdir -p sparse8/0_txt
$C model_converter --input_path sparse8/0 --output_path sparse8/0_txt --output_type TXT
python3 extract_traj.py sparse8/0_txt web/trajectory_v2.json

echo "=== DENSE_V2 PIPELINE COMPLETE ==="
ls -la dense8/fused.ply dense8/fused_clean.ply web/dense_v2.ply