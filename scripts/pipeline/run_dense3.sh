#!/bin/bash
# Dense MVS for corrected-calibration model (sparsefix3), fast settings
set -x
cd ~/slam3d
C=$HOME/slam3d/env3/bin/colmap
MODEL=${1:-sparsefix3/0}
mkdir -p dense3/undist
$C image_undistorter --image_path frames --input_path $MODEL \
  --output_path dense3/undist || exit 1
mkdir -p dense3/undist/stereo/depth_maps dense3/undist/stereo/consistency_graphs
$C patch_match_stereo --workspace_path dense3/undist \
  --PatchMatchStereo.max_image_size 1920 --PatchMatchStereo.gpu_index 0 \
  --PatchMatchStereo.window_radius 3 --PatchMatchStereo.num_samples 8 \
  --PatchMatchStereo.num_iterations 4 || exit 1
$C stereo_fusion --workspace_path dense3/undist --output_path dense3/fused.ply \
  --StereoFusion.min_num_pixels 5 --StereoFusion.max_reproj_error 3.0 || exit 1
ls -la dense3/fused.ply
echo "DENSE3_EXIT:$?"