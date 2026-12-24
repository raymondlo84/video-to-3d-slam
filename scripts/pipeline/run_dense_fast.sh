#!/bin/bash
# Dense MVS - fast settings (window_radius 3, num_samples 8) for visualization-grade cloud
set -x
cd ~/slam3d
C=$HOME/slam3d/env3/bin/colmap
$C patch_match_stereo --workspace_path dense/undist \
  --PatchMatchStereo.max_image_size 1920 --PatchMatchStereo.gpu_index 0 \
  --PatchMatchStereo.window_radius 3 --PatchMatchStereo.num_samples 8 \
  --PatchMatchStereo.num_iterations 4 || exit 1
$C stereo_fusion --workspace_path dense/undist --output_path dense/fused.ply \
  --StereoFusion.min_num_pixels 5 --StereoFusion.max_reproj_error 3.0 || exit 1
ls -la dense/fused.ply
echo "DENSE_EXIT:$?"