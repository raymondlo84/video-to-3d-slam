#!/bin/bash
# COLMAP 3.x with CORRECT iPhone intrinsics: 24mm equiv -> fx = 0.667*1920 = 1280px
set -x
cd ~/slam3d
C=$HOME/slam3d/env3/bin/colmap
$C feature_extractor --image_path frames --database_path dbfix.db \
  --ImageReader.single_camera 1 --ImageReader.default_focal_length_factor 0.667 \
  --SiftExtraction.use_gpu 1 --SiftExtraction.max_image_size 1920 || exit 1
$C sequential_matcher --database_path dbfix.db \
  --SiftMatching.use_gpu 1 --SequentialMatching.overlap 10 --SequentialMatching.quadratic_overlap 1 \
  --SequentialMatching.loop_detection 0 || exit 1
mkdir -p sparsefix/0
$C mapper --database_path dbfix.db --image_path frames --output_path sparsefix \
  --Mapper.multiple_models 0 --Mapper.init_num_trials 500 --Mapper.min_num_matches 10
echo "MAPPER_EXIT:$?"