#!/bin/bash
# COLMAP 3.x pipeline: sequential matching + classic incremental mapper
set -x
cd ~/slam3d
C=$HOME/slam3d/env3/bin/colmap
$C feature_extractor --image_path frames --database_path db3x.db \
  --ImageReader.single_camera 1 --SiftExtraction.use_gpu 1 --SiftExtraction.max_image_size 1920 || exit 1
$C sequential_matcher --database_path db3x.db \
  --SiftMatching.use_gpu 1 --SequentialMatching.overlap 10 --SequentialMatching.quadratic_overlap 1 \
  --SequentialMatching.loop_detection 0 || exit 1
mkdir -p sparse3x/0
$C mapper --database_path db3x.db --image_path frames --output_path sparse3x \
  --Mapper.multiple_models 0 --Mapper.init_num_trials 500 --Mapper.min_num_matches 10
echo "MAPPER_EXIT:$?"