#!/usr/bin/env bash
# Download C-Fast-FoundationStereo (the commercially licensed Fast-FoundationStereo
# weights, bp2, 8 iterations) as ONNX with dynamic H/W, and build a 960x576 FP16
# TensorRT engine for `ros2 launch alfie_depth depth.launch.py model:=fast_foundationstereo`.
# Run as your normal user with the GPU otherwise idle (GR00T server stopped).
#
# Licence: NVIDIA Open Model Agreement (commercial and non-commercial use),
#   https://huggingface.co/nvidia/c-fast-foundationstereo
# Not the NVlabs/Fast-FoundationStereo research code (research-only licence);
# nothing from that repo is used here.
#
# Inputs left_image / right_image [1,3,H,W] float32, ImageNet-normalised outside
# the graph (mean 123.675/116.28/103.53, std 58.395/57.12/57.375); output
# disparity [1,1,H,W] float32 in pixels. H and W must be multiples of 32.
set -euo pipefail

ISAAC_ROS_WS="${ISAAC_ROS_WS:-$HOME/isaac_ros}"
DIR="$ISAAC_ROS_WS/isaac_ros_assets/models/fast_foundationstereo"
ONNX=c_fast_foundationstereo_bp2_dynhw.onnx
ENGINE=fast_foundationstereo_576x960.engine
URL="https://huggingface.co/nvidia/c-fast-foundationstereo/resolve/main/onnx/c_fast_foundationstereo_bp2_dynbatch_dynhw.onnx"
TRTEXEC="${TENSORRT_COMMAND:-/usr/src/tensorrt/bin/trtexec}"
SHAPE=1x3x576x960

mkdir -p "$DIR"
if [[ ! -f "$DIR/$ONNX" ]]; then
    curl -fL --retry 3 -o "$DIR/$ONNX.part" "$URL"
    mv "$DIR/$ONNX.part" "$DIR/$ONNX"
fi

if [[ ! -s "$DIR/$ENGINE" ]]; then
    "$TRTEXEC" --onnx="$DIR/$ONNX" --saveEngine="$DIR/$ENGINE" --fp16 \
        --memPoolSize=workspace:8192 \
        --minShapes=left_image:$SHAPE,right_image:$SHAPE \
        --optShapes=left_image:$SHAPE,right_image:$SHAPE \
        --maxShapes=left_image:$SHAPE,right_image:$SHAPE \
        2>&1 | tee "$DIR/trtexec_build.log"
fi
ls -la "$DIR"
