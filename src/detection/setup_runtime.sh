#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/jazzy/setup.bash

/usr/bin/python3 -m venv --system-site-packages --without-pip "$here/.venv"
if ! "$here/.venv/bin/python" -m pip --version >/dev/null 2>&1; then
    /usr/bin/python3 -m venv --system-site-packages "$here/.venv"
fi
pip_args=()
if [[ $# -gt 0 ]]; then
    pip_args=(--no-index --find-links "$1")
elif [[ -d "$here/arm64-wheels" ]]; then
    pip_args=(--no-index --find-links "$here/arm64-wheels")
fi
"$here/.venv/bin/python" -m pip install --ignore-installed "${pip_args[@]}" -r "$here/requirements.txt"
"$here/.venv/bin/python" -c 'import cv2, cv_bridge, numpy, onnxruntime, rclpy; print("OpenCV", cv2.__version__, "NumPy", numpy.__version__, "ONNX Runtime", onnxruntime.__version__)'
