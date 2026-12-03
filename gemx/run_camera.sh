#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
export PATH="$PWD/.venv/bin:$PATH"
mkdir -p ../outputs/gemx/camera
python - <<'PY'
import cv2,time
c=cv2.VideoCapture(0)
if not c.isOpened(): raise RuntimeError('Cannot open camera 0')
c.set(3,640);c.set(4,480)
w=None;start=time.monotonic()
while time.monotonic()-start<6:
    ok,frame=c.read()
    if not ok: raise RuntimeError('Camera read failed')
    if w is None:
        w=cv2.VideoWriter('../outputs/gemx/camera/input.mp4',cv2.VideoWriter_fourcc(*'mp4v'),30,(frame.shape[1],frame.shape[0]))
    w.write(frame)
c.release();w.release()
PY
gem-infer motion-video --task body --input ../outputs/gemx/camera/input.mp4 --config docs/configs/body_video_native77.yaml --device cuda --camera-mode static --postprocess --soma-assets assets/soma --output ../outputs/gemx/camera/motion.pt --render-dir ../outputs/gemx/camera/render --render-width 640
