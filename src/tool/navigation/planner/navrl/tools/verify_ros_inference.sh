#!/usr/bin/env bash
# Development-only CPU encoder + DDS/HTTP/real CUDA harness; no vehicle connection.
set -euo pipefail
component="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
repo="$(git -C "$component" rev-parse --show-toplevel)"
model="$repo/src/basic_function/inference/models/navrl"
logs="$repo/log/navrl/ros-inference"
workspace="$component/workspace"
image="${NAVRL_BUILD_IMAGE:-sha256:abd544418551ff53623d58122150ff2e28b50fc9b51a7e22da7e4cce7d9bf49e}"
mkdir -p "$logs" "$workspace"
python3 "$component/tools/verify_source.py"
PYTHONDONTWRITEBYTECODE=1 "$model/.venv/bin/python" "$component/tools/test_observation.py" > "$logs/observation.json"
docker run --rm --name "navrl-inference-build-$$" --network none \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
  -v "$repo/src/basic_function/inference/interfaces:/interfaces:ro" \
  -v "$repo/src/basic_function/inference/ros2_adapter:/adapter-source:ro" \
  -v "$workspace:/workspace" -v "$logs:/build-log" -w /workspace \
  --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    cp -r /adapter-source /tmp/adapter
    colcon --log-base /build-log/colcon build --base-paths /interfaces /tmp/adapter \
      --build-base build-inference --install-base install-inference --executor sequential \
      --cmake-args -DBUILD_TESTING=OFF
  ' > "$logs/build.log" 2>&1
cd "$model"
NAVRL_DEVICE=cuda PYTHONDONTWRITEBYTECODE=1 "$model/.venv/bin/python" -m uvicorn \
  serve:app --host 127.0.0.1 --port 18081 > "$logs/worker.log" 2>&1 &
worker_pid=$!
trap 'kill "$worker_pid" 2>/dev/null || true; wait "$worker_pid" 2>/dev/null || true' EXIT
# Fail if this harness cannot own the port; never attach to another worker silently.
python3 - <<'PY'
import time
from urllib.request import ProxyHandler,build_opener
opener=build_opener(ProxyHandler({}))
for _ in range(100):
    try:
        with opener.open('http://127.0.0.1:18081/health/ready',timeout=.5) as response:
            if response.status == 200: break
    except OSError: pass
    time.sleep(.1)
else: raise SystemExit('NavRL worker readiness timed out')
PY
sleep 1
kill -0 "$worker_pid"
docker run --rm --name "navrl-inference-check-$$" --network host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 \
  -v "$workspace:/workspace:ro" -v "$component/tools/test_ros_inference.py:/test.py:ro" \
  --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /workspace/install-inference/local_setup.bash
    python3 /test.py
  ' > "$logs/result.json" 2> "$logs/stderr.log"
cat "$logs/result.json"

if [[ "${NAVRL_SENSOR_CHAIN:-0}" == 1 ]]; then
  NAVRL_TEST_INFERENCE=1 bash "$component/tools/verify_perception.sh"
fi
