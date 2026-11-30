#!/usr/bin/env bash
set -euo pipefail
component="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
repo="$(git -C "$component" rev-parse --show-toplevel)"
image="${NAVRL_BUILD_IMAGE:-sha256:abd544418551ff53623d58122150ff2e28b50fc9b51a7e22da7e4cce7d9bf49e}"
workspace="$component/workspace"
logs="$repo/log/navrl/native-safety"
mkdir -p "$workspace" "$logs"
python3 "$component/tools/verify_source.py"
# Development builds use a component-owned overlay, not a delivery container.
docker run --rm --name "navrl-native-verify-$$" --network none \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
  -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 \
  -v "$component/upstream:/upstream:ro" \
  -v "$component/ros2_adapter/native/navigation_runner:/native:ro" \
  -v "$component/tools/check_safe_action_baseline.py:/check.py:ro" \
  -v "$component/tools/check_obstacle_baseline.py:/obstacles.py:ro" \
  -v "$component/tools/check_checked_action.py:/checked.py:ro" \
  -v "$workspace:/workspace" -v "$logs:/build-log" -w /workspace \
  --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    g++ -std=c++17 -O2 -I/native/include /native/tests/response_plane_test.cpp -o /tmp/navrl-response-test
    /tmp/navrl-response-test > /build-log/response-plane.log
    colcon --log-base /build-log/dependencies build \
      --base-paths /upstream/ros2/onboard_detector /upstream/ros2/map_manager \
      --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    source /workspace/install/local_setup.bash
    colcon --log-base /build-log/native build --base-paths /native \
      --build-base build-native --install-base install-native --executor sequential \
      --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    source /workspace/install-native/local_setup.bash
    /workspace/install-native/navigation_runner/lib/navigation_runner/safe_action_node \
      --ros-args -p time_horizon:=2.0 -p min_height:=0.7 -p max_height:=1.3 \
      -p safety_distance:=0.3 >/build-log/service.log 2>&1 &
    pid=$!
    trap "kill $pid 2>/dev/null || true" EXIT
    python3 /check.py --require-bounds --check-invalid > /build-log/green.json
    python3 /obstacles.py > /build-log/obstacles.json
    python3 /checked.py > /build-log/checked.json
  ' > "$logs/verify.log" 2>&1
cat "$logs/green.json"
