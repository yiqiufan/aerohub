#!/usr/bin/env bash
set -euo pipefail
component="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
repo="$(git -C "$component" rev-parse --show-toplevel)"
logs="$repo/log/navrl/perception"
image="${NAVRL_BUILD_IMAGE:-sha256:abd544418551ff53623d58122150ff2e28b50fc9b51a7e22da7e4cce7d9bf49e}"
mkdir -p "$logs" "$component/workspace"
python3 "$component/tools/verify_source.py"
network=none
if [[ "${NAVRL_TEST_INFERENCE:-0}" == 1 ]]; then network=host; fi
docker run --rm --name "navrl-perception-verify-$$" --network "$network" \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
  -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 -e NAVRL_TEST_INFERENCE="${NAVRL_TEST_INFERENCE:-0}" \
  -v "$component/ros2_adapter/native:/native:ro" \
  -v "$component/ros2_adapter/bridge:/bridge:ro" \
  -v "$component/workspace:/workspace" -v "$logs:/build-log" \
  -v "$component/tools/test_perception_consumption.py:/test.py:ro" \
  -v "$component/tools/test_calculation_services.py:/calculation_faults.py:ro" \
  -v "$component/tools/test_raycaster_endpoint.cpp:/raycaster_test.cpp:ro" -w /workspace \
  --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    colcon --log-base /build-log/colcon build \
      --base-paths /native/onboard_detector /native/map_manager /native/navigation_runner \
      --build-base build-perception --install-base install-perception --executor sequential \
      --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    source /workspace/install-perception/local_setup.bash
    if [[ "${NAVRL_TEST_INFERENCE:-0}" == 1 ]]; then source /workspace/install-inference/local_setup.bash; fi
    g++ -std=c++17 -I/native/map_manager/include -I/usr/include/eigen3 \
      /raycaster_test.cpp /native/map_manager/include/map_manager/raycast/raycast.cpp -o /tmp/raycaster_test
    /tmp/raycaster_test > /build-log/raycaster.json
    /workspace/install-perception/map_manager/lib/map_manager/occupancy_map_node \
      --ros-args --params-file /native/map_manager/cfg/map_param.yaml \
      -p depth_image_topic:=/navrl_test/depth -p pose_topic:=/navrl_test/pose -p use_sim_time:=true \
      -p map_size:="[10.0,10.0,3.0]" -p local_map_size:="[5.0,5.0,3.0]" \
      >/build-log/map.log 2>&1 & map_pid=$!
    /workspace/install-perception/onboard_detector/lib/onboard_detector/dynamic_detector_node \
      --ros-args --params-file /native/onboard_detector/cfg/dynamic_detector_param.yaml \
      -p depth_image_topic:=/navrl_test/depth -p pose_topic:=/navrl_test/pose -p use_sim_time:=true \
      >/build-log/detector.log 2>&1 & detector_pid=$!
    safety_pid=""
    if [[ "${NAVRL_TEST_INFERENCE:-0}" == 1 ]]; then
      /workspace/install-perception/navigation_runner/lib/navigation_runner/safe_action_node \
        --ros-args -p time_horizon:=2.0 -p min_height:=0.7 -p max_height:=1.3 \
        -p safety_distance:=0.3 >/build-log/safety.log 2>&1 & safety_pid=$!
    fi
    trap "kill $map_pid $detector_pid $safety_pid 2>/dev/null || true" EXIT
    python3 /test.py --sim-clock > /build-log/result.json
    if [[ "${NAVRL_TEST_INFERENCE:-0}" == 1 ]]; then
      python3 /calculation_faults.py > /build-log/calculation-faults.json
    fi
  ' > "$logs/check.log" 2>&1
cat "$logs/result.json"
