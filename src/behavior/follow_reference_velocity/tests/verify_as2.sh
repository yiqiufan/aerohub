#!/usr/bin/env bash
set -euo pipefail
component="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
repo="$(git -C "$component" rev-parse --show-toplevel)"
logs="$repo/log/navrl/velocity-behavior"
image="${NAVRL_BUILD_IMAGE:-sha256:abd544418551ff53623d58122150ff2e28b50fc9b51a7e22da7e4cce7d9bf49e}"
mkdir -p "$component/workspace" "$logs"
docker run --rm --name "navrl-velocity-as2-$$" --network none \
  -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e ROS_DOMAIN_ID=185 -e ROS_LOCALHOST_ONLY=1 \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  -v "$repo/src/tool/system/motion_resource:/motion-resource:ro" \
  -v "$component:/source:ro" -v "$component/workspace:/work" -v "$logs:/build-log" -w /work \
  --entrypoint /bin/bash "$image" -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /root/aerostack2_ws/install/setup.bash
    trap "chown -R $HOST_UID:$HOST_GID /work /build-log" EXIT
    cp -r /motion-resource /tmp/motion-resource
    colcon --log-base /build-log/plugin-build build --base-paths /tmp/motion-resource /source --executor sequential \
      --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
    source /work/install/local_setup.bash
    ctest --test-dir build/uav_follow_reference_velocity --output-on-failure
    ros2 run uav_follow_reference_velocity plugin_load_test
    python3 /source/tests/interface_smoke.py > /build-log/interface-enabled.log 2>&1
    python3 /source/tests/interface_smoke.py --disabled > /build-log/interface-disabled.log 2>&1
    python3 /source/tests/authority_integration.py > /build-log/authority-integration.log 2>&1
    for run in 1 2 3; do
      python3 /source/tests/authority_integration.py > "/build-log/authority-repeat-$run.log" 2>&1
    done
  ' > "$logs/verify-as2.log" 2>&1
cat "$logs/interface-enabled.log" "$logs/interface-disabled.log" "$logs/authority-integration.log"
