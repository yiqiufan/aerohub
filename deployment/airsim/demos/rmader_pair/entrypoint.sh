#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/px4_ws/install/setup.bash
source /root/aerostack2_ws/install/setup.bash
source /opt/rmader/local_setup.bash
source /opt/rmader-aerohub/local_setup.bash
exec "$@"
