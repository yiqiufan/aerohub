#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /root/aerostack2_ws/install/setup.bash
source /opt/navrl_ws/install/setup.bash
if [[ "${1:-compute}" == compute ]]; then
  exec python3 /opt/navrl_app/compute.py
else
  exec "$@"
fi
