#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /opt/aerostack2_ws/install/setup.bash
source /opt/uav_execution_ws/install/setup.bash
source /opt/avoid-mpc/ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
if [[ "$1" == "compute" ]]; then
  shift
  exec python3 /opt/avoid-mpc/runtime/compute.py "$@"
fi
exec "$@"
