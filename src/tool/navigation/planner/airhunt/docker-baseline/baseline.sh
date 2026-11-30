#!/usr/bin/env bash
# AirHunt Docker 离线基线容器内入口。
# 三阶段：env | build | smoke。bind-mount 约定（WORK=/work，MAMBA_ROOT_PREFIX 也在 /work）：
#   /mnt/airhunt-src(RO)   -> 宿主 AirHunt 克隆（CRLF，克隆到 /work/airhunt 得到 LF 树）
#   /mnt/baseline(RO)      -> 本目录（Dockerfile 已 copy 到此挂载点）
#   /work(RW)              -> 宿主工作目录（conda env + build + logs）
set -euo pipefail

SRC=/mnt/airhunt-src
BASELINE=/mnt/baseline
WORK=/work
ENV_PREFIX="$WORK/env"
MAMBA_ROOT_PREFIX="$WORK/mamba-root"
export MAMBA_ROOT_PREFIX
export PIP_NO_CACHE_DIR=1

need_mount() { [[ -d "$1" ]] || { echo "missing mount: $1" >&2; exit 2; }; }
df_free() { df -h "$WORK" 2>/dev/null || df -h /; }
snap_disk() { echo "$(date +%H%M%S) $(df_free | awk 'NR==2{print $4}')" >> "$WORK/logs/disk-snap.txt" 2>/dev/null || true; }

stage_env() {
  need_mount "$SRC"
  mkdir -p "$WORK/logs"
  snap_disk
  echo "ENV_START $(date)" | tee -a "$WORK/logs/env-create.log"
  micromamba create -y -p "$ENV_PREFIX" -f "$SRC/environment.yml" |& tee -a "$WORK/logs/env-create.log"
  snap_disk
  micromamba clean -a -y |& tee -a "$WORK/logs/env-create.log"
  snap_disk
  "$ENV_PREFIX/bin/python" --version | tee -a "$WORK/logs/env-create.log"
  echo "ENV_OK" | tee -a "$WORK/logs/env-create.log"
  df_free | tee -a "$WORK/logs/env-create.log"
}

stage_build() {
  need_mount "$SRC"; need_mount "$BASELINE"
  rm -rf "$WORK/airhunt/build" "$WORK/airhunt/devel"
  mkdir -p "$WORK/logs"
  if [[ ! -d "$WORK/airhunt/.git" ]]; then
    git clone "$SRC" "$WORK/airhunt" |& tee "$WORK/logs/build-git-clone.log"
  else
    echo "airhunt clone already present, reusing" | tee -a "$WORK/logs/build-git-clone.log"
  fi
  echo "BUILD_START $(date)" | tee -a "$WORK/logs/catkin-build.log"
  micromamba run -p "$ENV_PREFIX" bash -c '
    set -euo pipefail
    cd /work/airhunt
    catkin config --extend /work/env \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
                   -DPYTHON_EXECUTABLE=/work/env/bin/python \
                   -DCATKIN_ENABLE_TESTING=OFF |& tee -a /work/logs/catkin-build.log
    catkin build --no-status -j 4 |& tee -a /work/logs/catkin-build.log
    test -f devel/setup.bash && echo BUILD_OK | tee -a /work/logs/catkin-build.log
  '
  test -f "$WORK/airhunt/devel/setup.bash"
  echo "BUILD_DONE $(date)" | tee -a "$WORK/logs/catkin-build.log"
}

stage_smoke() {
  need_mount "$SRC"; need_mount "$BASELINE"
  [[ -f "$WORK/airhunt/devel/setup.bash" ]] || { echo "devel missing, run build first"; exit 2; }
  mkdir -p "$WORK/logs"
  echo "SMOKE_START $(date)" | tee -a "$WORK/logs/ros-smoke.log"
  micromamba run -p "$ENV_PREFIX" bash -c "
    set -euo pipefail
    source /work/airhunt/devel/setup.bash
    roscore >/work/logs/roscore.log 2>&1 &
    ROS_PID=\$!
    for i in \$(seq 1 60); do (echo >/dev/tcp/127.0.0.1/11311) 2>/dev/null && break; sleep 1; done
    echo ROSCORE_UP >> /work/logs/ros-smoke.log
    rosnode list | tee /work/logs/nodes-core.txt
    roslaunch --nodes /mnt/airhunt-src/configs/navigation.launch | tee /work/logs/roslaunch-parse.txt
    timeout 90 roslaunch /mnt/airhunt-src/configs/navigation.launch >> /work/logs/roslaunch-90s.log 2>&1 || true
    rosnode list | tee /work/logs/nodes-after-90s.txt
    kill \$ROS_PID 2>/dev/null || true
    echo SMOKE_DONE >> /work/logs/ros-smoke.log
  "
  echo "SMOKE_DONE $(date)" | tee -a "$WORK/logs/ros-smoke.log"
}

usage() {
  cat <<'EOF'
AirHunt docker-baseline (inside container). Mount:
  -v "<host>/AirHunt:/mnt/airhunt-src:ro" \
  -v "<host>/workdir:/work" \
  -v "<host>/baseline-dir:/mnt/baseline:ro"
  --gpus all   # GPU passthrough (optional, not needed for baseline build)

baseline.sh env    create conda env from upstream environment.yml
baseline.sh build  LF clone + catkin build (-j4)
baseline.sh smoke  roscore + roslaunch parse + timed roslaunch 90s
EOF
}

case "${1:-}" in
  env)   stage_env ;;
  build) stage_build ;;
  smoke) stage_smoke ;;
  *) usage; exit 1 ;;
esac
