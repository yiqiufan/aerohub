#!/bin/bash
# airhunt_flight.sh — AirHunt 仓库树全栈一键编排（真实飞行侧，repo-ized）
# 上游版本：M2 飞行日脚本（服务器 /data/wjb/airhunt-m2/m2-flight.sh，绿飞证据
#   /data/wjb/airhunt-m2/evidence/m2-flight2-55739bcb/）。差异只有路径来源：
#   仓库树 = AIRHUNT_REPO_ROOT（catalog checkout，含 upstream 子模块与 demo 编排），
#   AS2 侧文件（as2/run.py、config/as2、fleet.yaml）与 proxy/relay 均从仓库树读。
# 执行环境铁律：零镜像构建、零 flowpilot-runner:v1 依赖。
#   底座 = onboard_computer:v0.1.2（现成镜像，含 /opt/ros/humble + /root/aerostack2_ws）
#   ROS2 编译产物 = 宿主 ROS2 合成 ws（AIRHUNT_ROS2_WS，挂载复用）
# Phase A: AirSimNH(fresh userdir, :10) + vehicle(ESTAB 4780) + sensor
# Phase B: AS2 compute 容器（as2/run.py，follow_path 后端）→ 等 follow action
# Phase C: /clock 硬门 + proxy client（TCP 28502，K12 现算 origin）
# Phase D: ROS1 栈 airhunt_launch.py（micromamba 咒语 + .env + M2_INIT_* 交叉校验）
# Phase E: 轮询 result.json + proxy-status + relay segments，打验收摘要
set -o pipefail

REPO=${AIRHUNT_REPO_ROOT:-/data/wjb/aerohub-pc-skill-rule-catalog}
RWS=${AIRHUNT_ROS2_WS:-/home/wjb/flowpilot-task-20261124/ros_ws-pr-20261125}
# ROS1 catkin ws（devel 空间，Phase D launcher 用；13 上游包+adapter 软链仓库树）
WS1=${AIRHUNT_WS:-/data/wjb/airhunt-ws}
ASSETS=${AIRHUNT_ASSETS:-/data/wjb/airhunt-assets}
BIN=${AIRHUNT_AIRSIM_BIN:-/srv/aerohub/software/airsim/1.8.1/AirSimNH/LinuxNoEditor/AirSimNH/Binaries/Linux/AirSimNH}
M2=${AIRHUNT_RUN_DIR:-/data/wjb/airhunt-m2}
OUT=$M2/runs/repo-$(date +%Y%m%d-%H%M%S)
DEMO=$REPO/deployment/airsim/demos/airhunt_cabinlake
ADPC=/repo/src/tool/navigation/planner/airhunt/ros2_adapter/airhunt_exec_adapter
SH=${AIRHUNT_SUDO:-/home/wjb/flowpilot-task-20261124/incoming/arrival-exit-review/bin/sudo}
VEH=wjb-fppr1125-vehicle
SEN=wjb-fppr1125-sensor
CMP=wjb-repo-compute
PRX=wjb-repo-proxy
SRC2="set +u; source /opt/ros/humble/setup.bash; source /root/aerostack2_ws/install/setup.bash; if [[ -f /opt/px4_ws/install/setup.bash ]]; then source /opt/px4_ws/install/setup.bash; fi; source $RWS/install/setup.bash; set -u;"

CASE=repo-flight
mkdir -p "$OUT" "$M2/status"
echo "REPO=$REPO"
echo "OUT=$OUT"

echo "===== PHASE A: AirSimNH + vehicle + sensor ====="
$SH -n docker rm -f $CMP $PRX >/dev/null 2>&1 || true
$SH -n docker stop $VEH $SEN >/dev/null 2>&1 || true
sleep 2
pkill -KILL -x AirSimNH 2>/dev/null || true
sleep 12
pgrep -x AirSimNH >/dev/null && { echo 'AirSimNH still alive'; exit 91; }
echo 'AirSimNH down'
cd /home/wjb
DISPLAY=:10 nohup "$BIN" AirSimNH -windowed -ResX=640 -ResY=360 -vulkan -nosound -NoMouseCapture \
  -settings="$DEMO/settings.json" -userdir="$OUT/user-$CASE" \
  > "$OUT/airsimnh.log" 2>&1 &
ASPID=$!
ok=0
for i in $(seq 1 20); do
  kill -0 $ASPID 2>/dev/null || break
  if [ $i -ge 6 ]; then ok=1; break; fi
  sleep 2
done
if [ "$ok" != 1 ]; then echo 'AirSimNH died'; tail -20 "$OUT/airsimnh.log"; exit 91; fi
sleep 10
pgrep -x AirSimNH >/dev/null || { echo 'AirSimNH died during settle'; exit 91; }
echo "AirSimNH stable pid=$(pgrep -x AirSimNH | head -1)"
$SH -n docker start $VEH >/dev/null
ok=0
for i in $(seq 1 45); do
  if ss -tnp 2>/dev/null | grep -qE 'ESTAB.*:4780 '; then ok=1; echo "PX4 ESTAB after $((i*2))s"; break; fi
  sleep 2
done
if [ "$ok" != 1 ]; then echo 'NO 4780 ESTAB'; exit 92; fi
$SH -n docker start $SEN >/dev/null
$SH -n docker start wjb-fppr1125-clock >/dev/null 2>&1
sleep 5
$SH -n docker ps --filter name=wjb-fppr1125 --format '{{.Names}} {{.Status}}'

echo "===== PHASE B: AS2 compute (repo as2/run.py, follow_path) ====="
$SH -n docker run -d --init --network host --name $CMP \
  -e ROS_DOMAIN_ID=187 \
  -e AIRSIM_HOST=127.0.0.1 -e AIRSIM_RPC_PORT=45471 \
  -e AS2_CONFIG_FILE=/repo/deployment/airsim/config/as2/config.yaml \
  -e AS2_FLEET_FILE=/repo/deployment/airsim/demos/airhunt_cabinlake/fleet.yaml \
  -e AS2_EXECUTION_BACKEND=follow_path \
  -e AS2_TIMED_ACCELERATION_CONTINUITY_TOLERANCE=0.5 \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$REPO":/repo:ro \
  -v "$RWS":"$RWS":ro \
  --entrypoint bash onboard_computer:v0.1.2 -lc "$SRC2 exec python3 /repo/deployment/airsim/as2/run.py" \
  > /dev/null || { echo 'compute run failed'; exit 93; }
sleep 8
$SH -n docker ps --filter name=$CMP --format '{{.Names}} {{.Status}}'
ok=0
for i in $(seq 1 45); do
  if ! $SH -n docker ps --filter name=$CMP --format '{{.Status}}' | grep -q Up; then
    echo 'compute died'; $SH -n docker logs --tail 20 $CMP; exit 93
  fi
  if $SH -n docker exec $CMP bash -lc "$SRC2 ros2 action list 2>/dev/null" | grep -qi follow; then
    ok=1; echo "follow action up after $((i*2))s"; break
  fi
  sleep 2
done
if [ "$ok" != 1 ]; then echo 'NO follow action server'; $SH -n docker logs --tail 30 $CMP; exit 93; fi

echo "===== PHASE C: /clock gate + proxy client (repo scripts) ====="
K12=$(python3 - "$REPO" <<'PY'
import json, math, sys
ep = json.load(open(sys.argv[1] + '/src/tool/navigation/planner/airhunt/upstream/examples/cabinlake_umbrella/episode.json', encoding='utf-8-sig'))
x, y, z = ep['start_position']; qx, qy, qz, qw = ep['start_rotation']
yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
print('%.6f %.6f %.6f %.6f' % (y, x, -z, math.pi / 2 - yaw))
PY
)
read IX IY IZ IYAW <<< "$K12"
echo "K12: init_x=$IX init_y=$IY init_z=$IZ init_yaw=$IYAW"
CLOCKLINE=$($SH -n docker exec $CMP bash -lc "$SRC2 timeout 6 ros2 topic echo /clock --once 2>/dev/null" | head -2)
if [ -z "$CLOCKLINE" ]; then
  echo 'CLOCK GATE FAIL: no /clock data — AS2 use_sim_time stack would freeze'
  exit 95
fi
echo "CLOCK GATE PASS (/clock flowing: $(echo $CLOCKLINE | head -c 60))"
$SH -n docker run -d --init --network host --name $PRX \
  -e ROS_DOMAIN_ID=187 -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$REPO":/repo:ro \
  -v "$M2":/m2 \
  -v "$RWS":"$RWS":ro \
  --entrypoint bash onboard_computer:v0.1.2 \
  -lc "$SRC2 exec python3 $ADPC/scripts/as2_exec_proxy.py --ros-args -p init_x:=$IX -p init_y:=$IY -p mission_timeout:=900.0 -p status_file:=/m2/status/proxy-status.json" \
  > /dev/null || { echo 'proxy run failed'; exit 96; }
ok=0
for i in $(seq 1 30); do
  if ss -tln 2>/dev/null | grep -q ':28502 '; then ok=1; echo "proxy 28502 up after $((i*2))s"; break; fi
  if ! $SH -n docker ps --filter name=$PRX --format '{{.Status}}' | grep -q Up; then
    echo 'proxy died'; $SH -n docker logs --tail 20 $PRX; exit 96
  fi
  sleep 2
done
if [ "$ok" != 1 ]; then echo 'proxy 28502 timeout'; $SH -n docker logs --tail 30 $PRX; exit 96; fi

echo "===== PHASE D: ROS1 stack (repo airhunt_launch.py) ====="
RT=${AIRHUNT_RUNTIME:-/data/wjb/airhunt-runtime/.runtime}
export PATH="$RT/bin:$PATH"
source "$RT/setup.bash"
command -v python3 >/dev/null 2>&1 || { echo 'PY_NOT_FOUND'; exit 127; }
python3 -c 'import airsim' 2>/dev/null || { echo 'airsim import fail'; exit 1; }
cd "$ASSETS"
set -a; source .env; set +a
export AIRHUNT_REPO_ROOT=$REPO AIRHUNT_WS=$WS1 AIRHUNT_ASSETS=$ASSETS AIRHUNT_AIRSIM_BIN=$BIN
export M2_INIT_X=$IX M2_INIT_Y=$IY M2_INIT_Z=$IZ M2_INIT_YAW=$IYAW
nohup python3 "$DEMO/airhunt_launch.py" --timeout 360 > "$OUT/launch.log" 2>&1 &
LPID=$!
echo "launcher pid=$LPID"
sleep 20
kill -0 $LPID 2>/dev/null || { echo 'launcher died early'; tail -30 "$OUT/launch.log"; exit 97; }
echo 'launcher alive after 20s'

echo "===== PHASE E: poll launcher ====="
for i in $(seq 1 90); do
  kill -0 $LPID 2>/dev/null || break
  if [ $i -eq 90 ]; then
    echo 'LAUNCHER TIMEOUT 15min; sending SIGINT'
    kill -INT $LPID 2>/dev/null
    sleep 30
    kill -KILL $LPID 2>/dev/null
  fi
  sleep 10
done
wait $LPID 2>/dev/null
LRC=$?
echo "launcher rc=$LRC"
LATEST=$(ls -1dt "$ASSETS"/outputs/navigation-* 2>/dev/null | head -1)
echo "OUTDIR=$LATEST"
python3 - "$LATEST/result.json" <<'EOF'
import json, sys
try:
    r = json.load(open(sys.argv[1], encoding='utf-8-sig'))
    for k in ('completed', 'elapsed_s', 'elapsed', 'path_length_m', 'path_length'):
        if k in r:
            print(k, '=', r[k])
    print('final_pose =', r.get('final_pose_ned', r.get('final_pose')))
except Exception as e:
    print('result read fail:', e)
EOF
echo '--- proxy status ---'
head -c 600 "$M2/status/proxy-status.json" 2>/dev/null
echo
echo '--- relay segments ---'
grep -c 'segment closed' "$LATEST/planner.log" 2>/dev/null || true
tail -3 "$OUT/launch.log" 2>/dev/null
echo "AIRHUNT-FLIGHT-DONE rc=$LRC OUT=$OUT"
