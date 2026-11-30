#!/bin/bash
# launch_airhunt_flight.sh — 后台启动 airhunt_flight.sh 并立即返回
REPO=${AIRHUNT_REPO_ROOT:-/data/wjb/aerohub-pc-skill-rule-catalog}
M2=${AIRHUNT_RUN_DIR:-/data/wjb/airhunt-m2}
# 清掉上一轮可能残留的 flight 进程（防并发；拼接模式避免 pgrep 自匹配）
PAT='airhunt_'; PAT="${PAT}flight"
pgrep -f "$PAT" | grep -v $$ | xargs -r kill 2>/dev/null
sleep 1
rm -f "$M2/airhunt-flight-run.log"
setsid nohup bash "$REPO/deployment/airsim/demos/airhunt_cabinlake/airhunt_flight.sh" \
  > "$M2/airhunt-flight-run.log" 2>&1 < /dev/null &
LPID=$!
echo "BG_PID=$LPID"
sleep 3
kill -0 $LPID 2>/dev/null && echo 'ALIVE after 3s' || echo 'DIED early'
tail -5 "$M2/airhunt-flight-run.log" 2>/dev/null
