#!/bin/bash
# airhunt_verify.sh — 飞行后验收摘要（从 proxy-status.json + result.json 判阅）
# 判据与 M2 绿飞（m2-flight2-55739bcb）一致。
set -o pipefail
M2=${AIRHUNT_RUN_DIR:-/data/wjb/airhunt-m2}
ASSETS=${AIRHUNT_ASSETS:-/data/wjb/airhunt-assets}
PS=$M2/status/proxy-status.json
LATEST=$(ls -1dt "$ASSETS"/outputs/navigation-* 2>/dev/null | head -1)
echo "LATEST=$LATEST"
echo "PS=$PS"
[ -f "$PS" ] && head -c 600 "$PS" || echo 'proxy-status.json not found'
echo
echo '=== PASS GATES ==='
python3 - "$PS" "$LATEST/result.json" <<'EOF'
import json, sys
ps = json.load(open(sys.argv[1])) if sys.argv[1] else {}
rj = json.load(open(sys.argv[2])) if len(sys.argv) > 2 and sys.argv[2] else {}
checks = {
    'proxy_state=LAND': ps.get('state') == 'LAND',
    'dispatches>0': (ps.get('stats', {}).get('dispatches', 0) or 0) > 0,
    'final_dispatched': bool(ps.get('final_dispatched')),
    'land_started': bool(ps.get('land_started')),
    'completed': rj.get('completed', rj.get('success', False)),
    'sim_clock_present': (ps.get('sim_clock') or {}).get('t') is not None,
    'sim_clock_fresh': ((ps.get('sim_clock') or {}).get('age') or 999) < 2.0,
}
for k, v in checks.items():
    print(('PASS' if v else 'FAIL'), k)
# additional facts
print('dispatches=', ps.get('stats', {}).get('dispatches'))
print('rejected=', ps.get('stats', {}).get('rejected'))
print('active_tid=', ps.get('active_tid'))
print('revision=', ps.get('revision'))
print('error=', ps.get('error'))
print('land_error=', ps.get('land_error'))
print('disarmed=', ps.get('disarmed'))
print('disarm_skipped=', ps.get('disarm_skipped'))
print('flight_done=', ps.get('flight_done'))
EOF
