#!/usr/bin/env bash
set -euo pipefail
model_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd "$model_dir/../../../../.." && pwd)"
case "${1:-}" in
  "") ;;
  --check-cuda) ;;
  *) echo "Usage: bash $0 [--check-cuda]" >&2; exit 2 ;;
esac
if (( $# > 1 )); then echo "Too many arguments" >&2; exit 2; fi
python3 "$repo_dir/src/tool/navigation/planner/navrl/tools/verify_source.py"
export UV_PROJECT_ENVIRONMENT="$model_dir/.venv"
uv sync --locked --project "$model_dir"
cd "$model_dir"
export PYTHONDONTWRITEBYTECODE=1
if [[ "${1:-}" == --check-cuda ]]; then
  NAVRL_DEVICE=cuda .venv/bin/python test_baseline.py
else
  NAVRL_DEVICE=cpu .venv/bin/python - <<'PY'
from adapter import Predictor
p = Predictor()
print('Strict CPU checkpoint load:', p.metadata)
p.close()
PY
fi
