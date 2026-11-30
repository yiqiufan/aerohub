#!/usr/bin/env bash
# Export the already locked model environment, preserving internal hardlinks.
set -euo pipefail
repo="$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)"
model="$repo/src/basic_function/inference/models/navrl"
output="$repo/artifacts/navrl"
mkdir -p "$output"
python3 "$repo/src/tool/navigation/planner/navrl/tools/verify_source.py"
"$model/.venv/bin/python" - "$repo" "$output" <<'PY'
import hashlib,importlib.metadata as m,json,platform,sys
from pathlib import Path
root,out=map(Path,sys.argv[1:]);model=root/'src/basic_function/inference/models/navrl'
for name,expected in [('torch','2.3.1+cu118'),('tensordict','0.4.0'),('torchrl','0.4.0'),('numpy','1.26.4')]:
    assert m.version(name)==expected,(name,m.version(name),expected)
metadata={'python':platform.python_version(),'uv_lock_sha256':hashlib.sha256((model/'uv.lock').read_bytes()).hexdigest(),
          'distributions':{d.metadata['Name']:d.version for d in m.distributions()}}
(out/'model-environment.json').write_text(json.dumps(metadata,indent=2,sort_keys=True)+'\n')
PY
archive="$output/model-environment.tar.gz"
temporary="$archive.tmp.$$"
trap 'rm -f "$temporary"' EXIT
# Do not dereference hardlinks: the initial COPY-based worker build expanded them.
tar -I 'gzip -1' --exclude='*/__pycache__' --exclude='*.pyc' -cf "$temporary" -C "$model" .venv
mv "$temporary" "$archive"
python3 - "$archive" "$output/model-environment.json" <<'PY'
import hashlib,json,sys
from pathlib import Path
archive,manifest=map(Path,sys.argv[1:]);digest=hashlib.sha256()
with archive.open('rb') as stream:
    for block in iter(lambda:stream.read(8*1024*1024),b''):digest.update(block)
value=json.loads(manifest.read_text());value.update(archive_sha256=digest.hexdigest(),archive_bytes=archive.stat().st_size)
manifest.write_text(json.dumps(value,indent=2,sort_keys=True)+'\n')
print(json.dumps({k:value[k] for k in ['archive_sha256','archive_bytes','python']}))
PY
