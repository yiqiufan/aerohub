#!/usr/bin/env python3
"""Check admitted NavRL source identity; this does not validate the algorithm."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys


def main() -> int:
    component = Path(__file__).resolve().parents[1]
    upstream = component / "upstream"
    manifest = json.loads((component / "source.json").read_text())
    failures = []
    try:
        actual = subprocess.check_output(
            ["git", "-C", str(upstream), "rev-parse", "HEAD"], text=True,
            stderr=subprocess.PIPE,
        ).strip()
        if actual != manifest["commit"]:
            failures.append(f"commit mismatch: {actual}")
        # An uninitialized submodule may resolve Git commands in the parent repo.
        top = subprocess.check_output(
            ["git", "-C", str(upstream), "rev-parse", "--show-toplevel"], text=True,
        ).strip()
        if Path(top).resolve() != upstream.resolve():
            failures.append("upstream is not an initialized Git submodule")
        dirty = subprocess.check_output(
            ["git", "-C", str(upstream), "status", "--porcelain", "--untracked-files=all"],
            text=True,
        )
        if dirty.strip():
            failures.append("upstream has local changes")
        entries = subprocess.check_output(
            ["git", "-C", str(component), "ls-files", "--stage", "upstream"], text=True,
        ).split()
        if len(entries) != 4 or entries[:2] != ["160000", manifest["commit"]]:
            failures.append("parent index does not pin the expected submodule gitlink")
    except (OSError, subprocess.CalledProcessError) as exc:
        failures.append(f"Git identity unavailable: {exc}")
    for name, expected in manifest["files"].items():
        path = upstream / name
        if not path.is_file():
            failures.append(f"missing: {name}")
        elif hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            failures.append(f"SHA-256 mismatch: {name}")
    print(json.dumps({
        "check": "source_identity_only", "commit": manifest["commit"],
        "passed": not failures, "failures": failures,
        "runtime_validated": False,
    }, indent=2))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
