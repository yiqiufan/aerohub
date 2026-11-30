#!/usr/bin/env bash
set -euo pipefail
component="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
repo="$(git -C "$component" rev-parse --show-toplevel)"
mkdir -p "$component/build" "$repo/log/navrl/velocity-behavior"
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -UNDEBUG -I"$component/include" \
  "$component/tests/stream_session_test.cpp" -o "$component/build/stream_session_test"
"$component/build/stream_session_test" | tee "$repo/log/navrl/velocity-behavior/unit.log"
