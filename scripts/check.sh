#!/usr/bin/env bash
# Run from any directory. Source the ROS workspace before the gate test.
set -euo pipefail
cd "$(dirname "$0")/.."
check_dir=$(mktemp -d)
trap 'rm -r "$check_dir"' EXIT
options=(-std=c++17 -Wall -Wextra -Wpedantic -Isrc/aisleops_localization/src -Isrc/aisleops_mission/src)
sanitize=false
if [[ $# == 1 && $1 == --native-sanitize ]]; then
  sanitize=true
  options+=(-O1 -g -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
elif [[ $# == 0 ]]; then
  options+=(-O2)
else
  echo "Usage: bash scripts/check.sh [--native-sanitize]" >&2
  exit 2
fi
for test in scan_health pose_search pose_consensus; do
  if [[ $sanitize == true ]]; then
    "${CLANG_TIDY:-clang-tidy}" --quiet --warnings-as-errors='*' \
      --checks='-*,clang-analyzer-*,bugprone-use-after-move,bugprone-dangling-handle,performance-for-range-copy' \
      --header-filter='.*aisleops_.*' "tests/$test.cpp" -- "${options[@]}"
  fi
  "${CXX:-c++}" "${options[@]}" "tests/$test.cpp" -o "$check_dir/$test"
  "$check_dir/$test"
done
if [[ $sanitize == true ]]; then
  exit 0
fi
/usr/bin/python3 scripts/test_trajectory.py
/usr/bin/python3 tests/test_runtime.py
/usr/bin/python3 tests/gate_evidence.py
/usr/bin/python3 tests/startup_hold.py
