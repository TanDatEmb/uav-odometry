#!/usr/bin/env bash
# Local L0 (AGENTS.md CI). Same steps as .github/workflows/l0_pr_fast.yml.
# Usage: ci/run_l0.sh [base-ref]   (default origin/main)
set -euo pipefail
cd "$(dirname "$0")/.."
BASE="${1:-origin/main}"
JOBS="${JOBS:-2}"

step() { printf '\n== %s\n' "$*"; }

step "check scripts: golden and must-fail tests"
python3 -m unittest discover -s ci/scripts/tests
step "px4_config: golden and must-fail tests"
python3 -m unittest discover -s px4_config/1.18/test

step "boundaries"
python3 ci/scripts/check_boundaries.py
step "real-time hot paths"
python3 ci/scripts/check_rt_hotloop.py
step "ICD schema and ADR guard (base ${BASE})"
python3 ci/scripts/check_icd_and_adr.py --base "${BASE}"
step "SE registers and closure governance"
python3 ci/scripts/check_se_registers.py

step "clang-format"
mapfile -t SRC < <(git ls-files 'odom_core/*.hpp' 'odom_core/*.cpp' 'livox_driver/*.hpp' \
  'livox_driver/*.cpp' 'odom_ros/*.hpp' 'odom_ros/*.cpp')
if ((${#SRC[@]})); then clang-format --dry-run -Werror "${SRC[@]}"; fi

for preset in tsan asan-ubsan; do
  step "odom_core build + test: ${preset}"
  (cd odom_core && cmake --preset "${preset}" >/dev/null \
    && cmake --build --preset "${preset}" -j "${JOBS}" && ctest --preset "${preset}")
done

step "clang-tidy (odom_core)"
mapfile -t CORE < <(git ls-files 'odom_core/src/*.cpp')
if ((${#CORE[@]})); then clang-tidy -p build/odom_core-tsan --quiet "${CORE[@]}"; fi

printf '\nL0 passed\n'
