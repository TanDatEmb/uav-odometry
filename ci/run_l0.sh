#!/usr/bin/env bash
# Local L0 (AGENTS.md CI, ESER-001-F16). Same checks as .github/workflows/l0_pr_fast.yml.
# Usage: ci/run_l0.sh [base-ref]   (default origin/main)
set -euo pipefail
cd "$(dirname "$0")/.."
BASE="${1:-origin/main}"
JOBS="${JOBS:-2}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
ALLOW_NO_ROS2="${ALLOW_NO_ROS2:-0}"
L0_PREFLIGHT_ONLY="${L0_PREFLIGHT_ONLY:-0}"

HAS_ROS2=0
if [[ -f "${ROS_SETUP}" ]]; then
  HAS_ROS2=1
elif [[ "${ALLOW_NO_ROS2}" != "1" ]]; then
  echo "ERROR: ${ROS_SETUP} not found. Run in ci/Dockerfile.l0 or install ROS 2 Jazzy (ALLOW_NO_ROS2=1 to opt out)." >&2
  exit 1
fi
if [[ "${ALLOW_NO_ROS2}" != "1" && ! -f livox_driver/third_party/livox_sdk2/sdk_core/CMakeLists.txt ]]; then
  echo "ERROR: Livox-SDK2 submodule missing. Run: git submodule update --init livox_driver/third_party/livox_sdk2" >&2
  exit 1
fi
[[ "${L0_PREFLIGHT_ONLY}" == "1" ]] && exit 0

TSAN_RUN=()
if [[ "$(uname -m)" == "x86_64" ]] && setarch x86_64 -R true 2>/dev/null; then
  TSAN_RUN=(setarch x86_64 -R)
fi

mkdir -p build
HEAD_SHA="$(git rev-parse HEAD 2>/dev/null || echo unknown)"
SHORT_SHA="$(git rev-parse --short HEAD 2>/dev/null || echo unknown)"
STEPS_FILE="build/l0_steps_${SHORT_SHA}.tsv"
REPORT_FILE="build/l0_report_${SHORT_SHA}.json"
: > "${STEPS_FILE}"
rm -f "${REPORT_FILE}"

ROS_DISTRO_NAME="none"
REPORT_ALLOW_ARGS=()
if ((HAS_ROS2)); then
  ROS_DISTRO_NAME="$(basename "$(dirname "${ROS_SETUP}")")"
else
  REPORT_ALLOW_ARGS+=(--allow-no-ros2)
fi

finalize_report() {
  local rc=$?
  trap - EXIT
  set +e
  python3 ci/scripts/l0_report.py \
    --steps "${STEPS_FILE}" --output "${REPORT_FILE}" \
    --commit "${HEAD_SHA}" --ros-distro "${ROS_DISTRO_NAME}" \
    ${REPORT_ALLOW_ARGS[@]+"${REPORT_ALLOW_ARGS[@]}"}
  local rep_rc=$?
  if ((rc == 0 && rep_rc == 0)); then
    printf '\nL0 passed\n'
    exit 0
  fi
  exit $((rc != 0 ? rc : rep_rc))
}
trap finalize_report EXIT

run_step() {
  local id="$1" label="$2"; shift 2
  printf '\n== %s\n' "${label}"
  local t0 t1 dur rc=0
  t0="$(python3 -c 'import time; print(time.monotonic())')"
  set +e
  (set -euo pipefail; "$@")
  rc=$?
  set -e
  t1="$(python3 -c 'import time; print(time.monotonic())')"
  dur="$(python3 -c "print(f'{${t1}-${t0}:.3f}')")"
  if ((rc == 0)); then
    printf '%s\tPASS\t%s\n' "${id}" "${dur}" >> "${STEPS_FILE}"
    return 0
  fi
  printf '%s\tFAIL\t%s\n' "${id}" "${dur}" >> "${STEPS_FILE}"
  return "${rc}"
}

check_format() {
  mapfile -t SRC < <(git ls-files 'odom_core/*.hpp' 'odom_core/*.cpp' 'livox_driver/*.hpp' \
    'livox_driver/*.cpp' 'odom_ros/*.hpp' 'odom_ros/*.cpp')
  if ((${#SRC[@]})); then clang-format --dry-run -Werror "${SRC[@]}"; fi
}

run_core_preset() {
  local preset="$1"
  (cd odom_core && cmake --preset "${preset}" >/dev/null \
    && cmake --build --preset "${preset}" -j "${JOBS}" \
    && ${TSAN_RUN[@]+"${TSAN_RUN[@]}"} ctest --preset "${preset}")
}

check_tidy() {
  mapfile -t CORE < <(git ls-files 'odom_core/src/*.cpp')
  if ((${#CORE[@]})); then clang-tidy -p build/odom_core-tsan --quiet "${CORE[@]}"; fi
}

check_livox_sanitizers() {
  local gen="build/livox_san/include"
  python3 ci/scripts/gen_params.py --input docs/icd/params_m15.yaml \
    --output "${gen}/livox_driver/params_generated.hpp" --namespace "livox_driver::params"
  g++ -std=c++17 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror \
    -fsanitize=address,undefined -fno-sanitize-recover=all \
    -Ilivox_driver/include -I"${gen}" livox_driver/src/packet_decoder.cpp \
    livox_driver/test/test_packet_decoder.cpp -lgtest -lgtest_main -lpthread \
    -o build/test_decoder_asan
  g++ -std=c++17 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror \
    -fsanitize=thread -Ilivox_driver/include -I"${gen}" livox_driver/src/packet_decoder.cpp \
    livox_driver/test/test_packet_decoder.cpp -lgtest -lgtest_main -lpthread \
    -o build/test_decoder_tsan
  ./build/test_decoder_asan
  ${TSAN_RUN[@]+"${TSAN_RUN[@]}"} ./build/test_decoder_tsan
}

check_livox_ros2() {
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP}"
  set -u
  colcon build --base-paths livox_driver \
    --build-base build/livox_driver_ws/build --install-base build/livox_driver_ws/install \
    --parallel-workers "${JOBS}" --cmake-args -DBUILD_TESTING=ON
  colcon test --base-paths livox_driver \
    --build-base build/livox_driver_ws/build --install-base build/livox_driver_ws/install
  colcon test-result --test-result-base build/livox_driver_ws/build --all
}

run_step ci_tests "check scripts: golden and must-fail tests" \
  python3 -m unittest discover -s ci/scripts/tests
run_step px4_config_tests "px4_config: golden and must-fail tests" \
  python3 -m unittest discover -s px4_config/1.18/test
run_step odom_tools_tests "odom_tools: golden and must-fail tests" \
  python3 -m unittest discover -s odom_tools/test
run_step odom_sim_tests "odom_sim: golden and must-fail tests" \
  python3 -m unittest discover -s odom_sim/test
run_step boundaries "boundaries" python3 ci/scripts/check_boundaries.py
run_step rt_hotloop "real-time hot paths" python3 ci/scripts/check_rt_hotloop.py
run_step icd_adr "ICD schema and ADR guard (base ${BASE})" \
  python3 ci/scripts/check_icd_and_adr.py --base "${BASE}"
run_step se_registers "SE registers and closure governance" \
  python3 ci/scripts/check_se_registers.py
run_step clang_format "clang-format" check_format
run_step odom_core_tsan "odom_core build + test: tsan" run_core_preset tsan
run_step odom_core_asan "odom_core build + test: asan-ubsan" run_core_preset asan-ubsan
run_step clang_tidy "clang-tidy (odom_core)" check_tidy
run_step livox_decoder_sanitizers "livox_driver decoder: asan-ubsan + tsan" check_livox_sanitizers

if ((HAS_ROS2)); then
  run_step livox_driver_ros2 "livox_driver ROS 2 + SDK2 (colcon build + test)" check_livox_ros2
else
  printf '\n== livox_driver_ros2: SKIPPED (ALLOW_NO_ROS2=1)\n'
  printf 'livox_driver_ros2\tSKIPPED\t0.000\n' >> "${STEPS_FILE}"
fi
