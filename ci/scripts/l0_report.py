#!/usr/bin/env python3
"""Verify L0 step completeness and write deterministic per-commit JSON verification report."""
import argparse
import json
import pathlib
import platform
import subprocess
import sys

REQUIRED_STEPS = (
    'ci_tests',
    'px4_config_tests',
    'odom_tools_tests',
    'boundaries',
    'rt_hotloop',
    'icd_adr',
    'se_registers',
    'clang_format',
    'odom_core_tsan',
    'odom_core_asan',
    'clang_tidy',
    'livox_decoder_sanitizers',
    'livox_driver_ros2',
)
VALID_STATES = {'PASS', 'FAIL', 'SKIPPED'}


def _git_head() -> str:
    res = subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, check=False)
    return res.stdout.strip() if res.returncode == 0 else 'unknown'


def build_report(steps_path: pathlib.Path, commit: str, ros_distro: str,
                 allow_no_ros2: bool) -> tuple:
    parsed = {}
    for lineno, raw in enumerate(steps_path.read_text().splitlines(), 1):
        line = raw.strip()
        if not line:
            continue
        parts = line.split('\t')
        if len(parts) != 3 or parts[1] not in VALID_STATES:
            raise ValueError(f'{steps_path}:{lineno}: invalid row {raw!r}')
        sid, st, dur = parts[0], parts[1], float(parts[2])
        if sid in parsed:
            raise ValueError(f'{steps_path}:{lineno}: duplicate step {sid!r}')
        parsed[sid] = {'status': st, 'duration_s': round(dur, 3)}

    errors = []
    for req in REQUIRED_STEPS:
        if req not in parsed:
            errors.append(f'missing required L0 step: {req}')
            continue
        st = parsed[req]['status']
        if st == 'FAIL':
            errors.append(f'L0 step failed: {req}')
        elif st == 'SKIPPED':
            if req == 'livox_driver_ros2' and allow_no_ros2:
                continue
            errors.append(f'L0 step skipped without opt-out: {req}')

    ros2_ok = parsed.get('livox_driver_ros2', {}).get('status') == 'PASS'
    status = 'FAIL' if errors else ('PASS' if ros2_ok else 'PASS_NO_ROS2')
    report = {
        'schema_version': 1,
        'git_commit': commit or _git_head(),
        'arch': platform.machine(),
        'ros_distro': ros_distro,
        'ros2_verified': ros2_ok,
        'status': status,
        'errors': errors,
        'steps': parsed,
    }
    return report, errors


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--steps', required=True, type=pathlib.Path)
    ap.add_argument('--output', required=True, type=pathlib.Path)
    ap.add_argument('--commit', default='')
    ap.add_argument('--ros-distro', default='')
    ap.add_argument('--allow-no-ros2', action='store_true')
    args = ap.parse_args()

    report, errors = build_report(args.steps, args.commit, args.ros_distro, args.allow_no_ros2)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, sort_keys=True) + '\n')
    for err in errors:
        print(f'::error::{err}', file=sys.stderr)
    print(f'l0_report: status={report["status"]} arch={report["arch"]} '
          f'ros2_verified={report["ros2_verified"]} -> {args.output}')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
