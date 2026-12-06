#!/usr/bin/env python3
"""Verify PX4 1.18 FC parameter read-back against px4_config/1.18/params.yaml (M14, F3, F12).

Exits 0 on PASS, 1 on FAIL (do not arm), and 2 on invalid CLI/file input.
Supports YAML/JSON mappings, PX4 `.params` TSV files, and `param show` console output.
"""
import argparse
import json
import math
import pathlib
import re
import sys

import yaml

DEFAULT_CONFIG = pathlib.Path(__file__).resolve().with_name('params.yaml')
PARAM_SHOW_RE = re.compile(r'^[x+* \t]*([A-Z][A-Z0-9_]+)\s+\[[^\]]+\]\s*:\s*(\S+)')
TSV_LINE_RE = re.compile(r'^\d+\s+\d+\s+([A-Z][A-Z0-9_]+)\s+(\S+)\s+\d+$')


def parse_scalar(raw):
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, (int, float)):
        return raw
    if not isinstance(raw, str):
        return raw
    text = raw.strip()
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def parse_text_readback(text: str) -> dict:
    parsed = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith('#'):
            continue
        match = TSV_LINE_RE.match(line) or PARAM_SHOW_RE.match(line)
        if match:
            parsed[match.group(1)] = parse_scalar(match.group(2))
    return parsed


def load_readback(path: pathlib.Path) -> dict:
    text = sys.stdin.read() if str(path) == '-' else path.read_text()
    if not text.strip():
        raise ValueError(f'readback is empty: {path}')
    parsed_text = parse_text_readback(text)
    if parsed_text:
        return parsed_text
    doc = yaml.safe_load(text)
    if isinstance(doc, dict):
        if isinstance(doc.get('params'), dict):
            return doc['params']
        return doc
    raise ValueError(f'unsupported readback format in {path}')


def load_expected(config_path: pathlib.Path, profile: str) -> tuple:
    doc = yaml.safe_load(config_path.read_text())
    expected = dict(doc.get('params', {}))
    profiles = doc.get('profiles', {})
    if profile not in profiles:
        raise ValueError(f'unknown profile {profile!r} (valid: {", ".join(sorted(profiles))})')
    expected.update(profiles[profile])
    return doc, expected


def check_one(name: str, spec: dict, actual) -> str:
    if actual is None:
        return f'{name}: missing from FC read-back (expected {spec["value"]})'
    if isinstance(actual, bool) or not isinstance(actual, (int, float)):
        return f'{name}: invalid non-numeric value {actual!r} (expected {spec["value"]})'
    if not math.isfinite(float(actual)):
        return f'{name}: non-finite value {actual!r} (expected {spec["value"]})'

    ptype = spec['type']
    want = spec['value']
    if ptype == 'int':
        if isinstance(actual, float) and not actual.is_integer():
            return f'{name}: non-integer value {actual} (expected {want})'
        if int(actual) != int(want):
            return f'{name}: got {int(actual)}, expected {int(want)} ({spec["meaning"]})'
        return ''
    if ptype == 'float':
        tol = float(spec.get('tolerance', 1e-6))
        if abs(float(actual) - float(want)) > tol:
            return (f'{name}: got {float(actual)}, expected {float(want)} +/- {tol} '
                    f'({spec["meaning"]})')
        return ''
    return f'{name}: unsupported parameter type {ptype!r} in config'


def verify(config_path: pathlib.Path, readback_path: pathlib.Path, profile: str) -> dict:
    doc, expected = load_expected(config_path, profile)
    actual_map = load_readback(readback_path)
    failures = []
    for name, spec in expected.items():
        err = check_one(name, spec, actual_map.get(name))
        if err:
            failures.append(err)
    return {
        'status': 'FAIL' if failures else 'PASS',
        'px4_version': doc.get('px4_version'),
        'px4_commit': doc.get('px4_commit'),
        'profile': profile,
        'checked': len(expected),
        'failures': failures,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_CONFIG, type=pathlib.Path)
    parser.add_argument(
        '--readback', required=True, type=pathlib.Path,
        help='FC parameter dump (YAML, JSON, PX4 .params, param show, or - for stdin)')
    parser.add_argument('--profile', default='hardware', choices=['hardware', 'sitl'])
    parser.add_argument('--json', action='store_true', dest='as_json')
    args = parser.parse_args()

    try:
        report = verify(args.config, args.readback, args.profile)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report, indent=2))
    else:
        for err in report['failures']:
            print(f'FAIL: {err}')
        print(f'{report["status"]}: checked {report["checked"]} PX4 {report["px4_version"]} '
              f'params (profile={report["profile"]}, failures={len(report["failures"])})')
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
