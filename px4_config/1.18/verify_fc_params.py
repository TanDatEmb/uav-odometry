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
VER_HASH_RE = re.compile(r'^PX4 git-hash:\s*(\S+)\s*$', re.MULTILINE)
VER_VERSION_RE = re.compile(r'^PX4 version:\s*(?:Release\s+)?(\d+\.\d+)\.\d+\b', re.MULTILINE)
HEX40_RE = re.compile(r'^[0-9a-f]{40}$')
HEX10_RE = re.compile(r'^[0-9a-f]{10}$')


def _is_int(val) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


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


def parse_ver_text(text: str):
    """Parse `ver all` / `ver git` output per PX4 src/systemcmds/ver/ver.cpp:205-218."""
    hm = VER_HASH_RE.search(text)
    vm = VER_VERSION_RE.search(text)
    if not hm and not vm:
        return None
    return {
        'version': vm.group(1) if vm else None,
        'commit': hm.group(1).strip().lower() if hm else None,
        'source': 'px4_ver',
    }


def _extract_mavlink_git10(raw_bytes, field_name: str) -> str:
    """Decode upper 5 bytes (bytes[3:8]) per PX4 mavlink_main.cpp:1343-1348."""
    if not isinstance(raw_bytes, (list, tuple)) or len(raw_bytes) != 8 or any(
            not _is_int(b) or not 0 <= b <= 255 for b in raw_bytes):
        raise ValueError(f'invalid {field_name} array in AUTOPILOT_VERSION (expected 8 uint8)')
    return bytes(reversed(raw_bytes[3:8])).hex()


def parse_mavlink_autopilot_version(doc: dict):
    """Parse MAVLink AUTOPILOT_VERSION JSON/YAML fields per mavlink_main.cpp:1338-1348."""
    has_sw = 'flight_sw_version' in doc
    has_custom = 'flight_custom_version' in doc or 'middleware_custom_version' in doc
    if not (has_sw and has_custom):
        return None
    sw = doc['flight_sw_version']
    if not _is_int(sw) or not 0 <= sw <= 0xFFFFFFFF:
        raise ValueError(f'invalid flight_sw_version: {sw!r}')
    version = f'{(sw >> 24) & 0xFF}.{(sw >> 16) & 0xFF}'
    fl = (_extract_mavlink_git10(doc['flight_custom_version'], 'flight_custom_version')
          if 'flight_custom_version' in doc else None)
    mw = (_extract_mavlink_git10(doc['middleware_custom_version'], 'middleware_custom_version')
          if 'middleware_custom_version' in doc else None)
    err = (f'flight_custom_version ({fl}) != middleware_custom_version ({mw})'
           if fl and mw and fl != mw else None)
    return {'version': version, 'commit': fl or mw, 'source': 'mavlink_autopilot_version',
            'error': err}


def parse_firmware_doc(doc: dict):
    mav = parse_mavlink_autopilot_version(doc)
    if mav is not None:
        return mav
    fw_sub = doc.get('firmware')
    if fw_sub is not None:
        if not isinstance(fw_sub, dict):
            raise ValueError('firmware field must be a mapping')
        doc = fw_sub
    elif not any(k in doc for k in ('px4_version', 'px4_commit', 'git_hash')):
        return None
    ver = doc.get('px4_version', doc.get('version'))
    commit = doc.get('px4_commit', doc.get('commit', doc.get('git_hash')))
    return {
        'version': str(ver).strip() if ver is not None else None,
        'commit': str(commit).strip().lower() if commit is not None else None,
        'source': 'mapping',
    }


def _read_text(path: pathlib.Path, label: str) -> str:
    text = sys.stdin.read() if str(path) == '-' else path.read_text()
    if not text.strip():
        raise ValueError(f'{label} is empty: {path}')
    return text


def load_readback(path: pathlib.Path) -> tuple:
    text = _read_text(path, 'readback')
    parsed_text = parse_text_readback(text)
    if parsed_text:
        return parsed_text, parse_ver_text(text)
    ver_only = parse_ver_text(text)
    if ver_only is not None:
        return {}, ver_only
    doc = yaml.safe_load(text)
    if isinstance(doc, dict):
        fw_info = parse_firmware_doc(doc)
        params = doc['params'] if isinstance(doc.get('params'), dict) else doc
        return params, fw_info
    raise ValueError(f'unsupported readback format in {path}')


def load_fw_info(path: pathlib.Path) -> dict:
    text = _read_text(path, 'firmware info')
    ver = parse_ver_text(text)
    if ver is not None:
        return ver
    doc = yaml.safe_load(text)
    if isinstance(doc, dict):
        parsed = parse_firmware_doc(doc)
        if parsed is not None:
            return parsed
    raise ValueError(f'unsupported firmware info format in {path}')


def load_expected(config_path: pathlib.Path, profile: str) -> tuple:
    doc = yaml.safe_load(config_path.read_text())
    expected = dict(doc.get('params', {}))
    profiles = doc.get('profiles', {})
    if profile not in profiles:
        raise ValueError(f'unknown profile {profile!r} (valid: {", ".join(sorted(profiles))})')
    expected.update(profiles[profile])
    return doc, expected


def _same_firmware(a: dict, b: dict) -> bool:
    if a.get('version') and b.get('version') and a['version'] != b['version']:
        return False
    ca, cb = a.get('commit'), b.get('commit')
    if not ca or not cb:
        return True
    mav_pair = 'mavlink_autopilot_version' in (a.get('source'), b.get('source'))
    return (ca.startswith(cb) or cb.startswith(ca)) if mav_pair else (ca == cb)


def _validate_one_fw(expected_ver: str, expected_commit: str, fw: dict, origin: str) -> list:
    ver, commit, src = fw.get('version'), fw.get('commit'), fw.get('source')
    errors = []
    if fw.get('error'):
        errors.append(f'{origin} firmware metadata error: {fw["error"]}')
    if not ver:
        errors.append(f'{origin} firmware PX4 version missing')
    elif ver != str(expected_ver):
        errors.append(f'{origin} PX4 version mismatch: got {ver}, expected {expected_ver}')
    if not commit:
        errors.append(f'{origin} firmware commit hash missing')
    elif src == 'mavlink_autopilot_version':
        want_prefix = expected_commit[:10].lower()
        if not HEX10_RE.match(commit) or commit != want_prefix:
            errors.append(f'{origin} PX4 commit mismatch: got {commit}, expected prefix {want_prefix}')
    elif not HEX40_RE.match(commit) or commit != expected_commit.lower():
        errors.append(f'{origin} PX4 commit mismatch: got {commit}, expected {expected_commit}')
    return errors


def check_firmware(expected_ver: str, expected_commit: str, cli_fw, embedded_fw,
                   allow_unverified: bool) -> tuple:
    if cli_fw is None and embedded_fw is None:
        if allow_unverified:
            return False, None, None, None, []
        return (False, None, None, None,
                ['FC firmware identity missing (pass --fw-info or embed ver/firmware metadata)'])
    errors = []
    if cli_fw is not None:
        errors.extend(_validate_one_fw(expected_ver, expected_commit, cli_fw, '--fw-info'))
    if embedded_fw is not None:
        errors.extend(_validate_one_fw(expected_ver, expected_commit, embedded_fw, 'embedded'))
    if cli_fw and embedded_fw and not _same_firmware(cli_fw, embedded_fw):
        errors.append('FC firmware conflict between --fw-info and embedded readback metadata')
    if errors:
        return False, None, None, None, errors
    fw = cli_fw
    if fw is None or (embedded_fw and len(embedded_fw['commit']) > len(fw['commit'])):
        fw = embedded_fw
    return True, fw['version'], fw['commit'], fw['source'], []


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


def verify(config_path: pathlib.Path, readback_path: pathlib.Path, profile: str,
           fw_info_path: pathlib.Path = None, allow_unverified_fw: bool = False) -> dict:
    doc, expected = load_expected(config_path, profile)
    actual_map, embedded_fw = load_readback(readback_path)
    cli_fw = load_fw_info(fw_info_path) if fw_info_path is not None else None
    exp_ver = str(doc.get('px4_version'))
    exp_commit = str(doc.get('px4_commit'))
    fw_ok, act_ver, act_commit, fw_src, fw_errors = check_firmware(
        exp_ver, exp_commit, cli_fw, embedded_fw, allow_unverified_fw)
    failures = list(fw_errors)
    for name, spec in expected.items():
        err = check_one(name, spec, actual_map.get(name))
        if err:
            failures.append(err)
    return {
        'status': 'FAIL' if failures else 'PASS',
        'expected_px4_version': exp_ver,
        'expected_px4_commit': exp_commit,
        'actual_px4_version': act_ver,
        'actual_px4_commit': act_commit,
        'firmware_verified': fw_ok,
        'firmware_source': fw_src,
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
    parser.add_argument(
        '--fw-info', type=pathlib.Path,
        help='FC firmware info (PX4 `ver all`/`ver git` text, YAML/JSON, or AUTOPILOT_VERSION JSON)')
    parser.add_argument(
        '--allow-unverified-fw', action='store_true',
        help='Allow offline param-only check without FC firmware identity (marks fw=UNVERIFIED)')
    parser.add_argument('--profile', default='hardware', choices=['hardware', 'sitl'])
    parser.add_argument('--json', action='store_true', dest='as_json')
    args = parser.parse_args()

    try:
        if str(args.readback) == '-' and str(args.fw_info) == '-':
            raise ValueError('--readback and --fw-info cannot both read from stdin (-)')
        report = verify(args.config, args.readback, args.profile, args.fw_info,
                        args.allow_unverified_fw)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report, indent=2))
    else:
        for err in report['failures']:
            print(f'FAIL: {err}')
        fw_tag = (
            f'VERIFIED {report["firmware_source"]} {report["actual_px4_version"]} '
            f'{report["actual_px4_commit"][:10]}'
            if report['firmware_verified']
            else f'UNVERIFIED (expected PX4 {report["expected_px4_version"]} '
                 f'{report["expected_px4_commit"][:10]})'
        )
        print(f'{report["status"]}: checked {report["checked"]} params '
              f'(profile={report["profile"]}, fw={fw_tag}, failures={len(report["failures"])})')
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
