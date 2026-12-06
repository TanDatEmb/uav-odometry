#!/usr/bin/env python3
"""Generate odom_core params_generated.hpp from docs/icd/params_m15.yaml (M15, rule 00)."""
import argparse, math, pathlib, re, sys, yaml

NAME_RE = re.compile(r'^[a-z][a-z0-9_]{1,35}$')
NS_RE = re.compile(r'^[a-zA-Z_][a-zA-Z0-9_]*(::[a-zA-Z_][a-zA-Z0-9_]*)*$')
TOP = ('// AUTO-GENERATED from docs/icd/params_m15.yaml by ci/scripts/gen_params.py.\n#pragma once'
       '\n#include <cstdint>\nnamespace {ns} {{\n'
       'enum class ParamStatus : std::uint8_t {{ kDuyet = 0U, kTreo = 1U }};\n'
       'template <typename T> struct ParamSpec {{ T value; ParamStatus status; bool has_range;'
       ' T min_val; T max_val; }};\ntemplate <typename T> struct UnsetTreoParam'
       ' {{ ParamStatus status; bool has_range; T min_val; T max_val; }};\n')

def emit_param(e: dict) -> str:
    n, v, s, r = e['name'], e['value'], e['status'], e.get('range')
    if not NAME_RE.match(n) or s not in ('DUYET', 'TREO') or (s == 'DUYET' and v is None):
        raise ValueError(f'{n}: invalid name, status or null DUYET')
    if r is not None and (len(r) != 2 or r[0] > r[1] or (
            isinstance(v, (int, float)) and not r[0] <= v <= r[1])):
        raise ValueError(f'{n}: invalid range {r!r} for value {v!r}')
    c = 'k' + ''.join(p.capitalize() for p in n.split('_'))
    st = 'ParamStatus::kDuyet' if s == 'DUYET' else 'ParamStatus::kTreo'
    if isinstance(v, str):
        return f'inline constexpr const char* {c} = "{v}";'
    is_int = (isinstance(v, int) and not isinstance(v, bool)) or (
        v is None and r is not None and all(isinstance(x, int) for x in r))
    ct, fmt = ('std::int64_t', str) if is_int else ('double', lambda x: repr(float(x)))
    lo, hi, hr = (fmt(r[0]), fmt(r[1]), 'true') if r else (fmt(0), fmt(0), 'false')
    if v is None:
        return f'inline constexpr UnsetTreoParam<{ct}> {c}{{{st}, {hr}, {lo}, {hi}}};'
    if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(float(v)):
        raise ValueError(f'{n}: invalid numeric value {v!r}')
    return f'inline constexpr ParamSpec<{ct}> {c}{{{fmt(v)}, {st}, {hr}, {lo}, {hi}}};'

def generate(path: pathlib.Path, namespace: str = 'uav_odom::params') -> str:
    if not NS_RE.match(namespace):
        raise ValueError(f'invalid C++ namespace: {namespace!r}')
    seen, out = set(), [TOP.format(ns=namespace)]
    for e in yaml.safe_load(path.read_text())['params']:
        if e['name'] in seen:
            raise ValueError(f'duplicate parameter name: {e["name"]}')
        seen.add(e['name']); out.append(emit_param(e))
    return '\n'.join(out) + f'\n}}  // namespace {namespace}\n'

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input', default='docs/icd/params_m15.yaml', type=pathlib.Path)
    ap.add_argument('--output', required=True, type=pathlib.Path)
    ap.add_argument('--namespace', default='uav_odom::params')
    ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    try:
        rendered = generate(a.input, a.namespace)
    except (OSError, KeyError, ValueError, yaml.YAMLError) as exc:
        print(f'gen_params error: {exc}', file=sys.stderr); return 1
    same = a.output.is_file() and a.output.read_text() == rendered
    if not a.check and not same:
        a.output.parent.mkdir(parents=True, exist_ok=True); a.output.write_text(rendered)
    return 0 if (not a.check or same) else 1

if __name__ == '__main__':
    sys.exit(main())
