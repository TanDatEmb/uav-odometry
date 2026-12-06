#!/usr/bin/env python3
"""Validate docs/se/registers.yaml structure, budget invariants, and closure governance."""
import argparse
import math
import pathlib
import sys
import yaml

SECTIONS = ('requirements', 'budgets', 'assumptions', 'risks_and_hazards', 'review_findings')
REQ_LEVELS = {'system', 'subsystem'}
REQ_STATUS = {'BASELINED', 'DRAFT_FOR_M1', 'IMPLEMENTED_BENCH_PENDING',
              'IMPLEMENTED_FC_BENCH_PENDING', 'VERIFIED'}
BDG_MATURITY = {'DUYET', 'TREO', 'TARGET_TBD'}
BDG_STATUS = {'OPEN', 'TRACKED', 'DIAGNOSTIC', 'PASS', 'EXCEEDED'}
ASM_STATUS = {'UNVERIFIED', 'VERIFIED', 'INVALIDATED'}
RSK_KIND = {'hazard', 'risk'}
RSK_SEV = {'critical', 'high', 'medium', 'low'}
RSK_STATUS = {'OPEN', 'MITIGATED_PENDING_VERIFICATION', 'MITIGATED', 'RISK_ACCEPTED', 'CLOSED'}
RF_PRIO = {'P0', 'P1', 'P2'}
RF_DISP = {'Accepted', 'Rejected with Evidence', 'Deferred'}
RF_STATUS = {'Acknowledged', 'Accepted', 'Planned', 'Implemented', 'Verified Closed', 'Risk Accepted'}


def _nonempty(row: dict, key: str) -> bool:
    v = row.get(key)
    return isinstance(v, str) and bool(v.strip())


def _is_num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _check_ids(section: str, rows) -> list:
    if not isinstance(rows, list) or not rows:
        return [f'{section}: must be a non-empty list']
    errs, seen = [], set()
    for idx, row in enumerate(rows):
        if not isinstance(row, dict) or not _nonempty(row, 'id'):
            errs.append(f'{section}[{idx}]: missing non-empty string id')
            continue
        if row['id'] in seen:
            errs.append(f'{section}: duplicate id {row["id"]}')
        seen.add(row['id'])
    return errs


def _check_requirements(rows: list) -> list:
    errs = []
    for r in rows:
        rid = r.get('id', '?')
        if r.get('level') not in REQ_LEVELS or r.get('status') not in REQ_STATUS:
            errs.append(f'{rid}: invalid level or status')
        if r.get('status') == 'VERIFIED' and not _nonempty(r, 'evidence'):
            errs.append(f'{rid}: VERIFIED requirement requires evidence')
    return errs


def _check_budgets(rows: list, m15_params: dict) -> list:
    errs = []
    for b in rows:
        bid, mat, allow = b.get('id', '?'), b.get('maturity'), b.get('allowable')
        meas, st, pref = b.get('measured'), b.get('status'), b.get('param_ref')
        if mat not in BDG_MATURITY or st not in BDG_STATUS:
            errs.append(f'{bid}: invalid maturity or status')
            continue
        if pref is not None:
            p = m15_params.get(pref)
            if p is None:
                errs.append(f'{bid}: param_ref {pref!r} not found in docs/icd/params_m15.yaml')
            elif mat != p['status'] or allow != p['value']:
                errs.append(f'{bid}: param_ref {pref} mismatch vs params_m15.yaml')
        if meas is not None and not _is_num(meas):
            errs.append(f'{bid}: non-numeric measured value {meas!r}')
            continue
        if mat == 'TARGET_TBD':
            if allow is not None or st in ('PASS', 'EXCEEDED'):
                errs.append(f'{bid}: TARGET_TBD cannot set numeric allowable or PASS/EXCEEDED')
            continue
        if not _is_num(allow) or float(allow) <= 0.0:
            errs.append(f'{bid}: {mat} budget requires positive numeric allowable')
        elif mat == 'TREO' and st == 'PASS':
            errs.append(f'{bid}: TREO budget is diagnostic only and cannot be marked PASS')
        elif mat == 'DUYET':
            if meas is not None and float(meas) > float(allow) and st != 'EXCEEDED':
                errs.append(f'{bid}: measured {meas} > allowable {allow} requires status EXCEEDED')
            elif st == 'PASS' and (meas is None or float(meas) > float(allow)):
                errs.append(f'{bid}: PASS budget requires measured <= allowable')
    return errs


def _check_assumptions(rows: list) -> list:
    errs = []
    for a in rows:
        aid = a.get('id', '?')
        if a.get('status') not in ASM_STATUS:
            errs.append(f'{aid}: invalid assumption status {a.get("status")!r}')
        for k in ('owner', 'method', 'due_gate', 'impact_if_false'):
            if not _nonempty(a, k):
                errs.append(f'{aid}: missing {k}')
        if a.get('status') == 'VERIFIED' and not _nonempty(a, 'evidence'):
            errs.append(f'{aid}: VERIFIED assumption requires non-empty evidence')
    return errs


def _check_risks(rows: list) -> list:
    errs = []
    for r in rows:
        rid, st = r.get('id', '?'), r.get('status')
        if r.get('kind') not in RSK_KIND or r.get('severity') not in RSK_SEV or st not in RSK_STATUS:
            errs.append(f'{rid}: invalid kind, severity or status')
        if st in ('RISK_ACCEPTED', 'CLOSED') and not (
                _nonempty(r, 'approved_by') and _nonempty(r, 'evidence')):
            errs.append(f'{rid}: {st} requires approved_by and evidence')
    return errs


def _check_findings(rows: list) -> list:
    errs = []
    ids = {r.get('id') for r in rows}
    required = [f'ESER-001-F{i:02d}' for i in range(1, 17)] + [f'ESER-002-A{i:02d}' for i in range(1, 8)]
    for fid in required:
        if fid not in ids:
            errs.append(f'review_findings: missing {fid}')
    for r in rows:
        fid, st = r.get('id', '?'), r.get('status')
        if (r.get('priority') not in RF_PRIO or r.get('disposition') not in RF_DISP
                or st not in RF_STATUS):
            errs.append(f'{fid}: invalid priority, disposition or status')
        if st in ('Verified Closed', 'Risk Accepted') and not (
                _nonempty(r, 'verification_evidence') and _nonempty(r, 'closed_by')):
            errs.append(f'{fid}: {st} requires verification_evidence and closed_by')
    return errs


def _load_m15_params(root: pathlib.Path) -> dict:
    m15_path = root / 'docs/icd/params_m15.yaml'
    if not m15_path.is_file():
        return {}
    doc = yaml.safe_load(m15_path.read_text()) or {}
    return {p['name']: p for p in doc.get('params', []) if isinstance(p, dict) and 'name' in p}


def validate(root: pathlib.Path) -> list:
    path = root / 'docs/se/registers.yaml'
    if not path.is_file():
        return [f'missing {path}']
    doc = yaml.safe_load(path.read_text())
    if not isinstance(doc, dict) or doc.get('schema_version') != 1:
        return ['docs/se/registers.yaml: expected mapping with schema_version: 1']
    errs = []
    for sec in SECTIONS:
        sec_errs = _check_ids(sec, doc.get(sec))
        errs.extend(sec_errs)
    if errs:
        return errs
    errs.extend(_check_requirements(doc['requirements']))
    errs.extend(_check_budgets(doc['budgets'], _load_m15_params(root)))
    errs.extend(_check_assumptions(doc['assumptions']))
    errs.extend(_check_risks(doc['risks_and_hazards']))
    errs.extend(_check_findings(doc['review_findings']))
    return errs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', default='.', type=pathlib.Path)
    errors = validate(ap.parse_args().root)
    for item in errors:
        print(f'::error::{item}')
    print(f'check_se_registers: {len(errors)} error(s)')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
