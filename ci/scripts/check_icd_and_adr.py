#!/usr/bin/env python3
"""Validate docs/icd against its schema and block ICD changes without an accepted ADR (rule 00).

A change needs an ADR file added or modified in the same diff with `Status: Accepted` when it
adds, changes or removes a DUYET parameter, promotes a TREO parameter to DUYET (or demotes one),
or changes, adds or removes a topic. Adding TREO parameters or editing TREO values does not.
Creating an ICD file for the first time does not.
"""
import argparse
import json
import pathlib
import subprocess
import sys

import jsonschema
import yaml

PARAMS = 'docs/icd/params_m15.yaml'
TOPICS = 'docs/icd/topics.yaml'
SCHEMA = 'docs/icd/icd_schema.json'


def git_show(root: pathlib.Path, ref: str, path: str):
    result = subprocess.run(['git', '-C', str(root), 'show', f'{ref}:{path}'],
                            capture_output=True, text=True, check=False)
    return yaml.safe_load(result.stdout) if result.returncode == 0 else None


def changed_files(root: pathlib.Path, base: str):
    out = subprocess.run(['git', '-C', str(root), 'diff', '--name-only', f'{base}...HEAD'],
                         capture_output=True, text=True, check=True).stdout
    return [line for line in out.splitlines() if line]


def schema_errors(root: pathlib.Path):
    schema = json.loads((root / SCHEMA).read_text())
    for path in (PARAMS, TOPICS):
        doc = yaml.safe_load((root / path).read_text())
        for err in jsonschema.Draft202012Validator(schema).iter_errors(doc):
            yield f'{path}: {"/".join(map(str, err.path))}: {err.message}'


def guarded_changes(old_params, new_params, old_topics, new_topics):
    if old_params is not None:
        old = {p['name']: p for p in old_params['params']}
        new = {p['name']: p for p in new_params['params']}
        for name, p in old.items():
            if p['status'] == 'DUYET' and name not in new:
                yield f'DUYET parameter removed: {name}'
        for name, q in new.items():
            p = old.get(name)
            if p is None:
                if q['status'] == 'DUYET':
                    yield f'DUYET parameter added: {name}'
            elif 'DUYET' in (p['status'], q['status']) and (
                    (q['value'], q['status'], q['unit']) != (p['value'], p['status'], p['unit'])):
                yield f'DUYET parameter promoted, demoted or changed: {name}'
    if old_topics is not None:
        old = {t['name']: t for t in old_topics['topics']}
        new = {t['name']: t for t in new_topics['topics']}
        for name in sorted(old.keys() | new.keys()):
            if old.get(name) != new.get(name):
                yield f'topic added, removed or changed: {name}'


def accepted_adr(root: pathlib.Path, files) -> bool:
    for path in files:
        if path.startswith('docs/adr/ADR-') and (root / path).is_file():
            if 'Status: Accepted' in (root / path).read_text():
                return True
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default='.', type=pathlib.Path)
    parser.add_argument('--base', default='origin/main')
    args = parser.parse_args()
    errors = list(schema_errors(args.root))
    files = changed_files(args.root, args.base)
    new_params = yaml.safe_load((args.root / PARAMS).read_text())
    new_topics = yaml.safe_load((args.root / TOPICS).read_text())
    changes = list(guarded_changes(git_show(args.root, args.base, PARAMS), new_params,
                                   git_show(args.root, args.base, TOPICS), new_topics))
    if changes and not accepted_adr(args.root, files):
        errors += [f'{c} (needs an ADR with Status: Accepted in this PR)' for c in changes]
    for item in errors:
        print(f'::error::{item}')
    print(f'check_icd_and_adr: {len(errors)} error(s)')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
