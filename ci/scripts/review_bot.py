#!/usr/bin/env python3
"""Rule Bot (review tier 1): hard checks on a pull request.

PR title and branch format, file and PR size, identifier length, forbidden files, tests and
evidence present when code changes. Title and branch come from --title / --branch or the
PR_TITLE / HEAD_REF environment variables. The PR size limit becomes a warning only when the owner
has put the SIZE_LABEL on the PR (--labels or PR_LABELS, comma separated); the PR must say why.
"""
import argparse
import os
import pathlib
import re
import subprocess
import sys

TITLE = re.compile(r'^(feat|fix|docs|refactor|perf|test|build|ci|chore|revert)'
                   r'(\([a-z0-9_-]+\))?!?: [a-z].{1,60} \[WP-M\d-\d{2}\]$')
BRANCH = re.compile(r'^(feat|fix|docs|refactor|perf|test|build|ci|chore|revert)'
                    r'/m\d-wp\d{2}-[a-z0-9-]+$')
CODE = ('.hpp', '.h', '.cpp', '.cc', '.py', '.cmake')
FORBIDDEN = re.compile(r'\.(bag|db3|mcap|ulg|pcd)$|(^|/)body_mask_[^/]*\.yaml$')
IDENT = re.compile(r'\b[A-Za-z_][A-Za-z0-9_]{36,}\b')
MAX_FILE, MAX_PR = 400, 500
SIZE_LABEL = 'size:owner-approved'


def git(root, *args):
    return subprocess.run(['git', '-C', str(root), *args], capture_output=True, text=True,
                          check=True).stdout


def is_test_or_doc(path: str) -> bool:
    parts = path.split('/')
    return 'test' in parts or 'tests' in parts or path.startswith('docs/') or path.endswith('.md')


def added_lines(root, base):
    counts = {}
    for line in git(root, 'diff', '--numstat', f'{base}...HEAD').splitlines():
        add, _, path = line.split('\t')
        counts[path] = int(add) if add != '-' else 0
    return counts


def check(root, base, title, branch, labels=()):
    errors, warnings = [], []
    if title is not None and not TITLE.match(title):
        errors.append(f'PR title must match {TITLE.pattern}')
    if branch is not None and not BRANCH.match(branch):
        errors.append(f'branch must match {BRANCH.pattern}')
    counts = added_lines(root, base)
    code = [p for p in counts if p.endswith(CODE) or p.endswith('CMakeLists.txt')]
    new_code = sum(counts[p] for p in code if not is_test_or_doc(p))
    if new_code > MAX_PR:
        msg = f'PR adds {new_code} code lines (max {MAX_PR}, tests and docs excluded)'
        (warnings if SIZE_LABEL in labels else errors).append(msg)
    for path in counts:
        full = root / path
        if FORBIDDEN.search(path):
            errors.append(f'forbidden file committed: {path}')
        if not full.is_file() or not path.endswith(CODE) or 'generated' in path:
            continue
        lines = full.read_text(errors='replace').splitlines()
        if len(lines) > MAX_FILE:
            errors.append(f'{path}: {len(lines)} lines (max {MAX_FILE})')
        if path.endswith(('.hpp', '.h', '.cpp', '.cc')):
            for lineno, line in enumerate(lines, 1):
                for ident in IDENT.findall(line.split('//', 1)[0]):
                    errors.append(f'{path}:{lineno}: identifier longer than 36: {ident}')
    product = [p for p in code if not is_test_or_doc(p) and not p.startswith(('ci/', '.github/'))]
    if product and not any(is_test_or_doc(p) and 'test' in p for p in counts):
        errors.append('product code changed without a test change')
    if product and not any(p.startswith('docs/results/') for p in counts):
        errors.append('product code changed without docs/results/<wp_id>.md evidence')
    return errors, warnings


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default='.', type=pathlib.Path)
    parser.add_argument('--base', default='origin/main')
    parser.add_argument('--title', default=os.environ.get('PR_TITLE'))
    parser.add_argument('--branch', default=os.environ.get('HEAD_REF'))
    parser.add_argument('--labels', default=os.environ.get('PR_LABELS', ''))
    args = parser.parse_args()
    labels = [item.strip() for item in args.labels.split(',') if item.strip()]
    errors, warnings = check(args.root, args.base, args.title, args.branch, labels)
    for item in warnings:
        print(f'::warning::{item} (allowed by {SIZE_LABEL})')
    for item in errors:
        print(f'::error::{item}')
    print(f'review_bot: {len(errors)} error(s)')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
